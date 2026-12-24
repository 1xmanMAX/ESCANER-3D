//! Registro global sin pose inicial, para jornadas que ARKit no consigue relocalizar.
//!
//! FPFH + RANSAC como Open3D (`registration_ransac_based_on_feature_matching`), con dos cambios
//! propios que lo hacen barato y fiable en interiores:
//! - ARKit da la vertical: solo se buscan rumbo + traslación, así que bastan 2 correspondencias por
//!   hipótesis (y no 3) y se descartan casi todas las falsas comparando la diferencia de altura.
//! - La puntuación ignora suelo y techo, que encajan en cualquier sitio, e informa de si hay otra
//!   solución casi igual de buena (habitaciones repetidas): en ese caso no hay que fiarse.

use crate::icp::{IcpOptions, IcpResult, align};
use crate::pointcloud::PointCloud;
use crate::spatial::HashGrid;
use glam::{Mat4, Quat, Vec3};
use rayon::prelude::*;

type Fpfh = [f32; 33];

#[derive(Clone, Debug)]
pub struct GlobalResult {
    pub transform: Mat4,
    /// Fracción de puntos no horizontales de la fuente que encajan (posición y normal).
    pub score: f32,
    /// Puntuación de la mejor solución claramente distinta.
    pub second_score: f32,
    pub icp: Option<IcpResult>,
}

impl GlobalResult {
    /// Umbral conservador: mejor no alinear que alinear mal.
    pub fn is_reliable(&self) -> bool {
        self.score >= 0.25 && self.second_score < 0.8 * self.score
    }
}

struct Rng(u64);
impl Rng {
    fn below(&mut self, n: usize) -> usize {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        (self.0 % n as u64) as usize
    }
}

fn fpfh(pc: &PointCloud, radius: f32) -> Vec<Fpfh> {
    let grid = HashGrid::new(&pc.positions, radius);
    let neighbours: Vec<Vec<(u32, f32)>> = pc
        .positions
        .par_iter()
        .enumerate()
        .map(|(i, p)| {
            let mut v = Vec::new();
            grid.for_each_within(&pc.positions, *p, radius, |j, d2| {
                if j as usize != i {
                    v.push((j, d2));
                }
            });
            v
        })
        .collect();
    let spfh: Vec<Fpfh> = (0..pc.len())
        .into_par_iter()
        .map(|i| {
            let mut h = [0f32; 33];
            let (p, u) = (pc.positions[i], pc.normals[i]);
            for &(j, _) in &neighbours[i] {
                let d = (pc.positions[j as usize] - p).normalize_or_zero();
                let n2 = pc.normals[j as usize];
                let v = u.cross(d).normalize_or_zero();
                let w = u.cross(v);
                let bin = |x: f32| (((x + 1.0) * 5.5) as i32).clamp(0, 10) as usize;
                h[bin(v.dot(n2))] += 1.0;
                h[11 + bin(u.dot(d))] += 1.0;
                h[22 + bin(w.dot(n2).atan2(u.dot(n2)) / std::f32::consts::PI)] += 1.0;
            }
            let k = 100.0 / neighbours[i].len().max(1) as f32;
            h.map(|x| x * k)
        })
        .collect();
    (0..pc.len())
        .into_par_iter()
        .map(|i| {
            let mut h = spfh[i];
            let mut total = 0.0;
            let mut acc = [0f32; 33];
            for &(j, d2) in &neighbours[i] {
                let w = 1.0 / d2.sqrt().max(1e-3);
                total += w;
                for k in 0..33 {
                    acc[k] += w * spfh[j as usize][k];
                }
            }
            if total > 0.0 {
                for k in 0..33 {
                    h[k] += acc[k] / total;
                }
            }
            h
        })
        .collect()
}

fn dist2(a: &Fpfh, b: &Fpfh) -> f32 {
    a.iter().zip(b).map(|(x, y)| (x - y) * (x - y)).sum()
}

/// Índices de los puntos con descriptor más raro (esquinas, muebles) y no de plano liso.
fn distinctive(f: &[Fpfh], max: usize) -> Vec<usize> {
    let mut mean = [0f32; 33];
    for d in f {
        for k in 0..33 {
            mean[k] += d[k] / f.len() as f32;
        }
    }
    let mut idx: Vec<(usize, f32)> = f.iter().enumerate().map(|(i, d)| (i, dist2(d, &mean))).collect();
    idx.sort_by(|a, b| b.1.total_cmp(&a.1));
    idx.truncate(max.min(f.len() * 6 / 10));
    idx.into_iter().map(|x| x.0).collect()
}

/// `source`/`target` con normales orientadas (las de la malla). y = vertical en ambos.
pub fn register(source: &PointCloud, target: &PointCloud, voxel: f32) -> Option<GlobalResult> {
    if source.normals.len() != source.len() || target.normals.len() != target.len() {
        return None;
    }
    let (s, t) = (source.voxel_downsample(voxel), target.voxel_downsample(voxel));
    if s.len() < 50 || t.len() < 50 {
        return None;
    }
    let (fs, ft) = rayon::join(|| fpfh(&s, voxel * 5.0), || fpfh(&t, voxel * 5.0));
    let (ks, kt) = (distinctive(&fs, 3000), distinctive(&ft, 6000));

    // 3 mejores candidatos por punto, exigiendo la misma inclinación de la normal.
    let corr: Vec<(u32, u32)> = ks
        .par_iter()
        .flat_map_iter(|&i| {
            let mut best = [(f32::MAX, 0u32); 3];
            for &j in &kt {
                if (s.normals[i].y - t.normals[j].y).abs() > 0.2 {
                    continue;
                }
                let d = dist2(&fs[i], &ft[j]);
                if d < best[2].0 {
                    best[2] = (d, j as u32);
                    best.sort_by(|a, b| a.0.total_cmp(&b.0));
                }
            }
            best.into_iter().filter(|b| b.0 < f32::MAX).map(move |b| (i as u32, b.1))
        })
        .collect();
    if corr.len() < 10 {
        return None;
    }

    // RANSAC de 2 puntos con vertical conocida.
    let tol = voxel * 1.5;
    let tgrid = HashGrid::new(&t.positions, tol);
    let hypotheses: Vec<(usize, Mat4)> = (0..64u64)
        .into_par_iter()
        .flat_map_iter(|seed| {
            let mut rng = Rng(0x9E37_79B9_7F4A_7C15u64.wrapping_mul(seed + 1) | 1);
            let mut best: Vec<(usize, Mat4)> = Vec::new();
            for _ in 0..12_000 {
                let (a, b) = (corr[rng.below(corr.len())], corr[rng.below(corr.len())]);
                let (sa, sb) = (s.positions[a.0 as usize], s.positions[b.0 as usize]);
                let (ta, tb) = (t.positions[a.1 as usize], t.positions[b.1 as usize]);
                let (ds, dt) = (sb - sa, tb - ta);
                let (hs, ht) = (ds.x.hypot(ds.z), dt.x.hypot(dt.z));
                if hs < voxel * 10.0 || (hs - ht).abs() > tol || (ds.y - dt.y).abs() > tol {
                    continue;
                }
                // Giro en torno a y que lleva ds a dt.
                let yaw = ds.z.atan2(ds.x) - dt.z.atan2(dt.x);
                let r = Quat::from_rotation_y(yaw);
                if (r * s.normals[a.0 as usize]).dot(t.normals[a.1 as usize]) < 0.8
                    || (r * s.normals[b.0 as usize]).dot(t.normals[b.1 as usize]) < 0.8
                {
                    continue;
                }
                let tr = ((ta - r * sa) + (tb - r * sb)) * 0.5;
                let m = Mat4::from_rotation_translation(r, tr);
                let step = (corr.len() / 400).max(1);
                let inliers = corr
                    .iter()
                    .step_by(step)
                    .filter(|c| m.transform_point3(s.positions[c.0 as usize]).distance_squared(t.positions[c.1 as usize]) < tol * tol)
                    .count();
                if best.len() < 4 || inliers > best[3].0 {
                    best.push((inliers, m));
                    best.sort_by(|a, b| b.0.cmp(&a.0));
                    best.truncate(4);
                }
            }
            best
        })
        .collect();

    // Verificación geométrica con todos los puntos no horizontales.
    let solid: Vec<usize> = (0..s.len()).filter(|&i| s.normals[i].y.abs() < 0.7).collect();
    if solid.len() < 30 {
        return None;
    }
    let score = |m: &Mat4| {
        let ok = solid
            .iter()
            .filter(|&&i| {
                let p = m.transform_point3(s.positions[i]);
                tgrid
                    .nearest_within(&t.positions, p, tol)
                    .is_some_and(|(j, _)| m.transform_vector3(s.normals[i]).dot(t.normals[j as usize]) > 0.8)
            })
            .count();
        ok as f32 / solid.len() as f32
    };
    let mut scored: Vec<(f32, Mat4)> = hypotheses.par_iter().map(|(_, m)| (score(m), *m)).collect();
    scored.sort_by(|a, b| b.0.total_cmp(&a.0));

    // Quedarse con soluciones distintas entre sí (comparadas en el centro de la fuente) y refinar.
    let centre = s.positions.iter().sum::<Vec3>() / s.len() as f32;
    let differ = |a: &Mat4, b: &Mat4| {
        let turned = a.transform_vector3(Vec3::X).dot(b.transform_vector3(Vec3::X)) < 0.97;
        turned || a.transform_point3(centre).distance(b.transform_point3(centre)) > voxel * 6.0
    };
    let mut distinct: Vec<Mat4> = Vec::new();
    for (_, m) in &scored {
        if distinct.iter().all(|d| differ(d, m)) {
            distinct.push(*m);
            if distinct.len() == 6 {
                break;
            }
        }
    }
    let opts = IcpOptions { voxel_size: voxel * 0.5, initial_max_distance: voxel * 3.0, max_iterations: 20, levels: 2 };
    let mut refined: Vec<(f32, Mat4, Option<IcpResult>)> = distinct
        .iter()
        .map(|m| match align(&source.positions, &target.positions, *m, &opts) {
            Some(r) => (score(&r.transform), r.transform, Some(r)),
            None => (score(m), *m, None),
        })
        .collect();
    refined.sort_by(|a, b| b.0.total_cmp(&a.0));
    let best = refined.first()?.clone();
    let second = refined.iter().skip(1).find(|r| differ(&r.1, &best.1)).map_or(0.0, |r| r.0);
    Some(GlobalResult { transform: best.1, score: best.0, second_score: second, icp: best.2 })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::icp::transform_error;

    fn face(pc: &mut PointCloud, o: Vec3, u: Vec3, v: Vec3, n: Vec3) {
        let (a, b) = ((u.length() / 0.03) as i32, (v.length() / 0.03) as i32);
        for i in 0..=a {
            for j in 0..=b {
                // Ruido determinista de ±3 mm.
                let e = (((i * 73 + j * 151) % 7) as f32 - 3.0) * 0.001;
                pc.positions.push(o + u * (i as f32 / a.max(1) as f32) + v * (j as f32 / b.max(1) as f32) + n * e);
                pc.normals.push(n);
            }
        }
    }

    fn cuboid(pc: &mut PointCloud, o: Vec3, s: Vec3) {
        let (x, y, z) = (Vec3::X * s.x, Vec3::Y * s.y, Vec3::Z * s.z);
        face(pc, o, x, y, -Vec3::Z);
        face(pc, o + z, x, y, Vec3::Z);
        face(pc, o, z, y, -Vec3::X);
        face(pc, o + x, z, y, Vec3::X);
        face(pc, o + y, x, z, Vec3::Y);
    }

    fn room(furniture: bool) -> PointCloud {
        let mut pc = PointCloud::default();
        face(&mut pc, Vec3::ZERO, Vec3::X * 6.0, Vec3::Z * 4.0, Vec3::Y);
        face(&mut pc, Vec3::ZERO, Vec3::X * 6.0, Vec3::Y * 2.5, Vec3::Z);
        face(&mut pc, Vec3::Z * 4.0, Vec3::X * 6.0, Vec3::Y * 2.5, -Vec3::Z);
        face(&mut pc, Vec3::ZERO, Vec3::Z * 4.0, Vec3::Y * 2.5, Vec3::X);
        face(&mut pc, Vec3::X * 6.0, Vec3::Z * 4.0, Vec3::Y * 2.5, -Vec3::X);
        if furniture {
            cuboid(&mut pc, Vec3::new(1.0, 0.0, 0.5), Vec3::new(1.4, 0.75, 0.8));
            cuboid(&mut pc, Vec3::new(4.2, 0.0, 0.1), Vec3::new(0.6, 1.9, 0.5));
            cuboid(&mut pc, Vec3::new(3.0, 0.0, 2.6), Vec3::new(1.9, 0.45, 0.9));
            cuboid(&mut pc, Vec3::new(0.3, 0.0, 3.0), Vec3::new(0.4, 1.1, 0.4));
        }
        pc
    }

    fn crop(pc: &PointCloud, keep: impl Fn(Vec3) -> bool, m: Mat4) -> PointCloud {
        let mut out = PointCloud::default();
        for (p, n) in pc.positions.iter().zip(&pc.normals) {
            if keep(*p) {
                out.positions.push(m.transform_point3(*p));
                out.normals.push(m.transform_vector3(*n));
            }
        }
        out
    }

    #[test]
    fn finds_pose_without_initial_guess() {
        let full = room(true);
        // Otra jornada: otro origen y 137° de rumbo, y solo ve parte de la habitación.
        let truth = Mat4::from_rotation_translation(Quat::from_rotation_y(137f32.to_radians()), Vec3::new(8.0, 0.4, -5.0));
        let mut src = crop(&full, |p| p.x > 1.5, truth.inverse());
        let mut tgt = crop(&full, |p| p.x < 5.2, Mat4::IDENTITY);
        // Puntos distintos en cada jornada (muestreo alterno) y ruido independiente de ±6 mm.
        let mut rng = Rng(12345);
        for (pc, parity) in [(&mut src, 0), (&mut tgt, 1)] {
            let keep: Vec<usize> = (0..pc.len()).filter(|i| i % 3 != parity).collect();
            pc.normals = keep.iter().map(|&i| pc.normals[i]).collect();
            pc.positions = keep
                .iter()
                .map(|&i| {
                    let mut e = || (rng.below(1201) as f32 - 600.0) * 1e-5;
                    pc.positions[i] + Vec3::new(e(), e(), e())
                })
                .collect();
        }
        let r = register(&src, &tgt, 0.08).expect("sin resultado");
        let (deg, m) = transform_error(r.transform, truth);
        println!("global: {deg:.3}° {m:.4} m, puntuación {:.2} / {:.2}", r.score, r.second_score);
        assert!(r.is_reliable(), "{} {}", r.score, r.second_score);
        // La traslación se compara en el origen de la fuente, a ~10 m: 1 cm ≈ 0,06°.
        assert!(deg < 0.15 && m < 0.03, "{deg}° {m} m");
    }

    #[test]
    fn reports_ambiguity_in_symmetric_room() {
        // Habitación vacía rectangular: girada 180° encaja igual. No debe darse por buena.
        let full = room(false);
        let truth = Mat4::from_rotation_translation(Quat::from_rotation_y(0.7), Vec3::new(3.0, 0.0, 1.0));
        let src = crop(&full, |_| true, truth.inverse());
        if let Some(r) = register(&src, &full, 0.08) {
            println!("simétrica: {:.2} / {:.2}", r.score, r.second_score);
            assert!(!r.is_reliable());
        }
    }
}
