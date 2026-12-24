//! Da escala, posición y rumbo reales a un modelo 3D generado (TRELLIS, SAM 3D…), que sale completo
//! pero sin medidas, ajustándolo a la parte del objeto que ha visto el LiDAR.
//!
//! Se conoce la vertical en ambos, así que son 5 incógnitas: escala, rumbo y traslación. Se prueban
//! rumbos y escalas iniciales y se refina cada uno con ICP punto-a-plano con escala.

use crate::pointcloud::PointCloud;
use crate::spatial::HashGrid;
use glam::{DVec3, Mat4, Quat, Vec3};
use rayon::prelude::*;

#[derive(Clone, Debug)]
pub struct ModelFit {
    /// modelo → escaneo (incluye la escala).
    pub transform: Mat4,
    pub scale: f32,
    /// Error medio recortado (90 %) de los puntos LiDAR a la superficie del modelo (m).
    pub error: f32,
    /// Error del mejor ajuste con otro rumbo: si se parece, el objeto es simétrico o ambiguo.
    pub second_error: f32,
}

struct Pose {
    scale: f64,
    yaw: f64,
    t: DVec3,
}

impl Pose {
    fn matrix(&self) -> Mat4 {
        Mat4::from_scale_rotation_translation(Vec3::splat(self.scale as f32), Quat::from_rotation_y(self.yaw as f32), self.t.as_vec3())
    }
}

fn bounds(p: &[Vec3]) -> (Vec3, Vec3) {
    p.iter().fold((Vec3::INFINITY, Vec3::NEG_INFINITY), |(a, b), q| (a.min(*q), b.max(*q)))
}

/// Resuelve un sistema 5×5 por Gauss con pivote.
fn solve5(mut a: [[f64; 6]; 5]) -> Option<[f64; 5]> {
    for c in 0..5 {
        let p = (c..5).max_by(|&i, &j| a[i][c].abs().total_cmp(&a[j][c].abs()))?;
        a.swap(c, p);
        if a[c][c].abs() < 1e-12 {
            return None;
        }
        for r in 0..5 {
            if r != c {
                let f = a[r][c] / a[c][c];
                for k in c..6 {
                    a[r][k] -= f * a[c][k];
                }
            }
        }
    }
    Some(std::array::from_fn(|i| a[i][5] / a[i][i]))
}

/// Vecino más cercano (aproximado) de cada celda, por propagación desde las ocupadas: consulta O(1).
struct NearestField {
    index: Vec<u32>,
}

const N: i32 = 80;
const HALF: f32 = 0.9;

impl NearestField {
    fn new(points: &[Vec3]) -> Self {
        let mut index = vec![u32::MAX; (N * N * N) as usize];
        let mut queue = std::collections::VecDeque::new();
        for (i, p) in points.iter().enumerate() {
            let c = Self::cell(*p).unwrap();
            if index[c] == u32::MAX {
                index[c] = i as u32;
                queue.push_back(c as i32);
            }
        }
        while let Some(c) = queue.pop_front() {
            let (x, y, z) = (c % N, c / N % N, c / N / N);
            for (d, ok) in [(-1, x > 0), (1, x < N - 1), (-N, y > 0), (N, y < N - 1), (-N * N, z > 0), (N * N, z < N - 1)] {
                if ok && index[(c + d) as usize] == u32::MAX {
                    index[(c + d) as usize] = index[c as usize];
                    queue.push_back(c + d);
                }
            }
        }
        Self { index }
    }
    fn cell(p: Vec3) -> Option<usize> {
        let q = ((p + HALF) / (2.0 * HALF) * N as f32).floor().as_ivec3();
        (q.min_element() >= 0 && q.max_element() < N).then(|| (q.x + N * (q.y + N * q.z)) as usize)
    }
    fn nearest(&self, points: &[Vec3], q: Vec3, radius: f32) -> Option<(u32, f32)> {
        let i = self.index[Self::cell(q)?];
        let d2 = points[i as usize].distance_squared(q);
        (d2 <= radius * radius).then_some((i, d2))
    }
}

/// `model` con normales y y hacia arriba; `scan` = superficie parcial medida, con y vertical.
pub fn fit(model: &PointCloud, scan: &[Vec3]) -> Option<ModelFit> {
    if model.len() < 50 || model.normals.len() != model.len() || scan.len() < 50 {
        return None;
    }
    let (ml, mh) = bounds(&model.positions);
    let (sl, sh) = bounds(scan);
    let (ms, ss) = (mh - ml, sh - sl);
    if ms.min_element() <= 0.0 || ss.max_element() <= 0.0 {
        return None;
    }
    // Trabajar con el modelo centrado y de tamaño ~1 deja bien condicionada la escala.
    let centre = (ml + mh) / 2.0;
    let unit = 1.0 / ms.max_element();
    let mut m = PointCloud {
        positions: model.positions.iter().map(|p| (*p - centre) * unit).collect(),
        normals: model.normals.clone(),
        colors: Vec::new(),
    }
    .voxel_downsample(0.015);
    m.normals.iter_mut().for_each(|n| *n = n.normalize_or(Vec3::Y));
    let field = NearestField::new(&m.positions);
    let grid = HashGrid::new(&m.positions, 0.06);
    let sample = |n: usize| -> Vec<Vec3> { scan.iter().copied().step_by(scan.len().div_ceil(n)).collect() };
    let sc = (sl + sh) / 2.0;
    // La altura es fiable (se ve hasta el apoyo); la huella puede estar incompleta.
    let base = ss.y / (ms.y * unit);

    let mut starts = Vec::new();
    for k in 0..24 {
        for f in [0.9, 1.0, 1.12] {
            starts.push((k as f64 * 15f64.to_radians(), (base * f) as f64));
        }
    }
    let refine = |mut pose: Pose, pts: &[Vec3], iterations: usize, fine: bool| -> Option<(f32, Pose)> {
        let mut err = f32::MAX;
        let mut d: Vec<f32> = Vec::with_capacity(pts.len());
        for _ in 0..iterations {
            let radius = if fine { 0.06 } else { 0.35 };
            let (inv, rot) = (pose.matrix().inverse(), Quat::from_rotation_y(pose.yaw as f32));
            d.clear();
            let mut a = [[0.0f64; 6]; 5];
            for q in pts {
                let l = inv.transform_point3(*q);
                let hit = if fine { grid.nearest_within(&m.positions, l, radius) } else { field.nearest(&m.positions, l, radius) };
                let Some((j, d2)) = hit else {
                    d.push(radius * pose.scale as f32);
                    continue;
                };
                let (p, n) = (rot * m.positions[j as usize], rot * m.normals[j as usize]);
                let r = n.dot(*q - (p * pose.scale as f32 + pose.t.as_vec3())) as f64;
                d.push(d2.sqrt() * pose.scale as f32);
                let c = 0.02 * pose.scale;
                let w = 1.0 / (1.0 + (r / c).powi(2)).powi(2);
                // d(modelo)/d(escala, rumbo, t) proyectado en la normal.
                let side = Vec3::Y.cross(p) * pose.scale as f32;
                let j = [n.dot(p) as f64, n.dot(side) as f64, n.x as f64, n.y as f64, n.z as f64];
                for x in 0..5 {
                    for y in 0..5 {
                        a[x][y] += w * j[x] * j[y];
                    }
                    a[x][5] += w * j[x] * r;
                }
            }
            let keep = d.len() * 9 / 10;
            d.select_nth_unstable_by(keep, f32::total_cmp);
            err = d[..keep].iter().sum::<f32>() / keep as f32;
            for k in 0..5 {
                a[k][k] = a[k][k] * (1.0 + 1e-6) + 1e-9;
            }
            let s = solve5(a)?;
            pose.scale *= (1.0 + s[0] / pose.scale).clamp(0.8, 1.25);
            pose.yaw += s[1];
            pose.t += DVec3::new(s[2], s[3], s[4]);
            if !(0.3..3.0).contains(&(pose.scale / base as f64)) {
                return None;
            }
        }
        Some((err, pose))
    };
    // Muchos inicios con pocos puntos; solo los mejores se afinan con todos.
    let (coarse, dense) = (sample(700), sample(3000));
    let mut rough: Vec<(f32, Pose)> = starts
        .into_par_iter()
        .filter_map(|(yaw, scale)| refine(Pose { scale, yaw, t: sc.as_dvec3() }, &coarse, 25, false))
        .collect();
    rough.sort_by(|a, b| a.0.total_cmp(&b.0));
    let mut picked: Vec<Pose> = Vec::new();
    for (_, p) in rough {
        if picked.len() < 8 && picked.iter().all(|q| (p.yaw - q.yaw).cos() < 8f64.to_radians().cos()) {
            picked.push(p);
        }
    }
    let mut fits: Vec<(f32, Pose)> = picked.into_par_iter().filter_map(|p| refine(p, &dense, 20, true)).collect();
    fits.sort_by(|a, b| a.0.total_cmp(&b.0));
    let (error, best) = fits.first().map(|f| (f.0, &f.1))?;
    let turned = |p: &Pose| (p.yaw - best.yaw).cos() < 20f64.to_radians().cos();
    let second_error = fits.iter().find(|f| turned(&f.1)).map_or(f32::MAX, |f| f.0);
    let norm = Mat4::from_scale(Vec3::splat(unit)) * Mat4::from_translation(-centre);
    Some(ModelFit { transform: best.matrix() * norm, scale: best.scale as f32 * unit, error, second_error })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn face(pc: &mut PointCloud, o: Vec3, u: Vec3, v: Vec3, n: Vec3, step: f32) {
        let (a, b) = ((u.length() / step).ceil() as i32, (v.length() / step).ceil() as i32);
        for i in 0..=a {
            for j in 0..=b {
                pc.positions.push(o + u * (i as f32 / a as f32) + v * (j as f32 / b as f32));
                pc.normals.push(n);
            }
        }
    }
    fn cuboid(pc: &mut PointCloud, o: Vec3, s: Vec3, step: f32) {
        let (x, y, z) = (Vec3::X * s.x, Vec3::Y * s.y, Vec3::Z * s.z);
        face(pc, o, x, y, -Vec3::Z, step);
        face(pc, o + z, x, y, Vec3::Z, step);
        face(pc, o, z, y, -Vec3::X, step);
        face(pc, o + x, z, y, Vec3::X, step);
        face(pc, o + y, x, z, Vec3::Y, step);
    }
    /// Silla: asiento, respaldo y patas. Sin simetría de giro.
    fn chair(step: f32) -> PointCloud {
        let mut pc = PointCloud::default();
        cuboid(&mut pc, Vec3::new(0.0, 0.42, 0.0), Vec3::new(0.45, 0.05, 0.42), step);
        cuboid(&mut pc, Vec3::new(0.0, 0.47, 0.0), Vec3::new(0.45, 0.45, 0.04), step);
        for (x, z) in [(0.0, 0.0), (0.41, 0.0), (0.0, 0.38), (0.41, 0.38)] {
            cuboid(&mut pc, Vec3::new(x, 0.0, z), Vec3::new(0.04, 0.42, 0.04), step);
        }
        pc
    }

    #[test]
    fn recovers_real_size_from_partial_scan() {
        // El modelo generado: mismo objeto, en una caja unidad cualquiera.
        let gen_to_real = Mat4::from_scale_rotation_translation(Vec3::splat(0.92 / 0.98), Quat::IDENTITY, Vec3::new(-0.2, 0.1, 0.05));
        let mut model = chair(0.012);
        model.positions.iter_mut().for_each(|p| *p = gen_to_real.inverse().transform_point3(*p));
        // Escaneo real: girado 63°, solo lo que se ve desde un lado, con ruido de ±4 mm.
        let world = Mat4::from_rotation_translation(Quat::from_rotation_y(63f32.to_radians()), Vec3::new(2.0, 0.0, -3.0));
        let real = chair(0.01);
        let view = Vec3::new(0.7, 0.5, 0.6).normalize();
        let mut e = 17u32;
        let scan: Vec<Vec3> = real.positions.iter().zip(&real.normals).filter(|(_, n)| n.dot(view) > 0.0).map(|(p, _)| {
            let mut r = || { e = e.wrapping_mul(1664525).wrapping_add(1013904223); ((e >> 20) as f32 / 4096.0 - 0.5) * 0.008 };
            world.transform_point3(*p) + Vec3::new(r(), r(), r())
        }).collect();
        let t0 = std::time::Instant::now();
        let f = fit(&model, &scan).unwrap();
        println!("tiempo {:?}", t0.elapsed());
        // El error se mide en puntos que el LiDAR no ha visto.
        let truth = world * gen_to_real;
        let worst = model.positions.iter().map(|p| f.transform.transform_point3(*p).distance(truth.transform_point3(*p))).fold(0.0, f32::max);
        println!("escala {:.4} (real {:.4}), error máx {:.1} mm, ajuste {:.1} mm, alternativa {:.1} mm", f.scale, 0.92 / 0.98, worst * 1e3, f.error * 1e3, f.second_error * 1e3);
        assert!((f.scale / (0.92 / 0.98) - 1.0).abs() < 0.01 && worst < 0.01);
        assert!(f.second_error > 1.5 * f.error);
    }
}
