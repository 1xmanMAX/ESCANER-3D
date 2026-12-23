//! Registro fino entre secciones: ICP punto-a-plano robusto y multirresolución.
//!
//! Ideas tomadas del análisis (docs/analisis/05):
//! - KISS-ICP (`Registration.cpp`, `Threshold.cpp`): núcleo Geman-McClure con escala adaptativa a
//!   partir de la dispersión de los residuos, umbral de correspondencia que se reduce solo.
//! - Open3D (`TransformationEstimationPointToPlane`, `GetInformationMatrixFromPointClouds`):
//!   linealización punto-a-plano y matriz de información 6×6 para el grafo de poses.
//! - Propio: detección de degeneración (pasillos, paredes planas) por bloques de rotación y
//!   traslación, y amortiguación de Levenberg para que una dirección no observable no derive.
//!
//! Convención: busca `T` tal que `T · source ≈ target` (ambos en metros, marco libre).
//! Necesita una pose inicial aproximada: converge desde 6° y 22 cm de error (test), de sobra para
//! ARKit. Sin pose inicial (otra jornada sin relocalizar) hace falta registro global (FPFH), pendiente.

use crate::linalg::symmetric_eigen3;
use crate::pointcloud::PointCloud;
use crate::spatial::HashGrid;
use glam::{DMat3, DMat4, DQuat, DVec3, IVec3, Mat3, Mat4, Vec3};
use rayon::prelude::*;
use rustc_hash::FxHashMap;

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct IcpOptions {
    /// Resolución del nivel más fino (m). Los niveles gruesos usan 4× y 2×.
    pub voxel_size: f32,
    /// Distancia máxima de correspondencia al empezar (m): cubre el error de la pose inicial.
    pub initial_max_distance: f32,
    /// Iteraciones máximas por nivel.
    pub max_iterations: u32,
    /// Número de niveles (1..=3).
    pub levels: u32,
}

impl Default for IcpOptions {
    fn default() -> Self {
        Self { voxel_size: 0.01, initial_max_distance: 0.3, max_iterations: 30, levels: 3 }
    }
}

#[derive(Clone, Debug)]
pub struct IcpResult {
    pub transform: Mat4,
    /// Fracción de puntos de `source` con correspondencia en el nivel fino (≈ solape).
    pub fitness: f32,
    /// RMS de los residuos punto-a-plano de las correspondencias (m).
    pub rmse: f32,
    /// Matriz de información 6×6 (orden ωx ωy ωz tx ty tz), Σ JᵀJ / σ²; para el grafo de poses.
    pub information: [[f64; 6]; 6],
    /// Alguna dirección (rotación o traslación) mal observada: no fiarse de ella.
    pub degenerate: bool,
    /// Cociente λmin/λmax de los bloques de traslación y rotación (1 = perfecto, 0 = degenerado).
    pub conditioning: [f32; 2],
    pub iterations: u32,
}

/// Nube objetivo preparada (normales + rejilla) para un nivel.
struct Target {
    points: Vec<Vec3>,
    normals: Vec<Vec3>,
    grid: HashGrid,
}

fn downsample(points: &[Vec3], voxel: f32) -> Vec<Vec3> {
    let inv = 1.0 / voxel;
    let mut acc: FxHashMap<IVec3, (Vec3, u32)> = FxHashMap::default();
    for p in points {
        let e = acc.entry((*p * inv).floor().as_ivec3()).or_insert((Vec3::ZERO, 0));
        e.0 += *p;
        e.1 += 1;
    }
    acc.into_values().map(|(s, n)| s / n as f32).collect()
}

fn prepare_target(points: &[Vec3], voxel: f32, search_radius: f32) -> Target {
    let mut pc = PointCloud { positions: downsample(points, voxel), ..Default::default() };
    pc.estimate_normals(12, Vec3::ZERO);
    // Celda = radio de búsqueda: cada consulta mira solo las 27 celdas vecinas.
    let grid = HashGrid::new(&pc.positions, search_radius.max(voxel * 2.0));
    Target { points: pc.positions, normals: pc.normals, grid }
}

struct Accum {
    h: [[f64; 6]; 6],
    g: [f64; 6],
    sq: f64,
    count: usize,
}

impl Accum {
    fn zero() -> Self {
        Self { h: [[0.0; 6]; 6], g: [0.0; 6], sq: 0.0, count: 0 }
    }
    fn add(mut self, o: Self) -> Self {
        for i in 0..6 {
            for j in 0..6 {
                self.h[i][j] += o.h[i][j];
            }
            self.g[i] += o.g[i];
        }
        self.sq += o.sq;
        self.count += o.count;
        self
    }
}

/// Correspondencias del estado actual: (punto transformado, normal objetivo, residuo).
fn correspondences(src: &[Vec3], t: &Mat4, tgt: &Target, max_dist: f32) -> Vec<(Vec3, Vec3, f32)> {
    src.par_iter()
        .filter_map(|p| {
            let q = t.transform_point3(*p);
            let (j, _) = tgt.grid.nearest_within(&tgt.points, q, max_dist)?;
            let n = tgt.normals[j as usize];
            Some((q, n, n.dot(q - tgt.points[j as usize])))
        })
        .collect()
}

fn jacobian(p: Vec3, n: Vec3) -> [f64; 6] {
    let c = p.cross(n);
    [c.x as f64, c.y as f64, c.z as f64, n.x as f64, n.y as f64, n.z as f64]
}

fn build(corr: &[(Vec3, Vec3, f32)], kernel: f64) -> Accum {
    corr.par_iter()
        .fold(Accum::zero, |mut a, (p, n, r)| {
            let r = *r as f64;
            // Geman-McClure: w = 1 / (1 + r²/c²)²
            let w = 1.0 / (1.0 + r * r / (kernel * kernel)).powi(2);
            let j = jacobian(*p, *n);
            for i in 0..6 {
                for k in 0..6 {
                    a.h[i][k] += w * j[i] * j[k];
                }
                a.g[i] += w * j[i] * r;
            }
            a.sq += r * r;
            a.count += 1;
            a
        })
        .reduce(Accum::zero, Accum::add)
}

/// Resuelve (H + λ·diag(H)) δ = −g por Cholesky.
fn solve6(h: &[[f64; 6]; 6], g: &[f64; 6]) -> Option<[f64; 6]> {
    let mut a = *h;
    let tr: f64 = (0..6).map(|i| a[i][i]).sum();
    for i in 0..6 {
        a[i][i] += 1e-6 * a[i][i] + 1e-9 * tr;
    }
    let mut l = [[0.0f64; 6]; 6];
    for i in 0..6 {
        for j in 0..=i {
            let s: f64 = a[i][j] - (0..j).map(|k| l[i][k] * l[j][k]).sum::<f64>();
            if i == j {
                if s <= 0.0 {
                    return None;
                }
                l[i][i] = s.sqrt();
            } else {
                l[i][j] = s / l[j][j];
            }
        }
    }
    let mut y = [0.0; 6];
    for i in 0..6 {
        y[i] = (-g[i] - (0..i).map(|k| l[i][k] * y[k]).sum::<f64>()) / l[i][i];
    }
    let mut x = [0.0; 6];
    for i in (0..6).rev() {
        x[i] = (y[i] - (i + 1..6).map(|k| l[k][i] * x[k]).sum::<f64>()) / l[i][i];
    }
    Some(x)
}

fn se3_exp(d: &[f64; 6]) -> DMat4 {
    let rot = DQuat::from_scaled_axis(DVec3::new(d[0], d[1], d[2]));
    DMat4::from_rotation_translation(rot, DVec3::new(d[3], d[4], d[5]))
}

fn median_abs(corr: &[(Vec3, Vec3, f32)]) -> f64 {
    let mut v: Vec<f32> = corr.iter().map(|c| c.2.abs()).collect();
    if v.is_empty() {
        return 0.0;
    }
    let m = v.len() / 2;
    *v.select_nth_unstable_by(m, f32::total_cmp).1 as f64
}

fn conditioning(h: &[[f64; 6]; 6]) -> [f32; 2] {
    let block = |o: usize| {
        let m = Mat3::from_cols_array_2d(&[
            [h[o][o] as f32, h[o + 1][o] as f32, h[o + 2][o] as f32],
            [h[o][o + 1] as f32, h[o + 1][o + 1] as f32, h[o + 2][o + 1] as f32],
            [h[o][o + 2] as f32, h[o + 1][o + 2] as f32, h[o + 2][o + 2] as f32],
        ]);
        let (vals, _) = symmetric_eigen3(m);
        let (lo, hi) = (vals.min_element(), vals.max_element());
        if hi <= 0.0 { 0.0 } else { (lo / hi).max(0.0) }
    };
    [block(3), block(0)]
}

/// Umbral de condicionamiento bajo el que una dirección se considera no observable.
pub const DEGENERATE_RATIO: f32 = 0.02;

pub fn align(source: &[Vec3], target: &[Vec3], initial: Mat4, o: &IcpOptions) -> Option<IcpResult> {
    if source.len() < 10 || target.len() < 10 {
        return None;
    }
    let levels = o.levels.clamp(1, 3);
    // Recorte del objetivo a la zona de la fuente (con margen): en un edificio el objetivo es
    // todo lo escaneado antes y solo importa lo que puede solapar.
    let (mut lo, mut hi) = (Vec3::splat(f32::MAX), Vec3::splat(f32::MIN));
    for p in source {
        let q = initial.transform_point3(*p);
        lo = lo.min(q);
        hi = hi.max(q);
    }
    let margin = Vec3::splat(o.initial_max_distance + 3.0 * o.voxel_size * 4.0);
    let (lo, hi) = (lo - margin, hi + margin);
    let cropped: Vec<Vec3> = target.iter().copied().filter(|p| p.cmpge(lo).all() && p.cmple(hi).all()).collect();
    if cropped.len() < 10 {
        return None;
    }
    let target = &cropped[..];
    let mut t = initial.as_dmat4();
    let mut iterations = 0;
    let mut last = None;

    for level in (0..levels).rev() {
        let voxel = o.voxel_size * (1 << level) as f32;
        let max_dist = (o.initial_max_distance * 0.5f32.powi((levels - 1 - level) as i32)).max(3.0 * voxel);
        let tgt = prepare_target(target, voxel, max_dist);
        let src = downsample(source, voxel);
        // Radio de correspondencia fijo por nivel: se reduce a la mitad en cada nivel más fino.
        // (Reducirlo en cada iteración según los residuos falla: el error punto-a-plano no ve el
        // deslizamiento a lo largo de suelos y paredes, y el radio se cierra antes de que los
        // pocos elementos que fijan esa dirección hayan tirado de la solución.)
        for _ in 0..o.max_iterations {
            iterations += 1;
            let tf = t.as_mat4();
            let corr = correspondences(&src, &tf, &tgt, max_dist);
            if corr.len() < 6 {
                return None;
            }
            // Escala del núcleo: no puede salir solo de la mediana de residuos (MAD), porque la
            // dominan suelo y paredes ya encajados (~2 mm) y convertiría en "atípicos" justo los
            // pocos elementos que fijan la dirección de deslizamiento. Se acota por el radio del
            // nivel (KISS-ICP también la liga al error esperado del movimiento, no a los residuos).
            let sigma = 1.4826 * median_abs(&corr);
            let kernel = (3.0 * sigma).max(max_dist as f64 / 3.0).max(1e-4);
            let acc = build(&corr, kernel);
            let Some(d) = solve6(&acc.h, &acc.g) else { return None };
            t = se3_exp(&d) * t;
            let step = DVec3::new(d[0], d[1], d[2]).length() + DVec3::new(d[3], d[4], d[5]).length();
            if step < 1e-6 {
                break;
            }
        }
        last = Some((tgt, src, voxel));
    }

    // Métricas finales en el nivel fino, sin pesos robustos (información estilo Open3D).
    let (tgt, src, voxel) = last?;
    let tf = t.as_mat4();
    let corr = correspondences(&src, &tf, &tgt, 3.0 * voxel);
    if corr.len() < 6 {
        return None;
    }
    let plain = build(&corr, f64::INFINITY);
    let rmse = (plain.sq / plain.count as f64).sqrt();
    let var = (rmse * rmse).max((voxel as f64 * 0.1).powi(2));
    let mut information = plain.h;
    for row in information.iter_mut() {
        for v in row.iter_mut() {
            *v /= var;
        }
    }
    let cond = conditioning(&plain.h);
    Some(IcpResult {
        transform: tf,
        fitness: corr.len() as f32 / src.len() as f32,
        rmse: rmse as f32,
        information,
        degenerate: cond[0] < DEGENERATE_RATIO || cond[1] < DEGENERATE_RATIO,
        conditioning: cond,
        iterations,
    })
}

/// Diferencia entre dos transformaciones: (ángulo en grados, traslación en m).
pub fn transform_error(a: Mat4, b: Mat4) -> (f32, f32) {
    let d = a.as_dmat4().inverse() * b.as_dmat4();
    let r = DMat3::from_mat4(d);
    let angle = ((r.x_axis.x + r.y_axis.y + r.z_axis.z - 1.0) / 2.0).clamp(-1.0, 1.0).acos();
    (angle.to_degrees() as f32, d.w_axis.truncate().length() as f32)
}

#[cfg(test)]
mod tests {
    use super::*;

    struct Lcg(u64);
    impl Lcg {
        fn f(&mut self) -> f32 {
            self.0 = self.0.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
            ((self.0 >> 40) as f32) / (1u64 << 24) as f32
        }
    }

    /// Habitación 6×2,5×4 m con muebles: suelo, paredes, una caja y una esfera (y arriba).
    fn room(rng: &mut Lcg, step: f32, noise: f32) -> Vec<Vec3> {
        let mut pts = Vec::new();
        let mut plane = |o: Vec3, u: Vec3, v: Vec3, nu: f32, nv: f32, pts: &mut Vec<Vec3>| {
            let n = u.cross(v).normalize();
            let (mut a, mut b) = (0.0, 0.0);
            while a < nu {
                while b < nv {
                    pts.push(o + u * a + v * b + n * (rng.f() - 0.5) * 2.0 * noise);
                    b += step;
                }
                b = 0.0;
                a += step;
            }
        };
        plane(Vec3::ZERO, Vec3::X, Vec3::Z, 6.0, 4.0, &mut pts); // suelo
        plane(Vec3::ZERO, Vec3::X, Vec3::Y, 6.0, 2.5, &mut pts); // pared z=0
        plane(Vec3::ZERO, Vec3::Z, Vec3::Y, 4.0, 2.5, &mut pts); // pared x=0
        plane(Vec3::new(6.0, 0.0, 0.0), Vec3::Z, Vec3::Y, 4.0, 2.5, &mut pts); // pared x=6
        // Dos cajas completas (tapa y 4 caras) dentro de la zona común.
        for (b, s) in [(Vec3::new(2.0, 0.0, 1.5), Vec3::new(0.8, 0.7, 0.5)), (Vec3::new(3.6, 0.0, 0.4), Vec3::new(0.4, 1.1, 0.6))] {
            plane(b + Vec3::Y * s.y, Vec3::X, Vec3::Z, s.x, s.z, &mut pts);
            plane(b, Vec3::X, Vec3::Y, s.x, s.y, &mut pts);
            plane(b + Vec3::Z * s.z, Vec3::X, Vec3::Y, s.x, s.y, &mut pts);
            plane(b, Vec3::Z, Vec3::Y, s.z, s.y, &mut pts);
            plane(b + Vec3::X * s.x, Vec3::Z, Vec3::Y, s.z, s.y, &mut pts);
        }
        // Esfera r=0,4 en (3.0, 0.4, 2.8), también en la zona común
        for i in 0..4000 {
            let (u, v) = (rng.f() * 2.0 - 1.0, rng.f() * std::f32::consts::TAU);
            let s = (1.0 - u * u).sqrt();
            let d = Vec3::new(s * v.cos(), u, s * v.sin());
            let _ = i;
            pts.push(Vec3::new(3.0, 0.4, 2.8) + d * (0.4 + (rng.f() - 0.5) * 2.0 * noise));
        }
        pts
    }

    #[test]
    fn aligns_overlapping_sections() {
        let mut rng = Lcg(7);
        let truth = Mat4::from_rotation_translation(
            // Bastante peor que el error típico de ARKit entre secciones (unos grados y ~10 cm).
            glam::Quat::from_euler(glam::EulerRot::YXZ, 6f32.to_radians(), 1.5f32.to_radians(), -1f32.to_radians()),
            Vec3::new(0.18, -0.05, 0.12),
        );
        // Sección A (objetivo): x < 4,5. Sección B (fuente): x > 1,5, en su propio marco.
        let tgt: Vec<Vec3> = room(&mut rng, 0.02, 0.002).into_iter().filter(|p| p.x < 4.5).collect();
        let inv = truth.inverse();
        let src: Vec<Vec3> =
            room(&mut rng, 0.02, 0.002).into_iter().filter(|p| p.x > 1.5).map(|p| inv.transform_point3(p)).collect();
        let r = align(&src, &tgt, Mat4::IDENTITY, &IcpOptions::default()).expect("icp");
        let (deg, m) = transform_error(r.transform, truth);
        assert!(deg < 0.05 && m < 0.002, "error {deg}° {m} m, {r:?}");
        assert!(!r.degenerate, "{:?}", r.conditioning);
        assert!(r.fitness > 0.4 && r.rmse < 0.004, "fitness {} rmse {}", r.fitness, r.rmse);
    }

    #[test]
    fn detects_corridor_degeneracy() {
        // Dos paredes paralelas y suelo sin rasgos a lo largo de x: la traslación en x no se observa.
        let mut pts = Vec::new();
        let mut x = 0.0;
        while x < 8.0 {
            let mut y = 0.0;
            while y < 2.5 {
                pts.push(Vec3::new(x, y, 0.0));
                pts.push(Vec3::new(x, y, 1.5));
                y += 0.03;
            }
            let mut z = 0.0;
            while z < 1.5 {
                pts.push(Vec3::new(x, 0.0, z));
                z += 0.03;
            }
            x += 0.03;
        }
        let r = align(&pts, &pts, Mat4::IDENTITY, &IcpOptions { voxel_size: 0.03, ..Default::default() }).unwrap();
        assert!(r.degenerate, "{:?}", r.conditioning);
        assert!(r.conditioning[0] < DEGENERATE_RATIO);
    }
}
