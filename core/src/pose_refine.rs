//! Corrige la pose de cada fotograma contra el modelo ya fusionado, antes de fundirlo.
//!
//! La distancia guardada en el TSDF ya dice cuánto se aparta cada punto de la superficie, así que no hace falta trazar rayos
//! ni buscar vecinos: se minimiza directamente (Bylow et al., «Real-Time Camera Tracking and 3D Reconstruction Using
//! Signed Distance Functions», RSS 2013). Ante una pared lisa, los desplazamientos que no se pueden observar se dejan como los da
//! ARKit (Zhang, Kaess y Singh, «On Degeneracy of Optimization-based State Estimation Problems», ICRA 2016).

use crate::tsdf::{weigh, DepthFrame, NearBlock, TsdfVolume, WeighedPixel};
use glam::{IVec3, Mat4, Quat, Vec3};
use rayon::prelude::*;

#[derive(Clone, Copy, Debug)]
pub struct RefineOptions {
    /// Puntos del fotograma que se usan, aproximadamente.
    pub points: usize,
    pub iterations: usize,
    /// Parte mínima de los puntos que debe caer cerca de la superficie ya fusionada.
    pub min_overlap: f32,
    /// Observabilidad (0–1) por debajo de la cual una dirección no se toca.
    pub min_observability: f32,
    /// Fuerza con la que se tira hacia la pose de ARKit (0 = ninguna). Sin ella, el error por zonas del LiDAR empuja siempre un
    /// poco y la corrección se acumula sin límite.
    pub prior: f32,
    /// Resistencia a cambiar la corrección de un fotograma al siguiente: promedia el ruido de cada foto sin impedir, como `prior`,
    /// que la corrección llegue a donde tiene que llegar.
    pub inertia: f32,
    /// Desvío medido (m) a partir del cual se empieza a corregir (0 = siempre). Hasta entonces se funde con la pose de ARKit: así el
    /// modelo no hereda el temblor de cada medida, que si no se va acumulando.
    pub gate: f32,
    /// Reparto entre orientaciones, de 0 (cada punto cuenta igual) a 1 (cada orientación cuenta igual). Un objeto sobre una mesa ocupa
    /// un pequeño porcentaje de la imagen, y sin esto la mesa, que no dice nada de los desplazamientos de lado, lo tapa
    /// (Rusinkiewicz y Levoy, «Efficient Variants of the ICP Algorithm», 3DIM 2001).
    pub balance: f32,
    /// Tope de la corrección acumulada respecto a ARKit; más allá se desconfía y no se corrige.
    pub max_translation: f32,
    pub max_rotation_deg: f32,
}

impl RefineOptions {
    /// Un objeto rodeado de cerca (examples/balde.rs).
    pub fn object() -> Self {
        Self { balance: 1.0, inertia: 2.0, gate: 0.002, ..Self::default() }
    }
}

impl Default for RefineOptions {
    fn default() -> Self {
        Self { points: 3000, iterations: 6, min_overlap: 0.4, min_observability: 0.01, prior: 0.003, inertia: 1.0, gate: 0.0, balance: 0.0, max_translation: 0.10, max_rotation_deg: 4.0 }
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct RefineReport {
    /// 1 si se ha corregido la pose.
    pub applied: bool,
    /// Parte de los puntos que cae cerca del modelo.
    pub overlap: f32,
    /// Distancia media de esos puntos a la superficie, antes y después (m).
    pub before: f32,
    pub after: f32,
    /// De 0 a 6: direcciones que la escena no permite corregir (pared lisa: 3).
    pub free_directions: u32,
}

/// Lleva la corrección de un fotograma al siguiente: la deriva es lenta.
#[derive(Clone, Debug)]
pub struct PoseRefiner {
    pub options: RefineOptions,
    /// Mundo de ARKit → mundo del modelo. Es la que se aplica.
    pub correction: Mat4,
    /// La que se mide. Igual que `correction` una vez que supera `RefineOptions::gate`.
    estimate: Mat4,
}

impl Default for PoseRefiner {
    fn default() -> Self {
        Self { options: RefineOptions::default(), correction: Mat4::IDENTITY, estimate: Mat4::IDENTITY }
    }
}

impl PoseRefiner {
    /// Olvida la corrección, no los ajustes.
    pub fn reset(&mut self) {
        (self.correction, self.estimate) = (Mat4::IDENTITY, Mat4::IDENTITY);
    }

    /// Actualiza `correction` y devuelve la pose cámara→modelo con la que fundir `f`.
    pub fn refine(&mut self, vol: &TsdfVolume, f: &DepthFrame) -> (Mat4, RefineReport) {
        let start = self.estimate * f.cam_to_world;
        let current = self.correction * f.cam_to_world;
        let Some((delta, deviation, report)) = align(vol, f, start, self.estimate, &self.options) else { return (current, RefineReport::default()) };
        let next = delta * self.estimate;
        // Corrección en el sitio donde está la cámara, no en el origen del mundo.
        let eye = f.cam_to_world.w_axis.truncate();
        let moved = next.transform_point3(eye).distance(eye);
        let turned = Quat::from_mat4(&next).to_axis_angle().1;
        let turned = turned.min(std::f32::consts::TAU - turned).to_degrees();
        if !report.applied || moved > self.options.max_translation || turned > self.options.max_rotation_deg {
            return (current, RefineReport { applied: false, ..report });
        }
        let (_, r, t) = next.to_scale_rotation_translation();
        self.estimate = Mat4::from_rotation_translation(r.normalize(), t);
        // Una vez que se corrige, se sigue corrigiendo: el modelo ya no está en el marco de ARKit.
        if self.correction == Mat4::IDENTITY && deviation < self.options.gate {
            return (f.cam_to_world, RefineReport { applied: false, ..report });
        }
        self.correction = self.estimate;
        (self.correction * f.cam_to_world, report)
    }
}

/// Distancia a la superficie (m) y hacia dónde crece, interpoladas entre 8 vóxeles.
fn distance(near: &mut NearBlock, p: Vec3, voxel: f32, truncation: f32) -> Option<(f32, Vec3)> {
    let q = p / voxel - 0.5;
    let base = q.floor();
    let f = q - base;
    let mut c = [0f32; 8];
    for (k, c) in c.iter_mut().enumerate() {
        let (d, w) = near.get(base.as_ivec3() + IVec3::new(k as i32 & 1, (k as i32 >> 1) & 1, k as i32 >> 2))?;
        if w < 0.5 || d.abs() > 0.98 {
            return None;
        }
        *c = d;
    }
    let mix = |a: f32, b: f32, t: f32| a + (b - a) * t;
    let x = [mix(c[0], c[1], f.x), mix(c[2], c[3], f.x), mix(c[4], c[5], f.x), mix(c[6], c[7], f.x)];
    let y = [mix(x[0], x[1], f.y), mix(x[2], x[3], f.y)];
    let gx = mix(mix(c[1] - c[0], c[3] - c[2], f.y), mix(c[5] - c[4], c[7] - c[6], f.y), f.z);
    let gy = mix(x[1] - x[0], x[3] - x[2], f.z);
    let g = Vec3::new(gx, gy, y[1] - y[0]);
    let n = g.length();
    // Con distancias a lo largo del rayo el gradiente no mide 1: dividir por él da la distancia real.
    let scale = (n * truncation / voxel).clamp(0.5, 2.0);
    (n > 1e-6).then(|| (mix(y[0], y[1], f.z) * truncation / scale, g / n))
}

/// Distancia a la cara que mira a la cámara, que está hacia `view`.
///
/// Un punto que con el ruido cae detrás de la superficie puede no tener ahí distancia guardada o
/// estar más cerca de la otra cara de una pared fina. Descartarlo dejaría solo los que caen delante, y todos empujarían la pose
/// hacia el mismo lado: se busca desde más cerca de la cámara y se descuenta lo andado.
pub(crate) fn facing_surface(near: &mut NearBlock, q: Vec3, view: Vec3, voxel: f32, truncation: f32) -> Option<(f32, Vec3)> {
    let steps = (truncation / voxel) as i32;
    (0..=steps).find_map(|k| {
        let back = k as f32 * voxel;
        let (d, n) = distance(near, q + view * back, voxel, truncation)?;
        let cos = n.dot(view);
        (cos > 0.2).then_some((d - back * cos, n))
    })
}

struct Step {
    h: [[f64; 6]; 6],
    g: [f64; 6],
    weight: f64,
    abs: f64,
    hits: usize,
}

/// (movimiento que falta, desvío total respecto a ARKit en metros, medidas)
fn align(vol: &TsdfVolume, f: &DepthFrame, start: Mat4, correction: Mat4, o: &RefineOptions) -> Option<(Mat4, f32, RefineReport)> {
    let (vs, tr) = (vol.params.voxel_size, vol.params.truncation);
    let px = weigh(f, vol.depth_offset, (vol.params.min_depth, vol.params.max_depth), &vol.options);
    let step = ((f.width * f.height) as f32 / o.points as f32).sqrt().max(1.0) as usize;
    let mut pts: Vec<(Vec3, f32)> = (step / 2..f.height)
        .step_by(step)
        .flat_map(|v| (step / 2..f.width).step_by(step).map(move |u| (u, v)))
        .filter_map(|(u, v)| {
            let WeighedPixel { depth, weight, .. } = px[v * f.width + u];
            (weight > 0.0).then(|| (start.transform_point3(f.intrinsics.unproject(u as f32 + 0.5, v as f32 + 0.5, depth)), weight))
        })
        .collect();
    if pts.len() < 200 {
        return None;
    }
    // Giros alrededor del centro de los puntos y en metros, para que las seis incógnitas sean comparables.
    let centre = pts.iter().map(|p| p.0).sum::<Vec3>() / pts.len() as f32;
    let radius = (pts.iter().map(|p| p.0.distance_squared(centre)).sum::<f32>() / pts.len() as f32).sqrt().max(0.05);
    let eye = start.w_axis.truncate();
    if o.balance > 0.0 {
        // Cuántos puntos hay de cada orientación (26 direcciones); los que no caen en el modelo no cuentan.
        let bin: Vec<Option<u8>> = pts
            .par_iter()
            .with_min_len(256)
            .map_init(|| NearBlock::new(vol), |near, (p, _)| {
                let n = facing_surface(near, *p, (eye - *p).normalize_or_zero(), vs, tr)?.1;
                let c = (n * 1.3).round().as_ivec3() + 1;
                Some((c.x + 3 * c.y + 9 * c.z) as u8)
            })
            .collect();
        let mut count = [0f32; 27];
        bin.iter().flatten().for_each(|b| count[*b as usize] += 1.0);
        let all: f32 = count.iter().sum();
        for ((_, w), b) in pts.iter_mut().zip(&bin) {
            if let Some(b) = b {
                *w *= (count[*b as usize] / all).max(0.01).powf(-o.balance);
            }
        }
    }
    let measure = |t: &Mat4, kernel: f32| -> Step {
        pts.par_chunks(256)
            .map(|chunk| {
                let mut near = NearBlock::new(vol);
                let mut s = Step { h: [[0.0; 6]; 6], g: [0.0; 6], weight: 0.0, abs: 0.0, hits: 0 };
                for (p, w) in chunk {
                    let q = t.transform_point3(*p);
                    let Some((d, n)) = facing_surface(&mut near, q, (eye - q).normalize_or_zero(), vs, tr) else { continue };
                    let w = *w * (1.0 + (d / kernel).powi(2)).powi(-2);
                    let c = ((q - centre) / radius).cross(n);
                    let j = [c.x, c.y, c.z, n.x, n.y, n.z];
                    for a in 0..6 {
                        for b in 0..6 {
                            s.h[a][b] += (w * j[a] * j[b]) as f64;
                        }
                        s.g[a] += (w * j[a] * d) as f64;
                    }
                    s.weight += w as f64;
                    s.abs += d.abs() as f64;
                    s.hits += 1;
                }
                s
            })
            .reduce(
                || Step { h: [[0.0; 6]; 6], g: [0.0; 6], weight: 0.0, abs: 0.0, hits: 0 },
                |mut a, b| {
                    for i in 0..6 {
                        for j in 0..6 {
                            a.h[i][j] += b.h[i][j];
                        }
                        a.g[i] += b.g[i];
                    }
                    a.weight += b.weight;
                    a.abs += b.abs;
                    a.hits += b.hits;
                    a
                },
            )
    };
    let mut t = Mat4::IDENTITY;
    // Lo que ya se aparta de ARKit, medido en ese mismo centro.
    let shift = centre - correction.inverse().transform_point3(centre);
    let turn = Quat::from_mat4(&correction).to_scaled_axis() * radius;
    let mut total = [turn.x, turn.y, turn.z, shift.x, shift.y, shift.z].map(f64::from);
    let before = total;
    let mut report = RefineReport::default();
    for it in 0..=o.iterations {
        let s = measure(&t, if it < 2 { 0.02 } else { 0.01 });
        let overlap = s.hits as f32 / pts.len() as f32;
        if overlap < o.min_overlap {
            return Some((Mat4::IDENTITY, 0.0, RefineReport { applied: false, overlap, ..report }));
        }
        let mean = (s.abs / s.hits as f64) as f32;
        if it == 0 {
            report = RefineReport { applied: true, overlap, before: mean, after: mean, free_directions: 0 };
        }
        report.after = mean;
        if it == o.iterations {
            break;
        }
        let mut h = s.h;
        h.iter_mut().flatten().for_each(|x| *x /= s.weight);
        let (values, vectors) = eigen6(h);
        let mut x = [0f64; 6];
        report.free_directions = 0;
        for k in 0..6 {
            if values[k] < o.min_observability as f64 {
                report.free_directions += 1;
                continue;
            }
            let along: f64 = (0..6).map(|i| vectors[i][k] * (-s.g[i] / s.weight - o.prior as f64 * total[i] - o.inertia as f64 * (total[i] - before[i]))).sum();
            (0..6).for_each(|i| x[i] += vectors[i][k] * along / (values[k] + (o.prior + o.inertia) as f64));
        }
        (0..6).for_each(|i| total[i] += x[i]);
        let turn = Vec3::new(x[0] as f32, x[1] as f32, x[2] as f32) / radius;
        let shift = Vec3::new(x[3] as f32, x[4] as f32, x[5] as f32);
        t = Mat4::from_translation(centre + shift) * Mat4::from_quat(Quat::from_scaled_axis(turn)) * Mat4::from_translation(-centre) * t;
        if x.iter().map(|v| v * v).sum::<f64>().sqrt() < 2e-5 {
            break;
        }
    }
    if report.after > report.before {
        report.applied = false;
    }
    Some((t, total.iter().map(|v| v * v).sum::<f64>().sqrt() as f32, report))
}

/// Valores y vectores propios (en columnas) de una matriz simétrica 6×6, por rotaciones de Jacobi.
fn eigen6(mut a: [[f64; 6]; 6]) -> ([f64; 6], [[f64; 6]; 6]) {
    let mut v = std::array::from_fn(|i| std::array::from_fn(|j| f64::from(i == j)));
    for _ in 0..12 {
        for p in 0..6 {
            for q in p + 1..6 {
                if a[p][q].abs() < 1e-14 {
                    continue;
                }
                let theta = (a[q][q] - a[p][p]) / (2.0 * a[p][q]);
                let t = if theta >= 0.0 { 1.0 } else { -1.0 } / (theta.abs() + (theta * theta + 1.0).sqrt());
                let c = 1.0 / (t * t + 1.0).sqrt();
                let s = t * c;
                for row in a.iter_mut().chain(v.iter_mut()) {
                    (row[p], row[q]) = (c * row[p] - s * row[q], s * row[p] + c * row[q]);
                }
                for k in 0..6 {
                    (a[p][k], a[q][k]) = (c * a[p][k] - s * a[q][k], s * a[p][k] + c * a[q][k]);
                }
            }
        }
    }
    (std::array::from_fn(|i| a[i][i]), v)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::camera::Intrinsics;
    use crate::tsdf::TsdfParams;

    const K: Intrinsics = Intrinsics { fx: 212.0, fy: 212.0, cx: 128.0, cy: 96.0 };

    /// Profundidad de lo más cercano entre varios planos (normal, distancia al origen), vista desde `pose`.
    fn view(planes: &[(Vec3, f32)], pose: Mat4) -> Vec<f32> {
        let eye = pose.w_axis.truncate();
        (0..256 * 192)
            .map(|i| {
                let ray = pose.transform_vector3(K.unproject((i % 256) as f32 + 0.5, (i / 256) as f32 + 0.5, 1.0));
                planes.iter().map(|(n, d)| (d - n.dot(eye)) / n.dot(ray)).filter(|z| *z > 0.0).fold(f32::MAX, f32::min)
            })
            .collect()
    }

    fn frame(depth: &[f32], pose: Mat4) -> DepthFrame<'_> {
        DepthFrame { depth, width: 256, height: 192, stride: 256, confidence: None, min_confidence: 0, intrinsics: K, cam_to_world: pose, color: None }
    }

    fn scan(planes: &[(Vec3, f32)]) -> TsdfVolume {
        let mut vol = TsdfVolume::new(TsdfParams::default());
        let d = view(planes, Mat4::IDENTITY);
        (0..5).for_each(|_| _ = vol.integrate(&frame(&d, Mat4::IDENTITY)));
        vol
    }

    #[test]
    fn recovers_drift_in_a_corner() {
        // Dos paredes y suelo: se observan las seis direcciones.
        let planes = [(Vec3::new(0.6, 0.0, 0.8), 1.4), (Vec3::new(-0.8, 0.0, 0.6), 1.2), (Vec3::Y, 0.4)];
        let vol = scan(&planes);
        let real = Mat4::from_rotation_translation(Quat::from_rotation_y(0.03), Vec3::new(0.02, -0.01, 0.03));
        let depth = view(&planes, real);
        let drift = Mat4::from_rotation_translation(Quat::from_scaled_axis(Vec3::new(0.004, -0.005, 0.003)), Vec3::new(0.012, 0.008, -0.01));
        let mut r = PoseRefiner { options: RefineOptions { prior: 0.0, inertia: 0.0, ..Default::default() }, ..Default::default() };
        let (pose, rep) = r.refine(&vol, &frame(&depth, drift * real));
        assert!(rep.applied && rep.free_directions == 0 && rep.after < 0.3 * rep.before, "{rep:?}");
        let left = pose.w_axis.truncate().distance(real.w_axis.truncate());
        assert!(left < 0.003, "queda {left} m de {}", (drift * real).w_axis.truncate().distance(real.w_axis.truncate()));
    }

    #[test]
    fn blank_wall_only_fixes_what_it_shows() {
        let wall = [(Vec3::Z, 1.0)];
        let vol = scan(&wall);
        let depth = view(&wall, Mat4::IDENTITY);
        // 1 cm hacia la pared (se ve) y 1 cm de lado (no se puede ver).
        let mut r = PoseRefiner { options: RefineOptions { prior: 0.0, inertia: 0.0, ..Default::default() }, ..Default::default() };
        let (pose, rep) = r.refine(&vol, &frame(&depth, Mat4::from_translation(Vec3::new(0.01, 0.0, 0.01))));
        assert_eq!(rep.free_directions, 3, "{rep:?}");
        assert!(rep.applied && pose.w_axis.z.abs() < 0.002 && (pose.w_axis.x - 0.01).abs() < 0.001, "{pose:?} {rep:?}");
    }

    #[test]
    fn unknown_place_keeps_the_arkit_pose() {
        let vol = scan(&[(Vec3::Z, 1.0)]);
        let depth = view(&[(Vec3::Z, 3.0)], Mat4::IDENTITY);
        let pose = Mat4::from_translation(Vec3::X);
        assert_eq!(PoseRefiner::default().refine(&vol, &frame(&depth, pose)).0, pose);
    }

    #[test]
    fn noisy_frames_do_not_push_a_thin_object_away() {
        // Tablero de 2 mm mirado de frente, por delante y por detrás, con poses exactas y ruido suave distinto en cada foto. Con el
        // modelo de una sola cara el ruido empujaba siempre hacia el mismo lado.
        let side = |back: bool| if back { Mat4::from_rotation_translation(Quat::from_rotation_y(std::f32::consts::PI), Vec3::Z * 1.202) } else { Mat4::IDENTITY };
        let mut vol = TsdfVolume::new(TsdfParams { voxel_size: 0.005, truncation: 0.02, max_weight: 128.0, ..Default::default() });
        vol.options = crate::tsdf::FusionOptions::object();
        let mut r = PoseRefiner { options: RefineOptions::object(), ..Default::default() };
        let mut worst = 0f32;
        for i in 0..160 {
            let (pose, phase) = (side(i >= 80), i as f32 * 2.4);
            let depth: Vec<f32> = (0..256 * 192).map(|p| 0.6 + 0.004 * ((p % 256) as f32 * 0.05 + (p / 256) as f32 * 0.03 + phase).sin()).collect();
            let mut f = frame(&depth, pose);
            f.cam_to_world = r.refine(&vol, &f).0;
            worst = worst.max((f.cam_to_world.w_axis.z - pose.w_axis.z).abs());
            vol.integrate(&f);
        }
        assert!(worst < 0.004, "{worst}");
        // Quedan las dos caras, cada una mirando a su lado.
        let m = crate::surface_nets::extract_mesh(&vol, 0.5);
        let mid = |p: &[f32; 3]| p[0].abs() < 0.2 && p[1].abs() < 0.15;
        for (sign, z) in [(-1.0, 0.6), (1.0, 0.602)] {
            let face: Vec<f32> = m.positions.iter().zip(&m.normals).filter(|(p, n)| mid(p) && n[2] * sign > 0.7).map(|(p, _)| p[2]).collect();
            let mean = face.iter().sum::<f32>() / face.len().max(1) as f32;
            assert!(face.len() > 4000 && (mean - z).abs() < 0.007, "{sign}: {} en {mean}", face.len());
        }
    }
}
