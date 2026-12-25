//! ¿Aplana `planos` lo que es curvo? Baldes, cilindros y esferas de 8 cm a 1 m de radio, y mesas y cajas que sí debe aplanar,
//! escaneados con ruido suave por zonas y deriva, a 5 y 10 mm de vóxel.
//!   cargo run --release --example aplanado
use escaner_core::{camera::Intrinsics, planos, surface_nets::extract_mesh, tsdf::*};
use glam::{Mat4, Vec3, vec3};
use rayon::prelude::*;
use std::f32::consts::TAU;

#[derive(Clone, Copy, Debug)]
enum Forma {
    /// Radio abajo y arriba, y altura: pared fina abierta por arriba.
    Balde(f32, f32, f32),
    Cilindro(f32, f32),
    Esfera(f32),
    /// Semilados y altura.
    Caja(f32, f32, f32),
}
use Forma::*;

impl Forma {
    fn sdf(self, p: Vec3) -> f32 {
        let r = p.truncate().length();
        match self {
            Balde(a, b, h) => {
                let k = (1.0 + ((b - a) / h).powi(2)).sqrt();
                let d = r - (a + (b - a) * p.z / h);
                (d / k).max(-(d + 0.002) / k).max(p.z - h).max(-p.z).min(d.max(p.z - 0.002).max(-p.z))
            }
            Cilindro(a, h) => (r - a).max(p.z - h),
            Esfera(a) => (p - vec3(0., 0., a * 0.8)).length() - a,
            Caja(x, y, h) => (p.x.abs() - x).max(p.y.abs() - y).max(p.z - h),
        }
    }
    fn tam(self) -> (f32, f32) {
        match self { Balde(_, b, h) => (b, h), Cilindro(a, h) => (a, h), Esfera(a) => (a, a * 1.8), Caja(x, y, h) => (x.hypot(y), h) }
    }
}

struct Rng(u64);
impl Rng {
    fn u(&mut self) -> f32 {
        self.0 ^= self.0 << 13; self.0 ^= self.0 >> 7; self.0 ^= self.0 << 17;
        (self.0 >> 40) as f32 / (1u64 << 24) as f32
    }
    fn g(&mut self) -> f32 { (0..12).map(|_| self.u()).sum::<f32>() - 6.0 }
}

fn main() {
    let (w, h) = (256usize, 192usize);
    let k = Intrinsics { fx: 193.0, fy: 193.0, cx: 128.0, cy: 96.0 };
    println!("{:<30} {:>5} {:>7} | {:>13} | {:>13} | {:>9}", "forma", "vóxel", "deriva", "antes med/p95", "plana med/p95", "movido p95");
    let formas = [
        Balde(0.11, 0.15, 0.28), Balde(0.15, 0.15, 0.4), Cilindro(0.08, 0.25), Cilindro(0.15, 0.3), Cilindro(0.3, 0.5), Cilindro(0.6, 0.8), Cilindro(1.0, 1.0),
        Esfera(0.08), Esfera(0.15), Esfera(0.3), Esfera(0.6), Esfera(1.0),
        Caja(0.05, 0.08, 0.12), Caja(0.15, 0.2, 0.3), Caja(0.5, 0.35, 0.7),
    ];
    let filtro = std::env::args().nth(1).unwrap_or_default();
    for f in formas.into_iter().filter(|f| format!("{f:?}").contains(&filtro)) {
        let (r, alto) = f.tam();
        let anillo = |n: usize, d: f32, z: f32| (0..n).map(move |i| { let a = i as f32 * TAU / n as f32; (vec3(a.cos() * d, a.sin() * d, z), vec3(0., 0., alto * 0.5)) });
        let vistas: Vec<Mat4> = anillo(60, r * 1.6 + 0.45, alto * 0.6 + 0.1).chain(anillo(40, r + 0.35, alto + 0.35)).map(|(e, c)| {
            let z = (c - e).normalize();
            let x = z.cross(Vec3::Z).normalize();
            Mat4::from_cols(x.extend(0.), z.cross(x).extend(0.), z.extend(0.), e.extend(1.))
        }).collect();
        let sdf = |p: Vec3| f.sdf(p).min(p.z);
        let depth: Vec<Vec<f32>> = vistas.par_iter().map(|p| (0..w * h).map(|i| {
            let d = k.unproject((i % w) as f32 + 0.5, (i / w) as f32 + 0.5, 1.0);
            let (o, u) = (p.w_axis.truncate(), p.transform_vector3(d / d.length()));
            let mut t = 0.05;
            for _ in 0..300 {
                let s = sdf(o + u * t);
                if s < 5e-5 { return t / d.length(); }
                t += s * 0.95;
                if t > 4.0 { break; }
            }
            0.0
        }).collect()).collect();
        for voxel in [0.005, 0.01] {
            for deriva in [0.0, 0.01] {
                let mut v = TsdfVolume::new(TsdfParams { voxel_size: voxel, truncation: (4.0 * voxel).max(0.015), min_depth: 0.15, max_depth: 4.0, max_weight: 128.0 });
                let mut rng = Rng(88172645463325252);
                for (i, pose) in vistas.iter().enumerate() {
                    let (a, b, ph) = (rng.u() * 0.1, rng.u() * 0.1, rng.u() * TAU);
                    let d: Vec<f32> = depth[i].iter().enumerate().map(|(j, z)| if *z <= 0.0 { 0.0 } else {
                        z + 0.0067 * z * ((a * (j % w) as f32 + b * (j / w) as f32 + ph).sin() + 0.5 * rng.g())
                    }).collect();
                    let s = i as f32 / vistas.len() as f32 * deriva;
                    v.integrate(&DepthFrame { depth: &d, width: w, height: h, stride: w, confidence: None, min_confidence: 0, intrinsics: k,
                        cam_to_world: Mat4::from_translation(vec3(s, -s * 0.6, s * 0.3)) * Mat4::from_rotation_z(s * 1.5) * *pose, color: None });
                }
                let mut m = extract_mesh(&v, 0.5);
                m.taubin_smooth(3, 0.5, -0.53);
                let antes = m.positions.clone();
                let planos = planos::aplanar(&mut m, planos::ParamsPlanos { tolerancia: 0.006, ..Default::default() });
                // Solo el objeto: el suelo y el rincón donde se apoya, aparte.
                let sel: Vec<usize> = (0..antes.len()).filter(|&i| { let p = Vec3::from(antes[i]); p.z > 0.03 && f.sdf(p).abs() < 0.03 }).collect();
                let est = |g: &dyn Fn(usize) -> f32| {
                    let mut e: Vec<f32> = sel.iter().map(|&i| g(i) * 1e3).collect();
                    e.sort_by(f32::total_cmp);
                    (e.iter().sum::<f32>() / e.len().max(1) as f32, e.get(e.len() * 95 / 100).copied().unwrap_or(0.0))
                };
                let a = est(&|i| sdf(Vec3::from(antes[i])).abs());
                let b = est(&|i| sdf(Vec3::from(m.positions[i])).abs());
                let mv = est(&|i| Vec3::from(m.positions[i]).distance(Vec3::from(antes[i])));
                println!("{:<30} {:>5} {:>7} | {:>6.2} {:>6.2} | {:>6.2} {:>6.2} | {:>9.2} | {} planos", format!("{f:?}"), voxel * 1e3, deriva * 1e3, a.0, a.1, b.0, b.1, mv.1, planos.len());
            }
        }
    }
}
