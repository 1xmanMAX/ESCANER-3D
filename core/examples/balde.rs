//! Balde sintético (Ø22–30 cm, 28 de alto, pared de 2 mm) escaneado por fuera y por dentro, con deriva de ARKit y ruido
//! suave por zonas. Mide si sale redondo. Idea: prueba real de un usuario al que le salió deformado.
//!   cargo run --release --example balde
use escaner_core::{camera::Intrinsics, planos, pose_refine::PoseRefiner, surface_nets::extract_mesh, tsdf::*};
use glam::{Mat4, Vec3, vec3};
use rayon::prelude::*;
use std::f32::consts::{PI, TAU};

const H: f32 = 0.28;
const WALL: f32 = 0.002;
fn radius(z: f32) -> f32 { 0.11 + 0.04 * z / H }

fn sdf(p: Vec3) -> f32 {
    let (r, k) = (p.truncate().length(), (1.0 + (0.04f32 / H).powi(2)).sqrt());
    let wall = ((r - radius(p.z)) / k).max(-((r - radius(p.z) + WALL) / k)).max(p.z - H).max(-p.z);
    wall.min((r - radius(p.z)).max(p.z - WALL).max(-p.z)).min(p.z)
}

fn cast(o: Vec3, d: Vec3) -> f32 {
    let mut t = 0.05;
    for _ in 0..400 {
        let s = sdf(o + d * t);
        if s < 2e-5 { return t; }
        t += s * 0.95;
        if t > 4.0 { return 0.0; }
    }
    t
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
    let look = |e: Vec3, c: Vec3| {
        let f = (c - e).normalize();
        let r = f.cross(Vec3::Z).normalize();
        Mat4::from_cols(r.extend(0.), f.cross(r).extend(0.), f.extend(0.), e.extend(1.))
    };
    let ring = |n: usize, r: f32, z: f32| (0..n).map(move |i| { let a = i as f32 * TAU / n as f32; (vec3(a.cos() * r, a.sin() * r, z), vec3(0., 0., 0.14)) });
    // Lejos por fuera, cerca por fuera y por dentro desde arriba.
    let views: Vec<Mat4> = ring(120, 1.3, 0.8).chain(ring(120, 0.45, 0.28)).chain(ring(120, 0.35, 0.65)).map(|(e, c)| look(e, c)).collect();
    let depth: Vec<Vec<f32>> = views.par_iter().map(|p| (0..w * h).map(|i| {
        let d = k.unproject((i % w) as f32 + 0.5, (i / w) as f32 + 0.5, 1.0);
        cast(p.w_axis.truncate(), p.transform_vector3(d / d.length())) / d.length()
    }).collect()).collect();
    println!("{:<46} {:>6} {:>6} {:>7} {:>7} {:>8}", "caso", "media", "p95", "fuera%", "dentro%", "ovalado");
    let run = |name: &str, voxel: f32, o: FusionOptions, prior: Option<f32>, drift: f32, flat: bool| {
        let mut v = TsdfVolume::new(TsdfParams { voxel_size: voxel, truncation: (4.0 * voxel).max(0.015), min_depth: 0.15, max_depth: 4.0, max_weight: 128.0 });
        v.options = o;
        let mut rng = Rng(88172645463325252);
        let mut pr = PoseRefiner::default();
        pr.options.prior = prior.unwrap_or(0.0);
        for (i, truth) in views.iter().enumerate() {
            let (a, b, ph) = (rng.u() * 0.1, rng.u() * 0.1, rng.u() * TAU);
            let d: Vec<f32> = depth[i].iter().enumerate().map(|(j, z)| {
                if *z <= 0.0 { return 0.0; }
                // El error del LiDAR crece con la distancia: 4 mm a 60 cm.
                z + 0.0067 * z * ((a * (j % w) as f32 + b * (j / w) as f32 + ph).sin() + 0.5 * rng.g())
            }).collect();
            let s = i as f32 / views.len() as f32;
            let off = Mat4::from_translation(vec3(drift * s, -drift * 0.6 * s, drift * 0.3 * s)) * Mat4::from_rotation_z(drift * s * 1.5);
            let mut f = DepthFrame { depth: &d, width: w, height: h, stride: w, confidence: None, min_confidence: 0, intrinsics: k, cam_to_world: off * *truth, color: None };
            if prior.is_some() { f.cam_to_world = pr.refine(&v, &f).0; }
            v.integrate(&f);
        }
        let mut m = extract_mesh(&v, 0.5);
        m.taubin_smooth(3, 0.5, -0.53);
        if flat { planos::aplanar(&mut m, Default::default()); }
        let near = |p: &Vec3| p.z > 0.03 && p.z < 0.32 && p.truncate().length() < 0.21;
        let slope = (1.0 + (0.04f32 / H).powi(2)).sqrt();
        let mut e: Vec<f32> = m.positions.iter().map(|p| Vec3::from(*p)).filter(near).map(|p| {
            let r = p.truncate().length() - radius(p.z);
            if p.z > H { sdf(p).abs() } else { r.abs().min((r + WALL).abs()) / slope }
        }).collect();
        e.sort_by(f32::total_cmp);
        let surf: Vec<(Vec3, Vec3)> = m.positions.iter().zip(&m.normals).map(|(p, n)| (Vec3::from(*p), Vec3::from(*n))).filter(|(p, _)| near(p)).collect();
        let cover = |inner: bool| {
            let q: Vec<Vec3> = (0..720).map(|i| {
                let (a, z) = ((i / 10) as f32 * TAU / 72.0, 0.05 + (i % 10) as f32 * 0.02);
                let r = radius(z) - if inner { WALL } else { 0.0 };
                vec3(a.cos() * r, a.sin() * r, z)
            }).collect();
            let hit = |q: &&Vec3| { let out = q.truncate().normalize().extend(0.0) * if inner { -1.0 } else { 1.0 }; surf.iter().any(|(p, n)| p.distance(**q) < 0.008 && n.dot(out) > 0.3) };
            q.par_iter().filter(hit).count() as f32 / q.len() as f32 * 100.0
        };
        let mut sec = vec![(0f32, 0); 36];
        for (p, _) in surf.iter().filter(|(p, n)| p.z > 0.05 && p.z < 0.25 && n.dot(p.truncate().normalize().extend(0.0)) > 0.3) {
            let s = (((p.y.atan2(p.x) + PI) / TAU * 36.0) as usize).min(35);
            sec[s].0 += p.truncate().length() - radius(p.z);
            sec[s].1 += 1;
        }
        let r: Vec<f32> = sec.iter().filter(|s| s.1 > 0).map(|s| s.0 / s.1 as f32).collect();
        let oval = r.iter().copied().fold(f32::MIN, f32::max) - r.iter().copied().fold(f32::MAX, f32::min);
        println!("{name:<46} {:>6.2} {:>6.2} {:>7.1} {:>7.1} {:>8.2}", e.iter().sum::<f32>() / e.len().max(1) as f32 * 1e3, e[e.len() * 95 / 100] * 1e3, cover(false), cover(true), oval * 1e3);
    };
    let (space, object) = (FusionOptions::default(), FusionOptions::object());
    for drift in [0.0, 0.005, 0.01, 0.02] {
        println!("— deriva {} mm", drift * 1000.0);
        run("0.9.1 estándar: 1 cm, planos rectos", 0.01, space, None, drift, true);
        run("5 mm, espacios", 0.005, space, None, drift, false);
        run("5 mm, solo paredes finas", 0.005, FusionOptions { nearer_wins: false, ..object }, None, drift, false);
        run("5 mm, solo lo cercano manda", 0.005, FusionOptions { thin_walls: false, ..object }, None, drift, false);
        run("5 mm, objeto", 0.005, object, None, drift, false);
        for prior in [0.1, 0.03, 0.01, 0.003] { run(&format!("5 mm, objeto + corregir pose (tirón {prior})"), 0.005, object, Some(prior), drift, false); }
        run("2,5 mm, objeto + corregir pose (0.01)", 0.0025, object, Some(0.01), drift, false);
    }
}
