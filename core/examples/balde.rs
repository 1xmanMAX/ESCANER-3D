//! Objetos sintéticos escaneados con LiDAR ruidoso y poses con deriva: ¿conservan la forma? Idea: prueba real de un usuario al que
//! un balde le salió deformado.
//!   cargo run --release --example balde -- <formas> <derivas en mm> <vóxel en mm> <variante>…
//!   cargo run --release --example balde -- balde,caja 0,10 5 espacio objeto objeto,pose,prior=0.03
//! Formas: balde (Ø22–30 cm, 28 de alto, pared de 2 mm, visto también por dentro), cilindro, caja (20 cm), taza (Ø8, pared de 3 mm, con asa).
//! Con `:brillo` lo que mira de frente a la cámara da confianza baja y mide mal; con `:mitad` hay la mitad de fotogramas; con `:salto` ARKit salta 2 cm a mitad.
use escaner_core::{camera::Intrinsics, planos, pose_refine::{PoseRefiner, RefineOptions}, surface_nets::extract_mesh, tsdf::*};
use glam::{Mat4, Quat, Vec2, Vec3, vec2, vec3};
use rayon::prelude::*;
use std::f32::consts::{PI, TAU};

const W: usize = 256;
const H: usize = 192;
const K: Intrinsics = Intrinsics { fx: 193.0, fy: 193.0, cx: 128.0, cy: 96.0 };

#[derive(Clone, Copy, PartialEq)]
enum Shape { Bucket, Cylinder, Cube, Mug }

impl Shape {
    fn height(self) -> f32 { match self { Shape::Bucket => 0.28, Shape::Cylinder => 0.25, Shape::Cube => 0.2, Shape::Mug => 0.095 } }
    fn radius(self, z: f32) -> f32 { match self { Shape::Bucket => 0.11 + 0.04 * z / 0.28, Shape::Mug => 0.04, _ => 0.1 } }
    /// Distancia al objeto, sin el suelo.
    fn sdf(self, p: Vec3) -> f32 {
        let (h, r) = (self.height(), p.truncate().length());
        // Exacta fuera y dentro de una caja 2D (radio, altura).
        let cap = |a: Vec2| a.max(Vec2::ZERO).length() + a.max_element().min(0.0);
        let solid = |r0: f32| cap(vec2(r - r0, (p.z - h / 2.0).abs() - h / 2.0));
        let hollow = |wall: f32, k: f32| {
            let out = (r - self.radius(p.z)) / k;
            out.max(-(out + wall)).max(p.z - h).max(-p.z).min(out.max(p.z - wall).max(-p.z))
        };
        match self {
            Shape::Bucket => hollow(0.002, (1.0 + (0.04f32 / 0.28).powi(2)).sqrt()),
            Shape::Cylinder => solid(0.1),
            Shape::Cube => { let q = (p - vec3(0., 0., 0.1)).abs() - 0.1; q.max(Vec3::ZERO).length() + q.max_element().min(0.0) }
            // Asa: un aro de 12 mm de grueso, solo por fuera.
            Shape::Mug => hollow(0.003, 1.0).min((vec2(vec2(p.x - 0.042, p.z - 0.05).length() - 0.027, p.y).length() - 0.006).max(0.038 - r)),
        }
    }
    fn normal(self, p: Vec3) -> Vec3 {
        let g = |a: Vec3| self.sdf(p + a * 2e-4) - self.sdf(p - a * 2e-4);
        vec3(g(Vec3::X), g(Vec3::Y), g(Vec3::Z)).normalize_or_zero()
    }
    fn views(self) -> Vec<Mat4> {
        let look = |e: Vec3, c: Vec3| {
            let f = (c - e).normalize();
            let r = f.cross(Vec3::Z).normalize();
            Mat4::from_cols(r.extend(0.), f.cross(r).extend(0.), f.extend(0.), e.extend(1.))
        };
        // Lejos por fuera, cerca por fuera y desde arriba (por dentro, si es hueco).
        let rings = if self == Shape::Mug { [(0.7, 0.45), (0.28, 0.16), (0.2, 0.35)] } else { [(1.3, 0.8), (0.45, 0.28), (0.35, 0.65)] };
        let mid = vec3(0., 0., self.height() / 2.0);
        rings.iter().flat_map(|&(r, z)| (0..120).map(move |i| { let a = i as f32 * TAU / 120.0; look(vec3(a.cos() * r, a.sin() * r, z), mid) })).collect()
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

/// (profundidad exacta, lo que mide el LiDAR, confianza, pose real) de cada foto.
type Shot = (Vec<f32>, Vec<u8>, Mat4);

fn capture(shape: Shape, shiny: bool, half: bool) -> (Vec<Shot>, Vec<(Vec3, Vec3)>) {
    let cast = |o: Vec3, d: Vec3| {
        let mut t = 0.05;
        for _ in 0..400 {
            let p = o + d * t;
            let s = shape.sdf(p).min(p.z);
            if s < 2e-5 { return t; }
            t += s * 0.95;
            if t > 4.0 { return 0.0; }
        }
        t
    };
    let views = shape.views();
    let shots: Vec<(Shot, Vec<(Vec3, Vec3)>)> = views.par_iter().enumerate().filter(|(i, _)| !half || i % 2 == 0).map(|(shot, pose)| {
        let mut rng = Rng(88172645463325252 ^ (shot as u64 + 1).wrapping_mul(0x9E3779B97F4A7C15));
        let (a, b, ph) = (rng.u() * 0.1, rng.u() * 0.1, rng.u() * TAU);
        let (mut depth, mut conf, mut truth) = (vec![0f32; W * H], vec![2u8; W * H], vec![]);
        for i in 0..W * H {
            let d = K.unproject((i % W) as f32 + 0.5, (i / W) as f32 + 0.5, 1.0);
            let len = d.length();
            let (eye, dir) = (pose.w_axis.truncate(), pose.transform_vector3(d / len));
            let t = cast(eye, dir);
            if t <= 0.0 { continue; }
            let (p, z) = (eye + dir * t, t / len);
            // El error del LiDAR crece con la distancia: 4 mm a 60 cm, casi todo suave.
            depth[i] = z + 0.0067 * z * ((a * (i % W) as f32 + b * (i / W) as f32 + ph).sin() + 0.5 * rng.g());
            if shape.sdf(p) < 1e-3 && p.z > 0.03 {
                let n = shape.normal(p);
                if (i % W + i / W * 3 + shot) % 97 == 0 { truth.push((p, n)); }
                let facing = -n.dot(dir);
                if shiny && facing > 0.9 { (conf[i], depth[i]) = if facing > 0.97 { (0, depth[i] + 0.015) } else { (1, depth[i] + 0.005) }; }
            }
        }
        ((depth, conf, *pose), truth)
    }).collect();
    let (shots, truth): (Vec<_>, Vec<_>) = shots.into_iter().unzip();
    let truth: Vec<_> = truth.into_iter().flatten().collect();
    let step = (truth.len() / 1500).max(1);
    (shots, truth.into_iter().step_by(step).collect())
}

/// Quita el movimiento de todo el objeto, que no es deformación: punto a superficie, 6 incógnitas.
fn settle(shape: Shape, pts: &[(Vec3, Vec3)]) -> Mat4 {
    let mut t = Mat4::IDENTITY;
    for _ in 0..8 {
        let mut a = [[0f64; 7]; 6];
        for (p, _) in pts.iter().step_by((pts.len() / 4000).max(1)) {
            let q = t.transform_point3(*p);
            let (d, n) = (shape.sdf(q), shape.normal(q));
            let c = q.cross(n) * 5.0;
            let w = (1.0 + (d / 0.005).powi(2)).powi(-2) as f64;
            let j = [c.x, c.y, c.z, n.x, n.y, n.z].map(f64::from);
            for r in 0..6 {
                for k in 0..6 { a[r][k] += w * j[r] * j[k]; }
                a[r][6] -= w * j[r] * d as f64;
            }
        }
        // El giro de algo redondo no se ve: se amortigua.
        let damp = 0.02 * (0..6).map(|i| a[i][i]).sum::<f64>() / 6.0 + 1e-9;
        (0..6).for_each(|i| a[i][i] += damp);
        for i in 0..6 { for r in 0..6 { if r != i { let f = a[r][i] / a[i][i]; for c in 0..7 { a[r][c] -= f * a[i][c]; } } } }
        let x: [f32; 6] = std::array::from_fn(|i| (a[i][6] / a[i][i]) as f32);
        t = Mat4::from_rotation_translation(Quat::from_scaled_axis(vec3(x[0], x[1], x[2]) * 5.0), vec3(x[3], x[4], x[5])) * t;
    }
    t
}

fn configure(text: &str) -> (FusionOptions, Option<PoseRefiner>, bool) {
    let (mut o, mut r, mut flat) = (FusionOptions::default(), None, false);
    for c in text.split(',') {
        let (k, v) = c.split_once('=').unwrap_or((c, "1"));
        let v: f32 = v.parse().unwrap();
        let p = r.get_or_insert_with(PoseRefiner::default);
        match k {
            "espacio" => r = None,
            "objeto" => (o, r) = (FusionOptions::object(), None),
            "planos" => (flat, r) = (true, None),
            "caras" => (o.two_sided, r) = (v, None),
            "cerca" => (o.nearer, r) = (v, None),
            "conserva" => (o.nearer_keep, r) = (v, None),
            "potencia" => (o.nearer_power, r) = (v, None),
            "pose" => p.options = RefineOptions::object(),
            "prior" => p.options.prior = v,
            "inercia" => p.options.inertia = v,
            "reparto" => p.options.balance = v,
            "obs" => p.options.min_observability = v,
            "puntos" => p.options.points = v as usize,
            _ => panic!("no conozco {k}"),
        }
    }
    (o, r, flat)
}

fn main() {
    let mut a: Vec<String> = std::env::args().skip(1).collect();
    if a.len() < 4 {
        a = ["balde,cilindro,caja,taza,balde:brillo,balde:mitad", "0,10", "5", "espacio", "objeto", "objeto,pose"].map(String::from).into();
    }
    let voxel = a[2].parse::<f32>().unwrap() / 1000.0;
    println!("mm: error medio y p95 | sin contar el movimiento de todo el objeto: medio, p95 | % cubierto por fuera y por dentro | ovalado, y sin desplazamiento");
    for case in a[0].split(',') {
        let shape = match case.split(':').next().unwrap() { "balde" => Shape::Bucket, "cilindro" => Shape::Cylinder, "caja" => Shape::Cube, "taza" => Shape::Mug, s => panic!("{s}") };
        let (shots, truth) = capture(shape, case.contains("brillo"), case.contains("mitad"));
        let jump = if case.contains("salto") { 0.02 } else { 0.0 };
        for drift in a[1].split(',').map(|d| d.parse::<f32>().unwrap() / 1000.0) {
            println!("— {case}, deriva {} mm, vóxel {} mm", drift * 1e3, voxel * 1e3);
            for name in &a[3..] {
                let (o, mut refiner, flat) = configure(name);
                let mut v = TsdfVolume::new(TsdfParams { voxel_size: voxel, truncation: (4.0 * voxel).max(0.015), min_depth: 0.15, max_depth: 4.0, max_weight: 128.0 });
                v.options = o;
                let (mut left, mut ms) = (0f32, [0f64; 2]);
                for (i, (depth, conf, pose)) in shots.iter().enumerate() {
                    let s = i as f32 / shots.len() as f32;
                    let off = Mat4::from_translation(vec3(drift * s + jump * f32::from(i > shots.len() / 2), -drift * 0.6 * s, drift * 0.3 * s)) * Mat4::from_rotation_z(drift * s * 1.5);
                    let mut f = DepthFrame { depth, width: W, height: H, stride: W, confidence: Some((conf, W)), min_confidence: 1, intrinsics: K, cam_to_world: off * *pose, color: None };
                    let t0 = std::time::Instant::now();
                    if let Some(r) = &mut refiner { f.cam_to_world = r.refine(&v, &f).0; }
                    // Lo que se mueve el centro del objeto por lo que quede de error en la pose.
                    left = left.max((f.cam_to_world * pose.inverse()).transform_point3(vec3(0., 0., shape.height() / 2.0)).distance(vec3(0., 0., shape.height() / 2.0)));
                    let t1 = std::time::Instant::now();
                    v.integrate(&f);
                    ms = [ms[0] + (t1 - t0).as_secs_f64() * 1e3, ms[1] + t1.elapsed().as_secs_f64() * 1e3];
                }
                let mut m = extract_mesh(&v, 0.5);
                m.taubin_smooth(3, 0.5, -0.53);
                if flat { planos::aplanar(&mut m, Default::default()); }
                let size = shape.radius(shape.height()) + 0.06;
                let surf: Vec<(Vec3, Vec3)> = m.positions.iter().zip(&m.normals).map(|(p, n)| (Vec3::from(*p), Vec3::from(*n)))
                    .filter(|(p, _)| p.z > 0.03 && p.z < shape.height() + 0.04 && p.truncate().length() < size).collect();
                let stats = |t: Mat4| {
                    let mut e: Vec<f32> = surf.par_iter().map(|(p, _)| shape.sdf(t.transform_point3(*p)).abs() * 1e3).collect();
                    e.sort_by(f32::total_cmp);
                    (e.iter().sum::<f32>() / e.len().max(1) as f32, e.get(e.len() * 95 / 100).copied().unwrap_or(f32::NAN))
                };
                let fit = settle(shape, &surf);
                let moved: Vec<(Vec3, Vec3)> = surf.iter().map(|(p, n)| (fit.transform_point3(*p), fit.transform_vector3(*n))).collect();
                let cover = |inner: bool| {
                    let q: Vec<_> = truth.iter().filter(|(p, n)| (n.truncate().dot(p.truncate()) < -0.3 * p.truncate().length()) == inner && n.z.abs() < 0.8).collect();
                    100.0 * q.par_iter().filter(|(p, n)| moved.iter().any(|(q, m)| p.distance_squared(*q) < 0.008 * 0.008 && m.dot(*n) > 0.3)).count() as f32 / q.len().max(1) as f32
                };
                // Radio medio por sectores en la cara de fuera; el primer armónico es un desplazamiento.
                let mut sec = vec![(0f32, 0); 36];
                for (p, _) in surf.iter().filter(|(p, n)| p.z > 0.2 * shape.height() && p.z < 0.9 * shape.height() && n.dot(p.truncate().normalize().extend(0.0)) > 0.3) {
                    let s = (((p.y.atan2(p.x) + PI) / TAU * 36.0) as usize).min(35);
                    (sec[s].0, sec[s].1) = (sec[s].0 + p.truncate().length() - shape.radius(p.z), sec[s].1 + 1);
                }
                let r: Vec<(f32, f32)> = sec.iter().enumerate().filter(|s| s.1.1 > 0).map(|(i, s)| ((i as f32 + 0.5) / 36.0 * TAU, s.0 / s.1 as f32 * 1e3)).collect();
                let part = |g: fn(f32) -> f32| 2.0 * r.iter().map(|(a, r)| g(*a) * r).sum::<f32>() / r.len().max(1) as f32;
                let (cx, cy) = (part(f32::cos), part(f32::sin));
                let span = |k: f32| { let v: Vec<f32> = r.iter().map(|(a, r)| r - k * (cx * a.cos() + cy * a.sin())).collect(); v.iter().copied().fold(f32::MIN, f32::max) - v.iter().copied().fold(f32::MAX, f32::min) };
                let oval = if matches!(shape, Shape::Bucket | Shape::Cylinder) { format!("{:6.2} {:6.2}", span(0.0), span(1.0)) } else { "     —      —".into() };
                let ((m0, p0), (m1, p1)) = (stats(Mat4::IDENTITY), stats(fit));
                println!("{name:<48} {m0:6.2} {p0:6.2} | {m1:6.2} {p1:6.2} | {:5.1} {:5.1} | {oval} | pose hasta {:.1} | {:.1} + {:.1} ms", cover(false), cover(true), left * 1e3, ms[0] / shots.len() as f64, ms[1] / shots.len() as f64);
            }
        }
    }
}
