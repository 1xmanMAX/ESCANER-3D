//! «Quedarse solo con el objeto»: IoU en 3D de lo actual (`object::segment`, un toque) y de votar con las máscaras (`recorte`).
//! Balde solo, pegado a la pared, tocando una caja y con asa, y taza sobre un libro. La verdad es qué forma tiene más cerca
//! cada vértice.   cargo run --release --example recorte
use escaner_core::{camera::Intrinsics, mesh::Mesh, object, recorte::*, surface_nets::extract_mesh, tsdf::*};
use glam::{Mat4, Vec3, vec3};
use rayon::prelude::*;
use std::f32::consts::TAU;
use std::time::Instant;

#[derive(Clone, Copy, Debug, PartialEq)]
enum Escena { BaldeSolo, BaldePared, BaldeCaja, TazaLibro, BaldeAsa }
use Escena::*;

fn vaso(p: Vec3, a: f32, b: f32, h: f32, t: f32) -> f32 {
    let d = p.x.hypot(p.z) - (a + (b - a) * p.y / h);
    let k = (1.0 + ((b - a) / h).powi(2)).sqrt();
    (d / k).max(-(d + t) / k).max(p.y - h).max(-p.y).min(d.max(p.y - t).max(-p.y))
}
fn caja(p: Vec3, c: Vec3, s: Vec3) -> f32 {
    let q = (p - c).abs() - s;
    q.max(Vec3::ZERO).length() + q.max_element().min(0.0)
}

impl Escena {
    /// Distancia al objeto y a todo lo demás.
    fn sdf(self, p: Vec3) -> (f32, f32) {
        let balde = vaso(p, 0.11, 0.15, 0.28, 0.003);
        match self {
            BaldeSolo => (balde, p.y),
            BaldePared => (balde, p.y.min(p.x + 0.15)),
            BaldeCaja => (balde, p.y.min(caja(p, vec3(0.255, 0.15, 0.0), vec3(0.11, 0.15, 0.14)))),
            TazaLibro => (vaso(p - vec3(0.0, 0.025, 0.0), 0.04, 0.042, 0.1, 0.005), p.y.min(caja(p, vec3(0.02, 0.0125, 0.01), vec3(0.12, 0.0125, 0.09)))),
            BaldeAsa => {
                // Media circunferencia de 6 mm de grosor de lado a lado de la boca.
                let q = p - vec3(0.0, 0.27, 0.0);
                let asa = if q.y > 0.0 { vec3(q.x.hypot(q.y) - 0.15, q.z, 0.0).length() - 0.006 } else { f32::MAX };
                (balde.min(asa), p.y)
            }
        }
    }
    fn toque(self) -> Vec3 {
        match self { TazaLibro => vec3(0.0, 0.08, 0.042), _ => vec3(0.0, 0.2, 0.139) }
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

/// Profundidad z y si es del objeto.
fn foto(e: Escena, pose: Mat4, k: Intrinsics, w: usize, h: usize) -> Vec<(f32, bool)> {
    (0..w * h).into_par_iter().with_min_len(w).map(|i| {
        let d = k.unproject((i % w) as f32 + 0.5, (i / w) as f32 + 0.5, 1.0);
        let (o, u) = (pose.w_axis.truncate(), pose.transform_vector3(d / d.length()));
        let mut t = 0.05;
        for _ in 0..250 {
            let (a, b) = e.sdf(o + u * t);
            let s = a.min(b);
            if s < 1e-4 { return (t / d.length(), a < b); }
            t += s * 0.95;
            if t > 3.0 { break; }
        }
        (0.0, false)
    }).collect()
}

fn borde(m: &[u8], w: usize, h: usize, r: usize, crecer: bool) -> Vec<u8> {
    let pasa = |m: &[u8], paso: usize, n: usize, otro: usize, salto: usize| {
        let mut out = m.to_vec();
        for j in 0..otro { for i in 0..n {
            let s = (i.saturating_sub(r)..(i + r + 1).min(n)).map(|k| m[j * salto + k * paso] != 0);
            out[j * salto + i * paso] = 255 * if crecer { s.into_iter().any(|x| x) } else { s.into_iter().all(|x| x) } as u8;
        } }
        out
    };
    pasa(&pasa(m, 1, w, h, w), w, h, w, 1)
}

fn main() {
    let (w, h) = (256usize, 192usize);
    let k = Intrinsics { fx: 193.0, fy: 193.0, cx: 128.0, cy: 96.0 };
    let (mw, mh) = (640usize, 480usize);
    let km = Intrinsics { fx: 480.0, fy: 480.0, cx: 320.0, cy: 240.0 };
    println!("{:<11} {:>5} | {:>6} | {:>12} | {:>8} {:>10} {:>9} {:>9} {:>8} | tiempo", "escena", "vóxel", "actual", "sin máscaras", "máscaras", "bordes 5px", "20 % mal", "las dos", "8 fotos");
    let solo = std::env::args().nth(1).unwrap_or_default();
    for e in [BaldeSolo, BaldePared, BaldeCaja, TazaLibro, BaldeAsa] {
        if !format!("{e:?}").contains(&solo) { continue; }
        let medio = vec3(0.0, if e == TazaLibro { 0.06 } else { 0.14 }, 0.0);
        let lejos = if e == TazaLibro { 0.4 } else { 0.6 };
        // Con la pared detrás solo se puede andar por delante.
        let vista = |i: usize, n: usize, alto: f32, r: f32| {
            let a = if e == BaldePared { (i as f32 / (n - 1) as f32 - 0.5) * 2.6 } else { i as f32 * TAU / n as f32 };
            let ojo = medio + vec3(a.cos() * r, alto, a.sin() * r);
            let z = (medio - ojo).normalize();
            let x = z.cross(Vec3::Y).normalize();
            Mat4::from_cols(x.extend(0.), z.cross(x).extend(0.), z.extend(0.), ojo.extend(1.))
        };
        let poses: Vec<Mat4> = (0..24).map(|i| vista(i, 24, 0.12, lejos)).chain((0..24).map(|i| vista(i, 24, 0.42, lejos * 0.8))).collect();
        let prof: Vec<Vec<(f32, bool)>> = poses.iter().map(|p| foto(e, *p, k, w, h)).collect();
        let camaras: Vec<Mat4> = (0..24).map(|i| vista(i, 24, if i % 2 == 0 { 0.15 } else { 0.4 }, lejos)).collect();
        let bien: Vec<Vec<u8>> = camaras.iter().map(|p| foto(e, *p, km, mw, mh).into_iter().map(|x| x.1 as u8 * 255).collect()).collect();
        // El peor error de una red: en todas las fotos, el objeto y lo que toca. Aquí entra el segundo toque, «esto no».
        let no = match e { BaldeCaja => Some(vec3(0.25, 0.3, 0.0)), TazaLibro => Some(vec3(0.1, 0.025, 0.05)), _ => None };
        let unidas: Vec<Vec<u8>> = if no.is_none() { Vec::new() } else { camaras.iter().map(|p| foto(e, *p, km, mw, mh).iter().enumerate().map(|(i, (z, _))| {
            (*z > 0.0 && p.transform_point3(km.unproject((i % mw) as f32 + 0.5, (i / mw) as f32 + 0.5, *z)).y > 0.004) as u8 * 255
        }).collect()).collect() };
        for voxel in [0.005f32, 0.01] {
            let mut v = TsdfVolume::new(TsdfParams { voxel_size: voxel, truncation: (4.0 * voxel).max(0.015), min_depth: 0.15, max_depth: 1.5, max_weight: 128.0 });
            v.options = FusionOptions::object();
            let mut rng = Rng(88172645463325252);
            for (pose, d) in poses.iter().zip(&prof) {
                let (a, b, ph) = (rng.u() * 0.1, rng.u() * 0.1, rng.u() * TAU);
                let d: Vec<f32> = d.iter().enumerate().map(|(j, (z, _))| if *z <= 0.0 { 0.0 } else { z + 0.0067 * z * ((a * (j % w) as f32 + b * (j / w) as f32 + ph).sin() + 0.5 * rng.g()) }).collect();
                for _ in 0..6 {
                    v.integrate(&DepthFrame { depth: &d, width: w, height: h, stride: w, confidence: None, min_confidence: 0, intrinsics: k, cam_to_world: *pose, color: None });
                }
            }
            let mut malla: Mesh = extract_mesh(&v, 0.5);
            malla.taubin_smooth(3, 0.5, -0.53);
            // Verdad y área por vértice.
            let real: Vec<bool> = malla.positions.iter().map(|p| { let (a, b) = e.sdf(Vec3::from(*p)); a.abs() < b.abs() }).collect();
            let mut area = vec![0f32; real.len()];
            for t in malla.indices.chunks_exact(3) {
                let q = |i: usize| Vec3::from(malla.positions[t[i] as usize]);
                let s = (q(1) - q(0)).cross(q(2) - q(0)).length() / 6.0;
                t.iter().for_each(|&i| area[i as usize] += s);
            }
            let iou = |dentro: &dyn Fn(usize) -> bool| {
                let (mut y, mut o) = (0.0, 0.0);
                for i in 0..real.len() { if real[i] && dentro(i) { y += area[i]; } if real[i] || dentro(i) { o += area[i]; } }
                100.0 * y / o
            };
            let actual = object::segment(&malla, e.toque(), voxel, 1.5).map(|m| m.positions.iter().map(|p| p.map(f32::to_bits)).collect::<std::collections::HashSet<_>>());
            let actual = actual.map_or("nada".to_string(), |s| format!("{:.1}", iou(&|i| s.contains(&malla.positions[i].map(f32::to_bits)))));
            let base = Cutter::new(malla.clone());
            let t = Instant::now();
            let tosco = base.rough(e.toque()).map_or(0.0, |r| iou(&|i| r.inside[i]));
            let ms_tosco = t.elapsed().as_secs_f64() * 1e3;
            // Semilla: qué parte de ella es del objeto, y qué parte del objeto abarca.
            let semilla = base.seed(e.toque(), 1.5).map_or("nada".to_string(), |r| {
                let (mut suyo, mut todo, mut obj) = (0.0, 0.0, 0.0);
                for i in 0..real.len() { if r.inside[i] { todo += area[i]; if real[i] { suyo += area[i]; } } if real[i] { obj += area[i]; } }
                format!("{:.0} % suyo, {:.0} % del objeto", 100.0 * suyo / todo, 100.0 * suyo / obj)
            });
            let mut ms = 0.0;
            let mut fotos = 0;
            let mut prueba = |bordes: bool, malas: bool, n: usize| {
                let mut rng = Rng(9_876_543_210);
                let t = Instant::now();
                let mut c = Cutter::new(malla.clone());
                let mut fuera = 0.0;
                for i in (0..24).step_by(24 / n) {
                    let t = Instant::now();
                    let mut m = bien[i].clone();
                    if bordes { m = borde(&m, mw, mh, 5, rng.u() > 0.5); }
                    // Una de cada cinco: otra cosa, todo al revés, corrida 80 píxeles o el objeto y lo que toca.
                    if malas && i % 5 == 2 {
                        m = match i / 5 { 0 => m.iter().map(|x| 255 - x).collect(), 1 => (0..mw * mh).map(|j| if j % mw >= 80 { m[j - 80] } else { 0 }).collect(),
                            2 => (0..mw * mh).map(|j| 255 * (j / mw > mh / 2) as u8).collect(), 3 => borde(&m, mw, mh, 60, true), _ => (0..mw * mh).map(|j| 255 * (j % mw < mw / 3) as u8).collect() };
                    }
                    fuera += t.elapsed().as_secs_f64();
                    c.add(&View { mask: &m, width: mw, height: mh, intrinsics: km, cam_to_world: camaras[i], volume: None });
                }
                let r = c.solve(Some(e.toque()));
                ms = (t.elapsed().as_secs_f64() - fuera) * 1e3;
                fotos = r.as_ref().map_or(0, |r| r.photos_used);
                r.map_or(0.0, |r| iou(&|i| r.inside[i]))
            };
            let (a, b, c, d, f) = (prueba(false, false, 24), prueba(true, false, 24), prueba(false, true, 24), prueba(true, true, 24), prueba(true, true, 8));
            prueba(true, true, 24);
            // Primera vuelta en la app: solo hay máscara donde se ve la semilla.
            let vuelta = base.seed(e.toque(), 1.5).map(|r| base.mesh(&r)).map_or(String::new(), |m| {
                let mut c = Cutter::new(malla.clone());
                let mut n = 0;
                for (k, p) in bien.iter().zip(&camaras) {
                    if object::prompt(&m, &v, km, *p, mw as f32, mh as f32).is_some() {
                        n += c.add(&View { mask: k, width: mw, height: mh, intrinsics: km, cam_to_world: *p, volume: Some(&v) }) as u32;
                    }
                }
                format!("; con las {n} que la ven {:.1}", c.solve(Some(e.toque())).map_or(0.0, |r| iou(&|i| r.inside[i])))
            });
            let segundo = no.map_or(String::new(), |no| {
                let mut c = Cutter::new(malla.clone());
                for (m, p) in unidas.iter().zip(&camaras) { c.add(&View { mask: m, width: mw, height: mh, intrinsics: km, cam_to_world: *p, volume: Some(&v) }); }
                let mut r = c.solve(Some(e.toque())).unwrap();
                let antes = iou(&|i| r.inside[i]);
                c.exclude(&mut r, e.toque(), &[no]);
                format!("; máscaras que los unen {antes:.1}, con «esto no» {:.1}", iou(&|i| r.inside[i]))
            });
            println!("{:<11} {:>5} | {:>6} | {tosco:>12.1} | {a:>8.1} {b:>10.1} {c:>9.1} {d:>9.1} {f:>8.1} | {ms:.0} ms (sin máscaras {ms_tosco:.0}), {} mil triángulos, {fotos} fotos de 24; semilla {semilla}{vuelta}{segundo}", format!("{e:?}"), voxel * 1e3, actual, malla.triangle_count() / 1000);
        }
    }
}
