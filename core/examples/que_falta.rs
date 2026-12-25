//! Aciertos y falsas alarmas de «qué falta»: balde, caja y taza sobre un suelo, enteros o con un trozo sin escanear.
//! Lo que falta de verdad se sabe comparando con el escaneo entero. Con `ver` escribe también cada zona.
//!   cargo run --release --example que_falta [ver]
use escaner_core::{camera::Intrinsics, que_falta::*, surface_nets::extract_mesh, tsdf::*};
use glam::{Mat4, Vec3, vec3};
use rayon::prelude::*;
use std::f32::consts::TAU;
use std::time::Instant;

#[derive(Clone, Copy, Debug, PartialEq)]
enum Forma { Balde, Caja, Taza }
#[derive(Clone, Copy, Debug, PartialEq)]
enum Falta { Nada, Lado, Parche(f32), MediaVuelta, Tapa }

impl Forma {
    fn sdf(self, p: Vec3) -> f32 {
        let r = p.x.hypot(p.z);
        let vaso = |a: f32, b: f32, h: f32, t: f32| {
            let d = r - (a + (b - a) * p.y / h);
            let k = (1.0 + ((b - a) / h).powi(2)).sqrt();
            (d / k).max(-(d + t) / k).max(p.y - h).max(-p.y).min(d.max(p.y - t).max(-p.y))
        };
        match self {
            Forma::Balde => vaso(0.11, 0.15, 0.28, 0.003),
            Forma::Taza => vaso(0.04, 0.042, 0.1, 0.005),
            Forma::Caja => (p.x.abs() - 0.15).max(p.z.abs() - 0.1).max(p.y - 0.25),
        }
    }
    fn alto(self) -> f32 { match self { Forma::Balde => 0.28, Forma::Taza => 0.1, Forma::Caja => 0.25 } }
    fn ancho(self) -> f32 { match self { Forma::Balde => 0.14, Forma::Taza => 0.042, Forma::Caja => 0.16 } }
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
    let ver = std::env::args().any(|a| a == "ver");
    let (w, h) = (256usize, 192usize);
    let k = Intrinsics { fx: 193.0, fy: 193.0, cx: 128.0, cy: 96.0 };
    let (mut hay, mut halladas, mut zonas, mut falsas, mut limpios, mut avisos_limpios) = (0, 0, 0, 0, 0, 0);
    let mut tiempos = Vec::new();
    let solo = std::env::args().nth(2).unwrap_or_default();
    for forma in [Forma::Balde, Forma::Caja, Forma::Taza] {
        if !format!("{forma:?}").contains(&solo) { continue; }
        let sdf = |p: Vec3| forma.sdf(p).min(p.y);
        let medio = vec3(0.0, forma.alto() * 0.5, 0.0);
        let anillo = |n: usize, d: f32, y: f32| (0..n).map(move |i| { let a = i as f32 * TAU / n as f32; vec3(a.cos() * d, y, a.sin() * d) });
        let a = forma.ancho();
        let vistas: Vec<Mat4> = anillo(24, a + 0.4, forma.alto() * 0.6 + 0.05).chain(anillo(24, a + 0.35, forma.alto() + 0.25)).chain(anillo(12, a + 0.12, forma.alto() + 0.38)).map(|e| {
            let z = (medio - e).normalize();
            let x = z.cross(Vec3::Y).normalize();
            Mat4::from_cols(x.extend(0.), z.cross(x).extend(0.), z.extend(0.), e.extend(1.))
        }).collect();
        let fotos: Vec<Vec<f32>> = vistas.par_iter().map(|p| (0..w * h).map(|i| {
            let d = k.unproject((i % w) as f32 + 0.5, (i / w) as f32 + 0.5, 1.0);
            let (o, u) = (p.w_axis.truncate(), p.transform_vector3(d / d.length()));
            let mut t = 0.05;
            for _ in 0..300 {
                let s = sdf(o + u * t);
                if s < 5e-5 { return t / d.length(); }
                t += s * 0.95;
                if t > 2.0 { break; }
            }
            0.0
        }).collect()).collect();
        for (voxel, deriva) in [(0.005, 0.0), (0.005, 0.005), (0.01, 0.0)] {
            let mut entera: Vec<(Vec3, Vec3)> = Vec::new();
            for falta in [Falta::Nada, Falta::Lado, Falta::Parche(0.12), Falta::Parche(0.08), Falta::Parche(0.05), Falta::MediaVuelta, Falta::Tapa] {
                let quita = |p: Vec3| p.y > 0.012 && match falta {
                    Falta::Nada | Falta::MediaVuelta => false,
                    Falta::Lado => p.x > p.z.abs() && p.x > 0.02,
                    Falta::Parche(d) => p.distance(vec3(0.0, forma.alto() * 0.55, forma.ancho() * if forma == Forma::Caja { 0.62 } else { 0.93 })) < d * 0.5,
                    Falta::Tapa => p.y > forma.alto() - 0.006,
                };
                if matches!(falta, Falta::Parche(d) if d > forma.ancho() * 1.9) { continue; }
                let mut v = TsdfVolume::new(TsdfParams { voxel_size: voxel, truncation: (4.0 * voxel).max(0.015), min_depth: 0.15, max_depth: 1.5, max_weight: 128.0 });
                v.options = FusionOptions::object();
                let mut rng = Rng(88172645463325252);
                let mut m = Missing::default();
                let o = Options { center: medio, ..Default::default() };
                for (i, pose) in vistas.iter().enumerate() {
                    if falta == Falta::MediaVuelta && pose.w_axis.x > 0.12 { continue; }
                    let (a, b, ph) = (rng.u() * 0.1, rng.u() * 0.1, rng.u() * TAU);
                    let d: Vec<f32> = fotos[i].iter().enumerate().map(|(j, z)| {
                        let p = pose.transform_point3(k.unproject((j % w) as f32 + 0.5, (j / w) as f32 + 0.5, *z));
                        if *z <= 0.0 || quita(p) { return 0.0; }
                        z + 0.0067 * z * ((a * (j % w) as f32 + b * (j / w) as f32 + ph).sin() + 0.5 * rng.g())
                    }).collect();
                    let s = i as f32 / vistas.len() as f32 * deriva;
                    let pose = Mat4::from_translation(vec3(s, s * 0.3, -s * 0.6)) * *pose;
                    // Varios fotogramas por sitio: un escaneo real tiene muchos más.
                    for _ in 0..12 {
                        v.integrate(&DepthFrame { depth: &d, width: w, height: h, stride: w, confidence: None, min_confidence: 0, intrinsics: k, cam_to_world: pose, color: None });
                    }
                    if i % 4 != 0 { continue; }
                    let t = Instant::now();
                    m.update(&v, Some(pose), &o);
                    if i > 0 { tiempos.push(t.elapsed().as_secs_f64() * 1e3); }
                }
                while m.pending > 0 { m.update(&v, None, &o); }
                let e = extract_mesh(&v, 0.5);
                let malla: Vec<(Vec3, Vec3)> = e.positions.iter().zip(&e.normals).map(|(p, n)| (Vec3::from(*p), Vec3::from(*n))).filter(|(p, _)| p.y > 0.03 && p.x.hypot(p.z) < 0.25).collect();
                if falta == Falta::Nada { entera = malla.clone(); }
                // Falta de verdad lo que tiene el escaneo entero y este no, a menos de 1,5 cm y mirando al mismo lado.
                let vacio: Vec<Vec3> = entera.par_iter().filter(|p| malla.iter().all(|q| q.0.distance(p.0) > 0.015 || q.1.dot(p.1) < 0.3)).map(|p| p.0).collect();
                // En diámetro. Menos de 3 cm es ruido; entre 3 y 5 no se cuenta ni como hueco ni como entero.
                let hueco = 2.0 * (vacio.len() as f32 * voxel * voxel / std::f32::consts::PI).sqrt();
                let avisos: Vec<&Zone> = m.zones.iter().filter(|z| z.reason == Reason::Missing).collect();
                let cerca = |z: &Zone| vacio.iter().any(|p| p.distance(Vec3::from(z.center)) < 0.05f32.max(0.35 * z.size));
                let bien = avisos.iter().filter(|z| cerca(z)).count();
                let real = 100.0 * (1.0 - vacio.len() as f32 / entera.len() as f32);
                zonas += avisos.len();
                falsas += avisos.len() - bien;
                if hueco > 0.05 { hay += 1; halladas += (bien > 0) as u32; } else if hueco < 0.03 { limpios += 1; avisos_limpios += (!avisos.is_empty()) as u32; }
                println!("{:<6} {:<13} {:>4} mm deriva {} | cubierto {:>4.0} % (real {:>4.0}) | avisos {}: bien {}, falsos {}{} | flojas {}", format!("{forma:?}"), format!("{falta:?}"), voxel * 1e3, deriva * 1e3, m.covered * 100.0, real,
                    avisos.len(), bien, avisos.len() - bien, if hueco > 0.05 && bien == 0 { "  ← NO LO VE" } else { "" }, m.zones.len() - avisos.len());
                if ver {
                    for z in &m.zones { println!("      {:?} centro {:.2?} normal {:.2?} desde {:.2?} tamaño {:.2}{}", z.reason, z.center, z.normal, z.eye, z.size, if cerca(z) { "" } else { "  (nada real cerca)" }); }
                }
            }
        }
    }
    tiempos.sort_by(f64::total_cmp);
    println!("\nhuecos reales vistos: {halladas} de {hay}; avisos falsos: {falsas} de {zonas}; escaneos enteros con algún aviso: {avisos_limpios} de {limpios}");
    println!("tiempo por llamada a 5 y 10 mm: mediana {:.1} ms, p95 {:.1}, peor {:.1}", tiempos[tiempos.len() / 2], tiempos[tiempos.len() * 95 / 100], tiempos[tiempos.len() - 1]);
}
