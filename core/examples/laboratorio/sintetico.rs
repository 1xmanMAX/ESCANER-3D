//! Grabaciones inventadas con forma conocida, para comprobar que las notas ordenan como el error real.
use escaner_core::camera::Intrinsics;
use escaner_core::grabacion::{Cabecera, Foto, Grabacion, Lidar, Valor};
use glam::{Mat4, Quat, Vec2, Vec3, vec3};
use rayon::prelude::*;
use std::f32::consts::TAU;

pub struct Escena {
    pub nombre: &'static str,
    /// Distancia a la superficie; y hacia arriba.
    pub sdf: fn(Vec3) -> f32,
    /// Lo que importa: centro y radio.
    pub interes: (Vec3, f32),
    pub objeto: bool,
    camino: fn(f32) -> (Vec3, Vec3),
}

fn caja(p: Vec3, c: Vec3, t: Vec3) -> f32 {
    let q = (p - c).abs() - t * 0.5;
    q.max(Vec3::ZERO).length() + q.max_element().min(0.0)
}
fn cilindro(p: Vec3, c: Vec3, r: f32, h: f32) -> f32 {
    let q = p - c;
    let d = Vec2::new(Vec2::new(q.x, q.z).length() - r, q.y.abs() - h * 0.5);
    d.max(Vec2::ZERO).length() + d.max_element().min(0.0)
}

/// El balde de `examples/balde.rs`, con el eje en y.
fn balde(p: Vec3) -> f32 {
    const H: f32 = 0.28;
    let (r, k) = (Vec2::new(p.x, p.z).length() - (0.11 + 0.04 * p.y / H), (1.0 + (0.04f32 / H).powi(2)).sqrt());
    let pared = (r / k).max(-(r + 0.002) / k).max(p.y - H).max(-p.y);
    pared.min(r.max(p.y - 0.002).max(-p.y)).min(p.y)
}
fn mesa(p: Vec3) -> f32 {
    let g = Quat::from_rotation_y(0.4) * p;
    caja(g, vec3(-0.12, 0.05, 0.0), vec3(0.2, 0.1, 0.15))
        .min(cilindro(p, vec3(0.12, 0.08, 0.08), 0.04, 0.16))
        .min(p.distance(vec3(0.1, 0.06, -0.12)) - 0.06)
        .min(cilindro(p, vec3(-0.02, 0.1, 0.16), 0.008, 0.2))
        .min(p.y)
}
fn portatil(p: Vec3) -> f32 {
    let q = Quat::from_rotation_x(0.26) * (p - vec3(0.0, 0.13, -0.12));
    caja(p, vec3(0.0, 0.01, 0.01), vec3(0.34, 0.02, 0.23)).min(caja(q, Vec3::ZERO, vec3(0.34, 0.22, 0.008))).min(p.y)
}
fn rincon(p: Vec3) -> f32 {
    let q = vec3((p.x - 0.1).abs(), p.y, (p.z - 0.2).abs());
    p.y.min(p.x + 1.6).min(p.z + 1.4)
        .min(caja(p, vec3(-1.35, 0.45, 0.4), vec3(0.5, 0.9, 0.8)))
        .min(caja(p, vec3(0.1, 0.73, 0.2), vec3(1.0, 0.03, 0.6)))
        .min(cilindro(q, vec3(0.45, 0.36, 0.25), 0.02, 0.72))
        .min(caja(p, vec3(0.2, 1.4, -1.38), vec3(0.8, 0.5, 0.04)))
}

pub fn escenas() -> Vec<Escena> {
    // Tres vueltas: lejos, cerca y desde arriba.
    fn rodea(s: f32) -> (Vec3, Vec3) {
        let a = s * 3.0 * TAU;
        let (r, y) = if s < 0.33 { (1.1, 0.6) } else if s < 0.67 { (0.45, 0.28) } else { (0.33, 0.62) };
        (vec3(a.cos() * r, y + 0.03 * (a * 2.3).sin(), a.sin() * r), vec3(0.0, 0.1, 0.0))
    }
    fn delante(s: f32) -> (Vec3, Vec3) {
        let a = TAU * 0.25 + 1.1 * (s * 3.0 * TAU).sin();
        let r = 0.45 + 0.35 * (s * 2.0 * TAU).cos().max(0.0);
        (vec3(a.cos() * r, 0.32 + 0.18 * (s * 5.0 * TAU).sin(), a.sin() * r), vec3(0.0, 0.09, -0.04))
    }
    fn barre(s: f32) -> (Vec3, Vec3) {
        let a = 0.75 + 0.6 * (s * 4.0 * TAU).sin();
        let r = 2.0 - 0.7 * (s * TAU).sin();
        (vec3(a.cos() * r, 1.4 + 0.3 * (s * 3.0 * TAU).sin(), a.sin() * r), vec3(-0.3 - 0.8 * (s * 7.0 * TAU).cos(), 0.8, -0.3 + 0.8 * (s * 7.0 * TAU).cos()))
    }
    let e = |nombre, sdf, interes, objeto, camino| Escena { nombre, sdf, interes, objeto, camino };
    vec![
        e("balde", balde as fn(Vec3) -> f32, (vec3(0.0, 0.14, 0.0), 0.23), true, rodea as fn(f32) -> (Vec3, Vec3)),
        e("mesa", mesa, (vec3(0.0, 0.08, 0.0), 0.27), true, rodea),
        e("portatil", portatil, (vec3(0.0, 0.1, -0.05), 0.24), true, delante),
        e("rincon", rincon, (vec3(-0.2, 0.7, -0.2), 2.2), false, barre),
    ]
}

struct Azar(u64);
impl Azar {
    fn u(&mut self) -> f32 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        (self.0 >> 40) as f32 / (1u64 << 24) as f32
    }
    fn g(&mut self) -> f32 {
        (0..12).map(|_| self.u()).sum::<f32>() - 6.0
    }
}

fn lanza(f: fn(Vec3) -> f32, o: Vec3, d: Vec3) -> f32 {
    let mut t = 0.05;
    for _ in 0..300 {
        let s = f(o + d * t);
        if s < 1e-4 {
            return t;
        }
        t += s * 0.95;
        if t > 5.5 {
            return 0.0;
        }
    }
    t
}

fn color(p: Vec3) -> [f32; 3] {
    let h = |i: glam::IVec3| {
        let mut x = (i.x as u32).wrapping_mul(0x9E37_79B1) ^ (i.y as u32).wrapping_mul(0x85EB_CA77) ^ (i.z as u32).wrapping_mul(0xC2B2_AE3D);
        x = (x ^ x >> 15).wrapping_mul(0x2C1B_3C6D);
        ((x ^ x >> 12) & 255) as f32
    };
    let (a, b) = (h((p * 25.0 + 0.37).floor().as_ivec3()), h((p * 90.0 + 0.21).floor().as_ivec3()));
    [60.0 + 0.4 * a + 0.25 * b, 60.0 + 0.3 * a + 0.35 * b, 90.0 + 0.2 * a + 0.3 * b]
}

/// Profundidad y poses verdaderas, para medir después lo que falta.
pub struct Verdad {
    pub depth: Vec<Vec<f32>>,
    pub poses: Vec<Mat4>,
}

/// `deriva`: mm que acaba separándose ARKit. `ruido` 1 = 4 mm a 60 cm.
pub fn graba(e: &Escena, n: usize, deriva: f32, ruido: f32, semilla: u64) -> (Grabacion, Verdad) {
    let (w, h) = (256usize, 192usize);
    let k = Intrinsics { fx: 193.0, fy: 193.0, cx: 128.0, cy: 96.0 };
    let pose = |s: f32| {
        let (o, c) = (e.camino)(s);
        let f = (c - o).normalize();
        let r = f.cross(Vec3::Y).normalize();
        Mat4::from_cols(r.extend(0.), f.cross(r).extend(0.), f.extend(0.), o.extend(1.))
    };
    let poses: Vec<Mat4> = (0..n).map(|i| pose(i as f32 / n as f32)).collect();
    let depth: Vec<Vec<f32>> = poses.par_iter().map(|p| (0..w * h).map(|i| {
        let d = k.unproject((i % w) as f32 + 0.5, (i / w) as f32 + 0.5, 1.0);
        lanza(e.sdf, p.w_axis.truncate(), p.transform_vector3(d / d.length())) / d.length()
    }).collect()).collect();
    let mut a = Azar(88172645463325252 ^ semilla.wrapping_mul(0x9E37_79B9_7F4A_7C15));
    (0..20).for_each(|_| { a.u(); });
    // Deriva: camino al azar suave que termina a `deriva` mm, con un giro acorde.
    let mut v = [Vec3::ZERO; 2];
    let mut cam = vec![[Vec3::ZERO; 2]; n];
    for i in 1..n {
        for j in 0..2 {
            v[j] = v[j] * 0.97 + vec3(a.g(), a.g(), a.g()) * 0.2;
            cam[i][j] = cam[i - 1][j] + v[j];
        }
    }
    let esc = [0, 1].map(|j| deriva / 1000.0 / cam.iter().map(|c| c[j].length()).fold(1e-6, f32::max));
    let centro = e.interes.0;
    let sucia = |i: usize| {
        Mat4::from_translation(centro + cam[i][0] * esc[0]) * Mat4::from_quat(Quat::from_scaled_axis(cam[i][1] * esc[1] * 0.8)) * Mat4::from_translation(-centro) * poses[i]
    };
    // Parte del error es siempre la misma en cada zona del sensor: promediar no la quita.
    let fijo = (a.u() * TAU, a.u() * TAU);
    let mut lidar = Vec::new();
    for i in 0..n {
        let (fa, fb, ph) = (a.u() * 0.1, a.u() * 0.1, a.u() * TAU);
        let z = &depth[i];
        let (mut d, mut c) = (vec![0.0; w * h], vec![0u8; w * h]);
        for j in 0..w * h {
            let (x, y) = (j % w, j / w);
            if z[j] <= 0.0 || z[j] > 5.0 {
                continue;
            }
            let (mut lo, mut hi) = (z[j], z[j]);
            for q in [j.wrapping_sub(1), j + 1, j.wrapping_sub(w), j + w] {
                if q < w * h && z[q] > 0.0 && (q % w).abs_diff(x) <= 1 {
                    (lo, hi) = (lo.min(z[q]), hi.max(z[q]));
                }
            }
            let mut m = z[j];
            c[j] = 2;
            let mut r = ruido;
            if hi - lo > 0.04 {
                // Canto: a menudo un píxel volador, casi siempre con menos confianza.
                let u = a.u();
                if a.u() < 0.4 { m = lo + (hi - lo) * a.u(); }
                c[j] = if u < 0.3 { 0 } else if u < 0.75 { 1 } else { 2 };
            } else if hi - lo > 0.012 * z[j].max(0.4) {
                c[j] = 1;
                r *= 3.0; // rasante
            }
            let (x, y) = (x as f32, y as f32);
            d[j] = m + r * z[j] * (0.0055 * (fa * x + fb * y + ph).sin() + 0.0025 * (x * 0.045 + fijo.0).sin() * (y * 0.05 + fijo.1).cos() + 0.003 * a.g());
        }
        lidar.push(Lidar { t: i as f64 * 0.2, cam_to_world: sucia(i), k, w, h, fundido: true, turno: 0.2, depth: d, conf: c, indice: i });
    }
    let (pw, ph, pk) = (504usize, 378usize, k.scaled(504.0 / 256.0, 378.0 / 192.0));
    let ids: Vec<usize> = (3..n).step_by(8).collect();
    let fotos = ids.par_iter().map(|&i| {
        let (p, o) = (poses[i], poses[i].w_axis.truncate());
        let g = 0.95 + 0.1 * ((i * 7 % 11) as f32 / 11.0);
        let mut rgb = vec![0u8; pw * ph * 3];
        for j in 0..pw * ph {
            let mut s = Vec3::ZERO;
            for q in 0..4 {
                let r = p.transform_vector3(pk.unproject((j % pw) as f32 + 0.25 + 0.5 * (q % 2) as f32, (j / pw) as f32 + 0.25 + 0.5 * (q / 2) as f32, 1.0).normalize());
                let t = lanza(e.sdf, o, r);
                s += if t > 0.0 { Vec3::from(color(o + r * t)) } else { Vec3::splat(90.0) };
            }
            (0..3).for_each(|c| rgb[j * 3 + c] = (s[c] / 4.0 * g).clamp(0.0, 255.0) as u8);
        }
        Foto { t: i as f64 * 0.2 + 0.01, cam_to_world: sucia(i), k: pk, w: pw, h: ph, exposicion: 0.01, jpeg: escaner_core::glb::jpeg(&rgb, pw, ph, 85).unwrap() }
    }).collect();
    let inicio = Cabecera(vec![("app".into(), Valor::Texto("sintetico".into())), ("modo".into(), Valor::Texto(e.nombre.into())),
        ("voxel".into(), Valor::Numero(if e.objeto { 0.005 } else { 0.01 })), ("objeto".into(), Valor::Si(e.objeto)), ("ia".into(), Valor::Si(false))]);
    (Grabacion { inicio, lidar, fotos, ..Default::default() }, Verdad { depth, poses })
}
