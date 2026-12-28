//! Textura sobre una escena con texto: un portátil con letras de 1 a 12 mm en la pantalla.
//!
//! Medición completa (guarda fotos y resultados en `$ESC_TEXTURA_DIR`):
//! `ESC_TEXTURA_DIR=/tmp/tx cargo test --release --test textura_texto medir -- --ignored --nocapture`
//! Variables: `ANCHO` (1920), `CASO` (perfecta | deriva), `MALLA` (exacta | lidar), `VARIANTES`.

use escaner_core::alinear_fotos::{Foto, Gris, Pose, Vistas, alinea};
use escaner_core::camera::{ColorImage, Intrinsics};
use escaner_core::colmap::Photo;
use escaner_core::glb::{MallaTexturizada, jpeg};
use escaner_core::mesh::Mesh;
use escaner_core::surface_nets::extract_mesh;
use escaner_core::textura::{Imagen, Opciones, lee_jpeg, texturiza};
use escaner_core::tsdf::{DepthFrame, TsdfParams, TsdfVolume};
use glam::{Mat3, Mat4, Quat, Vec2, Vec3};
use rayon::prelude::*;
use std::path::PathBuf;

// ───────────── Escena ─────────────

/// Letra 5×7, un byte por columna con la fila superior en el bit 0.
const LETRAS: [[u8; 5]; 36] = [
    [0x3E, 0x51, 0x49, 0x45, 0x3E], [0x00, 0x42, 0x7F, 0x40, 0x00], [0x42, 0x61, 0x51, 0x49, 0x46], [0x21, 0x41, 0x45, 0x4B, 0x31],
    [0x18, 0x14, 0x12, 0x7F, 0x10], [0x27, 0x45, 0x45, 0x45, 0x39], [0x3C, 0x4A, 0x49, 0x49, 0x30], [0x01, 0x71, 0x09, 0x05, 0x03],
    [0x36, 0x49, 0x49, 0x49, 0x36], [0x06, 0x49, 0x49, 0x29, 0x1E], [0x7E, 0x11, 0x11, 0x11, 0x7E], [0x7F, 0x49, 0x49, 0x49, 0x36],
    [0x3E, 0x41, 0x41, 0x41, 0x22], [0x7F, 0x41, 0x41, 0x22, 0x1C], [0x7F, 0x49, 0x49, 0x49, 0x41], [0x7F, 0x09, 0x09, 0x09, 0x01],
    [0x3E, 0x41, 0x49, 0x49, 0x7A], [0x7F, 0x08, 0x08, 0x08, 0x7F], [0x00, 0x41, 0x7F, 0x41, 0x00], [0x20, 0x40, 0x41, 0x3F, 0x01],
    [0x7F, 0x08, 0x14, 0x22, 0x41], [0x7F, 0x40, 0x40, 0x40, 0x40], [0x7F, 0x02, 0x0C, 0x02, 0x7F], [0x7F, 0x04, 0x08, 0x10, 0x7F],
    [0x3E, 0x41, 0x41, 0x41, 0x3E], [0x7F, 0x09, 0x09, 0x09, 0x06], [0x3E, 0x41, 0x51, 0x21, 0x5E], [0x7F, 0x09, 0x19, 0x29, 0x46],
    [0x46, 0x49, 0x49, 0x49, 0x31], [0x01, 0x01, 0x7F, 0x01, 0x01], [0x3F, 0x40, 0x40, 0x40, 0x3F], [0x1F, 0x20, 0x40, 0x20, 0x1F],
    [0x3F, 0x40, 0x38, 0x40, 0x3F], [0x63, 0x14, 0x08, 0x14, 0x63], [0x07, 0x08, 0x70, 0x08, 0x07], [0x61, 0x51, 0x49, 0x45, 0x43],
];

fn tinta(letra: usize, x: f32, y: f32) -> bool {
    (0.0..5.0).contains(&x) && (0.0..7.0).contains(&y) && LETRAS[letra][x as usize] >> y as u32 & 1 == 1
}

fn revuelve(a: u32, b: u32) -> u32 {
    let mut h = a.wrapping_mul(0x9E37_79B1) ^ b.wrapping_mul(0x85EB_CA77);
    h = (h ^ h >> 15).wrapping_mul(0x2C1B_3C6D);
    h ^ h >> 12
}

fn azar(a: u32, b: u32) -> f32 {
    revuelve(a, b) as f32 / u32::MAX as f32
}

const PANTALLA: Vec2 = Vec2::new(0.34, 0.22);
/// Altura de letra (mm) de cada renglón de la pantalla.
const ALTURAS: [f32; 14] = [12.0, 8.0, 6.0, 5.0, 4.0, 3.0, 3.0, 2.5, 2.5, 2.0, 2.0, 1.5, 1.5, 1.0];

/// Borde superior de cada renglón y altura, en metros.
fn renglones() -> Vec<(f32, f32)> {
    let mut y = 0.012;
    let mut out = Vec::new();
    for pasada in 0..2 {
        for h in ALTURAS.iter().skip(pasada * 3) {
            let h = h / 1000.0;
            if y + h < PANTALLA.y - 0.008 {
                out.push((y, h));
            }
            y += h * 1.7;
        }
    }
    out
}

fn letra_de(renglon: usize, columna: usize) -> usize {
    revuelve(renglon as u32 + 7, columna as u32 + 100) as usize % 36
}

fn columnas(h: f32) -> usize {
    ((PANTALLA.x - 0.02) / (h * 6.0 / 7.0)) as usize
}

fn pantalla(p: Vec2, filas: &[(f32, f32)]) -> Vec3 {
    let fondo = if p.x > 0.17 { Vec3::new(238.0, 240.0, 244.0) } else { Vec3::new(28.0, 32.0, 44.0) };
    let color = if p.x > 0.17 { Vec3::new(25.0, 28.0, 35.0) } else { Vec3::new(225.0, 228.0, 210.0) };
    for (r, &(y, h)) in filas.iter().enumerate() {
        if p.y >= y && p.y < y + h {
            let u = h / 7.0;
            let c = ((p.x - 0.01) / (6.0 * u)).floor();
            if c >= 0.0 && (c as usize) < columnas(h) && tinta(letra_de(r, c as usize), (p.x - 0.01) / u - c * 6.0, (p.y - y) / u) {
                return color;
            }
        }
    }
    fondo
}

fn ruido(p: Vec2, semilla: u32) -> f32 {
    let (i, f) = (p.floor(), p - p.floor());
    let g = |a: f32, b: f32| azar((i.x + a) as i32 as u32 ^ semilla, (i.y + b) as i32 as u32);
    let s = f * f * (3.0 - 2.0 * f);
    (g(0.0, 0.0) * (1.0 - s.x) + g(1.0, 0.0) * s.x) * (1.0 - s.y) + (g(0.0, 1.0) * (1.0 - s.x) + g(1.0, 1.0) * s.x) * s.y
}

struct Caja {
    centro: Vec3,
    giro: Mat3,
    medio: Vec3,
    tipo: u8,
}

struct Escena {
    cajas: Vec<Caja>,
    filas: Vec<(f32, f32)>,
}

impl Escena {
    fn nueva() -> Self {
        let caja = |c: [f32; 3], g: Mat3, t: [f32; 3], tipo| Caja { centro: c.into(), giro: g, medio: Vec3::from(t) * 0.5, tipo };
        let i = Mat3::IDENTITY;
        Self {
            cajas: vec![
                caja([0.0, 0.135, -0.125], Mat3::from_rotation_x(-0.26), [PANTALLA.x, PANTALLA.y, 0.012], 0),
                caja([0.0, 0.01, 0.01], i, [0.34, 0.02, 0.23], 1),
                caja([0.0, -0.02, 0.05], i, [1.0, 0.04, 0.7], 2),
                caja([0.27, 0.05, 0.02], Mat3::from_rotation_y(0.5), [0.08, 0.10, 0.08], 3),
                caja([0.0, 0.3, -0.32], i, [1.0, 0.7, 0.02], 4),
            ],
            filas: renglones(),
        }
    }

    /// Distancia y color por el rayo (dirección sin normalizar).
    fn rayo(&self, o: Vec3, d: Vec3) -> Option<(f32, Vec3)> {
        let mut mejor: Option<(f32, usize, Vec3)> = None;
        for (i, c) in self.cajas.iter().enumerate() {
            let (o, d) = (c.giro.transpose() * (o - c.centro), c.giro.transpose() * d);
            let (a, b) = ((-c.medio - o) / d, (c.medio - o) / d);
            let (t0, t1) = (a.min(b).max_element(), a.max(b).min_element());
            if t0 < t1 && t0 > 1e-3 && mejor.is_none_or(|m| t0 < m.0) {
                mejor = Some((t0, i, o + d * t0));
            }
        }
        mejor.map(|(t, i, p)| (t, self.color(i, p)))
    }

    fn color(&self, i: usize, p: Vec3) -> Vec3 {
        let c = &self.cajas[i];
        let q = p / c.medio;
        match c.tipo {
            0 if q.z > 0.999 => pantalla(Vec2::new(p.x + PANTALLA.x / 2.0, PANTALLA.y / 2.0 - p.y), &self.filas),
            1 if q.y > 0.999 => {
                // Teclado: teclas de 18 mm con una letra de 5 mm.
                let u = Vec2::new(p.x + 0.153, p.z + 0.1) / 0.018;
                let (t, f) = (u.floor(), u - u.floor());
                if t.x < 0.0 || t.x > 16.0 || t.y < 0.0 || t.y > 5.0 || f.min_element() < 0.06 || f.max_element() > 0.94 {
                    return Vec3::splat(165.0);
                }
                let l = f * 18.0 / 5.0 * 7.0 - Vec2::new(4.0, 4.0);
                if tinta(revuelve(t.x as u32, t.y as u32 + 50) as usize % 36, l.x, l.y) { Vec3::splat(230.0) } else { Vec3::splat(35.0) }
            }
            2 => {
                let v = ruido(Vec2::new(p.x * 30.0, p.z * 400.0), 3) * 0.6 + ruido(Vec2::new(p.x * 200.0, p.z * 1500.0), 5) * 0.4;
                Vec3::new(120.0, 78.0, 45.0).lerp(Vec3::new(190.0, 140.0, 90.0), v)
            }
            3 => if ((p.y * 60.0).floor() + ((p.x + p.z) * 60.0).floor()) as i32 % 2 == 0 { Vec3::new(200.0, 50.0, 40.0) } else { Vec3::new(235.0, 225.0, 210.0) },
            4 => Vec3::new(205.0, 205.0, 195.0) * (0.9 + 0.1 * p.x),
            _ => Vec3::splat(150.0),
        }
    }
}

fn mira(pos: Vec3, a: Vec3) -> Mat4 {
    let z = (a - pos).normalize();
    let x = Vec3::NEG_Y.cross(z).normalize();
    Mat4::from_cols(x.extend(0.0), z.cross(x).extend(0.0), z.extend(0.0), pos.extend(1.0))
}

/// Alguien que rodea el portátil a 35–65 cm. Las vistas de prueba caen entre las de entrenamiento.
fn camara(i: usize, n: usize, prueba: bool) -> Mat4 {
    let s = if prueba { 1000 } else { 0 };
    let r = |k: u32| azar(i as u32 + s, k) - 0.5;
    let az = ((i as f32 + 0.5) / n as f32 - 0.5) * 1.9;
    let el = 0.25 + 0.3 * (i % 3) as f32 + 0.15 * r(1);
    let d = 0.5 + 0.3 * r(2);
    let a = Vec3::new(0.2 * r(3), 0.08 + 0.12 * r(4), -0.06 + 0.1 * r(5));
    mira(a + Vec3::new(az.sin() * el.cos(), el.sin(), az.cos() * el.cos()) * d, a)
}

fn intrinsecos(w: usize) -> Intrinsics {
    let h = w * 3 / 4;
    Intrinsics { fx: w as f32 * 0.73, fy: w as f32 * 0.73, cx: w as f32 * 0.502, cy: h as f32 * 0.497 }
}

/// Foto con 3×3 rayos por píxel. `movida`: la cámara se desplaza 1,5 mm durante la exposición.
fn fotografia(e: &Escena, cam: Mat4, w: usize, ganancia: Vec3, movida: bool, sucia: Option<u32>) -> Imagen {
    let (h, k) = (w * 3 / 4, intrinsecos(w));
    let mut rgb = vec![0u8; w * h * 3];
    rgb.par_chunks_mut(w * 3).enumerate().for_each(|(y, fila)| {
        for x in 0..w {
            let mut s = Vec3::ZERO;
            for j in 0..9 {
                let dc = Vec3::new((x as f32 + (j % 3) as f32 / 3.0 + 1.0 / 6.0 - k.cx) / k.fx, (y as f32 + (j / 3) as f32 / 3.0 + 1.0 / 6.0 - k.cy) / k.fy, 1.0);
                let mut o = cam.w_axis.truncate();
                if movida {
                    let t = ((j * 5 % 9) as f32 / 8.0 - 0.5) * 0.0015;
                    o += (cam.x_axis.truncate() + cam.y_axis.truncate() * 0.4) * t;
                }
                s += e.rayo(o, cam.transform_vector3(dc)).map_or(Vec3::splat(90.0), |r| r.1);
            }
            let r = sucia.map_or(0.0, |f| (azar(f * 7919 + y as u32, x as u32) + azar(f * 104_729 + x as u32, y as u32) - 1.0) * 5.0);
            let c = s / 9.0 * ganancia + r;
            (0..3).for_each(|q| fila[x * 3 + q] = c[q].round().clamp(0.0, 255.0) as u8);
        }
    });
    Imagen { w, h, rgb }
}

fn deriva(cam: Mat4, i: usize, mm: f32, grados: f32) -> Mat4 {
    let v = |s: u32| Vec3::new(azar(i as u32, s) - 0.5, azar(i as u32, s + 1) - 0.5, azar(i as u32, s + 2) - 0.5).normalize();
    let g = Quat::from_axis_angle(v(40), grados.to_radians());
    Mat4::from_rotation_translation(g * Quat::from_mat4(&cam), cam.w_axis.truncate() + v(50) * mm / 1000.0)
}

/// Malla de TSDF como la de la app: vóxel de 1 cm, LiDAR de 256×192 con ruido y las mismas poses con deriva.
fn malla_lidar(e: &Escena, n: usize, mm: f32, grados: f32, ruido_mm: f32, voxel: f32) -> Mesh {
    let (w, h) = (256, 192);
    let k = intrinsecos(w);
    let mut vol = TsdfVolume::new(TsdfParams { voxel_size: voxel, truncation: voxel * 4.0, ..Default::default() });
    for i in 0..n * 3 {
        let cam = camara(i / 3, n, false);
        let cam = Mat4::from_translation(Vec3::new(0.02, 0.01, 0.0) * (i % 3) as f32) * cam;
        let desfase = (azar(i as u32, 90) + azar(i as u32, 91) - 1.0) * 2.4 * ruido_mm / 1000.0;
        let px: Vec<(f32, [u8; 4])> = (0..w * h)
            .into_par_iter()
            .map(|j| {
                let dc = Vec3::new(((j % w) as f32 + 0.5 - k.cx) / k.fx, ((j / w) as f32 + 0.5 - k.cy) / k.fy, 1.0);
                e.rayo(cam.w_axis.truncate(), cam.transform_vector3(dc)).map_or((0.0, [0; 4]), |(z, c)| {
                    let r = (ruido(Vec2::new((j % w) as f32, (j / w) as f32) / 20.0, i as u32) - 0.5) * 2.0 * ruido_mm / 1000.0;
                    (z + desfase + r, [c.z as u8, c.y as u8, c.x as u8, 255])
                })
            })
            .collect();
        let (d, c): (Vec<f32>, Vec<[u8; 4]>) = px.into_iter().unzip();
        vol.integrate(&DepthFrame {
            depth: &d, width: w, height: h, stride: w, confidence: None, min_confidence: 0, intrinsics: k,
            cam_to_world: deriva(cam, i / 3, mm, grados),
            color: Some(ColorImage::Bgra8 { data: c.as_flattened(), stride: w * 4, width: w, height: h }),
        });
    }
    let mut m = extract_mesh(&vol, 1.0);
    m.taubin_smooth(3, 0.5, -0.53);
    m
}

/// Las propias cajas con pocos triángulos grandes, como una malla muy simplificada.
fn malla_exacta(e: &Escena) -> Mesh {
    let mut m = Mesh::default();
    for c in &e.cajas {
        for eje in 0..3 {
            for lado in [-1.0f32, 1.0] {
                let base = m.positions.len() as u32;
                for (a, b) in [(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)] {
                    let mut v = [0.0; 3];
                    (v[eje], v[(eje + 1) % 3], v[(eje + 2) % 3]) = (lado, a, b);
                    m.positions.push((c.giro * (Vec3::from(v) * c.medio) + c.centro).to_array());
                }
                m.indices.extend(if lado > 0.0 { [0, 1, 2, 0, 2, 3] } else { [0, 2, 1, 0, 3, 2] }.map(|i| i + base));
            }
        }
    }
    m
}

// ───────────── Lectura del resultado ─────────────

/// Dibuja una malla: `proyecta` da (x, y, z). Con textura si la hay; si no, color por vértice.
fn dibuja(pos: &[[f32; 3]], idx: &[u32], w: usize, h: usize, persp: bool, proyecta: impl Fn(Vec3) -> Vec3, color: impl Fn([usize; 3], Vec3) -> Vec3) -> (Vec<Vec3>, Vec<f32>) {
    let (mut img, mut z) = (vec![Vec3::ZERO; w * h], vec![f32::INFINITY; w * h]);
    for t in idx.chunks_exact(3) {
        let t = [t[0] as usize, t[1] as usize, t[2] as usize];
        let q = t.map(|i| proyecta(Vec3::from(pos[i])));
        if persp && q.iter().any(|q| q.z < 0.02) {
            continue;
        }
        let inv = if persp { Vec3::new(1.0 / q[0].z, 1.0 / q[1].z, 1.0 / q[2].z) } else { Vec3::ONE };
        escaner_core::atlas::rasteriza(q.map(|q| q.truncate()), w, h, 1e-3, |x, y, b| {
            let b = b * inv;
            let b = b / b.element_sum();
            let d = b.dot(Vec3::new(q[0].z, q[1].z, q[2].z));
            let i = y * w + x;
            if d < z[i] {
                z[i] = d;
                img[i] = color(t, b);
            }
        });
    }
    (img, z)
}

fn texel(m: &MallaTexturizada, t: [usize; 3], b: Vec3) -> Vec3 {
    let uv = (0..3).map(|k| Vec2::from(m.uv[t[k]]) * b[k]).sum::<Vec2>() * Vec2::new(m.ancho as f32, m.alto as f32);
    let p = (uv - 0.5).clamp(Vec2::ZERO, Vec2::new(m.ancho as f32 - 1.001, m.alto as f32 - 1.001));
    let (i, f) = (p.floor(), p - p.floor());
    let g = |x: usize, y: usize| {
        let q = ((i.y as usize + y) * m.ancho + i.x as usize + x) * 3;
        Vec3::new(m.atlas[q] as f32, m.atlas[q + 1] as f32, m.atlas[q + 2] as f32)
    };
    (g(0, 0) * (1.0 - f.x) + g(1, 0) * f.x) * (1.0 - f.y) + (g(0, 1) * (1.0 - f.x) + g(1, 1) * f.x) * f.y
}

enum Modelo<'a> {
    Vertice(&'a Mesh),
    Textura(&'a MallaTexturizada),
}

impl Modelo<'_> {
    fn dibuja(&self, w: usize, h: usize, persp: bool, p: impl Fn(Vec3) -> Vec3) -> (Vec<Vec3>, Vec<f32>) {
        match self {
            Modelo::Vertice(m) => dibuja(&m.positions, &m.indices, w, h, persp, p, |t, b| {
                (0..3).map(|k| Vec3::from(m.colors[t[k]].map(|c| c as f32)) * b[k]).sum()
            }),
            Modelo::Textura(m) => dibuja(&m.posiciones, &m.indices, w, h, persp, p, |t, b| texel(m, t, b)),
        }
    }

    fn vista(&self, cam: Mat4, w: usize) -> (Vec<Vec3>, Vec<f32>) {
        let (k, m) = (intrinsecos(w), cam.inverse());
        self.dibuja(w, w * 3 / 4, true, |p| {
            let c = m.transform_point3(p);
            Vec3::new(k.fx * c.x / c.z + k.cx, k.fy * c.y / c.z + k.cy, c.z)
        })
    }
}

const PASO: f32 = 0.0001; // m por píxel al leer la pantalla de frente

/// Pantalla de frente, a 0,1 mm por píxel, con 5 mm de margen.
fn frente(e: &Escena, m: &Modelo) -> (Vec<Vec3>, usize, usize) {
    let c = &e.cajas[0];
    let (w, h) = (((PANTALLA.x + 0.01) / PASO) as usize, ((PANTALLA.y + 0.01) / PASO) as usize);
    let (img, _) = m.dibuja(w, h, false, |p| {
        let q = c.giro.transpose() * (p - c.centro);
        // Solo lo que está a ±3 cm del plano: la pared queda detrás.
        let z = if q.z.abs() < 0.03 { -q.z } else { 1.0 };
        Vec3::new((q.x + PANTALLA.x / 2.0 + 0.005) / PASO, (PANTALLA.y / 2.0 - q.y + 0.005) / PASO, z)
    });
    (img, w, h)
}

/// Fracción de letras acertadas por altura (mm): cada una se compara con las 36 posibles. Se permite que la
/// palabra (6 letras) esté desplazada hasta 4 mm, porque la deriva mueve el texto sin hacerlo ilegible.
fn lee_pantalla(e: &Escena, m: &Modelo) -> Vec<(f32, f32)> {
    let (img, w, h) = frente(e, m);
    let g: Vec<f32> = img.iter().map(|c| c.dot(Vec3::new(0.3, 0.59, 0.11))).collect();
    // Correlación de una celda de 6×8 unidades (con su margen) con una letra; en valor absoluto por el fondo oscuro.
    let ncc = |l: usize, x0: f32, y0: f32, u: f32| -> f32 {
        let (mut n, mut sa, mut sb, mut saa, mut sbb, mut sab) = (0.0f32, 0.0, 0.0, 0.0, 0.0, 0.0);
        for j in 0..18 {
            for i in 0..14 {
                let (a, b) = (i as f32 * 0.5 - 0.75, j as f32 * 0.5 - 0.75);
                let (x, y) = ((x0 + a * u) / PASO, (y0 + b * u) / PASO);
                if x < 1.0 || y < 1.0 || x >= w as f32 - 2.0 || y >= h as f32 - 2.0 {
                    return 0.0;
                }
                let (xi, yi) = (x as usize, y as usize);
                let (fx, fy) = (x - xi as f32, y - yi as f32);
                let q = yi * w + xi;
                let v = (g[q] * (1.0 - fx) + g[q + 1] * fx) * (1.0 - fy) + (g[q + w] * (1.0 - fx) + g[q + w + 1] * fx) * fy;
                let t = if tinta(l, a, b) { 1.0 } else { 0.0 };
                (n, sa, sb, saa, sbb, sab) = (n + 1.0, sa + v, sb + t, saa + v * v, sbb + t * t, sab + v * t);
            }
        }
        (sab - sa * sb / n) / ((saa - sa * sa / n).max(1.0) * (sbb - sb * sb / n).max(1e-3)).sqrt()
    };
    let mut por_altura: Vec<(f32, f32, f32)> = Vec::new();
    for (r, &(y, h)) in e.filas.iter().enumerate() {
        let u = h / 7.0;
        let palabras: Vec<usize> = (0..columnas(h) / 6).step_by(if h < 0.004 { 2 } else { 1 }).collect();
        let bien: usize = palabras
            .par_iter()
            .map(|&p| {
                let x = |c: usize| 0.015 + (p * 6 + c) as f32 * 6.0 * u;
                if x(0) < 0.18 && x(6) > 0.17 {
                    return 0; // a caballo entre los dos fondos
                }
                let signo = if x(0) > 0.17 { -1.0 } else { 1.0 };
                let suma = |d: Vec2| (0..6).map(|c| signo * ncc(letra_de(r, p * 6 + c), x(c) + d.x, y + 0.005 + d.y, u)).sum::<f32>();
                let mut mejor = (f32::MIN, Vec2::ZERO);
                let mut paso = (u * 0.8).min(0.0005);
                let k = (0.004 / paso) as i32;
                for j in -k..=k {
                    for i in -k..=k {
                        let d = Vec2::new(i as f32, j as f32) * paso;
                        let s = suma(d);
                        if s > mejor.0 { mejor = (s, d) }
                    }
                }
                while paso > 2e-5 {
                    paso *= 0.5;
                    let c = mejor.1;
                    for (i, j) in [(-1.0, 0.0), (1.0, 0.0), (0.0, -1.0), (0.0, 1.0)] {
                        let d = c + Vec2::new(i, j) * paso;
                        let s = suma(d);
                        if s > mejor.0 { mejor = (s, d) }
                    }
                }
                (0..6).filter(|&c| {
                    let v = |l: usize| signo * ncc(l, x(c) + mejor.1.x, y + 0.005 + mejor.1.y, u);
                    let l = letra_de(r, p * 6 + c);
                    (0..36).max_by(|&a, &b| v(a).total_cmp(&v(b))) == Some(l)
                }).count()
            })
            .sum();
        let total = palabras.iter().filter(|&&p| { let x = |c: usize| 0.015 + (p * 6 + c) as f32 * 6.0 * u; !(x(0) < 0.18 && x(6) > 0.17) }).count() * 6;
        match por_altura.iter_mut().find(|a| a.0 == h) {
            Some(a) => (a.1, a.2) = (a.1 + bien as f32, a.2 + total as f32),
            None => por_altura.push((h, bien as f32, total as f32)),
        }
    }
    por_altura.sort_by(|a, b| a.0.total_cmp(&b.0));
    por_altura.into_iter().map(|a| (a.0 * 1000.0, a.1 / a.2.max(1.0))).collect()
}

/// Menor altura a partir de la cual se acierta siempre al menos el 90 % de las letras.
fn minima(l: &[(f32, f32)]) -> f32 {
    l.iter().rev().take_while(|x| x.1 >= 0.9).last().map_or(f32::INFINITY, |x| x.0)
}

fn gris(i: &[Vec3], w: usize, h: usize) -> Vec<Gris> {
    let mut p = vec![Gris { w, h, d: i.iter().map(|c| c.dot(Vec3::new(0.3, 0.59, 0.11)) as u8).collect() }];
    while p.last().unwrap().w > 200 {
        p.push(p.last().unwrap().mitad());
    }
    p
}

/// PSNR (todo, solo pantalla) en una vista no usada. `ajusta`: primero alinea la cámara con el modelo, para no
/// contar como error de color que todo el escaneo esté unos milímetros desplazado.
fn psnr(e: &Escena, m: &Modelo, cam: Mat4, w: usize, ajusta: bool) -> (f64, f64) {
    let h = w * 3 / 4;
    let k = intrinsecos(w);
    let real = fotografia(e, cam, w, Vec3::ONE, false, None);
    let real: Vec<Vec3> = real.rgb.chunks_exact(3).map(|c| Vec3::new(c[0] as f32, c[1] as f32, c[2] as f32)).collect();
    let (mut img, mut z) = m.vista(cam, w);
    let mut usada = cam;
    if ajusta {
        let puntos: Vec<Vec3> = (0..w * h).step_by(37).filter(|&i| z[i] < 5.0 && i % w > 20 && i % w < w - 20 && i / w > 20 && i / w < h - 20)
            .map(|i| cam.transform_point3(k.unproject((i % w) as f32 + 0.5, (i / w) as f32 + 0.5, z[i]))).collect();
        let v = Vistas { muestras: (0..puntos.len() as u32).collect(), pesos: vec![1.0; puntos.len()] };
        let (pr, pm) = (gris(&real, w, h), gris(&img, w, h));
        let i = cam.inverse();
        let p0 = Pose { r: Mat3::from_mat4(i), t: i.w_axis.truncate() };
        let r = alinea(&puntos, &[Foto { piramide: &pr, k, vistas: &v }, Foto { piramide: &pm, k, vistas: &v }], &[p0, p0], &|_| true);
        let mat = |p: Pose| Mat4::from_translation(p.t) * Mat4::from_mat3(p.r);
        // La cámara real vista desde el marco del modelo.
        let w2c = mat(r[0]) * mat(r[1]).inverse() * i;
        usada = w2c.inverse();
        (img, z) = m.vista(usada, w);
    }
    let _ = usada;
    let c = &e.cajas[0];
    let (mut s, mut n, mut sp, mut np) = (0f64, 0f64, 0f64, 0f64);
    for i in 0..w * h {
        if z[i] > 5.0 {
            continue;
        }
        let d = cam.transform_vector3(Vec3::new(((i % w) as f32 + 0.5 - k.cx) / k.fx, ((i / w) as f32 + 0.5 - k.cy) / k.fy, 1.0));
        let Some((t, _)) = e.rayo(cam.w_axis.truncate(), d) else { continue };
        let q = c.giro.transpose() * (cam.w_axis.truncate() + d * t - c.centro);
        let x = (img[i] - real[i]).length_squared() as f64 / 3.0;
        (s, n) = (s + x, n + 1.0);
        if q.z > c.medio.z - 1e-4 && q.x.abs() < c.medio.x - 0.005 && q.y.abs() < c.medio.y - 0.005 {
            (sp, np) = (sp + x, np + 1.0);
        }
    }
    let p = |s: f64, n: f64| 10.0 * (255.0f64.powi(2) / (s / n.max(1.0)).max(1e-9)).log10();
    (p(s, n), p(sp, np))
}

fn guarda(ruta: PathBuf, img: &[Vec3], w: usize, h: usize) {
    let b: Vec<u8> = img.iter().flat_map(|c| c.to_array().map(|x| x.clamp(0.0, 255.0) as u8)).collect();
    std::fs::write(ruta, jpeg(&b, w, h, 92).unwrap()).unwrap();
}

fn ganancia(i: usize) -> Vec3 {
    let g = 1.0 + (azar(i as u32, 70) - 0.5) * 0.24;
    Vec3::new(g * (1.0 + (azar(i as u32, 71) - 0.5) * 0.06), g, g * (1.0 + (azar(i as u32, 72) - 0.5) * 0.06))
}

/// Las fotos dependen solo del ancho; la deriva está en las poses. Se guardan para no repetirlas.
fn fotos(e: &Escena, dir: &std::path::Path, n: usize, w: usize) {
    std::fs::create_dir_all(dir).unwrap();
    for i in 0..n {
        let r = dir.join(format!("{i:05}.jpg"));
        if !r.exists() {
            let f = fotografia(e, camara(i, n, false), w, ganancia(i), i % 6 == 4, Some(i as u32 + 1));
            std::fs::write(r, jpeg(&f.rgb, f.w, f.h, 92).unwrap()).unwrap();
        }
    }
}

fn dataset(n: usize, w: usize, mm: f32, grados: f32) -> Vec<Photo> {
    (0..n).map(|i| Photo { name: format!("{i:05}.jpg"), width: w as u32, height: w as u32 * 3 / 4, intrinsics: intrinsecos(w), cam_to_world: deriva(camara(i, n, false), i, mm, grados) }).collect()
}

fn env(k: &str, d: &str) -> String {
    std::env::var(k).unwrap_or(d.into())
}

#[test]
#[ignore = "medición larga"]
fn medir() {
    let dir = PathBuf::from(env("ESC_TEXTURA_DIR", "target/textura"));
    let w: usize = env("ANCHO", "1920").parse().unwrap();
    let n: usize = env("FOTOS", "36").parse().unwrap();
    let (caso, tipo) = (env("CASO", "deriva"), env("MALLA", "lidar"));
    let (mm, gr) = if caso == "deriva" { (3.0, 0.1) } else { (0.0, 0.0) };
    let e = Escena::nueva();
    let img = dir.join(format!("fotos_{w}_{n}"));
    fotos(&e, &img, n, w);
    let lidar = malla_lidar(&e, n, mm, gr, if caso == "deriva" { 5.0 } else { 0.0 }, 0.01);
    let malla = if tipo == "exacta" { malla_exacta(&e) } else { lidar.clone() };
    let vistas: Vec<Mat4> = (0..4).map(|i| camara(i, 4, true)).collect();
    let mide = |nombre: &str, m: &Modelo, mb: f64, extra: String| {
        let l = lee_pantalla(&e, m);
        let p: Vec<_> = vistas.iter().flat_map(|&c| [psnr(&e, m, c, 1280, false), psnr(&e, m, c, 1280, true)]).collect();
        let media = |a: usize, f: fn(&(f64, f64)) -> f64| p.iter().skip(a).step_by(2).map(f).sum::<f64>() / vistas.len() as f64;
        println!("{caso}/{tipo}/{w} {nombre:<12} PSNR {:.2} (pantalla {:.2}) · ajustando cámara {:.2} ({:.2}) · letra mínima {} mm · {mb:.2} MB · {extra}",
            media(0, |x| x.0), media(0, |x| x.1), media(1, |x| x.0), media(1, |x| x.1), minima(&l));
        println!("    aciertos: {}", l.iter().map(|x| format!("{}mm {:.0}%", x.0, x.1 * 100.0)).collect::<Vec<_>>().join(" · "));
        let (f, a, b) = frente(&e, m);
        guarda(dir.join(format!("{caso}_{tipo}_{w}_{nombre}_pantalla.jpg")), &f, a, b);
        let (f, _) = m.vista(vistas[1], 1280);
        guarda(dir.join(format!("{caso}_{tipo}_{w}_{nombre}_vista.jpg")), &f, 1280, 960);
    };
    let variantes = env("VARIANTES", "vertice,completa,sin_alinear");
    for v in variantes.split(',') {
        if v == "vertice" {
            mide(v, &Modelo::Vertice(&lidar), (lidar.vertex_count() * 27 + lidar.triangle_count() * 13) as f64 / 1e6, format!("{} triángulos", lidar.triangle_count()));
            continue;
        }
        let mut op = Opciones::default();
        let mut calidad = 85;
        for x in v.split('+') {
            match x {
                "completa" => {}
                "sin_alinear" | "brillo" => op.alinear = false,
                "sin_nivelar" => op.nivelar = false,
                _ if x.starts_with('d') => op.detalle = x[1..].parse().unwrap(),
                _ if x.starts_with('q') => calidad = x[1..].parse().unwrap(),
                _ if x.starts_with('s') => op.suavidad = x[1..].parse().unwrap(),
                _ if x.starts_with('a') => op.max_lado = x[1..].parse().unwrap(),
                _ => panic!("variante {x}"),
            }
        }
        let mut f = dataset(n, w, mm, gr);
        let t = std::time::Instant::now();
        if v.contains("brillo") {
            // El alineado anterior, para comparar.
            let p = escaner_core::textura::poses_por_brillo(&malla, &f, &|i| lee_jpeg(&img.join(format!("{i:05}.jpg"))), &|_| true).unwrap();
            f.iter_mut().zip(&p).for_each(|(f, p)| f.cam_to_world = (Mat4::from_translation(p.t) * Mat4::from_mat3(p.r)).inverse());
        }
        let (mut m, inf) = texturiza(&malla, &f, &|i| lee_jpeg(&img.join(&f[i].name)), &op, &|_| true).unwrap();
        let j = jpeg(&m.atlas, m.ancho, m.alto, calidad).unwrap();
        let seg = t.elapsed().as_secs_f32();
        let base = dir.join(format!("{caso}_{tipo}_{w}_{v}"));
        let mb = m.escribe(base.with_extension("glb"), &j).unwrap() as f64 / 1e6;
        let usdz = m.escribe(base.with_extension("usdz"), &j).unwrap() as f64 / 1e6;
        std::fs::write(base.with_extension("jpg"), &j).unwrap();
        // Se mide lo que queda tras comprimir.
        m.atlas = lee_jpeg(&base.with_extension("jpg")).unwrap().rgb;
        mide(v, &Modelo::Textura(&m), mb, format!("USDZ {usdz:.2} · {seg:.1} s {:?} · atlas {}×{} · {inf:?}", inf.tiempos.map(|t| (t * 10.0).round() / 10.0), m.ancho, m.alto));
    }
}

/// Dataset en disco → C → GLB y USDZ, con deriva: el texto de 4 mm debe leerse, y sin fotos no.
/// Píxeles (RMS) en que no coinciden las fotos: cada punto se coloca donde mejor encaja con lo que ven todas. Es lo que
/// emborrona unas gaussianas, y no depende del marco común ni de que la malla sea exacta.
fn desacuerdo(reales: &[Mat4], fotos: &[Photo], m: &Mesh) -> f32 {
    let (mut suma, mut cuenta) = (0.0, 0);
    for p in m.positions.iter().step_by((m.positions.len() / 2000).max(1)).map(|p| Vec3::from(*p)) {
        let vistas: Vec<(Mat4, Vec2, f32)> = reales.iter().zip(fotos).filter_map(|(r, f)| {
            let c = r.inverse().transform_point3(p);
            let k = f.intrinsics;
            let uv = Vec2::new(c.x / c.z * k.fx, c.y / c.z * k.fy);
            let dentro = c.z > 0.1 && uv.x.abs() < f.width as f32 / 2.0 && uv.y.abs() < f.height as f32 / 2.0;
            dentro.then(|| (f.cam_to_world.inverse(), uv, k.fx))
        }).collect();
        if vistas.len() < 3 {
            continue;
        }
        let mut x = p;
        let mut error = 0.0;
        for _ in 0..5 {
            let (mut a, mut b) = (glam::Mat3::ZERO, Vec3::ZERO);
            error = 0.0;
            for (w2c, uv, f) in &vistas {
                let c = w2c.transform_point3(x);
                let r = glam::Mat3::from_mat4(*w2c).transpose();
                let e = Vec2::new(c.x, c.y) / c.z * *f - *uv;
                for (j, e) in [(r * Vec3::new(1.0, 0.0, -c.x / c.z) * (f / c.z), e.x), (r * Vec3::new(0.0, 1.0, -c.y / c.z) * (f / c.z), e.y)] {
                    a += glam::Mat3::from_cols(j * j.x, j * j.y, j * j.z);
                    b -= j * e;
                }
                error += e.length_squared();
            }
            x += a.inverse() * b;
        }
        suma += error;
        cuenta += vistas.len();
    }
    (suma / cuenta as f32).sqrt()
}

/// Lo mismo con lo que hace la app: más fotos y más resolución.
#[test]
#[ignore = "medición larga"]
fn medir_desacuerdo() {
    let e = Escena::nueva();
    let (n, w): (usize, usize) = (env("FOTOS", "30").parse().unwrap(), env("ANCHO", "1920").parse().unwrap());
    let dir = std::env::temp_dir().join(format!("escaner_desacuerdo_{}", std::process::id()));
    fotos(&e, &dir, n, w);
    let (m, f) = (malla_lidar(&e, n, 3.0, 0.1, 5.0, 0.01), dataset(n, w, 3.0, 0.1));
    let reales: Vec<Mat4> = (0..n).map(|i| camara(i, n, false)).collect();
    let antes = desacuerdo(&reales, &f, &m);
    for (nombre, malla) in [("LiDAR", &m), ("exacta", &malla_exacta(&e))] {
        let p = escaner_core::textura::poses_alineadas(malla, &f, &|i| lee_jpeg(&dir.join(&f[i].name)), &|_| true).unwrap();
        let g: Vec<Photo> = f.iter().zip(&p).map(|(f, p)| {
            let mut c = Mat4::from_mat3(p.r);
            c.w_axis = p.t.extend(1.0);
            Photo { cam_to_world: c.inverse(), ..f.clone() }
        }).collect();
        println!("{n} fotos de {w}, malla {nombre}: desacuerdo {antes:.2} → {:.2} px", desacuerdo(&reales, &g, &m));
    }
    std::fs::remove_dir_all(dir).unwrap();
}

#[test]
fn texto_legible_con_deriva() {
    use escaner_core::textura_ffi::{EscTexturaInforme, EscTexturaOpciones, esc_textura_exportar};
    use std::ffi::CString;
    use std::fmt::Write;
    let e = Escena::nueva();
    let (n, w) = (15, 960);
    let dir = std::env::temp_dir().join(format!("escaner_textura_{}", std::process::id()));
    fotos(&e, &dir.join("images"), n, w);
    let f = dataset(n, w, 3.0, 0.1);
    let (mut cam, mut img) = (String::new(), String::new());
    for (i, f) in f.iter().enumerate() {
        let (k, m) = (f.intrinsics, f.cam_to_world.inverse());
        let (q, t) = (Quat::from_mat4(&m), m.w_axis);
        writeln!(cam, "{} PINHOLE {} {} {} {} {} {}", i + 1, f.width, f.height, k.fx, k.fy, k.cx, k.cy).unwrap();
        writeln!(img, "{} {} {} {} {} {} {} {} {} {}\n", i + 1, q.w, q.x, q.y, q.z, t.x, t.y, t.z, i + 1, f.name).unwrap();
    }
    std::fs::create_dir_all(dir.join("sparse/0")).unwrap();
    std::fs::write(dir.join("sparse/0/cameras.txt"), cam).unwrap();
    std::fs::write(dir.join("sparse/0/images.txt"), img).unwrap();

    let m = malla_lidar(&e, n, 3.0, 0.1, 5.0, 0.01);
    let c = |p: PathBuf| CString::new(p.to_str().unwrap()).unwrap();
    let (d, glb, usdz) = (c(dir.clone()), c(dir.join("a.glb")), c(dir.join("a.usdz")));
    let op = EscTexturaOpciones { max_lado: 0, calidad: 0, detalle: 0.0, sin_alinear: 0, sin_nivelar: 0, poses: std::ptr::null() };
    let mut inf = EscTexturaInforme::default();
    let mut error = [0i8; 200];
    let llama = |d: *const std::ffi::c_char, progreso, inf: &mut EscTexturaInforme, error: &mut [i8; 200]| unsafe {
        esc_textura_exportar(d, m.positions.as_ptr() as _, m.colors.as_ptr() as _, m.positions.len() as u64, m.indices.as_ptr(), m.triangle_count() as u64,
            op, glb.as_ptr(), usdz.as_ptr(), progreso, std::ptr::null_mut(), inf, error.as_mut_ptr() as _, 200)
    };
    assert_eq!(llama(d.as_ptr(), None, &mut inf, &mut error), 0);
    assert_eq!(std::fs::metadata(dir.join("a.glb")).unwrap().len(), inf.glb_bytes);
    assert!(inf.glb_bytes < 2_000_000 && inf.usdz_bytes > 0 && inf.sin_foto < 0.2 && inf.correccion_mm > 1.0, "{} bytes, {} mm", inf.glb_bytes, inf.correccion_mm);
    // Cancelar y errores.
    unsafe extern "C" fn para(x: f32, _: *mut std::ffi::c_void) -> u8 { (x < 0.3) as u8 }
    assert_eq!(llama(d.as_ptr(), Some(para), &mut inf, &mut error), 1);
    assert_eq!(llama(glb.as_ptr(), None, &mut inf, &mut error), -1);
    assert!(error[0] != 0);

    let (t, _) = texturiza(&m, &f, &|i| lee_jpeg(&dir.join("images").join(&f[i].name)), &Opciones::default(), &|_| true).unwrap();
    let con = lee_pantalla(&e, &Modelo::Textura(&t));
    let sin = lee_pantalla(&e, &Modelo::Vertice(&m));
    assert!(minima(&con) <= 4.0, "{con:?}");
    assert!(minima(&sin) > 12.0, "{sin:?}");

    // Alinear el dataset antes de entrenar: giro relativo entre fotos seguidas, que no depende del marco común.
    use escaner_core::textura_ffi::{EscFotosAlineadas, esc_fotos_alinear};
    m.write_ply(dir.join("malla.ply")).unwrap();
    let ply = c(dir.join("malla.ply"));
    let lee = |x: &str| std::fs::read_to_string(dir.join("sparse/0").join(x)).unwrap();
    let reales: Vec<Mat4> = (0..n).map(|i| camara(i, n, false)).collect();
    let desacuerdo = || desacuerdo(&reales, &escaner_core::colmap::read_photos(&dir).unwrap(), &m);
    let mut al = EscFotosAlineadas::default();
    let alinea = |ply: &CString, progreso, al: &mut EscFotosAlineadas| unsafe {
        esc_fotos_alinear(d.as_ptr(), ply.as_ptr(), progreso, std::ptr::null_mut(), al, std::ptr::null_mut(), 0)
    };
    let (original, antes) = (lee("images.txt"), desacuerdo());
    assert_eq!((alinea(&ply, Some(para), &mut al), alinea(&glb, None, &mut al)), (1, -1));
    assert_eq!(lee("images.txt"), original);
    assert_eq!(alinea(&ply, None, &mut al), 0);
    let (corregido, despues) = (lee("images.txt"), desacuerdo());
    println!("desacuerdo entre fotos: {antes:.2} → {despues:.2} px; corrección {:.2} mm, {:.3}°", al.correccion_mm, al.correccion_grados);
    assert!(al.fotos == n as u32 && despues < 0.7 * antes, "{antes} → {despues}");
    assert_eq!((lee("images_arkit.txt"), corregido.lines().count()), (original.clone(), original.lines().count()));
    // Repetir parte otra vez de las originales.
    assert_eq!(alinea(&ply, None, &mut al), 0);
    assert_eq!(lee("images_arkit.txt"), original);
    assert!((desacuerdo() - despues).abs() < 0.05);
    std::fs::remove_dir_all(dir).unwrap();
}
