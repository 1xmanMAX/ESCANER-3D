//! Los bordes rectos, desde las fotos. El LiDAR pierde entre 1 y 2 cm en el canto de una tapa, una mesa o una puerta, y deja un contorno ondulado: ni con
//! vóxeles más finos vuelve. La cara sí la mide bien; dónde acaba, lo dicen las fotos.
//!
//! Cada cara plana y casi rectangular se mira en varias fotos llevadas a su plano. El borde de la cara cae en el mismo sitio en todas; lo que hay detrás se mueve
//! de una a otra. Por cada lado libre (que no toca otra superficie) se busca la recta más exterior que está quieta en la mayoría de las fotos, y la cara se
//! completa hasta ahí. Sin esa recta, el lado se queda donde estaba.

use crate::caras_lidar::{CaraPlana, pon};
use crate::colmap::Photo;
use crate::mesh::Mesh;
use crate::notas;
use crate::planos::{ParamsPlanos, detectar};
use crate::spatial::HashGrid;
use crate::textura::Imagen;
use glam::{Vec2, Vec3};
use rayon::prelude::*;
use std::ffi::{CStr, c_char, c_void};

#[derive(Clone, Copy, Debug)]
pub struct Ajustes {
    /// Hasta dónde se busca el borde, hacia dentro y hacia fuera del de la malla (m).
    pub dentro: f32,
    pub fuera: f32,
    /// Parte del rectángulo que ha de llenar la cara medida.
    pub lleno: f32,
    /// Salto de gris a través del borde, y parte del lado en que ha de verse.
    pub salto: f32,
    pub parte: f32,
    /// Cuánto baja esa parte justo por fuera.
    pub cae: f32,
    /// Cuánto se pueden apartar sus sitios de la recta (m, media cuadrática).
    pub aparta: f32,
    pub fotos: usize,
}

impl Default for Ajustes {
    fn default() -> Self {
        Self { dentro: 0.025, fuera: 0.045, lleno: 0.75, salto: 9.0, parte: 0.6, cae: 0.45, aparta: 0.0015, fotos: 12 }
    }
}

#[derive(Clone, Copy, Debug, Default)]
pub struct Nota { pub visto: f32, pub cae: f32, pub cubre: f32, pub aparta: f32 }

#[derive(Clone, Debug, Default)]
pub struct Informe {
    /// Caras miradas, y las que han cambiado.
    pub caras: usize,
    pub puestas: Vec<CaraPlana>,
    /// De cada una, qué lados han encontrado las fotos: −x, +x, −y, +y.
    pub vistos: Vec<[bool; 4]>,
    /// De cada lado encontrado: en qué parte se ve, cuánto cae por fuera, qué parte del lado cubren sus sitios y cuánto se apartan de la recta (m).
    pub notas: Vec<[Nota; 4]>,
    /// Lo que se ha movido cada lado encontrado (m, hacia fuera).
    pub lados: Vec<f32>,
}

/// Lo que se repone de una cara grande o tumbada: solo la franja de cada borde encontrado. Dentro puede haber cosas finas encima.
const FRANJA: f32 = 0.045;

/// Rectángulo en su plano: `x`, `y` unitarios, `n` hacia fuera; lados en [lo, hi] por eje.
#[derive(Clone, Copy, Debug)]
struct Cara { o: Vec3, x: Vec3, y: Vec3, n: Vec3, lo: Vec2, hi: Vec2 }

impl Cara {
    fn en(&self, u: f32, v: f32) -> Vec3 { self.o + self.x * u + self.y * v }
    fn uv(&self, p: Vec3) -> (Vec2, f32) { let d = p - self.o; (Vec2::new(d.dot(self.x), d.dot(self.y)), d.dot(self.n)) }
    fn lado(&self) -> Vec2 { self.hi - self.lo }
}

/// El rectángulo menor de los puntos, sin contar un 1 % por cada lado, y qué parte llenan.
fn rectangulo(p: &[Vec3], n: Vec3, paso: f32) -> Option<(Cara, f32)> {
    let c = p.iter().sum::<Vec3>() / p.len() as f32;
    let a = n.any_orthonormal_vector();
    let b = n.cross(a);
    let w: Vec<Vec2> = p.iter().map(|p| Vec2::new((*p - c).dot(a), (*p - c).dot(b))).collect();
    let tramo = |g: f32, eje: usize| {
        let (s, k) = g.sin_cos();
        let mut t: Vec<f32> = w.iter().step_by((w.len() / 3000).max(1)).map(|p| if eje == 0 { p.x * k + p.y * s } else { p.y * k - p.x * s }).collect();
        t.sort_unstable_by(f32::total_cmp);
        (t[t.len() / 100], t[t.len() - 1 - t.len() / 100])
    };
    let area = |g: f32| { let (x, y) = (tramo(g, 0), tramo(g, 1)); (x.1 - x.0) * (y.1 - y.0) };
    let g = (0..180).map(|g| (g as f32 * 0.5).to_radians()).map(|g| (area(g), g)).min_by(|a, b| a.0.total_cmp(&b.0))?.1;
    let (s, k) = g.sin_cos();
    let (x, y, tx, ty) = (a * k + b * s, b * k - a * s, tramo(g, 0), tramo(g, 1));
    let cara = Cara { o: c, x, y, n, lo: Vec2::new(tx.0, ty.0), hi: Vec2::new(tx.1, ty.1) };
    let l = cara.lado();
    let (nx, ny) = ((l.x / paso) as usize + 1, (l.y / paso) as usize + 1);
    if nx * ny > 4_000_000 { return None }
    let mut hay = vec![false; nx * ny];
    for q in p { let q = cara.uv(*q).0 - cara.lo; if q.x >= 0.0 && q.y >= 0.0 && q.x < l.x && q.y < l.y { hay[(q.y / paso) as usize * nx + (q.x / paso) as usize] = true } }
    Some((cara, hay.iter().filter(|h| **h).count() as f32 / (nx * ny) as f32))
}

/// Una foto llevada al plano: grises, y 0 donde no se ve. En 8 bits: hay más de mil a la vez.
struct Plana { g: Vec<u8>, w: usize, h: usize, paso: f32, lo: Vec2 }

impl Plana {
    fn lee(&self, q: Vec2) -> f32 {
        let p = (q - self.lo) / self.paso - 0.5;
        if p.x < 0.0 || p.y < 0.0 { return f32::NAN }
        let (i, j) = (p.x as usize, p.y as usize);
        if i + 1 >= self.w || j + 1 >= self.h { return f32::NAN }
        let (a, b, k) = (p.x.fract(), p.y.fract(), j * self.w + i);
        let q = [self.g[k], self.g[k + 1], self.g[k + self.w], self.g[k + self.w + 1]];
        if q.contains(&0) { return f32::NAN }
        let q = q.map(|q| q as f32);
        (q[0] * (1.0 - a) + q[1] * a) * (1.0 - b) + (q[2] * (1.0 - a) + q[3] * a) * b
    }
}

const MARGEN: f32 = 0.055;

fn aplana(f: &Photo, img: &Imagen, fondo: &notas::Mapa, e: f32, c: &Cara, paso: f32) -> Plana {
    let lo = c.lo - MARGEN;
    let (w, h) = (((c.lado().x + 2.0 * MARGEN) / paso) as usize, ((c.lado().y + 2.0 * MARGEN) / paso) as usize);
    let (inv, k) = (f.cam_to_world.inverse(), f.intrinsics.scaled(img.w as f32 / f.width as f32, img.h as f32 / f.height as f32));
    // Cuántos píxeles de la foto hay por casilla: se promedian, para que no baile.
    let z = inv.transform_point3(c.en(0.0, 0.0)).z.max(0.05);
    let n = (k.fx * paso / z).ceil().clamp(1.0, 4.0) as usize;
    let g = (0..w * h).into_par_iter().map(|i| {
        let mut s = 0.0;
        for q in 0..n * n {
            let u = lo + Vec2::new((i % w) as f32 + ((q % n) as f32 + 0.5) / n as f32, (i / w) as f32 + ((q / n) as f32 + 0.5) / n as f32) * paso;
            let p = inv.transform_point3(c.en(u.x, u.y));
            let Some((x, y)) = k.project(p) else { return 0 };
            if x < 1.0 || y < 1.0 || x >= img.w as f32 - 2.0 || y >= img.h as f32 - 2.0 { return 0 }
            if q == 0 {
                // Tapado por algo que está claramente delante.
                let d = fondo.z[((y * e) as usize).min(fondo.h - 1) * fondo.w + ((x * e) as usize).min(fondo.w - 1)];
                if d > 0.0 && d < p.z - 0.05 { return 0 }
            }
            let (x, y) = (x - 0.5, y - 0.5);
            let (a, b, o) = (x.fract(), y.fract(), (y as usize * img.w + x as usize) * 3);
            let l = |o: usize| (77 * img.rgb[o] as u32 + 150 * img.rgb[o + 1] as u32 + 29 * img.rgb[o + 2] as u32) as f32 / 256.0;
            s += (l(o) * (1.0 - a) + l(o + 3) * a) * (1.0 - b) + (l(o + 3 * img.w) * (1.0 - a) + l(o + 3 * img.w + 3) * a) * b;
        }
        (s / (n * n) as f32).round().clamp(1.0, 255.0) as u8
    }).collect();
    Plana { g, w, h, paso, lo }
}

/// Lo que hay que mover `b` para que su interior case con el de `a`: traslación y deformación afín, por Gauss-Newton. `None` = sin dibujo o no casa.
fn casa(a: &Plana, b: &Plana, c: &Cara) -> Option<[f32; 6]> {
    let (lo, hi) = (c.lo + 0.02, c.hi - 0.02);
    if (hi - lo).min_element() < 0.03 { return None }
    let (m, r) = ((lo + hi) * 0.5, (hi - lo) * 0.5);
    let n = 90;
    let q: Vec<Vec2> = (0..n * n).map(|i| m + r * Vec2::new((i % n) as f32 / (n - 1) as f32 * 2.0 - 1.0, (i / n) as f32 / (n - 1) as f32 * 2.0 - 1.0)).collect();
    let va: Vec<f32> = q.iter().map(|q| a.lee(*q)).collect();
    let mut t = [0.0f32; 6];
    let mira = |t: &[f32; 6], q: Vec2| { let s = (q - m) / r; q + Vec2::new(t[0] + t[2] * s.x + t[3] * s.y, t[1] + t[4] * s.x + t[5] * s.y) };
    for (vuelta, h) in [0.006f32, 0.006, 0.004, 0.003, 0.002, 0.002, 0.0015, 0.001, 0.001, 0.001].into_iter().enumerate() {
        let grados = if vuelta < 4 { 2 } else { 6 };
        let vb: Vec<f32> = q.iter().map(|q| b.lee(mira(&t, *q))).collect();
        let (mut sa, mut sb, mut saa, mut sab, mut k) = (0.0, 0.0, 0.0, 0.0, 0.0);
        for (x, y) in va.iter().zip(&vb).filter(|(x, y)| (**x + **y).is_finite()) { sa += x; sb += y; k += 1.0 }
        if k < 0.4 * q.len() as f32 { return None }
        let (ma, mb) = (sa / k, sb / k);
        for (x, y) in va.iter().zip(&vb).filter(|(x, y)| (**x + **y).is_finite()) { saa += (y - mb) * (y - mb); sab += (x - ma) * (y - mb) }
        if saa < 16.0 * k { return None }
        let gana = (sab / saa).clamp(0.3, 3.0);
        let (mut hh, mut v) = ([[0f64; 6]; 6], [0f64; 6]);
        for (i, q) in q.iter().enumerate() {
            let p = mira(&t, *q);
            let (gx, gy) = ((b.lee(p + Vec2::X * h) - b.lee(p - Vec2::X * h)) / (2.0 * h) * gana, (b.lee(p + Vec2::Y * h) - b.lee(p - Vec2::Y * h)) / (2.0 * h) * gana);
            let e = (vb[i] - mb) * gana + ma - va[i];
            if !(gx + gy + e).is_finite() { continue }
            let (s, w) = ((*q - m) / r, 1.0 / (1.0 + (e / 15.0).powi(2)));
            let j = [gx, gy, gx * s.x, gx * s.y, gy * s.x, gy * s.y];
            for a in 0..grados { v[a] -= (w * j[a] * e) as f64; for b in 0..grados { hh[a][b] += (w * j[a] * j[b]) as f64 } }
        }
        let traza = (0..grados).map(|a| hh[a][a]).fold(0.0, f64::max);
        for a in 0..6 { hh[a][a] += if a < grados { 1e-4 * traza + 1e-9 } else { 1.0 } }
        for i in 0..6 { for j in i + 1..6 { let f = hh[j][i] / hh[i][i]; for k in i..6 { hh[j][k] -= f * hh[i][k] } v[j] -= f * v[i] } }
        for i in (0..6).rev() { v[i] = (v[i] - (i + 1..6).map(|k| hh[i][k] * v[k]).sum::<f64>()) / hh[i][i] }
        for a in 0..6 { t[a] += (v[a] as f32).clamp(-0.004, 0.004) }
        if t[0].hypot(t[1]) > 0.02 { return None }
    }
    // ¿Casa de verdad?
    let vb: Vec<f32> = q.iter().map(|q| b.lee(mira(&t, *q))).collect();
    let p: Vec<(f32, f32)> = va.iter().zip(&vb).filter(|(x, y)| (**x + **y).is_finite()).map(|(x, y)| (*x, *y)).collect();
    let k = p.len() as f32;
    let (ma, mb) = (p.iter().map(|p| p.0).sum::<f32>() / k, p.iter().map(|p| p.1).sum::<f32>() / k);
    let (mut aa, mut bb, mut ab) = (0.0, 0.0, 0.0);
    for (x, y) in p { aa += (x - ma).powi(2); bb += (y - mb).powi(2); ab += (x - ma) * (y - mb) }
    (ab / (aa * bb).sqrt() > 0.75).then_some(t)
}

/// Si la cara está en realidad más cerca o más lejos, o inclinada, su dibujo se corre de una foto a otra según desde dónde se mira (paralaje). De esos
/// corrimientos sale cuánto: altura sobre el plano en el centro, y lo que cambia hasta cada borde. `ojos`: cada cámara en los ejes de la cara.
fn altura(planas: &[(Plana, [f32; 6])], ojos: &[Vec3], c: &Cara) -> ([f32; 3], impl Fn(Vec2) -> Vec2 + use<>) {
    let (m, r) = ((c.lo + c.hi) * 0.5, ((c.hi - c.lo) * 0.5) - 0.02);
    let ojos = ojos.to_vec();
    let mira = { let ojos = ojos.clone(); move |q: Vec2| ojos.iter().map(|o| (q - o.truncate()) / o.z).sum::<Vec2>() / ojos.len() as f32 };
    // Lo que se aparta la altura de lo medido: unos 8 mm; lo que baila cada foto: 2,5 mm.
    let (mut hh, mut v) = (glam::Mat3::from_diagonal(Vec3::splat(1.0 / 0.008f32.powi(2))), Vec3::ZERO);
    for (x, o) in planas.iter().zip(&ojos) {
        for i in 0..9 {
            let s = Vec2::new((i % 3) as f32 - 1.0, (i / 3) as f32 - 1.0);
            let q = m + r * s;
            let t = Vec2::new(x.1[0] + x.1[2] * s.x + x.1[3] * s.y, x.1[1] + x.1[4] * s.x + x.1[5] * s.y);
            let d = (q - o.truncate()) / o.z - mira(q);
            let b = Vec3::new(1.0, s.x, s.y);
            let w = 1.0 / (9.0 * 0.0025f32.powi(2));
            hh += glam::Mat3::from_cols(b * b.x, b * b.y, b * b.z) * (w * d.length_squared());
            v += b * (w * d.dot(t));
        }
    }
    let h = hh.inverse() * v;
    (h.to_array(), mira)
}

/// ¿Sale otra superficie de ese lado? Entonces no es un borde: es una esquina o la cara sigue.
fn toca(malla: &[Vec3], red: &HashGrid, c: &Cara, eje: usize, alto: bool) -> bool {
    let (lo, hi) = if eje == 0 { (c.lo.y, c.hi.y) } else { (c.lo.x, c.hi.x) };
    let b = [c.lo, c.hi][alto as usize][eje];
    let signo = if alto { 1.0 } else { -1.0 };
    let n = (((hi - lo) / 0.02) as usize).max(3);
    let mut hay = 0;
    for k in 0..n {
        let t = lo + (hi - lo) * (k as f32 + 0.5) / n as f32;
        let p = if eje == 0 { c.en(b, t) } else { c.en(t, b) };
        let mut si = 0;
        red.for_each_within(malla, p, 0.075, |i, _| {
            let (q, z) = c.uv(malla[i as usize]);
            let s = (if eje == 0 { q.x } else { q.y } - b) * signo;
            // Fuera de la banda del propio borde, que el LiDAR redondea. Lo de detrás no cuenta: suelen ser los faldones que deja hasta el fondo.
            if s.hypot(z) > 0.045 && (s > 0.03 && z > -0.012 || z > 0.03 && s > -0.03) { si += 1 }
        });
        hay += (si >= 4) as usize;
    }
    hay * 3 > n
}

/// Un lado que toca otra superficie (la bisagra de una tapa): cuánto hay hasta donde se cruzan los dos planos, y el otro (normal y punto). En la malla la esquina sale redondeada, así
/// que la otra se mira a unos centímetros. `None` = no está claro.
fn cruza(malla: &[Vec3], nor: &[[f32; 3]], red: &HashGrid, c: &Cara, eje: usize, alto: bool) -> Option<(f32, Vec3, Vec3)> {
    let (lo, hi) = if eje == 0 { (c.lo.y, c.hi.y) } else { (c.lo.x, c.hi.x) };
    let (b, signo) = ([c.lo, c.hi][alto as usize][eje], if alto { 1.0f32 } else { -1.0 });
    let n = (((hi - lo) / 0.02) as usize).max(4);
    let en = |s: f32, t: f32| if eje == 0 { c.en(b + signo * s, t) } else { c.en(t, b + signo * s) };
    let mut otra: Vec<u32> = Vec::new();
    for k in 0..n {
        red.for_each_within(malla, en(0.0, lo + (hi - lo) * (k as f32 + 0.5) / n as f32), 0.08, |i, _| {
            let (q, z) = c.uv(malla[i as usize]);
            let s = (if eje == 0 { q.x } else { q.y } - b) * signo;
            if s.hypot(z) > 0.04 && (s > 0.0 || z > 0.03) && Vec3::from(nor[i as usize]).dot(c.n).abs() < 0.8 { otra.push(i) }
        });
    }
    otra.sort_unstable();
    otra.dedup();
    if otra.len() < 40 { return None }
    let m = |f: &dyn Fn(usize) -> Vec3, k: f32| otra.iter().map(|i| f(*i as usize)).sum::<Vec3>() / k;
    let w = m(&|i| Vec3::from(nor[i]), otra.len() as f32);
    // Una sola superficie, no un revoltijo.
    if w.length() < 0.85 { return None }
    let (w, g) = (w.normalize(), m(&|i| malla[i], otra.len() as f32));
    let e = en(1.0, 0.0) - en(0.0, 0.0);
    if e.dot(w).abs() < 0.3 { return None }
    let s = (g - en(0.0, (lo + hi) * 0.5)).dot(w) / e.dot(w);
    (s > -0.01 && s < 0.05).then(|| (s.max(0.0), w, g))
}

const DS: f32 = 0.001;

/// Un tramo de un lado con sus fotos ya casadas: qué salto de gris hay a través de cada sitio.
struct Vistas { planas: Vec<(Plana, [f32; 6])>, con_dibujo: bool, c: Cara, eje: usize, alto: bool, h: [f32; 3], ojos: Vec<Vec3>, nt: usize, ns: usize }

impl Vistas {
    fn ejes(&self) -> (f32, f32, f32, f32) {
        let c = &self.c;
        let (lo, hi) = if self.eje == 0 { (c.lo.y, c.hi.y) } else { (c.lo.x, c.hi.x) };
        (lo, hi - lo, [c.lo, c.hi][self.alto as usize][self.eje], if self.alto { 1.0 } else { -1.0 })
    }
    fn t(&self, k: usize) -> f32 { let (lo, largo, ..) = self.ejes(); lo + largo * (k as f32 + 0.5) / self.nt as f32 }
    fn gris(&self, (p, d): &(Plana, [f32; 6]), t: f32, s: f32) -> f32 {
        let (_, _, b, signo) = self.ejes();
        let (m, r) = ((self.c.lo + self.c.hi) * 0.5, ((self.c.hi - self.c.lo) * 0.5) - 0.02);
        let q = if self.eje == 0 { Vec2::new(b + signo * s, t) } else { Vec2::new(t, b + signo * s) };
        let w = (q - m) / r;
        p.lee(q + Vec2::new(d[0] + d[2] * w.x + d[3] * w.y, d[1] + d[4] * w.x + d[5] * w.y))
    }
    /// Salto de gris en 4 mm, con unos milímetros de holgura, que hay en al menos dos de cada tres fotos. Por filas (a lo largo) y sitios (hacia fuera).
    fn saltos(&self, holgura: i32, a: &Ajustes) -> Vec<f32> {
        let (nt, ns) = (self.nt, self.ns);
        (0..nt * ns).into_par_iter().map(|i| {
            let (t, s) = (self.t(i / ns), -a.dentro + (i % ns) as f32 * DS);
            let mut v: Vec<f32> = self.planas.iter().filter_map(|p| {
                let x = |o: i32| { let s = s + o as f32 * DS; (self.gris(p, t, s + 0.002) - self.gris(p, t, s - 0.002)).abs() };
                x(0).is_finite().then(|| (-holgura..=holgura).map(x).fold(0.0, f32::max))
            }).collect();
            if v.len() < 4 { return f32::NAN }
            let q = v.len() / 3;
            *v.select_nth_unstable_by(q, f32::total_cmp).1
        }).collect()
    }
    /// Los sitios del borde, cerca de esa recta (sitio en el centro del tramo, y pendiente).
    fn sitios(&mut self, s0: f32, g: f32, a: &Ajustes) -> Option<Vec<Vec3>> {
        let (nt, ns, (_, largo, b, signo)) = (self.nt, self.ns, self.ejes());
        let t0 = self.t(0) + self.t(nt - 1);
        let recta = |t: f32, s0: f32| s0 + g * (t - t0 * 0.5);
        if !self.con_dibujo {
            // Sin dibujo con que casar las fotos, se casan por el propio borde: cada una, hasta 6 mm.
            let corre: Vec<Option<f32>> = self.planas.iter().map(|p| {
                let perfil: Vec<f32> = (-10..=10).map(|o| {
                    let (mut s, mut n) = (0.0, 0);
                    for k in (0..nt).step_by(2) {
                        let x = recta(self.t(k), s0) + o as f32 * DS;
                        let v = self.gris(p, self.t(k), x + 0.002) - self.gris(p, self.t(k), x - 0.002);
                        if v.is_finite() { s += v; n += 1 }
                    }
                    if n * 6 > nt { (s / n as f32).abs() } else { 0.0 }
                }).collect();
                let k = (0..21).max_by(|a, b| perfil[*a].total_cmp(&perfil[*b])).unwrap();
                (perfil[k] > 0.5 * a.salto && k > 0 && k < 20).then(|| (k as i32 - 10) as f32 * DS)
            }).collect();
            let mut v: Vec<f32> = corre.iter().flatten().copied().collect();
            if v.len() < 4 { return None }
            v.sort_unstable_by(f32::total_cmp);
            let medio = v[v.len() / 2];
            for (p, x) in self.planas.iter_mut().zip(&corre) {
                // La que no lo ve cerca de donde las demás, fuera.
                p.1[self.eje] += signo * x.map(|x| x - medio).filter(|x| x.abs() < 0.0065).unwrap_or(f32::NAN);
            }
        }
        let mapa = self.saltos(1, a);
        // Cada tramo se aparta unos milímetros por sus propias poses: dónde encaja mejor aquí.
        let nota = |o: i32| (0..nt).filter(|&k| { let j = ((recta(self.t(k), s0) + a.dentro) / DS).round() as i32 + o; (0..ns as i32).contains(&j) && mapa[k * ns + j as usize] > 0.6 * a.salto }).count();
        let bien = (-6..=6).map(nota).max().unwrap();
        if (bien as f32) < 0.4 * nt as f32 { return None }
        let v: Vec<i32> = (-6..=6).filter(|o| nota(*o) * 10 >= bien * 8).collect();
        let o = *v.iter().min_by_key(|o| o.abs()).unwrap();
        // Un marco fino tiene dos bordes, por dentro y por fuera, y aquí se juntan: vale el extremo de fuera. Fila a fila, donde el salto baja a la mitad (por
        // cómo se mide, tres milímetros más allá del borde).
        let (mc, mr) = ((self.c.lo + self.c.hi) * 0.5, ((self.c.hi - self.c.lo) * 0.5) - 0.02);
        let p: Vec<Vec3> = (0..nt).filter_map(|k| {
            let f = &mapa[k * ns..(k + 1) * ns];
            let j = ((recta(self.t(k), s0) + a.dentro) / DS).round() as isize + o as isize;
            let vale = |j: &isize| (0..ns as isize).contains(j) && f[*j as usize].is_finite();
            let pico = (j - 6..=j + 3).filter(vale).map(|j| f[j as usize]).fold(0.0, f32::max);
            if pico < 0.6 * a.salto { return None }
            let mut q = (j - 6..=j + 3).filter(vale).rev().find(|j| f[*j as usize] >= 0.5 * pico)? as usize;
            while q + 1 < ns && f[q + 1] >= 0.5 * pico { q += 1 }
            let q = q as f32 + 0.5 - 3.0;
            if q < 1.0 || q > ns as f32 - 6.0 { return None }
            let s = -a.dentro + q * DS;
            let q = if self.eje == 0 { Vec2::new(b + signo * s, self.t(k)) } else { Vec2::new(self.t(k), b + signo * s) };
            let w = ((q - mc) / mr).clamp(Vec2::splat(-1.5), Vec2::splat(1.5));
            let z = (self.h[0] + self.h[1] * w.x + self.h[2] * w.y).clamp(-0.02, 0.02);
            // En su sitio de verdad: quitando lo que esa altura lo corría.
            let mira = self.ojos.iter().map(|o| (q - o.truncate()) / o.z).sum::<Vec2>() / self.ojos.len() as f32;
            Some((q - mira * z).extend(z))
        }).collect();
        _ = largo;
        (p.len() * 3 > nt).then_some(p)
    }
}

/// La recta más exterior que está quieta a lo largo de un lado entero. Sitio en el centro del lado, pendiente, y su nota. `None` = no se ve.
fn recta(tramos: &[&Vistas], centro: f32, a: &Ajustes) -> Option<(f32, f32, Nota)> {
    let ns = tramos.first()?.ns;
    let mapas: Vec<Vec<f32>> = tramos.iter().map(|v| v.saltos(if v.con_dibujo { 2 } else { 4 }, a)).collect();
    let filas: Vec<(f32, &[f32])> = tramos.iter().zip(&mapas).flat_map(|(v, m)| (0..v.nt).map(move |k| (v.t(k) - centro, &m[k * ns..(k + 1) * ns]))).collect();
    let largo = filas.iter().map(|f| f.0.abs()).fold(0.0, f32::max) * 2.0;
    let paso = (0.0015 / largo.max(0.05)).min(0.3f32.to_radians());
    let gs = (2.5f32.to_radians() / paso) as i32;
    // Por cada sitio, la mejor pendiente, y en qué parte del lado se ve.
    let mejor: Vec<(f32, f32)> = (0..ns).into_par_iter().map(|i| {
        (-gs..=gs).map(|g| {
            let g = g as f32 * paso;
            let (mut si, mut n) = (0.0, 0.0);
            for (t, f) in &filas {
                let j = i as f32 + g * t / DS;
                if j < 0.0 || j >= ns as f32 { continue }
                let v = f[j as usize];
                if v.is_finite() { n += 1.0; si += (v / a.salto).min(1.0) * (v > 0.6 * a.salto) as u8 as f32 }
            }
            (if n > 0.4 * filas.len() as f32 { si / n } else { 0.0 }, g)
        }).max_by(|x, y| x.0.total_cmp(&y.0).then(y.1.abs().total_cmp(&x.1.abs()))).unwrap()
    }).collect();
    let tope = mejor.iter().map(|m| m.0).fold(0.0, f32::max);
    if tope < a.parte { return None }
    // El borde es donde, viniendo de fuera, la señal sube de golpe: más allá, lo de detrás se mueve de una foto a otra. Lo de dentro puede tener dibujo o no.
    let fuera = |i: usize| { let v: Vec<f32> = (i + 5..(i + 17).min(ns)).map(|j| mejor[j].0).collect(); (v.len() >= 8).then(|| v.iter().sum::<f32>() / v.len() as f32) };
    let i = (0..ns).rev().find(|&i| mejor[i].0 >= a.parte.max(0.75 * tope) && fuera(i).is_some_and(|f| mejor[i].0 - f > a.cae))?;
    // La señal llega hasta dos milímetros y la holgura más allá del borde.
    let holgura = if tramos.iter().filter(|v| v.con_dibujo).count() * 2 > tramos.len() { 2.0 } else { 4.0 };
    let k = i.saturating_sub(3);
    Some((-a.dentro + (i as f32 - 2.0 - holgura) * DS, mejor[k].1, Nota { visto: mejor[i].0, cae: mejor[i].0 - fuera(i).unwrap(), ..Default::default() }))
}

/// Recta s = b0 + b1·(t − centro) por los sitios de un lado, sin contar los que se apartan. Devuelve también qué parte del lado cubren.
fn ajusta(p: &[Vec2], centro: f32, largo: f32) -> Option<(f32, f32, f32, f32)> {
    let mut p: Vec<Vec2> = p.iter().map(|q| Vec2::new(q.x - centro, q.y)).collect();
    if p.len() < 12 { return None }
    // De partida, la mediana: un tramo que se fue a otro borde no arrastra a los demás.
    let mut y: Vec<f32> = p.iter().map(|p| p.y).collect();
    let (mut b0, mut b1, total) = (*{ let m = y.len() / 2; y.select_nth_unstable_by(m, f32::total_cmp).1 }, 0.0, p.len());
    for tol in [0.012f32, 0.007, 0.004, 0.003] {
        p.retain(|p| (p.y - b0 - b1 * p.x).abs() < tol);
        if p.len() * 2 < total { return None }
        let n = p.len() as f32;
        let m = p.iter().sum::<Vec2>() / n;
        let (xx, xy) = p.iter().fold((0.0, 0.0), |s, q| (s.0 + (q.x - m.x).powi(2), s.1 + (q.x - m.x) * (q.y - m.y)));
        b1 = if xx > n * (0.02f32).powi(2) { xy / xx } else { 0.0 };
        b0 = m.y - b1 * m.x;
    }
    let mut hay = vec![false; (largo / 0.02).ceil().max(1.0) as usize];
    for q in &p { let k = ((q.x + largo * 0.5) / 0.02) as usize; if let Some(h) = hay.get_mut(k) { *h = true } }
    let aparta = (p.iter().map(|p| (p.y - b0 - b1 * p.x).powi(2)).sum::<f32>() / p.len() as f32).sqrt();
    Some((b0, b1, hay.iter().filter(|h| **h).count() as f32 / hay.len() as f32, aparta))
}

/// Un tramo de un lado: la cara recortada a él, con hasta 20 cm hacia dentro.
struct Tramo { cara: usize, lado: usize, c: Cara, fotos: Vec<usize> }

/// La cámara, en los ejes de la cara.
fn ojo_en(f: &Photo, c: &Cara) -> Vec3 { let (q, z) = c.uv(f.cam_to_world.w_axis.truncate()); q.extend(z.max(0.05)) }

/// La malla con los bordes rectos de sus caras planas donde los ven las fotos. `m`: sin aligerar. `fotos`: con las poses ya alineadas a la malla.
pub fn afina(m: &Mesh, fotos: &[Photo], lee: &(dyn Fn(usize) -> Result<Imagen, String> + Sync), a: &Ajustes, sigue: &(dyn Fn(f32) -> bool + Sync)) -> Result<(Mesh, Informe), String> {
    let mut inf = Informe::default();
    let mut m = m.clone();
    m.recompute_normals();
    let m = &m;
    let pos: Vec<Vec3> = m.positions.iter().map(|p| Vec3::from(*p)).collect();
    let (planos, zona) = detectar(m, ParamsPlanos { tolerancia: 0.012, angulo: 25.0, ..Default::default() });
    let mut de: Vec<Vec<Vec3>> = vec![Vec::new(); planos.len()];
    for (z, p) in zona.iter().zip(&pos) { if let Some(d) = de.get_mut(*z as usize) { d.push(*p) } }
    let mut caras: Vec<Cara> = planos.iter().zip(&de).filter(|(p, d)| p.area > 0.006 && d.len() > 60).filter_map(|(p, d)| {
        let (c, lleno) = rectangulo(d, p.normal, 0.015)?;
        let l = c.lado();
        (lleno > a.lleno && l.min_element() > 0.06 && l.max_element() < 2.2).then_some(c)
    }).collect();
    caras.sort_by(|a, b| (b.lado().x * b.lado().y).total_cmp(&(a.lado().x * a.lado().y)));
    caras.truncate(60);
    let red = HashGrid::new(&pos, 0.04);
    let libres: Vec<[bool; 4]> = caras.par_iter().map(|c| [(0, false), (0, true), (1, false), (1, true)].map(|(e, h)| !toca(&pos, &red, c, e, h))).collect();
    // Cada lado libre, en tramos de medio metro como mucho, cada uno con sus fotos: de cerca, ninguna ve una mesa entera.
    let mut tramos: Vec<Tramo> = Vec::new();
    for (k, (c, l)) in caras.iter().zip(&libres).enumerate() {
        if l.iter().filter(|l| **l).count() < 2 { continue }
        for q in (0..4).filter(|q| l[*q]) {
            let (eje, alto) = (q / 2, q % 2 == 1);
            let largo = c.lado()[1 - eje];
            let n = (largo / 0.5).ceil().max(1.0) as usize;
            for i in 0..n {
                let mut d = *c;
                d.lo[1 - eje] = c.lo[1 - eje] + largo * i as f32 / n as f32;
                d.hi[1 - eje] = c.lo[1 - eje] + largo * (i + 1) as f32 / n as f32;
                if alto { d.lo[eje] = d.lo[eje].max(d.hi[eje] - 0.2) } else { d.hi[eje] = d.hi[eje].min(d.lo[eje] + 0.2) }
                tramos.push(Tramo { cara: k, lado: q, c: d, fotos: Vec::new() });
            }
        }
    }
    // Las fotos que mejor lo ven, repartidas: juntas no separarían el borde de lo de detrás.
    tramos.par_iter_mut().for_each(|t| {
        let (eje, alto, c) = (t.lado / 2, t.lado % 2 == 1, t.c);
        let sitios: Vec<Vec3> = (0..5).map(|k| { let v = c.lo[1 - eje] + c.lado()[1 - eje] * (k as f32 + 0.5) / 5.0; let u = [c.lo, c.hi][alto as usize][eje]; if eje == 0 { c.en(u, v) } else { c.en(v, u) } }).collect();
        let mut v: Vec<(f32, usize)> = fotos.iter().enumerate().filter_map(|(i, f)| {
            let inv = f.cam_to_world.inverse();
            let d = f.cam_to_world.w_axis.truncate() - sitios[2];
            let cs = d.normalize().dot(c.n);
            if cs < 0.25 || d.length() > 4.0 { return None }
            let borde = 0.03 * f.width as f32;
            let ve = sitios.iter().filter(|p| f.intrinsics.project(inv.transform_point3(**p)).is_some_and(|(x, y)| x > borde && y > borde && x < f.width as f32 - borde && y < f.height as f32 - borde)).count();
            (ve >= 3).then(|| (f.intrinsics.fx / f.width as f32 / d.length() * cs.sqrt() * ve as f32, i))
        }).collect();
        v.sort_by(|a, b| b.0.total_cmp(&a.0));
        for lejos in [0.12, 0.05, 0.0] { for (_, i) in &v {
            let ojo = |i: usize| fotos[i].cam_to_world.w_axis.truncate();
            if t.fotos.len() < a.fotos && !t.fotos.contains(i) && t.fotos.iter().all(|j| ojo(*i).distance(ojo(*j)) >= lejos * (ojo(*i) - sitios[2]).length()) { t.fotos.push(*i) }
        } }
    });
    tramos.retain(|t| t.fotos.len() >= 4);
    // Las caras van de mayor a menor: con muchas, las menores se quedan sin mirar.
    tramos.truncate(200);
    inf.caras = (0..caras.len()).filter(|k| tramos.iter().any(|t| t.cara == *k)).count();
    // Foto a foto, para no tenerlas todas abiertas.
    let mut planas: Vec<Vec<Option<(Plana, Vec3)>>> = tramos.iter().map(|t| t.fotos.iter().map(|_| None).collect()).collect();
    let usadas: Vec<usize> = (0..fotos.len()).filter(|i| tramos.iter().any(|t| t.fotos.contains(i))).collect();
    for (n, lote) in usadas.chunks(crate::esfera::a_la_vez(fotos)).enumerate() {
        if !sigue(0.8 * (n * lote.len()) as f32 / usadas.len() as f32) { return Err("cancelado".into()) }
        let hechas: Vec<Vec<(usize, usize, Plana)>> = lote.par_iter().map(|&i| {
            let (f, img) = (&fotos[i], lee(i)?);
            let e = 480.0 / img.w as f32;
            let (w, h) = (480, (img.h as f32 * e) as usize);
            let fondo = notas::dibuja(&m.positions, &m.indices, f.cam_to_world, f.intrinsics.scaled(w as f32 / f.width as f32, h as f32 / f.height as f32), w, h);
            Ok(tramos.iter().enumerate().filter_map(|(n, t)| t.fotos.iter().position(|j| *j == i).map(|k| (n, k, aplana(f, &img, &fondo, e, &t.c, 0.001)))).collect())
        }).collect::<Result<_, String>>()?;
        for (c, k, p) in hechas.into_iter().flatten() { planas[c][k] = Some((p, ojo_en(&fotos[tramos[c].fotos[k]], &tramos[c].c))) }
    }
    let mut vistas: Vec<Option<Vistas>> = tramos.par_iter().zip(planas).map(|(t, p)| {
        let (eje, alto, c) = (t.lado / 2, t.lado % 2 == 1, t.c);
        let mut p: Vec<(Plana, Vec3)> = p.into_iter().flatten().collect();
        if p.len() < 4 { return None }
        // Todas, a la primera; y el conjunto, a la media: lo que se equivoca cada pose se compensa.
        let (primera, ojo) = p.remove(0);
        let mut l: Vec<(Plana, [f32; 6], Vec3)> = p.into_iter().map(|(q, o)| { let t = casa(&primera, &q, &c); (q, t.unwrap_or([f32::NAN; 6]), o) }).collect();
        let casan = l.iter().filter(|x| x.1[0].is_finite()).count();
        let con_dibujo = casan * 2 >= l.len() && casan >= 3;
        if con_dibujo { l.retain(|x| x.1[0].is_finite()) } else { l.iter_mut().for_each(|x| x.1 = [0.0; 6]) }
        l.push((primera, [0.0; 6], ojo));
        let k = l.len() as f32;
        let media: [f32; 6] = std::array::from_fn(|i| l.iter().map(|x| x.1[i]).sum::<f32>() / k);
        for x in &mut l { for i in 0..6 { x.1[i] -= media[i] } }
        let ojos: Vec<Vec3> = l.iter().map(|x| x.2).collect();
        let planas: Vec<(Plana, [f32; 6])> = l.into_iter().map(|x| (x.0, x.1)).collect();
        let h = altura(&planas, &ojos, &c).0;
        let nt = ((c.lado()[1 - eje] / 0.003) as usize).clamp(16, 200);
        Some(Vistas { planas, con_dibujo, c, eje, alto, h, ojos, nt, ns: ((a.dentro + a.fuera) / DS) as usize })
    }).collect();
    // Decide el lado entero, y luego cada tramo afina. Sitios de verdad: en el plano de la cara, y altura sobre él.
    let mut notas = vec![[Nota::default(); 4]; caras.len()];
    let mut vistos: Vec<Option<Vec<Vec3>>> = tramos.iter().map(|_| None).collect();
    for k in 0..caras.len() { for q in 0..4 {
        let de: Vec<usize> = (0..tramos.len()).filter(|i| tramos[*i].cara == k && tramos[*i].lado == q && vistas[*i].is_some()).collect();
        if de.is_empty() { continue }
        let centro = (caras[k].lo[1 - q / 2] + caras[k].hi[1 - q / 2]) * 0.5;
        let l = recta(&de.iter().map(|i| vistas[*i].as_ref().unwrap()).collect::<Vec<_>>(), centro, a);
        let Some((s, g, nota)) = l else { continue };
        notas[k][q] = nota;
        for i in de {
            let v = vistas[i].as_mut().unwrap();
            let t = (v.c.lo[1 - q / 2] + v.c.hi[1 - q / 2]) * 0.5;
            vistos[i] = v.sitios(s + g * (t - centro), g, a);
        }
    } }
    let nuevas: Vec<Option<(CaraPlana, Vec<f32>, [bool; 4], [Option<(Vec3, Vec3)>; 4], [Nota; 4])>> = caras.par_iter().enumerate().zip(&libres).map(|((n, c), libre)| {
        let del = |q: usize| -> Vec<Vec3> { tramos.iter().zip(&vistos).filter(|(t, _)| t.cara == n && t.lado == q).filter_map(|(_, v)| v.as_ref()).flatten().copied().collect() };
        let mut d = *c;
        let (mut giros, mut lados, mut vistos, mut otras, mut puntos, mut suyas) = (vec![], vec![], [false; 4], [None; 4], vec![], [Nota::default(); 4]);
        for q in 0..4 {
            let (eje, alto) = (q / 2, q % 2 == 1);
            if !libre[q] {
                if let Some((s, w, g)) = cruza(&pos, &m.normals, &red, c, eje, alto) { if alto { d.hi[eje] += s } else { d.lo[eje] -= s } otras[q] = Some((w, g)) }
                continue;
            }
            let v = del(q);
            let (b, signo) = ([c.lo, c.hi][alto as usize][eje], if alto { 1.0 } else { -1.0 });
            let centro = (c.lo[1 - eje] + c.hi[1 - eje]) * 0.5;
            let l: Vec<Vec2> = v.iter().map(|p| Vec2::new(p[1 - eje], (p[eje] - b) * signo)).collect();
            let Some((s, g, parte, aparta)) = ajusta(&l, centro, c.lado()[1 - eje]) else { continue };
            if parte < 0.45 || aparta > a.aparta || s < -a.dentro || s > a.fuera { continue }
            if alto { d.hi[eje] += s } else { d.lo[eje] -= s }
            lados.push(s);
            vistos[q] = true;
            suyas[q] = Nota { cubre: parte, aparta, ..notas[n][q] };
            let g = (g * signo).atan();
            giros.push(if eje == 0 { -g } else { g });
            puntos.extend(v);
        }
        if lados.is_empty() { return None }
        let g = giros.iter().sum::<f32>() / giros.len() as f32;
        // Un rectángulo de verdad: los lados giran lo mismo.
        if giros.iter().any(|x| (x - g).abs() > 1.5f32.to_radians()) { return None }
        // El plano, por las alturas de los bordes; sin nada que diga lo contrario, el de la malla.
        let (mitad, r) = ((d.lo + d.hi) * 0.5, d.lado() * 0.5);
        let (mut hh, mut v) = (glam::Mat3::from_diagonal(Vec3::new(0.05, 0.2, 0.2) * puntos.len() as f32), Vec3::ZERO);
        for p in &puntos { let q = (p.truncate() - mitad) / r; let b = Vec3::new(1.0, q.x, q.y); hh += glam::Mat3::from_cols(b * b.x, b * b.y, b * b.z); v += b * p.z }
        let h = hh.inverse() * v;
        let (s, k) = g.sin_cos();
        let sitio = |a: f32, b: f32| {
            let q = Vec2::new(a * r.x * k - b * r.y * s, a * r.x * s + b * r.y * k);
            let t = q / r;
            c.en(mitad.x + q.x, mitad.y + q.y) + c.n * (h.x + h.y * t.x + h.z * t.y)
        };
        let [e, f, g, i] = [sitio(-1.0, -1.0), sitio(1.0, -1.0), sitio(-1.0, 1.0), sitio(1.0, 1.0)];
        let x = (f + i - e - g).normalize();
        let y = (g + i - e - f).reject_from_normalized(x).normalize();
        let n = x.cross(y);
        let medio = [(f + i - e - g).dot(x) * 0.25, (g + i - e - f).dot(y) * 0.25];
        Some((CaraPlana { centro: ((e + f + g + i) * 0.25).to_array(), x: x.to_array(), y: y.to_array(), medio, n: (if n.dot(c.n) < 0.0 { -n } else { n }).to_array(), clase: 0 }, lados, vistos, otras, suyas))
    }).collect();
    let mut otras = Vec::new();
    for (c, l, v, o, n) in nuevas.into_iter().flatten() { inf.puestas.push(c); inf.notas.push(n); otras.push(o); inf.lados.extend(l); inf.vistos.push(v) }
    if !sigue(0.95) { return Err("cancelado".into()) }
    if inf.puestas.is_empty() { return Ok((m.clone(), inf)) }
    // Ya en su plano bueno, cada lado que toca llega justo hasta donde se cruza con la otra superficie.
    for (c, l) in inf.puestas.iter_mut().zip(&otras) {
        for (k, l) in l.iter().enumerate() {
            let Some((w, g)) = l else { continue };
            let (eje, e) = (k / 2, [c.x, c.y].map(Vec3::from)[k / 2] * if k % 2 == 1 { 1.0 } else { -1.0 });
            let s = (*g - Vec3::from(c.centro) - e * c.medio[eje]).dot(*w) / e.dot(*w);
            if !(-0.02..0.03).contains(&s) { continue }
            // Y un poco más, por debajo de ella: así no queda rendija aunque no sean paralelas.
            let s = s + 0.004;
            c.centro = (Vec3::from(c.centro) + e * (s * 0.5)).to_array();
            c.medio[eje] += s * 0.5;
        }
    }
    // Entera, solo una tapa o una pantalla con tres lados claros (vistos, o el cruce con otra superficie). De lo demás, cada borde visto, por separado.
    let claros: Vec<usize> = inf.vistos.iter().zip(&otras).map(|(v, o)| (0..4).filter(|k| v[*k] || o[*k].is_some()).count()).collect();
    let entera = |i: usize| { let c = &inf.puestas[i]; claros[i] >= 3 && c.n[1].abs() < 0.7 && c.medio[0].max(c.medio[1]) < 0.4 };
    let (si, no): (Vec<usize>, Vec<usize>) = (0..inf.puestas.len()).partition(|i| entera(*i));
    let enteras: Vec<CaraPlana> = si.iter().map(|i| inf.puestas[*i]).collect();
    let antes = inf.vistos.clone();
    let mut franjas: Vec<(CaraPlana, [bool; 4])> = no.iter().map(|i| (inf.puestas[*i], inf.vistos[*i])).collect();
    let mut o = pon(&recorta(m, &inf), &enteras);
    pon_franjas(&mut o, &mut franjas);
    for (c, l) in si.iter().map(|i| (&inf.puestas[*i], &otras[*i])) { for (k, l) in l.iter().enumerate() { if let Some((w, g)) = l { une(&mut o, c, k, *w, *g) } } }
    // Lo descartado al poner las franjas no cuenta.
    for i in &no {
        let c = inf.puestas[*i];
        inf.vistos[*i] = franjas.iter().find(|f| f.0.centro == c.centro && f.0.medio == c.medio).map_or([false; 4], |f| f.1);
    }
    let mut lados = std::mem::take(&mut inf.lados).into_iter();
    let quedan: Vec<bool> = inf.vistos.iter().map(|v| v.contains(&true)).collect();
    for (v, antes) in inf.vistos.iter().zip(&antes) { for k in 0..4 { if antes[k] { let l = lados.next().unwrap_or(0.0); if v[k] { inf.lados.push(l) } } } }
    let mut i = quedan.iter(); inf.puestas.retain(|_| *i.next().unwrap());
    let mut i = quedan.iter(); inf.vistos.retain(|_| *i.next().unwrap());
    let mut i = quedan.iter(); inf.notas.retain(|_| *i.next().unwrap());
    Ok((o, inf))
}

/// Al reponer una cara entera se va el redondeo que la unía a la otra superficie: aquí la otra llega, recta, hasta la línea donde se cruzan.
fn une(m: &mut Mesh, c: &CaraPlana, lado: usize, w: Vec3, g: Vec3) {
    const LARGO: f32 = 0.04;
    let (o, x, y, n) = (Vec3::from(c.centro), Vec3::from(c.x), Vec3::from(c.y), Vec3::from(c.n));
    let (e, t, me, mt) = [(-x, y, c.medio[0], c.medio[1]), (x, y, c.medio[0], c.medio[1]), (-y, x, c.medio[1], c.medio[0]), (y, x, c.medio[1], c.medio[0])][lado];
    // Dos puntos de la línea, y hacia dónde sale la otra: por delante de la cara.
    let en = |a: f32| { let p = o + e * me + t * (a * mt); p + e * ((g - p).dot(w) / e.dot(w)).clamp(-0.01, 0.02) };
    let (p, q) = (en(-1.0), en(1.0));
    let largo = p.distance(q);
    let t = (q - p) / largo;
    let mut f = w.cross(t).normalize();
    if f.dot(n) < 0.0 { f = -f }
    if f.dot(n) < 0.2 { return }
    // Lo que hay en la tira, fuera: si se aparta poco, es esa misma superficie redondeada.
    let color = m.indices.iter().map(|i| *i as usize).min_by(|a, b| Vec3::from(m.positions[*a]).distance_squared(g).total_cmp(&Vec3::from(m.positions[*b]).distance_squared(g))).and_then(|i| m.colors.get(i)).copied().unwrap_or([180; 3]);
    let nor = &m.normals;
    let quita: Vec<bool> = m.indices.par_chunks_exact(3).map(|i| i.iter().all(|&i| {
        let d = Vec3::from(m.positions[i as usize]) - p;
        let (a, b, z) = (d.dot(t), d.dot(f), d.dot(w));
        (-0.002..largo + 0.002).contains(&a) && (-0.005..LARGO).contains(&b) && z.abs() < 0.012 && Vec3::from(nor[i as usize]).dot(w) > (n.dot(w) + 0.15).max(0.6)
    })).collect();
    m.indices = m.indices.chunks_exact(3).zip(&quita).filter(|(_, q)| !**q).flat_map(|(t, _)| t.iter().copied()).collect();
    let (nx, ny) = ((largo / 0.0075).ceil() as u32 + 1, 7);
    let (b, con_color) = (m.positions.len() as u32, m.colors.len() == m.positions.len());
    for i in 0..nx * ny {
        m.positions.push((p + t * (largo * (i % nx) as f32 / (nx - 1) as f32) + f * ((LARGO + 0.006) * (i / nx) as f32 / (ny - 1) as f32)).to_array());
        if con_color { m.colors.push(color) }
    }
    let derecho = t.cross(f).dot(w) > 0.0;
    for i in (0..nx * ny).filter(|i| i % nx + 1 < nx && i / nx + 1 < ny) {
        let [p, q, r, s] = [b + i, b + i + 1, b + i + nx, b + i + nx + 1];
        m.indices.extend(if derecho { [p, q, r, q, s, r] } else { [p, r, q, q, r, s] });
    }
    m.recompute_normals();
}

/// En los ejes de la cara, de −1 a 1 dentro, y la altura en metros.
fn local(c: &CaraPlana, p: Vec3) -> (Vec2, f32) {
    let d = p - Vec3::from(c.centro);
    (Vec2::new(d.dot(c.x.into()), d.dot(c.y.into())), d.dot(c.n.into()))
}

/// Lo que se sale de la cara por un borde que las fotos han visto: es el redondeo del LiDAR, no hay nada.
fn recorta(m: &Mesh, inf: &Informe) -> Mesh {
    let mut o = m.clone();
    let nor: Vec<Vec3> = m.normals.iter().map(|n| Vec3::from(*n)).collect();
    o.indices = m.indices.par_chunks_exact(3).filter(|t| {
        !inf.puestas.iter().zip(&inf.vistos).any(|(c, v)| t.iter().all(|&i| {
            let (q, z) = local(c, m.positions[i as usize].into());
            let sale = [-q.x - c.medio[0], q.x - c.medio[0], -q.y - c.medio[1], q.y - c.medio[1]];
            z.abs() < 0.012 && nor[i as usize].dot(c.n.into()) > 0.5 && sale.iter().all(|s| *s < 0.05) && (0..4).any(|k| v[k] && sale[k] > 0.0)
        }))
    }).flatten_iter().copied().collect();
    o
}

/// A qué altura sobre el plano queda la superficie medida justo por dentro de la franja de cada lado visto, cada 3 cm. Para que la franja nazca de ella, sin escalón.
struct Alturas([Vec<f32>; 4]);
const TRAMO_ALTURA: f32 = 0.03;

impl Alturas {
    fn de(&self, c: &CaraPlana, v: &[bool; 4], q: Vec2) -> f32 {
        // En la esquina de dos lados vistos, entre las dos según lo cerca que esté cada uno.
        let (mut s, mut p) = (0.0, 0.0);
        for k in (0..4).filter(|k| v[*k]) {
            let (d, a) = en_lado(c, k, q);
            let (l, w) = (&self.0[k], 1.0 / (d.abs() + 0.002).powi(2));
            let x = (a / TRAMO_ALTURA - 0.5).clamp(0.0, (l.len() - 1) as f32);
            let i = x as usize;
            let j = (i + 1).min(l.len() - 1);
            s += w * (l[i] + (l[j] - l[i]) * (x - i as f32));
            p += w;
        }
        if p > 0.0 { s / p } else { 0.0 }
    }
}

/// Distancia al lado `k` hacia dentro, y sitio a lo largo de él.
fn en_lado(c: &CaraPlana, k: usize, q: Vec2) -> (f32, f32) {
    match k { 0 => (q.x + c.medio[0], q.y + c.medio[1]), 1 => (c.medio[0] - q.x, q.y + c.medio[1]), 2 => (q.y + c.medio[1], q.x + c.medio[0]), _ => (c.medio[1] - q.y, q.x + c.medio[0]) }
}

/// Las alturas de cada cara. Quita de los vistos el lado cuya superficie se aparta más de 1 cm del plano, o que apenas tiene superficie al lado: ahí no hay cara plana que alargar.
fn alturas(m: &Mesh, caras: &mut Vec<(CaraPlana, [bool; 4])>) -> Vec<Alturas> {
    let o: Vec<Alturas> = caras.par_iter_mut().map(|(c, v)| {
        let largos = [c.medio[1], c.medio[1], c.medio[0], c.medio[0]].map(|l| ((2.0 * l / TRAMO_ALTURA).ceil() as usize).max(1));
        let mut z: [Vec<Vec<f32>>; 4] = largos.map(|n| vec![vec![]; n]);
        for (p, n) in m.positions.iter().zip(&m.normals) {
            let (q, h) = local(c, (*p).into());
            if h.abs() > 0.02 || q.x.abs() > c.medio[0] || q.y.abs() > c.medio[1] || Vec3::from(*n).dot(c.n.into()) < 0.5 { continue }
            for k in (0..4).filter(|k| v[*k]) { let (d, a) = en_lado(c, k, q); if (FRANJA..FRANJA + 0.025).contains(&d) { let i = ((a / TRAMO_ALTURA) as usize).min(largos[k] - 1); z[k][i].push(h) } }
        }
        let mut lados = std::array::from_fn(|_| vec![0.0f32]);
        for k in 0..4 {
            if !v[k] { continue }
            let l: Vec<Option<f32>> = z[k].iter_mut().map(|x| (x.len() >= 3).then(|| { let i = x.len() / 2; *x.select_nth_unstable_by(i, f32::total_cmp).1 })).collect();
            let hay: Vec<(usize, f32)> = l.iter().enumerate().filter_map(|(i, x)| x.map(|x| (i, x))).collect();
            if hay.len() * 2 < l.len() || hay.iter().filter(|h| h.1.abs() > 0.01).count() * 4 > hay.len() { v[k] = false; continue }
            // Donde no hay, la del más cercano; y suave.
            let l: Vec<f32> = (0..l.len()).map(|i| hay.iter().min_by_key(|h| h.0.abs_diff(i)).unwrap().1).collect();
            lados[k] = (0..l.len()).map(|i| { let r = &l[i.saturating_sub(1)..(i + 2).min(l.len())]; r.iter().sum::<f32>() / r.len() as f32 }).collect();
        }
        Alturas(lados)
    }).collect();
    let quedan: Vec<bool> = caras.iter().map(|(_, v)| v.contains(&true)).collect();
    let mut i = quedan.iter();
    caras.retain(|_| *i.next().unwrap());
    o.into_iter().zip(&quedan).filter(|(_, q)| **q).map(|x| x.0).collect()
}

/// Pone solo la franja de los bordes vistos, y quita lo que hubiera en ella a la misma altura.
fn pon_franjas(m: &mut Mesh, caras: &mut Vec<(CaraPlana, [bool; 4])>) {
    if caras.is_empty() { return }
    m.recompute_normals();
    let alt = alturas(m, caras);
    let borde = |c: &CaraPlana, v: &[bool; 4], q: Vec2| {
        let d = [q.x + c.medio[0], c.medio[0] - q.x, q.y + c.medio[1], c.medio[1] - q.y];
        (d.iter().fold(f32::MAX, |a, b| a.min(*b)), (0..4).filter(|k| v[*k]).map(|k| d[k]).fold(f32::MAX, f32::min))
    };
    let quita: Vec<bool> = m.indices.par_chunks_exact(3).map(|t| caras.iter().zip(&alt).any(|((c, v), h)| t.iter().all(|&i| {
        let (q, z) = local(c, m.positions[i as usize].into());
        let (dentro, visto) = borde(c, v, q);
        dentro > -0.002 && visto < FRANJA && (z - h.de(c, v, q)).abs() < if c.n[1].abs() > 0.7 { 0.006 } else { 0.012 } && Vec3::from(m.normals[i as usize]).dot(c.n.into()) > 0.5
    }))).collect();
    // El color, de lo más cercano que ya hubiera.
    let con_color = m.colors.len() == m.positions.len();
    let pos: Vec<Vec3> = m.positions.iter().map(|p| Vec3::from(*p)).collect();
    let red = HashGrid::new(&pos, 0.02);
    m.indices = m.indices.chunks_exact(3).zip(&quita).filter(|(_, q)| !**q).flat_map(|(t, _)| t.iter().copied()).collect();
    const PASO: f32 = 0.0075;
    for ((c, v), h) in caras.iter().zip(&alt) {
        let (nx, ny) = ((2.0 * c.medio[0] / PASO).ceil() as usize + 1, (2.0 * c.medio[1] / PASO).ceil() as usize + 1);
        let en = |i: usize| Vec2::new(((i % nx) as f32 / (nx - 1) as f32 * 2.0 - 1.0) * c.medio[0], ((i / nx) as f32 / (ny - 1) as f32 * 2.0 - 1.0) * c.medio[1]);
        let derecho = Vec3::from(c.x).cross(c.y.into()).dot(c.n.into()) > 0.0;
        let mut nuevo = vec![u32::MAX; nx * ny];
        let mut color = [180u8; 3];
        for i in (0..nx * ny).filter(|i| i % nx + 1 < nx && i / nx + 1 < ny) {
            let esquinas = [i, i + 1, i + nx, i + nx + 1];
            // Un poco más adentro de lo quitado: que se solapen.
            if !esquinas.iter().any(|&k| borde(c, v, en(k)).1 < FRANJA + 0.008) { continue }
            // Con algo encima o delante, no: allí manda lo medido.
            let q = (en(i) + en(i + nx + 1)) * 0.5;
            let centro = Vec3::from(c.centro) + Vec3::from(c.x) * q.x + Vec3::from(c.y) * q.y;
            let mut tapa = false;
            red.for_each_within(&pos, centro, 0.02, |k, _| { let (p, z) = local(c, pos[k as usize]); tapa |= z > 0.007 + h.de(c, v, q) && (p - q).length() < 0.006 });
            if tapa { continue }
            let id = esquinas.map(|k| {
                if nuevo[k] == u32::MAX {
                    let q = en(k);
                    let p = Vec3::from(c.centro) + Vec3::from(c.x) * q.x + Vec3::from(c.y) * q.y + Vec3::from(c.n) * h.de(c, v, q);
                    nuevo[k] = m.positions.len() as u32;
                    m.positions.push(p.to_array());
                    if con_color { if let Some((j, _)) = red.nearest_within(&pos, p, 0.05) { color = m.colors[j as usize] } m.colors.push(color) }
                }
                nuevo[k]
            });
            let [p, q, r, s] = id;
            m.indices.extend(if derecho { [p, q, r, q, s, r] } else { [p, r, q, q, r, s] });
        }
    }
    m.recompute_normals();
}

// ───────────────────────────── API C (core/include/bordes.h) ─────────────────────────────

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct EscBordesInforme {
    pub miradas: u32,
    pub cambiadas: u32,
    pub lados: u32,
    /// Lo que se han movido los lados, de media (mm).
    pub movido_mm: f32,
}

/// # Safety
/// Como dice `bordes.h`.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_mesh_bordes(dataset: *const c_char, malla: *const crate::ffi::EscMesh, progreso: crate::textura_ffi::EscTexturaProgreso, usuario: *mut c_void, informe: *mut EscBordesInforme, poses: *mut *mut crate::textura_ffi::EscPosesFotos) -> *mut crate::ffi::EscMesh {
    if let Some(p) = unsafe { poses.as_mut() } { *p = std::ptr::null_mut() }
    if dataset.is_null() || malla.is_null() { return std::ptr::null_mut() }
    let Ok(d) = (unsafe { CStr::from_ptr(dataset) }).to_str() else { return std::ptr::null_mut() };
    let m = unsafe { &(*malla).mesh };
    let u = usuario as usize;
    let sigue = move |x: f32| progreso.is_none_or(|f| unsafe { f(x, u as *mut c_void) } != 0);
    let mut ajustadas = None;
    let mut hace = || -> Option<(Mesh, Informe)> {
        let d = std::path::Path::new(d);
        let mut fotos: Vec<Photo> = crate::colmap::read_photos(d).ok()?.into_iter().filter(|f| !crate::esfera::ultra(f) && d.join("images").join(&f.name).is_file()).collect();
        if fotos.len() < 4 || m.indices.is_empty() { return None }
        let nombres: Vec<String> = fotos.iter().map(|f| f.name.clone()).collect();
        let lee = |i: usize| crate::textura::lee_jpeg(&d.join("images").join(&nombres[i]));
        // Las poses, casadas con la malla; en el disco no cambian.
        let p = crate::textura::poses_alineadas(m, &fotos, &lee, &|x| sigue(0.4 * x)).ok()?;
        ajustadas = Some(crate::textura::PosesFotos::nueva(&fotos, &p));
        fotos.iter_mut().zip(&p).for_each(|(f, p)| f.cam_to_world = (glam::Mat4::from_translation(p.t) * glam::Mat4::from_mat3(p.r)).inverse());
        afina(m, &fotos, &lee, &Ajustes::default(), &|x| sigue(0.4 + 0.6 * x)).ok()
    };
    let r = std::panic::catch_unwind(std::panic::AssertUnwindSafe(&mut hace));
    if let (Some(p), Some(a)) = (unsafe { poses.as_mut() }, ajustadas) { *p = Box::into_raw(Box::new(crate::textura_ffi::EscPosesFotos(a.into()))) }
    let Ok(Some((o, i))) = r else { return std::ptr::null_mut() };
    if let Some(s) = unsafe { informe.as_mut() } {
        *s = EscBordesInforme { miradas: i.caras as u32, cambiadas: i.puestas.len() as u32, lados: i.lados.len() as u32, movido_mm: 1000.0 * i.lados.iter().map(|l| l.abs()).sum::<f32>() / i.lados.len().max(1) as f32 };
    }
    if i.puestas.is_empty() { return std::ptr::null_mut() }
    crate::planos::entregar(&o)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::camera::Intrinsics;
    use glam::{Mat3, Mat4};

    fn dibujo(u: f32, v: f32, s: f32) -> f32 {
        let h = |i: f32, j: f32| (i * 12.9898 + j * 78.233).sin().abs() * 43758.547 % 1.0;
        let (i, j, a, b) = ((u * s).floor(), (v * s).floor(), (u * s).rem_euclid(1.0), (v * s).rem_euclid(1.0));
        (h(i, j) * (1.0 - a) + h(i + 1.0, j) * a) * (1.0 - b) + (h(i, j + 1.0) * (1.0 - a) + h(i + 1.0, j + 1.0) * a) * b
    }

    fn rejilla(m: &mut Mesh, x: (f32, f32), y: (f32, f32), z: f32) {
        let (nx, ny) = (((x.1 - x.0) / 0.01).round() as u32 + 1, ((y.1 - y.0) / 0.01).round() as u32 + 1);
        let b = m.positions.len() as u32;
        for i in 0..nx * ny { m.positions.push([x.0 + (x.1 - x.0) * (i % nx) as f32 / (nx - 1) as f32, y.0 + (y.1 - y.0) * (i / nx) as f32 / (ny - 1) as f32, z]) }
        for i in (0..nx * ny).filter(|i| i % nx + 1 < nx && i / nx + 1 < ny) { let (p, q, r, s) = (b + i, b + i + 1, b + i + nx, b + i + nx + 1); m.indices.extend([p, q, r, q, s, r]) }
    }

    /// Una tapa de 30 × 20 cm en z = 0 con marco negro de 6 mm, medio metro por delante de una pared; la malla se ha comido 2 cm por cada lado.
    fn escena(fondo_liso: bool) -> (Mesh, Vec<Photo>, Vec<Imagen>) {
        let mut m = Mesh::default();
        rejilla(&mut m, (-0.13, 0.13), (-0.08, 0.08), 0.0);
        rejilla(&mut m, (-1.0, 1.0), (-1.0, 1.0), -0.5);
        let k = Intrinsics { fx: 800.0, fy: 800.0, cx: 400.0, cy: 300.0 };
        let (mut fotos, mut imgs) = (vec![], vec![]);
        for i in 0..10 {
            let a = i as f32 * 0.63;
            let ojo = Vec3::new(0.35 * a.cos(), 0.3 * a.sin(), 0.7);
            let z = -ojo.normalize();
            let x = z.cross(Vec3::Y).normalize();
            let c2w = Mat4::from_cols(x.extend(0.0), z.cross(x).extend(0.0), z.extend(0.0), ojo.extend(1.0));
            let r = Mat3::from_mat4(c2w);
            let rgb = (0..800 * 600).flat_map(|i| {
                let d = r * k.unproject((i % 800) as f32 + 0.5, (i / 800) as f32 + 0.5, 1.0);
                let p = ojo + d * (-ojo.z / d.z);
                let (u, v) = (p.x.abs(), p.y.abs());
                let g = if u < 0.15 && v < 0.1 { if u < 0.144 && v < 0.094 { 90.0 + 120.0 * dibujo(p.x + 5.0, p.y + 5.0, 60.0) } else { 15.0 } }
                    else { let q = ojo + d * ((-0.5 - ojo.z) / d.z); if fondo_liso { 150.0 } else { 60.0 + 150.0 * dibujo(q.x + 9.0, q.y + 9.0, 25.0) } };
                [g as u8; 3]
            }).collect();
            fotos.push(Photo { name: format!("{i}.jpg"), width: 800, height: 600, intrinsics: k, cam_to_world: c2w });
            imgs.push(Imagen { w: 800, h: 600, rgb });
        }
        (m, fotos, imgs)
    }

    #[test]
    fn la_tapa_recupera_su_tamano() {
        for liso in [false, true] {
            let (m, f, i) = escena(liso);
            let (o, inf) = afina(&m, &f, &|k| Ok(Imagen { w: i[k].w, h: i[k].h, rgb: i[k].rgb.clone() }), &Ajustes::default(), &|_| true).unwrap();
            assert_eq!(inf.puestas.len(), 1, "{inf:?}");
            assert_eq!(inf.lados.len(), 4);
            let mut l = inf.puestas[0].medio;
            l.sort_by(f32::total_cmp);
            assert!((l[0] - 0.1).abs() < 0.002 && (l[1] - 0.15).abs() < 0.002, "{l:?}");
            // Y la malla llega hasta ahí, sin tocar la pared.
            let x = o.indices.iter().map(|i| o.positions[*i as usize]).filter(|p| p[2] > -0.1).map(|p| p[0]).fold(0.0, f32::max);
            assert!((x - 0.15).abs() < 0.003, "{x}");
            assert_eq!(o.positions.iter().filter(|p| p[2] < -0.4).count(), 201 * 201);
        }
    }

    #[test]
    fn sin_borde_a_la_vista_no_se_inventa() {
        // La misma malla, pero en las fotos no hay ninguna tapa: solo la pared del fondo.
        let (m, f, mut i) = escena(false);
        for (f, i) in f.iter().zip(&mut i) {
            let (ojo, r) = (f.cam_to_world.w_axis.truncate(), Mat3::from_mat4(f.cam_to_world));
            for k in 0..800 * 600 { let d = r * f.intrinsics.unproject((k % 800) as f32 + 0.5, (k / 800) as f32 + 0.5, 1.0); let q = ojo + d * ((-0.5 - ojo.z) / d.z); let g = (60.0 + 150.0 * dibujo(q.x + 9.0, q.y + 9.0, 25.0)) as u8; i.rgb[3 * k..3 * k + 3].fill(g) }
        }
        let (o, inf) = afina(&m, &f, &|k| Ok(Imagen { w: 800, h: 600, rgb: i[k].rgb.clone() }), &Ajustes::default(), &|_| true).unwrap();
        assert!(inf.puestas.is_empty() && o.indices.len() == m.indices.len(), "{inf:?}");
        assert_eq!(afina(&m, &f, &|k| Ok(Imagen { w: 800, h: 600, rgb: i[k].rgb.clone() }), &Ajustes::default(), &|x| x > 1.0).err().as_deref(), Some("cancelado"));
    }

    #[test]
    fn la_franja_nace_de_la_superficie_y_no_de_lo_curvo() {
        // Una mesa 4 mm por encima del plano hallado: la franja sale a esa altura. Una superficie que se aparta 1,5 cm: no se alarga.
        let cara = CaraPlana { centro: [0.0; 3], x: [1.0, 0.0, 0.0], y: [0.0, 1.0, 0.0], n: [0.0, 0.0, 1.0], medio: [0.3, 0.2], clase: 0 };
        for (z, hay) in [(0.004, true), (0.015, false)] {
            let mut m = Mesh::default();
            rejilla(&mut m, (-0.28, 0.28), (-0.18, 0.18), z);
            let mut f = vec![(cara, [false, true, false, false])];
            pon_franjas(&mut m, &mut f);
            assert_eq!(!f.is_empty(), hay);
            let x = m.indices.iter().map(|i| m.positions[*i as usize]).fold(0.0f32, |a, p| { assert!((p[2] - z).abs() < 1e-4, "{p:?}"); a.max(p[0]) });
            assert!((x - if hay { 0.3 } else { 0.28 }).abs() < 1e-4, "{x}");
        }
    }

    #[test]
    fn las_poses_de_la_funcion_c_sirven_para_poner_las_fotos() {
        use crate::textura_ffi::*;
        let (m, f, i) = escena(false);
        let d = std::env::temp_dir().join(format!("esc_bordes_{}", std::process::id()));
        std::fs::create_dir_all(d.join("images")).unwrap();
        std::fs::create_dir_all(d.join("sparse/0")).unwrap();
        let k = f[0].intrinsics;
        std::fs::write(d.join("sparse/0/cameras.txt"), format!("1 PINHOLE 800 600 {} {} {} {}\n", k.fx, k.fy, k.cx, k.cy)).unwrap();
        let mut t = String::new();
        for (n, (f, i)) in f.iter().zip(&i).enumerate() {
            let w = f.cam_to_world.inverse();
            let (q, p) = (glam::Quat::from_mat4(&w), w.w_axis);
            t += &format!("{} {} {} {} {} {} {} {} 1 {}\n\n", n + 1, q.w, q.x, q.y, q.z, p.x, p.y, p.z, f.name);
            std::fs::write(d.join("images").join(&f.name), crate::glb::jpeg(&i.rgb, 800, 600, 95).unwrap()).unwrap();
        }
        std::fs::write(d.join("sparse/0/images.txt"), t).unwrap();
        let ruta = std::ffi::CString::new(d.to_str().unwrap()).unwrap();
        let malla = crate::planos::entregar(&m);
        let (mut inf, mut poses) = (EscBordesInforme::default(), std::ptr::null_mut());
        unsafe {
            let o = esc_mesh_bordes(ruta.as_ptr(), malla, None, std::ptr::null_mut(), &mut inf, &mut poses);
            assert!(!o.is_null() && !poses.is_null() && inf.lados == 4, "{inf:?}");
            let q = &(*o).mesh;
            let fotos = crate::colmap::read_photos(&d).unwrap();
            // Con esas poses no se vuelve a ajustar: el avance no pasa por el tramo del ajuste (20-50 %).
            let pone = |poses| {
                let dentro = std::sync::atomic::AtomicUsize::new(0);
                let op = crate::textura::Opciones { max_lado: 1024, poses, ..Default::default() };
                let (_, i) = crate::textura::texturiza(q, &fotos, &|i| crate::textura::lee_jpeg(&d.join("images").join(&fotos[i].name)), &op, &|x| { if x > 0.21 && x < 0.49 { dentro.fetch_add(1, std::sync::atomic::Ordering::Relaxed); } true }).unwrap();
                (dentro.into_inner(), i.fotos_usadas)
            };
            let buenas = (*poses).0.clone();
            assert_eq!(pone(Some(buenas.clone())).0, 0);
            // Las de otras fotos se ignoran.
            let mut otras = (*buenas).clone();
            otras.0.values_mut().for_each(|p| p.0.w_axis.x += 0.01);
            assert!(pone(Some(otras.into())).0 > 0 && pone(None).0 > 0);
            // Cancelado antes de ajustar: ni malla ni poses.
            unsafe extern "C" fn no(_: f32, _: *mut c_void) -> u8 { 0 }
            let (o2, mut p2) = (esc_mesh_bordes(ruta.as_ptr(), malla, Some(no), std::ptr::null_mut(), std::ptr::null_mut(), &mut poses_nulas()), poses_nulas());
            assert!(o2.is_null());
            esc_mesh_bordes(ruta.as_ptr(), malla, Some(no), std::ptr::null_mut(), std::ptr::null_mut(), &mut p2);
            assert!(p2.is_null());
            esc_poses_fotos_free(poses);
            esc_poses_fotos_free(p2);
            crate::ffi::esc_mesh_free(o);
            crate::ffi::esc_mesh_free(malla);
        }
        std::fs::remove_dir_all(&d).unwrap();
    }
    fn poses_nulas() -> *mut crate::textura_ffi::EscPosesFotos { std::ptr::null_mut() }
}
