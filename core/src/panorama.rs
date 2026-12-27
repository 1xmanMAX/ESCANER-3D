//! Panorámicas con relieve desde un escaneo con fotos: lo que se vería desde un punto en todas las direcciones, aunque desde ahí no se
//! hiciera ninguna foto.
//!
//! La malla da la distancia en cada dirección; con ella se busca cada punto en las fotos que lo ven, sin nada delante. Manda la foto hecha
//! más cerca del punto (cuanto menos paralaje, menos se nota que la malla no es perfecta). El detalle sale de una sola foto y el tono, de
//! la media de todas: así no se ven ni dobles imágenes ni costuras. Lo que no vio ninguna se rellena con lo de alrededor, difuminado.
//!
//! Dos usos: el recorrido ([`recorrido`]), con una panorámica completa cada metro del camino, y la foto 3D ([`foto3d`]), con el fondo
//! como un mural detrás de lo escaneado.
//!
//! Direcciones: ARKit, con y hacia arriba. Longitud 0 = −z, y crece hacia +x (la derecha de quien mira a −z).

use crate::camera::Intrinsics;
use crate::colmap::Photo;
use crate::mesh::Mesh;
use crate::textura::{Imagen, bicubica, bilineal, lee_jpeg};
use glam::{Mat4, Vec2, Vec3};
use rayon::prelude::*;
use std::f32::consts::{FRAC_PI_2, PI};
use std::path::Path;

/// Trozo de la esfera que se pinta (radianes).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Zona {
    pub lon: (f32, f32),
    pub lat: (f32, f32),
}

impl Zona {
    pub const ENTERA: Self = Self { lon: (-PI, PI), lat: (-FRAC_PI_2, FRAC_PI_2) };
    /// Dirección del punto (u, v), de 0 a 1; v hacia abajo.
    pub fn direccion(&self, u: f32, v: f32) -> Vec3 {
        let (lon, lat) = (self.lon.0 + u * (self.lon.1 - self.lon.0), self.lat.1 - v * (self.lat.1 - self.lat.0));
        Vec3::new(lat.cos() * lon.sin(), lat.sin(), -lat.cos() * lon.cos())
    }
}

/// Longitud y latitud de una dirección.
pub fn angulos(d: Vec3) -> (f32, f32) {
    (d.x.atan2(-d.z), (d.y / d.length().max(1e-9)).clamp(-1.0, 1.0).asin())
}

#[derive(Clone, Copy, Debug)]
pub struct Ajustes {
    /// Píxeles de ancho de la zona.
    pub ancho: usize,
    /// Distancia que se supone donde no llegó el LiDAR (m).
    pub lejos: f32,
    /// Píxeles, de un ancho de 320, que se apartan del contorno de lo que tapa.
    pub margen: usize,
    /// Lo que solo se ve a través de lo que tapa, ¿se pinta con eso antes que inventarlo? No, si lo que tapa se va a ver delante.
    pub apura: bool,
    /// Colocar cada foto con su propia profundidad, no con la de la malla vista desde la parada: los muebles cercanos no se ondulan. Con el sujeto
    /// de una foto 3D no vale: volvería a pintarlo en el mural.
    pub por_foto: bool,
    /// Dar a lo que el LiDAR no ve (negro, huecos) la distancia del objeto al que pertenece: [`tapa_negro`].
    pub negro: bool,
}

pub struct Panorama {
    pub w: usize,
    pub h: usize,
    pub rgb: Vec<u8>,
    /// Distancia al punto de vista (m), a `W_PROF` de ancho.
    pub pw: usize,
    pub ph: usize,
    pub prof: Vec<f32>,
    /// Parte de la superficie pintada con fotos (el resto, rellenada).
    pub visto: f32,
}

/// Ancho del mapa de distancias.
const W_PROF: usize = 384;
/// Fotos que votan el tono de cada píxel.
const K: usize = 6;
/// Ancho de los mapas de profundidad con los que se sabe qué tapa a qué.
const W_TAPA: usize = 320;
const SIN: u16 = u16::MAX;

// ───────────────────────────── Distancias ─────────────────────────────

/// Distancia a la malla en todas las direcciones desde un punto, en seis caras de cubo.
struct Cubo {
    n: usize,
    d: Vec<f32>,
}

/// Ejes (derecha, abajo, delante) de cada cara.
const CARAS: [[Vec3; 3]; 6] = [
    [Vec3::X, Vec3::NEG_Y, Vec3::NEG_Z], [Vec3::NEG_X, Vec3::NEG_Y, Vec3::Z], [Vec3::Z, Vec3::NEG_Y, Vec3::X],
    [Vec3::NEG_Z, Vec3::NEG_Y, Vec3::NEG_X], [Vec3::X, Vec3::Z, Vec3::Y], [Vec3::X, Vec3::NEG_Z, Vec3::NEG_Y],
];

impl Cubo {
    fn nuevo(m: &Mesh, c: Vec3, n: usize) -> Self {
        let caras: Vec<Vec<f32>> = CARAS.par_iter().map(|e| {
            let f = n as f32 / 2.0;
            let k = Intrinsics { fx: f, fy: f, cx: f, cy: f };
            let mut z = profundidad(m, &|p| { let q = p - c; Vec3::new(q.dot(e[0]), q.dot(e[1]), q.dot(e[2])) }, k, n, n);
            // De profundidad a distancia.
            z.iter_mut().enumerate().for_each(|(i, z)| *z *= k.unproject((i % n) as f32 + 0.5, (i / n) as f32 + 0.5, 1.0).length());
            z
        }).collect();
        Self { n, d: caras.concat() }
    }

    fn mira(&self, d: Vec3) -> f32 {
        let a = d.abs();
        let c = if a.z >= a.x && a.z >= a.y { if d.z < 0.0 { 0 } else { 1 } } else if a.x >= a.y { if d.x > 0.0 { 2 } else { 3 } } else if d.y > 0.0 { 4 } else { 5 };
        let (q, f) = (CARAS[c].map(|e| e.dot(d)), self.n as f32 / 2.0);
        let g = |x: f32| ((x / q[2] + 1.0) * f).clamp(0.0, self.n as f32 - 1.0) as usize;
        self.d[(c * self.n + g(q[1])) * self.n + g(q[0])]
    }
}

/// Profundidad de la malla vista por una cámara; infinito donde no hay. Recorta los triángulos que cruzan el plano de la cámara: en una
/// panorámica las paredes pasan pegadas a los lados.
pub(crate) fn profundidad(m: &Mesh, a_camara: &dyn Fn(Vec3) -> Vec3, k: Intrinsics, w: usize, h: usize) -> Vec<f32> {
    const CERCA: f32 = 0.05;
    let mut z = vec![f32::INFINITY; w * h];
    let c: Vec<Vec3> = m.positions.iter().map(|&p| a_camara(Vec3::from(p))).collect();
    for t in m.indices.chunks_exact(3) {
        let q = [c[t[0] as usize], c[t[1] as usize], c[t[2] as usize]];
        let delante = q.iter().filter(|q| q.z > CERCA).count();
        if delante == 0 { continue }
        let mut pinta = |q: [Vec3; 3]| {
            let s = q.map(|q| Vec2::new(k.fx * q.x / q.z + k.cx, k.fy * q.y / q.z + k.cy));
            let inv = Vec3::new(1.0 / q[0].z, 1.0 / q[1].z, 1.0 / q[2].z);
            crate::atlas::rasteriza(s, w, h, 0.0, |x, y, b| { let o = &mut z[y * w + x]; *o = o.min(1.0 / b.dot(inv)) });
        };
        if delante == 3 { pinta(q); continue }
        let mut pol: Vec<Vec3> = Vec::with_capacity(4);
        for i in 0..3 {
            let (a, b) = (q[i], q[(i + 1) % 3]);
            if a.z > CERCA { pol.push(a) }
            if (a.z > CERCA) != (b.z > CERCA) { pol.push(a.lerp(b, (CERCA - a.z) / (b.z - a.z))) }
        }
        for i in 2..pol.len() { pinta([pol[0], pol[i - 1], pol[i]]) }
    }
    z
}

/// Completa los huecos de una rejilla con lo de alrededor, de lejos a cerca. `ciclico`: el borde derecho sigue en el izquierdo.
/// `v`: `N` valores por celda; `c`: cuánto se sabe de cada una (0 a 1).
pub(crate) fn completa<const N: usize>(v: &mut [[f32; N]], c: &mut [f32], w: usize, h: usize, ciclico: bool) {
    if w < 2 || h < 2 { return }
    let (w2, h2) = (w.div_ceil(2), h.div_ceil(2));
    let (mut v2, mut c2) = (vec![[0.0; N]; w2 * h2], vec![0.0f32; w2 * h2]);
    v2.par_chunks_mut(w2).zip(c2.par_chunks_mut(w2)).with_min_len(16).enumerate().for_each(|(y2, (v2, c2))| for y in 2 * y2..(2 * y2 + 2).min(h) {
        for x in 0..w {
            let i = y * w + x;
            c2[x / 2] += c[i];
            (0..N).for_each(|k| v2[x / 2][k] += v[i][k] * c[i]);
        }
    });
    for (v, c) in v2.iter_mut().zip(&mut c2) {
        if *c > 0.0 { v.iter_mut().for_each(|x| *x /= *c) }
        *c = c.min(1.0);
    }
    if c2.iter().any(|&c| c < 1.0) { completa(&mut v2, &mut c2, w2, h2, ciclico && w % 2 == 0) }
    let lee = |x: isize, y: isize| {
        let x = if ciclico { x.rem_euclid(w2 as isize) } else { x.clamp(0, w2 as isize - 1) };
        v2[y.clamp(0, h2 as isize - 1) as usize * w2 + x as usize]
    };
    v.par_chunks_mut(w).zip(c.par_chunks_mut(w)).with_min_len(16).enumerate().for_each(|(y, (v, c))| {
        for x in 0..w {
            if c[x] >= 1.0 { continue }
            let (fx, fy) = ((x as f32 - 0.5) / 2.0, (y as f32 - 0.5) / 2.0);
            let (i, j) = (fx.floor(), fy.floor());
            let (tx, ty) = (fx - i, fy - j);
            let q = [lee(i as isize, j as isize), lee(i as isize + 1, j as isize), lee(i as isize, j as isize + 1), lee(i as isize + 1, j as isize + 1)];
            for k in 0..N {
                let g = (q[0][k] * (1.0 - tx) + q[1][k] * tx) * (1.0 - ty) + (q[2][k] * (1.0 - tx) + q[3][k] * tx) * ty;
                v[x][k] = v[x][k] * c[x] + g * (1.0 - c[x]);
            }
            c[x] = 1.0;
        }
    });
}

/// Distancia en cada dirección de la zona, a `w` de ancho. Donde la malla no llega, la de alrededor si está cerca; si no, `lejos`.
pub(crate) fn distancias(m: &Mesh, c: Vec3, z: Zona, lejos: f32, w: usize) -> (usize, usize, Vec<f32>) {
    let h = tamano(w, z);
    // Una cara del cubo abarca un cuarto de vuelta.
    let cubo = Cubo::nuevo(m, c, ((w as f32 / (z.lon.1 - z.lon.0) * FRAC_PI_2) as usize).clamp(256, 1024));
    let fino = (w / W_PROF).max(1);
    let d: Vec<f32> = (0..w * h).into_par_iter().map(|i| cubo.mira(z.direccion(((i % w) as f32 + 0.5) / w as f32, ((i / w) as f32 + 0.5) / h as f32))).collect();
    // Mediana de 5×5: el ruido y los puntos sueltos de la malla se verían como picos y remolinos.
    let d: Vec<f32> = (0..w * h).into_par_iter().map(|i| {
        let (x, y) = (i % w, i / w);
        let mut v: Vec<f32> = Vec::with_capacity(25);
        for b in y.saturating_sub(2)..(y + 3).min(h) { for a in x.saturating_sub(2)..(x + 3).min(w) { v.push(d[b * w + a]) } }
        v.sort_by(f32::total_cmp);
        v[v.len() / 2]
    }).collect();
    let ciclico = z == Zona::ENTERA;
    // Cuánta malla hay cerca de cada celda, a grandes rasgos: un hueco pequeño sigue a la pared; una ventana se abre a lo lejos.
    let mut cerca: Vec<[f32; 1]> = d.iter().map(|d| [d.is_finite() as u8 as f32]).collect();
    for paso in [4 * fino, 8 * fino] {
        let a = cerca.clone();
        cerca.par_iter_mut().enumerate().for_each(|(i, o)| {
            let (x, y) = ((i % w) as isize, (i / w) as isize);
            let (mut s, mut n) = (0.0, 0.0);
            for b in -2..=2 { for c in -2..=2 {
                let (xx, yy) = (x + c * paso as isize, y + b * paso as isize);
                if yy < 0 || yy >= h as isize || (!ciclico && (xx < 0 || xx >= w as isize)) { continue }
                s += a[yy as usize * w + xx.rem_euclid(w as isize) as usize][0];
                n += 1.0;
            } }
            o[0] = s / n;
        });
    }
    let mut v: Vec<[f32; 1]> = d.iter().map(|d| [if d.is_finite() { 1.0 / d.max(0.05) } else { 0.0 }]).collect();
    let mut s: Vec<f32> = d.iter().map(|d| d.is_finite() as u8 as f32).collect();
    if s.iter().all(|&s| s == 0.0) { return (w, h, vec![lejos; w * h]) }
    completa(&mut v, &mut s, w, h, ciclico);
    let d = d.iter().zip(&v).zip(&cerca).map(|((d, v), c)| {
        if d.is_finite() { return *d }
        let t = (c[0] / 0.35).min(1.0);
        1.0 / (v[0] * t + (1.0 - t) * v[0].min(1.0 / lejos)).max(0.02)
    }).collect();
    (w, h, d)
}

/// Ancho del mapa de distancias con el que se pinta. En una zona estrecha de un recorrido, las mismas celdas por vuelta que en la esfera entera.
fn fina(z: Zona, a: &Ajustes) -> usize {
    if a.por_foto { ((W_PROF as f32 * (z.lon.1 - z.lon.0) / (2.0 * PI)) as usize).max(6) } else { W_PROF }
}

/// Mapa más pequeño, para guardarlo: la mediana de cada bloque, que no inventa distancias entre lo de delante y lo de detrás.
fn a_prof(d: &[f32], w: usize, h: usize, w2: usize) -> (usize, usize, Vec<f32>) {
    if w <= w2 { return (w, h, d.to_vec()) }
    let h2 = (h * w2 / w).max(2);
    let o = (0..w2 * h2).map(|i| {
        let (x, y) = (i % w2, i / w2);
        let mut v: Vec<f32> = (y * h / h2..((y + 1) * h / h2).max(y * h / h2 + 1)).flat_map(|b| (x * w / w2..(x + 1) * w / w2).map(move |a| d[b * w + a])).collect();
        v.sort_by(f32::total_cmp);
        v[v.len() / 2]
    }).collect();
    (w2, h2, o)
}

fn tamano(ancho: usize, z: Zona) -> usize {
    ((ancho as f32 * (z.lat.1 - z.lat.0) / (z.lon.1 - z.lon.0)).round() as usize).max(2)
}

/// Lectura bilineal de una rejilla de distancias.
fn lee_prof(p: &[f32], w: usize, h: usize, u: f32, v: f32, ciclico: bool) -> f32 {
    let (x, y) = (u * w as f32 - 0.5, v * h as f32 - 0.5);
    let (i, j) = (x.floor(), y.floor());
    let q = |a: f32, b: f32| {
        let a = if ciclico { (a as isize).rem_euclid(w as isize) as usize } else { a.clamp(0.0, w as f32 - 1.0) as usize };
        p[b.clamp(0.0, h as f32 - 1.0) as usize * w + a]
    };
    let (tx, ty) = (x - i, y - j);
    (q(i, j) * (1.0 - tx) + q(i + 1.0, j) * tx) * (1.0 - ty) + (q(i, j + 1.0) * (1.0 - tx) + q(i + 1.0, j + 1.0) * tx) * ty
}

// ───────────────────────────── Fotos ─────────────────────────────

/// Lo que se guarda de cada foto mientras se elige: se prepara una vez y sirve para todas las paradas.
pub struct Vista {
    a_camara: Mat4,
    pub centro: Vec3,
    k: Intrinsics,
    w: f32,
    h: f32,
    /// Versión muy pequeña: el tono.
    tono: Imagen,
    /// Distancia (profundidad) de cada píxel, a la escala de `tapa`, con los saltos en los bordes de color de la foto. En milímetros: hay cientos de fotos en memoria.
    z: Vec<u16>,
    /// Lo más cercano que tapa, con margen, y a qué escala.
    tapa: Vec<u16>,
    tw: usize,
    th: usize,
    /// Tapado siempre: la máscara de lo que va delante.
    mascara: Option<Vec<bool>>,
    apura: bool,
}

pub(crate) fn reduce(i: &Imagen, w: usize) -> Imagen {
    let h = (i.h * w / i.w).max(1);
    let mut rgb = vec![0u8; w * h * 3];
    rgb.par_chunks_mut(w * 3).enumerate().for_each(|(y, f)| {
        let (y0, y1) = (y * i.h / h, ((y + 1) * i.h / h).max(y * i.h / h + 1));
        for x in 0..w {
            let (x0, x1) = (x * i.w / w, ((x + 1) * i.w / w).max(x * i.w / w + 1));
            let mut s = [0u32; 3];
            for b in y0..y1 { for a in x0..x1 { for k in 0..3 { s[k] += i.rgb[(b * i.w + a) * 3 + k] as u32 } } }
            let n = ((y1 - y0) * (x1 - x0)) as u32;
            for k in 0..3 { f[x * 3 + k] = (s[k] / n) as u8 }
        }
    });
    Imagen { w, h, rgb }
}

/// Mínimo o máximo en una ventana cuadrada.
fn extremo(z: &mut Vec<f32>, w: usize, h: usize, r: usize, op: fn(f32, f32) -> f32) {
    let a: Vec<f32> = (0..w * h).into_par_iter().map(|i| { let (x, y) = (i % w, i / w); (x.saturating_sub(r)..(x + r + 1).min(w)).map(|a| z[y * w + a]).reduce(op).unwrap() }).collect();
    *z = (0..w * h).into_par_iter().map(|i| { let (x, y) = (i % w, i / w); (y.saturating_sub(r)..(y + r + 1).min(h)).map(|b| a[b * w + x]).reduce(op).unwrap() }).collect();
}

/// Máscara de una foto (blanco = lo de delante), a la escala de `tapa`.
fn lee_mascara(ruta: &Path, w: usize, h: usize, r: usize) -> Option<Vec<bool>> {
    let mut d = png::Decoder::new(std::io::BufReader::new(std::fs::File::open(ruta).ok()?));
    d.set_transformations(png::Transformations::EXPAND | png::Transformations::STRIP_16);
    let mut l = d.read_info().ok()?;
    let mut b = vec![0; l.output_buffer_size()?];
    let i = l.next_frame(&mut b).ok()?;
    let (iw, ih, c) = (i.width as usize, i.height as usize, i.color_type.samples());
    let mut z: Vec<f32> = (0..w * h).map(|p| b[((p / w * ih / h) * iw + p % w * iw / w) * c] as f32).collect();
    extremo(&mut z, w, h, r, f32::max);
    Some(z.iter().map(|&v| v > 100.0).collect())
}

/// El LiDAR no ve lo negro: en la malla, un monitor es un hueco por el que se ve el fondo, con algún parche suelto a su distancia. Cada zona de un
/// color se lleva al plano más cercano que sostengan sus parches y lo que la toca: nada puede verse a través de ella. Lo que no es negro, solo si es
/// pequeño y el salto es claro.
fn tapa_negro(z: &mut [f32], img: &Imagen, w: usize, h: usize) {
    let color: Vec<[f32; 3]> = (0..w * h).map(|i| { let (x, y) = ((i % w) * img.w / w, ((i / w) * img.h / h).min(img.h - 1)); let o = (y * img.w + x) * 3; [img.rgb[o] as f32, img.rgb[o + 1] as f32, img.rgb[o + 2] as f32] }).collect();
    let luz = |i: usize| color[i].iter().sum::<f32>() / 3.0;
    let q: Vec<f32> = z.iter().map(|z| if z.is_finite() { 1.0 / z.max(0.1) } else { 0.0 }).collect();
    let mut visto = vec![false; w * h];
    let mut azar = 12345u32;
    for s in 0..w * h {
        if visto[s] { continue }
        visto[s] = true;
        let negra = luz(s) < 58.0;
        let mut zona = vec![s];
        let mut borde = Vec::new();
        let mut n = 0;
        while n < zona.len() {
            let i = zona[n];
            n += 1;
            let (x, y) = (i % w, i / w);
            for j in [(x > 0).then(|| i - 1), (x + 1 < w).then(|| i + 1), (y > 0).then(|| i - w), (y + 1 < h).then(|| i + w)].into_iter().flatten() {
                let junto = if negra { luz(j) < 62.0 && (luz(i) - luz(j)).abs() < 6.0 && (luz(s) - luz(j)).abs() < 28.0 } else { luz(j) >= 58.0 && (0..3).all(|k| (color[i][k] - color[j][k]).abs() < 9.0 && (color[s][k] - color[j][k]).abs() < 40.0) };
                if !junto { borde.push(j) } else if !visto[j] { visto[j] = true; zona.push(j) }
            }
        }
        if zona.len() * 700 < w * h || zona.len() * 3 > w * h { continue }
        // Una zona de color grande suele ser pared o suelo, que se doblan: ahí no se toca lo medido.
        let suelta = !negra && (zona.len() as f32) < 0.12 * (w * h) as f32;
        if !negra && !suelta { continue }
        // Lo medido en la zona y, en lo negro, lo que la toca por debajo: donde se apoya.
        let salto = (zona.len() / 500).max(1);
        let mut m: Vec<[f32; 3]> = zona.iter().step_by(salto).filter(|&&i| q[i] > 0.0).map(|&i| [(i % w) as f32, (i / w) as f32, q[i]]).collect();
        if negra { let baja = zona.iter().map(|i| i / w).max().unwrap(); m.extend(borde.iter().step_by((borde.len() / 500).max(1)).filter(|&&j| q[j] > 0.0 && j / w + h / 16 >= baja).map(|&j| [(j % w) as f32, (j / w) as f32, q[j]])) }
        if m.len() < 12 { continue }
        let (x0, x1, y0, y1) = zona.iter().fold((w, 0, h, 0), |b, i| (b.0.min(i % w), b.1.max(i % w), b.2.min(i / w), b.3.max(i / w)));
        let mut mejor = (0.0f32, [0.0f32; 3]);
        for t in 0..400 {
            let mut toma = || { azar = azar.wrapping_mul(1664525).wrapping_add(1013904223); m[(azar >> 8) as usize % m.len()] };
            // De frente la mitad de las veces: con pocos parches juntos, un plano cualquiera se dispara lejos de ellos.
            let p = if t % 2 == 0 { [0.0, 0.0, toma()[2]] } else {
                let (a, b, c) = (toma(), toma(), toma());
                let det = (b[0] - a[0]) * (c[1] - a[1]) - (c[0] - a[0]) * (b[1] - a[1]);
                if det.abs() < 0.02 * zona.len() as f32 { continue }
                let u = ((b[2] - a[2]) * (c[1] - a[1]) - (c[2] - a[2]) * (b[1] - a[1])) / det;
                let v = ((b[0] - a[0]) * (c[2] - a[2]) - (c[0] - a[0]) * (b[2] - a[2])) / det;
                [u, v, a[2] - u * a[0] - v * a[1]]
            };
            let e = [(x0, y0), (x1, y0), (x0, y1), (x1, y1)].map(|(x, y)| p[0] * x as f32 + p[1] * y as f32 + p[2]);
            let (lo, hi) = e.iter().fold((f32::MAX, f32::MIN), |b, e| (b.0.min(*e), b.1.max(*e)));
            if lo < 0.05 || hi > 2.2 * lo { continue }
            // A favor, lo que está en el plano; en contra, y más, lo que queda por delante. Lo de detrás se ve a través: no cuenta.
            let nota: f32 = m.iter().map(|m| { let d = m[2] / (p[0] * m[0] + p[1] * m[1] + p[2]); if d > 1.08 { -2.0 } else if d > 0.93 { 1.0 } else { 0.0 } }).sum();
            if nota > mejor.0 { mejor = (nota, p) }
        }
        if mejor.0 < 8.0f32.max(0.03 * m.len() as f32) { continue }
        let p = mejor.1;
        for &i in &zona {
            let e = p[0] * (i % w) as f32 + p[1] * (i / w) as f32 + p[2];
            if q[i] == 0.0 || negra && q[i] < 0.93 * e || suelta && q[i] < 0.8 * e { z[i] = 1.0 / e }
        }
    }
}

/// Profundidad de una foto con los saltos llevados a sus bordes de color. El LiDAR redondea los contornos y no ve lo negro: con los suyos,
/// las mesas se ondulan y los monitores se derriten. Cada píxel toma la mediana de alrededor, pesando más lo de su mismo color.
fn cinye(z: &[f32], img: &Imagen, w: usize, h: usize, lejos: f32) -> Vec<f32> {
    let mut v: Vec<[f32; 1]> = z.iter().map(|z| [if z.is_finite() { 1.0 / z.max(0.05) } else { 0.0 }]).collect();
    let mut hay: Vec<f32> = z.iter().map(|z| z.is_finite() as u8 as f32).collect();
    if hay.iter().all(|&h| h == 0.0) { return vec![lejos; w * h] }
    let sabe: Vec<f32> = hay.iter().map(|h| h.max(0.05)).collect();
    completa(&mut v, &mut hay, w, h, false);
    let d: Vec<f32> = v.iter().map(|v| 1.0 / v[0].max(1.0 / lejos.max(0.1) * 0.25)).collect();
    let color: Vec<[f32; 3]> = (0..w * h).map(|i| { let (x, y) = ((i % w) * img.w / w, ((i / w) * img.h / h).min(img.h - 1)); let o = (y * img.w + x) * 3; [img.rgb[o] as f32, img.rgb[o + 1] as f32, img.rgb[o + 2] as f32] }).collect();
    let gauss: Vec<f32> = (0..256).map(|i| (-(i as f32 / 8.0)).exp()).collect();
    let (radio, sigma) = (8isize, 14.0f32);
    (0..w * h).map(|i| {
        let (x, y) = ((i % w) as isize, (i / w) as isize);
        // Lejos de un salto no hay nada que mover.
        let q = |a: isize, b: isize| d[(y + b).clamp(0, h as isize - 1) as usize * w + (x + a).clamp(0, w as isize - 1) as usize];
        let e = [q(radio, 0), q(-radio, 0), q(0, radio), q(0, -radio), q(radio, radio), q(-radio, radio), q(radio, -radio), q(-radio, -radio)];
        let (lo, hi) = e.iter().fold((d[i], d[i]), |m, v| (m.0.min(*v), m.1.max(*v)));
        if hi < lo * 1.06 && sabe[i] > 0.5 { return d[i] }
        let (mut v, mut total) = (Vec::<(f32, f32)>::with_capacity(25), 0.0f32);
        for b in (-radio..=radio).step_by(4) {
            for a in (-radio..=radio).step_by(4) {
                let (xx, yy) = (x + a, y + b);
                if xx < 0 || yy < 0 || xx >= w as isize || yy >= h as isize { continue }
                let j = yy as usize * w + xx as usize;
                let c: f32 = (0..3).map(|k| (color[j][k] - color[i][k]).powi(2)).sum::<f32>() / 3.0;
                let s = sabe[j] * gauss[((c / (sigma * sigma) + (a * a + b * b) as f32 / (radio * radio) as f32) * 8.0).min(255.0) as usize];
                if s > 1e-4 { v.push((d[j], s)); total += s }
            }
        }
        if total < 0.02 { return d[i] }
        v.sort_unstable_by(|a, b| a.0.total_cmp(&b.0));
        let mut s = 0.0;
        v.iter().find(|q| { s += q.1; s >= 0.5 * total }).map_or(d[i], |q| q.0)
    }).collect()
}

/// Altura del suelo bajo un punto: la más repetida entre 0,6 y 2,2 m por debajo, si ocupa bastante.
fn busca_suelo(p: &Punto, (w, h, d): &(usize, usize, Vec<f32>)) -> Option<f32> {
    let mut n = [0.0f32; 160];
    let mut total = 0.0;
    for i in 0..w * h {
        let dir = p.zona.direccion(((i % w) as f32 + 0.5) / *w as f32, ((i / w) as f32 + 0.5) / *h as f32);
        if dir.y > -0.35 { continue }
        let peso = (1.0 - dir.y * dir.y).max(0.0).sqrt();
        total += peso;
        let b = (-dir.y * d[i] - 0.6) * 100.0;
        if b >= 0.0 && b < 160.0 { n[b as usize] += peso }
    }
    let s = |i: usize| -> f32 { n[i.saturating_sub(2)..(i + 3).min(160)].iter().sum() };
    let i = (0..160).max_by(|&a, &b| s(a).total_cmp(&s(b)))?;
    if s(i) < 0.2 * total { return None }
    let (mut a, mut b) = (0.0, 0.0);
    for k in i.saturating_sub(2)..(i + 3).min(160) { a += n[k] * (k as f32 + 0.5); b += n[k] }
    Some(p.centro.y - 0.6 - a / b * 0.01)
}

/// Cuánto alargar el rayo de `c` a `q` para que acabe en el suelo, si `q` está casi en él: lo que ondula la malla se nota mucho a los pies.
fn al_suelo(c: Vec3, q: Vec3, suelo: f32) -> Option<f32> {
    let dy = c.y - q.y;
    ((q.y - suelo).abs() < 0.05 && dy > 0.3).then(|| ((c.y - suelo) / dy).clamp(0.8, 1.25))
}

/// Distancia al punto de vista de lo que ve una foto, en cada celda de la panorámica (infinito donde no llega). Se rompe en los saltos: entre lo
/// de delante y lo de detrás no hay superficie.
pub(crate) fn proyecta(v: &Vista, p: &Punto, suelo: Option<f32>, w: usize, h: usize) -> Vec<f32> {
    let mut o = vec![f32::INFINITY; w * h];
    let paso = 2usize;
    let (nx, ny) = ((v.tw - 1) / paso + 1, (v.th - 1) / paso + 1);
    let a_mundo = v.a_camara.inverse();
    let k = v.k.scaled(v.tw as f32 / v.w, v.th as f32 / v.h);
    let medio = 0.5 * (p.zona.lon.0 + p.zona.lon.1);
    let (ancho, alto) = (p.zona.lon.1 - p.zona.lon.0, p.zona.lat.1 - p.zona.lat.0);
    // Celda (con la longitud respecto al centro de la zona), distancia y profundidad en la foto.
    let g: Vec<(Vec2, f32, f32)> = (0..nx * ny).map(|i| {
        let (x, y) = ((i % nx) * paso, (i / nx) * paso);
        let z = v.z[y * v.tw + x] as f32 * 1e-3;
        let mut q = a_mundo.transform_point3(k.unproject(x as f32 + 0.5, y as f32 + 0.5, z));
        if let Some(s) = suelo && let Some(t) = al_suelo(v.centro, q, s) { q = v.centro + (q - v.centro) * t }
        let q = q - p.centro;
        let (lon, lat) = angulos(q);
        let l = (lon - medio + PI).rem_euclid(2.0 * PI) - PI;
        (Vec2::new((l + 0.5 * ancho) / ancho * w as f32, (p.zona.lat.1 - lat) / alto * h as f32), q.length(), z)
    }).collect();
    let vuelta = 2.0 * PI / ancho * w as f32;
    let lado = v.centro.distance(p.centro);
    for y in 0..ny - 1 {
        for x in 0..nx - 1 {
            let i = y * nx + x;
            let q = [i, i + 1, i + nx, i + nx + 1].map(|i| g[i]);
            let (lo, hi) = q.iter().fold((f32::MAX, 0.0f32), |m, q| (m.0.min(q.2), m.1.max(q.2)));
            // Desde casi el mismo sitio, un salto no abre hueco: si apenas se estira, la foto sigue entera.
            if hi > lo * 1.12 + 0.02 && lado * (1.0 / lo - 1.0 / hi) > 0.06 { continue }
            for t in [[q[0], q[1], q[2]], [q[1], q[3], q[2]]] {
                let mut c = t.map(|t| t.0);
                let (a, b) = (c.iter().map(|c| c.x).fold(f32::MAX, f32::min), c.iter().map(|c| c.x).fold(f32::MIN, f32::max));
                let cruza = b - a > 0.5 * vuelta;
                if cruza { c.iter_mut().filter(|c| c.x < 0.5 * (a + b)).for_each(|c| c.x += vuelta) }
                // Sobre los polos el triángulo da la vuelta entera: ahí pinta la malla.
                if cruza && c.iter().map(|c| c.x).fold(f32::MIN, f32::max) - c.iter().map(|c| c.x).fold(f32::MAX, f32::min) > 0.25 * vuelta { continue }
                for d in if cruza { vec![0.0, -vuelta] } else { vec![0.0] } {
                    crate::atlas::rasteriza(c.map(|c| Vec2::new(c.x + d, c.y)), w, h, 0.0, |x, y, b| {
                        let z = b.x * t[0].1 + b.y * t[1].1 + b.z * t[2].1;
                        let o = &mut o[y * w + x];
                        *o = o.min(z);
                    });
                }
            }
        }
    }
    o
}

impl Vista {
    pub(crate) fn nueva(f: &Photo, img: &Imagen, tapa: &Mesh, mascara: Option<&Path>, a: &Ajustes) -> Self {
        let k = f.intrinsics.scaled(img.w as f32 / f.width.max(1) as f32, img.h as f32 / f.height.max(1) as f32);
        let a_camara = f.cam_to_world.inverse();
        let e = W_TAPA as f32 / img.w as f32;
        let (tw, th) = (W_TAPA, (img.h as f32 * e).ceil() as usize);
        let mut z = profundidad(tapa, &|p| a_camara.transform_point3(p), k.scaled(e, e), tw, th);
        let mini = reduce(img, W_TAPA.min(img.w));
        let mm = |z: &f32| (z * 1000.0).min(65535.0) as u16;
        let mut llena = z.clone();
        if a.negro { tapa_negro(&mut llena, &mini, tw, th) }
        let suya = cinye(&llena, &mini, tw, th, a.lejos);
        extremo(&mut z, tw, th, a.margen, f32::min);
        Self {
            z: suya.iter().map(mm).collect(),
            a_camara, centro: f.cam_to_world.w_axis.truncate(), k, w: img.w as f32, h: img.h as f32, tono: reduce(img, 48.min(img.w)), tapa: z.iter().map(mm).collect(), tw, th,
            mascara: mascara.and_then(|m| lee_mascara(m, tw, th, a.margen)), apura: a.apura,
        }
    }

    /// Dónde cae el punto, si la foto lo encuadra: píxel, profundidad y cercanía al borde (0 en el borde, 1 dentro).
    fn cae(&self, p: Vec3) -> Option<(f32, f32, f32, f32)> {
        let c = self.a_camara.transform_point3(p);
        let (x, y) = self.k.project(c)?;
        let b = x.min(y).min(self.w - x).min(self.h - y) / (0.12 * self.w.min(self.h));
        (c.z > 0.05 && b > 0.0).then_some((x, y, c.z, b.min(1.0)))
    }

    /// 1 = se ve; casi 0 = hay algo delante (último recurso); 0 = no sirve. `giro`: ángulo entre mirar desde aquí y desde el punto de vista.
    /// Desde casi el mismo sitio nada puede tapar, diga lo que diga una malla con ruido; y lo tapado solo sirve si se mira casi igual.
    fn libre(&self, x: f32, y: f32, z: f32, giro: f32) -> f32 {
        let i = ((y / self.h * self.th as f32) as usize).min(self.th - 1) * self.tw + ((x / self.w * self.tw as f32) as usize).min(self.tw - 1);
        if self.mascara.as_ref().is_some_and(|m| m[i]) { return 0.0 }
        if giro < 0.035 && self.apura || self.tapa[i] == u16::MAX || z <= self.tapa[i] as f32 * 1.04e-3 + 0.05 { 1.0 } else if self.apura && giro < 0.2 { 1e-5 } else { 0.0 }
    }

    fn tono(&self, x: f32, y: f32, g: &[f32; 3]) -> [f32; 3] {
        let c = bilineal(&self.tono, x / self.w * self.tono.w as f32, y / self.h * self.tono.h as f32);
        [0, 1, 2].map(|k| c[k] * g[k])
    }

    /// Como `nota`, para lo que se sabe que la foto ve porque sale de ella.
    fn nota_libre(&self, p: Vec3, c: Vec3, por_rad: f32) -> Option<f32> {
        let (x, y, _, borde) = self.cae(p)?;
        let i = ((y / self.h * self.th as f32) as usize).min(self.th - 1) * self.tw + ((x / self.w * self.tw as f32) as usize).min(self.tw - 1);
        if self.mascara.as_ref().is_some_and(|m| m[i]) { return None }
        let giro = ((p - c).normalize_or_zero() - (p - self.centro).normalize_or_zero()).length();
        if giro > 0.9 { return None }
        let nitida = (self.k.fx * (p - c).length() / (p - self.centro).length().max(0.05) / por_rad).min(1.0);
        Some(borde * borde * nitida / (giro * giro + 0.0025))
    }

    /// Cuánto vale esta foto para ver `p` como desde `c`. `por_rad`: píxeles por radián que se quieren pintar.
    fn nota(&self, p: Vec3, c: Vec3, por_rad: f32) -> Option<(f32, f32, f32)> {
        let (x, y, z, borde) = self.cae(p)?;
        let (a, b) = ((p - c).normalize_or_zero(), (p - self.centro).normalize_or_zero());
        let giro = (a - b).length();
        let libre = self.libre(x, y, z, giro);
        // Por detrás no se ve lo mismo.
        if libre == 0.0 || giro > 1.2 { return None }
        // Resolución que da esta foto sobre lo que se ve desde `c`.
        let nitida = (self.k.fx * (p - c).length() / (p - self.centro).length().max(0.05) / por_rad).min(1.0);
        Some((x, y, borde * borde * libre * nitida / (giro * giro + 0.0025)))
    }
}

/// Iguala la exposición entre fotos, con puntos que ven varias. Los tonos se comparan en logaritmo.
fn iguala(vistas: &[&Vista], puntos: &[(Vec3, Vec3)]) -> Vec<[f32; 3]> {
    let n = vistas.len();
    // (foto a, foto b, log a − log b)
    let pares: Vec<(usize, usize, [f32; 3])> = puntos.par_iter().flat_map_iter(|&(p, c)| {
        let mut v: Vec<(f32, usize, [f32; 3])> = vistas.iter().enumerate().filter_map(|(i, f)| {
            let (x, y, s) = f.nota(p, c, 1.0)?;
            let t = f.tono(x, y, &[1.0; 3]);
            (s > 0.05 && t.iter().all(|&t| t > 8.0 && t < 247.0)).then_some((s, i, t.map(f32::ln)))
        }).collect();
        v.sort_by(|a, b| b.0.total_cmp(&a.0));
        v.truncate(4);
        let mut o = Vec::new();
        for i in 0..v.len() { for j in i + 1..v.len() { o.push((v[i].1, v[j].1, [0, 1, 2].map(|k| v[i].2[k] - v[j].2[k]))) } }
        o
    }).collect();
    let mut g = vec![[0.0f32; 3]; n];
    // Gauss-Seidel amortiguado, con un ancla suave para que el conjunto no se aclare ni se oscurezca.
    let mut de: Vec<Vec<(usize, [f32; 3])>> = vec![Vec::new(); n];
    for (a, b, d) in pares { de[a].push((b, d.map(|x| -x))); de[b].push((a, d)) }
    for _ in 0..40 {
        for i in 0..n {
            if de[i].is_empty() { continue }
            let ancla = 0.05 * de[i].len() as f32 + 1.0;
            for k in 0..3 {
                // Pesos que descuentan los pares dispares: suelen ser algo que se ha movido.
                let (mut s, mut p) = (0.0, ancla);
                for (j, d) in &de[i] {
                    let quiere = g[*j][k] + d[k];
                    let w = 1.0 / (1.0 + ((quiere - g[i][k]) / 0.15).powi(2));
                    s += w * quiere;
                    p += w;
                }
                g[i][k] = (s / p).clamp(-0.7, 0.7);
            }
        }
    }
    g.into_iter().map(|g| g.map(f32::exp)).collect()
}


// ───────────────────────────── Pintar ─────────────────────────────

/// Un punto de vista por pintar.
pub struct Punto {
    pub centro: Vec3,
    pub zona: Zona,
}

/// Lee cada foto y deja lo que hace falta para elegir: tono, qué tapa a qué. `mascara(i)`: archivo con lo que no debe salir en la foto `i`, si
/// lo hay. `tapa`: malla de todo lo que puede ponerse delante en las fotos. `None` = cancelado.
pub fn prepara(fotos: &[Photo], lee: &(dyn Fn(usize) -> Result<Imagen, String> + Sync), mascara: &(dyn Fn(usize) -> Option<std::path::PathBuf> + Sync), tapa: &Mesh, a: &Ajustes,
               sigue: &(dyn Fn(f32) -> bool + Sync)) -> Result<Option<Vec<Vista>>, String> {
    let mut vistas: Vec<Vista> = Vec::with_capacity(fotos.len());
    // De cuatro en cuatro: cada foto de 12 MP ocupa 36 MB descomprimida.
    for g in (0..fotos.len()).collect::<Vec<_>>().chunks(4) {
        let v: Vec<Result<Vista, String>> = g.par_iter().map(|&i| Ok(Vista::nueva(&fotos[i], &lee(i)?, tapa, mascara(i).as_deref(), a))).collect();
        for v in v { vistas.push(v?) }
        if !sigue(vistas.len() as f32 / fotos.len() as f32) { return Ok(None) }
    }
    Ok(Some(vistas))
}

/// Pinta varias panorámicas a la vez (así cada foto se lee una vez, no una por panorámica). `lee(i)`: la foto de `vistas[i]`. `fondo`: malla de lo
/// que se ve. `None` = cancelado.
pub fn pinta(puntos: &[Punto], vistas: &[&Vista], lee: &(dyn Fn(usize) -> Result<Imagen, String> + Sync), fondo: &Mesh, a: &Ajustes, sigue: &(dyn Fn(f32) -> bool + Sync)) -> Result<Option<Vec<Panorama>>, String> {
    use std::sync::atomic::{AtomicUsize, Ordering::Relaxed};
    let hechas = AtomicUsize::new(0);
    let paso = |base: f32, parte: f32, n: usize| sigue(base + parte * (hechas.fetch_add(1, Relaxed) + 1) as f32 / n as f32);
    let malla: Vec<(usize, usize, Vec<f32>)> = puntos.iter().map(|p| distancias(fondo, p.centro, p.zona, a.lejos, fina(p.zona, a))).collect();
    let muestras: Vec<(Vec3, Vec3)> = puntos.iter().zip(&malla).flat_map(|(p, (w, h, d))| {
        (0..w * h).step_by((w * h / 760).clamp(1, 97)).map(move |i| (p.centro + p.zona.direccion(((i % w) as f32 + 0.5) / *w as f32, ((i / w) as f32 + 0.5) / *h as f32) * d[i], p.centro))
    }).collect();
    let ganancia = iguala(vistas, &muestras);
    let suelos: Vec<Option<f32>> = puntos.iter().zip(&malla).map(|(p, m)| if a.por_foto { busca_suelo(p, m) } else { None }).collect();
    let mut prof: Vec<(usize, usize, Vec<f32>)> = malla;
    for ((p, (w, h, d)), s) in puntos.iter().zip(&mut prof).zip(&suelos) {
        let Some(s) = *s else { continue };
        for (i, d) in d.iter_mut().enumerate() {
            let dir = p.zona.direccion(((i % *w) as f32 + 0.5) / *w as f32, ((i / *w) as f32 + 0.5) / *h as f32);
            if let Some(t) = al_suelo(Vec3::ZERO, dir * *d, s - p.centro.y) { *d *= t }
        }
    }

    // Quién pinta cada píxel (el detalle) y con qué tono. A un tercio de resolución: las notas cambian despacio.
    struct Mapa { w: usize, h: usize, quien: Vec<u16>, tono: Vec<[f32; 3]>, dist: Vec<f32> }
    const R: usize = 3;
    let punto = |j: usize, u: f32, v: f32| {
        let (p, (w, h, d)) = (&puntos[j], &prof[j]);
        p.centro + p.zona.direccion(u, v) * lee_prof(d, *w, *h, u, v, p.zona == Zona::ENTERA)
    };
    let mapas: Vec<Mapa> = puntos.iter().enumerate().map(|(j, p)| {
        let (w, h) = (a.ancho.div_ceil(R), tamano(a.ancho, p.zona).div_ceil(R));
        let por_rad = a.ancho as f32 / (p.zona.lon.1 - p.zona.lon.0);
        // Lo que ve cada foto cercana, llevado al punto de vista: nota y distancia en cada celda.
        const N: usize = 8;
        let mut cerca: Vec<usize> = (0..vistas.len()).filter(|&f| vistas[f].centro.distance(p.centro) < 2.5).collect();
        if !a.por_foto { cerca.clear() }
        cerca.sort_by(|&a, &b| vistas[a].centro.distance(p.centro).total_cmp(&vistas[b].centro.distance(p.centro)));
        cerca.truncate(60);
        let mut c: Vec<[(f32, u16, f32); N]> = vec![[(0.0, SIN, 0.0); N]; w * h];
        for g in cerca.chunks(8) {
            let pr: Vec<Vec<f32>> = g.par_iter().map(|&f| proyecta(vistas[f], p, suelos[j], w, h)).collect();
            c.par_iter_mut().enumerate().for_each(|(i, c)| {
                let dir = p.zona.direccion(((i % w) as f32 + 0.5) / w as f32, ((i / w) as f32 + 0.5) / h as f32);
                for (d, &f) in pr.iter().zip(g) {
                    let d = d[i];
                    if !d.is_finite() { continue }
                    let Some(s) = vistas[f].nota_libre(p.centro + dir * d, p.centro, por_rad) else { continue };
                    if s <= c[N - 1].0 { continue }
                    c[N - 1] = (s, f as u16, d);
                    let mut e = N - 1;
                    while e > 0 && c[e].0 > c[e - 1].0 { c.swap(e, e - 1); e -= 1 }
                }
            });
        }
        #[allow(clippy::type_complexity)]
        let v: Vec<([(u16, f32); K], [f32; 3], [f32; K])> = (0..w * h).into_par_iter().map(|i| {
            let (u, t) = (((i % w) as f32 + 0.5) / w as f32, ((i / w) as f32 + 0.5) / h as f32);
            let mut m = [(0.0f32, 0usize, 0.0f32); K];
            let total: f32 = c[i].iter().map(|c| c.0).sum();
            if total > 0.0 {
                // Si unas ven algo cerca y otras lo de detrás, lo de cerca tapa, siempre que lo digan bastantes.
                let mut l: Vec<(f32, u16, f32)> = c[i].iter().filter(|c| c.0 > 0.0).copied().collect();
                l.sort_unstable_by(|a, b| a.2.total_cmp(&b.2));
                let d = l.iter().find(|q| { let s: f32 = l.iter().filter(|o| (o.2 / q.2 - 1.0).abs() < 0.12).map(|o| o.0).sum(); s > 0.35 * total }).map_or(c[i][0].2, |q| q.2);
                let mut e = 0;
                for q in c[i].iter().filter(|q| q.0 > 0.0 && (q.2 < d * 1.25 && q.2 > d * 0.95 || vistas[q.1 as usize].centro.distance(p.centro) * (1.0 / d - 1.0 / q.2).abs() < 0.06)) { if e < K { m[e] = (q.0, q.1 as usize, q.2); e += 1 } }
            }
            if m[0].0 <= 0.0 {
                // Ninguna foto cercana llega aquí: con la malla.
                let q = punto(j, u, t);
                let d = q.distance(p.centro);
                for (f, v) in vistas.iter().enumerate() {
                    if a.por_foto && p.centro.y - q.y > 0.7 * d && d < 1.7 && v.centro.distance(q) > 2.4 { continue }
                    let Some((_, _, s)) = v.nota(q, p.centro, por_rad) else { continue };
                    if s <= m[K - 1].0 { continue }
                    m[K - 1] = (s, f, d);
                    let mut e = K - 1;
                    while e > 0 && m[e].0 > m[e - 1].0 { m.swap(e, e - 1); e -= 1 }
                }
            }
            if m[0].0 <= 0.0 { return ([(SIN, 0.0); K], [0.0; 3], [0.0; K]) }
            let dir = p.zona.direccion(u, t);
            let (mut s, mut n) = ([0.0; 3], 0.0);
            for &(q, f, d) in m.iter().filter(|q| q.0 > 0.02 * m[0].0) {
                let Some((x, y, ..)) = vistas[f].cae(p.centro + dir * d) else { continue };
                let t = vistas[f].tono(x, y, &ganancia[f]);
                (0..3).for_each(|k| s[k] += q * t[k]);
                n += q;
            }
            (m.map(|q| if q.0 > 0.0 { (q.1 as u16, (m[0].0 / q.0).ln()) } else { (SIN, 0.0) }), s.map(|s| s / n.max(1e-9)), m.map(|q| q.2))
        }).collect();
        drop(c);
        let cand: Vec<[(u16, f32); K]> = v.iter().map(|v| v.0).collect();
        let mut quien = reparte(&cand, w, h, p.zona == Zona::ENTERA);
        let mut dist: Vec<f32> = v.iter().zip(&quien).map(|(v, q)| (0..K).find(|&k| v.0[k].0 == *q && *q != SIN).map_or(0.0, |k| v.2[k])).collect();
        if a.por_foto {
            // Celdas por grado cuadrado.
            let grado = (w as f32 / (p.zona.lon.1 - p.zona.lon.0).to_degrees()).powi(2);
            for _ in 0..2 { remienda(p, vistas, &mut quien, &mut dist, w, h, grado) }
        }
        Mapa { w, h, quien, tono: v.iter().map(|v| v.1).collect(), dist }
    }).collect();
    if !sigue(0.25) { return Ok(None) }

    // Color sin redondear hasta el final: detalle de la foto elegida sobre el tono común.
    let mut salidas: Vec<Vec<u8>> = puntos.iter().map(|p| vec![0u8; a.ancho * tamano(a.ancho, p.zona) * 3]).collect();
    let mut llenos: Vec<Vec<bool>> = puntos.iter().map(|p| vec![false; a.ancho * tamano(a.ancho, p.zona)]).collect();
    let usadas: Vec<usize> = { let mut u: Vec<usize> = mapas.iter().flat_map(|m| &m.quien).filter(|q| **q != SIN).map(|&q| q as usize).collect(); u.sort_unstable(); u.dedup(); u };
    for g in usadas.chunks(4) {
        let img: Vec<Result<Imagen, String>> = g.par_iter().map(|&i| lee(i)).collect();
        let mut de = vec![usize::MAX; vistas.len()];
        let mut imgs = Vec::new();
        for (r, &i) in img.into_iter().zip(g) { de[i] = imgs.len(); imgs.push(r?) }
        for (j, m) in mapas.iter().enumerate() {
            let (w, h) = (a.ancho, tamano(a.ancho, puntos[j].zona));
            let ciclico = puntos[j].zona == Zona::ENTERA;
            salidas[j].par_chunks_mut(w * 3).zip(llenos[j].par_chunks_mut(w)).enumerate().for_each(|(y, (f, l))| {
                for x in 0..w {
                    let c = (y / R).min(m.h - 1) * m.w + (x / R).min(m.w - 1);
                    let q = m.quien[c];
                    if q == SIN || de[q as usize] == usize::MAX { continue }
                    let (u, v) = ((x as f32 + 0.5) / w as f32, (y as f32 + 0.5) / h as f32);
                    let (vista, img) = (vistas[q as usize], &imgs[de[q as usize]]);
                    let d = if !a.por_foto { punto(j, u, v).distance(puntos[j].centro) } else { dist_en(&m.dist, &m.quien, m.w, m.h, u, v, c, ciclico) };
                    let Some((px, py, ..)) = vista.cae(puntos[j].centro + puntos[j].zona.direccion(u, v) * d) else { continue };
                    let (n, t) = (bicubica(img, px, py), vista.tono(px, py, &ganancia[q as usize]));
                    let comun = tono_en(&m.tono, &m.quien, m.w, m.h, u, v, ciclico);
                    for k in 0..3 {
                        let detalle = n[k] * ganancia[q as usize][k] - t[k];
                        f[x * 3 + k] = (comun[k] + detalle).round().clamp(0.0, 255.0) as u8;
                    }
                    l[x] = true;
                }
            });
        }
        if !g.iter().all(|_| paso(0.25, 0.7, usadas.len())) { return Ok(None) }
    }
    Ok(Some(puntos.iter().zip(prof).zip(salidas.into_iter().zip(llenos)).map(|((p, (pw, ph, prof)), (mut rgb, lleno))| {
        let (w, h) = (a.ancho, tamano(a.ancho, p.zona));
        // Cada fila de la esfera cuenta lo que ocupa de verdad.
        let peso = |y: usize| (p.zona.lat.1 - (y as f32 + 0.5) / h as f32 * (p.zona.lat.1 - p.zona.lat.0)).cos();
        let (mut si, mut no) = (0.0, 0.0);
        for y in 0..h { let n = lleno[y * w..(y + 1) * w].iter().filter(|&&l| l).count() as f32; si += n * peso(y); no += (w as f32 - n) * peso(y) }
        rellena(&mut rgb, &lleno, w, h, p.zona == Zona::ENTERA);
        let (pw, ph, prof) = a_prof(&prof, pw, ph, W_PROF);
        Panorama { w, h, rgb, pw, ph, prof, visto: si / (si + no).max(1e-6) }
    }).collect()))
}

/// Qué foto pinta cada celda: la que mejor nota tiene, pero sin cambiar por poco de una celda a la de al lado (cada cambio es una costura).
/// `cand`: fotos de mejor a peor, con el logaritmo de cuánto pierde cada una frente a la primera.
fn reparte(cand: &[[(u16, f32); K]], w: usize, h: usize, ciclico: bool) -> Vec<u16> {
    const COSTURA: f32 = 0.45;
    let mut q: Vec<u16> = cand.iter().map(|c| c[0].0).collect();
    for v in 0..24 {
        let a = q.clone();
        // En damero, para que dos vecinas no se copien la una a la otra a la vez.
        q.par_iter_mut().enumerate().for_each(|(i, o)| {
            let (x, y) = (i % w, i / w);
            if (x + y) % 2 != v % 2 || a[i] == SIN { return }
            let mut vec = [SIN; 4];
            if x > 0 { vec[0] = a[i - 1] } else if ciclico { vec[0] = a[i + w - 1] }
            if x + 1 < w { vec[1] = a[i + 1] } else if ciclico { vec[1] = a[i + 1 - w] }
            if y > 0 { vec[2] = a[i - w] }
            if y + 1 < h { vec[3] = a[i + w] }
            let coste = |c: &(u16, f32)| c.1 + COSTURA * vec.iter().filter(|&&b| b != SIN && b != c.0).count() as f32;
            *o = cand[i].iter().filter(|c| c.0 != SIN).min_by(|a, b| coste(a).total_cmp(&coste(b))).unwrap().0;
        });
    }
    q
}

/// Quita los trocitos. El que está rodeado por una sola foto (lo negro, donde el LiDAR no ve, y esa foto quedó mal colocada) lo pinta ella, con la
/// distancia de su borde. El suelto y visto desde un sitio muy distinto se deja sin pintar: mejor un difuminado que un mosaico de añicos.
fn remienda(p: &Punto, vistas: &[&Vista], quien: &mut [u16], dist: &mut [f32], w: usize, h: usize, grado: f32) {
    let ciclico = p.zona == Zona::ENTERA;
    let vecinas = |i: usize| {
        let (x, y) = (i % w, i / w);
        [if x > 0 { i - 1 } else if ciclico { i + w - 1 } else { i }, if x + 1 < w { i + 1 } else if ciclico { i + 1 - w } else { i }, if y > 0 { i - w } else { i }, if y + 1 < h { i + w } else { i }]
    };
    let (chico, suelto, lejos) = (30.0 * grado, 30.0 * grado, 0.35);
    let mut visto = vec![false; w * h];
    let mut trozo = Vec::new();
    for i in 0..w * h {
        if visto[i] || quien[i] == SIN { continue }
        visto[i] = true;
        trozo.clear();
        trozo.push(i);
        let q = quien[i];
        // Lo que lo rodea: celda y foto.
        let mut borde: Vec<usize> = Vec::new();
        let mut n = 0;
        while n < trozo.len() {
            for j in vecinas(trozo[n]) {
                if quien[j] != q { borde.push(j) } else if !visto[j] { visto[j] = true; trozo.push(j) }
            }
            n += 1;
        }
        // Cerca de los polos las celdas son estrechas.
        let area = trozo.len() as f32 * p.zona.direccion(0.5, ((i / w) as f32 + 0.5) / h as f32).with_y(0.0).length();
        if area > chico.max(suelto) { continue }
        let mut cuenta: rustc_hash::FxHashMap<u16, usize> = Default::default();
        borde.iter().for_each(|&j| *cuenta.entry(quien[j]).or_default() += 1);
        let Some((&otra, &veces)) = cuenta.iter().filter(|c| *c.0 != SIN).max_by_key(|c| (*c.1, *c.0)) else { continue };
        let lado = |f: u16, d: f32| vistas[f as usize].centro.distance(p.centro) / d.max(0.1);
        if area < chico && veces as f32 > 0.6 * borde.len() as f32 {
            borde.retain(|&j| quien[j] == otra);
            borde.sort_unstable();
            borde.dedup();
            let salto = (borde.len() / 48).max(1);
            let nuevas: Vec<f32> = trozo.iter().map(|&i| {
                let (mut s, mut n) = (0.0, 0.0);
                for &j in borde.iter().step_by(salto) {
                    let dx = (i % w).abs_diff(j % w);
                    let dx = if ciclico { dx.min(w - dx) } else { dx } as f32;
                    let dy = (i / w).abs_diff(j / w) as f32;
                    let g = 1.0 / (dx * dx + dy * dy).max(0.5);
                    s += g / dist[j];
                    n += g;
                }
                n / s
            }).collect();
            let cabe = trozo.iter().zip(&nuevas).all(|(&i, &d)| lado(otra, d) < 0.3 && vistas[otra as usize].cae(p.centro + p.zona.direccion(((i % w) as f32 + 0.5) / w as f32, ((i / w) as f32 + 0.5) / h as f32) * d).is_some());
            if cabe { trozo.iter().zip(nuevas).for_each(|(&i, d)| { quien[i] = otra; dist[i] = d }); continue }
        }
        if area < suelto && lado(q, dist[trozo[trozo.len() / 2]]) > lejos { trozo.iter().for_each(|&i| quien[i] = SIN) }
    }
}

/// Distancia en un punto, suave dentro de lo que pinta la misma foto a parecida distancia; entre superficies, la de la celda.
#[allow(clippy::too_many_arguments)]
fn dist_en(d: &[f32], q: &[u16], w: usize, h: usize, u: f32, v: f32, c: usize, ciclico: bool) -> f32 {
    let (x, y) = (u * w as f32 - 0.5, v * h as f32 - 0.5);
    let (i, j) = (x.floor() as isize, y.floor() as isize);
    let (tx, ty) = (x - i as f32, y - j as f32);
    let (mut s, mut n) = (0.0, 0.0);
    for (a, b, p) in [(0, 0, (1.0 - tx) * (1.0 - ty)), (1, 0, tx * (1.0 - ty)), (0, 1, (1.0 - tx) * ty), (1, 1, tx * ty)] {
        let xx = if ciclico { (i + a).rem_euclid(w as isize) } else { (i + a).clamp(0, w as isize - 1) } as usize;
        let e = (j + b).clamp(0, h as isize - 1) as usize * w + xx;
        if q[e] != q[c] || (d[e] / d[c] - 1.0).abs() > 0.06 { continue }
        s += p * d[e];
        n += p;
    }
    if n > 0.0 { s / n } else { d[c] }
}

/// Tono común en un punto, bilineal, sin contar las celdas vacías.
fn tono_en(t: &[[f32; 3]], q: &[u16], w: usize, h: usize, u: f32, v: f32, ciclico: bool) -> [f32; 3] {
    let (x, y) = (u * w as f32 - 0.5, v * h as f32 - 0.5);
    let (i, j) = (x.floor() as isize, y.floor() as isize);
    let (tx, ty) = (x - i as f32, y - j as f32);
    let (mut s, mut n) = ([0.0; 3], 1e-9);
    for (a, b, p) in [(0, 0, (1.0 - tx) * (1.0 - ty)), (1, 0, tx * (1.0 - ty)), (0, 1, (1.0 - tx) * ty), (1, 1, tx * ty)] {
        let xx = if ciclico { (i + a).rem_euclid(w as isize) } else { (i + a).clamp(0, w as isize - 1) } as usize;
        let c = (j + b).clamp(0, h as isize - 1) as usize * w + xx;
        if q[c] == SIN { continue }
        (0..3).for_each(|k| s[k] += p * t[c][k]);
        n += p;
    }
    s.map(|s| s / n)
}

/// Lo que no ha visto ninguna foto, con el color de alrededor difuminado.
fn rellena(rgb: &mut [u8], lleno: &[bool], w: usize, h: usize, ciclico: bool) {
    if lleno.iter().all(|&l| l) { return }
    // A un octavo: es un difuminado.
    let (w2, h2) = (w.div_ceil(8), h.div_ceil(8));
    let (mut v, mut c) = (vec![[0.0f32; 3]; w2 * h2], vec![0.0f32; w2 * h2]);
    for y in 0..h { for x in 0..w { if lleno[y * w + x] {
        let i = y / 8 * w2 + x / 8;
        (0..3).for_each(|k| v[i][k] += rgb[(y * w + x) * 3 + k] as f32);
        c[i] += 1.0;
    } } }
    for (v, c) in v.iter_mut().zip(&mut c) { if *c > 0.0 { v.iter_mut().for_each(|x| *x /= *c); *c = 1.0 } }
    completa(&mut v, &mut c, w2, h2, ciclico);
    rgb.par_chunks_mut(w * 3).enumerate().for_each(|(y, f)| {
        for x in 0..w {
            if lleno[y * w + x] { continue }
            let (a, b) = ((x as f32 + 0.5) / 8.0 - 0.5, (y as f32 + 0.5) / 8.0 - 0.5);
            let (i, j) = (a.floor() as isize, b.floor() as isize);
            let (tx, ty) = (a - i as f32, b - j as f32);
            let q = |i: isize, j: isize| v[j.clamp(0, h2 as isize - 1) as usize * w2 + if ciclico { i.rem_euclid(w2 as isize) } else { i.clamp(0, w2 as isize - 1) } as usize];
            let (p, r, s, t) = (q(i, j), q(i + 1, j), q(i, j + 1), q(i + 1, j + 1));
            for k in 0..3 { f[x * 3 + k] = ((p[k] * (1.0 - tx) + r[k] * tx) * (1.0 - ty) + (s[k] * (1.0 - tx) + t[k] * tx) * ty).round() as u8 }
        }
    });
}

// ───────────────────────────── Recorrido ─────────────────────────────

/// Puntos de parada a lo largo del camino: posiciones de cámara reales, separadas al menos `paso` metros en planta. Primero, donde se ha
/// mirado hacia más lados sin moverse: ahí la panorámica sale casi sin deformar.
pub fn paradas(camaras: &[(Vec3, Vec3)], paso: f32) -> Vec<usize> {
    let planta = |v: Vec3| Vec2::new(v.x, v.z);
    let lados = |i: usize| -> u32 {
        camaras.iter().filter(|c| c.0.distance(camaras[i].0) < 0.4)
            .map(|c| 1u32 << (((angulos(c.1).0 / (2.0 * PI) + 0.5) * 12.0) as u32).min(11)).fold(0, |a, b| a | b).count_ones()
    };
    let juntas = |i: usize| camaras.iter().filter(|c| c.0.distance(camaras[i].0) < 0.12).count() as u32;
    let mut orden: Vec<((u32, u32), usize)> = (0..camaras.len()).map(|i| ((lados(i), juntas(i)), i)).collect();
    // A igualdad de lados, donde más fotos se hicieron; y luego, en el orden del camino.
    orden.sort_by(|a, b| b.0.cmp(&a.0).then(a.1.cmp(&b.1)));
    let mut o: Vec<usize> = Vec::new();
    for (_, i) in orden {
        if o.iter().all(|&j| planta(camaras[i].0).distance(planta(camaras[j].0)) >= paso || (camaras[i].0.y - camaras[j].0.y).abs() > 1.2) { o.push(i) }
    }
    o.sort_unstable();
    o
}

/// Entre qué paradas se puede ir: las cercanas que se ven entre sí. Siempre queda unida la siguiente del camino.
fn enlaces(p: &[Vec3], prof: &[(usize, usize, &[f32])], paso: f32) -> Vec<Vec<usize>> {
    let ve = |a: usize, b: usize| {
        let d = p[b] - p[a];
        let (lon, _) = angulos(d);
        let (w, h, z) = prof[a];
        // A la altura de los ojos y algo por debajo: un marco de puerta no corta el paso, una pared sí.
        [0.0f32, -0.15].iter().any(|lat| lee_prof(z, w, h, (lon + PI) / (2.0 * PI), 0.5 - lat / PI, true) > d.length() * 0.9)
    };
    (0..p.len()).map(|a| {
        let mut v: Vec<(f32, usize)> = (0..p.len()).filter(|&b| b != a).filter_map(|b| {
            let d = (p[b] - p[a]).length();
            (b == a + 1 || a == b + 1 || (d < 2.2 * paso && ve(a, b) && ve(b, a))).then_some((d, b))
        }).collect();
        v.sort_by(|a, b| a.0.total_cmp(&b.0));
        // Una flecha por dirección: con dos casi alineadas, la más cercana.
        let mut o: Vec<usize> = Vec::new();
        for (_, b) in v {
            let rumbo = |b: usize| { let d = p[b] - p[a]; Vec2::new(d.x, d.z).normalize_or_zero() };
            if b == a + 1 || a == b + 1 || o.iter().all(|&c| rumbo(b).dot(rumbo(c)) < 0.85) { o.push(b) }
        }
        o
    }).collect()
}

pub fn escribe_jpeg(ruta: &Path, rgb: &[u8], w: usize, h: usize, calidad: u8, esfera: bool) -> Result<(), String> {
    use jpeg_encoder::{ColorType, Encoder, SamplingFactor};
    let mut b = Vec::new();
    let mut e = Encoder::new(&mut b, calidad);
    e.set_sampling_factor(SamplingFactor::F_2_2);
    if esfera {
        // Con estos datos, Google Fotos, Facebook y los visores 360 la reconocen como esfera.
        let x = format!("http://ns.adobe.com/xap/1.0/\0<x:xmpmeta xmlns:x=\"adobe:ns:meta/\"><rdf:RDF xmlns:rdf=\"http://www.w3.org/1999/02/22-rdf-syntax-ns#\"><rdf:Description rdf:about=\"\" xmlns:GPano=\"http://ns.google.com/photos/1.0/panorama/\" GPano:ProjectionType=\"equirectangular\" GPano:UsePanoramaViewer=\"True\" GPano:FullPanoWidthPixels=\"{w}\" GPano:FullPanoHeightPixels=\"{h}\" GPano:CroppedAreaImageWidthPixels=\"{w}\" GPano:CroppedAreaImageHeightPixels=\"{h}\" GPano:CroppedAreaLeftPixels=\"0\" GPano:CroppedAreaTopPixels=\"0\"/></rdf:RDF></x:xmpmeta>");
        e.add_app_segment(1, x.into_bytes()).map_err(|e| e.to_string())?;
    }
    e.encode(rgb, w as u16, h as u16, ColorType::Rgb).map_err(|e| e.to_string())?;
    std::fs::write(ruta, b).map_err(|e| format!("{}: {e}", ruta.display()))
}

/// u32 ancho, u32 alto y f32 en metros por filas.
fn escribe_prof(ruta: &Path, p: &Panorama) -> Result<(), String> {
    let mut b = Vec::with_capacity(8 + p.prof.len() * 4);
    b.extend((p.pw as u32).to_le_bytes());
    b.extend((p.ph as u32).to_le_bytes());
    p.prof.iter().for_each(|d| b.extend(d.to_le_bytes()));
    std::fs::write(ruta, b).map_err(|e| format!("{}: {e}", ruta.display()))
}

fn fotos_de(dataset: &Path) -> Result<Vec<Photo>, String> {
    let f: Vec<Photo> = crate::colmap::read_photos(dataset)?.into_iter().filter(|f| dataset.join("images").join(&f.name).is_file()).collect();
    if f.is_empty() { Err("no hay fotos".into()) } else { Ok(f) }
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Informe {
    pub paradas: usize,
    /// Parte de lo que se ve que sale de fotos, de media.
    pub visto: f32,
}

/// Escribe en `salida` una panorámica por parada (`pano_000.jpg` y `pano_000.prof`) y `recorrido.json`. `None` = cancelado.
pub fn recorrido(dataset: &Path, malla: &Mesh, salida: &Path, paso: f32, ancho: usize, sigue: &(dyn Fn(f32) -> bool + Sync)) -> Result<Option<Informe>, String> {
    let fotos = fotos_de(dataset)?;
    let camaras: Vec<Vec3> = fotos.iter().map(|f| f.cam_to_world.w_axis.truncate()).collect();
    if let Some(r) = con_giros(dataset, &fotos, &camaras, malla, salida, paso, ancho, sigue) { return r }
    // Un recorrido muy largo, con las paradas más separadas: cada una son unos megas y unos segundos.
    let mut paso = paso.max(0.3);
    let miran: Vec<(Vec3, Vec3)> = fotos.iter().zip(&camaras).map(|(f, c)| (*c, f.cam_to_world.z_axis.truncate())).collect();
    let mut donde = paradas(&miran, paso);
    while donde.len() > 60 { paso *= 1.25; donde = paradas(&miran, paso) }
    std::fs::create_dir_all(salida).map_err(|e| e.to_string())?;
    let a = Ajustes { ancho, lejos: 8.0, margen: 1, apura: true, por_foto: true, negro: false };
    let puntos: Vec<Punto> = donde.iter().map(|&i| Punto { centro: camaras[i], zona: Zona::ENTERA }).collect();
    let (mut visto, mut prof) = (Vec::new(), Vec::new());
    const LOTE: usize = 6;
    let lotes = puntos.len().div_ceil(LOTE);
    // Solo las fotos que pueden aportar: las hechas a menos de 8 m de alguna parada.
    let fotos: Vec<Photo> = fotos.iter().zip(&camaras).filter(|(_, c)| puntos.iter().any(|p| p.centro.distance(**c) < 8.0)).map(|(f, _)| f.clone()).collect();
    let lee = |i: usize| lee_jpeg(&dataset.join("images").join(&fotos[i].name));
    let Some(vistas) = prepara(&fotos, &lee, &|_| None, malla, &a, &|x| sigue(0.3 * x))? else { return Ok(None) };
    for (l, p) in puntos.chunks(LOTE).enumerate() {
        let cerca: Vec<usize> = (0..fotos.len()).filter(|&i| p.iter().any(|p| p.centro.distance(vistas[i].centro) < 8.0)).collect();
        let v: Vec<&Vista> = cerca.iter().map(|&i| &vistas[i]).collect();
        let Some(v) = pinta(p, &v, &|i| lee(cerca[i]), malla, &a, &|x| sigue(0.3 + 0.7 * (l as f32 + x) / lotes as f32))? else { return Ok(None) };
        for (i, v) in v.into_iter().enumerate() {
            let n = l * LOTE + i;
            escribe_jpeg(&salida.join(format!("pano_{n:03}.jpg")), &v.rgb, v.w, v.h, 88, true)?;
            escribe_prof(&salida.join(format!("pano_{n:03}.prof")), &v)?;
            visto.push(v.visto);
            prof.push((v.pw, v.ph, v.prof));
        }
    }
    let p: Vec<Vec3> = puntos.iter().map(|p| p.centro).collect();
    let e = enlaces(&p, &prof.iter().map(|(w, h, d)| (*w, *h, &d[..])).collect::<Vec<_>>(), paso);
    let rumbo: Vec<f32> = donde.iter().map(|&i| angulos(miran[i].1).0).collect();
    escribe_indice(salida, &p, &rumbo, &prof, &visto, &e)?;
    Ok(Some(Informe { paradas: p.len(), visto: visto.iter().sum::<f32>() / visto.len() as f32 }))
}

/// Recorrido con paradas en las que se ha girado: cada una se monta con [`crate::esfera`]. `None` = no se ha girado en ningún sitio.
#[allow(clippy::too_many_arguments)]
fn con_giros(dataset: &Path, fotos: &[Photo], camaras: &[Vec3], malla: &Mesh, salida: &Path, paso: f32, ancho: usize, sigue: &(dyn Fn(f32) -> bool + Sync)) -> Option<Result<Option<Informe>, String>> {
    const RADIO: f32 = 0.7;
    let miran: Vec<(Vec3, Vec3)> = fotos.iter().zip(camaras).map(|(f, c)| (*c, f.cam_to_world.z_axis.truncate())).collect();
    // Lados mirados desde alrededor de un sitio, de 12.
    let lados = |g: &[usize]| {
        let mut l = [false; 12];
        for &i in g {
            let d = miran[i].1;
            if d.y.abs() >= 0.8 { continue }
            // Con pocas fotos y mucho ángulo, cuenta lo que abarca cada una, no solo hacia dónde apunta.
            let (f, u) = (&fotos[i], angulos(d).0 / (2.0 * PI) + 0.5);
            let medio = 0.7 * (0.5 * (f.width.min(f.height)) as f32 / f.intrinsics.fx).atan() / (2.0 * PI);
            for k in -4..=4 { l[((u + medio * k as f32 / 4.0).rem_euclid(1.0) * 12.0) as usize % 12] = true }
        }
        l.iter().filter(|l| **l).count()
    };
    let sitios: Vec<Vec3> = paradas(&miran, paso.max(1.0)).into_iter().map(|i| camaras[i]).collect();
    let grupos: Vec<Vec<usize>> = (0..sitios.len()).map(|s| (0..fotos.len()).filter(|&i| {
        let d = camaras[i].distance(sitios[s]);
        d < RADIO && sitios.iter().all(|o| camaras[i].distance(*o) >= d)
    }).collect::<Vec<_>>()).filter(|g| lados(g) >= 9).collect();
    if grupos.is_empty() { return None }
    let hace = || -> Result<Option<Informe>, String> {
        std::fs::create_dir_all(salida).map_err(|e| e.to_string())?;
        let (mut p, mut visto, mut prof, mut rumbo) = (Vec::new(), Vec::new(), Vec::new(), Vec::new());
        for (n, g) in grupos.iter().enumerate() {
            // Con dos o tres vueltas sobran fotos: las repartidas en el tiempo cubren lo mismo.
            let salto = |ultra: bool| { let v: Vec<usize> = g.iter().copied().filter(|&i| fotos[i].name.starts_with('u') == ultra).collect(); let s = v.len().div_ceil(48).max(1); v.into_iter().step_by(s).collect::<Vec<_>>() };
            let suyas: Vec<Photo> = salto(false).into_iter().chain(salto(true)).map(|i| fotos[i].clone()).collect();
            let Some(h) = crate::esfera::parada(&suyas, &|i| lee_jpeg(&dataset.join("images").join(&suyas[i].name)), malla, ancho, &Default::default(), true, &|x| sigue((n as f32 + x) / grupos.len() as f32))? else { return Ok(None) };
            escribe_jpeg(&salida.join(format!("pano_{n:03}.jpg")), &h.p.rgb, h.p.w, h.p.h, 90, true)?;
            escribe_prof(&salida.join(format!("pano_{n:03}.prof")), &h.p)?;
            p.push(h.centro);
            visto.push(h.p.visto);
            prof.push((h.p.pw, h.p.ph, h.p.prof));
            rumbo.push(angulos(miran[g[0]].1).0);
        }
        let e = enlaces(&p, &prof.iter().map(|(w, h, d)| (*w, *h, &d[..])).collect::<Vec<_>>(), paso);
        escribe_indice(salida, &p, &rumbo, &prof, &visto, &e)?;
        Ok(Some(Informe { paradas: p.len(), visto: visto.iter().sum::<f32>() / visto.len() as f32 }))
    };
    Some(hace())
}

fn escribe_indice(salida: &Path, p: &[Vec3], rumbo: &[f32], prof: &[(usize, usize, Vec<f32>)], visto: &[f32], e: &[Vec<usize>]) -> Result<(), String> {
    let filas: Vec<String> = (0..p.len()).map(|i| {
        format!("{{\"archivo\":\"pano_{i:03}\",\"posicion\":[{},{},{}],\"rumbo\":{},\"suelo\":{},\"visto\":{},\"enlaces\":{:?}}}", p[i].x, p[i].y, p[i].z, rumbo[i], suelo(&prof[i]), visto[i], e[i])
    }).collect();
    std::fs::write(salida.join("recorrido.json"), format!("{{\"version\":1,\"paradas\":[{}]}}", filas.join(",\n"))).map_err(|e| e.to_string())
}

/// Altura de los ojos sobre el suelo: lo que hay en un cono hacia abajo.
fn suelo((w, h, d): &(usize, usize, Vec<f32>)) -> f32 {
    let mut v: Vec<f32> = (h * 3 / 4..*h).flat_map(|y| { let lat = FRAC_PI_2 - (y as f32 + 0.5) / *h as f32 * PI; (0..*w).step_by(8).map(move |x| -d[y * w + x] * lat.sin()) }).collect();
    v.sort_by(f32::total_cmp);
    v[v.len() / 2].clamp(0.5, 2.2)
}

// ───────────────────────────── Foto 3D ─────────────────────────────

/// Lo que necesita el visor de una foto 3D.
#[derive(Clone, Copy, Debug)]
pub struct Encuadre {
    /// Alrededor de qué se gira.
    pub sujeto: Vec3,
    /// Desde dónde se empieza a mirar.
    pub ojo: Vec3,
    /// Cuánto se puede girar respecto a `ojo` sin ver lo que no se escaneó: izquierda, derecha, abajo y arriba (radianes).
    pub giro: [f32; 4],
    /// Campo de visión vertical con el iPhone de pie (radianes).
    pub campo: f32,
}

/// Separa lo de delante del fondo y decide desde dónde se puede mirar.
pub fn encuadra(fotos: &[Photo], malla: &Mesh, mascara: &dyn Fn(usize, usize, usize) -> Option<Vec<bool>>) -> Result<(Encuadre, Mesh, Mesh), String> {
    let centros: Vec<Vec3> = fotos.iter().map(|f| f.cam_to_world.w_axis.truncate()).collect();
    let medio = centros.iter().sum::<Vec3>() / centros.len() as f32;
    // La foto de referencia: la más centrada.
    let r = (0..fotos.len()).min_by(|&a, &b| centros[a].distance(medio).total_cmp(&centros[b].distance(medio))).unwrap();
    let (f, a_camara) = (&fotos[r], fotos[r].cam_to_world.inverse());
    let (w, h) = (160usize, (160 * f.height as usize / f.width.max(1) as usize).max(1));
    let k = f.intrinsics.scaled(w as f32 / f.width as f32, h as f32 / f.height as f32);
    let z = profundidad(malla, &|p| a_camara.transform_point3(p), k, w, h);
    let m = mascara(r, w, h);
    let mut v: Vec<f32> = (0..w * h).filter(|&i| z[i].is_finite() && match &m {
        Some(m) => m[i],
        None => { let (x, y) = (i % w, i / w); x > w * 3 / 10 && x < w * 7 / 10 && y > h * 3 / 10 && y < h * 7 / 10 }
    }).map(|i| z[i]).collect();
    if v.len() < 40 { return Err("no se distingue qué hay dentro del marco: acércate y repite".into()) }
    v.sort_by(f32::total_cmp);
    let en = |q: f32| v[((v.len() - 1) as f32 * q) as usize];
    // Sin máscara, en el centro puede verse también el fondo: lo de delante es lo más cercano.
    let cerca = if m.is_some() { en(0.5) } else { en(0.25) };
    let corte = if m.is_some() { en(0.95).min(cerca + 0.8) + 0.2 } else { cerca + 0.5 };
    let sujeto = f.cam_to_world.transform_point3(Vec3::new(0.0, 0.0, cerca));
    let ojo = centros[r];
    // Lo que se ha rodeado, medido desde el sujeto. Los dos extremos de cada lado no cuentan: un tirón al empezar o al acabar.
    let (l0, b0) = angulos(ojo - sujeto);
    let mut lon: Vec<f32> = centros.iter().map(|&c| { let d = angulos(c - sujeto).0 - l0; (d + PI).rem_euclid(2.0 * PI) - PI }).collect();
    let mut lat: Vec<f32> = centros.iter().map(|&c| angulos(c - sujeto).1 - b0).collect();
    lon.sort_by(f32::total_cmp);
    lat.sort_by(f32::total_cmp);
    let q = |v: &[f32], q: f32| v[((v.len() - 1) as f32 * q).round() as usize];
    let (min, max) = (0.05, 0.9);
    let giro = [(-q(&lon, 0.04)).clamp(min, max), q(&lon, 0.96).clamp(min, max), (-q(&lat, 0.04)).clamp(min, 0.6), q(&lat, 0.96).clamp(min, 0.6)];
    // Con el iPhone de pie, el lado largo del sensor es la vertical.
    let alto = a_camara.transform_vector3(Vec3::Y);
    let (lado, foco) = if alto.x.abs() > alto.y.abs() { (f.width as f32, f.intrinsics.fx) } else { (f.height as f32, f.intrinsics.fy) };
    let campo = 2.0 * (0.5 * lado / foco).atan() * 0.86;
    let (mut delante, mut detras) = (Vec::new(), Vec::new());
    let hondo: Vec<bool> = malla.positions.iter().map(|&p| a_camara.transform_point3(Vec3::from(p)).z > corte).collect();
    // Lo que no encuadra ninguna foto (detrás de quien la hace, a los lados) no es parte de la foto.
    let camaras: Vec<(Mat4, &Photo)> = fotos.iter().map(|f| (f.cam_to_world.inverse(), f)).collect();
    let dentro: Vec<bool> = malla.positions.par_iter().map(|&p| camaras.iter().any(|(c, f)| {
        let q = c.transform_point3(Vec3::from(p));
        q.z > 0.1 && f.intrinsics.project(q).is_some_and(|(x, y)| x >= 0.0 && y >= 0.0 && x <= f.width as f32 && y <= f.height as f32)
    })).collect();
    for t in malla.indices.chunks_exact(3).filter(|t| t.iter().any(|&i| dentro[i as usize])) {
        // Un triángulo a caballo va a los dos: que no quede una rendija.
        if t.iter().any(|&i| !hondo[i as usize]) { delante.extend(t) }
        if t.iter().any(|&i| hondo[i as usize]) { detras.extend(t) }
    }
    Ok((Encuadre { sujeto, ojo, giro, campo }, con_indices(malla, &delante), con_indices(malla, &detras)))
}

/// La parte de una malla que usan esos triángulos.
fn con_indices(m: &Mesh, ix: &[u32]) -> Mesh {
    let mut de = vec![u32::MAX; m.positions.len()];
    let mut o = Mesh::default();
    for &i in ix {
        let i = i as usize;
        if de[i] == u32::MAX {
            de[i] = o.positions.len() as u32;
            o.positions.push(m.positions[i]);
            o.colors.push(m.colors.get(i).copied().unwrap_or([128; 3]));
        }
        o.indices.push(de[i]);
    }
    o.recompute_normals();
    o
}

/// Escribe el fondo (`mural.jpg` y `mural.prof`) y `foto3d.json`, y devuelve la malla de lo de delante. Usa `dataset/masks` si existe.
pub fn foto3d(dataset: &Path, malla: &Mesh, salida: &Path, ancho: usize, sigue: &(dyn Fn(f32) -> bool + Sync)) -> Result<Option<Mesh>, String> {
    let fotos = fotos_de(dataset)?;
    if fotos.len() < 3 { return Err("hacen falta más fotos: muévete un poco alrededor".into()) }
    let mascara = |i: usize| { let p = dataset.join("masks").join(Path::new(&fotos[i].name).with_extension("png")); p.is_file().then_some(p) };
    let (e, delante, detras) = encuadra(&fotos, malla, &|i, w, h| lee_mascara(&mascara(i)?, w, h, 0).filter(|m| m.iter().filter(|&&b| b).count() * 100 > w * h))?;
    let tapa = delante_y_fondo(&delante, &detras);
    // Con máscaras, delante va solo la figura; lo demás que hubiera cerca (suelo, muebles) pasa al fondo con su relieve.
    let siluetas = crate::figura::lee_siluetas(dataset, &dataset.join("masks")).unwrap_or_default();
    let (delante, detras) = match crate::figura::recorta(&{ let mut m = tapa.clone(); m.recompute_normals(); m }, &siluetas, &Default::default()) {
        Some(f) => { let d = sin_figura(&tapa, &f); (f, d) }
        None => (delante, detras),
    };
    std::fs::create_dir_all(salida).map_err(|e| e.to_string())?;
    // El trozo de esfera que encuadran las fotos, vistas desde el ojo.
    let (l0, _) = angulos(e.sujeto - e.ojo);
    let (mut lon, mut lat) = ((0.0f32, 0.0f32), (0.0f32, 0.0f32));
    for f in &fotos {
        for (x, y) in [(0.0, 0.0), (1.0, 0.0), (0.0, 1.0), (1.0, 1.0), (0.5, 0.0), (0.5, 1.0), (0.0, 0.5), (1.0, 0.5)] {
            let p = f.cam_to_world.transform_point3(f.intrinsics.unproject(x * f.width as f32, y * f.height as f32, 4.0));
            let (a, b) = angulos(p - e.ojo);
            let a = (a - l0 + PI).rem_euclid(2.0 * PI) - PI;
            lon = (lon.0.min(a), lon.1.max(a));
            lat = (lat.0.min(b), lat.1.max(b));
        }
    }
    let zona = Zona { lon: (l0 + lon.0.max(-1.5), l0 + lon.1.min(1.5)), lat: (lat.0.max(-1.4), lat.1.min(1.4)) };
    // Que el fondo nunca quede por delante de lo que va delante.
    let hondo = (e.sujeto - e.ojo).length();
    // Con máscaras se sabe qué es la figura: lo demás que haya delante (suelo, muebles) se pinta también en el mural, y si a la malla le
    // falta un trozo se ve la foto detrás. Sin ellas no se distingue, y pintarlo dejaría un doble de la figura.
    let con_mascara = (0..fotos.len()).filter(|&i| mascara(i).is_some()).count() * 3 > fotos.len() * 2;
    let a = Ajustes { ancho, lejos: (hondo * 3.0).clamp(4.0, 12.0), margen: 4, apura: con_mascara, por_foto: false, negro: false };
    let p = [Punto { centro: e.ojo, zona }];
    let lee = |i: usize| lee_jpeg(&dataset.join("images").join(&fotos[i].name));
    let Some(vistas) = prepara(&fotos, &lee, &mascara, &tapa, &a, &|x| sigue(0.35 * x))? else { return Ok(None) };
    let Some(mut v) = pinta(&p, &vistas.iter().collect::<Vec<_>>(), &lee, &detras, &a, &|x| sigue(0.35 + 0.65 * x))? else { return Ok(None) };
    let mut v = v.pop().unwrap();
    como_mural(&mut v.prof, v.pw, v.ph);
    escribe_jpeg(&salida.join("mural.jpg"), &v.rgb, v.w, v.h, 92, false)?;
    escribe_prof(&salida.join("mural.prof"), &v)?;
    let n = |v: Vec3| format!("[{},{},{}]", v.x, v.y, v.z);
    let j = format!("{{\"version\":1,\"sujeto\":{},\"ojo\":{},\"giro\":{:?},\"campo\":{},\"lon\":[{},{}],\"lat\":[{},{}],\"visto\":{}}}",
        n(e.sujeto), n(e.ojo), e.giro, e.campo, zona.lon.0, zona.lon.1, zona.lat.0, zona.lat.1, v.visto);
    std::fs::write(salida.join("foto3d.json"), j).map_err(|e| e.to_string())?;
    Ok(Some(delante))
}

/// Distancias de un mural: paredes y suelo conservan su relieve, pero lo suelto que hay delante queda pegado al fondo. Con su relieve de verdad,
/// el borde de cada mueble se estiraría como goma al mirar de lado. Desde el ojo no cambia nada: la dirección de cada punto es la misma.
fn como_mural(d: &mut Vec<f32>, w: usize, h: usize) {
    let r = w / 9;
    extremo(d, w, h, r, f32::max);
    extremo(d, w, h, r, f32::min);
    let mut v: Vec<f32> = d.iter().map(|d| 1.0 / d).collect();
    let g = w / 40;
    for _ in 0..3 {
        for vertical in [false, true] {
            let a = v.clone();
            v.par_iter_mut().enumerate().for_each(|(i, o)| {
                let (x, y) = (i % w, i / w);
                let (n, m) = if vertical { (y, h) } else { (x, w) };
                let (p, q) = (n.saturating_sub(g), (n + g + 1).min(m));
                *o = (p..q).map(|k| if vertical { a[k * w + x] } else { a[y * w + k] }).sum::<f32>() / (q - p) as f32;
            });
        }
    }
    d.iter_mut().zip(v).for_each(|(d, v)| *d = 1.0 / v);
}

/// La malla sin lo que queda a menos de 3 cm de la figura.
fn sin_figura(m: &Mesh, figura: &Mesh) -> Mesh {
    const L: f32 = 0.03;
    let celda = |p: [f32; 3]| p.map(|x| (x / L).floor() as i32);
    let mut hay: rustc_hash::FxHashSet<[i32; 3]> = Default::default();
    for &p in &figura.positions {
        let c = celda(p);
        for i in 0..27 { hay.insert([c[0] + i % 3 - 1, c[1] + i / 3 % 3 - 1, c[2] + i / 9 - 1]); }
    }
    let cerca: Vec<bool> = m.positions.iter().map(|&p| hay.contains(&celda(p))).collect();
    let ix: Vec<u32> = m.indices.chunks_exact(3).filter(|t| !t.iter().any(|&i| cerca[i as usize])).flatten().copied().collect();
    con_indices(m, &ix)
}

fn delante_y_fondo(a: &Mesh, b: &Mesh) -> Mesh {
    let mut m = a.clone();
    let n = m.positions.len() as u32;
    m.positions.extend(&b.positions);
    m.colors.extend(&b.colors);
    m.indices.extend(b.indices.iter().map(|i| i + n));
    m
}

// ───────────────────────────── API C (core/include/panorama.h) ─────────────────────────────

use crate::textura_ffi::EscTexturaProgreso;
use std::ffi::{CStr, c_char, c_void};

#[derive(Clone, Copy)]
struct Usuario(*mut c_void);
// La app promete que `progreso` se puede llamar desde cualquier hilo.
unsafe impl Send for Usuario {}
unsafe impl Sync for Usuario {}

unsafe fn avisa(m: &str, error: *mut c_char, cabe: usize) -> i32 {
    if !error.is_null() && cabe > 0 {
        let mut n = m.len().min(cabe - 1);
        while !m.is_char_boundary(n) { n -= 1 }
        unsafe { std::ptr::copy_nonoverlapping(m.as_ptr(), error.cast(), n); *error.add(n) = 0 }
    }
    -1
}

/// Lee los argumentos comunes y ejecuta `f`.
unsafe fn con<T>(dataset: *const c_char, malla: *const crate::ffi::EscMesh, salida: *const c_char, progreso: EscTexturaProgreso, usuario: *mut c_void, error: *mut c_char, cabe: usize,
                 f: impl FnOnce(&Path, &Mesh, &Path, &(dyn Fn(f32) -> bool + Sync)) -> Result<Option<T>, String>) -> Result<T, i32> {
    let falla = |m: &str| Err(unsafe { avisa(m, error, cabe) });
    if dataset.is_null() || malla.is_null() || salida.is_null() { return falla("faltan datos") }
    let (Ok(d), Ok(s)) = (unsafe { (CStr::from_ptr(dataset).to_str(), CStr::from_ptr(salida).to_str()) }) else { return falla("ruta no válida") };
    let Some(m) = (unsafe { crate::planos::leer(malla) }) else { return falla("la malla está vacía") };
    let us = Usuario(usuario);
    let sigue = move |x: f32| { let us = us; progreso.is_none_or(|f| unsafe { f(x, us.0) } != 0) };
    match std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| f(Path::new(d), &m, Path::new(s), &sigue))) {
        Ok(Ok(Some(t))) => Ok(t),
        Ok(Ok(None)) => Err(1),
        Ok(Err(e)) => falla(&e),
        Err(_) => falla("fallo interno"),
    }
}

#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct EscRecorridoInforme {
    pub paradas: u32,
    pub visto: f32,
}

/// # Safety
/// Como dice `panorama.h`.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_recorrido(dataset: *const c_char, malla: *const crate::ffi::EscMesh, salida: *const c_char, paso: f32, ancho: u32, progreso: EscTexturaProgreso, usuario: *mut c_void,
                                       informe: *mut EscRecorridoInforme, error: *mut c_char, cabe: usize) -> i32 {
    let (paso, ancho) = (if paso > 0.0 { paso } else { 1.0 }, if ancho == 0 { 4096 } else { (ancho as usize).clamp(512, 8192) & !1 });
    match unsafe { con(dataset, malla, salida, progreso, usuario, error, cabe, |d, m, s, p| recorrido(d, m, s, paso, ancho, p)) } {
        Ok(i) => { if let Some(o) = unsafe { informe.as_mut() } { *o = EscRecorridoInforme { paradas: i.paradas as u32, visto: i.visto } } 0 }
        Err(e) => e,
    }
}

/// # Safety
/// Como dice `panorama.h`.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_foto3d(dataset: *const c_char, malla: *const crate::ffi::EscMesh, salida: *const c_char, ancho: u32, progreso: EscTexturaProgreso, usuario: *mut c_void,
                                    delante: *mut *mut crate::ffi::EscMesh, error: *mut c_char, cabe: usize) -> i32 {
    if delante.is_null() { return unsafe { avisa("faltan datos", error, cabe) } }
    unsafe { *delante = std::ptr::null_mut() }
    let ancho = if ancho == 0 { 4096 } else { (ancho as usize).clamp(256, 8192) };
    match unsafe { con(dataset, malla, salida, progreso, usuario, error, cabe, |d, m, s, p| foto3d(d, m, s, ancho, p)) } {
        Ok(m) => { unsafe { *delante = crate::planos::entregar(&m) } 0 }
        Err(e) => e,
    }
}

#[cfg(test)]
mod pruebas {
    use super::*;

    /// Pasillo de 2 × 2,4 × 7 m con dibujo en todas las caras; con `poste`, una caja en medio.
    struct Escena { poste: Option<(Vec3, Vec3)> }
    const LO: Vec3 = Vec3::new(-1.0, 0.0, -6.0);
    const HI: Vec3 = Vec3::new(1.0, 2.4, 1.0);

    impl Escena {
        /// Distancia y color por un rayo desde dentro.
        fn mira(&self, o: Vec3, d: Vec3) -> (f32, [f32; 3]) {
            let inv = d.map(|x| if x.abs() < 1e-9 { 1e-9 } else { x }).recip();
            let mut t = ((LO - o) * inv).max((HI - o) * inv).min_element();
            let mut caja = false;
            if let Some((a, b)) = self.poste {
                let (p, q) = ((a - o) * inv, (b - o) * inv);
                let (e, s) = (p.min(q).max_element(), p.max(q).min_element());
                if e < s && e > 0.0 && e < t { t = e; caja = true }
            }
            let p = o + d * t;
            let s = |a: f32, f: f32| 0.5 + 0.5 * (a * f).sin();
            if caja { return (t, [230.0, 40.0 + 60.0 * s(p.y, 20.0), 40.0]) }
            (t, [40.0 + 150.0 * s(p.x + p.z, 4.0), 60.0 + 130.0 * s(p.y + 0.5 * p.z, 5.0), 50.0 + 140.0 * s(p.z - p.y, 3.0)])
        }

        fn malla(&self) -> Mesh {
            let mut m = Mesh::default();
            let mut caja = |a: Vec3, b: Vec3, n: usize| {
                for e in 0..3 { for lado in [a, b] {
                    let (u, v) = ((e + 1) % 3, (e + 2) % 3);
                    let base = m.positions.len() as u32;
                    for i in 0..=n { for j in 0..=n {
                        let mut p = lado;
                        p[u] = a[u] + (b[u] - a[u]) * i as f32 / n as f32;
                        p[v] = a[v] + (b[v] - a[v]) * j as f32 / n as f32;
                        m.positions.push(p.into());
                        m.colors.push([128; 3]);
                    } }
                    let f = n as u32 + 1;
                    for i in 0..n as u32 { for j in 0..n as u32 { let q = base + i * f + j; m.indices.extend([q, q + 1, q + f, q + 1, q + f + 1, q + f]) } }
                } }
            };
            caja(LO, HI, 40);
            if let Some((a, b)) = self.poste { caja(a, b, 4) }
            m
        }

        fn foto(&self, i: usize, ojo: Vec3, a: Vec3, luz: f32) -> (Photo, Imagen) {
            let (w, h) = (320usize, 240usize);
            let z = (a - ojo).normalize();
            let x = z.cross(Vec3::Y).normalize();
            let y = z.cross(x);
            let k = Intrinsics { fx: 240.0, fy: 240.0, cx: 160.0, cy: 120.0 };
            let c = Mat4::from_cols(x.extend(0.0), y.extend(0.0), z.extend(0.0), ojo.extend(1.0));
            let rgb = (0..w * h).flat_map(|p| {
                let d = c.transform_vector3(k.unproject((p % w) as f32 + 0.5, (p / w) as f32 + 0.5, 1.0)).normalize();
                self.mira(ojo, d).1.map(|v| (v * luz).min(255.0) as u8)
            }).collect();
            (Photo { name: format!("{i:05}.jpg"), width: w as u32, height: h as u32, intrinsics: k, cam_to_world: c }, Imagen { w, h, rgb })
        }
    }

    /// Error medio (niveles de 0 a 255) frente a lo que se vería de verdad.
    fn error(e: &Escena, c: Vec3, z: Zona, p: &Panorama) -> f32 {
        let (mut s, mut n) = (0.0, 0);
        for y in (0..p.h).step_by(3) { for x in (0..p.w).step_by(3) {
            let t = e.mira(c, z.direccion((x as f32 + 0.5) / p.w as f32, (y as f32 + 0.5) / p.h as f32)).1;
            s += (0..3).map(|k| (t[k] - p.rgb[(y * p.w + x) * 3 + k] as f32).abs()).sum::<f32>() / 3.0;
            n += 1;
        } }
        s / n as f32
    }

    /// Quien camina y mira en todas direcciones, con la exposición cambiando.
    fn camina(e: &Escena, vueltas: usize) -> Vec<(Photo, Imagen)> {
        (0..vueltas).map(|i| {
            let t = i as f32 / (vueltas - 1) as f32;
            let (a, b) = (i as f32 * 0.9, [0.0f32, 0.7, -0.7][i % 3]);
            let ojo = Vec3::new(0.1 * (t * 9.0).sin(), 1.5, 0.4 - 5.4 * t);
            e.foto(i, ojo, ojo + Vec3::new(b.cos() * a.sin(), b.sin(), -b.cos() * a.cos()), 0.9 + 0.1 * (i as f32 * 0.4).sin())
        }).collect()
    }

    fn hace(e: &Escena, f: &[(Photo, Imagen)], c: Vec3, z: Zona, ancho: usize) -> Panorama {
        let m = e.malla();
        let fotos: Vec<Photo> = f.iter().map(|f| f.0.clone()).collect();
        let a = Ajustes { ancho, lejos: 8.0, margen: 1, apura: true, por_foto: true, negro: false };
        let lee = |i: usize| Ok(f[i].1.clone());
        let v = prepara(&fotos, &lee, &|_| None, &m, &a, &|_| true).unwrap().unwrap();
        pinta(&[Punto { centro: c, zona: z }], &v.iter().collect::<Vec<_>>(), &lee, &m, &a, &|_| true).unwrap().unwrap().pop().unwrap()
    }

    #[test]
    fn direcciones_y_angulos_son_inversos() {
        for (u, v) in [(0.5, 0.5), (0.75, 0.5), (0.1, 0.2), (0.9, 0.85)] {
            let (lon, lat) = angulos(Zona::ENTERA.direccion(u, v));
            assert!((lon - (u - 0.5) * 2.0 * PI).abs() < 1e-4 && (lat - (0.5 - v) * PI).abs() < 1e-4);
        }
        // A la derecha de quien mira a −z está +x.
        assert!((Zona::ENTERA.direccion(0.75, 0.5) - Vec3::X).length() < 1e-5);
    }

    #[test]
    fn el_cubo_mide_las_distancias_en_todas_direcciones() {
        let e = Escena { poste: None };
        let (c, m) = (Vec3::new(0.3, 1.5, -2.0), e.malla());
        let q = Cubo::nuevo(&m, c, 256);
        for i in 0..500 {
            let d = Zona::ENTERA.direccion((i as f32 * 0.618).fract(), 0.02 + 0.96 * (i as f32 + 0.5) / 500.0);
            let (t, a) = (e.mira(c, d).0, q.mira(d));
            assert!((a - t).abs() < 0.05 + 0.04 * t, "{d}: {a} y era {t}");
        }
    }

    /// Desde un sitio donde no se hizo ninguna foto se ve casi lo que se vería de verdad.
    #[test]
    fn una_parada_se_completa_con_fotos_de_otros_sitios() {
        let e = Escena { poste: None };
        let f = camina(&e, 90);
        let c = Vec3::new(-0.2, 1.4, -2.55);
        let p = hace(&e, &f, c, Zona::ENTERA, 512);
        let r = error(&e, c, Zona::ENTERA, &p);
        assert!(p.visto > 0.93, "visto {}", p.visto);
        assert!(r < 14.0, "error {r}");
    }

    /// Lo que no ha visto nadie queda con un color parecido al de alrededor, nunca negro.
    #[test]
    fn mire_donde_mire_hay_algo() {
        let e = Escena { poste: None };
        let f = camina(&e, 90).into_iter().step_by(3).collect::<Vec<_>>(); // solo las horizontales
        let p = hace(&e, &f, Vec3::new(0.0, 1.5, -2.5), Zona::ENTERA, 384);
        assert!(p.visto < 0.97 && p.rgb.chunks_exact(3).all(|c| c.iter().map(|&c| c as u32).sum::<u32>() > 60), "visto {}", p.visto);
    }

    #[test]
    fn las_paradas_se_separan_y_se_enlazan() {
        let mut c: Vec<(Vec3, Vec3)> = (0..100).map(|i| (Vec3::new(0.0, 1.5, -0.05 * i as f32), Vec3::NEG_Z)).collect();
        assert_eq!(paradas(&c, 1.0).len(), 5);
        // Una vuelta completa a los 2,5 m: tiene que haber una parada justo ahí.
        c.extend((0..24).map(|i| (Vec3::new(0.0, 1.5, -2.5), Zona::ENTERA.direccion(i as f32 / 24.0, 0.5))));
        assert!(paradas(&c, 1.0).iter().any(|&i| (c[i].0.z + 2.5).abs() < 0.3));
        let p: Vec<Vec3> = (0..4).map(|i| Vec3::new(0.0, 1.5, -(i as f32))).collect();
        let libre = vec![50.0f32; 64 * 32];
        let v: Vec<(usize, usize, &[f32])> = p.iter().map(|_| (64, 32, &libre[..])).collect();
        let e = enlaces(&p, &v, 1.0);
        assert_eq!((e[0].clone(), e[3].clone()), (vec![1], vec![2]));
        assert!(e[1].contains(&0) && e[1].contains(&2));
        // Vuelta por el otro lado de una pared: cerca, pero sin verse.
        let q = [Vec3::new(0.0, 1.5, 0.0), Vec3::new(0.0, 1.5, -1.0), Vec3::new(1.0, 1.5, -1.0), Vec3::new(1.0, 1.5, 0.0)];
        let pared = vec![0.5f32; 64 * 32];
        let v: Vec<(usize, usize, &[f32])> = q.iter().map(|_| (64, 32, &pared[..])).collect();
        assert!(!enlaces(&q, &v, 1.0)[0].contains(&3));
    }

    /// La caja de delante no aparece en el mural, y lo que tapaba se ve gracias a las fotos de los lados.
    #[test]
    fn foto_3d_de_principio_a_fin() {
        let e = Escena { poste: Some((Vec3::new(-0.15, 0.0, -1.3), Vec3::new(0.15, 1.7, -1.1))) };
        let d = std::env::temp_dir().join(format!("escaner_foto3d_{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&d);
        for s in ["images", "sparse/0"] { std::fs::create_dir_all(d.join(s)).unwrap() }
        let (mut cams, mut ims) = (String::new(), String::new());
        for i in 0..15 {
            let a = -0.45 + 0.9 * i as f32 / 14.0;
            let ojo = Vec3::new(1.5 * a.sin(), 1.4 + 0.15 * (i as f32).sin(), -1.2 + 1.5 * a.cos());
            let (f, img) = e.foto(i, ojo, Vec3::new(0.0, 1.35, -1.2), 1.0);
            jpeg_encoder::Encoder::new_file(d.join("images").join(&f.name), 95).unwrap().encode(&img.rgb, 320, 240, jpeg_encoder::ColorType::Rgb).unwrap();
            let m = f.cam_to_world.inverse();
            let (q, t) = (glam::Quat::from_mat4(&m), m.w_axis);
            cams += &format!("{} PINHOLE 320 240 240 240 160 120\n", i + 1);
            ims += &format!("{} {} {} {} {} {} {} {} {} {}\n\n", i + 1, q.w, q.x, q.y, q.z, t.x, t.y, t.z, i + 1, f.name);
        }
        std::fs::write(d.join("sparse/0/cameras.txt"), cams).unwrap();
        std::fs::write(d.join("sparse/0/images.txt"), ims).unwrap();
        let delante = foto3d(&d, &e.malla(), &d.join("foto"), 512, &|_| true).unwrap().unwrap();
        let alto = delante.positions.iter().filter(|p| p[2] > -1.35 && p[2] < -1.05 && p[0].abs() < 0.2 && p[1] > 0.1 && p[1] < 1.75).count();
        assert!(alto > 50, "falta lo de delante: {alto}");
        assert!(!delante.positions.iter().any(|p| p[2] < -5.0), "la pared del fondo va en el mural");
        let j = std::fs::read_to_string(d.join("foto/foto3d.json")).unwrap();
        assert!(j.contains("\"giro\":[") && j.contains("\"visto\":"), "{j}");
        let m = lee_jpeg(&d.join("foto/mural.jpg")).unwrap();
        let rojos = m.rgb.chunks_exact(3).filter(|c| c[0] > 200 && c[2] < 60 && c[1] < 110).count();
        assert!(rojos * 200 < m.w * m.h, "la caja se cuela en el mural: {rojos} de {}", m.w * m.h);
        let _ = std::fs::remove_dir_all(d);
    }
}
