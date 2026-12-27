//! Fotogrametría densa a la resolución de las fotos: mide la profundidad de cada píxel comparando las fotos entre sí, de poca a mucha resolución,
//! y la contrasta con lo que miden las vecinas. No necesita LiDAR, solo las poses; una malla puede guiarla.
//!
//! Ideas de los artículos de PatchMatch estéreo (Bleyer 2011), Gipuma (Galliani 2015) y ACMH/ACMM (Xu y Tao 2019); código propio.

pub mod cantos;
pub mod gpu;
pub mod lisas;
pub mod poses;
mod relleno;
#[cfg(test)]
mod pruebas;

use crate::acabado::Vista;
use crate::camera::Intrinsics;
use crate::mesh::Mesh;
use bytemuck::{Pod, Zeroable};
use glam::{Mat3, Mat4, Vec2, Vec3};
use gpu::{Gpu, Par};
use rayon::prelude::*;
use std::path::Path;

/// Qué se cree al fundir: coste máximo, peso de un punto según cuántas vecinas lo confirman, peso que hace falta para que haya superficie, y coste desde el que
/// un punto cuenta como el menos confirmado (0 = no se mira).
#[derive(Clone, Copy, Debug)]
pub struct Fusion {
    pub coste_max: f32,
    pub pesos: [f32; 3],
    pub peso_min: f32,
    pub dudoso: f32,
}

impl Fusion {
    /// Creer más a las fotos. El coste ya sube cuando la vecina no ha medido ahí, y luego se exige otra vez que las vecinas coincidan: con 0,6 se tiraba
    /// mucho bien medido. Lo que entra de más pesa poco: llena huecos sin mover lo que ya estaba bien. Medidas, en docs/coordinacion/densa.md.
    pub const OBJETO: Self = Self { coste_max: 0.8, pesos: [0.2, 0.75, 1.0], peso_min: 0.2, dudoso: 0.6 };
}

#[derive(Clone, Debug)]
pub struct Ajustes {
    /// Lado mayor de las fotos en la última escala.
    pub lado: usize,
    /// Y en la primera, como mínimo.
    pub menor: usize,
    pub vecinas: usize,
    pub mejores: usize,
    /// Elegir las vecinas con las distancias de la guía mientras no se sepan otras.
    pub vecinas_guia: bool,
    /// Y no contar como visto lo que la guía tapa.
    pub tapadas: bool,
    /// Vueltas en la primera escala y en cada una de las siguientes.
    pub vueltas: (u32, u32),
    /// Rondas con consistencia geométrica en la primera escala.
    pub geometricas: usize,
    pub peso_geo: f32,
    /// Píxeles de desacuerdo que se cuentan a una vecina que ahí no ha medido nada (3 = el mayor posible).
    pub falta: f32,
    /// Premio, donde falta dibujo, a seguir el plano de los píxeles de al lado (0 = no).
    pub seguir: f32,
    /// Corregir las poses con las propias fotos después de cada escala, menos la última.
    pub ajusta_poses: bool,
    /// Volver a medir con las poses ya corregidas: 1, las escalas anteriores a la última; 2, también la última (casi el doble de tiempo).
    pub repite: u8,
    /// Y con ellas la focal, un solo factor para todas. En objetos reales la de los datos fallaba más de un 1 %, y el tamaño de la malla con ella.
    pub ajusta_focal: bool,
    pub peso_previo: f32,
    /// Cuánto atan los planos propuestos para lo liso (0 = no se proponen).
    pub peso_liso: f32,
    /// Cuánto manda la guía donde no hay dibujo, en todas las escalas (0 = solo por dónde empezar, como antes). Lo que ponga ella sigue siendo de la guía.
    pub previo: f32,
    /// Hasta cuántas veces el ruido de la foto se considera que no hay dibujo.
    pub textura: f32,
    /// Encajar la guía en lo que mide cada foto (escala y desplazamiento) antes de creerla.
    pub encaja_guia: bool,
    /// Elegir las vecinas de cada píxel mirando todas las hipótesis a la vez, en vez de las mejores de cada una.
    pub juntas: bool,
    /// En lo liso, traer planos de más lejos, hasta un borde.
    pub largo: bool,
    /// Entre qué distancias se busca (m).
    pub cerca: f32,
    pub lejos: f32,
    /// Coste máximo para creer un plano.
    pub coste_max: f32,
    /// Vecinas que deben medir lo mismo; error relativo de profundidad y desvío de ida y vuelta (píxeles).
    pub acuerdo: usize,
    pub margen: f32,
    pub desvio: f32,
    /// Solo interesa lo de dentro (m, en el mundo). Lo demás apenas se busca.
    pub caja: Option<(Vec3, Vec3)>,
    /// De la malla: vóxel (m), peso de lo que confirman 2, 3 y 4 o más vecinas, y el mínimo para que haya superficie.
    pub voxel: f32,
    /// Hasta dónde influye cada medida por delante y por detrás (m); nunca menos de 4 vóxeles. Lo más pequeño que esto se redondea.
    pub banda: f32,
    pub pesos: [f32; 3],
    /// Poner la guía donde las fotos no miden.
    pub rellena: bool,
    /// Superficie que han de medir las fotos, frente a la de la guía, para rehacer la malla con ellas. Con menos (una habitación), la guía se conserva y solo se mueve.
    pub mandan: f32,
    pub peso_min: f32,
    /// Con qué fundir si así las fotos mandan, o si no hay guía. Si no mandan (una habitación), se funde con `coste_max`, `pesos` y `peso_min`.
    pub si_mandan: Option<Fusion>,
    /// Con más coste que esto, un punto cuenta como el menos confirmado (0 = no se mira).
    pub dudoso: f32,
    /// No rellenar con la guía justo delante o detrás de lo que las fotos ya han medido, hasta esta distancia (m; 0 = rellenar igual). Sin esto, con 20 fotos,
    /// salía una segunda piel en parte del objeto. Solo cuenta cuando mandan las fotos.
    pub una_piel: f32,
    /// Llevar la guía al volumen por distancia a su superficie, y no fundiéndola otra vez foto a foto.
    pub por_distancia: bool,
    /// Fiarse de las fotos para doblar la guía solo donde lo de alrededor está bien medido, aunque en el conjunto manden ellas.
    pub por_zonas: bool,
    /// Y respetar los escalones de verdad: la guía se queda si las fotos la confirman a esta distancia (m; 0 = no se mira).
    pub escalones: f32,
    /// Al terminar, tapar los huecos de hasta este tamaño (m) por los que ninguna foto ve algo detrás (`huecos.rs`). 0 = no. Apagado hasta medirlo.
    pub huecos: f32,
}

impl Default for Ajustes {
    fn default() -> Self {
        Self { lado: 2016, menor: 480, vecinas: 10, mejores: 3, vecinas_guia: false, tapadas: false, vueltas: (6, 3), geometricas: 2, peso_geo: 0.15, falta: 3.0, seguir: 0.0, ajusta_poses: true, repite: 0, ajusta_focal: false, peso_previo: 0.05, peso_liso: 0.3, previo: 0.0, textura: 2.0, encaja_guia: true, juntas: false, largo: false, cerca: 0.15, lejos: 6.0, coste_max: 0.6, acuerdo: 3, margen: 0.005, desvio: 1.5, caja: None, voxel: 0.001, banda: 0.006, pesos: [0.1, 0.5, 1.0], rellena: true, mandan: 0.6, peso_min: 1.0, si_mandan: Some(Fusion::OBJETO), dudoso: 0.0, una_piel: 0.012, por_distancia: false, por_zonas: false, escalones: 0.0, huecos: 0.0 }
    }
}

/// Una cámara vista desde la de referencia, como la lee la GPU: filas de [R|t], focales y centro.
#[repr(C)]
#[derive(Clone, Copy, Pod, Zeroable)]
pub struct Relativa {
    pub f: [[f32; 4]; 3],
    pub k: [f32; 4],
    pub capa: u32,
    pub ruido: f32,
    pub nada: [u32; 2],
}

/// Profundidad estimada por otro (una red multivista, el LiDAR), con el encuadre de su foto y a la resolución que sea. 0 = nada.
/// Acota la búsqueda y manda donde las fotos no dicen nada, siempre que las guías de las vecinas digan lo mismo.
pub struct Guia {
    pub w: usize,
    pub h: usize,
    pub z: Vec<f32>,
}

impl Guia {
    /// Con la normal de cada píxel, a otra resolución.
    fn a(&self, w: usize, h: usize, k: &Intrinsics) -> Vec<(f32, Vec3)> {
        // Entre píxeles se interpola solo si no hay un salto.
        let z: Vec<f32> = (0..w * h).into_par_iter().map(|i| {
            let p = Vec2::new(((i % w) as f32 + 0.5) * self.w as f32 / w as f32 - 0.5, ((i / w) as f32 + 0.5) * self.h as f32 / h as f32 - 0.5);
            let q = p.max(Vec2::ZERO).min(Vec2::new(self.w as f32 - 1.0, self.h as f32 - 1.0));
            let (x, y) = (q.x as usize, q.y as usize);
            let g = |a: usize, b: usize| self.z[(y + b).min(self.h - 1) * self.w + (x + a).min(self.w - 1)];
            let v = [g(0, 0), g(1, 0), g(0, 1), g(1, 1)];
            let (lo, hi) = v.iter().fold((f32::MAX, 0f32), |m, v| (m.0.min(*v), m.1.max(*v)));
            if lo > 0.0 && hi < 1.02 * lo {
                let f = q - Vec2::new(x as f32, y as f32);
                (v[0] * (1.0 - f.x) + v[1] * f.x) * (1.0 - f.y) + (v[2] * (1.0 - f.x) + v[3] * f.x) * f.y
            } else {
                g((q.x.fract() > 0.5) as usize, (q.y.fract() > 0.5) as usize)
            }
        }).collect();
        let s = (w / 500).max(1) + 1;
        (0..w * h).into_par_iter().map(|i| {
            let (x, y) = (i % w, i / w);
            let p = |x: usize, y: usize| rayo(k, Vec2::new(x as f32 + 0.5, y as f32 + 0.5)) * z[y * w + x];
            if z[i] <= 0.0 { return (0.0, Vec3::NEG_Z) }
            let r = rayo(k, Vec2::new(x as f32 + 0.5, y as f32 + 0.5)).normalize();
            let n = (p((x + s).min(w - 1), y) - p(x.saturating_sub(s), y)).cross(p(x, (y + s).min(h - 1)) - p(x, y.saturating_sub(s))).normalize_or(-r);
            let n = if n.dot(r) > 0.0 { -n } else { n };
            (z[i], if n.dot(r) < -0.15 { n } else { -r })
        }).collect()
    }
}

/// Guías de un dataset: `profundidad/NNNNN.bin` por número de foto (ancho y alto u32, y f32 en metros). Vacío si no hay.
pub fn lee_guias(dataset: &Path, fotos: usize) -> Result<Vec<Guia>, String> {
    let dir = dataset.join("profundidad");
    if !dir.is_dir() {
        return Ok(vec![]);
    }
    (0..fotos).map(|i| {
        let r = dir.join(format!("{i:05}.bin"));
        let b = std::fs::read(&r).map_err(|e| format!("{}: {e}", r.display()))?;
        let u = |i: usize| b.get(4 * i..4 * i + 4).map_or(0, |b| u32::from_le_bytes([b[0], b[1], b[2], b[3]]) as usize);
        let (w, h) = (u(0), u(1));
        if w < 16 || h < 16 || b.len() != 8 + 4 * w * h { return Err(format!("{}: tamaño raro", r.display())) }
        Ok(Guia { w, h, z: b[8..].chunks_exact(4).map(|b| f32::from_le_bytes([b[0], b[1], b[2], b[3]])).map(|z| if z.is_finite() { z.max(0.0) } else { 0.0 }).collect() })
    }).collect()
}

/// Plano de cada píxel de una foto, en 5 bytes: con 60 fotos de 3 MP son unos 900 MB.
#[derive(Clone, Default)]
pub struct Mapa {
    pub w: usize,
    pub h: usize,
    /// Uniforme en 1/z entre `cerca` y `lejos`, como en la GPU; 0 = no se sabe.
    z: Vec<u16>,
    /// Normal en octaedro.
    n: Vec<[i8; 2]>,
    /// Coste en doscientasavas partes (1 = no se parecen en nada), o DE_LISA, DE_GUIA, NADA.
    c: Vec<u8>,
    rango: (f32, f32),
}

/// Lo ha puesto el plano de una zona lisa, o la guía; no lo dicen las fotos.
const DE_LISA: u8 = 201;
const DE_GUIA: u8 = 202;
const NADA: u8 = 255;

impl Mapa {
    fn nuevo(w: usize, h: usize, a: &Ajustes) -> Self {
        let n = w * h;
        Self { w, h, rango: (a.cerca, a.lejos), z: Vec::with_capacity(n), n: Vec::with_capacity(n), c: Vec::with_capacity(n) }
    }
    /// Añade los píxeles siguientes.
    fn sigue(&mut self, planos: &[[f32; 4]], costes: &[f32]) {
        let r = self.rango;
        self.z.par_extend(planos.par_iter().map(|p| a16(p[3], r)));
        self.n.par_extend(planos.par_iter().map(|p| a_octaedro(Vec3::new(p[0], p[1], p[2]))));
        self.c.par_extend(costes.par_iter().map(|c| if *c == 3.0 { DE_GUIA } else if *c < 9.0 { (c.min(1.0) * 200.0).round() as u8 } else { NADA }));
    }
    #[cfg(test)]
    fn entero(w: usize, h: usize, planos: &[[f32; 4]], costes: &[f32], a: &Ajustes) -> Self {
        let mut m = Self::nuevo(w, h, a);
        m.sigue(planos, costes);
        m
    }
    fn vacio(w: usize, h: usize, a: &Ajustes) -> Self {
        Self { w, h, z: vec![0; w * h], n: vec![[0; 2]; w * h], c: vec![NADA; w * h], rango: (a.cerca, a.lejos) }
    }
    #[inline]
    pub fn z(&self, p: usize) -> f32 {
        let (c, l) = self.rango;
        if self.z[p] == 0 { 0.0 } else { 1.0 / (1.0 / l + (self.z[p] - 1) as f32 / 65534.0 * (1.0 / c - 1.0 / l)) }
    }
    #[inline]
    pub fn n(&self, p: usize) -> Vec3 {
        let (x, y) = (self.n[p][0] as f32 / 127.0, self.n[p][1] as f32 / 127.0);
        let z = 1.0 - x.abs() - y.abs();
        let t = (-z).max(0.0);
        // El eje del octaedro mira a la cámara: ahí es más fino.
        Vec3::new(x - t.copysign(x), y - t.copysign(y), -z).normalize()
    }
    #[inline]
    pub fn c(&self, p: usize) -> f32 {
        match self.c[p] { DE_LISA | DE_GUIA => 0.0, NADA => 9.0, c => c as f32 / 200.0 }
    }
}

/// Para guardarlos y repetir solo la fusión (examples/densa.rs).
impl Mapa {
    /// De quién es la medida de un píxel: 0 nadie, 1 las fotos, 2 el plano de una zona lisa, 3 la guía.
    pub fn de(&self, p: usize) -> u8 {
        match self.c[p] { DE_LISA => 2, DE_GUIA => 3, NADA => 0, _ => 1 }
    }
    pub fn escribe(&self) -> Vec<u8> {
        let mut b = bytemuck::cast_slice(&[self.w as f32, self.h as f32, self.rango.0, self.rango.1]).to_vec();
        b.extend_from_slice(bytemuck::cast_slice(&self.z));
        b.extend_from_slice(bytemuck::cast_slice(&self.n));
        b.extend_from_slice(&self.c);
        b
    }
    pub fn lee(b: &[u8]) -> Self {
        let f: Vec<f32> = bytemuck::pod_collect_to_vec(&b[..16]);
        let (w, h) = (f[0] as usize, f[1] as usize);
        let (n, b) = (w * h, &b[16..]);
        Self { w, h, z: bytemuck::pod_collect_to_vec(&b[..2 * n]), n: bytemuck::pod_collect_to_vec(&b[2 * n..4 * n]), c: b[4 * n..].to_vec(), rango: (f[2], f[3]) }
    }
}

fn a_octaedro(n: Vec3) -> [i8; 2] {
    let n = Vec3::new(n.x, n.y, -n.z);
    let v = n / (n.x.abs() + n.y.abs() + n.z.abs()).max(1e-6);
    let (x, y) = if v.z >= 0.0 { (v.x, v.y) } else { ((1.0 - v.y.abs()).copysign(v.x), (1.0 - v.x.abs()).copysign(v.y)) };
    [(x * 127.0).round() as i8, (y * 127.0).round() as i8]
}

struct Escala {
    w: usize,
    h: usize,
    gris: Vec<Vec<u8>>,
    ruido: Vec<f32>,
    k: Vec<Intrinsics>,
}

/// Fotos de un dataset (`images/`, `sparse/0/`) en gris, reducidas hasta `lado`.
pub fn lee_fotos(dataset: &Path, lado: usize) -> Result<Vec<Vista>, String> {
    crate::acabado::lee_vistas_a(dataset, lado)
}

fn mitad(g: &[u8], w: usize, h: usize) -> Vec<u8> {
    let (a, b) = (w / 2, h / 2);
    (0..a * b).map(|i| {
        let (x, y) = (2 * (i % a), 2 * (i / a));
        ((g[y * w + x] as u32 + g[y * w + x + 1] as u32 + g[(y + 1) * w + x] as u32 + g[(y + 1) * w + x + 1] as u32 + 2) / 4) as u8
    }).collect()
}

/// Escalas de menor a mayor; la menor tiene al menos `menor` píxeles de lado.
fn escalas(fotos: &[Vista], menor: usize) -> Vec<Escala> {
    let de = |gris: Vec<Vec<u8>>, w, h, k| Escala { ruido: gris.par_iter().map(|g| crate::acabado::ruido(g, w, h) / 255.0).collect(), w, h, gris, k };
    let mut e = vec![de(fotos.iter().map(|f| f.gris.clone()).collect(), fotos[0].w, fotos[0].h, fotos.iter().map(|f| f.k).collect())];
    while e[e.len() - 1].w.max(e[e.len() - 1].h) >= 2 * menor {
        let u = &e[e.len() - 1];
        let (w, h) = (u.w, u.h);
        let g = u.gris.par_iter().map(|g| mitad(g, w, h)).collect();
        let k = u.k.iter().map(|k| k.scaled(0.5, 0.5)).collect();
        e.push(de(g, w / 2, h / 2, k));
    }
    e.reverse();
    e
}

struct Camara {
    r: Mat3,
    t: Vec3,
    ojo: Vec3,
}

impl Camara {
    fn nueva(m: Mat4) -> Self {
        let i = m.inverse();
        Self { r: Mat3::from_mat4(i), t: i.w_axis.truncate(), ojo: m.w_axis.truncate() }
    }
}

#[inline]
fn rayo(k: &Intrinsics, q: Vec2) -> Vec3 {
    Vec3::new((q.x - k.cx) / k.fx, (q.y - k.cy) / k.fy, 1.0)
}

#[inline]
fn pon(k: &Intrinsics, c: Vec3) -> Vec2 {
    Vec2::new(k.fx * c.x / c.z + k.cx, k.fy * c.y / c.z + k.cy)
}

/// Fotos con las que comparar cada una: las que miran a lo mismo con un ángulo útil, repartidas alrededor. `z`: lo que se sabe ya; donde no llega, `malla`.
fn vecinas(cams: &[Camara], e: &Escala, z: Option<&[Mapa]>, malla: Option<&Mesh>, a: &Ajustes) -> Vec<Vec<usize>> {
    // Sin profundidades: el punto que más cerca queda de todos los ejes, y distancias alrededor.
    let (mut h, mut b) = (Mat3::ZERO, Vec3::ZERO);
    for c in cams {
        let d = c.r.row(2);
        let m = Mat3::IDENTITY - Mat3::from_cols(d * d.x, d * d.y, d * d.z);
        h += m;
        b += m * c.ojo;
    }
    let centro = if h.determinant() > 1e-3 * (cams.len() as f32).powi(3) { Some(h.inverse() * b) } else { None };
    // Lo que ve cada cámara de la guía, en pequeño: para no comparar con una foto que tiene el sitio tapado.
    const V: (usize, usize) = (80, 60);
    let ven: Vec<Vec<(f32, Vec3)>> = malla.filter(|_| a.tapadas).map_or(vec![], |m| (0..cams.len()).into_par_iter().map(|j| ve_malla(m, &cams[j], &e.k[j].scaled(V.0 as f32 / e.w as f32, V.1 as f32 / e.h as f32), V.0, V.1)).collect());
    (0..cams.len()).into_par_iter().map(|i| {
        let c = &cams[i];
        let rt = c.r.transpose();
        let mut pts = vec![];
        // Una foto que aún no ha medido nada, o una habitación al empezar: sin esto se quedaba sin vecinas para siempre.
        let g = malla.map(|m| ve_malla(m, c, &e.k[i].scaled(15.0 / e.w as f32, 15.0 / e.h as f32), 15, 15));
        for q in 0..225 {
            let p = q;
            let q = Vec2::new((q % 15) as f32 + 0.5, (q / 15) as f32 + 0.5) / 15.0 * Vec2::new(e.w as f32, e.h as f32);
            match z {
                Some(z) if !z.is_empty() => {
                    let m = &z[i];
                    let v = m.z((q.y * m.h as f32 / e.h as f32) as usize * m.w + (q.x * m.w as f32 / e.w as f32) as usize);
                    let v = if v > 0.0 { v } else { g.as_ref().map_or(0.0, |g| g[p].0) };
                    if v > 0.0 { pts.push(rt * (rayo(&e.k[i], q) * v - c.t)) }
                }
                _ if g.as_ref().is_some_and(|g| g.iter().filter(|g| g.0 > 0.0).count() > 45) => {
                    let v = g.as_ref().unwrap()[p].0;
                    if v > 0.0 { pts.push(rt * (rayo(&e.k[i], q) * v - c.t)) }
                }
                _ => {
                    let z0 = centro.map(|p| (c.r * p + c.t).z).filter(|z| *z > a.cerca && *z < a.lejos);
                    let d = z0.map_or([0.4, 1.0, 2.5], |z| [0.8 * z, z, 1.25 * z]);
                    pts.extend(d.map(|v| rt * (rayo(&e.k[i], q) * v - c.t)));
                }
            }
        }
        let mut cand: Vec<(f32, usize, Vec3)> = (0..cams.len()).filter(|j| *j != i).filter_map(|j| {
            let o = &cams[j];
            let (mut nota, mut dir) = (0.0, Vec3::ZERO);
            for p in &pts {
                let x = o.r * *p + o.t;
                if x.z < 0.05 { continue }
                let q = pon(&e.k[j], x);
                if q.x < 8.0 || q.y < 8.0 || q.x > e.w as f32 - 8.0 || q.y > e.h as f32 - 8.0 { continue }
                if let Some(v) = ven.get(j) {
                    let d = v[(q.y * V.1 as f32 / e.h as f32) as usize * V.0 + (q.x * V.0 as f32 / e.w as f32) as usize].0;
                    if d > 0.0 && x.z > 1.06 * d + 0.03 { continue }
                }
                let (da, db) = ((c.ojo - *p).normalize(), (o.ojo - *p).normalize());
                let g = da.dot(db).clamp(-1.0, 1.0).acos().to_degrees();
                let ang = if g < 10.0 { (g / 10.0).powi(2) } else { (-((g - 10.0) / 18.0).powi(2)).exp() };
                let s = (o.ojo - *p).length() / (c.ojo - *p).length();
                nota += ang * s.min(1.0 / s);
                dir += db;
            }
            let n = nota / pts.len().max(1) as f32;
            (n > 0.03).then(|| (n, j, dir.normalize()))
        }).collect();
        let mut out: Vec<(usize, Vec3)> = vec![];
        while out.len() < a.vecinas && !cand.is_empty() {
            let nota = |c: &(f32, usize, Vec3)| c.0 * (out.iter().map(|o| o.1.dot(c.2).clamp(-1.0, 1.0).acos().to_degrees()).fold(90.0, f32::min) / 8.0).min(1.0);
            let k = (0..cand.len()).max_by(|x, y| nota(&cand[*x]).total_cmp(&nota(&cand[*y]))).unwrap();
            if nota(&cand[k]) < 0.01 { break }
            let c = cand.swap_remove(k);
            out.push((c.1, c.2));
        }
        out.into_iter().map(|o| o.0).collect()
    }).collect()
}

/// Profundidad en 16 bits, uniforme en 1/z.
fn a16(z: f32, (cerca, lejos): (f32, f32)) -> u16 {
    if z <= 0.0 { 0 } else { 1 + (((1.0 / z - 1.0 / lejos) / (1.0 / cerca - 1.0 / lejos)).clamp(0.0, 1.0) * 65534.0).round() as u16 }
}

/// Lo que la GPU necesita para medir una foto.
struct Trabajo {
    rel: Vec<Relativa>,
    previo: Option<Vec<[f32; 4]>>,
    guia: Option<Vec<[f32; 4]>>,
    par: Par,
}

/// Profundidad de cada foto de `cuales` (todas si está vacío; las demás solo se calculan a las escalas anteriores).
/// `guia`: una malla (la del LiDAR) por donde empezar; ata poco. `por_foto`: una guía para cada foto, o vacío. `sigue(avance)` puede cancelar.
pub fn profundidades(gpu: &Gpu, fotos: &mut [Vista], guia: Option<&Mesh>, por_foto: &[Guia], cuales: &[usize], a: &Ajustes, sigue: &dyn Fn(f32) -> bool) -> Option<(Vec<Mapa>, Vec<Vec<usize>>)> {
    let mut cams: Vec<Camara> = fotos.iter().map(|f| Camara::nueva(f.cam_a_mundo)).collect();
    let mut es = escalas(fotos, a.menor);
    let mut mapas: Vec<Mapa> = vec![];
    let para_vecinas = guia.filter(|_| a.vecinas_guia);
    let mut vec = vecinas(&cams, &es[0], None, para_vecinas, a);
    let coste = |e: &Escala| (e.w * e.h) as f32;
    let total: f32 = es.iter().enumerate().map(|(i, e)| coste(e) * if i == 0 { 1.0 + a.geometricas as f32 } else { 1.0 }).sum::<f32>() * fotos.len() as f32;
    let mut hecho = 0.0;
    // Fotos (en gris) y ruido de la escala de `mapas`.
    let mut antes = 0;
    // Cada escala y, si se pide, otra vez con las poses corregidas.
    let mut pasos: Vec<(usize, bool)> = vec![];
    for ne in 0..es.len() {
        pasos.push((ne, false));
        if a.ajusta_poses && es.len() > 1 && (a.repite > 1 || a.repite == 1 && ne + 1 < es.len()) { pasos.push((ne, true)) }
    }
    let total = total + pasos.iter().filter(|p| p.1).map(|p| coste(&es[p.0])).sum::<f32>() * fotos.len() as f32;
    for (ne, otra) in pasos {
        let e = &es[ne];
        for ronda in if otra { 9..10 } else if ne == 0 { 0..1 + a.geometricas } else { 0..1 } {
            let vec_antes = vec.clone();
            if !mapas.is_empty() {
                vec = vecinas(&cams, e, Some(&mapas), para_vecinas, a);
            }
            let z16: Vec<Vec<u16>> = mapas.par_iter().map(|m| m.z.iter().zip(&m.c).map(|(z, c)| if *c < 160 || *c == DE_LISA || (*c == DE_GUIA && a.previo <= 0.0) { *z } else { 0 }).collect()).collect();
            let gris: Vec<&[u8]> = e.gris.iter().map(|g| &g[..]).collect();
            let capas = gpu.capas(e.w, e.h, &gris, mapas.first().map(|m| (m.w, m.h, &z16[..])));
            let ultima = ne + 1 == es.len();
            let mut nuevos = vec![Mapa::default(); fotos.len()];
            let (fijas, viejos): (&[Vista], &[Mapa]) = (fotos, &mapas);
            // Lo de la CPU de una foto: con quién se compara y por dónde se empieza.
            let prepara = |i: usize| -> Option<Trabajo> {
                if (ultima && !cuales.is_empty() && !cuales.contains(&i)) || vec[i].len() < 2 {
                    return None;
                }
                let mut rel: Vec<Relativa> = vec[i].iter().map(|j| relativa(&cams, e, i, *j)).collect();
                rel.push(relativa(&cams, e, i, i));
                let k = e.k[i];
                let mut fia = Fia::default();
                let mut de_guia = None;
                let previo: Option<Vec<[f32; 4]>> = match viejos.get(i) {
                    Some(m) => {
                        let si = a.caja.map(|c| if ne > 0 { dentro(m, &fijas[i], c) } else { cruza(m.w, m.h, &fijas[i].k.scaled(m.w as f32 / fijas[i].w as f32, m.h as f32 / fijas[i].h as f32), &fijas[i], c) });
                        let (pr, q) = propone(fijas, viejos, &vec_antes, i, &es[antes].gris[i], es[antes].ruido[i], guia, por_foto.get(i), a);
                        fia = q;
                        if fia.peso > 0.0 { de_guia = Some(pr.iter().map(|(z, n, de)| [n.x, n.y, n.z, if *de == DE_GUIA { *z } else { 0.0 }]).collect()) }
                        Some((0..m.w * m.h).into_par_iter().map(|p| {
                            let (z, n, de) = pr.get(p).copied().unwrap_or((0.0, Vec3::NEG_Z, NADA));
                            if si.as_ref().is_some_and(|s| !s[p]) { return [0.0, 0.0, -1.0, -1.0] }
                            if z > 0.0 && !(de == DE_GUIA && a.previo > 0.0) { return [n.x + 4.0, n.y, n.z, z] }
                            let n = m.n(p);
                            [n.x, n.y, n.z, m.z(p)]
                        }).collect())
                    }
                    None if guia.is_some() || !por_foto.is_empty() => {
                        // Aún sin encajar: ata poco, y nada donde hay dibujo.
                        if a.previo > 0.0 { fia = Fia { sigma: 0.035, peso: 0.4 } }
                        let g = match por_foto.get(i) { Some(g) => g.a(e.w, e.h, &k), None => ve_malla(guia.unwrap(), &cams[i], &k, e.w, e.h) };
                        if a.previo > 0.0 { de_guia = Some(g.iter().map(|(z, n)| [n.x, n.y, n.z, *z]).collect()) }
                        let si = a.caja.map(|c| cruza(e.w, e.h, &e.k[i], &fijas[i], c));
                        Some(g.iter().enumerate().map(|(p, (z, n))| if si.as_ref().is_some_and(|s| !s[p]) { [0.0, 0.0, -1.0, -1.0] } else { [n.x, n.y, n.z, *z] }).collect())
                    }
                    None => a.caja.map(|c| cruza(e.w, e.h, &e.k[i], &fijas[i], c).iter().map(|s| [0.0, 0.0, -1.0, if *s { 0.0 } else { -1.0 }]).collect()),
                };
                // Entre qué profundidades está la caja vista desde aquí.
                let (cerca1, lejos1) = a.caja.map_or((a.cerca, a.lejos), |(lo, hi)| {
                    let z = (0..8).map(|n| (cams[i].r * Vec3::select(glam::BVec3::new(n & 1 > 0, n & 2 > 0, n & 4 > 0), hi, lo) + cams[i].t).z);
                    (z.clone().fold(f32::MAX, f32::min).max(a.cerca), z.fold(0.0, f32::max).clamp(a.cerca * 1.1, a.lejos))
                });
                let (pw, ph) = viejos.get(i).map_or(if previo.is_some() { (e.w as u32, e.h as u32) } else { (1, 1) }, |m| (m.w as u32, m.h as u32));
                // La misma escala otra vez: se sigue desde donde estaba, sin atarse a ello.
                let nueva = ronda == 0;
                let par = Par {
                    w: e.w as u32, h: e.h as u32, nv: vec[i].len() as u32, y0: 0, color: 0, vuelta: 0, modo: previo.is_some() as u32 + if !viejos.is_empty() { 2 } else if por_foto.is_empty() { 4 } else { 0 } + if a.juntas { 8 } else { 0 } + if a.largo { 16 } else { 0 }, semilla: (i + 97 * ronda + 991 * ne) as u32,
                    cerca: a.cerca, lejos: a.lejos, paso: if viejos.is_empty() { 0.05 } else if nueva { 0.01 } else { 0.015 }, ruido: e.ruido[i], k: [k.fx, k.fy, k.cx, k.cy],
                    pw, ph, peso_previo: if nueva { a.peso_previo } else { 0.0 }, peso_geo: a.peso_geo, mejores: a.mejores as u32, dw: pw, dh: ph, libre: if viejos.is_empty() && a.previo > 0.0 { 0.035 } else { 0.01 }, peso_liso: a.peso_liso, cerca1, lejos1,
                    peso_guia: a.previo * fia.peso, sigma_guia: fia.sigma, textura: a.textura, creible: a.coste_max, falta: a.falta, seguir: a.seguir, nada: [0.0; 3],
                };
                Some(Trabajo { rel, previo, guia: de_guia, par })
            };
            let banco = gpu.banco(&capas, mapas.first().map_or(e.w * e.h, |m| m.w * m.h), a.previo > 0.0, a.vecinas + 1);
            let vueltas = if mapas.is_empty() { a.vueltas.0 } else { a.vueltas.1 };
            // Mientras la GPU mide una foto, la CPU deja lista la siguiente (y solo esa: son muchos datos).
            let sigue_todo = std::thread::scope(|s| {
                let (da, toma) = std::sync::mpsc::sync_channel(0);
                let prepara = &prepara;
                let n = fijas.len();
                s.spawn(move || for i in 0..n { if da.send(prepara(i)).is_err() { break } });
                for nuevo in &mut nuevos {
                    let Ok(t) = toma.recv() else { return false };
                    hecho += coste(e);
                    let Some(t) = t else { *nuevo = Mapa::vacio(e.w, e.h, a); continue };
                    *nuevo = Mapa::nuevo(e.w, e.h, a);
                    gpu.mide(&capas, &banco, &t.rel, t.previo.as_deref(), t.guia.as_deref(), t.par, vueltas, &mut |p, c| nuevo.sigue(p, c));
                    if !sigue(hecho / total) { return false }
                }
                true
            });
            if !sigue_todo { return None }
            mapas = nuevos;
            antes = ne;
        }
        // Después de cada escala menos la última: con más resolución, más precisas.
        if (ne == 0 || ne + 1 < es.len() || a.repite > 1 && !otra) && a.ajusta_poses && let Some(inf) = poses::corrige(fotos, &mapas, &vec, &es[ne..], a) {
            es.iter_mut().flat_map(|e| &mut e.k).for_each(|k| (k.fx, k.fy) = (k.fx * inf.focal, k.fy * inf.focal));
            cams = fotos.iter().map(|f| Camara::nueva(f.cam_a_mundo)).collect();
        }
    }
    // Lo liso que sigue en su plano se da por medido, a falta de que otras fotos digan lo mismo.
    let puesto: Vec<Vec<(u32, u16, [i8; 2], u8)>> = (0..fotos.len()).map(|i| {
        let m = &mapas[i];
        propone(fotos, &mapas, &vec, i, &es[antes].gris[i], es[antes].ruido[i], guia, por_foto.get(i), a).0.par_iter().enumerate()
            .filter(|(p, l)| l.0 > 0.0 && m.c[*p] != NADA && (m.z(*p) - l.0).abs() < 0.01 * l.0).map(|(p, l)| (p as u32, a16(l.0, m.rango), a_octaedro(l.1), l.2)).collect()
    }).collect();
    for (m, l) in mapas.iter_mut().zip(puesto) {
        for (p, z, n, c) in l { (m.z[p as usize], m.n[p as usize], m.c[p as usize]) = (z, n, c) }
    }
    Some((mapas, vec))
}

/// Profundidad y normal de una malla vista desde una cámara; 0 = nada.
fn ve_malla(m: &Mesh, c: &Camara, k: &Intrinsics, w: usize, h: usize) -> Vec<(f32, Vec3)> {
    let mut out = vec![(0f32, Vec3::NEG_Z); w * h];
    let p: Vec<Vec3> = m.positions.iter().map(|p| c.r * Vec3::from(*p) + c.t).collect();
    for t in m.indices.chunks_exact(3) {
        let v = [p[t[0] as usize], p[t[1] as usize], p[t[2] as usize]];
        if v.iter().any(|v| v.z < 0.05) { continue }
        let n = (v[1] - v[0]).cross(v[2] - v[0]).normalize_or_zero();
        let n = if n.dot(v[0]) > 0.0 { -n } else { n };
        crate::atlas::rasteriza(v.map(|v| pon(k, v)), w, h, 0.0, |x, y, b| {
            let d = 1.0 / (b.x / v[0].z + b.y / v[1].z + b.z / v[2].z);
            let o = &mut out[y * w + x];
            if o.0 == 0.0 || d < o.0 { *o = (d, n) }
        });
    }
    out
}

/// Para medir: profundidad de una malla vista desde una foto, a otra resolución. 0 = nada.
pub fn mira_malla(m: &Mesh, f: &Vista, w: usize, h: usize) -> Vec<f32> {
    ve_malla(m, &Camara::nueva(f.cam_a_mundo), &f.k.scaled(w as f32 / f.w as f32, h as f32 / f.h as f32), w, h).into_iter().map(|p| p.0).collect()
}

/// Píxeles cuyo rayo cruza la caja.
fn cruza(w: usize, h: usize, k: &Intrinsics, f: &Vista, (lo, hi): (Vec3, Vec3)) -> Vec<bool> {
    let o = f.cam_a_mundo.w_axis.truncate();
    (0..w * h).into_par_iter().map(|p| {
        let d = f.cam_a_mundo.transform_vector3(rayo(k, Vec2::new((p % w) as f32 + 0.5, (p / w) as f32 + 0.5)));
        let (a, b) = ((lo - o) / d, (hi - o) / d);
        a.min(b).max_element().max(0.0) <= a.max(b).min_element()
    }).collect()
}

/// Corrige las poses con una pasada ya hecha, a la primera escala.
pub fn corrige_poses(fotos: &mut [Vista], mapas: &[Mapa], vec: &[Vec<usize>], a: &Ajustes) -> Option<poses::Informe> {
    let es = escalas(fotos, a.menor);
    poses::corrige(fotos, mapas, vec, &es, a)
}

/// Píxeles que caen en la caja, y los de alrededor: el fondo pegado al contorno también hace falta.
fn dentro(m: &Mapa, f: &Vista, (lo, hi): (Vec3, Vec3)) -> Vec<bool> {
    let k = f.k.scaled(m.w as f32 / f.w as f32, m.h as f32 / f.h as f32);
    let si: Vec<bool> = (0..m.w * m.h).into_par_iter().map(|p| {
        let z = m.z(p);
        let x = f.cam_a_mundo.transform_point3(rayo(&k, Vec2::new((p % m.w) as f32 + 0.5, (p / m.w) as f32 + 0.5)) * z);
        z > 0.0 && x.cmpge(lo).all() && x.cmple(hi).all()
    }).collect();
    let r = m.w / 80;
    let filas: Vec<bool> = (0..si.len()).into_par_iter().map(|p| { let (x, y) = (p % m.w, p / m.w); si[y * m.w + x.saturating_sub(r)..y * m.w + (x + r + 1).min(m.w)].contains(&true) }).collect();
    (0..si.len()).into_par_iter().map(|p| { let (x, y) = (p % m.w, p / m.w); (y.saturating_sub(r)..(y + r + 1).min(m.h)).any(|y| filas[y * m.w + x]) }).collect()
}

/// Cuánto creer la guía en una foto: lo que se aparta de lo medido (parte de la distancia) y en qué parte de lo medido casa.
struct Fia {
    sigma: f32,
    peso: f32,
}

impl Default for Fia {
    fn default() -> Self { Self { sigma: 0.01, peso: 0.0 } }
}

/// Lleva la guía a lo que mide la foto: z = s·g + d, con s y d atados a 1 y 0 (el LiDAR del iPhone ha llegado a medir un 3,4 % de más).
/// Se encaja en lo que tiene dibujo (`c`, su coste): lo demás puede haberlo puesto ella.
fn encaja(g: &mut [(f32, Vec3)], z: &[f32], c: &[u8], cambia: bool) -> Fia {
    let paso = (z.len() / 40_000).max(1) | 1;
    let v: Vec<(f64, f64)> = z.iter().zip(g.iter()).zip(c).step_by(paso).filter(|((z, g), c)| **z > 0.0 && g.0 > 0.0 && **c < 60).map(|((z, g), _)| (*z as f64, g.0 as f64)).collect();
    if v.len() < 200 { return Fia { sigma: 0.015, peso: 0.7 } }
    let (mut s, mut d, mut ancho) = (1.0f64, 0.0f64, 0.05f64);
    let m = v.iter().map(|v| v.1).sum::<f64>() / v.len() as f64;
    if cambia {
        for _ in 0..12 {
            // Atadura: como si 0,04 de escala y 3 cm fueran tan raros como el error típico en una décima parte de los puntos.
            let at = 0.1 * v.len() as f64 * (ancho * m).powi(2) / 9.0;
            let (mut aa, mut ab, mut bb, mut ar, mut br) = (at / 0.04f64.powi(2), 0.0, at / 0.03f64.powi(2), 0.0, 0.0);
            for (z, g) in &v {
                let e = z - (s * g + d);
                let u = e / (ancho * g);
                if u.abs() >= 1.0 { continue }
                let w = (1.0 - u * u).powi(2);
                let r = z - g;
                (aa, ab, bb, ar, br) = (aa + w * g * g, ab + w * g, bb + w, ar + w * g * r, br + w * r);
            }
            let det = aa * bb - ab * ab;
            if det <= 0.0 { break }
            (s, d) = (1.0 + (ar * bb - br * ab) / det, (br * aa - ar * ab) / det);
            ancho = (ancho * 0.8).max(0.02);
        }
        g.iter_mut().filter(|g| g.0 > 0.0).for_each(|g| g.0 = (s as f32 * g.0 + d as f32).max(0.01));
    }
    let mut e: Vec<f64> = v.iter().map(|(z, g)| ((z - (s * g + d)) / g).abs()).collect();
    e.sort_by(f64::total_cmp);
    let casan = e.partition_point(|e| *e < 0.03) as f32 / e.len() as f32;
    let sigma = (2.0 * e[(e.len() as f32 * casan * 0.5) as usize]).clamp(0.005, 0.02) as f32;
    // Por debajo de la mitad ya no se sabe quién tiene razón.
    Fia { sigma, peso: ((casan - 0.3) / 0.4).clamp(0.0, 1.0) }
}

/// Dónde podría estar lo que las fotos no han podido medir: el plano de su mancha lisa y, si no, la guía. (z, normal, de qué sale)
#[allow(clippy::too_many_arguments)]
fn propone(fotos: &[Vista], mapas: &[Mapa], vec: &[Vec<usize>], i: usize, gris: &[u8], ruido: f32, malla: Option<&Mesh>, guia: Option<&Guia>, a: &Ajustes) -> (Vec<(f32, Vec3, u8)>, Fia) {
    let m = &mapas[i];
    let malla = malla.filter(|_| a.previo > 0.0 && guia.is_none());
    if (a.peso_liso <= 0.0 && guia.is_none() && malla.is_none()) || m.c.iter().all(|c| *c == NADA) {
        return (vec![], Fia::default());
    }
    let k = fotos[i].k.scaled(m.w as f32 / fotos[i].w as f32, m.h as f32 / fotos[i].h as f32);
    let mut z = contrasta(fotos, mapas, vec, i, a);
    if a.previo > 0.0 { z.iter_mut().zip(&m.c).for_each(|(z, c)| if *c == DE_GUIA { *z = 0.0 }) }
    let l = if a.peso_liso > 0.0 { lisas::propone(m.w, m.h, gris, 255.0 * ruido, &k, &z) } else { vec![(0.0, Vec3::NEG_Z); z.len()] };
    let mut g = guia.map(|g| g.a(m.w, m.h, &k)).or_else(|| malla.map(|g| ve_malla(g, &Camara::nueva(fotos[i].cam_a_mundo), &k, m.w, m.h)));
    let fia = g.as_mut().filter(|_| a.previo > 0.0).map_or(Fia::default(), |g| encaja(g, &z, &m.c, a.encaja_guia));
    ((0..z.len()).into_par_iter().map(|p| {
        if z[p] > 0.0 { return (0.0, Vec3::NEG_Z, NADA) }
        let g = g.as_ref().map_or((0.0, Vec3::NEG_Z), |g| g[p]);
        // Un plano deducido de sus bordes que se aparta mucho de una guía fiable no se propone.
        if l[p].0 > 0.0 && !(fia.peso > 0.7 && g.0 > 0.0 && (l[p].0 - g.0).abs() > 0.03 * g.0) { return (l[p].0, l[p].1, DE_LISA) }
        (g.0, g.1, if g.0 > 0.0 { DE_GUIA } else { NADA })
    }).collect(), fia)
}

fn relativa(cams: &[Camara], e: &Escala, i: usize, j: usize) -> Relativa {
    let r = cams[j].r * cams[i].r.transpose();
    let t = cams[j].t - r * cams[i].t;
    let f = |n: usize| [r.row(n).x, r.row(n).y, r.row(n).z, t[n]];
    Relativa { f: [f(0), f(1), f(2)], k: [e.k[j].fx, e.k[j].fy, e.k[j].cx, e.k[j].cy], capa: j as u32, ruido: e.ruido[j], nada: [0; 2] }
}

/// Deja solo lo que miden igual al menos `acuerdo` vecinas, promediado con ellas.
pub fn contrasta(fotos: &[Vista], mapas: &[Mapa], vec: &[Vec<usize>], i: usize, a: &Ajustes) -> Vec<f32> {
    acuerdos(fotos, mapas, vec, i, a).into_iter().map(|(z, n)| if n as usize >= a.acuerdo { z } else { 0.0 }).collect()
}

/// Profundidad promediada con las vecinas que miden lo mismo, y cuántas son.
pub fn acuerdos(fotos: &[Vista], mapas: &[Mapa], vec: &[Vec<usize>], i: usize, a: &Ajustes) -> Vec<(f32, u8)> {
    let m = &mapas[i];
    let esc = |j: usize| fotos[j].k.scaled(mapas[j].w as f32 / fotos[j].w as f32, mapas[j].h as f32 / fotos[j].h as f32);
    let k = esc(i);
    let ci = fotos[i].cam_a_mundo;
    let rel: Vec<(usize, Intrinsics, Mat4, Mat4)> = vec[i].iter().map(|j| { let r = fotos[*j].cam_a_mundo.inverse() * ci; (*j, esc(*j), r, r.inverse()) }).collect();
    (0..m.w * m.h).into_par_iter().map(|p| {
        if m.c(p) > a.coste_max || m.z[p] == 0 {
            return (0.0, 0);
        }
        let q = Vec2::new((p % m.w) as f32 + 0.5, (p / m.w) as f32 + 0.5);
        let x = rayo(&k, q) * m.z(p);
        let np = m.n(p);
        let (mut n, mut s) = (0, m.z(p));
        for (j, kj, r, inv) in &rel {
            let (o, c) = (&mapas[*j], r.transform_point3(x));
            if c.z < 0.05 { continue }
            let u = pon(kj, c);
            if u.x < 0.0 || u.y < 0.0 || u.x >= o.w as f32 || u.y >= o.h as f32 { continue }
            let l = u.y as usize * o.w + u.x as usize;
            if o.c(l) > a.coste_max || o.z[l] == 0 || (a.previo > 0.0 && o.c[l] == DE_GUIA && m.c[p] != DE_GUIA) { continue }
            // Su plano, en el punto exacto.
            let (ray, no) = (rayo(kj, u), o.n(l));
            let z = o.z(l) * no.dot(rayo(kj, Vec2::new(u.x.floor() + 0.5, u.y.floor() + 0.5))) / no.dot(ray).min(-1e-3);
            if (z - c.z).abs() > a.margen * c.z || r.transform_vector3(np).dot(no) < 0.6 { continue }
            let y = inv.transform_point3(ray * z);
            if (pon(&k, y) - q).length() > a.desvio { continue }
            n += 1;
            s += y.z;
        }
        // Que varias guías coincidan vale menos que verlo en las fotos.
        (s / (n + 1) as f32, if n >= a.acuerdo && m.c[p] == DE_GUIA { 2 } else { n as u8 })
    }).collect()
}

/// Lo que midió una foto, a un cuarto de resolución, para saber si a través de un hueco se ve algo.
struct Fondo {
    cam: Camara,
    k: Intrinsics,
    w: usize,
    h: usize,
    /// Mediana de cada 4×4; 0 = no se midió nada.
    z: Vec<f32>,
}

impl Fondo {
    fn nuevo(f: &Vista, m: &Mapa, z: &[(f32, u8)]) -> Self {
        let (w, h) = (m.w / 4, m.h / 4);
        let z = (0..w * h).into_par_iter().map(|p| {
            let mut v: Vec<f32> = (0..16).map(|q| z[(p / w * 4 + q / 4) * m.w + p % w * 4 + q % 4]).filter(|z| z.1 >= 2 && z.0 > 0.0).map(|z| z.0).collect();
            v.sort_by(f32::total_cmp);
            v.get(v.len() / 2).copied().unwrap_or(0.0)
        }).collect();
        Self { cam: Camara::nueva(f.cam_a_mundo), k: f.k.scaled(w as f32 / f.w as f32, h as f32 / f.h as f32), w, h, z }
    }

    /// Dos fotos o más que miran `p` por el lado de `n` ven algo claramente detrás, y son más que las que ven algo ahí.
    fn abierto(todas: &[Fondo], p: Vec3, n: Vec3, margen: f32) -> bool {
        let (mut detras, mut ahi) = (0, 0);
        for f in todas {
            let c = f.cam.r * p + f.cam.t;
            if c.z < 0.05 || (f.cam.ojo - p).normalize().dot(n) < 0.2 {
                continue;
            }
            let (u, v) = (c.x / c.z * f.k.fx + f.k.cx, c.y / c.z * f.k.fy + f.k.cy);
            if u < 0.0 || v < 0.0 || u >= f.w as f32 || v >= f.h as f32 {
                continue;
            }
            let (d, m) = (f.z[v as usize * f.w + u as usize], margen.max(0.01 * c.z));
            if d > c.z + m { detras += 1 } else if d > c.z - m { ahi += 1 }
        }
        detras >= 2 && detras > ahi
    }
}

/// Malla con lo que miden las fotos; cuantas más vecinas están de acuerdo, más pesa. Donde no miden queda hueco o, si la hay, la guía entera, menos lo
/// que las fotos contradicen.
pub fn funde(fotos: &[Vista], mapas: &[Mapa], vec: &[Vec<usize>], guia: Option<&Mesh>, a: &Ajustes, sigue: &dyn Fn(f32) -> bool) -> Option<Mesh> {
    funde_y_dice(fotos, mapas, vec, guia, a, sigue).map(|m| m.0)
}

/// Y además, la superficie que han medido las fotos frente a la de la guía (sin guía, infinito).
pub fn funde_y_dice(fotos: &[Vista], mapas: &[Mapa], vec: &[Vec<usize>], guia: Option<&Mesh>, a: &Ajustes, sigue: &dyn Fn(f32) -> bool) -> Option<(Mesh, f32)> {
    if let Some(f) = a.si_mandan {
        let b = Ajustes { coste_max: f.coste_max, pesos: f.pesos, peso_min: f.peso_min, dudoso: f.dudoso, ..a.clone() };
        let (m, mandan, miden) = funde_con(fotos, mapas, vec, guia, &b, &|x| sigue(0.5 * x))?;
        if mandan { return Some((m, miden)) }
        return funde_con(fotos, mapas, vec, guia, a, &|x| sigue(0.5 + 0.5 * x)).map(|m| (m.0, miden));
    }
    funde_con(fotos, mapas, vec, guia, a, sigue).map(|m| (m.0, m.2))
}

/// La malla, si han mandado las fotos y cuánto han medido.
fn funde_con(fotos: &[Vista], mapas: &[Mapa], vec: &[Vec<usize>], guia: Option<&Mesh>, a: &Ajustes, sigue: &dyn Fn(f32) -> bool) -> Option<(Mesh, bool, f32)> {
    use crate::tsdf::{DepthFrame, FusionOptions, TsdfParams, TsdfVolume};
    let mut vol = TsdfVolume::new(TsdfParams { voxel_size: a.voxel, truncation: (4.0 * a.voxel).max(a.banda), min_depth: 0.1, max_depth: 6.0, ..Default::default() });
    vol.options = FusionOptions { confidence_weight: a.pesos, ..FusionOptions::object() };
    let (mut testigos, mut detras) = (vec![], vec![]);
    let mut miden = f32::INFINITY;
    for (i, (f, m)) in fotos.iter().zip(mapas).enumerate() {
        if !sigue(i as f32 / fotos.len() as f32) { return None }
        if a.huecos > 0.0 { detras.push(Fondo::nuevo(f, m, &acuerdos(fotos, mapas, vec, i, a))) }
        let mut z = contrasta_en_caja(fotos, mapas, vec, i, a);
        // La malla ya se pone entera donde falta: contarla como medida de las fotos sería contarla dos veces.
        if guia.is_some() && a.previo > 0.0 { z.par_iter_mut().zip(&m.c).for_each(|(z, c)| if *c == DE_GUIA { *z = (0.0, 0) }) }
        let k = f.k.scaled(m.w as f32 / f.w as f32, m.h as f32 / f.h as f32);
        // Lo que pasa solo por haber subido el corte de coste, con el peso más bajo: llena donde no hay otra cosa y apenas mueve lo ya bien medido.
        let conf: Vec<u8> = z.iter().zip(&m.c).map(|(z, c)| if a.dudoso > 0.0 && *c < DE_LISA && *c as f32 > 200.0 * a.dudoso { 0 } else { z.1.clamp(2, 4) - 2 }).collect();
        let d: Vec<f32> = z.iter().map(|z| if z.1 >= 2 { z.0 } else { 0.0 }).collect();
        vol.integrate(&DepthFrame { depth: &d, width: m.w, height: m.h, stride: m.w, confidence: Some((&conf, m.w)), min_confidence: 0, intrinsics: k, cam_to_world: f.cam_a_mundo, color: None });
        if let Some(g) = guia {
            // Solo da fe lo bien confirmado: con dos vecinas pasan también reflejos.
            let firme: Vec<f32> = z.iter().map(|z| if z.1 as usize >= a.acuerdo.max(2) { z.0 } else { 0.0 }).collect();
            testigos.push(relleno::Testigo::nuevo(f, &k, m.w, m.h, &firme, g));
        }
    }
    if let Some(g) = guia.filter(|_| a.rellena) {
        let dentro = |p: Vec3| a.caja.is_none_or(|(lo, hi)| p.cmpge(lo).all() && p.cmple(hi).all());
        let solas = |vol: &TsdfVolume| crate::edit::remove_loose_parts(&crate::surface_nets::extract_mesh(vol, a.peso_min), 0.0, 200).0;
        // Primero, quién manda en cada sitio; después, qué contradice lo que ha quedado de las fotos.
        let quedan = solas(&vol);
        let (g, quedan) = {
            let (g, mandan, cuanto) = relleno::una_sola(&mut vol, g, &quedan, a.mandan, a.por_zonas, &dentro);
            miden = cuanto;
            if !mandan {
                // Una habitación: las fotos miden poco de ella. Rehacer la malla del LiDAR solo la estropea (capas dobles y bordes): se queda la suya, movida
                // donde las fotos la han medido y dentro de lo que el LiDAR puede fallar.
                let mut m = g;
                let en: Vec<bool> = m.positions.iter().map(|p| dentro(Vec3::from(*p))).collect();
                m.indices = m.indices.chunks_exact(3).filter(|t| t.iter().all(|i| en[*i as usize])).flatten().copied().collect();
                m.colors.resize(m.positions.len(), [180; 3]);
                // Sus piezas sueltas son cosa de quien la hizo: aquí solo se van los vértices que ya no usa nadie.
                return Some((crate::edit::remove_loose_parts(&m, 0.0, 0).0, false, miden));
            }
            let q = solas(&vol);
            testigos.par_iter_mut().for_each(|t| t.mira(&g));
            (g, q)
        };
        relleno::solo_lo_que_queda(&mut testigos, &quedan, vol.params.truncation);
        let limpia = relleno::sin_lo_contradicho(&g, &testigos);
        let repetidos = if a.una_piel > 0.0 { relleno::repetidos(&limpia, &quedan, a.una_piel, if a.escalones > 0.0 { &testigos } else { &[] }, a.escalones) } else { vec![] };
        let otro = if a.por_distancia {
            relleno::olvida_lo_suelto(&mut vol, &quedan);
            relleno::campo(&limpia, &repetidos, &testigos, vol.params, &dentro)
        } else {
            let mut otro = TsdfVolume::new(vol.params);
            otro.options = FusionOptions::object();
            for (t, f) in testigos.iter().zip(fotos) {
                let d = relleno::profundidad(t, &limpia, &repetidos, &dentro);
                otro.integrate(&DepthFrame { depth: &d, width: t.w, height: t.h, stride: t.w, confidence: None, min_confidence: 0, intrinsics: t.k, cam_to_world: f.cam_a_mundo, color: None });
            }
            otro
        };
        relleno::completa(&mut vol, &otro, &testigos, a.peso_min);
    }
    let m = crate::surface_nets::extract_mesh(&vol, a.peso_min);
    let (mut m, _) = crate::edit::remove_loose_parts(&m, 0.0, 200);
    if a.huecos > 0.0 {
        crate::huecos::cierra(&mut m, a.huecos, &|p, n| Fondo::abierto(&detras, p, n, 2.0 * a.voxel));
    }
    m.taubin_smooth(2, 0.5, -0.53);
    Some((m, true, miden))
}

fn en_caja(a: &Ajustes, f: &Vista, k: &Intrinsics, x: usize, y: usize, z: f32) -> bool {
    a.caja.is_none_or(|(lo, hi)| {
        let p = f.cam_a_mundo.transform_point3(rayo(k, Vec2::new(x as f32 + 0.5, y as f32 + 0.5)) * z);
        p.cmpge(lo).all() && p.cmple(hi).all()
    })
}

/// Todo seguido. `None` = cancelado.
pub fn reconstruye(gpu: &Gpu, fotos: &mut [Vista], guia: Option<&Mesh>, por_foto: &[Guia], a: &Ajustes, sigue: &dyn Fn(f32) -> bool) -> Option<Mesh> {
    let (m, vec) = profundidades(gpu, fotos, guia, por_foto, &[], a, &|x| sigue(0.9 * x))?;
    funde(fotos, &m, &vec, guia, a, &|x| sigue(0.9 + 0.1 * x))
}

pub fn contrasta_en_caja(fotos: &[Vista], m: &[Mapa], vec: &[Vec<usize>], i: usize, a: &Ajustes) -> Vec<(f32, u8)> {
    let k = fotos[i].k.scaled(m[i].w as f32 / fotos[i].w as f32, m[i].h as f32 / fotos[i].h as f32);
    let mut z = acuerdos(fotos, m, vec, i, a);
    z.par_iter_mut().enumerate().for_each(|(p, z)| if !en_caja(a, &fotos[i], &k, p % m[i].w, p / m[i].w, z.0) { *z = (0.0, 0) });
    z
}

// ───────────────────────────── API C (core/include/densa.h) ─────────────────────────────

/// Las poses corregidas, en el formato de `images.txt`: solo las fotos que se han usado.
const POSES: &str = "sparse/0/images_densa.txt";

fn escribe_poses(dir: &Path, nombres: &[String], fotos: &[Vista]) -> Result<(), String> {
    crate::colmap::escribe_poses(dir, POSES, nombres, &fotos.iter().map(|f| f.cam_a_mundo).collect::<Vec<_>>())
}

/// Fotos como mucho.
const MAX_FOTOS: usize = 60;

/// Una pieza que se rodea, a 1 mm; una mesa entera a 1 mm pasa de 1 GB y no cabe en un teléfono: de 60 cm a 1,2 m de diagonal sube hasta 2 mm.
fn voxel_para(caja: Option<(Vec3, Vec3)>) -> f32 {
    caja.map_or(0.002, |(a, b)| (a.distance(b) / 600.0).clamp(0.001, 0.002))
}

/// # Safety
/// Punteros como dice `densa.h`.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_densa(
    dataset: *const std::ffi::c_char, guia: *const crate::ffi::EscMesh, caja: *const f32, lado: u32, voxel: f32,
    progreso: crate::textura_ffi::EscTexturaProgreso, usuario: *mut std::ffi::c_void, salida: *mut *mut crate::ffi::EscMesh, error: *mut std::ffi::c_char, cabe: usize,
) -> i32 {
    let falla = |t: &str| {
        if !error.is_null() && cabe > 0 {
            let n = t.len().min(cabe - 1);
            unsafe { std::ptr::copy_nonoverlapping(t.as_ptr(), error.cast(), n); *error.add(n) = 0 }
        }
        -1
    };
    if dataset.is_null() || salida.is_null() {
        return falla("faltan datos");
    }
    unsafe { *salida = std::ptr::null_mut() };
    let Ok(dir) = unsafe { std::ffi::CStr::from_ptr(dataset) }.to_str() else { return falla("ruta no válida") };
    let mut a = Ajustes::default();
    if lado > 0 { a.lado = lado as usize }
    if !caja.is_null() {
        let c = unsafe { std::slice::from_raw_parts(caja, 6) };
        a.caja = Some((Vec3::from_slice(c), Vec3::from_slice(&c[3..])));
    }
    a.voxel = if voxel > 0.0 { voxel } else { voxel_para(a.caja) };
    let guia = if guia.is_null() { None } else { unsafe { crate::planos::leer(guia) } };
    let mut fotos = match lee_fotos(Path::new(dir), a.lado) { Ok(f) => f, Err(e) => return falla(&e) };
    let mut nombres: Vec<String> = match crate::colmap::read_photos(Path::new(dir)) { Ok(p) => p.into_iter().map(|p| p.name).collect(), Err(e) => return falla(&e) };
    let _ = std::fs::remove_file(Path::new(dir).join(POSES));
    let mut por_foto = match lee_guias(Path::new(dir), fotos.len()) { Ok(g) => g, Err(e) => return falla(&e) };
    // Si una foto a resolución completa falla, la app guarda en su lugar un fotograma de vídeo: se queda con el tamaño que más se repite.
    let tam: Vec<(usize, usize)> = fotos.iter().map(|f| (f.w, f.h)).collect();
    if let Some(&manda) = tam.iter().max_by_key(|t| tam.iter().filter(|o| o == t).count()) {
        let (mut i, mut j, mut k) = (0, 0, 0);
        fotos.retain(|_| { i += 1; tam[i - 1] == manda });
        nombres.retain(|_| { k += 1; tam[k - 1] == manda });
        por_foto.retain(|_| { j += 1; tam[j - 1] == manda });
    }
    let n = fotos.len();
    if n > MAX_FOTOS {
        // Repartidas a lo largo del recorrido.
        let (mut i, mut j, mut k) = (0, 0, 0);
        nombres.retain(|_| { k += 1; (k - 1) * MAX_FOTOS / n != k * MAX_FOTOS / n });
        fotos.retain(|_| { i += 1; (i - 1) * MAX_FOTOS / n != i * MAX_FOTOS / n });
        por_foto.retain(|_| { j += 1; (j - 1) * MAX_FOTOS / n != j * MAX_FOTOS / n });
    }
    if fotos.len() < 4 || fotos.iter().any(|f| (f.w, f.h) != (fotos[0].w, fotos[0].h)) {
        return falla("hacen falta al menos 4 fotos del mismo tamaño");
    }
    let gpu = match Gpu::nueva() { Ok(g) => g, Err(e) => return falla(&e) };
    let u = usuario as usize;
    let sigue = move |x: f32| progreso.is_none_or(|f| unsafe { f(x, u as *mut std::ffi::c_void) } != 0);
    let antes: Vec<Mat4> = fotos.iter().map(|f| f.cam_a_mundo).collect();
    let Some(mut m) = reconstruye(&gpu, &mut fotos, guia.as_ref(), &por_foto, &a, &sigue) else { return 1 };
    if m.indices.is_empty() {
        return falla("las fotos no coinciden en ninguna superficie");
    }
    if fotos.iter().zip(&antes).any(|(f, a)| f.cam_a_mundo != *a) && let Err(e) = escribe_poses(Path::new(dir), &nombres, &fotos) {
        return falla(&e);
    }
    m.colors.resize(m.positions.len(), [180; 3]);
    unsafe { *salida = crate::planos::entregar(&m) };
    0
}
