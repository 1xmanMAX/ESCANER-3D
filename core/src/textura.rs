//! Textura desde las fotos: pega las fotos del dataset sobre cualquier malla y devuelve malla con UV y atlas.
//!
//! 1. Alinea la pose de cada foto ([`crate::ajuste_conjunto`], con la malla como profundidad) e iguala la exposición.
//! 2. Elige una foto por zona: resolución real sobre la superficie, ángulo, nitidez y visibilidad, con
//!    fronteras cortas (propagación de creencias, como MVS-Texturing, BSD-3; su optimizador `gco` es solo
//!    para investigación y no se usa).
//! 3. Despliega la malla ([`crate::atlas`]) y pinta cada texel con esa foto a resolución completa. Mezclar
//!    muchas fotos emborrona el texto; aquí solo se mezclan en una franja estrecha junto a las fronteras.
//! 4. Reparte por la malla la diferencia de color de cada frontera (nivelado de costuras).
//!
//! Las fotos completas se leen de una en una por hilo: 400 fotos de 12 MP no caben en memoria.

use crate::alinear_fotos::{Foto, Gris, Pose, Vistas, alinea, diferencia};
use crate::atlas::{Trozo, encaja, normal_cara, rasteriza, trocea, vecinas};
use crate::camera::Intrinsics;
use crate::colmap::Photo;
use crate::glb::MallaTexturizada;
use crate::mesh::Mesh;
use glam::{Mat3, Mat4, Vec2, Vec3};
use rayon::prelude::*;
use rustc_hash::FxHashMap;
use std::borrow::Cow;
use std::path::Path;
use std::time::Instant;

#[derive(Clone)]
pub struct Imagen {
    pub w: usize,
    pub h: usize,
    pub rgb: Vec<u8>,
}

/// Lee un JPEG del dataset.
pub fn lee_jpeg(ruta: &Path) -> Result<Imagen, String> {
    std::fs::read(ruta).map_err(|e| e.to_string()).and_then(lee_jpeg_bytes).map_err(|e| format!("{}: {e}", ruta.display()))
}

pub fn lee_jpeg_bytes(b: Vec<u8>) -> Result<Imagen, String> {
    use zune_jpeg::{JpegDecoder, zune_core::{bytestream::ZCursor, colorspace::ColorSpace, options::DecoderOptions}};
    let o = DecoderOptions::default().jpeg_set_out_colorspace(ColorSpace::RGB);
    let mut d = JpegDecoder::new_with_options(ZCursor::new(b), o);
    let rgb = d.decode().map_err(|e| e.to_string())?;
    let (w, h) = d.dimensions().ok_or("sin tamaño")?;
    if rgb.len() != w * h * 3 || w < 16 || h < 16 { Err("formato no admitido".into()) } else { Ok(Imagen { w, h, rgb }) }
}

#[derive(Clone, Debug)]
pub struct Opciones {
    /// Lado máximo del atlas en texeles.
    pub max_lado: usize,
    /// Texeles por píxel de foto: 1 conserva todo el detalle; 0,5 pesa unas cuatro veces menos.
    pub detalle: f32,
    /// Corregir la deriva de las poses.
    pub alinear: bool,
    /// Igualar exposición y repartir el salto de color de las costuras.
    pub nivelar: bool,
    /// Coste de las fronteras entre fotos (m): más alto, zonas más grandes de una sola foto.
    pub suavidad: f32,
    /// Dar a las caras cuyo revés ven las fotos un reverso pintado con esas fotos.
    pub reverso: bool,
    /// Poses ya corregidas ([`PosesFotos`]): si valen para estas fotos, no se vuelven a ajustar.
    pub poses: Option<std::sync::Arc<PosesFotos>>,
}

/// Las poses que dio un ajuste, con las que había antes: solo valen mientras las fotos sigan siendo las mismas.
#[derive(Clone, Debug, Default)]
pub struct PosesFotos(pub FxHashMap<String, (Mat4, Pose)>);

impl PosesFotos {
    pub fn nueva(antes: &[Photo], poses: &[Pose]) -> Self {
        Self(antes.iter().zip(poses).map(|(f, p)| (f.name.clone(), (f.cam_to_world, *p))).collect())
    }
    fn para(&self, fotos: &[Photo]) -> Option<Vec<Pose>> {
        fotos.iter().map(|f| self.0.get(&f.name).filter(|(m, _)| *m == f.cam_to_world).map(|x| x.1)).collect()
    }
}

impl Default for Opciones {
    fn default() -> Self {
        Self { max_lado: 4096, detalle: 1.0, alinear: true, nivelar: true, suavidad: 0.01, reverso: true, poses: None }
    }
}

#[derive(Clone, Debug, Default)]
pub struct Informe {
    pub fotos: usize,
    pub fotos_usadas: usize,
    pub trozos: usize,
    /// Caras a las que se ha dado un reverso propio.
    pub reversos: usize,
    /// Fracción del área sin ninguna foto (lleva el color de vértice).
    pub sin_foto: f32,
    /// mm por texel (mediana por área).
    pub mm_por_texel: f32,
    /// Corrección media de pose: mm y grados.
    pub correccion_mm: f32,
    pub correccion_grados: f32,
    /// Segundos: leer, alinear, elegir, desplegar, pintar.
    pub tiempos: [f32; 5],
}

/// Fotos por cara que se consideran.
const K: usize = 10;
const SIN: u16 = u16::MAX;

/// Lo que se guarda en memoria de cada foto.
struct Vista {
    /// Píxeles de la imagen completa.
    k: Intrinsics,
    w: f32,
    h: f32,
    piramide: Vec<Gris>,
    /// Escala de `piramide[0]` respecto a la foto.
    e: f32,
    /// Versión pequeña en color, para exposición y costuras.
    mini: [Gris; 3],
    em: f32,
    /// Desenfoque estimado (σ en píxeles).
    borroso: f32,
    /// De la ultra gran angular.
    ultra: bool,
    /// Distorsión de la foto tal como se lee; `k` y las copias pequeñas son ya sin ella.
    lente: [f32; 2],
}

fn gris(img: &Imagen) -> Gris {
    Gris { w: img.w, h: img.h, d: img.rgb.chunks_exact(3).map(|c| ((c[0] as u32 * 77 + c[1] as u32 * 150 + c[2] as u32 * 29) >> 8) as u8).collect() }
}

/// `lente`: distorsión de la foto, y cómo quitarla.
#[allow(clippy::type_complexity)]
fn vista(mut img: Imagen, f: &Photo, lente: Option<([f32; 2], &dyn Fn(Imagen) -> Imagen)>) -> Vista {
    let k = f.intrinsics.scaled(img.w as f32 / f.width.max(1) as f32, img.h as f32 / f.height.max(1) as f32);
    let (w, h) = (img.w as f32, img.h as f32);
    let mut gris = gris(&img);
    let borroso = desenfoque(&gris);
    let (mut e, mut e0) = (1.0, 1.0);
    if let Some((_, quita)) = lente {
        // Se corrige la copia pequeña: la entera, al pintar.
        while img.w > 1400 { img = media(&img); e *= 0.5 }
        img = quita(img);
        gris = self::gris(&img);
        e0 = e;
    }
    while gris.w > 1400 {
        gris = gris.mitad();
        e *= 0.5;
    }
    let mut piramide = vec![gris];
    while piramide.last().unwrap().w >= 240 && piramide.last().unwrap().h >= 120 {
        piramide.push(piramide.last().unwrap().mitad());
    }
    let mut em = e0;
    let canal = |c: usize| Gris { w: img.w, h: img.h, d: img.rgb.iter().skip(c).step_by(3).copied().collect() };
    // De un canal en un canal: los tres enteros a la vez son otra foto más en memoria.
    let mut mini = [0, 1, 2].map(|c| { let mut g = canal(c); while g.w > 400 { g = g.mitad() } g });
    while (mini[0].w as f32) < w * em * 0.75 { em *= 0.5 }
    mini.iter_mut().for_each(|g| g.d.shrink_to_fit());
    Vista { k, w, h, piramide, e, mini, em, borroso, ultra: crate::esfera::ultra(f), lente: lente.map_or([0.0; 2], |l| l.0) }
}

fn media(i: &Imagen) -> Imagen {
    let (w, h) = (i.w / 2, i.h / 2);
    let mut rgb = vec![0u8; w * h * 3];
    rgb.par_chunks_mut(w * 3).enumerate().for_each(|(y, f)| {
        let (a, b) = (&i.rgb[2 * y * i.w * 3..], &i.rgb[(2 * y + 1) * i.w * 3..]);
        for x in 0..w { for k in 0..3 { let o = 6 * x + k; f[3 * x + k] = ((a[o] as u32 + a[o + 3] as u32 + b[o] as u32 + b[o + 3] as u32 + 2) / 4) as u8 } }
    });
    Imagen { w, h, rgb }
}

/// Desenfoque (σ en píxeles) por la energía del gradiente de la foto y de su mitad junto a los bordes. La energía de un borde es
/// inversa a su anchura √(σ² + a), con a ≈ 0,35 px² por el propio píxel; por eso (2 · cociente)² = (σ²/4 + a) / (σ² + a). Sin elevar
/// al cuadrado no serviría: la suma del gradiente a través de un borde es su salto, esté nítido o no.
/// Se mide en cuatro direcciones y cuenta la peor: una foto movida deja nítidos los bordes paralelos al movimiento.
fn desenfoque(g: &Gris) -> f32 {
    let m = g.mitad();
    let grad = |g: &Gris, x: usize, y: usize| {
        let i = y * g.w + x;
        (g.d[i + 1] as f32 - g.d[i - 1] as f32, g.d[i + g.w] as f32 - g.d[i - g.w] as f32)
    };
    const D: f32 = std::f32::consts::FRAC_1_SQRT_2;
    let dir = [(1.0, 0.0), (D, D), (0.0, 1.0), (-D, D)];
    let (mut a, mut b, mut n) = ([0.0f64; 4], [0.0f64; 4], [0u32; 4]);
    for y in (3..m.h.saturating_sub(3)).step_by(2) {
        for x in 3..m.w.saturating_sub(3) {
            let q = grad(&m, x, y);
            let l = q.0.hypot(q.1);
            if l <= 50.0 {
                continue;
            }
            for k in 0..4 {
                let energia = |q: (f32, f32)| (q.0 * dir[k].0 + q.1 * dir[k].1).powi(2);
                if energia(q) < (0.92 * l).powi(2) {
                    continue;
                }
                n[k] += 1;
                // Con los vecinos: un borde nítido ocupa menos píxeles que su versión borrosa.
                for (x, y) in [(x, y), (x + 1, y), (x - 1, y), (x, y + 1), (x, y - 1)] {
                    b[k] += energia(grad(&m, x, y)) as f64;
                    a[k] += [(0, 0), (1, 0), (0, 1), (1, 1)].iter().map(|o| energia(grad(g, 2 * x + o.0, 2 * y + o.1))).sum::<f32>() as f64 / 4.0;
                }
            }
        }
    }
    (0..4)
        .filter(|&k| n[k] >= 150) // sin bordes no se puede juzgar
        .map(|k| {
            let r2 = (4.0 * (a[k] / b[k]).powi(2) as f32).clamp(0.26, 1.0);
            (0.35 * (1.0 - r2) / (r2 - 0.25)).sqrt()
        })
        .fold(0.0, f32::max)
}

/// Mapa de profundidad de la malla visto desde una foto, con mínimo y máximo locales.
struct Profundidad {
    w: usize,
    h: usize,
    e: f32,
    z: Vec<f32>,
    min: Vec<f32>,
    max: Vec<f32>,
}

const ANCHO_Z: f32 = 640.0;

impl Profundidad {
    fn nueva(v: &Vista, pose: &Pose, m: &Fina) -> Self {
        let e = ANCHO_Z / v.w;
        let (w, h) = (ANCHO_Z as usize, (v.h * e).ceil() as usize);
        let k = v.k.scaled(e, e);
        let mut z = vec![f32::INFINITY; w * h];
        let c: Vec<Vec3> = m.p.iter().map(|&p| pose.a_camara(p)).collect();
        for t in &m.t {
            let q = t.map(|i| c[i as usize]);
            if q.iter().any(|q| q.z < 0.03) {
                continue;
            }
            let s = q.map(|q| Vec2::new(k.fx * q.x / q.z + k.cx, k.fy * q.y / q.z + k.cy));
            let inv = Vec3::new(1.0 / q[0].z, 1.0 / q[1].z, 1.0 / q[2].z);
            rasteriza(s, w, h, 0.0, |x, y, b| {
                let d = 1.0 / b.dot(inv);
                let o = &mut z[y * w + x];
                *o = o.min(d);
            });
        }
        // Extremos en 5×5, por separado en cada eje.
        let filtro = |src: &[f32], op: fn(f32, f32) -> f32| {
            let mut a = src.to_vec();
            for y in 0..h {
                for x in 0..w {
                    a[y * w + x] = (x.saturating_sub(2)..(x + 3).min(w)).map(|i| src[y * w + i]).reduce(op).unwrap();
                }
            }
            let mut b = a.clone();
            for y in 0..h {
                for x in 0..w {
                    b[y * w + x] = (y.saturating_sub(2)..(y + 3).min(h)).map(|j| a[j * w + x]).reduce(op).unwrap();
                }
            }
            b
        };
        Self { w, h, e, min: filtro(&z, f32::min), max: filtro(&z, f32::max), z }
    }

    /// 0 = tapado o fuera; 1 = visible; 0,5 = visible pero junto a una silueta, donde un error de pocos
    /// milímetros ya pinta el fondo.
    /// `reverso`: a esas caras no les vale el color de vértice, así que apuran más.
    fn visible(&self, v: &Vista, c: Vec3, coseno: f32, reverso: bool) -> f32 {
        let Some((x, y)) = v.k.project(c) else { return 0.0 };
        let borde = 0.01 * v.w;
        if x < borde || y < borde || x > v.w - borde || y > v.h - borde {
            return 0.0;
        }
        let i = ((y * self.e) as usize).min(self.h - 1) * self.w + ((x * self.e) as usize).min(self.w - 1);
        let tan = (1.0 - coseno * coseno).max(0.0).sqrt() / coseno.max(0.1);
        let tol = 0.01 + 3.0 * c.z / (v.k.fx * self.e) * tan;
        if c.z > self.min[i] + tol {
            // Hundido junto a algo más cercano: solo si es lo que se ve en ese mismo píxel, y como último recurso. Sin esto, lo que
            // asoma por un agujero se quedaba con el color de vértice.
            if reverso && c.z < self.z[i] + 0.002 + c.z / (v.k.fx * self.e) * tan { 0.02 } else { 0.0 }
        } else if self.max[i] > c.z + tol + 0.02 {
            0.5
        } else {
            1.0
        }
    }
}

/// Separación entre una cara y su reverso (m): que ningún visor dude cuál está delante.
const GROSOR: f32 = 0.0006;
/// Píxeles (de fotos de 640) en los que se tiene que ver un revés, sumando todas, para darle reverso.
const PIXELES_MIN: f32 = 3.0;

/// Malla con los reversos al final, y qué fotos ven cada uno (foto, píxeles).
struct Reversos {
    malla: Mesh,
    ven: Vec<Vec<(u16, f32)>>,
}

/// Añade un reverso propio a las caras cuyo revés se ve en al menos dos fotos.
///
/// En lo fino (la tapa de un portátil, un monitor) la malla tiene una sola hoja, o la de atrás tiene agujeros por los que se ve el
/// revés de la de delante, pintado con lo que hay delante: el fondo de pantalla en la espalda del monitor. Esas caras son buenas y
/// quitarlas abriría un agujero; con reverso, cada lado se pinta con las fotos que lo ven. Se mira píxel a píxel: una cara grande
/// puede asomar solo en parte.
fn con_reverso(malla: &Mesh, vistas: &[Vista], poses: &[Pose]) -> Option<Reversos> {
    let p: Vec<Vec3> = malla.positions.iter().map(|p| Vec3::from(*p)).collect();
    let nf = malla.indices.len() / 3;
    let cara: Vec<Vec3> = malla.indices.chunks_exact(3).map(|t| normal_cara(&p, t)).collect();
    let esferas = crate::notas::trocea(&malla.positions, &malla.indices);
    let ven: Vec<Vec<(u32, u32)>> = vistas.par_iter().zip(poses).map(|(v, pose)| {
        let e = ANCHO_Z / v.w;
        let (w, h) = (ANCHO_Z as usize, (v.h * e).ceil() as usize);
        let c2w = (glam::Mat4::from_translation(pose.t) * glam::Mat4::from_mat3(pose.r)).inverse();
        let mapa = crate::notas::dibuja_trozos(&malla.positions, &malla.indices, Some(&esferas), c2w, v.k.scaled(e, e), w, h);
        let ojo = pose.centro();
        let mut n: FxHashMap<u32, u32> = FxHashMap::default();
        for &f in mapa.cara.iter().filter(|f| **f != u32::MAX) {
            let d = ojo - p[malla.indices[f as usize * 3] as usize];
            // De canto no se distingue qué lado se ve.
            if cara[f as usize].dot(d) < -0.05 * cara[f as usize].length() * d.length() {
                *n.entry(f).or_default() += 1;
            }
        }
        n.into_iter().collect()
    }).collect();
    let mut por_cara: Vec<Vec<(u16, f32)>> = vec![Vec::new(); nf];
    for (i, l) in ven.into_iter().enumerate() {
        l.into_iter().for_each(|(f, n)| por_cara[f as usize].push((i as u16, n as f32)));
    }
    let lleva: Vec<bool> = por_cara.iter().map(|l| l.len() >= 2 && l.iter().map(|x| x.1).sum::<f32>() >= PIXELES_MIN).collect();
    if !lleva.contains(&true) {
        return None;
    }
    let mut n = vec![Vec3::ZERO; p.len()];
    malla.indices.chunks_exact(3).for_each(|t| { let v = normal_cara(&p, t); t.iter().for_each(|&i| n[i as usize] += v) });
    let mut o = Mesh { normals: Vec::new(), ..malla.clone() };
    let mut copia = vec![u32::MAX; p.len()];
    for (_, t) in malla.indices.chunks_exact(3).enumerate().filter(|(f, _)| lleva[*f]) {
        let q = [t[0], t[2], t[1]].map(|i| {
            let i = i as usize;
            if copia[i] == u32::MAX {
                copia[i] = o.positions.len() as u32;
                o.positions.push((p[i] - n[i].normalize_or_zero() * GROSOR).to_array());
                if malla.colors.len() == p.len() {
                    o.colors.push(malla.colors[i]);
                }
            }
            copia[i]
        });
        o.indices.extend(q);
    }
    let ven = por_cara.into_iter().zip(&lleva).filter(|x| *x.1).map(|x| x.0).collect();
    Some(Reversos { malla: o, ven })
}

/// ¿Se fundió sin fotos? Entonces no trae colores, o todos iguales.
fn sin_color(m: &Mesh) -> bool {
    m.colors.len() != m.positions.len() || m.colors.iter().all(|c| *c == m.colors[0])
}

/// Colores de vértice con los de los reversos (desde `desde`) sacados de las fotos que los pintan y extendidos por la malla. Donde no
/// llega ninguno, gris neutro del conjunto. Si la malla no trae color, todos: si no, lo que se queda sin foto sale negro.
fn colores_del_reverso(m: &Mesh, desde: usize, fina: &Fina, et: &[u16], vistas: &[Vista], poses: &[Pose], ganancia: &[[f32; 3]]) -> Vec<[u8; 3]> {
    let sin = sin_color(m);
    let desde = if sin { 0 } else { desde };
    let mut col = if sin { vec![[0u8; 3]; m.positions.len()] } else { m.colors.clone() };
    let mut c: Vec<Option<Vec3>> = vec![None; m.positions.len()];
    let mut suma = vec![(Vec3::ZERO, 0f32); m.positions.len()];
    for (f, t) in fina.t.iter().enumerate().filter(|(f, _)| et[*f] != SIN && fina.t[*f].iter().any(|&i| i as usize >= desde)) {
        let i = et[f] as usize;
        for &v in t.iter().filter(|&&v| (desde..m.positions.len()).contains(&(v as usize))) {
            if let Some(x) = mini(&vistas[i], &poses[i], fina.p[v as usize]) {
                let q = &mut suma[v as usize];
                *q = (q.0 + Vec3::from(x) * Vec3::from(ganancia[i]), q.1 + 1.0);
            }
        }
    }
    suma.iter().enumerate().filter(|x| x.1.1 > 0.0).for_each(|(i, s)| c[i] = Some(s.0 / s.1));
    let hay: Vec<Vec3> = c.iter().flatten().copied().collect();
    let medio = hay.iter().sum::<Vec3>() / hay.len().max(1) as f32;
    let caras: Vec<&[u32]> = m.indices.chunks_exact(3).filter(|t| t[0] as usize >= desde).collect();
    for _ in 0..60 {
        let mut nuevo: FxHashMap<usize, (Vec3, f32)> = FxHashMap::default();
        for t in &caras {
            for k in 0..3 {
                let (a, b) = (t[k] as usize, t[(k + 1) % 3] as usize);
                for (x, y) in [(a, b), (b, a)] {
                    if let (None, Some(v)) = (c[x], c[y]) {
                        let q = nuevo.entry(x).or_insert((Vec3::ZERO, 0.0));
                        *q = (q.0 + v, q.1 + 1.0);
                    }
                }
            }
        }
        if nuevo.is_empty() {
            break;
        }
        nuevo.into_iter().for_each(|(i, s)| c[i] = Some(s.0 / s.1));
    }
    for i in desde..col.len() {
        col[i] = c[i].unwrap_or(Vec3::splat(medio.element_sum() / 3.0)).to_array().map(|x| x.clamp(0.0, 255.0) as u8);
    }
    col
}

/// Malla subdividida: las caras grandes de una malla simplificada no caben en una sola foto. Solo se usa para
/// elegir y pintar; la que se exporta es la original.
struct Fina {
    p: Vec<Vec3>,
    n: Vec<Vec3>,
    t: Vec<[u32; 3]>,
    /// Cara de la malla de entrada.
    padre: Vec<u32>,
    area: Vec<f32>,
}

impl Fina {
    fn nueva(m: &Mesh) -> Self {
        let mut p: Vec<Vec3> = m.positions.iter().map(|p| Vec3::from(*p)).collect();
        let mut t: Vec<[u32; 3]> = m.indices.chunks_exact(3).map(|t| [t[0], t[1], t[2]]).collect();
        let mut padre: Vec<u32> = (0..t.len() as u32).collect();
        let area: f32 = t.iter().map(|t| normal_cara(&p, t).length() * 0.5).filter(|a| a.is_finite()).sum();
        let largo = (area / 250_000.0 * 2.3).sqrt().max(0.02);
        for _ in 0..16 {
            let mut medio: FxHashMap<(u32, u32), u32> = FxHashMap::default();
            let (mut t2, mut padre2) = (Vec::with_capacity(t.len()), Vec::with_capacity(t.len()));
            for (q, &f) in t.iter().zip(&padre) {
                let mut parte = |a: u32, b: u32| {
                    ((p[a as usize] - p[b as usize]).length() > largo).then(|| {
                        *medio.entry((a.min(b), a.max(b))).or_insert_with(|| {
                            p.push((p[a as usize] + p[b as usize]) * 0.5);
                            p.len() as u32 - 1
                        })
                    })
                };
                let [a, b, c] = *q;
                let nuevas: Vec<[u32; 3]> = match (parte(a, b), parte(b, c), parte(c, a)) {
                    (None, None, None) => vec![[a, b, c]],
                    (Some(x), Some(y), Some(z)) => vec![[a, x, z], [x, b, y], [z, y, c], [x, y, z]],
                    (Some(x), None, None) => vec![[a, x, c], [x, b, c]],
                    (None, Some(y), None) => vec![[a, b, y], [a, y, c]],
                    (None, None, Some(z)) => vec![[a, b, z], [z, b, c]],
                    (Some(x), Some(y), None) => vec![[x, b, y], [a, x, y], [a, y, c]],
                    (None, Some(y), Some(z)) => vec![[z, y, c], [a, b, y], [a, y, z]],
                    (Some(x), None, Some(z)) => vec![[a, x, z], [x, b, c], [x, c, z]],
                };
                padre2.extend(nuevas.iter().map(|_| f));
                t2.extend(nuevas);
            }
            let fin = t2.len() == t.len();
            (t, padre) = (t2, padre2);
            if fin {
                break;
            }
        }
        let mut n = vec![Vec3::ZERO; p.len()];
        let mut area = Vec::with_capacity(t.len());
        for q in &t {
            let v = normal_cara(&p, q);
            area.push(v.length() * 0.5);
            q.iter().for_each(|&i| n[i as usize] += v);
        }
        n.iter_mut().for_each(|v| *v = v.normalize_or_zero());
        Self { p, n, t, padre, area }
    }

    fn centro(&self, f: usize) -> Vec3 {
        self.t[f].iter().map(|&i| self.p[i as usize]).sum::<Vec3>() / 3.0
    }

    /// Normal suave en el centro de la cara.
    fn normal(&self, f: usize) -> Vec3 {
        self.t[f].iter().map(|&i| self.n[i as usize]).sum::<Vec3>().normalize_or_zero()
    }
}

/// Lo que vale un píxel de la ultra gran angular frente a uno de la principal: su óptica resuelve menos y su color es de otro sensor. Pinta donde la
/// principal no llega, o llega muy de lado o de lejos.
const ULTRA: f32 = 0.5;

/// Resolución útil sobre la superficie (px/m) en la dirección más escorzada, descontando el desenfoque.
fn calidad(v: &Vista, c: Vec3, coseno: f32) -> f32 {
    v.k.fx / c.z * coseno / (1.0 + (v.borroso / 0.7).powi(2)).sqrt() * if v.ultra { ULTRA } else { 1.0 }
}

/// Muestras repartidas por área y qué fotos ven cada una.
fn muestras(m: &Fina, n: usize) -> (Vec<Vec3>, Vec<Vec3>) {
    let total: f32 = m.area.iter().sum();
    let paso = total / n as f32;
    let (mut p, mut q) = (Vec::with_capacity(n), Vec::with_capacity(n));
    let (mut acum, mut s) = (0.0f32, 0x9E37_79B9u32);
    let mut azar = || {
        s ^= s << 13;
        s ^= s >> 17;
        s ^= s << 5;
        s as f32 / u32::MAX as f32
    };
    for f in 0..m.t.len() {
        acum += m.area[f];
        while acum >= paso {
            acum -= paso;
            let (a, b) = (azar().sqrt(), azar());
            let [i, j, k] = m.t[f].map(|i| m.p[i as usize]);
            p.push(i * (1.0 - a) + j * (a * (1.0 - b)) + k * (a * b));
            q.push(m.normal(f));
        }
    }
    (p, q)
}

fn coseno(pose: &Pose, n: Vec3, c: Vec3) -> f32 {
    -(pose.r * n).dot(c) / c.length().max(1e-6)
}

/// Escorzo mínimo admitido: por debajo (unos 78°) la foto no aporta detalle.
const COS_MIN: f32 = 0.2;

fn ve(vistas: &[Vista], poses: &[Pose], fina: &Fina, p: &[Vec3], n: &[Vec3]) -> Vec<Vistas> {
    vistas
        .par_iter()
        .zip(poses)
        .map(|(v, pose)| {
            let z = Profundidad::nueva(v, pose, fina);
            let mut out = Vistas { muestras: Vec::new(), pesos: Vec::new() };
            for i in 0..p.len() {
                let c = pose.a_camara(p[i]);
                let cs = coseno(pose, n[i], c);
                if c.z > 0.05 && cs > COS_MIN && z.visible(v, c, cs, false) == 1.0 {
                    out.muestras.push(i as u32);
                    out.pesos.push((calidad(v, c, cs) / 1000.0).powi(2));
                }
            }
            out
        })
        .collect()
}

fn mini(v: &Vista, pose: &Pose, p: Vec3) -> Option<[f32; 3]> {
    let (x, y) = v.k.project(pose.a_camara(p))?;
    (x > 0.0 && y > 0.0 && x < v.w && y < v.h).then(|| [0, 1, 2].map(|c| v.mini[c].lee(x * v.em, y * v.em)))
}

/// Ganancia por foto y canal: mínimos cuadrados alternos sobre las muestras compartidas, en logaritmos.
fn exposicion(vistas: &[Vista], poses: &[Pose], p: &[Vec3], ven: &[Vistas]) -> Vec<[f32; 3]> {
    let datos: Vec<Vec<(u32, [f32; 3])>> = (0..vistas.len())
        .into_par_iter()
        .map(|i| {
            ven[i].muestras.iter().step_by(4)
                .filter_map(|&m| Some((m, mini(&vistas[i], &poses[i], p[m as usize])?)))
                .filter(|(_, c)| c.iter().all(|&x| x > 12.0 && x < 243.0))
                .map(|(m, c)| (m, c.map(f32::ln)))
                .collect()
        })
        .collect();
    let mut g = vec![[0.0f32; 3]; vistas.len()];
    for _ in 0..60 {
        let (mut s, mut n) = (vec![[0.0f32; 3]; p.len()], vec![0.0f32; p.len()]);
        for (d, g) in datos.iter().zip(&g) {
            for (m, c) in d {
                n[*m as usize] += 1.0;
                (0..3).for_each(|k| s[*m as usize][k] += c[k] + g[k]);
            }
        }
        for (d, g) in datos.iter().zip(&mut g) {
            for k in 0..3 {
                let (mut a, mut b) = (0.0, 20.0); // 20 muestras a favor de no tocar nada
                for (m, c) in d {
                    let m = *m as usize;
                    if n[m] > 1.0 {
                        // Residuo contra la media de las otras, con peso robusto (reflejos).
                        let r = (s[m][k] - c[k] - g[k]) / (n[m] - 1.0) - c[k];
                        let w = 0.1 / (r - g[k]).abs().max(0.1);
                        a += w * r;
                        b += w;
                    }
                }
                g[k] = (a / b).clamp(-0.7, 0.7);
            }
        }
    }
    // El conjunto no debe aclararse ni oscurecerse. Con dos cámaras manda el color de la principal.
    let mandan: Vec<usize> = { let p: Vec<usize> = (0..g.len()).filter(|&i| !vistas[i].ultra).collect(); if p.is_empty() { (0..g.len()).collect() } else { p } };
    for k in 0..3 {
        let m = mandan.iter().map(|&i| g[i][k]).sum::<f32>() / mandan.len() as f32;
        g.iter_mut().for_each(|g| g[k] -= m);
    }
    g.into_iter().map(|g| g.map(f32::exp)).collect()
}

/// Fotos oscuras: apuntando a una pantalla encendida, el iPhone baja la exposición y todo lo demás queda casi negro. Se decide con las fotos enteras, no con el
/// modelo (un objeto negro bien expuesto se queda negro), y con una curva que no quema las luces.
fn curva_clara(vistas: &[Vista]) -> Option<[u8; 256]> {
    // Con dos cámaras, según la principal: es la que da el color.
    let hay = vistas.iter().any(|v| !v.ultra);
    let mut medianas: Vec<f32> = vistas.iter().filter(|v| !hay || !v.ultra).filter_map(|v| {
        let mut l: Vec<f32> = v.mini[1].d.iter().step_by(7).map(|&x| x as f32).collect();
        let m = l.len() / 2;
        (!l.is_empty()).then(|| *l.select_nth_unstable_by(m, f32::total_cmp).1)
    }).collect();
    if medianas.is_empty() {
        return None;
    }
    let m = medianas.len() / 2;
    let foto = *medianas.select_nth_unstable_by(m, f32::total_cmp).1;
    let g = exponente(foto);
    (g < 1.0).then(|| std::array::from_fn(|i| ((i as f32 / 255.0).powf(g) * 255.0).round() as u8))
}

/// Cuánto se aclara una captura según la mediana de sus fotos: del todo hasta 25 (casi negras), nada desde 45 (una sala oscura es oscura: el modelo ha
/// de parecerse a las fotos), y en medio poco a poco.
fn exponente(foto: f32) -> f32 {
    let t = ((45.0 - foto) / 20.0).clamp(0.0, 1.0);
    let entero = ((95.0f32 / 255.0).ln() / (foto.max(4.0) / 255.0).ln()).max(0.6);
    1.0 + t * t * (3.0 - 2.0 * t) * (entero - 1.0)
}

/// Mejores fotos de cada cara: (foto, calidad), de mejor a peor.
type Candidatas = Vec<[(u16, f32); K]>;

fn candidatas(vistas: &[Vista], poses: &[Pose], ganancia: &[[f32; 3]], m: &Fina, desde: usize, sigue: &dyn Fn(f32) -> bool) -> Option<Candidatas> {
    let vacia = (SIN, 0.0f32, 0.0f32);
    let mut top = vec![[vacia; K]; m.t.len()];
    let ids: Vec<usize> = (0..vistas.len()).collect();
    for lote in ids.chunks(8) {
        if !sigue(lote[0] as f32 / ids.len() as f32) { return None }
        let nuevas: Vec<Vec<(u32, f32, f32)>> = lote
            .par_iter()
            .map(|&i| {
                let (v, pose) = (&vistas[i], &poses[i]);
                let z = Profundidad::nueva(v, pose, m);
                let mut out = Vec::new();
                for f in 0..m.t.len() {
                    let x = m.centro(f);
                    let c = pose.a_camara(x);
                    let reverso = m.padre[f] as usize >= desde;
                    let mut cs = coseno(pose, m.normal(f), c);
                    if cs < COS_MIN && reverso {
                        // En lo muy accidentado la normal suavizada puede mirar a otro lado que la cara.
                        cs = coseno(pose, normal_cara(&m.p, &m.t[f]).normalize_or_zero(), c).min(COS_MIN * 1.01);
                    }
                    if c.z < 0.05 || cs < COS_MIN {
                        continue;
                    }
                    let centro = z.visible(v, c, cs, reverso);
                    let mut vis = m.t[f].iter().map(|&i| z.visible(v, pose.a_camara(m.p[i as usize]), cs, reverso)).fold(centro, f32::min);
                    // Se ve la cara pero le tapan una esquina: último recurso, mejor que el color de vértice.
                    if reverso && centro > 0.0 {
                        vis = vis.max(0.02);
                    }
                    if vis > 0.0 {
                        let col = mini(v, pose, x).map_or(0.0, |c| (0..3).map(|k| c[k] * ganancia[i][k]).sum::<f32>() / 3.0);
                        out.push((f as u32, calidad(v, c, cs) * vis, col));
                    }
                }
                out
            })
            .collect();
        for (&i, l) in lote.iter().zip(nuevas) {
            for (f, q, col) in l {
                let t = &mut top[f as usize];
                if q > t[K - 1].1 {
                    t[K - 1] = (i as u16, q, col);
                    t.sort_unstable_by(|a, b| b.1.total_cmp(&a.1));
                }
            }
        }
    }
    Some(top.into_par_iter()
        .map(|t| {
            // Quien discrepa de la mediana lleva un reflejo o algo que pasó por delante.
            let n = t.iter().filter(|c| c.0 != SIN).count();
            let mut l: Vec<f32> = t[..n].iter().map(|c| c.2).collect();
            l.sort_unstable_by(f32::total_cmp);
            let mut o = t.map(|c| (c.0, c.1));
            if n >= 4 {
                for (o, c) in o.iter_mut().zip(&t[..n]) {
                    o.1 *= (-0.5 * ((c.2 - l[n / 2]) / 40.0).powi(2)).exp().max(0.05);
                }
                o[..n].sort_unstable_by(|a, b| b.1.total_cmp(&a.1));
            }
            o
        })
        .collect())
}

/// Una foto por cara: coste de calidad por área más coste de frontera por longitud (Potts), con propagación
/// de creencias.
fn etiqueta(cand: &Candidatas, m: &Fina, suavidad: f32, sigue: &dyn Fn() -> bool) -> Option<Vec<u16>> {
    let plano: Vec<u32> = m.t.iter().flatten().copied().collect();
    let vec = vecinas(&plano);
    let lado = |f: usize, e: usize| (m.p[m.t[f][e] as usize] - m.p[m.t[f][(e + 1) % 3] as usize]).length() * suavidad;
    let coste = |f: usize| -> [f32; K] {
        let c = &cand[f];
        std::array::from_fn(|k| if c[k].0 == SIN { f32::INFINITY } else { m.area[f] * (c[0].1 / c[k].1).log2().min(4.0) })
    };
    // msg[f][e][k]: lo que la vecina por la arista e opina de que f lleve su candidata k.
    let mut msg = vec![[[0.0f32; K]; 3]; m.t.len()];
    let creencia = |f: usize, msg: &[[[f32; K]; 3]]| -> [f32; K] {
        let mut b = coste(f);
        msg[f].iter().for_each(|x| (0..K).for_each(|k| b[k] += x[k]));
        b
    };
    // Una cara recalcula lo que recibe solo si alguna vecina ha recibido algo distinto en la vuelta anterior: si no, saldría lo mismo.
    let mut viva = vec![true; m.t.len()];
    for vuelta_n in 0..80 {
        if vuelta_n % 4 == 0 && !sigue() { return None }
        let nuevas: Vec<(u32, [[f32; K]; 3])> = (0..m.t.len())
            .into_par_iter()
            .filter(|&f| cand[f][0].0 != SIN && (viva[f] || vec[f].iter().any(|&g| g != u32::MAX && viva[g as usize])))
            .map(|f| {
                (f as u32, std::array::from_fn(|e| {
                    let g = vec[f][e] as usize;
                    if vec[f][e] == u32::MAX || cand[g][0].0 == SIN {
                        return [0.0; K];
                    }
                    let vuelta = vec[g].iter().position(|&x| x == f as u32).unwrap_or(0);
                    let bel = creencia(g, &msg);
                    let h: [f32; K] = std::array::from_fn(|k| bel[k] - msg[g][vuelta][k]);
                    let min = h.iter().copied().fold(f32::INFINITY, f32::min);
                    let s = lado(f, e);
                    std::array::from_fn(|k| {
                        let id = cand[f][k].0;
                        let mismo = (0..K).find(|&j| cand[g][j].0 == id && id != SIN).map_or(f32::INFINITY, |j| h[j]);
                        let nuevo = (mismo - min).min(s);
                        0.5 * (nuevo + msg[f][e][k])
                    })
                }))
            })
            .collect();
        viva.par_iter_mut().for_each(|v| *v = false);
        let mut cambian = 0usize;
        for (f, n) in nuevas {
            let viejo = &mut msg[f as usize];
            // Lo que no llega a una diezmilésima de lo que cuesta su frontera no decide nada.
            let tol = 1e-4 * lado(f as usize, 0);
            if viejo.iter().flatten().zip(n.iter().flatten()).any(|(a, b)| (a - b).abs() > tol) { viva[f as usize] = true; cambian += 1 }
            *viejo = n;
        }
        if cambian == 0 { break }
    }
    Some((0..m.t.len())
        .into_par_iter()
        .map(|f| {
            let b = creencia(f, &msg);
            (0..K).filter(|&k| cand[f][k].0 != SIN).min_by(|&i, &j| b[i].total_cmp(&b[j])).map_or(SIN, |k| cand[f][k].0)
        })
        .collect())
}

/// Lo que aporta una foto a una cara fina: peso y corrección de color en cada vértice.
struct Aporte {
    foto: u16,
    peso: [f32; 3],
    var: [u32; 3],
}

/// Los aportes de cada cara, seguidos: una lista aparte por cara, con millones, ocupa el triple.
struct Aportes {
    inicio: Vec<u32>,
    todos: Vec<Aporte>,
}

impl std::ops::Index<usize> for Aportes {
    type Output = [Aporte];
    fn index(&self, f: usize) -> &[Aporte] {
        &self.todos[self.inicio[f] as usize..self.inicio[f + 1] as usize]
    }
}

fn aportes(m: &Fina, etiquetas: &[u16], cand: &Candidatas) -> (Aportes, Vec<(u32, u16)>) {
    let mut en_vertice: Vec<Vec<(u16, f32)>> = vec![Vec::new(); m.p.len()];
    for (f, t) in m.t.iter().enumerate().filter(|(f, _)| etiquetas[*f] != SIN) {
        for &v in t {
            let l = &mut en_vertice[v as usize];
            match l.iter_mut().find(|x| x.0 == etiquetas[f]) {
                Some(x) => x.1 += m.area[f],
                None => l.push((etiquetas[f], m.area[f])),
            }
        }
    }
    for l in &mut en_vertice {
        let s: f32 = l.iter().map(|x| x.1).sum();
        l.iter_mut().for_each(|x| x.1 /= s.max(1e-20));
    }
    let mut ids: FxHashMap<(u32, u16), u32> = FxHashMap::default();
    let mut vars = Vec::new();
    let mut ap = Aportes { inicio: Vec::with_capacity(m.t.len() + 1), todos: Vec::with_capacity(m.t.len()) };
    ap.inicio.push(0);
    let mut fotos: Vec<u16> = Vec::new();
    for f in 0..m.t.len() {
        fotos.clear();
        fotos.extend(m.t[f].iter().flat_map(|&v| en_vertice[v as usize].iter().map(|x| x.0)));
        fotos.sort_unstable();
        fotos.dedup();
        fotos.retain(|&i| etiquetas[f] != SIN && cand[f].iter().any(|c| c.0 == i));
        ap.todos.extend(fotos.iter().map(|&foto| Aporte {
            foto,
            peso: m.t[f].map(|v| en_vertice[v as usize].iter().find(|x| x.0 == foto).map_or(0.0, |x| x.1)),
            var: m.t[f].map(|v| {
                *ids.entry((v, foto)).or_insert_with(|| {
                    vars.push((v, foto));
                    vars.len() as u32 - 1
                })
            }),
        }));
        ap.inicio.push(ap.todos.len() as u32);
    }
    ap.todos.shrink_to_fit();
    (ap, vars)
}

/// Diferencia de color (de 255) hasta la que una costura se iguala.
const SALTO_MAX: f32 = 45.0;

/// Corrección aditiva por vértice y foto que cierra el salto de color en las fronteras y varía despacio
/// lejos de ellas (como el nivelado global de MVS-Texturing).
fn nivela(m: &Fina, ap: &Aportes, vars: &[(u32, u16)], color: impl Fn(u32, u16) -> Option<[f32; 3]> + Sync) -> Vec<[f32; 3]> {
    let c: Vec<Option<[f32; 3]>> = vars.par_iter().map(|&(v, i)| color(v, i)).collect();
    // Enlaces de cada incógnita, seguidos: el bit alto es «al otro lado de una costura». Una lista por incógnita, con millones, ocuparía el triple.
    const COSTURA: u32 = 1 << 31;
    let mut orden: Vec<u32> = (0..vars.len() as u32).collect();
    orden.par_sort_unstable_by_key(|&i| vars[i as usize].0);
    let recorre = |f: &mut dyn FnMut(u32, u32)| {
        for a in &ap.todos {
            for k in 0..3 {
                let (i, j) = (a.var[k], a.var[(k + 1) % 3]);
                f(i, j);
                f(j, i);
            }
        }
        for l in orden.chunk_by(|a, b| vars[*a as usize].0 == vars[*b as usize].0) {
            for &i in l {
                for &j in l {
                    // Un salto grande no es exposición: son dos superficies distintas (la pantalla y la espalda de un monitor, que se tocan en
                    // el canto) o una foto que ahí ve otra cosa. Igualarlas teñiría una con el color de la otra.
                    let salto = |a: [f32; 3], b: [f32; 3]| (0..3).map(|k| (a[k] - b[k]).abs()).fold(0.0, f32::max);
                    if i != j && c[i as usize].zip(c[j as usize]).is_some_and(|(a, b)| salto(a, b) < SALTO_MAX) {
                        f(i, j | COSTURA);
                    }
                }
            }
        }
    };
    let mut inicio = vec![0u32; vars.len() + 1];
    recorre(&mut |i, _| inicio[i as usize + 1] += 1);
    for i in 0..vars.len() { inicio[i + 1] += inicio[i] }
    let mut sitio = inicio.clone();
    let mut enlaces = vec![0u32; inicio[vars.len()] as usize];
    recorre(&mut |i, j| { enlaces[sitio[i as usize] as usize] = j; sitio[i as usize] += 1 });
    // Sin repetidos; `sitio` queda en el final de cada lista.
    for i in 0..vars.len() {
        let (a, b) = (inicio[i] as usize, inicio[i + 1] as usize);
        enlaces[a..b].sort_unstable();
        let mut n = a;
        for q in a..b { if q == a || enlaces[q] != enlaces[n - 1] { enlaces[n] = enlaces[q]; n += 1 } }
        sitio[i] = n as u32;
    }
    let mut g = vec![[0.0f32; 3]; vars.len()];
    for _ in 0..150 {
        let mut mayor = 0.0f32;
        for i in 0..vars.len() {
            let (mut s, mut w) = ([0.0f32; 3], 0.002f32);
            for &e in &enlaces[inicio[i] as usize..sitio[i] as usize] {
                let (j, costura) = ((e & !COSTURA) as usize, e & COSTURA != 0);
                let p = if costura { 3.0 } else { 1.0 };
                w += p;
                for k in 0..3 {
                    let salto = if costura { c[j].unwrap()[k] - c[i].unwrap()[k] } else { 0.0 };
                    s[k] += p * (g[j][k] + salto.clamp(-40.0, 40.0));
                }
            }
            for k in 0..3 {
                let d = 1.5 * (s[k] / w - g[i][k]);
                mayor = mayor.max(d.abs());
                g[i][k] += d;
            }
        }
        // Una centésima de nivel ya no se ve.
        if mayor < 0.01 { break }
    }
    g.iter_mut().flatten().for_each(|x| *x = x.clamp(-50.0, 50.0));
    g
}

/// Catmull-Rom: conserva la nitidez que la bilineal pierde.
pub(crate) fn bicubica(img: &Imagen, u: f32, v: f32) -> [f32; 3] {
    let (x, y) = (u - 0.5, v - 0.5);
    let (i, j) = (x.floor(), y.floor());
    let pesos = |t: f32| {
        let (t2, t3) = (t * t, t * t * t);
        [-0.5 * t3 + t2 - 0.5 * t, 1.5 * t3 - 2.5 * t2 + 1.0, -1.5 * t3 + 2.0 * t2 + 0.5 * t, 0.5 * t3 - 0.5 * t2]
    };
    let (px, py) = (pesos(x - i), pesos(y - j));
    let mut o = [0.0; 3];
    for (b, wy) in py.iter().enumerate() {
        let yy = (j as isize + b as isize - 1).clamp(0, img.h as isize - 1) as usize;
        for (a, wx) in px.iter().enumerate() {
            let xx = (i as isize + a as isize - 1).clamp(0, img.w as isize - 1) as usize;
            let q = (yy * img.w + xx) * 3;
            (0..3).for_each(|k| o[k] += wx * wy * img.rgb[q + k] as f32);
        }
    }
    o
}

pub(crate) fn bilineal(img: &Imagen, u: f32, v: f32) -> [f32; 3] {
    let x = (u - 0.5).clamp(0.0, img.w as f32 - 1.001);
    let y = (v - 0.5).clamp(0.0, img.h as f32 - 1.001);
    let (i, j) = (x as usize, y as usize);
    let (fx, fy) = (x - i as f32, y - j as f32);
    let q = (j * img.w + i) * 3;
    let s = img.w * 3;
    [0, 1, 2].map(|k| {
        let g = |o: usize| img.rgb[q + o + k] as f32;
        (g(0) * (1.0 - fx) + g(3) * fx) * (1.0 - fy) + (g(s) * (1.0 - fx) + g(s + 3) * fx) * fy
    })
}

/// Densidad que merece cada trozo: la de sus fotos, menos donde la foto es lisa (una pared blanca no necesita
/// 4 píxeles por milímetro).
fn densidades<'a>(trozos: &mut [Trozo], hijas: &(dyn Fn(usize) -> &'a [u32] + Sync), m: &Fina, et: &[u16], vistas: &[Vista], poses: &[Pose], detalle: f32) {
    trozos.par_iter_mut().for_each(|t| {
        let mut d: Vec<(f32, f32)> = Vec::new();
        let (mut fino, mut medio) = (Vec::new(), Vec::new());
        for &f in t.caras.iter().flat_map(|&c| hijas(c as usize)) {
            let f = f as usize;
            if et[f] == SIN {
                continue;
            }
            let (v, pose) = (&vistas[et[f] as usize], &poses[et[f] as usize]);
            d.push((v.k.fx / pose.a_camara(m.centro(f)).z, m.area[f]));
            let [a, b, c] = m.t[f].map(|i| m.p[i as usize]);
            let (mut x0, mut x1) = (0.0f32, 0.0f32);
            for (i, j) in [(0.33, 0.33), (0.1, 0.1), (0.8, 0.1), (0.1, 0.8), (0.45, 0.1), (0.1, 0.45), (0.45, 0.45), (0.2, 0.5), (0.6, 0.2)] {
                if let Some((x, y)) = v.k.project(pose.a_camara(a + (b - a) * i + (c - a) * j)) {
                    let l = [0, 1, 2].map(|n| v.piramide.get(n).map_or(0.0, |g| g.lee(x * v.e / (1 << n) as f32, y * v.e / (1 << n) as f32)));
                    x0 = x0.max((l[0] - l[1]).abs());
                    x1 = x1.max((l[1] - l[2]).abs());
                }
            }
            fino.push(x0);
            medio.push(x1);
        }
        if d.is_empty() {
            t.densidad = 100.0; // solo color de vértice: 1 cm
            return;
        }
        d.sort_unstable_by(|a, b| a.0.total_cmp(&b.0));
        let total: f32 = d.iter().map(|x| x.1).sum();
        let mut s = 0.0;
        t.densidad = d.iter().find(|x| { s += x.1; s >= 0.8 * total }).unwrap_or(d.last().unwrap()).0 * detalle;
        let p = |v: &mut Vec<f32>| { v.sort_unstable_by(f32::total_cmp); v[(v.len() * 49 / 50).min(v.len() - 1)] };
        if p(&mut fino) < 5.0 {
            t.densidad *= if p(&mut medio) < 5.0 { 0.25 } else { 0.5 };
        }
    });
}

/// Rellena los texeles sin pintar con la media de su entorno (evita halos al reducir y aligera el JPEG).
fn rellena(rgb: &mut [u8], lleno: &mut [bool], w: usize, h: usize) {
    if w < 2 || h < 2 || lleno.iter().all(|&x| x) {
        return;
    }
    let (w2, h2) = (w.div_ceil(2), h.div_ceil(2));
    let (mut r2, mut l2) = (vec![0u8; w2 * h2 * 3], vec![false; w2 * h2]);
    r2.par_chunks_mut(w2 * 3).zip(l2.par_chunks_mut(w2)).enumerate().for_each(|(y, (r, l))| {
        for x in 0..w2 {
            let (mut s, mut n) = ([0u32; 3], 0);
            for (i, j) in [(0, 0), (1, 0), (0, 1), (1, 1)] {
                let (a, b) = (2 * x + i, 2 * y + j);
                if a < w && b < h && lleno[b * w + a] {
                    (0..3).for_each(|k| s[k] += rgb[(b * w + a) * 3 + k] as u32);
                    n += 1;
                }
            }
            if n > 0 {
                l[x] = true;
                (0..3).for_each(|k| r[x * 3 + k] = (s[k] / n) as u8);
            }
        }
    });
    if !l2.iter().any(|&x| x) {
        return;
    }
    rellena(&mut r2, &mut l2, w2, h2);
    rgb.par_chunks_mut(w * 3).zip(lleno.par_chunks_mut(w)).enumerate().for_each(|(y, (r, l))| {
        for x in 0..w {
            if !l[x] {
                let q = (y / 2 * w2 + x / 2) * 3;
                r[x * 3..x * 3 + 3].copy_from_slice(&r2[q..q + 3]);
                l[x] = true;
            }
        }
    });
}

/// Método anterior ([`crate::alinear_fotos`]), solo para comparar: con poca textura puede empeorar las poses más de 1 cm
/// (docs/coordinacion/alineado.md).
pub fn poses_por_brillo(
    malla: &Mesh,
    fotos: &[Photo],
    lee: &(dyn Fn(usize) -> Result<Imagen, String> + Sync),
    progreso: &(dyn Fn(f32) -> bool + Sync),
) -> Result<Vec<Pose>, String> {
    let nv = malla.positions.len();
    if fotos.is_empty() || malla.indices.is_empty() || malla.indices.iter().any(|&i| i as usize >= nv) || malla.positions.iter().flatten().any(|x| !x.is_finite()) {
        return Err("sin fotos o malla no válida".into());
    }
    let vistas: Vec<Vista> = fotos.par_iter().enumerate().map(|(i, f)| Ok(vista(lee(i)?, f, None))).collect::<Result<_, String>>()?;
    let inicio: Vec<Pose> = fotos.iter().map(|f| f.cam_to_world.inverse()).map(|m| Pose { r: Mat3::from_mat4(m), t: m.w_axis.truncate() }).collect();
    let fina = Fina::nueva(malla);
    let (p, n) = muestras(&fina, 200_000);
    let ven = ve(&vistas, &inicio, &fina, &p, &n);
    let v: Vec<Foto> = vistas.iter().zip(&ven).map(|(v, ven)| Foto { piramide: &v.piramide, k: v.k.scaled(v.e, v.e), vistas: ven }).collect();
    let out = alinea(&p, &v, &inicio, progreso);
    if progreso(1.0) { Ok(out) } else { Err("cancelado".into()) }
}

/// Poses mundo → cámara corregidas para que las fotos coincidan entre sí, sin hacer la textura. Ajuste conjunto con la malla como
/// profundidad: no hace falta el LiDAR de cada foto. Si no mejora en las muestras de control, son las de entrada.
pub fn poses_alineadas(
    malla: &Mesh,
    fotos: &[Photo],
    lee: &(dyn Fn(usize) -> Result<Imagen, String> + Sync),
    progreso: &(dyn Fn(f32) -> bool + Sync),
) -> Result<Vec<Pose>, String> {
    let nv = malla.positions.len();
    if fotos.is_empty() || malla.indices.is_empty() || malla.indices.iter().any(|&i| i as usize >= nv) || malla.positions.iter().flatten().any(|x| !x.is_finite()) {
        return Err("sin fotos o malla no válida".into());
    }
    poses_conjuntas(malla, fotos, lee, &|_| None, progreso).map(|r| r.0)
}

/// Profundidad de una foto: metros (0 = nada), confianza 0–2 (vacía = toda buena), ancho y alto. Mismo encuadre que la foto.
pub type ProfundidadFoto = (Vec<f32>, Vec<u8>, usize, usize);

/// Como [`poses_alineadas`], con el ajuste conjunto de poses y profundidad ([`crate::ajuste_conjunto`]). `prof(i)` da el LiDAR de la
/// foto; con `None` se usa la malla vista desde ella. Devuelve también el informe: si no se ha aplicado, las poses son las de entrada.
pub fn poses_conjuntas(
    malla: &Mesh,
    fotos: &[Photo],
    lee: &(dyn Fn(usize) -> Result<Imagen, String> + Sync),
    prof: &(dyn Fn(usize) -> Option<ProfundidadFoto> + Sync),
    progreso: &(dyn Fn(f32) -> bool + Sync),
) -> Result<(Vec<Pose>, crate::ajuste_conjunto::Informe), String> {
    // De una en una, y sin guardarlas: el ajuste trabaja a 512 px y se queda su propia copia.
    let gris = |i: usize| {
        let (f, img) = (&fotos[i], lee(i)?);
        let k = f.intrinsics.scaled(img.w as f32 / f.width.max(1) as f32, img.h as f32 / f.height.max(1) as f32);
        let (mut g, mut e) = (self::gris(&img), 1.0);
        while g.w > 1400 {
            g = g.mitad();
            e *= 0.5;
        }
        Ok((Cow::Owned(g), k.scaled(e, e)))
    };
    junta(malla, fotos, &gris, prof, progreso)
}

fn junta<'a>(
    malla: &Mesh,
    fotos: &[Photo],
    gris: &(dyn Fn(usize) -> Result<(Cow<'a, Gris>, Intrinsics), String> + Sync),
    prof: &(dyn Fn(usize) -> Option<ProfundidadFoto> + Sync),
    progreso: &(dyn Fn(f32) -> bool + Sync),
) -> Result<(Vec<Pose>, crate::ajuste_conjunto::Informe), String> {
    use crate::ajuste_conjunto::{Ajuste, Foto as FotoJunta, Parametros, Rigida};
    let esferas = crate::notas::trocea(&malla.positions, &malla.indices);
    let nueva = |i: usize| -> Result<FotoJunta, String> {
        let (f, (g, k)) = (&fotos[i], gris(i)?);
        let (d, c, w, h) = prof(i).unwrap_or_else(|| {
            let (w, h) = (256, (256 * g.h).div_ceil(g.w));
            let m = crate::notas::dibuja_trozos(&malla.positions, &malla.indices, Some(&esferas), f.cam_to_world, k.scaled(w as f32 / g.w as f32, h as f32 / g.h as f32), w, h);
            (m.z.iter().map(|z| if z.is_finite() { *z } else { 0.0 }).collect(), Vec::new(), w, h)
        });
        let m = f.cam_to_world.as_dmat4();
        Ok(FotoJunta::nueva(&d, w, h, &c, &g.d, g.w, g.h, k, Rigida { r: glam::DMat3::from_mat4(m), t: m.w_axis.truncate() }))
    };
    let mut a = Ajuste::nuevo(Parametros::default());
    for l in (0..fotos.len()).collect::<Vec<_>>().chunks(crate::esfera::a_la_vez(fotos)) {
        if !progreso(0.0) { return Err("cancelado".into()) }
        l.par_iter().map(|&i| nueva(i)).collect::<Result<Vec<_>, _>>()?.into_iter().for_each(|f| { a.agrega(f); });
    }
    let mut vivo = true;
    let inf = a.resuelve(&mut |x| { vivo = progreso(x); vivo });
    if !vivo {
        return Err("cancelado".into());
    }
    let poses = (0..fotos.len()).map(|i| {
        let p = a.pose(i).unwrap();
        let r = p.r.transpose();
        Pose { r: r.as_mat3(), t: (r * -p.t).as_vec3() }
    }).collect();
    Ok((poses, inf))
}

/// Corrige las poses de `sparse/0/images.txt` con las fotos y la malla, antes de entrenar gaussianas: con la deriva de
/// ARKit (3 mm y 0,1°, simulada) recupera 1,3–1,9 dB de los 3 que se pierden. La primera vez guarda las originales en
/// `images_arkit.txt` y siempre parte de ellas, así que repetirlo no acumula cambios.
/// Devuelve el número de fotos y la corrección media en mm y grados.
pub fn alinea_dataset(dataset: &Path, malla: &Mesh, progreso: &(dyn Fn(f32) -> bool + Sync)) -> Result<(usize, f32, f32), String> {
    let dir = dataset.join("sparse/0");
    let (actual, original) = (dir.join("images.txt"), dir.join("images_arkit.txt"));
    let e = |e: std::io::Error| format!("images.txt: {e}");
    let escribe = |destino: &Path, texto: &str| {
        let t = dir.join("images.tmp"); // si se corta a medias, queda el fichero anterior
        std::fs::write(&t, texto).and_then(|_| std::fs::rename(&t, destino)).map_err(e)
    };
    let texto = std::fs::read_to_string(if original.is_file() { &original } else { &actual }).map_err(e)?;
    let fotos: Vec<Photo> = crate::colmap::read_photos_from(dataset, &texto)?
        .into_iter().filter(|f| dataset.join("images").join(&f.name).is_file()).collect();
    let nuevas = poses_alineadas(malla, &fotos, &|i| lee_jpeg(&dataset.join("images").join(&fotos[i].name)), progreso)?;
    let (mut mm, mut grados, mut por_nombre) = (0.0, 0.0, rustc_hash::FxHashMap::default());
    for (f, p) in fotos.iter().zip(&nuevas) {
        let m = f.cam_to_world.inverse();
        let (d, g) = diferencia(p, &Pose { r: Mat3::from_mat4(m), t: m.w_axis.truncate() });
        if !d.is_finite() || !g.is_finite() {
            return Err("el alineado no ha dado poses válidas".into());
        }
        mm += d * 1000.0 / fotos.len() as f32;
        grados += g.to_degrees() / fotos.len() as f32;
        por_nombre.insert(f.name.as_str(), p);
    }
    let mut out = String::new();
    for l in texto.lines() {
        let c: Vec<&str> = l.split_whitespace().collect();
        let pose = if l.starts_with('#') || c.len() < 10 { None } else { por_nombre.get(c[9..].join(" ").as_str()) };
        match pose {
            Some(p) => {
                let q = glam::Quat::from_mat3(&p.r).normalize();
                out += &format!("{} {} {} {} {} {} {} {} {}", c[0], q.w, q.x, q.y, q.z, p.t.x, p.t.y, p.t.z, c[8..].join(" "));
            }
            None => out += l,
        }
        out.push('\n');
    }
    if !original.is_file() {
        escribe(&original, &texto)?;
    }
    escribe(&actual, &out)?;
    Ok((fotos.len(), mm, grados))
}

/// Texturiza `malla` con las fotos. `lee(i)` devuelve la foto `i` completa (se llama dos o tres veces por foto). Si las hay de las dos cámaras
/// (`uNNNNN` = ultra gran angular), antes se ajustan a la vez las poses, la lente de cada una y el paso entre ellas.
pub fn texturiza(
    malla: &Mesh,
    fotos: &[Photo],
    lee: &(dyn Fn(usize) -> Result<Imagen, String> + Sync),
    op: &Opciones,
    progreso: &(dyn Fn(f32) -> bool + Sync),
) -> Result<(MallaTexturizada, Informe), String> {
    use crate::esfera;
    let ultras = fotos.iter().filter(|f| esfera::ultra(f)).count();
    let valida = !malla.indices.is_empty() && malla.indices.iter().all(|&i| (i as usize) < malla.positions.len());
    if !op.alinear || ultras == 0 || ultras == fotos.len() || !valida { return texturiza_con(malla, fotos, lee, None, op, progreso) }
    if !progreso(0.0) { return Err("cancelado".into()) }
    let (rig, _) = esfera::alinea(fotos, lee, malla, &|x| progreso(0.15 * x))?;
    let rectas: Vec<Photo> = (0..fotos.len()).map(|i| esfera::colocada(&fotos[i], &rig, i)).collect();
    let mut cuanto = (0.0, 0.0);
    for (a, b) in rectas.iter().zip(fotos) {
        let (d, g) = (a.cam_to_world.w_axis.distance(b.cam_to_world.w_axis), (Mat3::from_mat4(a.cam_to_world).transpose() * Mat3::from_mat4(b.cam_to_world)).to_cols_array());
        cuanto.0 += d * 1000.0 / fotos.len() as f32;
        cuanto.1 += ((g[0] + g[4] + g[8] - 1.0) * 0.5).clamp(-1.0, 1.0).acos().to_degrees() / fotos.len() as f32;
    }
    let (m, mut inf) = texturiza_con(malla, &rectas, lee, Some((fotos, &rig)), &Opciones { alinear: false, ..op.clone() }, &|x| progreso(0.15 + 0.85 * x))?;
    (inf.correccion_mm, inf.correccion_grados) = cuanto;
    Ok((m, inf))
}

/// `rig`: las fotos como venían y su ajuste; `fotos` son ya las colocadas.
fn texturiza_con(
    malla: &Mesh,
    fotos: &[Photo],
    lee: &(dyn Fn(usize) -> Result<Imagen, String> + Sync),
    rig: Option<(&[Photo], &crate::esfera::Rig)>,
    op: &Opciones,
    progreso: &(dyn Fn(f32) -> bool + Sync),
) -> Result<(MallaTexturizada, Informe), String> {
    let nv = malla.positions.len();
    if malla.indices.is_empty() || malla.indices.iter().any(|&i| i as usize >= nv) || malla.positions.iter().flatten().any(|x| !x.is_finite()) {
        return Err("malla vacía o no válida".into());
    }
    if fotos.is_empty() || fotos.len() >= SIN as usize {
        return Err("número de fotos no válido".into());
    }
    let sigue = |x: f32| if progreso(x) { Ok(()) } else { Err("cancelado".to_string()) };
    let mut inf = Informe { fotos: fotos.len(), ..Default::default() };
    let mut reloj = Instant::now();
    let mut marca = |i: usize, inf: &mut Informe| {
        inf.tiempos[i] = reloj.elapsed().as_secs_f32();
        reloj = Instant::now();
    };

    sigue(0.0)?;
    let mut vistas: Vec<Vista> = Vec::with_capacity(fotos.len());
    for g in (0..fotos.len()).collect::<Vec<_>>().chunks(crate::esfera::a_la_vez(fotos)) {
        sigue(0.2 * vistas.len() as f32 / fotos.len() as f32)?;
        vistas.extend(g.par_iter().map(|&i| {
            let quita = rig.map(|(antes, rig)| move |img: Imagen| crate::esfera::endereza(&antes[i], img, rig, i).1);
            let lente = rig.zip(quita.as_ref()).map(|((_, rig), q)| { let l = rig.lentes[rig.de[i].1]; ([l.k1 as f32, l.k2 as f32], q as &dyn Fn(Imagen) -> Imagen) });
            Ok(vista(lee(i)?, &fotos[i], lente))
        }).collect::<Result<Vec<_>, String>>()?);
    }
    marca(0, &mut inf);
    sigue(0.2)?;

    let fina = Fina::nueva(malla);
    let mut poses: Vec<Pose> = fotos
        .iter()
        .map(|f| {
            let m = f.cam_to_world.inverse();
            Pose { r: Mat3::from_mat4(m), t: m.w_axis.truncate() }
        })
        .collect();
    let (p, n) = muestras(&fina, 200_000);
    let ven = ve(&vistas, &poses, &fina, &p, &n);
    sigue(0.2)?;
    if op.alinear {
        let nuevas = match op.poses.as_ref().and_then(|p| p.para(fotos)) {
            Some(p) => p,
            None => junta(malla, fotos, &|i| Ok((Cow::Borrowed(&vistas[i].piramide[0]), vistas[i].k.scaled(vistas[i].e, vistas[i].e))), &|_| None, &|x| progreso(0.2 + 0.3 * x))?.0,
        };
        for (a, b) in nuevas.iter().zip(&poses) {
            let (d, g) = diferencia(a, b);
            inf.correccion_mm += d * 1000.0 / fotos.len() as f32;
            inf.correccion_grados += g.to_degrees() / fotos.len() as f32;
        }
        poses = nuevas;
    }
    let ganancia = if op.nivelar { exposicion(&vistas, &poses, &p, &ven) } else { vec![[1.0; 3]; fotos.len()] };
    drop((p, n, ven));
    marca(1, &mut inf);
    sigue(0.5)?;

    let (nv_original, caras_original) = (malla.positions.len(), malla.indices.len() / 3);
    let doble = if op.reverso { con_reverso(malla, &vistas, &poses) } else { None };
    let (malla, fina) = match &doble {
        Some(d) => {
            inf.reversos = d.ven.len();
            (&d.malla, Fina::nueva(&d.malla))
        }
        None => (malla, fina),
    };
    let nv = malla.positions.len();
    let cand = candidatas(&vistas, &poses, &ganancia, &fina, caras_original, &|x| progreso(0.52 + 0.05 * x)).ok_or("cancelado")?;
    let mut cand = cand;
    if let Some(d) = &doble {
        // Un reverso que asoma por un agujero: las fotos donde se ve, aunque su centro quede tapado.
        for (c, &padre) in cand.iter_mut().zip(&fina.padre).filter(|(c, p)| **p as usize >= caras_original && c[0].0 == SIN) {
            let mut l = d.ven[padre as usize - caras_original].clone();
            l.sort_unstable_by(|a, b| b.1.total_cmp(&a.1));
            c.iter_mut().zip(l).for_each(|(c, l)| *c = l);
        }
    }
    let et = etiqueta(&cand, &fina, op.suavidad, &|| progreso(0.57)).ok_or("cancelado")?;
    // A un reverso sin foto no le vale el color de vértice, que es el de la cara de delante: toma el de sus vecinos ya pintados.
    let con_colores = (doble.is_some() || sin_color(malla)).then(|| Mesh { colors: colores_del_reverso(malla, nv_original, &fina, &et, &vistas, &poses, &ganancia), ..malla.clone() });
    let malla = con_colores.as_ref().unwrap_or(malla);
    let (ap, vars) = aportes(&fina, &et, &cand);
    let correccion = if op.nivelar {
        nivela(&fina, &ap, &vars, |v, i| {
            let i = i as usize;
            mini(&vistas[i], &poses[i], fina.p[v as usize]).map(|c| [0, 1, 2].map(|k| c[k] * ganancia[i][k]))
        })
    } else {
        vec![[0.0; 3]; vars.len()]
    };
    drop(cand);
    let area: f32 = fina.area.iter().sum();
    inf.sin_foto = (0..et.len()).filter(|&f| et[f] == SIN).map(|f| fina.area[f]).sum::<f32>() / area.max(1e-12);
    marca(2, &mut inf);
    sigue(0.6)?;

    let pos: Vec<Vec3> = malla.positions.iter().map(|p| Vec3::from(*p)).collect();
    let mut trozos = trocea(&pos, &malla.indices);
    let ncaras = malla.indices.len() / 3;
    // Caras finas de cada cara: salen seguidas de `Fina`, ordenadas por su madre.
    let mut hijas: Vec<u32> = (0..fina.padre.len() as u32).collect();
    hijas.sort_by_key(|&f| fina.padre[f as usize]);
    let mut primera = vec![0u32; ncaras + 1];
    fina.padre.iter().for_each(|&c| primera[c as usize + 1] += 1);
    (0..ncaras).for_each(|c| primera[c + 1] += primera[c]);
    densidades(&mut trozos, &|c| &hijas[primera[c] as usize..primera[c + 1] as usize], &fina, &et, &vistas, &poses, op.detalle);
    // Para pintar solo hace falta de cada foto dónde cae cada punto.
    drop((hijas, primera));
    let curva = if op.nivelar { curva_clara(&vistas) } else { None };
    let mut vistas = vistas;
    vistas.iter_mut().for_each(|v| { v.piramide = Vec::new(); v.mini = [0; 3].map(|_| Gris { w: 0, h: 0, d: Vec::new() }) });
    let (w, h) = encaja(&pos, &malla.indices, &mut trozos, op.max_lado.clamp(256, 16384), 3);
    inf.trozos = trozos.len();
    {
        let mut d: Vec<(f32, f32)> = trozos.iter().map(|t| (1000.0 / t.densidad, t.caras.iter().map(|&f| normal_cara(&pos, &malla.indices[f as usize * 3..][..3]).length()).sum())).collect();
        d.sort_unstable_by(|a, b| a.0.total_cmp(&b.0));
        let (total, mut s) = (d.iter().map(|x| x.1).sum::<f32>(), 0.0);
        inf.mm_por_texel = d.iter().find(|x| { s += x.1; s >= total / 2.0 }).map_or(0.0, |x| x.0);
    }
    // Esquinas de cada cara fina en el atlas.
    let mut trozo_de = vec![u32::MAX; ncaras];
    for (i, t) in trozos.iter().enumerate() {
        t.caras.iter().for_each(|&f| trozo_de[f as usize] = i as u32);
    }
    let esquinas: Vec<Option<[Vec2; 3]>> = (0..fina.t.len())
        .map(|f| trozos.get(trozo_de[fina.padre[f] as usize] as usize).map(|t| fina.t[f].map(|i| t.texel(fina.p[i as usize]))))
        .collect();
    let mut dueno = vec![u32::MAX; w * h];
    for holgura in [0.0, 1.5] {
        for (f, q) in esquinas.iter().enumerate() {
            let Some(q) = q else { continue };
            rasteriza(*q, w, h, holgura, |x, y, _| {
                let d = &mut dueno[y * w + x];
                if *d == u32::MAX {
                    *d = f as u32;
                }
            });
        }
    }
    marca(3, &mut inf);
    sigue(0.65)?;

    let mut por_foto: Vec<Vec<(u32, u8)>> = vec![Vec::new(); fotos.len()];
    for f in (0..esquinas.len()).filter(|&f| esquinas[f].is_some()) {
        ap[f].iter().enumerate().for_each(|(i, a)| por_foto[a.foto as usize].push((f as u32, i as u8)));
    }
    let usadas: Vec<usize> = (0..fotos.len()).filter(|&i| !por_foto[i].is_empty()).collect();
    inf.fotos_usadas = usadas.len();
    // Suma ponderada en 16 bits (los pesos de un texel suman 1).
    let banda = w * 256;
    let mut acum: Vec<Vec<u16>> = (0..h.div_ceil(256)).map(|b| vec![0u16; (w * h - b * banda).min(banda) * 3]).collect();
    let mut lleno = vec![false; w * h];
    let hilos = crate::esfera::a_la_vez(fotos).min(6);
    for (l, lote) in usadas.chunks(hilos).enumerate() {
        let pintado: Vec<Vec<(u32, [u16; 3])>> = lote
            .par_iter()
            .map(|&i| {
                let img = lee(i)?;
                let (v, pose) = (&vistas[i], &poses[i]);
                let mut out = Vec::new();
                for &(f, a) in &por_foto[i] {
                    pinta(&fina, f, &ap[f as usize], a as usize, esquinas[f as usize].unwrap(), (w, h, &dueno), &img, v, pose, ganancia[i], &correccion, &mut out);
                }
                Ok(out)
            })
            .collect::<Result<_, String>>()?;
        for (i, c) in pintado.into_iter().flatten() {
            let i = i as usize;
            lleno[i] = true;
            let o = &mut acum[i / banda][i % banda * 3..][..3];
            (0..3).for_each(|k| o[k] = o[k].saturating_add(c[k]));
        }
        sigue(0.65 + 0.33 * ((l + 1) * hilos).min(usadas.len()) as f32 / usadas.len() as f32)?;
    }
    // Banda a banda, soltándolas: dos atlas enteros a la vez no caben.
    let mut atlas: Vec<u8> = Vec::with_capacity(w * h * 3);
    for b in acum { atlas.extend(b.iter().map(|&x| ((x as u32 + 128) / 257) as u8)) }
    // Sin foto: color de vértice, si lo hay.
    if malla.colors.len() == nv {
        for (f, q) in esquinas.iter().enumerate().filter(|(f, _)| ap[*f].is_empty()) {
            let Some(q) = q else { continue };
            let c = fina.padre[f] as usize * 3;
            let idx = &malla.indices[c..c + 3];
            let t = &trozos[trozo_de[fina.padre[f] as usize] as usize];
            let e = [0, 1, 2].map(|k| t.texel(pos[idx[k] as usize]));
            let a = (e[1] - e[0]).perp_dot(e[2] - e[0]);
            rasteriza(*q, w, h, 1.5, |x, y, _| {
                if dueno[y * w + x] == f as u32 && a.abs() > 1e-9 {
                    let r = Vec2::new(x as f32 + 0.5, y as f32 + 0.5);
                    let b0 = ((e[2] - e[1]).perp_dot(r - e[1]) / a).clamp(0.0, 1.0);
                    let b1 = ((e[0] - e[2]).perp_dot(r - e[2]) / a).clamp(0.0, 1.0 - b0);
                    let b = [b0, b1, 1.0 - b0 - b1];
                    for k in 0..3 {
                        atlas[(y * w + x) * 3 + k] = (0..3).map(|j| b[j] * malla.colors[idx[j] as usize][k] as f32).sum::<f32>() as u8;
                    }
                    lleno[y * w + x] = true;
                }
            });
        }
    }
    rellena(&mut atlas, &mut lleno, w, h);
    if let Some(t) = curva {
        atlas.par_iter_mut().for_each(|x| *x = t[*x as usize]);
    }

    let mut out = MallaTexturizada { ancho: w, alto: h, atlas, ..Default::default() };
    for t in &trozos {
        let mut ids: FxHashMap<u32, u32> = FxHashMap::default();
        for &f in &t.caras {
            for &i in &malla.indices[f as usize * 3..][..3] {
                let id = *ids.entry(i).or_insert_with(|| {
                    let q = t.texel(pos[i as usize]);
                    out.posiciones.push(malla.positions[i as usize]);
                    out.uv.push([q.x / w as f32, q.y / h as f32]);
                    out.posiciones.len() as u32 - 1
                });
                out.indices.push(id);
            }
        }
    }
    marca(4, &mut inf);
    sigue(1.0)?;
    Ok((out, inf))
}

/// Pinta en el atlas lo que una foto aporta a una cara.
#[allow(clippy::too_many_arguments)]
fn pinta(
    m: &Fina, f: u32, ap: &[Aporte], cual: usize, q: [Vec2; 3], (w, h, dueno): (usize, usize, &[u32]),
    img: &Imagen, v: &Vista, pose: &Pose, g: [f32; 3], correccion: &[[f32; 3]], out: &mut Vec<(u32, [u16; 3])>,
) {
    let c = m.t[f as usize].map(|i| pose.a_camara(m.p[i as usize]));
    let det = (q[1] - q[0]).perp_dot(q[2] - q[0]);
    if det.abs() < 1e-9 {
        return;
    }
    // Punto en cámara = c0 + x·dx + y·dy: la proyección ortogonal del trozo es afín.
    let (a, b) = (q[1] - q[0], q[2] - q[0]);
    let (e1, e2) = (c[1] - c[0], c[2] - c[0]);
    let dx = (e1 * b.y - e2 * a.y) / det;
    let dy = (e2 * a.x - e1 * b.x) / det;
    // Píxeles de foto por texel, para no perder detalle ni crear dientes al reducir.
    let ratio = v.k.fx / c[0].z * dx.length().max(dy.length());
    let n = (ratio * 0.9).ceil().clamp(1.0, 5.0) as usize;
    rasteriza(q, w, h, 1.5, |x, y, bar| {
        if dueno[y * w + x] != f {
            return;
        }
        let bar = bar.max(Vec3::ZERO);
        let bar = bar / bar.element_sum();
        // Peso elevado: la transición ocupa una franja estrecha y no deja imágenes dobles.
        let peso = |a: &Aporte| Vec3::from(a.peso).dot(bar).powi(6);
        let total: f32 = ap.iter().map(peso).sum();
        let mio = if total > 1e-12 { peso(&ap[cual]) / total } else { 1.0 / ap.len() as f32 };
        if mio < 0.004 {
            return;
        }
        let p0 = Vec2::new(x as f32 + 0.5, y as f32 + 0.5) - q[0];
        let mut s = [0.0f32; 3];
        for j in 0..n {
            for i in 0..n {
                let o = p0 + (Vec2::new(i as f32, j as f32) + 0.5) / n as f32 - 0.5;
                let r = c[0] + dx * o.x + dy * o.y;
                let r2 = (r.x * r.x + r.y * r.y) / (r.z * r.z);
                let l = 1.0 + r2 * (v.lente[0] + r2 * v.lente[1]);
                let (u, z) = (v.k.fx * r.x / r.z * l + v.k.cx, v.k.fy * r.y / r.z * l + v.k.cy);
                let k = if n == 1 { bicubica(img, u, z) } else { bilineal(img, u, z) };
                (0..3).for_each(|i| s[i] += k[i]);
            }
        }
        let e = 1.0 / (n * n) as f32;
        let col = [0, 1, 2].map(|k| {
            let d: f32 = (0..3).map(|i| bar[i] * correccion[ap[cual].var[i] as usize][k]).sum();
            (((s[k] * e * g[k] + d).clamp(0.0, 255.0)) * 257.0 * mio + 0.5) as u16
        });
        out.push(((y * w + x) as u32, col));
    });
}

/// Todo junto: dataset de la app + malla → ficheros `.glb` y/o `.usdz`. Devuelve los bytes de cada uno.
pub fn exporta(
    dataset: &Path, malla: &Mesh, op: &Opciones, calidad: u8, salidas: &[&Path], progreso: &(dyn Fn(f32) -> bool + Sync),
) -> Result<(Vec<usize>, Informe), String> {
    let fotos: Vec<Photo> = crate::colmap::read_photos(dataset)?.into_iter().filter(|f| dataset.join("images").join(&f.name).is_file()).collect();
    if fotos.is_empty() {
        return Err("el dataset no tiene imágenes".into());
    }
    let (m, inf) = texturiza(malla, &fotos, &|i| lee_jpeg(&dataset.join("images").join(&fotos[i].name)), op, progreso)?;
    let j = crate::glb::jpeg(&m.atlas, m.ancho, m.alto, calidad.clamp(30, 100)).map_err(|e| e.to_string())?;
    let bytes = salidas.iter().map(|s| m.escribe(s, &j).map_err(|e| format!("{}: {e}", s.display()))).collect::<Result<_, _>>()?;
    Ok((bytes, inf))
}

#[cfg(test)]
mod tests {
    use super::*;
    use glam::Mat4;

    /// Una tapa de una sola hoja, naranja por delante y azul por detrás, como la de un portátil: cada lado, con su color.
    #[test]
    fn aclara_solo_lo_casi_negro_y_sin_saltos() {
        assert_eq!((exponente(60.0), exponente(45.0), exponente(20.0), exponente(25.0)), (1.0, 1.0, 0.6, 0.6));
        // De una captura a otra parecida, casi lo mismo.
        assert!((4..80).all(|m| (exponente(m as f32) - exponente(m as f32 + 1.0)).abs() < 0.04));
    }

    #[test]
    fn cada_lado_con_su_color() {
        let mut m = Mesh::default();
        for j in 0..=20 {
            for i in 0..=20 {
                m.positions.push([i as f32 * 0.02 - 0.2, j as f32 * 0.02 - 0.2, 0.0]);
                m.colors.push([240, 120, 40]);
            }
        }
        for j in 0..20u32 {
            for i in 0..20u32 {
                let a = j * 21 + i;
                m.indices.extend([a, a + 1, a + 21, a + 1, a + 22, a + 21]); // mira a +z
            }
        }
        let k = Intrinsics { fx: 300.0, fy: 300.0, cx: 160.0, cy: 120.0 };
        let fotos: Vec<Photo> = (0..8).map(|i| {
            let (lado, a) = (if i < 4 { 1.0 } else { -1.0 }, (i % 4) as f32 * 0.25 - 0.4);
            let o = Vec3::new(a, 0.1, lado * 0.8);
            let z = -o.normalize();
            let x = z.cross(Vec3::Y).normalize();
            Photo { name: String::new(), width: 320, height: 240, intrinsics: k, cam_to_world: Mat4::from_cols(x.extend(0.0), z.cross(x).extend(0.0), z.extend(0.0), o.extend(1.0)) }
        }).collect();
        let lee = |i: usize| {
            let (c, o) = (fotos[i].cam_to_world, fotos[i].cam_to_world.w_axis.truncate());
            let color = if o.z > 0.0 { [240, 120, 40] } else { [40, 70, 200] };
            let rgb = (0..320 * 240).flat_map(|j| {
                let d = c.transform_vector3(k.unproject((j % 320) as f32 + 0.5, (j / 320) as f32 + 0.5, 1.0));
                let p = o - d * (o.z / d.z);
                if p.x.abs() < 0.2 && p.y.abs() < 0.2 { color } else { [128, 128, 128] }
            }).collect();
            Ok(Imagen { w: 320, h: 240, rgb })
        };
        let pinta = |reverso| texturiza(&m, &fotos, &lee, &Opciones { alinear: false, reverso, ..Default::default() }, &|_| true).unwrap();
        let (t, inf) = pinta(true);
        assert!(inf.reversos > 700, "{}", inf.reversos);
        // Lo que se ve desde cada lado en el centro.
        for (lado, azul) in [(1.0f32, false), (-1.0, true)] {
            let cara = t.indices.chunks_exact(3).filter(|c| {
                let p = [0, 1, 2].map(|i| Vec3::from(t.posiciones[c[i] as usize]));
                p.iter().all(|p| p.x.abs() < 0.1 && p.y.abs() < 0.1) && (p[1] - p[0]).cross(p[2] - p[0]).z * lado > 0.0
            }).collect::<Vec<_>>();
            assert!(!cara.is_empty());
            for c in cara {
                let uv = c.iter().map(|&i| Vec2::from(t.uv[i as usize])).sum::<Vec2>() / 3.0;
                let o = ((uv.y * t.alto as f32) as usize * t.ancho + (uv.x * t.ancho as f32) as usize) * 3;
                assert_eq!(t.atlas[o + 2] > t.atlas[o], azul, "{:?}", &t.atlas[o..o + 3]);
                // El reverso queda un poco por detrás: así ningún visor los confunde.
                assert!((t.posiciones[c[0] as usize][2] * lado - if azul { GROSOR } else { 0.0 }).abs() < 1e-5);
            }
        }
        assert_eq!(pinta(false).1.reversos, 0);
    }
}

#[cfg(test)]
mod prueba_desenfoque {
    use super::*;

    /// Una foto movida en horizontal conserva los bordes horizontales: tiene que contar como movida, no como media.
    #[test]
    fn una_foto_movida_cuenta_como_borrosa() {
        let foto = |dx: i32, dy: i32| {
            // Cuadros con bordes en las dos direcciones, promediados a lo largo del movimiento.
            let v = |x: i32, y: i32| if (x.div_euclid(23) + y.div_euclid(23)) % 2 == 0 { 220.0 } else { 30.0 };
            let (nx, ny) = (2 * dx + 1, 2 * dy + 1);
            let d = (0..300 * 300).map(|i| {
                let (x, y) = (i % 300 + 50, i / 300 + 50);
                let s: f32 = (-dx..=dx).flat_map(|a| (-dy..=dy).map(move |b| (a, b))).map(|(a, b)| v(x + a, y + b)).sum();
                (s / (nx * ny) as f32) as u8
            }).collect();
            desenfoque(&Gris { w: 300, h: 300, d })
        };
        let (quieta, movida, desenfocada) = (foto(0, 0), foto(4, 0), foto(4, 4));
        assert!(quieta < 0.5 && movida > 1.5, "{quieta} {movida}");
        assert!(desenfocada > 1.5, "{desenfocada}");
    }
}
