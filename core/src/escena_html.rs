//! Una escena de gaussianas para compartir en un `.html` (html.rs): se queda con lo que se ve desde el recorrido, la cuantiza y le calcula el paseo.
//!
//! 1. Se pinta la escena, pequeña, desde las cámaras del recorrido, y se apunta cuánto pone cada gaussiana en la imagen. Las que no ponen nada sobran; de las
//!    demás, las que más ponen (idea de LightGaussian, Fan y otros 2024, y RadSplat, Niemeyer y otros 2024; código propio).
//! 2. El color deja de depender del ángulo: se toma el que tiene, de media, desde donde se ve.
//! 3. Orden de Morton, bloques de 256 con su caja, y por gaussiana 17 bytes antes de deflate.
//! 4. El paseo: el recorrido suavizado y, en cada punto, hasta dónde miraron las fotos de alrededor. Fuera de ahí la escena no se entrenó y se ve mal.

use crate::splat_ply::{PlyVertices, sigmoid};
use glam::{Mat3, Quat, Vec3};
use rayon::prelude::*;
use std::path::Path;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Gaussiana {
    pub p: Vec3,
    /// Logaritmo de la desviación típica en cada eje.
    pub s: Vec3,
    pub q: Quat,
    pub c: Vec3,
    pub a: f32,
}

/// Una foto del recorrido: ojo, giro cámara → mundo (x derecha, y abajo, z delante) y media lente (tangentes).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Camara {
    pub ojo: Vec3,
    pub r: Quat,
    pub media: [f32; 2],
}

/// Un punto del paseo. Ángulos en radianes, con lon = 0 hacia −z; `gira` y `cabecea`: hasta dónde se puede mirar a cada lado del rumbo.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Paso {
    pub ojo: [f32; 3],
    pub lon: f32,
    pub lat: f32,
    pub gira: [f32; 2],
    pub cabecea: [f32; 2],
}

pub struct Escena {
    pub g: Vec<Gaussiana>,
    pub camaras: Vec<Camara>,
    pub paseo: Vec<Paso>,
    /// Distancia típica a lo que se ve.
    pub lejos: f32,
}

const MAGIA: &[u8; 8] = b"ESCENA1\0";
/// Como mucho estas: más, y un teléfono no las mueve con soltura.
pub const TOPE: usize = 400_000;
const VISTAS: usize = 96;
const LADO: f32 = 320.0;

// ───────────────────────────── Leer ─────────────────────────────

/// ¿Es un PLY de gaussianas, y no una malla o una nube?
pub fn es_escena(b: &[u8]) -> bool {
    let cabeza = &b[..b.len().min(8192)];
    b.starts_with(b"ply") && cabeza.windows(7).any(|w| w == b"f_dc_0\n" || w == b"f_dc_0\r")
}

/// Las cámaras del recorrido, en el orden en que se hicieron las fotos: `camino.txt` junto al PLY, o el dataset del escaneo.
pub fn camaras(ply: &Path) -> Result<Vec<Camara>, String> {
    let sitios = ply.ancestors().skip(1).take(3).flat_map(|d| [d.join("camino.txt"), d.join("dataset/sparse/0/images.txt"), d.join("sparse/0/images.txt")]);
    let f = sitios.into_iter().find(|f| f.is_file()).ok_or("falta el recorrido de las cámaras")?;
    let texto = std::fs::read_to_string(&f).map_err(|e| e.to_string())?;
    let lentes = std::fs::read_to_string(f.with_file_name("cameras.txt")).unwrap_or_default();
    lee_camaras(&texto, &lentes)
}

fn lee_camaras(images: &str, cameras: &str) -> Result<Vec<Camara>, String> {
    let mut lentes = rustc_hash::FxHashMap::default();
    for l in cameras.lines().filter(|l| !l.starts_with('#')) {
        let t: Vec<&str> = l.split_whitespace().collect();
        let n: Vec<f32> = t.iter().skip(2).filter_map(|x| x.parse().ok()).collect();
        let Some(&id) = t.first() else { continue };
        if n.len() < 3 { continue }
        let fy = if t[1].starts_with("SIMPLE") || t[1] == "RADIAL" { n[2] } else { *n.get(3).unwrap_or(&n[2]) };
        if n[2] > 0.0 && fy > 0.0 { lentes.insert(id, [n[0] / 2.0 / n[2], n[1] / 2.0 / fy]); }
    }
    let mut o: Vec<(bool, Camara)> = Vec::new();
    // Las líneas de puntos de COLMAP no llevan nombre de foto al final.
    for l in images.lines().filter(|l| !l.starts_with('#')) {
        let t: Vec<&str> = l.split_whitespace().collect();
        if t.len() != 10 || t[9].parse::<f32>().is_ok() { continue }
        let v: Vec<f32> = t[1..8].iter().filter_map(|x| x.parse().ok()).collect();
        if v.len() != 7 || v.iter().any(|x| !x.is_finite()) { continue }
        let w2c = Quat::from_xyzw(v[1], v[2], v[3], v[0]);
        if w2c.length() < 0.5 { continue }
        let r = w2c.normalize().inverse();
        o.push((t[9].starts_with('u'), Camara { ojo: r * -Vec3::new(v[4], v[5], v[6]), r, media: *lentes.get(t[8]).unwrap_or(&[0.46, 0.62]) }));
    }
    // Con dos cámaras a la vez, el recorrido es el de la principal.
    if o.iter().any(|c| !c.0) { o.retain(|c| !c.0) }
    if o.is_empty() { return Err("el recorrido de las cámaras está vacío".into()) }
    Ok(o.into_iter().map(|c| c.1).collect())
}

/// Armónicos esféricos de orden 1 a 3, con los signos de 3DGS.
fn armonicos(d: Vec3) -> [f32; 15] {
    let (x, y, z) = (d.x, d.y, d.z);
    [
        -0.488_602_5 * y, 0.488_602_5 * z, -0.488_602_5 * x,
        1.092_548_4 * x * y, -1.092_548_4 * y * z, 0.315_391_57 * (3.0 * z * z - 1.0), -1.092_548_4 * x * z, 0.546_274_2 * (x * x - y * y),
        -0.590_043_6 * y * (3.0 * x * x - y * y), 2.890_611_4 * x * y * z, -0.457_045_8 * y * (5.0 * z * z - 1.0), 0.373_176_33 * z * (5.0 * z * z - 3.0),
        -0.457_045_8 * x * (5.0 * z * z - 1.0), 1.445_305_7 * z * (x * x - y * y), -0.590_043_6 * x * (x * x - 3.0 * y * y),
    ]
}

pub fn lee(ply: &PlyVertices, camaras: Vec<Camara>, tope: usize) -> Result<Escena, String> {
    let col = |n: &str| ply.index_of(n).ok_or_else(|| format!("la escena no tiene «{n}»"));
    let (px, dc, op) = ([col("x")?, col("y")?, col("z")?], [col("f_dc_0")?, col("f_dc_1")?, col("f_dc_2")?], col("opacity")?);
    let (sc, ro) = ([col("scale_0")?, col("scale_1")?, col("scale_2")?], [col("rot_1")?, col("rot_2")?, col("rot_3")?, col("rot_0")?]);
    let v3 = |i: usize, k: [usize; 3]| Vec3::from(k.map(|k| ply.get(i, k)));
    let mut filas = Vec::new();
    let mut g: Vec<Gaussiana> = Vec::new();
    for i in 0..ply.count {
        let q = Quat::from_array(ro.map(|k| ply.get(i, k)));
        let x = Gaussiana { p: v3(i, px), s: v3(i, sc).clamp(Vec3::splat(-14.0), Vec3::splat(6.0)), q: if q.length() > 1e-6 { q.normalize() } else { Quat::IDENTITY }, c: v3(i, dc) * 0.282_094_8 + 0.5, a: sigmoid(ply.get(i, op)) };
        if x.p.is_finite() && x.s.is_finite() && x.q.is_finite() && x.c.is_finite() && x.a > 1.0 / 255.0 { g.push(x); filas.push(i) }
    }
    if g.is_empty() { return Err("la escena está vacía".into()) }

    // Cuánto pone cada una en las fotos del recorrido, y desde qué lados se la ve.
    let resto: Vec<usize> = (0..45).map_while(|k| ply.index_of(&format!("f_rest_{k}"))).collect();
    let nb = match resto.len() { 45.. => 15, 24..=44 => 8, 9..=23 => 3, _ => 0 };
    let salto = camaras.len().div_ceil(VISTAS);
    let mut pone = vec![0.0f32; g.len()];
    let mut lados = vec![[0.0f32; 15]; if nb > 0 { g.len() } else { 0 }];
    let mut lejos: Vec<f32> = Vec::new();
    for lote in camaras.iter().step_by(salto).collect::<Vec<_>>().chunks(8) {
        let vistas: Vec<Vista> = lote.par_iter().map(|c| pinta(&g, c, LADO)).collect();
        for (c, v) in lote.iter().zip(vistas) {
            let mut z: Vec<(f32, f32)> = Vec::new();
            for (i, w) in v.pone {
                let i = i as usize;
                pone[i] += w;
                let d = g[i].p - c.ojo;
                z.push((d.length(), w));
                if nb > 0 {
                    let y = armonicos(d.normalize_or_zero());
                    (0..nb).for_each(|k| lados[i][k] += w * y[k]);
                }
            }
            z.sort_unstable_by(|a, b| a.0.total_cmp(&b.0));
            let mitad = z.iter().map(|z| z.1).sum::<f32>() / 2.0;
            let mut s = 0.0;
            if let Some(m) = z.iter().find(|z| { s += z.1; s >= mitad }) { lejos.push(m.0) }
        }
    }
    let mut quedan: Vec<usize> = (0..g.len()).filter(|&i| pone[i] > 0.0).collect();
    if quedan.is_empty() { return Err("desde el recorrido no se ve nada de la escena".into()) }
    if quedan.len() > tope {
        quedan.select_nth_unstable_by(tope, |&a, &b| pone[b].total_cmp(&pone[a]));
        quedan.truncate(tope);
    }
    if nb > 0 {
        for &i in &quedan {
            for c in 0..3 {
                g[i].c[c] += (0..nb).map(|k| ply.get(filas[i], resto[c * (resto.len() / 3) + k]) * lados[i][k] / pone[i]).sum::<f32>();
            }
        }
    }
    let g: Vec<Gaussiana> = quedan.into_iter().map(|i| Gaussiana { c: g[i].c.clamp(Vec3::ZERO, Vec3::ONE), ..g[i] }).collect();
    lejos.sort_unstable_by(f32::total_cmp);
    let lejos = lejos.get(lejos.len() / 2).copied().unwrap_or(1.0).max(1e-3);
    let paseo = paseo(&camaras);
    Ok(Escena { g, camaras, paseo, lejos })
}

// ───────────────────────────── Pintar ─────────────────────────────

pub struct Vista {
    pub w: usize,
    pub h: usize,
    pub rgb: Vec<Vec3>,
    /// Cuánto pone cada gaussiana en la imagen, en píxeles. Solo las que ponen algo.
    pub pone: Vec<(u32, f32)>,
}

/// La escena desde una cámara, con `lado` píxeles en el lado largo: elipses de 3σ, de delante a atrás.
pub fn pinta(g: &[Gaussiana], c: &Camara, lado: f32) -> Vista {
    let f = lado / 2.0 / c.media[0].max(c.media[1]);
    let (w, h) = (((2.0 * c.media[0] * f).round() as usize).max(1), ((2.0 * c.media[1] * f).round() as usize).max(1));
    let r = Mat3::from_quat(c.r).transpose();
    struct Mancha { z: f32, i: u32, u: f32, v: f32, inv: [f32; 3], mx: f32, my: f32 }
    let mut m: Vec<Mancha> = g.iter().enumerate().filter_map(|(i, g)| {
        let p = r * (g.p - c.ojo);
        let s = g.s.exp();
        // Con el centro muy fuera del encuadre, la aproximación de la elipse se estira sin sentido (Splats.metal hace lo mismo).
        if p.z < 1e-4 || p.x.abs() > 1.3 * c.media[0] * p.z || p.y.abs() > 1.3 * c.media[1] * p.z { return None }
        let (u, v) = (f * p.x / p.z + w as f32 / 2.0, f * p.y / p.z + h as f32 / 2.0);
        let e = r * Mat3::from_quat(g.q) * Mat3::from_diagonal(s);
        let (jx, jy) = (Vec3::new(f / p.z, 0.0, -f * p.x / (p.z * p.z)), Vec3::new(0.0, f / p.z, -f * p.y / (p.z * p.z)));
        let (a, b) = (e.transpose() * jx, e.transpose() * jy);
        let (xx, xy, yy) = (a.dot(a) + 0.3, a.dot(b), b.dot(b) + 0.3);
        let (mx, my) = (3.0 * xx.sqrt(), 3.0 * yy.sqrt());
        if u + mx < 0.0 || v + my < 0.0 || u - mx > w as f32 || v - my > h as f32 || !(mx + my).is_finite() { return None }
        let det = xx * yy - xy * xy;
        Some(Mancha { z: p.z, i: i as u32, u, v, inv: [yy / det, -xy / det, xx / det], mx, my })
    }).collect();
    m.sort_unstable_by(|a, b| a.z.total_cmp(&b.z));
    let (mut pasa, mut rgb, mut pone) = (vec![1.0f32; w * h], vec![Vec3::ZERO; w * h], Vec::new());
    for m in m {
        let g = &g[m.i as usize];
        let (x0, x1) = ((m.u - m.mx).max(0.0) as usize, ((m.u + m.mx).ceil() as usize).min(w));
        let (y0, y1) = ((m.v - m.my).max(0.0) as usize, ((m.v + m.my).ceil() as usize).min(h));
        let mut s = 0.0;
        for y in y0..y1 {
            let dy = y as f32 + 0.5 - m.v;
            for x in x0..x1 {
                let t = &mut pasa[y * w + x];
                if *t < 0.004 { continue }
                let dx = x as f32 + 0.5 - m.u;
                let q = m.inv[0] * dx * dx + 2.0 * m.inv[1] * dx * dy + m.inv[2] * dy * dy;
                if q > 9.0 { continue }
                let a = g.a * (-0.5 * q).exp();
                s += *t * a;
                rgb[y * w + x] += g.c * (*t * a);
                *t *= 1.0 - a;
            }
        }
        if s > 0.0 { pone.push((m.i, s)) }
    }
    Vista { w, h, rgb, pone }
}

// ───────────────────────────── El paseo ─────────────────────────────

fn angulos(d: Vec3) -> (f32, f32) {
    (d.x.atan2(-d.z), d.y.clamp(-1.0, 1.0).asin())
}

fn vuelta(a: f32) -> f32 {
    (a + std::f32::consts::PI).rem_euclid(std::f32::consts::TAU) - std::f32::consts::PI
}

/// Media de gauss de una lista, en unidades de su índice.
fn suaviza<T: Copy + std::ops::Mul<f32, Output = T> + std::ops::Add<Output = T>>(v: &[T], s: f32) -> Vec<T> {
    let r = (3.0 * s).ceil() as usize;
    (0..v.len()).map(|i| {
        // La ventana se acorta igual por los dos lados: así los extremos no se encogen hacia dentro.
        let r = r.min(i).min(v.len() - 1 - i);
        let (mut o, mut p) = (v[i], 1.0);
        for k in 1..=r {
            let w = (-0.5 * (k as f32 / s).powi(2)).exp();
            o = o + (v[i - k] + v[i + k]) * w;
            p += 2.0 * w;
        }
        o * (1.0 / p)
    }).collect()
}

/// El recorrido de las fotos, suave y a paso constante (andar y girar cuentan los dos), con los límites para mirar.
pub fn paseo(c: &[Camara]) -> Vec<Paso> {
    let delante: Vec<Vec3> = c.iter().map(|c| c.r * Vec3::Z).collect();
    let mut saltos: Vec<f32> = c.windows(2).map(|c| c[0].ojo.distance(c[1].ojo)).collect();
    let trozo = { let mut s = saltos.clone(); s.sort_unstable_by(f32::total_cmp); s.get(s.len() * 3 / 4).copied().unwrap_or(0.0).max(1e-6) };
    let (ojos, ejes) = (suaviza(&c.iter().map(|c| c.ojo).collect::<Vec<_>>(), 3.0), suaviza(&delante, 3.0));
    let ejes: Vec<Vec3> = ejes.iter().zip(&delante).map(|(e, d)| e.try_normalize().unwrap_or(*d)).collect();
    for (i, s) in saltos.iter_mut().enumerate() { *s = ojos[i].distance(ojos[i + 1]) / trozo + ejes[i].angle_between(ejes[i + 1]) / 0.35 }
    let total: f32 = saltos.iter().sum();
    let n = if total > 1e-3 { ((total * 2.0) as usize).clamp(2, 400) } else { 1 };
    let (mut i, mut antes) = (0, 0.0);
    let mut o: Vec<Paso> = (0..n).map(|k| {
        let t = total * k as f32 / (n - 1).max(1) as f32;
        while i + 1 < saltos.len() && antes + saltos[i] < t { antes += saltos[i]; i += 1 }
        let (a, b) = (i, (i + 1).min(c.len() - 1));
        let f = if a < b && saltos[a] > 0.0 { ((t - antes) / saltos[a]).clamp(0.0, 1.0) } else { 0.0 };
        let (ojo, eje) = (ojos[a].lerp(ojos[b], f), ejes[a].lerp(ejes[b], f).try_normalize().unwrap_or(ejes[a]));
        let (lon, lat) = angulos(eje);
        // Las fotos de alrededor: las cercanas, y al menos las cinco más próximas.
        let mut d: Vec<(f32, usize)> = c.iter().enumerate().map(|(i, c)| (c.ojo.distance(ojo), i)).collect();
        d.sort_unstable_by(|a, b| a.0.total_cmp(&b.0));
        let cerca = d.iter().enumerate().take_while(|(k, d)| *k < 5 || d.0 < 4.0 * trozo).map(|x| x.1.1);
        let mut visto = [false; 72];
        let (mut bajo, mut alto) = (lat, lat);
        for j in cerca {
            let (l, a) = angulos(delante[j]);
            let m = c[j].media[0].min(c[j].media[1]).atan();
            bajo = bajo.min(a - 0.3 * m);
            alto = alto.max(a + 0.3 * m);
            // Mirando muy arriba o abajo el rumbo no dice nada.
            if a.abs() > 1.2 { continue }
            let (m, l) = (0.6 * m / a.cos(), vuelta(l - lon));
            for (k, v) in visto.iter_mut().enumerate() { if vuelta((k as f32 + 0.5) * std::f32::consts::TAU / 72.0 - l).abs() < m { *v = true } }
        }
        // Desde el rumbo hacia cada lado, hasta un hueco de más de 15°.
        let hasta = |signo: i32| {
            let (mut ultimo, mut hueco) = (0, 0);
            for k in 0..72 {
                if visto[(if signo > 0 { k } else { 71 - k }) as usize] { ultimo = k + 1; hueco = 0 } else { hueco += 1; if hueco > 3 { break } }
            }
            (ultimo as f32 * std::f32::consts::TAU / 72.0).max(0.25)
        };
        let gira = [-hasta(-1), hasta(1)];
        Paso { ojo: ojo.to_array(), lon, lat, gira, cabecea: [bajo.max(-1.3), alto.min(1.3)] }
    }).collect();
    // Rumbo sin saltos de una vuelta, y límites que no cambian de golpe.
    for k in 1..o.len() { o[k].lon = o[k - 1].lon + vuelta(o[k].lon - o[k - 1].lon) }
    for e in 0..2 {
        let g = suaviza(&o.iter().map(|p| p.gira[e]).collect::<Vec<_>>(), 4.0);
        let b = suaviza(&o.iter().map(|p| p.cabecea[e]).collect::<Vec<_>>(), 4.0);
        for (p, (g, b)) in o.iter_mut().zip(g.into_iter().zip(b)) { p.gira[e] = g; p.cabecea[e] = b }
    }
    o
}

// ───────────────────────────── Empaquetar ─────────────────────────────

fn morton(v: [u32; 3]) -> u64 {
    let abre = |x: u32| {
        let mut x = x as u64 & 0x1f_ffff;
        for (s, m) in [(32, 0x1f_0000_0000_ffffu64), (16, 0x1f_0000_ff00_00ff), (8, 0x100f_00f0_0f00_f00f), (4, 0x10c3_0c30_c30c_30c3), (2, 0x1249_2492_4924_9249)] { x = (x | x << s) & m }
        x
    };
    abre(v[0]) | abre(v[1]) << 1 | abre(v[2]) << 2
}

/// Giro en 32 bits: cuál es la componente mayor y las otras tres con 10 bits.
fn giro32(q: Quat) -> u32 {
    let mut q = q.to_array();
    let m = (0..4).max_by(|&a, &b| q[a].abs().total_cmp(&q[b].abs())).unwrap();
    if q[m] < 0.0 { q = q.map(|x| -x) }
    (0..4).filter(|&k| k != m).fold(m as u32, |o, k| o << 10 | ((q[k] * std::f32::consts::FRAC_1_SQRT_2 + 0.5).clamp(0.0, 1.0) * 1023.0).round() as u32)
}

fn de_giro32(v: u32) -> Quat {
    let m = (v >> 30) as usize;
    let mut q = [0.0f32; 4];
    for (k, d) in (0..4).filter(|&k| k != m).zip([20, 10, 0]) { q[k] = ((v >> d & 1023) as f32 / 1023.0 - 0.5) * std::f32::consts::SQRT_2 }
    q[m] = (1.0 - q.iter().map(|x| x * x).sum::<f32>()).max(0.0).sqrt();
    Quat::from_array(q)
}

/// Cabecera (u32 gaussianas, pasos y fotos; f32 distancia típica, media lente del lado largo, tamaño mínimo y su margen; u32 largo abierto) y, con deflate:
/// los pasos (9 f32), las fotos (9 f32), las cajas de cada bloque de 256 (6 f32) y las gaussianas por planos de bytes: posición (6), tamaño (3), giro (4), RGBA (4).
pub fn empaqueta(e: &Escena) -> Vec<u8> {
    let (lo, hi) = e.g.iter().fold((Vec3::MAX, Vec3::MIN), |(a, b), g| (a.min(g.p), b.max(g.p)));
    let mut orden: Vec<(u64, u32)> = e.g.iter().enumerate().map(|(i, g)| (morton(((g.p - lo) / (hi - lo).max_element().max(1e-9) * 2_097_151.0).to_array().map(|x| x as u32)), i as u32)).collect();
    orden.par_sort_unstable();
    let g: Vec<Gaussiana> = orden.iter().map(|o| e.g[o.1 as usize]).collect();
    let (s0, s1) = g.iter().fold((f32::MAX, f32::MIN), |(a, b), g| (a.min(g.s.min_element()), b.max(g.s.max_element())));
    let ds = (s1 - s0).max(1e-6);
    let mut d: Vec<u8> = Vec::new();
    let mut f = |v: &[f32]| v.iter().for_each(|x| d.extend(x.to_le_bytes()));
    for p in &e.paseo { f(&p.ojo); f(&[p.lon, p.lat, p.gira[0], p.gira[1], p.cabecea[0], p.cabecea[1]]) }
    for c in &e.camaras { f(&c.ojo.to_array()); f(&c.r.to_array()); f(&c.media) }
    let cajas: Vec<(Vec3, Vec3)> = g.chunks(256).map(|b| { let (a, b) = b.iter().fold((Vec3::MAX, Vec3::MIN), |(a, b), g| (a.min(g.p), b.max(g.p))); (a, b - a) }).collect();
    for c in &cajas { f(&c.0.to_array()); f(&c.1.to_array()) }
    let filas: Vec<[u8; 17]> = g.iter().enumerate().map(|(i, g)| {
        let (a, l) = cajas[i / 256];
        let p = ((g.p - a) / l.max(Vec3::splat(1e-12))).clamp(Vec3::ZERO, Vec3::ONE).to_array().map(|x| ((x * 65535.0).round() as u16).to_le_bytes());
        let s = g.s.to_array().map(|x| ((x - s0) / ds * 255.0).round() as u8);
        let (q, c) = (giro32(g.q).to_le_bytes(), g.c.to_array().map(|x| (x * 255.0).round() as u8));
        [p[0][0], p[0][1], p[1][0], p[1][1], p[2][0], p[2][1], s[0], s[1], s[2], q[0], q[1], q[2], q[3], c[0], c[1], c[2], (g.a * 255.0).round() as u8]
    }).collect();
    for k in 0..17 { d.extend(filas.iter().map(|f| f[k])) }
    let mut media: Vec<f32> = e.camaras.iter().map(|c| c.media[0].max(c.media[1])).collect();
    media.sort_unstable_by(f32::total_cmp);
    let mut o = MAGIA.to_vec();
    for v in [g.len(), e.paseo.len(), e.camaras.len()] { o.extend((v as u32).to_le_bytes()) }
    for v in [e.lejos, media[media.len() / 2], s0, ds] { o.extend(v.to_le_bytes()) }
    o.extend((d.len() as u32).to_le_bytes());
    o.extend(miniz_oxide::deflate::compress_to_vec(&d, 9));
    o
}

pub fn desempaqueta(b: &[u8]) -> Option<Escena> {
    let u = |i: usize| b.get(i..i + 4).map(|b| u32::from_le_bytes(b.try_into().unwrap()));
    let r = |i: usize| u(i).map(f32::from_bits).filter(|x| x.is_finite());
    if !b.starts_with(MAGIA) { return None }
    let (n, np, nc) = (u(8)? as usize, u(12)? as usize, u(16)? as usize);
    if n == 0 || n > 20_000_000 || np > 10_000 || nc > 100_000 { return None }
    let (lejos, s0, ds, largo) = (r(20)?, r(28)?, r(32)?, u(36)? as usize);
    let (de_c, de_b) = (np * 36, (np + nc) * 36);
    let de_g = de_b + n.div_ceil(256) * 24;
    if largo != de_g + n * 17 { return None }
    let d = miniz_oxide::inflate::decompress_to_vec_with_limit(b.get(40..)?, largo).ok().filter(|d| d.len() == largo)?;
    let f = |i: usize| f32::from_le_bytes(d[i..i + 4].try_into().unwrap());
    let nueve = |o: usize| -> [f32; 9] { std::array::from_fn(|k| f(o + 4 * k)) };
    if (0..de_g / 4).any(|i| !f(4 * i).is_finite()) { return None }
    let paseo = (0..np).map(|i| { let v = nueve(i * 36); Paso { ojo: [v[0], v[1], v[2]], lon: v[3], lat: v[4], gira: [v[5], v[6]], cabecea: [v[7], v[8]] } }).collect();
    let camaras = (0..nc).map(|i| { let v = nueve(de_c + i * 36); Camara { ojo: Vec3::new(v[0], v[1], v[2]), r: Quat::from_xyzw(v[3], v[4], v[5], v[6]).normalize(), media: [v[7], v[8]] } }).collect();
    let g = (0..n).map(|i| {
        let (x, o) = (|k: usize| d[de_g + k * n + i], de_b + i / 256 * 24);
        let p = [0, 1, 2].map(|k| f(o + 4 * k) + f(o + 12 + 4 * k) * u16::from_le_bytes([x(2 * k), x(2 * k + 1)]) as f32 / 65535.0);
        Gaussiana { p: p.into(), s: [6, 7, 8].map(|k| s0 + ds * x(k) as f32 / 255.0).into(), q: de_giro32(u32::from_le_bytes([x(9), x(10), x(11), x(12)])), c: [13, 14, 15].map(|k| x(k) as f32 / 255.0).into(), a: x(16) as f32 / 255.0 }
    }).collect();
    Some(Escena { g, camaras, paseo, lejos })
}

/// El PLY de siempre (3DGS, sin armónicos) y el recorrido, para volver a abrirla en la app.
pub fn escribe(e: &Escena, carpeta: &Path) -> std::io::Result<()> {
    let nombres = ["x", "y", "z", "f_dc_0", "f_dc_1", "f_dc_2", "opacity", "scale_0", "scale_1", "scale_2", "rot_0", "rot_1", "rot_2", "rot_3"];
    let mut b = format!("ply\nformat binary_little_endian 1.0\ncomment ESCANER-3D\nelement vertex {}\n{}end_header\n", e.g.len(), nombres.map(|n| format!("property float {n}\n")).concat()).into_bytes();
    b.extend(e.g.iter().flat_map(|g| {
        let (c, a, q) = ((g.c - 0.5) / 0.282_094_8, g.a.clamp(1e-4, 1.0 - 1e-4), g.q);
        [g.p.x, g.p.y, g.p.z, c.x, c.y, c.z, (a / (1.0 - a)).ln(), g.s.x, g.s.y, g.s.z, q.w, q.x, q.y, q.z]
    }).flat_map(f32::to_le_bytes));
    std::fs::write(carpeta.join("splat.ply"), b)?;
    let t: String = e.camaras.iter().enumerate().map(|(i, c)| {
        let q = c.r.inverse();
        let t = q * -c.ojo;
        format!("{} {} {} {} {} {} {} {} 1 {:05}.jpg\n\n", i + 1, q.w, q.x, q.y, q.z, t.x, t.y, t.z, i)
    }).collect();
    std::fs::write(carpeta.join("camino.txt"), t)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Un pasillo hacia −z con las paredes de colores, y las cámaras andando por él.
    pub(crate) fn pasillo() -> Escena {
        let mut g = Vec::new();
        for i in 0..40 { for j in 0..10 { for lado in [-1.0f32, 1.0] {
            g.push(Gaussiana { p: Vec3::new(lado, j as f32 * 0.2 - 1.0, -i as f32 * 0.2), s: Vec3::new(0.02f32.ln(), 0.12f32.ln(), 0.12f32.ln()), q: Quat::IDENTITY, c: Vec3::new(i as f32 / 40.0, j as f32 / 10.0, lado * 0.5 + 0.5), a: 0.95 });
        } } }
        // A la espalda: hacia ahí no se mira nunca.
        for i in 0..50 { g.push(Gaussiana { p: Vec3::new(0.0, 0.0, 3.0 + i as f32 * 0.05), s: Vec3::splat(0.01f32.ln()), q: Quat::IDENTITY, c: Vec3::ONE, a: 0.9 }) }
        let frente = Quat::from_rotation_x(std::f32::consts::PI);
        let camaras: Vec<Camara> = (0..30).map(|i| Camara { ojo: Vec3::new(0.0, 0.05 * (i % 2) as f32, -i as f32 * 0.15), r: Quat::from_rotation_y(if i % 3 == 0 { 0.4 } else { 0.0 }) * frente, media: [0.5, 0.65] }).collect();
        let paseo = paseo(&camaras);
        Escena { g, camaras, paseo, lejos: 2.0 }
    }

    #[test]
    fn ida_y_vuelta_y_lo_que_no_se_ve_no_viaja() {
        let d = std::env::temp_dir().join(format!("esc-escena-{}", std::process::id()));
        std::fs::create_dir_all(&d).unwrap();
        let e = pasillo();
        escribe(&e, &d).unwrap();
        let ply = d.join("splat.ply");
        assert!(es_escena(&std::fs::read(&ply).unwrap()));
        let c = camaras(&ply).unwrap();
        assert_eq!(c.len(), 30);
        assert!(c[7].ojo.distance(e.camaras[7].ojo) < 1e-4 && c[7].r.dot(e.camaras[7].r).abs() > 0.9999);
        let l = lee(&PlyVertices::read(&ply).unwrap(), c, TOPE).unwrap();
        assert!(l.g.len() <= 800 && l.g.len() > 600 && l.g.iter().all(|g| g.p.z < 1.0), "{}", l.g.len());
        let v = desempaqueta(&empaqueta(&l)).unwrap();
        assert_eq!((v.g.len(), v.paseo.len(), v.camaras.len()), (l.g.len(), l.paseo.len(), 30));
        // Se ve igual desde el recorrido.
        for k in [0, 11, 25] {
            let (a, b) = (pinta(&e.g, &e.camaras[k], 200.0), pinta(&v.g, &e.camaras[k], 200.0));
            let mse = a.rgb.iter().zip(&b.rgb).map(|(a, b)| a.distance_squared(*b) / 3.0).sum::<f32>() / a.rgb.len() as f32;
            assert!(-10.0 * mse.log10() > 36.0, "{}", -10.0 * mse.log10());
        }
        // Con tope, se quedan las que más pintan.
        assert_eq!(lee(&PlyVertices::read(&ply).unwrap(), e.camaras.clone(), 100).unwrap().g.len(), 100);
        let _ = std::fs::remove_dir_all(d);
    }

    #[test]
    fn el_color_es_el_que_se_ve_desde_el_recorrido() {
        // Una sola gaussiana con el rojo dependiente de z: se mira siempre hacia −z.
        let cab = ["x", "y", "z", "f_dc_0", "f_dc_1", "f_dc_2", "opacity", "scale_0", "scale_1", "scale_2", "rot_0", "rot_1", "rot_2", "rot_3"].iter().map(|s| s.to_string()).chain((0..9).map(|k| format!("f_rest_{k}")));
        let mut b = format!("ply\nformat binary_little_endian 1.0\nelement vertex 1\n{}end_header\n", cab.map(|n| format!("property float {n}\n")).collect::<String>()).into_bytes();
        let mut v = vec![0.0, 0.0, -2.0, 0.0, 0.0, 0.0, 4.0, -2.0, -2.0, -2.0, 1.0, 0.0, 0.0, 0.0];
        v.extend([0.0, -0.5, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0f32]);
        b.extend(v.iter().flat_map(|x| x.to_le_bytes()));
        let c = Camara { ojo: Vec3::ZERO, r: Quat::from_rotation_x(std::f32::consts::PI), media: [0.5, 0.5] };
        let e = lee(&PlyVertices::parse(&b).unwrap(), vec![c], 10).unwrap();
        assert!((e.g[0].c - Vec3::new(0.5 + 0.244, 0.5, 0.5)).abs().max_element() < 0.01, "{:?}", e.g[0].c);
    }

    #[test]
    fn el_paseo_va_por_donde_se_paso_y_mira_hasta_donde_se_miro() {
        let e = pasillo();
        let p = &e.paseo;
        assert!(p.len() > 10);
        assert!(p.iter().all(|p| p.ojo[0].abs() < 0.01 && p.ojo[2] <= 0.01 && p.ojo[2] >= -4.36));
        assert!((p[0].ojo[2]).abs() < 0.01 && (p[p.len() - 1].ojo[2] + 4.35).abs() < 0.01);
        // Se miró al frente y 0,4 rad a la izquierda: hacia ahí deja girar más, y nunca la vuelta entera.
        let m = p[p.len() / 2];
        assert!(-m.gira[0] > m.gira[1] && m.gira[1] < 1.0 && -m.gira[0] < 1.6, "{m:?}");
        assert!(p.windows(2).all(|p| (p[0].lon - p[1].lon).abs() < 0.3));
        // Dando la vuelta sin moverse, se puede mirar a todas partes.
        let c: Vec<Camara> = (0..24).map(|i| Camara { ojo: Vec3::ZERO, r: Quat::from_rotation_y(i as f32 * std::f32::consts::TAU / 24.0) * Quat::from_rotation_x(std::f32::consts::PI), media: [0.5, 0.65] }).collect();
        let p = paseo(&c);
        assert!(p.iter().all(|p| p.gira[1] - p.gira[0] > 6.2), "{:?}", p[3]);
        assert_eq!(paseo(&c[..1]).len(), 1);
    }

    #[test]
    fn datos_danados_no_rompen_nada() {
        let b = empaqueta(&pasillo());
        for n in [0, 8, 39, 40, b.len() / 2, b.len() - 1] { assert!(desempaqueta(&b[..n]).is_none()) }
        for i in (0..40).chain((40..b.len()).step_by(97)) { let mut c = b.clone(); c[i] ^= 0x55; let _ = desempaqueta(&c); }
    }

    #[test]
    fn giro_en_32_bits() {
        for q in [Quat::IDENTITY, Quat::from_rotation_y(2.0), Quat::from_xyzw(-0.5, 0.5, -0.5, 0.5), Quat::from_rotation_x(-3.0) * Quat::from_rotation_z(1.0)] { assert!(de_giro32(giro32(q)).dot(q).abs() > 0.99999) }
    }
}
