//! Panorámica de una parada con las dos cámaras: la ultra gran angular da la cobertura y los puntos comunes, y la principal el detalle.
//!
//! 1. Puntos comunes: esquinas repartidas por cada foto, buscadas en las demás cerca de donde las pone la pose inicial (parche deformado y NCC).
//! 2. Ajuste conjunto de las poses, la focal y la distorsión de cada cámara y el paso de una a otra. La profundidad de cada punto sale de la malla y
//!    se trata como dato con error: lo que falle a lo largo de su línea epipolar pesa poco, y así lo cercano no tuerce el ajuste.
//! 3. Centro de la esfera en el eje del giro, no en una foto.
//! 4. Una foto por zona, con las costuras por donde dos fotos ven lo mismo, y mezcla por bandas de frecuencia.
//!
//! Ideas: Brown y Lowe, «Automatic Panoramic Image Stitching using Invariant Features» (IJCV 2007); Burt y Adelson (1983) para la mezcla por bandas;
//! Hedman y Kopf, «Instant 3D Photography» (2018) para el centro. El código es propio.

use crate::{colmap::Photo, mesh::Mesh, panorama::*, textura::{Imagen, bicubica, bilineal}};
use crate::rectas::{Ajuste, Dato, Rigidez};
use glam::{DMat3, DVec2, DVec3, Mat3, Mat4, Vec2, Vec3};
use rayon::prelude::*;
use std::f32::consts::PI;

// ───────────────────────────── Cámaras ─────────────────────────────

/// Lente común a todas las fotos de una cámara. La focal, por foto, es la suya por `f`.
#[derive(Clone, Copy, Debug)]
pub struct Lente { pub f: f64, pub k1: f64, pub k2: f64 }

/// Cámara → mundo.
#[derive(Clone, Copy, Debug)]
pub struct Pose { pub r: DMat3, pub t: DVec3 }

#[derive(Clone, Debug)]
pub struct Rig {
    pub poses: Vec<Pose>,
    pub lentes: [Lente; 2],
    /// De la ultra gran angular a la principal.
    pub paso: Pose,
    /// De cada foto: su toma y su cámara (1 = ultra gran angular).
    pub de: Vec<(usize, usize)>,
}

impl Rig {
    pub fn foto(&self, i: usize) -> Pose {
        let (c, l) = self.de[i];
        let p = self.poses[c];
        if l == 0 { p } else { Pose { r: p.r * self.paso.r, t: p.r * self.paso.t + p.t } }
    }
}

fn proyecta_lente(l: &Lente, k: &[f64; 4], p: DVec3) -> Option<DVec2> {
    if p.z < 0.02 { return None }
    let (x, y) = (p.x / p.z, p.y / p.z);
    let r2 = x * x + y * y;
    let d = l.f * (1.0 + l.k1 * r2 + l.k2 * r2 * r2);
    (r2 < 6.0).then(|| DVec2::new(k[0] * x * d + k[2], k[1] * y * d + k[3]))
}

/// Rayo con z = 1.
fn rayo(l: &Lente, k: &[f64; 4], u: DVec2) -> DVec3 {
    let q = DVec2::new((u.x - k[2]) / k[0], (u.y - k[3]) / k[1]) / l.f;
    let mut p = q;
    for _ in 0..8 { let r2 = p.length_squared(); p = q / (1.0 + l.k1 * r2 + l.k2 * r2 * r2) }
    p.extend(1.0)
}

fn gira(w: DVec3) -> DMat3 { DMat3::from_quat(glam::DQuat::from_scaled_axis(w)) }

// ───────────────────────────── Puntos comunes ─────────────────────────────

struct Gris { w: usize, h: usize, v: Vec<f32> }

/// Un tamaño de una foto: brillo e intrínsecos (fx, fy, cx, cy).
struct Nivel { g: Chica, k: [f64; 4] }

/// En 16 bits (el brillo por 64): hay cientos en memoria.
struct Chica { w: usize, h: usize, v: Vec<u16> }

struct Mirada {
    /// De más fino a más basto.
    niveles: Vec<Nivel>,
    /// Profundidad vista por la foto, a `pw` de ancho. Infinito = no se sabe.
    prof: Vec<f32>,
    pw: usize,
    ph: usize,
    k: [f64; 4],
    w: f64,
    h: f64,
}

fn a_gris(i: &Imagen) -> Gris {
    Gris { w: i.w, h: i.h, v: i.rgb.chunks_exact(3).map(|c| 0.3 * c[0] as f32 + 0.59 * c[1] as f32 + 0.11 * c[2] as f32).collect() }
}

const F_FINA: f64 = 520.0;

impl Mirada {
    fn nueva(f: &Photo, img: &Imagen, malla: &Mesh) -> Self {
        let k = [f.intrinsics.fx as f64, f.intrinsics.fy as f64, f.intrinsics.cx as f64, f.intrinsics.cy as f64];
        let mut niveles = Vec::new();
        for fo in [F_FINA, F_FINA / 2.0] {
            let w = ((f.width as f64 * (fo / k[0]).min(1.0)).round() as usize).min(img.w);
            if niveles.last().is_some_and(|n: &Nivel| n.g.w * 4 <= w * 5) { continue }
            let g = { let g = a_gris(&reduce(img, w)); Chica { w: g.w, h: g.h, v: g.v.iter().map(|v| (v * 64.0 + 0.5) as u16).collect() } };
            let (sx, sy) = (g.w as f64 / f.width as f64, g.h as f64 / f.height as f64);
            niveles.push(Nivel { k: [k[0] * sx, k[1] * sy, k[2] * sx, k[3] * sy], g });
        }
        let pw = 256;
        let ph = (256 * f.height as usize).div_ceil(f.width as usize);
        let a = f.cam_to_world.inverse();
        let prof = profundidad(malla, &|p| a.transform_point3(p), f.intrinsics.scaled(pw as f32 / f.width as f32, ph as f32 / f.height as f32), pw, ph);
        Self { niveles, prof, pw, ph, k, w: f.width as f64, h: f.height as f64 }
    }

    /// Profundidad en un píxel de la foto entera, y su error creíble (relativo). En un salto o donde no se sabe, mucho.
    fn z(&self, u: DVec2) -> (f64, f64) {
        let (x, y) = ((u.x / self.w * self.pw as f64) as isize, (u.y / self.h * self.ph as f64) as isize);
        let (mut lo, mut hi) = (f32::INFINITY, 0.0f32);
        for b in -2..=2 { for a in -2..=2 {
            let z = self.prof[(y + b).clamp(0, self.ph as isize - 1) as usize * self.pw + (x + a).clamp(0, self.pw as isize - 1) as usize];
            (lo, hi) = (lo.min(z), hi.max(z));
        } }
        if !lo.is_finite() { return (3.0, 0.7) }
        let z = self.prof[y.clamp(0, self.ph as isize - 1) as usize * self.pw + x.clamp(0, self.pw as isize - 1) as usize];
        if !hi.is_finite() || hi > lo * 1.15 { return (if z.is_finite() { z } else { lo } as f64, 0.4) }
        (z as f64, 0.03)
    }
}

/// Esquinas repartidas: las dos mejores de cada celda, con dibujo en dos direcciones. En píxeles de la foto entera.
fn esquinas(m: &Mirada) -> Vec<DVec2> {
    let n = &m.niveles[0];
    let (w, h) = (n.g.w, n.g.h);
    let mut fuerza = vec![0.0f32; w * h];
    fuerza.par_chunks_mut(w).enumerate().for_each(|(y, f)| {
        if y < 9 || y + 9 >= h { return }
        for x in 9..w - 9 {
            let (mut a, mut b, mut c) = (0.0, 0.0, 0.0);
            for j in y - 2..=y + 2 { for i in x - 2..=x + 2 {
                let v = |k: usize| n.g.v[k] as f32 / 64.0;
                let (dx, dy) = (v(j * w + i + 1) - v(j * w + i - 1), v((j + 1) * w + i) - v((j - 1) * w + i));
                a += dx * dx; b += dx * dy; c += dy * dy;
            } }
            f[x] = 0.5 * (a + c - ((a - c) * (a - c) + 4.0 * b * b).sqrt()) / 100.0;
        }
    });
    let lado = (w / 20).max(12);
    let mut o = Vec::new();
    for y0 in (0..h).step_by(lado) { for x0 in (0..w).step_by(lado) {
        let mut v: Vec<(f32, usize, usize)> = Vec::new();
        for y in y0.max(1)..(y0 + lado).min(h - 1) { for x in x0.max(1)..(x0 + lado).min(w - 1) {
            let s = fuerza[y * w + x];
            if s > 2.5 && (0..9).all(|k| fuerza[(y + k / 3 - 1) * w + x + k % 3 - 1] <= s) { v.push((s, x, y)) }
        } }
        v.sort_by(|a, b| b.0.total_cmp(&a.0));
        o.extend(v.iter().take(2).map(|p| DVec2::new((p.1 as f64 + 0.5) * m.w / w as f64, (p.2 as f64 + 0.5) * m.h / h as f64)));
    } }
    o
}

/// Un punto visto por dos fotos, en píxeles de cada una entera.
#[derive(Clone, Copy)]
struct Pareja { a: usize, b: usize, ua: DVec2, ub: DVec2, z: f64, sz: f64, /// Error de la medida en píxeles de `b`.
    s: f64, aparte: bool }

const RP: isize = 5;

/// Producto de dos filas de tamaño fijo, de cuatro en cuatro: así el compilador usa instrucciones vectoriales.
#[inline(always)]
fn producto<const N: usize>(a: &[f32; N], b: &[f32; N]) -> f32 {
    let mut l = [0.0f32; 4];
    let mut i = 0;
    while i + 4 <= N { for k in 0..4 { l[k] += a[i + k] * b[i + k] } i += 4 }
    l[0] + l[1] + l[2] + l[3]
}

/// Correlación normalizada de la plantilla `t` (`L`×`L`, sin su media y de norma 1; cada fila, con relleno de ceros hasta `N`) en todas las
/// posiciones de `v`, una de cada `paso`. `f(x, y, correlación)`. `minima`: varianza por debajo de la cual no hay dibujo.
fn correla<const L: usize, const N: usize>(v: &[f32], w: usize, h: usize, t: &[[f32; N]], paso: usize, minima: f32, mut f: impl FnMut(usize, usize, f32)) {
    debug_assert!(N == L + 1 && v.len() > w * h);
    // Sumas acumuladas de v y v².
    let mut s = vec![[0.0f32; 2]; (w + 1) * (h + 1)];
    // Con la media quitada caben en 32 bits sin perder precisión.
    let m = v[(h / 2) * w + w / 2];
    for y in 0..h { let mut a = [0.0f32; 2]; for x in 0..w { let q = v[y * w + x] - m; a[0] += q; a[1] += q * q; let u = s[y * (w + 1) + x + 1]; s[(y + 1) * (w + 1) + x + 1] = [u[0] + a[0], u[1] + a[1]] } }
    let n = (L * L) as f32;
    for y in (0..=h - L).step_by(paso) { for x in (0..=w - L).step_by(paso) {
        let c = |k: usize| s[(y + L) * (w + 1) + x + L][k] - s[y * (w + 1) + x + L][k] - s[(y + L) * (w + 1) + x][k] + s[y * (w + 1) + x][k];
        let st: f32 = t.iter().enumerate().map(|(j, t)| { let o = (y + j) * w + x; producto::<N>(v[o..o + N].try_into().unwrap(), t) }).sum();
        let a = c(0);
        f(x, y, st / (c(1) - a * a / n).max(minima * n).sqrt());
    } }
}

/// Busca en `b` el punto `ua` de `a`, a menos de `radio` radianes de donde se espera.
fn busca(rig: &Rig, m: &[Mirada], a: usize, b: usize, ua: DVec2, radio: f64) -> Option<Pareja> {
    let (pa, pb) = (rig.foto(a), rig.foto(b));
    let (la, lb) = (&rig.lentes[rig.de[a].1], &rig.lentes[rig.de[b].1]);
    let (z, sz) = m[a].z(ua);
    let lleva = |u: DVec2| proyecta_lente(lb, &m[b].k, pb.r.transpose() * (pa.r * (rayo(la, &m[a].k, u) * z) + pa.t - pb.t));
    // El tamaño en que se parecen más.
    let f = m[a].niveles[0].k[0].min(m[b].niveles[0].k[0]);
    let elige = |m: &Mirada| (0..m.niveles.len()).min_by(|&i, &j| { let q = |i: usize| (m.niveles[i].k[0] / f).ln().abs(); q(i).total_cmp(&q(j)) }).unwrap();
    let (na, nb) = (&m[a].niveles[elige(&m[a])], &m[b].niveles[elige(&m[b])]);
    let (ea, eb) = (na.k[0] / m[a].k[0], nb.k[0] / m[b].k[0]);
    let q = lleva(ua)? * eb;
    let r = (radio * nb.k[0]).ceil() as isize;
    let borde = (RP + r + 2) as f64;
    if q.x < borde || q.y < borde || q.x > nb.g.w as f64 - borde || q.y > nb.g.h as f64 - borde { return None }
    let e = 4.0 / ea;
    let (jx, jy) = ((lleva(ua + DVec2::X * e)? * eb - q) / 4.0, (lleva(ua + DVec2::Y * e)? * eb - q) / 4.0);
    let det = jx.x * jy.y - jx.y * jy.x;
    if !(0.25..4.0).contains(&det) { return None }
    // Plantilla: `a` deformada a como se vería en `b`.
    let c = (q.x.floor(), q.y.floor());
    let mut t = [0.0f32; ((2 * RP + 1) * (2 * RP + 1)) as usize];
    let ga = &na.g;
    for (i, t) in t.iter_mut().enumerate() {
        let (x, y) = ((i as isize % (2 * RP + 1) - RP) as f64, (i as isize / (2 * RP + 1) - RP) as f64);
        let (dx, dy) = ((x * jy.y - y * jy.x) / det, (y * jx.x - x * jx.y) / det);
        let (px, py) = (ua.x * ea + dx - 0.5, ua.y * ea + dy - 0.5);
        if px < 0.0 || py < 0.0 || px >= ga.w as f64 - 1.0 || py >= ga.h as f64 - 1.0 { return None }
        let (i, j) = (px as usize, py as usize);
        let (fx, fy) = ((px - i as f64) as f32, (py - j as f64) as f32);
        let g = |o: usize| ga.v[j * ga.w + i + o] as f32 / 64.0;
        *t = (g(0) * (1.0 - fx) + g(1) * fx) * (1.0 - fy) + (g(ga.w) * (1.0 - fx) + g(ga.w + 1) * fx) * fy;
    }
    let n = t.len() as f32;
    let media = t.iter().sum::<f32>() / n;
    let var = t.iter().map(|t| (t - media) * (t - media)).sum::<f32>();
    if var < 6.0 * n { return None }
    t.iter_mut().for_each(|t| *t = (*t - media) / var.sqrt());
    // Todas las posiciones de la ventana de búsqueda.
    const LP: usize = (2 * RP + 1) as usize;
    let filas: [[f32; 12]; LP] = std::array::from_fn(|j| std::array::from_fn(|i| if i < LP { t[j * LP + i] } else { 0.0 }));
    let gb = &nb.g;
    let recorta = |x0: isize, y0: isize, r: isize| -> (Vec<f32>, usize, usize) {
        let (w, h) = ((2 * (r + RP) + 1) as usize, (2 * (r + RP) + 1) as usize);
        let (x0, y0) = ((x0 - r - RP) as usize, (y0 - r - RP) as usize);
        // Uno más: la última fila lee uno de relleno.
        ((y0..y0 + h).flat_map(|y| gb.v[y * gb.w + x0..][..w].iter().map(|v| *v as f32 / 64.0)).chain([0.0]).collect(), w, h)
    };
    let (cx, cy) = (c.0 as isize, c.1 as isize);
    // Basto y luego fino.
    let paso = if r > 6 { 2 } else { 1 };
    let mut mejor = (-1.0f32, 0isize, 0isize);
    let (zona, zw, zh) = recorta(cx, cy, r);
    correla::<LP, 12>(&zona, zw, zh, &filas, paso, 3.0, |x, y, v| if v > mejor.0 { mejor = (v, x as isize - r, y as isize - r) });
    if mejor.0 < 0.6 || mejor.1.abs() >= r || mejor.2.abs() >= r { return None }
    let (zona, zw, zh) = recorta(cx + mejor.1, cy + mejor.2, 2);
    let mut fina = [-1.0f32; 25];
    correla::<LP, 12>(&zona, zw, zh, &filas, 1, 3.0, |x, y, v| fina[y * 5 + x] = v);
    let ncc = |x: isize, y: isize| fina[((y - mejor.2 + 2) * 5 + x - mejor.1 + 2) as usize];
    let mejor = { let mut m = mejor; for y in -1..=1 { for x in -1..=1 { let v = ncc(mejor.1 + x, mejor.2 + y); if v > m.0 { m = (v, mejor.1 + x, mejor.2 + y) } } } m };
    let (v, x, y) = mejor;
    if v < 0.85 || x.abs() >= r || y.abs() >= r { return None }
    let pico = |m: f32, q: f32| { let d = 2.0 * v - m - q; if d > 0.01 { Some((0.5 * (q - m) / d).clamp(-0.5, 0.5)) } else { None } };
    let (fx, fy) = (pico(ncc(x - 1, y), ncc(x + 1, y))?, pico(ncc(x, y - 1), ncc(x, y + 1))?);
    // El centro de la plantilla cae en el centro del píxel `c`: `q` es donde se esperaba y la plantilla se tomó alrededor de `ua`.
    let ub = DVec2::new(c.0 + 0.5 + (x as f32 + fx) as f64, c.1 + 0.5 + (y as f32 + fy) as f64) / eb;
    Some(Pareja { a, b, ua, ub, z, sz, s: 0.5 / eb, aparte: false })
}

/// Fotos con las que comparar cada una: las que más se solapan y, para cerrar la vuelta, algunas de las que menos.
fn vecinas(rig: &Rig, m: &[Mirada], puntos: &[Vec<DVec2>]) -> Vec<(usize, usize)> {
    (0..m.len()).into_par_iter().flat_map_iter(|a| {
        let pa = rig.foto(a);
        let mut v: Vec<(usize, usize)> = (0..m.len()).filter(|&b| b != a).filter_map(|b| {
            let pb = rig.foto(b);
            let n = puntos[a].iter().filter(|u| {
                let x = pa.r * (rayo(&rig.lentes[rig.de[a].1], &m[a].k, **u) * m[a].z(**u).0) + pa.t;
                proyecta_lente(&rig.lentes[rig.de[b].1], &m[b].k, pb.r.transpose() * (x - pb.t)).is_some_and(|u| u.x > 0.0 && u.y > 0.0 && u.x < m[b].w && u.y < m[b].h)
            }).count();
            (n >= 8).then_some((n, b))
        }).collect();
        v.sort_unstable_by(|a, b| b.cmp(a));
        let (cerca, lejos) = v.split_at(v.len().min(8));
        let salto = lejos.len().div_ceil(8).max(1);
        cerca.iter().chain(lejos.iter().step_by(salto)).map(|q| (a, q.1)).collect::<Vec<_>>()
    }).collect()
}

// ───────────────────────────── Ajuste conjunto ─────────────────────────────

/// Globales: focal, k1 y k2 de cada cámara, y el paso entre las dos (giro y sitio).
const G: usize = 12;

fn mueve(rig: &Rig, d: &[f64]) -> Rig {
    let mut o = rig.clone();
    let n = rig.poses.len();
    for (p, d) in o.poses.iter_mut().zip(d.chunks_exact(6)) {
        p.r = gira(DVec3::new(d[0], d[1], d[2])) * p.r;
        p.t += DVec3::new(d[3], d[4], d[5]);
    }
    mueve_g(&mut o.lentes, &mut o.paso, &d[6 * n..]);
    o
}

fn mueve_g(lentes: &mut [Lente; 2], paso: &mut Pose, g: &[f64]) {
    for l in 0..2 { lentes[l].f *= g[3 * l].exp(); lentes[l].k1 += g[3 * l + 1]; lentes[l].k2 += g[3 * l + 2] }
    paso.r = gira(DVec3::new(g[6], g[7], g[8])) * paso.r;
    paso.t += DVec3::new(g[9], g[10], g[11]);
}

/// Error en `b` (píxeles) con la profundidad multiplicada por `e`.
fn error(pa: &Pose, pb: &Pose, la: &Lente, lb: &Lente, m: &[Mirada], p: &Pareja, e: f64) -> Option<DVec2> {
    let x = pa.r * (rayo(la, &m[p.a].k, p.ua) * p.z * e) + pa.t;
    proyecta_lente(lb, &m[p.b].k, pb.r.transpose() * (x - pb.t)).map(|u| u - p.ub)
}

/// Error en desviaciones típicas, descontado lo que explica una profundidad mal medida. Y la base en que está.
fn blanco(r: DVec2, eje: DVec2, s: f64) -> DVec2 {
    let l = eje.length();
    if l < 1e-9 { return r / s }
    let e = eje / l;
    let a = r.dot(e);
    (r - e * a) / s + e * a / (s * s + l * l).sqrt()
}

fn de_pareja(rig: &Rig, m: &[Mirada], p: &Pareja) -> Option<(DVec2, DVec2)> {
    let (pa, pb) = (rig.foto(p.a), rig.foto(p.b));
    let (la, lb) = (&rig.lentes[rig.de[p.a].1], &rig.lentes[rig.de[p.b].1]);
    let r = error(&pa, &pb, la, lb, m, p, 1.0)?;
    Some((r, (error(&pa, &pb, la, lb, m, p, 1.02)? - r) / 0.02 * p.sz))
}

/// Errores creíbles de partida: giro (rad) y sitio (m) de cada toma; focal, k1, k2; paso entre cámaras.
const SIGMAS: ([f64; 2], [f64; G]) = ([0.02, 0.03], [0.02, 0.02, 0.01, 0.02, 0.02, 0.01, 0.03, 0.03, 0.03, 0.02, 0.02, 0.02]);

fn cholesky(h: &mut [f64], b: &mut [f64], n: usize) -> bool {
    for j in 0..n {
        let (arriba, abajo) = h.split_at_mut((j + 1) * n);
        let fj = &mut arriba[j * n..];
        let d = fj[j] - fj[..j].iter().map(|x| x * x).sum::<f64>();
        if d <= 0.0 { return false }
        let d = d.sqrt();
        fj[j] = d;
        let fj = &fj[..j];
        abajo.par_chunks_mut(n).with_min_len(16).for_each(|fi| fi[j] = (fi[j] - fi[..j].iter().zip(fj).map(|(a, b)| a * b).sum::<f64>()) / d);
    }
    for i in 0..n { b[i] = (b[i] - (0..i).map(|k| h[i * n + k] * b[k]).sum::<f64>()) / h[i * n + i] }
    for i in (0..n).rev() { b[i] = (b[i] - (i + 1..n).map(|k| h[k * n + i] * b[k]).sum::<f64>()) / h[i * n + i] }
    true
}

/// `None` = cancelado.
fn ajusta(rig0: &Rig, inicial: &Rig, m: &[Mirada], ps: &[Pareja], sigue: &dyn Fn() -> bool) -> Option<Rig> {
    let nc = rig0.poses.len();
    let n = 6 * nc + G;
    let mut rig = rig0.clone();
    // Lo que se aparta de la partida, en desviaciones típicas.
    let lejos_de = |q: &[Pose; 2], paso: &Pose, t: usize, l: usize| { let p = q[t]; if l == 0 { p } else { Pose { r: p.r * paso.r, t: p.r * paso.t + p.t } } };
    let previa = |r: &Rig| -> Vec<f64> {
        let mut o = Vec::with_capacity(n);
        for (p, q) in r.poses.iter().zip(&inicial.poses) {
            let w = glam::DQuat::from_mat3(&(p.r * q.r.transpose())).to_scaled_axis();
            o.extend(w.to_array().map(|x| x / SIGMAS.0[0]));
            o.extend((p.t - q.t).to_array().map(|x| x / SIGMAS.0[1]));
        }
        for l in 0..2 { let (a, b) = (r.lentes[l], inicial.lentes[l]); o.extend([(a.f / b.f).ln(), a.k1 - b.k1, a.k2 - b.k2]) }
        o.extend(glam::DQuat::from_mat3(&(r.paso.r * inicial.paso.r.transpose())).to_scaled_axis().to_array());
        o.extend((r.paso.t - inicial.paso.t).to_array());
        o[6 * nc..].iter_mut().zip(SIGMAS.1).for_each(|(o, s)| *o /= s);
        o
    };
    for corte in [12.0f64, 6.0, 3.0] {
        let coste = |r: &Rig| ps.par_iter().filter(|p| !p.aparte).map(|p| match de_pareja(r, m, p) {
            Some((e, j)) => corte * corte * (1.0 + blanco(e, j, p.s).length_squared() / (corte * corte)).ln(),
            None => corte * corte * 5.0,
        }).sum::<f64>() + previa(r).iter().map(|x| x * x).sum::<f64>();
        let (mut mu, mut c0) = (1e-3, coste(&rig));
        for _ in 0..12 {
            if !sigue() { return None }
            let nulo = || (vec![0.0f64; n * n], vec![0.0f64; n]);
            let (mut h, mut g) = ps.par_chunks(ps.len().div_ceil(6).max(1)).map(|ps| {
                let (mut h, mut g) = nulo();
                for p in ps.iter().filter(|p| !p.aparte) {
                    let Some((r, eje)) = de_pareja(&rig, m, p) else { continue };
                    let r0 = blanco(r, eje, p.s);
                    let peso = 1.0 / (1.0 + r0.length_squared() / (corte * corte));
                    let ((ca, la), (cb, lb)) = (rig.de[p.a], rig.de[p.b]);
                    let mut ix = [0usize; 24];
                    let mut j = [DVec2::ZERO; 24];
                    for k in 0..24 {
                        let e = 1e-5;
                        let (mut q, mut lentes, mut paso) = ([rig.poses[ca], rig.poses[cb]], rig.lentes, rig.paso);
                        if k < 12 {
                            let mut d = [0.0; 6];
                            d[k % 6] = e;
                            // La misma toma vista por las dos cámaras se mueve entera.
                            for t in 0..2 { if t == k / 6 || ca == cb { let t = &mut q[t]; t.r = gira(DVec3::new(d[0], d[1], d[2])) * t.r; t.t += DVec3::new(d[3], d[4], d[5]) } }
                            if ca == cb && k >= 6 { continue }
                            ix[k] = 6 * if k < 6 { ca } else { cb } + k % 6;
                        } else {
                            let mut d = [0.0; G];
                            d[k - 12] = e;
                            mueve_g(&mut lentes, &mut paso, &d);
                            ix[k] = 6 * nc + k - 12;
                        }
                        if let Some(r1) = error(&lejos_de(&q, &paso, 0, la), &lejos_de(&q, &paso, 1, lb), &lentes[la], &lentes[lb], m, p, 1.0) { j[k] = blanco((r1 - r) / e, eje, p.s) }
                    }
                    for a in 0..24 {
                        if j[a] == DVec2::ZERO { continue }
                        g[ix[a]] += peso * j[a].dot(r0);
                        for b in 0..24 { if ix[b] <= ix[a] && j[b] != DVec2::ZERO { h[ix[a] * n + ix[b]] += peso * j[a].dot(j[b]) } }
                    }
                }
                (h, g)
            }).reduce(nulo, |mut a, b| { a.0.iter_mut().zip(&b.0).for_each(|(a, b)| *a += b); a.1.iter_mut().zip(&b.1).for_each(|(a, b)| *a += b); a });
            for (i, p) in previa(&rig).iter().enumerate() {
                let s = if i < 6 * nc { SIGMAS.0[i % 6 / 3] } else { SIGMAS.1[i - 6 * nc] };
                h[i * n + i] += 1.0 / (s * s);
                g[i] += p / s;
            }
            let mut mejora = 0.0;
            for _ in 0..6 {
                let (mut l, mut d) = (h.clone(), g.iter().map(|g| -g).collect::<Vec<_>>());
                for i in 0..n { l[i * n + i] *= 1.0 + mu }
                if cholesky(&mut l, &mut d, n) {
                    let q = mueve(&rig, &d);
                    let c = coste(&q);
                    if c < c0 { mejora = (c0 - c) / c0; (rig, c0, mu) = (q, c, (mu * 0.2).max(1e-9)); break }
                }
                mu *= 8.0;
            }
            if mejora < 1e-4 { break }
        }
    }
    Some(rig)
}

#[derive(Clone, Debug, Default)]
pub struct Cuentas {
    pub parejas: usize,
    /// Error en los puntos apartados, en píxeles de una esfera de 8192: mediana y 90 %, antes y después.
    pub antes: [f32; 2],
    pub despues: [f32; 2],
    pub aceptado: bool,
}

/// Poses y lentes ajustadas para que las fotos casen. Si en los puntos apartados no mejora, las de partida.
/// `lee(i)`: la foto `i`, al tamaño que sea; de cada una se guarda poco.
/// `sigue` recibe 0..1 y devuelve `false` para cancelar (error «cancelado»).
pub fn alinea(fotos: &[Photo], lee: &(dyn Fn(usize) -> Result<Imagen, String> + Sync), malla: &Mesh, sigue: &(dyn Fn(f32) -> bool + Sync)) -> Result<(Rig, Cuentas), String> {
    let sigue = |x: f32| if sigue(x) { Ok(()) } else { Err("cancelado".to_string()) };
    let mut m: Vec<Mirada> = Vec::with_capacity(fotos.len());
    for g in (0..fotos.len()).collect::<Vec<_>>().chunks(a_la_vez(fotos)) {
        sigue(0.5 * m.len() as f32 / fotos.len() as f32)?;
        m.extend(g.par_iter().map(|&i| Ok(Mirada::nueva(&fotos[i], &lee(i)?, malla))).collect::<Result<Vec<_>, String>>()?);
    }
    // Tomas: `u00012.jpg` va con `00012.jpg`.
    let mut tomas: Vec<&str> = Vec::new();
    let mut poses: Vec<Pose> = Vec::new();
    let mut de = vec![(0, 0); fotos.len()];
    for l in 0..2 { for (i, f) in fotos.iter().enumerate() {
        if ultra(f) != (l == 1) { continue }
        let n = f.name.trim_start_matches('u');
        let c = tomas.iter().position(|t| *t == n).unwrap_or_else(|| {
            tomas.push(n);
            let c = f.cam_to_world.as_dmat4();
            poses.push(Pose { r: DMat3::from_mat4(c), t: c.w_axis.truncate() });
            tomas.len() - 1
        });
        de[i] = (c, l);
    } }
    let nada = Lente { f: 1.0, k1: 0.0, k2: 0.0 };
    // El paso entre cámaras, de la primera toma con las dos.
    let mut paso = Pose { r: DMat3::IDENTITY, t: DVec3::ZERO };
    if let Some(i) = (0..fotos.len()).find(|&i| de[i].1 == 1 && de.iter().any(|d| *d == (de[i].0, 0))) {
        let (c, p) = (fotos[i].cam_to_world.as_dmat4(), poses[de[i].0]);
        paso = Pose { r: p.r.transpose() * DMat3::from_mat4(c), t: p.r.transpose() * (c.w_axis.truncate() - p.t) };
    }
    let inicial = Rig { poses, lentes: [nada; 2], paso, de };
    let puntos: Vec<Vec<DVec2>> = m.par_iter().map(esquinas).collect();
    let mut rig = inicial.clone();
    let mut ps = Vec::new();
    for (vez, radio) in [0.04, 0.012].into_iter().enumerate() {
        let va = 0.5 + 0.25 * vez as f32;
        sigue(va)?;
        let pares = vecinas(&rig, &m, &puntos);
        ps = Vec::new();
        for l in pares.chunks(400) {
            sigue(va + 0.02)?;
            ps.par_extend(l.par_iter().flat_map_iter(|&(a, b)| {
            let v: Vec<Pareja> = puntos[a].iter().filter_map(|&u| busca(&rig, &m, a, b, u, radio)).collect();
            // Pocas parejas entre dos fotos suelen ser casualidades.
            if v.len() < 6 { Vec::new() } else { v }
        }));
        }
        ps.iter_mut().enumerate().for_each(|(i, p)| p.aparte = (i * 2654435761) >> 7 & 15 == 0);
        if ps.len() < 30 { return Ok((inicial, Cuentas::default())) }
        // Con unas decenas de miles sobra: una de cada tantas, y las apartadas todas, que solo se miden.
        let salto = (ps.len() / 24000).max(1);
        let algunas: Vec<Pareja> = ps.iter().filter(|p| !p.aparte).step_by(salto).copied().collect();
        rig = ajusta(&rig, &inicial, &m, &algunas, &|| sigue(va + 0.1).is_ok()).ok_or("cancelado")?;
    }
    let mide = |r: &Rig| -> [f32; 2] {
        let mut e: Vec<f32> = ps.iter().filter(|p| p.aparte).filter_map(|p| { let (e, j) = de_pareja(r, &m, p)?; Some((blanco(e, j, p.s).length() * p.s / m[p.b].k[0] * 8192.0 / std::f64::consts::TAU) as f32) }).collect();
        e.sort_by(f32::total_cmp);
        if e.is_empty() { return [f32::INFINITY; 2] }
        [e[e.len() / 2], e[e.len() * 9 / 10]]
    };
    let mut c = Cuentas { parejas: ps.len(), antes: mide(&inicial), despues: mide(&rig), aceptado: false };
    c.aceptado = c.despues[0] < c.antes[0];
    Ok(if c.aceptado { (rig, c) } else { (inicial, c) })
}

/// Fotos enteras que conviene tener abiertas a la vez: cada una de 12 MP son 36 MB, por muchos núcleos que haya.
pub(crate) fn a_la_vez(fotos: &[Photo]) -> usize {
    if fotos.iter().any(|f| f.width as usize * f.height as usize > 6_000_000) { 3 } else { rayon::current_num_threads().max(1) }
}

pub fn ultra(f: &Photo) -> bool { f.name.starts_with('u') }

/// Una foto con su pose y la focal de su lente ajustadas.
pub fn colocada(f: &Photo, rig: &Rig, i: usize) -> Photo {
    let (l, p) = (rig.lentes[rig.de[i].1], rig.foto(i));
    let mut o = f.clone();
    o.cam_to_world = Mat4::from_mat3_translation(Mat3::from_quat(glam::DQuat::from_mat3(&p.r).as_quat().normalize()), p.t.as_vec3());
    o.intrinsics.fx *= l.f as f32;
    o.intrinsics.fy *= l.f as f32;
    o
}

/// La foto con su pose y su lente ajustadas, y la imagen sin distorsión.
pub fn endereza(f: &Photo, img: Imagen, rig: &Rig, i: usize) -> (Photo, Imagen) {
    let (l, o) = (rig.lentes[rig.de[i].1], colocada(f, rig, i));
    let (k, n) = (f.intrinsics, o.intrinsics);
    let r2 = ((f.width as f64 / k.fx as f64).powi(2) + (f.height as f64 / k.fy as f64).powi(2)) / 4.0;
    if (l.k1 * r2 + l.k2 * r2 * r2).abs() * r2.sqrt() * (k.fx as f64) < 0.3 { return (o, img) }
    let (sx, sy) = (img.w as f32 / f.width as f32, img.h as f32 / f.height as f32);
    let mut rgb = vec![0u8; img.w * img.h * 3];
    rgb.par_chunks_mut(img.w * 3).enumerate().for_each(|(y, fila)| for x in 0..img.w {
        let (a, b) = (((x as f32 + 0.5) / sx - n.cx) / n.fx, ((y as f32 + 0.5) / sy - n.cy) / n.fy);
        let r2 = (a * a + b * b) as f64;
        let d = (1.0 + l.k1 * r2 + l.k2 * r2 * r2) as f32;
        let c = bicubica(&img, (a * d * n.fx + n.cx) * sx, (b * d * n.fy + n.cy) * sy);
        (0..3).for_each(|q| fila[x * 3 + q] = c[q].round().clamp(0.0, 255.0) as u8);
    });
    (o, Imagen { w: img.w, h: img.h, rgb })
}

/// El punto más cercano a los ejes de todas las cámaras: el eje del giro.
pub fn centro(fotos: &[Photo]) -> Vec3 {
    let c: Vec<DVec3> = fotos.iter().map(|f| f.cam_to_world.w_axis.truncate().as_dvec3()).collect();
    let medio = c.iter().sum::<DVec3>() / c.len() as f64;
    let (mut a, mut b) = (DMat3::ZERO, DVec3::ZERO);
    for (f, c) in fotos.iter().zip(&c) {
        let d = f.cam_to_world.z_axis.truncate().as_dvec3().normalize();
        let q = DMat3::IDENTITY - DMat3::from_cols(d * d.x, d * d.y, d * d.z) + DMat3::IDENTITY * 0.1;
        a += q;
        b += (q - DMat3::IDENTITY * 0.1) * *c + medio * 0.1;
    }
    let x = a.inverse() * b;
    (medio + (x - medio).clamp_length_max(0.5)).as_vec3()
}

// ───────────────────────────── Quién pinta qué ─────────────────────────────

/// Ancho de la rejilla en que se decide.
const W: usize = 1024;
const H: usize = 512;
/// Candidatas por celda.
const K: usize = 6;
const SIN: u16 = u16::MAX;

/// Trozo de la rejilla: `x0` en 0..W, y puede pasar del borde derecho al izquierdo.
#[derive(Clone, Copy, Default)]
struct Marco { x0: usize, y0: usize, w: usize, h: usize }

impl Marco {
    /// El menor que abarca lo que vale, con `margen` celdas alrededor.
    fn de(vale: impl Fn(usize) -> bool, margen: usize) -> Self {
        let (mut cols, mut y0, mut y1) = (vec![false; W], H, 0);
        for y in 0..H { for x in 0..W { if vale(y * W + x) { cols[x] = true; y0 = y0.min(y); y1 = y } } }
        if y0 == H { return Self::default() }
        // Empieza tras el hueco más largo.
        let (mut ini, mut hueco, mut racha) = (0usize, 0usize, 0usize);
        for x in 0..2 * W { if cols[x % W] { if racha > hueco { (hueco, ini) = (racha.min(W), x % W) } racha = 0 } else { racha += 1 } }
        let w = W - hueco.min(W - 1);
        let (y0, y1) = (y0.saturating_sub(margen), (y1 + margen).min(H - 1));
        if w + 2 * margen >= W { Self { x0: 0, y0, w: W, h: y1 - y0 + 1 } } else { Self { x0: (ini + W - margen) % W, y0, w: w + 2 * margen, h: y1 - y0 + 1 } }
    }
    #[inline]
    fn en(&self, i: usize) -> Option<usize> {
        let (x, y) = ((i % W + W - self.x0) % W, (i / W).wrapping_sub(self.y0));
        (x < self.w && y < self.h).then(|| y * self.w + x)
    }
    fn recorta<T: Copy>(&self, v: &[T]) -> Vec<T> { (0..self.h).flat_map(|y| (0..self.w).map(move |x| (self.y0 + y) * W + (self.x0 + x) % W)).map(|i| v[i]).collect() }
    /// Lectura bilineal en coordenadas de la rejilla entera; fuera, lo del borde. `e`: celdas de la rejilla por cada una de `d`, que mide `w`×`h`.
    #[inline]
    fn lee(&self, d: &[f32], w: usize, h: usize, e: f32, x: f32, y: f32) -> f32 {
        let mut u = (x - self.x0 as f32).rem_euclid(W as f32);
        if self.w < W && u > 0.5 * (self.w + W) as f32 { u -= W as f32 }
        let (x, y) = (u / e - 0.5, (y - self.y0 as f32) / e - 0.5);
        let (i, j) = (x.floor(), y.floor());
        let (tx, ty) = (x - i, y - j);
        let vuelta = self.w == W;
        let q = |a: isize, b: isize| {
            let x = i as isize + a;
            d[(j as isize + b).clamp(0, h as isize - 1) as usize * w + if vuelta { x.rem_euclid(w as isize) } else { x.clamp(0, w as isize - 1) } as usize]
        };
        (q(0, 0) * (1.0 - tx) + q(1, 0) * tx) * (1.0 - ty) + (q(0, 1) * (1.0 - tx) + q(1, 1) * tx) * ty
    }
}

/// Lo que ve una foto, en su trozo de la rejilla.
#[derive(Default)]
struct Capa {
    m: Marco,
    /// Distancia al centro (m), completada donde no llega.
    d: Vec<f32>,
    /// 0 = la foto no llega; si no, 1 más lo que se deforma ahí (hasta 255).
    vale: Vec<u8>,
    color: Vec<[u8; 3]>,
    /// Qué punto de la foto (x/z, y/z) enseña cada dirección, en el plano x/z, y/z de una cámara puesta en el centro y girada como ella.
    hoja: Ajuste,
    /// Mundo → cámara.
    giro: Mat3,
    /// Dónde ha de casar con la foto de al lado, por celda.
    fijos: std::collections::BTreeMap<usize, Dato>,
}

impl Capa {
    /// Punto de la foto (x/z, y/z) que se ve en una dirección.
    #[inline]
    fn cae(&self, o: Vec3) -> Option<Vec2> { self.hoja.lamina.mira(plano(self.giro * o)?) }
    fn distancia(&self, o: Vec3) -> f32 { let (x, y) = celda_de(o); self.m.lee(&self.d, self.m.w, self.m.h, 1.0, x, y) }
    #[inline]
    fn ve(&self, i: usize) -> Option<usize> { self.m.en(i).filter(|&j| self.vale[j] > 0) }
}

/// Direcciones a menos de unos 80° del eje, a su plano.
#[inline]
fn plano(v: Vec3) -> Option<Vec2> { (v.z > 0.17 * v.length()).then(|| Vec2::new(v.x / v.z, v.y / v.z)) }

/// Sitio de una dirección en la rejilla.
fn celda_de(o: Vec3) -> (f32, f32) {
    let (lon, lat) = angulos(o);
    (((lon - Zona::ENTERA.lon.0) / (2.0 * PI)).rem_euclid(1.0) * W as f32, (0.5 - lat / PI) * H as f32)
}

fn dir(x: f32, y: f32, w: f32, h: f32) -> Vec3 { Zona::ENTERA.direccion(x / w, y / h) }

/// Desenfoque de `s` celdas (medidas en ángulo: hacia los polos, más celdas a lo ancho). Tres medias móviles por eje. `v`: `w` de ancho; su fila
/// `y` es la `y0 + y` de una rejilla de `alto`. `vuelta`: el borde derecho sigue en el izquierdo.
fn suaviza<const N: usize>(v: &mut [[f32; N]], w: usize, y0: usize, alto: usize, vuelta: bool, s: f32) {
    if s <= 0.0 || v.is_empty() { return }
    let h = v.len() / w;
    let radio = |s: f32, l: usize| ((((4.0 * s * s + 1.0).sqrt() - 1.0) / 2.0).round() as usize).clamp(1, (l / 2).max(2) - 1);
    let mut a = vec![[0.0f32; N]; w];
    for (y, f) in v.chunks_exact_mut(w).enumerate() {
        let r = radio(s / (PI * ((y0 + y) as f32 + 0.5) / alto as f32).sin(), w) as isize;
        let p = 1.0 / (2 * r + 1) as f64;
        let i = |x: isize| if vuelta { if x < 0 { x + w as isize } else if x >= w as isize { x - w as isize } else { x } } else { x.clamp(0, w as isize - 1) } as usize;
        for _ in 0..3 {
            a.copy_from_slice(f);
            let mut t = [0.0f64; N];
            for k in -r..=r { let q = a[i(k)]; (0..N).for_each(|n| t[n] += q[n] as f64) }
            for (x, f) in f.iter_mut().enumerate() {
                let (e, q) = (a[i(x as isize + r + 1)], a[i(x as isize - r)]);
                for n in 0..N { f[n] = (t[n] * p) as f32; t[n] += e[n] as f64 - q[n] as f64 }
            }
        }
    }
    let r = radio(s, h.max(4)) as isize;
    let p = 1.0 / (2 * r + 1) as f64;
    // Por bandas de columnas: las filas que salen de la ventana hay que recordarlas.
    let mut antes = vec![[0.0f32; N]; w * (r as usize + 1)];
    let mut t = vec![[0.0f64; N]; w];
    for _ in 0..3 {
        t.iter_mut().for_each(|t| *t = [0.0; N]);
        let borde = |y: isize| y.clamp(0, h as isize - 1) as usize * w;
        for k in -r..=r { let o = borde(k); for x in 0..w { for n in 0..N { t[x][n] += v[o + x][n] as f64 } } }
        let l = r as usize + 1;
        let primera = v[..w].to_vec();
        for y in 0..h as isize {
            let hueco = y as usize % l * w;
            // Sale la fila y − r: ya está pisada, salvo que se repita la primera.
            let e = borde(y + r + 1);
            let fila = y as usize * w;
            for x in 0..w {
                let propia = v[fila + x];
                for n in 0..N { v[fila + x][n] = (t[x][n] * p) as f32 }
                // Se guarda la propia; la que sale es la de hace r filas.
                let sale = if y - r <= 0 { primera[x] } else { antes[(y - r) as usize % l * w + x] };
                antes[hueco + x] = propia;
                let sale = if r == 0 { propia } else { sale };
                let entra = if e == fila { propia } else { v[e + x] };
                for n in 0..N { t[x][n] += entra[n] as f64 - sale[n] as f64 }
            }
        }
    }
}

/// Celdas a menos de dos desenfoques de un salto de distancia y a la vista de la foto.
fn saltos(q: &[[f32; 1]], vale: &[bool], s: f32) -> Vec<bool> {
    const B: usize = 8;
    let (bw, bh) = (W / B, H / B);
    let mut m = vec![(f32::MAX, 0.0f32, false); bw * bh];
    for i in 0..W * H { let b = &mut m[i / W / B * bw + i % W / B]; b.0 = b.0.min(q[i][0]); b.1 = b.1.max(q[i][0]); b.2 |= vale[i] }
    let r = (2.0 * s / B as f32).ceil() as isize;
    let cerca: Vec<bool> = (0..bw * bh).map(|i| {
        let (x, y) = ((i % bw) as isize, (i / bw) as isize);
        // Hacia los polos hay que mirar más columnas.
        let rx = ((r as f32 / (PI * (y as f32 + 0.5) / bh as f32).sin()).ceil() as isize).min(8);
        let (mut lo, mut hi, mut hay) = (f32::MAX, 0.0f32, false);
        for b in -r..=r { for a in -rx..=rx {
            let b = &m[(y + b).clamp(0, bh as isize - 1) as usize * bw + (x + a).rem_euclid(bw as isize) as usize];
            (lo, hi, hay) = (lo.min(b.0), hi.max(b.1), hay || b.2);
        } }
        hay && hi > 1.25 * lo
    }).collect();
    (0..W * H).map(|i| cerca[i / W / B * bw + i % W / B]).collect()
}

/// Mediana junto a los saltos: el contorno de la malla va a mordiscos.
fn mediana(q: &mut [[f32; 1]], junto: &[bool]) {
    const R: isize = 5;
    let a: Vec<f32> = q.iter().map(|q| q[0]).collect();
    // En redondo: una ventana cuadrada deja esquinas.
    let disco: Vec<(isize, isize)> = (-R..=R).flat_map(|b| (-R..=R).map(move |d| (d, b))).filter(|(d, b)| b * b + d * d <= R * R + 1).collect();
    let mut v = [0.0f32; 128];
    for y in 0..H {
        if !junto[y * W..][..W].iter().any(|j| *j) { continue }
        let ancho = (1.0 / (PI * (y as f32 + 0.5) / H as f32).sin()).min(6.0);
        let sitio = |d: isize, b: isize| ((y as isize + b).clamp(0, H as isize - 1) * W as isize, (d as f32 * ancho).round() as isize);
        let puntos: Vec<(isize, isize)> = disco.iter().map(|&(d, b)| sitio(d, b)).collect();
        let guardia: Vec<(isize, isize)> = [(0, 0), (R, 0), (-R, 0), (0, R), (0, -R), (R, R), (-R, R), (R, -R), (-R, -R)].map(|(d, b)| sitio(d, b)).to_vec();
        for x in 0..W {
            if !junto[y * W + x] { continue }
            let lee = |p: &(isize, isize)| a[(p.0 + (x as isize + p.1 + W as isize) % W as isize) as usize];
            let (lo, hi) = guardia.iter().fold((f32::MAX, 0.0f32), |m, p| { let v = lee(p); (m.0.min(v), m.1.max(v)) });
            if hi < 1.15 * lo { continue }
            for (v, p) in v.iter_mut().zip(&puntos) { *v = lee(p) }
            q[y * W + x][0] = *v[..puntos.len()].select_nth_unstable_by(puntos.len() / 2, f32::total_cmp).1;
        }
    }
}

/// Suaviza cada superficie por su lado: promediar lo de delante con el fondo da una distancia que no existe, y la foto se retuerce junto al contorno.
fn alisa(q: &[[f32; 1]], vale: &[bool], s: f32, junto: &[bool], salida: &mut [[f32; 1]]) {
    /// Diferencia relativa que ya es otra superficie.
    const CORTE: f32 = 0.3;
    // Distancia inversa y cuánto cuenta.
    let mut a: Vec<[f32; 2]> = q.iter().zip(vale).map(|(q, v)| [q[0], if *v { 1.0 } else { 0.02 }]).collect();
    for _ in 0..2 {
        for y in 0..H {
            if !junto[y * W..][..W].iter().any(|j| *j) { continue }
            let ancho = (1.0 / (PI * (y as f32 + 0.5) / H as f32).sin()).min(8.0);
            let puntos: Vec<(isize, isize, f32)> = (-4..=4isize).flat_map(|b| (-4..=4isize).map(move |d| (d, b))).filter_map(|(d, b)| {
                let yy = y as isize + (b as f32 * s * 0.5).round() as isize;
                (yy >= 0 && yy < H as isize).then(|| (yy * W as isize, (d as f32 * s * 0.5 * ancho).round() as isize, PESO[(b * b + d * d) as usize]))
            }).collect();
            for x in 0..W {
                let i = y * W + x;
                if !junto[i] { continue }
                let c = a[i][0];
                let (mut t, mut n) = (c * 0.05, 0.05);
                for p in &puntos {
                    let [v, cuenta] = a[(p.0 + (x as isize + p.1 + W as isize) % W as isize) as usize];
                    let r = (v - c) / (CORTE * c.max(v));
                    if r.abs() > 2.0 { continue }
                    let u = 1.0 + r * r;
                    let p = p.2 * cuenta / (u * u);
                    t += p * v;
                    n += p;
                }
                salida[i][0] = t / n;
            }
        }
        a.iter_mut().zip(junto).zip(&*salida).for_each(|((a, j), o)| if *j { a[0] = o[0] });
    }
}

/// exp(−r²/8) para r² de 0 a 32.
static PESO: std::sync::LazyLock<[f32; 33]> = std::sync::LazyLock::new(|| std::array::from_fn(|r| (-(r as f32) * 0.125).exp()));

/// Cuánto se sigue el relieve más allá de la foto (celdas): es lo que alcanza la banda más ancha de la mezcla.
const MARGEN: usize = 48;

fn capa(v: &Vista, f: &Photo, img: &Imagen, p: &Punto, w: &Pesos) -> Capa {
    let d = proyecta(v, p, None, W, H);
    let vale: Vec<bool> = d.iter().map(|d| d.is_finite()).collect();
    let m = Marco::de(|i| vale[i], MARGEN);
    if m.w == 0 { return Capa::default() }
    let mut q: Vec<[f32; 1]> = d.iter().map(|d| [if d.is_finite() { 1.0 / d } else { 0.0 }]).collect();
    drop(d);
    let mut s: Vec<f32> = vale.iter().map(|v| *v as u8 as f32).collect();
    completa(&mut q, &mut s, W, H, true);
    drop(s);
    // Con un suavizado corriente donde la superficie es una; junto a los saltos, cada superficie por su lado. Donde la foto no llega, casi no cuenta.
    let mut crudo = q.clone();
    let filas = m.y0 * W..(m.y0 + m.h) * W;
    let mut t: Vec<[f32; 2]> = q[filas.clone()].iter().zip(&vale[filas.clone()]).map(|(q, v)| { let f = if *v { 1.0 } else { 0.02 }; [q[0] * f, f] }).collect();
    suaviza(&mut t, W, m.y0, H, true, w.suave);
    q[filas.clone()].iter_mut().zip(&t).for_each(|(q, t)| q[0] = t[0] / t[1].max(1e-6));
    drop(t);
    let junto = saltos(&crudo, &vale, w.suave);
    for _ in 0..2 { mediana(&mut crudo, &junto) }
    alisa(&crudo, &vale, w.suave, &junto, &mut q);
    // Una transición mínima, que quita los escalones de la rejilla.
    suaviza(&mut q[filas], W, m.y0, H, true, 1.5);
    let celda = |x: usize, y: usize| (m.y0 + y) * W + (m.x0 + x) % W;
    let (a, giro) = (f.cam_to_world.inverse(), Mat3::from_mat4(f.cam_to_world).transpose());
    let hacia = |i: usize| dir((i % W) as f32 + 0.5, (i / W) as f32 + 0.5, W as f32, H as f32);
    // Lo que dice la distancia: qué punto de la foto se ve en cada dirección.
    let medida = |i: usize| plano(a.transform_point3(p.centro + hacia(i) / q[i][0].max(0.01)));
    let vistas: Vec<usize> = (0..m.w * m.h).map(|j| celda(j % m.w, j / m.w)).filter(|&i| vale[i]).collect();
    // Repartidos, unos diez mil: uno de cada `salto` a lo ancho y a lo alto.
    let salto = ((vistas.len() as f32 / 10000.0).sqrt().ceil() as usize).max(1);
    let datos: Vec<Dato> = vistas.iter().filter(|&&i| i % W % salto == 0 && i / W % salto == 0).filter_map(|&i| Some(Dato { q: plano(giro * hacia(i))?, u: medida(i)?, w: 1.0 })).collect();
    let kf = f.intrinsics.scaled(img.w as f32 / f.width as f32, img.h as f32 / f.height as f32);
    let g = a_gris(img);
    let u = |p: Vec2| Vec2::new((p.x - kf.cx) / kf.fx, (p.y - kf.cy) / kf.fy);
    let rectas = crate::rectas::segmentos(&g.v, g.w, g.h, 0.05 * kf.fx).iter().map(|s| (u(s.a), u(s.b))).collect();
    let Some(hoja) = Ajuste::nuevo(&datos, rectas, w.nudos, w.rigidez) else { return Capa::default() };
    // Al detalle de la rejilla: que comparar dos fotos no dependa de cuál es más nítida.
    let c = reduce(img, ((f.width as f32 * W as f32 / (2.0 * PI) / f.intrinsics.fx) as usize).clamp(32, img.w));
    let k = f.intrinsics.scaled(c.w as f32 / f.width as f32, c.h as f32 / f.height as f32);
    let sitio: Vec<Option<Vec2>> = (0..m.w * m.h).map(|j| hoja.lamina.mira(plano(giro * hacia(celda(j % m.w, j / m.w)))?)).collect();
    let (ancho, alto) = (c.w as f32, c.h as f32);
    let color: Vec<[u8; 3]> = (0..m.w * m.h).map(|j| if vale[celda(j % m.w, j / m.w)] { sitio[j].map_or([0; 3], |u| bilineal(&c, u.x * k.fx + k.cx, u.y * k.fy + k.cy).map(|c| c as u8)) } else { [0; 3] }).collect();
    // Dónde la lámina no se fía de la foto: plegada, estirada o lejos de lo que dice la distancia.
    let cuanto = (0..m.w * m.h).map(|j| {
        let (x, y) = (j % m.w, j / m.w);
        let i = celda(x, y);
        let Some(o) = sitio[j].filter(|_| vale[i]) else { return 0 };
        let (px, py) = (o.x * k.fx + k.cx, o.y * k.fy + k.cy);
        if px < 0.0 || py < 0.0 || px > ancho || py > alto { return 0 }
        let resto = medida(i).map_or(1.0, |v| (v - o).length() / w.resto);
        let e = if x + 1 < m.w { x + 1 } else if m.w == W { 0 } else { x };
        let (Some(u), Some(v)) = (sitio[y * m.w + e], if y + 1 < m.h { sitio[j + m.w] } else { None }) else { return 1 + (resto.min(1.0) * 254.0) as u8 };
        let (Some(q0), Some(qx), Some(qy)) = (plano(giro * hacia(i)), plano(giro * hacia(celda(e, y))), plano(giro * hacia(celda(x, y + 1)))) else { return 1 };
        let r = (u - o).perp_dot(v - o) / (qx - q0).perp_dot(qy - q0);
        // Lo que crecería por estar la foto más cerca o más lejos que el centro no es estirar.
        let r = r * { let d = 1.0 / q[i][0].max(0.01); (a.transform_point3(p.centro + hacia(i) * d).length() / d).powi(2) };
        let goma = if r <= 0.2 { 1.0 } else { (r.ln().abs() / 1.6 - 0.35) / 0.65 };
        1 + (goma.max(resto).clamp(0.0, 1.0) * 254.0) as u8
    }).collect();
    let d = m.recorta(&q).iter().map(|q| 1.0 / q[0].max(0.01)).collect();
    Capa { m, d, vale: cuanto, color, hoja, giro, fijos: Default::default() }
}

/// Ganancia de cada foto y canal para que los solapes se vean igual. Mínimos cuadrados sobre logaritmos, con la media en 1.
fn iguala_capas(c: &[Capa]) -> Vec<[f32; 3]> {
    let n = c.len();
    let pares: Vec<(usize, usize, [f64; 3], f64)> = (0..n).flat_map(|a| (a + 1..n).map(move |b| (a, b))).collect::<Vec<_>>().into_par_iter().filter_map(|(a, b)| {
        let mut v: [Vec<f32>; 3] = Default::default();
        for i in (0..W * H).step_by(7) {
            let (Some(j), Some(l)) = (c[a].ve(i), c[b].ve(i)) else { continue };
            let (p, q) = (c[a].color[j].map(f32::from), c[b].color[l].map(f32::from));
            // Ni quemado ni negro: ahí el cociente no dice nada.
            if (0..3).any(|k| p[k].max(q[k]) > 245.0 || p[k].min(q[k]) < 8.0) { continue }
            (0..3).for_each(|k| v[k].push((p[k] / q[k]).ln()));
        }
        if v[0].len() < 60 { return None }
        Some((a, b, v.map_mut(|v| { let m = v.len() / 2; *v.select_nth_unstable_by(m, f32::total_cmp).1 as f64 }), v[0].len() as f64))
    }).collect();
    let mut g = vec![[0.0f64; 3]; n];
    let total: f64 = pares.iter().map(|p| p.3).sum::<f64>().max(1.0) / n as f64;
    for k in 0..3 {
        let mut h = vec![0.0; n * n];
        let mut b = vec![0.0; n];
        for (i, j, l, q) in &pares {
            let q = q / total;
            h[i * n + i] += q; h[j * n + j] += q; h[i.max(j) * n + i.min(j)] -= q;
            b[*i] -= q * l[k]; b[*j] += q * l[k];
        }
        (0..n).for_each(|i| h[i * n + i] += 0.02);
        if cholesky(&mut h, &mut b, n) { (0..n).for_each(|i| g[i][k] = b[i]) }
    }
    g.iter().map(|g| g.map(|g| g.clamp(-1.0, 1.0).exp() as f32)).collect()
}

trait MapMut { type T; fn map_mut<R: Copy + Default>(self, f: impl FnMut(&mut Self::T) -> R) -> [R; 3]; }
impl MapMut for &mut [Vec<f32>; 3] {
    type T = Vec<f32>;
    fn map_mut<R: Copy + Default>(self, mut f: impl FnMut(&mut Vec<f32>) -> R) -> [R; 3] { let mut o = [R::default(); 3]; for (o, v) in o.iter_mut().zip(self.iter_mut()) { *o = f(v) } o }
}

/// Pesos de la elección. Todos se comparan con el de cruzar una costura.
#[derive(Clone, Copy, Debug)]
pub struct Pesos {
    /// Por radián entre mirar el punto desde la foto y desde el centro: lo que más deforma.
    pub giro: f32,
    /// Por cada vez que la foto es la mitad de nítida de lo que pide la esfera.
    pub nitidez: f32,
    pub borde: f32,
    /// Por ser de la ultra gran angular: a igual tamaño de píxel, su óptica ve menos.
    pub ultra: f32,
    /// Por estar plegada o estirada como goma.
    pub goma: f32,
    /// De cada paso de costura, por lo cerca que esté lo que cruza (por 1/m, desde 2 m).
    pub cerca: f32,
    /// De cada paso de costura: fijo y por diferencia de color (de 0 a 1).
    pub fijo: f32,
    pub color: f32,
    /// Separación de los nudos de la lámina de cada foto (radianes), y lo que se resiste a doblarse.
    pub nudos: f32,
    pub rigidez: Rigidez,
    /// Desvío respecto a la distancia medida que ya cuenta como goma (radianes).
    pub resto: f32,
    /// Peso de casar con la foto de al lado, respecto a la distancia.
    pub junta: f32,
    /// Suavizado del relieve de cada foto (celdas de 1024 por vuelta).
    pub suave: f32,
    /// Dar a lo negro y a los huecos la distancia de su objeto.
    pub tapa: bool,
    /// Correr un poco las fotos junto a las costuras.
    pub casar: bool,
}
impl Default for Pesos { fn default() -> Self { Self { ultra: 0.5, cerca: 4.0, nudos: 0.04, rigidez: Rigidez { suave: 0.5, recta: 150.0, creible: 0.03 }, resto: 0.08, junta: 20.0, casar: true, suave: 5.0, tapa: true, giro: 1.0, nitidez: 0.25, borde: 0.3, goma: 10.0, fijo: 0.1, color: 12.0 } } }

/// Foto de cada celda. Propagación de creencias (mínima suma) sobre las mejores candidatas.
fn reparte_capas(p: &Punto, fotos: &[Photo], c: &[Capa], ganancia: &[[f32; 3]], ancho: usize, w: &Pesos) -> Vec<u16> {
    let por_rad = ancho as f32 / (2.0 * PI);
    let cand: Vec<[(u16, f32); K]> = (0..W * H).into_par_iter().map(|i| {
        let d = dir((i % W) as f32 + 0.5, (i / W) as f32 + 0.5, W as f32, H as f32);
        let mut v: Vec<(f32, u16, f32)> = Vec::new();
        for (f, c) in c.iter().enumerate() {
            let Some(j) = c.ve(i) else { continue };
            let dist = c.d[j];
            let q = p.centro + d * dist;
            let foto = &fotos[f];
            let Some(u) = c.cae(d) else { continue };
            let (x, y) = (u.x * foto.intrinsics.fx + foto.intrinsics.cx, u.y * foto.intrinsics.fy + foto.intrinsics.cy);
            let (fw, fh) = (foto.width as f32, foto.height as f32);
            let b = x.min(y).min(fw - x).min(fh - y) / (0.1 * fw.min(fh));
            if b <= 0.05 { continue }
            let o = q - foto.cam_to_world.w_axis.truncate();
            let giro = (d - o.normalize_or_zero()).length();
            let nitida = foto.intrinsics.fx * dist / o.length().max(0.05) / por_rad;
            v.push((w.giro * giro + w.nitidez * (-nitida.log2()).max(0.0) + w.borde * (1.0 - b).max(0.0) + w.goma * (c.vale[j] - 1) as f32 / 254.0 + if ultra(foto) { w.ultra } else { 0.0 }, f as u16, dist));
        }
        // Lo que bastantes ven cerca tapa lo de detrás.
        if v.len() > 2 {
            let mut z: Vec<f32> = v.iter().map(|v| v.2).collect();
            z.sort_by(f32::total_cmp);
            let cerca = z[z.len() * 3 / 10];
            for v in &mut v { let l = fotos[v.1 as usize].cam_to_world.w_axis.truncate().distance(p.centro); v.0 += (4.0 * l * (1.0 / cerca - 1.0 / v.2).abs()).min(2.0) }
        }
        v.sort_by(|a, b| a.0.total_cmp(&b.0));
        let mut o = [(SIN, 0.0); K];
        v.iter().take(K).enumerate().for_each(|(k, v)| o[k] = (v.1, v.0));
        o
    }).collect();
    let ve = |i: usize, f: u16| -> Option<[f32; 3]> { let c = &c[f as usize]; c.ve(i).map(|j| [0, 1, 2].map(|k| c.color[j][k] as f32 * ganancia[f as usize][k])) };
    let vecina = |i: usize, e: usize| -> Option<usize> {
        let (x, y) = (i % W, i / W);
        match e { 0 => Some(y * W + (x + W - 1) % W), 1 => Some(y * W + (x + 1) % W), 2 => (y > 0).then(|| i - W), _ => (y + 1 < H).then(|| i + W) }
    };
    let dif = |i: usize, a: u16, b: u16| -> f32 { match (ve(i, a), ve(i, b)) { (Some(a), Some(b)) => (0..3).map(|k| (a[k] - b[k]).abs()).sum::<f32>() / 765.0, _ => 0.25 } };
    // Coste de cada paso de costura hacia la derecha y hacia abajo, entre candidatas.
    // Lo cercano, si puede ser, de una sola foto: es donde peor casan dos.
    let cerca: Vec<f32> = (0..W * H).into_par_iter().map(|i| {
        let mut v: Vec<f32> = cand[i].iter().filter(|q| q.0 != SIN).filter_map(|q| { let c = &c[q.0 as usize]; Some(1.0 / c.d[c.ve(i)?]) }).collect();
        if v.is_empty() { return 0.0 }
        v.sort_by(f32::total_cmp);
        (v[v.len() / 2] - 0.5).clamp(0.0, 1.5)
    }).collect();
    // En 16 bits: es lo que más ocupa.
    const FINO: f32 = 65535.0 / 32.0;
    let paso: Vec<[[[u16; K]; K]; 2]> = (0..W * H).into_par_iter().map(|i| {
        let mut o = [[[0u16; K]; K]; 2];
        // Cerca de los polos un paso a lo ancho mide poco.
        let estira = (PI * ((i / W) as f32 + 0.5) / H as f32).sin().max(0.05);
        for (e, o) in o.iter_mut().enumerate() {
            let Some(j) = vecina(i, if e == 0 { 1 } else { 3 }) else { continue };
            for s in 0..K { for t in 0..K {
                let (a, b) = (cand[i][s].0, cand[j][t].0);
                if a == b || a == SIN || b == SIN { continue }
                o[s][t] = ((w.fijo + w.cerca * cerca[i] + w.color * (dif(i, a, b) + dif(j, a, b))) * if e == 0 { 1.0 } else { estira } * FINO).min(65535.0) as u16;
            } }
        }
        o
    }).collect();
    let mut msg = vec![[[0.0f32; K]; 4]; W * H];
    let area = |i: usize| (PI * ((i / W) as f32 + 0.5) / H as f32).sin().max(0.05);
    let puntero = Compartido(msg.as_mut_ptr());
    // Pasada en que cambió por última vez lo que dice cada celda: si las de alrededor no han dicho nada nuevo, repetirla da lo mismo.
    use std::sync::atomic::{AtomicU16, Ordering::Relaxed};
    let cambio: Vec<AtomicU16> = (0..W * H).map(|_| AtomicU16::new(0)).collect();
    for v in 0..300usize {
        // En damero: cada mitad lee solo de la otra y escribe en lo suyo.
        (0..H).into_par_iter().for_each(|y| {
            let puntero = &puntero;
            for x in ((y + v) % 2..W).step_by(2) {
                let i = y * W + x;
                if cand[i][0].0 == SIN { continue }
                if v > 1 && (0..4).all(|e| vecina(i, e).is_none_or(|j| cambio[j].load(Relaxed) as usize != v)) { continue }
                let mut nuevo = false;
                for e in 0..4 {
                    let Some(j) = vecina(i, e) else { continue };
                    if cand[j][0].0 == SIN { continue }
                    // SAFETY: `i` y `j` son de color distinto; en esta pasada solo se escribe en las de color de `i`, y cada una desde un hilo.
                    let mj = unsafe { &*puntero.0.add(j) };
                    let mut c = [f32::INFINITY; K];
                    let mut base = f32::INFINITY;
                    for t in 0..K {
                        if cand[j][t].0 == SIN { break }
                        c[t] = cand[j][t].1 * area(j) + (0..4).filter(|q| *q != e ^ 1).map(|q| mj[q][t]).sum::<f32>();
                        base = base.min(c[t]);
                    }
                    let mut o = [0.0f32; K];
                    for (s, o) in o.iter_mut().enumerate() {
                        if cand[i][s].0 == SIN { break }
                        *o = (0..K).map(|t| c[t] - base + match e { 0 => paso[j][0][t][s], 1 => paso[i][0][s][t], 2 => paso[j][1][t][s], _ => paso[i][1][s][t] } as f32 / FINO).fold(f32::INFINITY, f32::min);
                    }
                    let mio = unsafe { &mut (*puntero.0.add(i))[e] };
                    nuevo |= mio.iter().zip(&o).any(|(a, b)| (a - b).abs() > 1e-3);
                    *mio = o;
                }
                if nuevo { cambio[i].store(v as u16 + 1, Relaxed) }
            }
        });
    }
    (0..W * H).into_par_iter().map(|i| {
        (0..K).filter(|&k| cand[i][k].0 != SIN).map(|k| (cand[i][k].1 * area(i) + msg[i].iter().map(|m| m[k]).sum::<f32>(), cand[i][k].0)).min_by(|a, b| a.0.total_cmp(&b.0)).map_or(SIN, |k| k.1)
    }).collect()
}

struct Compartido<T>(*mut T);
unsafe impl<T> Sync for Compartido<T> {}

// ───────────────────────────── Mezcla por bandas ─────────────────────────────

type Px = [f32; 4];

/// Trozo de la esfera: `x0` puede ser negativo o pasarse; `vuelta` = la abarca entera y el borde derecho sigue en el izquierdo.
struct Trozo { w: usize, h: usize, vuelta: bool, v: Vec<Px> }

fn mitad(a: &Trozo) -> Trozo {
    let (w, h) = (a.w / 2, a.h / 2);
    let q = |x: isize, y: usize| a.v[y * a.w + if a.vuelta { x.rem_euclid(a.w as isize) } else { x.clamp(0, a.w as isize - 1) } as usize];
    const P: [f32; 6] = [0.03125, 0.15625, 0.3125, 0.3125, 0.15625, 0.03125];
    // A lo ancho y luego a lo alto. Núcleo par: el píxel de abajo queda centrado entre dos de arriba.
    let m: Vec<Px> = (0..w * a.h).into_par_iter().with_min_len(4096).map(|i| {
        let (x, y) = (i % w, i / w);
        let mut o = [0.0; 4];
        for (k, p) in P.iter().enumerate() { let c = q(2 * x as isize + k as isize - 2, y); (0..4).for_each(|j| o[j] += p * c[j]) }
        o
    }).collect();
    let v = (0..w * h).into_par_iter().with_min_len(4096).map(|i| {
        let (x, y) = (i % w, i / w);
        let mut o = [0.0; 4];
        for (k, p) in P.iter().enumerate() { let c = m[(2 * y as isize + k as isize - 2).clamp(0, a.h as isize - 1) as usize * w + x]; (0..4).for_each(|j| o[j] += p * c[j]) }
        o
    }).collect();
    Trozo { w, h, vuelta: a.vuelta, v }
}

/// Valor de `a` en el píxel `(x, y)` del nivel de arriba.
#[inline]
fn sube(a: &Trozo, x: usize, y: usize) -> Px {
    let (i, j) = ((x as isize - 1).div_euclid(2), (y as isize - 1).div_euclid(2));
    let (tx, ty) = (if x % 2 == 1 { 0.25 } else { 0.75 }, if y % 2 == 1 { 0.25 } else { 0.75 });
    let q = |i: isize, j: isize| a.v[j.clamp(0, a.h as isize - 1) as usize * a.w + if a.vuelta { i.rem_euclid(a.w as isize) } else { i.clamp(0, a.w as isize - 1) } as usize];
    let (p, r, s, t) = (q(i, j), q(i + 1, j), q(i, j + 1), q(i + 1, j + 1));
    [0, 1, 2, 3].map(|k| (p[k] * (1.0 - tx) + r[k] * tx) * (1.0 - ty) + (s[k] * (1.0 - tx) + t[k] * tx) * ty)
}

const BANDAS: usize = 6;

/// Suma de una banda, en 16 bits: color por 64 y peso por 16384. A 5120 de ancho, la mitad de memoria que en coma flotante.
struct Banda { w: usize, v: Vec<[i16; 4]> }
const COLOR: f32 = 64.0;
const PESO16: f32 = 16384.0;

/// Una foto tal como se lee y cómo se llega a ella: la lente se deshace aquí, sin volver a muestrear la imagen.
struct Entera<'a> { foto: &'a Photo, lente: Lente }

impl Entera<'_> {
    /// Píxel (de la foto entera) en que cae un punto visto por la cámara.
    #[inline]
    fn cae(&self, c: Vec3) -> Option<(f32, f32)> {
        let k = &self.foto.intrinsics;
        let (x, y) = k.project(c)?;
        // Lo que se sale de la foto sin distorsión no cuenta: más allá, la lente puede plegarse.
        if x < 0.0 || y < 0.0 || x > self.foto.width as f32 || y > self.foto.height as f32 { return None }
        let (a, b) = (c.x / c.z, c.y / c.z);
        let r2 = a * a + b * b;
        let d = 1.0 + r2 * (self.lente.k1 as f32 + r2 * self.lente.k2 as f32);
        Some((k.fx * a * d + k.cx, k.fy * b * d + k.cy))
    }
}

/// Imagen más pequeña, a `w` de ancho, sin dientes y sin perder nitidez: Lanczos de 3 lóbulos, primero a lo ancho y luego a lo alto.
fn encoge(i: &Imagen, w: usize) -> Imagen {
    let h = (i.h * w / i.w).max(1);
    let tabla = |n: usize, m: usize| -> Vec<(usize, Vec<f32>)> {
        let e = n as f32 / m as f32;
        (0..m).map(|x| {
            let c = (x as f32 + 0.5) * e;
            let (a, b) = (((c - 3.0 * e).floor().max(0.0)) as usize, ((c + 3.0 * e).ceil() as usize).min(n));
            let mut p: Vec<f32> = (a..b).map(|k| { let t = PI * (k as f32 + 0.5 - c) / e; if t.abs() < 1e-4 { 1.0 } else if t.abs() >= 3.0 * PI { 0.0 } else { t.sin() / t * (t / 3.0).sin() / (t / 3.0) } }).collect();
            let s: f32 = p.iter().sum();
            p.iter_mut().for_each(|p| *p /= s);
            (a, p)
        }).collect()
    };
    let (tx, ty) = (tabla(i.w, w), tabla(i.h, h));
    let mut m = vec![0i16; w * i.h * 3];
    m.par_chunks_mut(w * 3).enumerate().for_each(|(y, f)| for (x, (a, p)) in tx.iter().enumerate() {
        let mut s = [0.0f32; 3];
        for (q, c) in p.iter().zip(i.rgb[(y * i.w + a) * 3..].chunks_exact(3)) { for k in 0..3 { s[k] += q * c[k] as f32 } }
        for k in 0..3 { f[x * 3 + k] = (s[k] * 16.0).round() as i16 }
    });
    let mut rgb = vec![0u8; w * h * 3];
    rgb.par_chunks_mut(w * 3).enumerate().for_each(|(y, f)| {
        let (a, p) = &ty[y];
        let mut s = vec![0.0f32; w * 3];
        for (j, q) in p.iter().enumerate() { for (s, c) in s.iter_mut().zip(&m[(a + j) * w * 3..][..w * 3]) { *s += q * *c as f32 } }
        for (f, s) in f.iter_mut().zip(&s) { *f = (s / 16.0).round().clamp(0.0, 255.0) as u8 }
    });
    Imagen { w, h, rgb }
}

#[allow(clippy::too_many_arguments)]
fn mezcla(fotos: &[Photo], lentes: &[Lente], lee: &(dyn Fn(usize) -> Result<Imagen, String> + Sync), c: &[Capa], quien: &[u16], ganancia: &[[f32; 3]], ancho: usize, sigue: &(dyn Fn(f32) -> bool + Sync)) -> Result<Option<Vec<u8>>, String> {
    let alto = ancho / 2;
    let celda = ancho as f32 / W as f32;
    let mut suma: Vec<Banda> = (0..=BANDAS).map(|l| Banda { w: ancho >> l, v: vec![[0; 4]; (ancho >> l) * (alto >> l)] }).collect();
    let usadas: Vec<usize> = { let mut u: Vec<usize> = quien.iter().filter(|q| **q != SIN).map(|q| *q as usize).collect(); u.sort_unstable(); u.dedup(); u };
    let un = 1usize << BANDAS;
    let mut hechas = 0;
    // Leer un JPEG no se puede repartir entre hilos: de tres en tres.
    for grupo in usadas.chunks(3) {
        // Al detalle de la esfera y poco más: una foto de 12 MP tiene más del doble, y saltarse píxeles deja dientes.
        let imgs: Vec<Imagen> = grupo.par_iter().map(|&f| lee(f).map(|i| {
            let w = (i.w as f32 * 1.3 * ancho as f32 / (2.0 * PI) / (fotos[f].intrinsics.fx * i.w as f32 / fotos[f].width as f32)).round() as usize;
            if w * 10 < i.w * 9 { encoge(&i, w) } else { i }
        })).collect::<Result<_, _>>()?;
        for (&f, img) in grupo.iter().zip(&imgs) {
            if !sigue(hechas as f32 / usadas.len() as f32) { return Ok(None) }
            hechas += 1;
            // Suavizado de «esta foto pinta aquí»: la costura no sigue los escalones de la rejilla.
            let mia = |x: usize, y: usize| (y < H && quien[y * W + x % W] == f as u16) as u8 as f32;
            let zona = Marco::de(|i| quien[i] == f as u16, 2);
            let m: Vec<f32> = (0..zona.w * zona.h).map(|i| {
                let (x, y) = (zona.x0 + i % zona.w + W, zona.y0 + i / zona.w);
                let mut s = 0.0;
                for (b, q) in [1.0, 2.0, 1.0].iter().enumerate() { for (a, p) in [1.0, 2.0, 1.0].iter().enumerate() { s += mia(x + a - 1, (y + b).wrapping_sub(1)) * p * q } }
                s / 16.0
            }).collect();
            // Trozo que hace falta, con margen para la banda más ancha.
            let margen = (3 * un) as f32 / celda;
            let abajo = |v: f32| (v / un as f32).floor() as isize * un as isize;
            let (y0, y1) = (abajo((zona.y0 as f32 - margen) * celda).max(0) as usize, (abajo(((zona.y0 + zona.h) as f32 + margen) * celda) + un as isize).min(alto as isize) as usize);
            let (mut x0, mut x1) = (abajo((zona.x0 as f32 - margen) * celda), abajo(((zona.x0 + zona.w) as f32 + margen) * celda) + un as isize);
            let vuelta = x1 - x0 >= ancho as isize;
            if vuelta { (x0, x1) = (0, ancho as isize) }
            let (tw, th) = ((x1 - x0) as usize, y1 - y0);
            let (foto, g) = (&fotos[f], ganancia[f]);
            let (ex, ey) = (img.w as f32 / foto.width as f32, img.h as f32 / foto.height as f32);
            let entera = Entera { foto, lente: lentes[f] };
            // Dónde cae en la foto cada punto. Entre celdas de la rejilla es casi recto: se calcula en ellas y se interpola.
            let cae = |x: f32, y: f32| c[f].cae(dir(x, y, W as f32, H as f32)).and_then(|u| entera.cae(u.extend(1.0))).map(|(u, v)| (u * ex, v * ey));
            let (gx, gy) = ((x0 as f32 / celda - 0.5).floor() as isize, (y0 as f32 / celda - 0.5).floor() as isize);
            let (gw, gh) = ((tw as f32 / celda).ceil() as usize + 3, (th as f32 / celda).ceil() as usize + 3);
            let malla: Vec<Option<(f32, f32)>> = (0..gw * gh).into_par_iter().with_min_len(512).map(|i| cae((gx + (i % gw) as isize) as f32 + 0.5, (gy + (i / gw) as isize) as f32 + 0.5)).collect();
            let mut v: Vec<Px> = vec![[0.0; 4]; tw * th];
            let mut hay = vec![0.0f32; tw * th];
            v.par_chunks_mut(tw).zip(hay.par_chunks_mut(tw)).enumerate().for_each(|(y, (co, ha))| {
                let fy = (y + y0) as f32 / celda + 0.5 / celda - 0.5;
                let (j, ty) = (fy.floor(), fy - fy.floor());
                let fila = &malla[(j as isize - gy) as usize * gw..][..2 * gw];
                for x in 0..tw {
                    let fx = ((x as isize + x0) as f32 + 0.5) / celda - 0.5;
                    let (i, tx) = (fx.floor(), fx - fx.floor());
                    let i = (i as isize - gx) as usize;
                    let sitio = match (fila[i], fila[i + 1], fila[gw + i], fila[gw + i + 1]) {
                        (Some(a), Some(b), Some(c), Some(d)) => {
                            let e = |a: f32, b: f32, c: f32, d: f32| (a * (1.0 - tx) + b * tx) * (1.0 - ty) + (c * (1.0 - tx) + d * tx) * ty;
                            Some((e(a.0, b.0, c.0, d.0), e(a.1, b.1, c.1, d.1)))
                        }
                        (None, None, None, None) => None,
                        _ => cae(fx + 0.5, fy + 0.5),
                    };
                    let Some((u, v)) = sitio else { continue };
                    if u < 1.0 || v < 1.0 || u > img.w as f32 - 1.0 || v > img.h as f32 - 1.0 { continue }
                    let t = bicubica(img, u, v);
                    (0..3).for_each(|k| co[x][k] = t[k] * g[k]);
                    ha[x] = 1.0;
                }
            });
            // Fuera de la foto, lo de su borde: si no, la mezcla traería negro.
            completa(&mut v, &mut hay, tw, th, vuelta);
            drop(hay);
            v.par_chunks_mut(tw).enumerate().for_each(|(y, fila)| for (x, c) in fila.iter_mut().enumerate() {
                let w = zona.lee(&m, zona.w, zona.h, 1.0, ((x as isize + x0) as f32 + 0.5) / celda, ((y + y0) as f32 + 0.5) / celda);
                c[3] = ((w - 0.5) * 3.0 + 0.5).clamp(0.0, 1.0);
            });
            let mut nivel = Trozo { w: tw, h: th, vuelta, v };
            for (l, s) in suma.iter_mut().enumerate() {
                let abajo = (l < BANDAS).then(|| mitad(&nivel));
                let (ox, oy, sw) = (x0 >> l, y0 >> l, s.w);
                s.v.par_chunks_mut(sw).skip(oy).take(nivel.h).enumerate().for_each(|(y, fila)| for x in 0..nivel.w {
                    let c = nivel.v[y * nivel.w + x];
                    if c[3] <= 0.0 { continue }
                    let b = abajo.as_ref().map_or([0.0; 4], |a| sube(a, x, y));
                    let o = &mut fila[(x as isize + ox).rem_euclid(sw as isize) as usize];
                    (0..3).for_each(|k| o[k] = o[k].saturating_add((c[3] * (c[k] - b[k]) * COLOR).round() as i16));
                    o[3] = o[3].saturating_add((c[3] * PESO16).round() as i16);
                });
                if let Some(a) = abajo { nivel = a }
            }
        }
    }
    let de = |c: &[i16; 4]| -> [f32; 3] { if c[3] > 0 { let e = PESO16 / COLOR / c[3] as f32; [0, 1, 2].map(|k| c[k] as f32 * e) } else { [0.0; 3] } };
    // Las bandas anchas, completas también donde no hay foto: ahí queda un fundido.
    let ultima = suma.pop().unwrap();
    let (w, h) = (ultima.w, ultima.v.len() / ultima.w);
    let mut v: Vec<[f32; 3]> = ultima.v.iter().map(de).collect();
    let mut s: Vec<f32> = ultima.v.iter().map(|c| (c[3] > 16) as u8 as f32).collect();
    completa(&mut v, &mut s, w, h, true);
    let mut r = Trozo { w, h, vuelta: true, v: v.iter().map(|v| [v[0], v[1], v[2], 0.0]).collect() };
    let suelta = |s: &Banda, r: &Trozo, i: usize| { let (c, b) = (de(&s.v[i]), sube(r, i % s.w, i / s.w)); [0, 1, 2].map(|k| c[k] + b[k]) };
    while suma.len() > 1 {
        let s = suma.pop().unwrap();
        r = Trozo { w: s.w, h: s.v.len() / s.w, vuelta: true, v: (0..s.v.len()).into_par_iter().map(|i| { let c = suelta(&s, &r, i); [c[0], c[1], c[2], 0.0] }).collect() };
    }
    let s = suma.pop().unwrap();
    let mut rgb = vec![0u8; s.v.len() * 3];
    rgb.par_chunks_mut(3 * s.w).enumerate().for_each(|(y, f)| for x in 0..s.w { let c = suelta(&s, &r, y * s.w + x); (0..3).for_each(|k| f[3 * x + k] = c[k].round().clamp(0.0, 255.0) as u8) });
    Ok(Some(rgb))
}

// ───────────────────────────── Una parada ─────────────────────────────

pub struct Hecha { pub p: Panorama, pub centro: Vec3, pub cuentas: Cuentas, pub rig: Rig, pub costura: [f32; 2], /// Flecha de los cantos rectos de más de 8°, en tanto por ciento de su largo: a menos de 1,3 m, mediana, 90 y 97 %; y de todos, 97 %.
    pub rectitud: [f32; 4], pub quien: Vec<u16> }

/// Panorámica de una parada con las fotos hechas en ella. `None` = cancelado.
pub fn parada(fotos: &[Photo], lee: &(dyn Fn(usize) -> Result<Imagen, String> + Sync), malla: &Mesh, ancho: usize, pesos: &Pesos, ajustar: bool, sigue: &(dyn Fn(f32) -> bool + Sync)) -> Result<Option<Hecha>, String> {
    if fotos.is_empty() { return Err("sin fotos".into()) }
    let ancho = (ancho >> BANDAS + 1 << BANDAS + 1).max(W);
    // Para decidir basta la mitad; enteras, de una en una al pintar: ochenta fotos no caben en el teléfono.
    // Y pocas abiertas a la vez, por muchos núcleos que haya: cada una de 12 MP son 36 MB.
    let abre = |i: usize| lee(i).map(|i| if i.w > 1280 { reduce(&i, i.w / i.w.div_ceil(1280)) } else { i });
    let mut imgs: Vec<Imagen> = Vec::with_capacity(fotos.len());
    for g in (0..fotos.len()).collect::<Vec<_>>().chunks(3) { imgs.extend(g.par_iter().map(|&i| abre(i)).collect::<Result<Vec<_>, _>>()?) }
    if !sigue(0.05) { return Ok(None) }
    let (rig, cuentas) = match alinea(fotos, &|i| Ok(imgs[i].clone()), malla, &|x| sigue(0.05 + 0.35 * x)) { Err(e) if e == "cancelado" => return Ok(None), r => r? };
    let rig = if ajustar { rig } else { sin_ajustar(fotos) };
    if !sigue(0.4) { return Ok(None) }
    let lentes: Vec<Lente> = rig.de.iter().map(|d| rig.lentes[d.1]).collect();
    let (fotos, imgs): (Vec<Photo>, Vec<Imagen>) = fotos.iter().zip(imgs).enumerate().map(|(i, (f, img))| endereza(f, img, &rig, i)).unzip();
    let punto = Punto { centro: centro(&fotos), zona: Zona::ENTERA };
    let a = Ajustes { ancho, lejos: 8.0, margen: 1, apura: true, por_foto: true, negro: pesos.tapa };
    let capas: Vec<Capa> = fotos.par_iter().zip(&imgs).map(|(f, img)| capa(&Vista::nueva(f, img, malla, None, &a), f, img, &punto, pesos)).collect();
    let g = iguala_capas(&capas);
    let quien = reparte_capas(&punto, &fotos, &capas, &g, ancho, pesos);
    let mut capas = capas;
    let mut imgs = imgs;
    // Lo que no pinta ya no hace falta.
    let mut usada = vec![false; fotos.len()];
    quien.iter().filter(|q| **q != SIN).for_each(|q| usada[*q as usize] = true);
    for (i, u) in usada.iter().enumerate() {
        capas[i].color = Vec::new();
        if !u { capas[i] = Capa::default(); imgs[i].rgb = Vec::new() }
    }
    let mira = |c: &[Capa], paso: f32| juntas(&fotos, &imgs, c, &quien, paso);
    if pesos.casar { for paso in [8.0, 5.0, 3.0, 2.0] { let j = mira(&capas, paso * PX); casa_costuras(&mut capas, &j, pesos.junta) } }
    let costura = mide_costura(&mira(&capas, 3.0 * PX));
    let rectitud = mide_rectas(&fotos, &imgs, &capas, &quien);
    drop(imgs);
    let Some(rgb) = mezcla(&fotos, &lentes, lee, &capas, &quien, &g, ancho, &|x| sigue(0.5 + 0.5 * x))? else { return Ok(None) };
    let (pw, ph, prof) = distancias(malla, punto.centro, Zona::ENTERA, 8.0, 384);
    let (mut si, mut no) = (0.0, 0.0);
    for (i, q) in quien.iter().enumerate() { let s = (PI * ((i / W) as f32 + 0.5) / H as f32).sin(); if *q == SIN { no += s } else { si += s } }
    Ok(Some(Hecha { p: Panorama { w: ancho, h: ancho / 2, rgb, pw, ph, prof, visto: si / (si + no) }, centro: punto.centro, cuentas, rig, costura, rectitud, quien }))
}

/// Las poses de partida, para comparar.
fn sin_ajustar(fotos: &[Photo]) -> Rig {
    let poses = fotos.iter().map(|f| { let c = f.cam_to_world.as_dmat4(); Pose { r: DMat3::from_mat4(c), t: c.w_axis.truncate() } }).collect();
    Rig { poses, lentes: [Lente { f: 1.0, k1: 0.0, k2: 0.0 }; 2], paso: Pose { r: DMat3::IDENTITY, t: DVec3::ZERO }, de: (0..fotos.len()).map(|i| (i, 0)).collect() }
}

/// Paso de costura: celda, las dos fotos y cuánto hay que correr la segunda para que case con la primera (radianes: hacia longitudes menores y
/// hacia arriba).
struct Junta { x: usize, y: usize, a: u16, b: u16, d: [f32; 2] }

/// Desajuste a los dos lados de las costuras, comparando un parche de cada foto cada `paso` radianes.
fn juntas(fotos: &[Photo], imgs: &[Imagen], c: &[Capa], quien: &[u16], paso: f32) -> Vec<Junta> {
    (0..W * H).into_par_iter().filter_map(|i| {
        let (x, y) = (i % W, i / W);
        if (x + y) % 2 != 0 || !(H / 10..H * 9 / 10).contains(&y) { return None }
        let j = y * W + (x + 1) % W;
        let j = if quien[i] != quien[j] { j } else { i + W };
        let (a, b) = (quien[i], quien[j]);
        if a == b || a == SIN || b == SIN { return None }
        let o = dir(x as f32 + 1.0, y as f32 + 0.5, W as f32, H as f32);
        let der = Vec3::Y.cross(o).normalize();
        let arr = o.cross(der);
        const R: isize = 7;
        const B: isize = 12;
        let toma = |f: usize, r: isize| -> Option<Vec<f32>> {
            let (foto, img) = (&fotos[f], &imgs[f]);
            let k = foto.intrinsics.scaled(img.w as f32 / foto.width as f32, img.h as f32 / foto.height as f32);
            // Dónde cae en la foto, en uno de cada cuatro puntos; entre ellos es casi recto.
            const E: isize = 4;
            let l = 2 * r + 1;
            let nudos = (l - 1).div_euclid(E) + 2;
            let mut sitio = [(0.0f32, 0.0f32); 144];
            for q in 0..nudos * nudos {
                let q3 = (o + (der * (q % nudos * E - r) as f32 + arr * (q / nudos * E - r) as f32) * paso).normalize();
                let u = c[f].cae(q3)?;
                sitio[q as usize] = (u.x * k.fx + k.cx, u.y * k.fy + k.cy);
            }
            (0..l * l).map(|q| {
                let (x, y) = (q % l, q / l);
                let (i, j, tx, ty) = (x / E, y / E, (x % E) as f32 / E as f32, (y % E) as f32 / E as f32);
                let n = |i: isize, j: isize| sitio[(j * nudos + i) as usize];
                let (a, b, c, d) = (n(i, j), n(i + 1, j), n(i, j + 1), n(i + 1, j + 1));
                let e = |a: f32, b: f32, c: f32, d: f32| (a * (1.0 - tx) + b * tx) * (1.0 - ty) + (c * (1.0 - tx) + d * tx) * ty;
                let (px, py) = (e(a.0, b.0, c.0, d.0), e(a.1, b.1, c.1, d.1));
                if px < 1.0 || py < 1.0 || px > img.w as f32 - 1.0 || py > img.h as f32 - 1.0 { return None }
                let c = bilineal(img, px, py);
                Some(0.3 * c[0] + 0.59 * c[1] + 0.11 * c[2])
            }).collect()
        };
        // Junto al borde de una foto no cabe la búsqueda: se busca en la otra.
        let (a, b, ta, tb) = match toma(b as usize, R + B) { Some(tb) => (a, b, toma(a as usize, R)?, tb), None => (b, a, toma(b as usize, R)?, toma(a as usize, R + B)?) };
        let l = 2 * R + 1;
        let n = (l * l) as f32;
        let ma = ta.iter().sum::<f32>() / n;
        let va = ta.iter().map(|t| (t - ma).powi(2)).sum::<f32>();
        if va < 60.0 * n { return None }
        const LR: usize = (2 * R + 1) as usize;
        const L: usize = (2 * B + 1) as usize;
        let filas: [[f32; 16]; LR] = std::array::from_fn(|j| std::array::from_fn(|i| if i < LR { (ta[j * LR + i] - ma) / va.sqrt() } else { 0.0 }));
        let mut tabla = [0.0f32; L * L];
        let mut m = (0.0f32, 0isize, 0isize);
        // Un valor más: la última fila lee uno de relleno.
        let mut tb = tb;
        tb.push(0.0);
        correla::<LR, 16>(&tb, (2 * (R + B) + 1) as usize, (2 * (R + B) + 1) as usize, &filas, 1, 1.0 / n, |x, y, v| {
            let (dx, dy) = (x as isize - B, y as isize - B);
            // En un borde recto casan todos los sitios a lo largo de él: el más cercano.
            let v = v - 0.0004 * (dx * dx + dy * dy) as f32;
            tabla[y * L + x] = v;
            if v > m.0 { m = (v, dx, dy) }
        });
        let casa = |dx: isize, dy: isize| tabla[((dy + B) as usize) * L + (dx + B) as usize];
        let (v, dx, dy) = m;
        if v < 0.75 || dx.abs() == B || dy.abs() == B { return None }
        // Un dibujo repetido (persianas, rejillas) casa igual de bien en varios sitios: mejor un escalón que correrlo al que no es.
        if (-B..=B).any(|y| (-B..=B).any(|x| (x - dx).abs().max((y - dy).abs()) >= 4 && casa(x, y) > v - 0.08 && !linea(&casa, (dx, dy), (x, y), v))) { return None }
        let pico = |m: f32, q: f32| { let d = 2.0 * v - m - q; if d > 1e-4 { (0.5 * (q - m) / d).clamp(-0.5, 0.5) } else { 0.0 } };
        Some(Junta { x, y, a, b, d: [(dx as f32 + pico(casa(dx - 1, dy), casa(dx + 1, dy))) * paso, (dy as f32 + pico(casa(dx, dy - 1), casa(dx, dy + 1))) * paso] })
    }).collect()
}

/// ¿Se llega de un máximo al otro sin bajar? Entonces es el mismo borde recto, no un dibujo que se repite.
fn linea(casa: &dyn Fn(isize, isize) -> f32, a: (isize, isize), b: (isize, isize), v: f32) -> bool {
    (1..4).all(|k| casa(a.0 + (b.0 - a.0) * k / 4, a.1 + (b.1 - a.1) * k / 4) > v - 0.15)
}

/// Cuánto se comban en la esfera los segmentos rectos de las fotos, donde se ven.
fn mide_rectas(fotos: &[Photo], imgs: &[Imagen], c: &[Capa], quien: &[u16]) -> [f32; 4] {
    let mut v: Vec<(f32, f32, f32)> = (0..fotos.len()).into_par_iter().filter(|&f| !c[f].d.is_empty()).flat_map_iter(|f| {
        let (foto, img) = (&fotos[f], &imgs[f]);
        let k = foto.intrinsics.scaled(img.w as f32 / foto.width as f32, img.h as f32 / foto.height as f32);
        let g = a_gris(img);
        let giro = c[f].giro.transpose();
        // Del plano de la esfera, girado como la foto, al de la foto.
        let mapa = |q: Vec2| c[f].cae(giro * q.extend(1.0));
        let mut o = Vec::new();
        for s in crate::rectas::segmentos(&g.v, g.w, g.h, 0.08 * k.fx) {
            let u = |p: Vec2| Vec2::new((p.x - k.cx) / k.fx, (p.y - k.cy) / k.fy);
            let (a, b) = (u(s.a), u(s.b));
            let n = ((b - a).length() / 0.008).ceil().max(8.0) as usize;
            // Trozos seguidos en que esta foto es la que se ve.
            let mut trozo: Vec<Vec2> = Vec::new();
            let mut q0 = a;
            let mut perdidos = 0;
            for i in 0..=n + 1 {
                if i <= n {
                    let t = a.lerp(b, i as f32 / n as f32);
                    let q = crate::rectas::invierte(&mapa, t, q0).or_else(|| crate::rectas::invierte(&mapa, t, t));
                    if q.is_none() { perdidos += 1; continue }
                    q0 = q.unwrap();
                    let (x, y) = celda_de(giro * q0.extend(1.0));
                    if quien[(y as usize).min(H - 1) * W + (x as usize).min(W - 1)] == f as u16 { trozo.push(q0); continue }
                }
                if let Some((l, e)) = crate::rectas::flecha(&trozo) { o.push((l, e, c[f].distancia(giro * trozo[trozo.len() / 2].extend(1.0)))) }
                trozo.clear();
            }
            PERDIDOS[0].fetch_add(perdidos, std::sync::atomic::Ordering::Relaxed);
            PERDIDOS[1].fetch_add(n + 1, std::sync::atomic::Ordering::Relaxed);
        }
        o
    }).collect();
    // Los cantos largos son los que se ven; cada uno cuenta lo que mide.
    v.retain(|v| v.0 > 0.14);
    v.sort_by(|a, b| (a.1 / a.0).total_cmp(&(b.1 / b.0)));
    let parte = |lejos: f32, p: f32| { let t: f32 = v.iter().filter(|v| v.2 < lejos).map(|v| v.0).sum(); let mut s = 0.0; v.iter().filter(|v| v.2 < lejos).find(|v| { s += v.0; s >= p * t }).map_or(f32::NAN, |v| v.1 / v.0 * 100.0) };
    [parte(1.3, 0.5), parte(1.3, 0.9), parte(1.3, 0.97), parte(f32::MAX, 0.97)]
}

pub static PERDIDOS: [std::sync::atomic::AtomicUsize; 2] = [const { std::sync::atomic::AtomicUsize::new(0) }; 2];

const PX: f32 = 2.0 * PI / 8192.0;

/// Mediana y 90 % del desajuste en las costuras, en píxeles de una esfera de 8192. Es lo que se ve; no depende de cómo se mezcle.
fn mide_costura(j: &[Junta]) -> [f32; 2] {
    let mut v: Vec<f32> = j.iter().map(|j| j.d[0].hypot(j.d[1]) / PX).collect();
    v.sort_by(f32::total_cmp);
    if v.is_empty() { return [f32::NAN; 2] }
    [v[v.len() / 2], v[v.len() * 9 / 10]]
}

/// Corre cada foto junto a sus costuras para que case con la de al lado, la mitad cada una. Dentro de su lámina: lo recto sigue recto.
fn casa_costuras(c: &mut [Capa], juntas: &[Junta], peso: f32) {
    c.par_iter_mut().enumerate().for_each(|(f, c)| {
        if c.d.is_empty() { return }
        let mut nuevo = false;
        for j in juntas {
            let g = if j.a as usize == f { 0.5 } else if j.b as usize == f { -0.5 } else { continue };
            let (x, y) = (j.x as f32 + 1.0, j.y as f32 + 0.5);
            let sen = (PI * y / H as f32).sin().max(0.2);
            // Lo que ha de verse aquí es lo que ahora está un poco más allá.
            let (o, alla) = (dir(x, y, W as f32, H as f32), dir(x + g * j.d[0] / sen * W as f32 / (2.0 * PI), y + g * j.d[1] * H as f32 / PI, W as f32, H as f32));
            let (Some(q), Some(u)) = (plano(c.giro * o), c.cae(alla)) else { continue };
            c.fijos.insert(j.y * W + j.x, Dato { q, u, w: peso });
            nuevo = true;
        }
        if nuevo { let d: Vec<Dato> = c.fijos.values().copied().collect(); c.hoja.vuelve(&d, 2) }
    });
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::camera::Intrinsics;

    /// Habitación de 4×2,6×5 m con dibujo en todas sus caras.
    fn color(o: Vec3, d: Vec3) -> [f32; 3] {
        let (lo, hi) = (Vec3::new(-2.0, -1.4, -2.2), Vec3::new(2.0, 1.2, 2.8));
        let t = (0..3).map(|k| if d[k] > 0.0 { (hi[k] - o[k]) / d[k] } else { (lo[k] - o[k]) / d[k] }).fold(f32::INFINITY, f32::min);
        let p = o + d * t;
        let mut s = 0.0;
        for (f, a) in [(3.1, 30.0), (7.3, 25.0), (17.0, 20.0), (31.0, 14.0)] { s += a * ((p.x * f + 1.3 * (p.y * f * 0.7).sin()).sin() * (p.z * f * 1.1 + p.y * f * 0.9).cos()) }
        [130.0 + s, 120.0 + s * 0.9, 110.0 + 0.6 * s]
    }

    fn cuarto() -> Mesh {
        let c: Vec<[f32; 3]> = (0..8).map(|i| [if i & 1 == 0 { -2.0 } else { 2.0 }, if i & 2 == 0 { -1.4 } else { 1.2 }, if i & 4 == 0 { -2.2 } else { 2.8 }]).collect();
        let q = [[0, 1, 3, 2], [4, 5, 7, 6], [0, 1, 5, 4], [2, 3, 7, 6], [0, 2, 6, 4], [1, 3, 7, 5]];
        Mesh { positions: c, indices: q.iter().flat_map(|q| [q[0], q[1], q[2], q[0], q[2], q[3]]).collect(), ..Default::default() }
    }

    /// Una vuelta con las dos cámaras. Devuelve las fotos con las poses verdaderas.
    fn vuelta() -> Vec<(Photo, Imagen)> {
        let paso = Mat4::from_translation(Vec3::new(0.012, 0.0, 0.0)) * Mat4::from_rotation_y(0.01);
        (0..12).flat_map(|i| {
            let a = i as f32 * PI / 6.0;
            // Cámara: x a la derecha, y abajo, z adelante.
            let z = Vec3::new(a.sin(), 0.08 * (a * 2.0).sin(), -a.cos()).normalize();
            let x = z.cross(Vec3::Y).normalize();
            let c = Mat4::from_cols(x.extend(0.0), z.cross(x).extend(0.0), z.extend(0.0), (z * 0.25).extend(1.0));
            [(c, 400.0f32, format!("{i:05}.jpg")), (c * paso, 190.0, format!("u{i:05}.jpg"))]
        }).map(|(c, f, name)| {
            let (w, h) = (480usize, 400usize);
            let k = Intrinsics { fx: f, fy: f, cx: w as f32 / 2.0, cy: h as f32 / 2.0 };
            let rgb = (0..w * h).into_par_iter().flat_map_iter(|i| color(c.w_axis.truncate(), c.transform_vector3(k.unproject((i % w) as f32 + 0.5, (i / w) as f32 + 0.5, 1.0))).map(|c| c.clamp(0.0, 255.0) as u8)).collect();
            (Photo { name, width: w as u32, height: h as u32, intrinsics: k, cam_to_world: c }, Imagen { w, h, rgb })
        }).collect()
    }

    #[test]
    fn la_lente_se_deshace() {
        let (l, k) = (Lente { f: 1.03, k1: 0.04, k2: -0.01 }, [250.0, 251.0, 320.0, 240.0]);
        for u in [DVec2::new(5.0, 9.0), DVec2::new(320.0, 240.0), DVec2::new(600.0, 100.0)] { assert!((proyecta_lente(&l, &k, rayo(&l, &k, u) * 2.0).unwrap() - u).length() < 1e-3) }
    }

    #[test]
    fn poses_torcidas_vuelven_a_casar_y_la_esfera_se_parece() {
        let (v, malla) = (vuelta(), cuarto());
        let imgs: Vec<Imagen> = v.iter().map(|v| v.1.clone()).collect();
        // Medio grado y un centímetro de error, distinto en cada toma.
        let fotos: Vec<Photo> = v.iter().map(|(f, _)| {
            let i: f32 = f.name.trim_start_matches('u')[..5].parse().unwrap();
            let mut f = f.clone();
            let t = f.cam_to_world.w_axis.truncate();
            f.cam_to_world = Mat4::from_translation(t + 0.01 * Vec3::new((i * 1.7).sin(), (i * 2.9).cos(), (i * 0.7).sin())) * Mat4::from_quat(glam::Quat::from_scaled_axis(0.009 * Vec3::new((i * 2.3).cos(), (i * 1.1).sin(), (i * 3.7).cos()))) * Mat4::from_translation(-t) * f.cam_to_world;
            f
        }).collect();
        let (_, c) = alinea(&fotos, &|i| Ok(imgs[i].clone()), &malla, &|_| true).unwrap();
        assert_eq!(alinea(&fotos, &|i| Ok(imgs[i].clone()), &malla, &|x| x < 0.8).err().as_deref(), Some("cancelado"));
        assert!(c.aceptado && c.despues[0] < 3.0 && c.despues[0] < 0.25 * c.antes[0], "{c:?}");
        let h = parada(&fotos, &|i| Ok(imgs[i].clone()), &malla, 1024, &Pesos::default(), true, &|_| true).unwrap().unwrap();
        // A ±46° de altura caben como mucho siete décimas de la esfera, sin contar el borde de las fotos.
        assert!(h.costura[0] < 4.0 && h.p.visto > 0.6, "{:?} {}", h.costura, h.p.visto);
        // Lo que se vería desde el centro. Una vuelta de todo a la vez no se nota: se admite un corrimiento pequeño.
        let error = |dx: isize| {
            let (mut s, mut n) = (0.0, 0.0);
            for y in 180..330 { for x in (0..1024).step_by(3) {
                let q = color(h.centro, dir(x as f32 + 0.5, y as f32 + 0.5, 1024.0, 512.0));
                let o = (y * 1024 + (x as isize + dx).rem_euclid(1024) as usize) * 3;
                s += (h.p.rgb[o] as f32 - q[0]).abs();
                n += 1.0;
            } }
            s / n
        };
        let e = (-3..=3).map(error).fold(f32::INFINITY, f32::min);
        assert!(e < 9.0, "{e}");
    }

    #[test]
    fn el_centro_es_el_eje_del_giro() {
        let f: Vec<Photo> = vuelta().into_iter().map(|v| v.0).collect();
        assert!(centro(&f).length() < 0.03, "{}", centro(&f));
    }

    #[test]
    fn encoger_conserva_el_color_y_quita_lo_que_no_cabe() {
        // Rayas de un píxel: al encoger 2,5 veces han de quedar grises, no a franjas anchas.
        let i = Imagen { w: 500, h: 100, rgb: (0..500 * 100).flat_map(|i| if i % 500 < 250 { [if i % 2 == 0 { 0 } else { 200 }; 3] } else { [40, 90, 210] }).collect() };
        let o = encoge(&i, 200);
        let c = |x: usize| o.rgb[(20 * 200 + x) * 3..][..3].to_vec();
        assert!((10..90).all(|x| (c(x)[0] as i32 - 100).abs() < 6), "{:?}", (10..20).map(c).collect::<Vec<_>>());
        assert_eq!(c(150), [40, 90, 210]);
    }
}
