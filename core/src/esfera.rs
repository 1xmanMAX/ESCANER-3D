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
use glam::{DMat3, DVec2, DVec3, Mat3, Mat4, Vec3};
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
struct Nivel { g: Gris, k: [f64; 4] }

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
            let g = a_gris(&reduce(img, w));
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
                let (dx, dy) = (n.g.v[j * w + i + 1] - n.g.v[j * w + i - 1], n.g.v[(j + 1) * w + i] - n.g.v[(j - 1) * w + i]);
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
struct Pareja { a: usize, b: usize, ua: DVec2, ub: DVec2, z: f64, sz: f64, /// Error de la medida en píxeles de `b`.
    s: f64, aparte: bool }

const RP: isize = 5;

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
        let g = |o: usize| ga.v[j * ga.w + i + o];
        *t = (g(0) * (1.0 - fx) + g(1) * fx) * (1.0 - fy) + (g(ga.w) * (1.0 - fx) + g(ga.w + 1) * fx) * fy;
    }
    let n = t.len() as f32;
    let media = t.iter().sum::<f32>() / n;
    let var = t.iter().map(|t| (t - media) * (t - media)).sum::<f32>();
    if var < 6.0 * n { return None }
    t.iter_mut().for_each(|t| *t = (*t - media) / var.sqrt());
    let gb = &nb.g;
    let ncc = |dx: isize, dy: isize| -> f32 {
        let (x0, y0) = (c.0 as isize + dx - RP, c.1 as isize + dy - RP);
        let l = (2 * RP + 1) as usize;
        let (mut s, mut ss, mut st) = (0.0f32, 0.0f32, 0.0f32);
        for (y, t) in t.chunks_exact(l).enumerate() {
            let f = &gb.v[(y0 as usize + y) * gb.w + x0 as usize..][..l];
            for (f, t) in f.iter().zip(t) { s += f; ss += f * f; st += f * t }
        }
        st / (ss - s * s / n).max(3.0 * n).sqrt()
    };
    // Basto y luego fino.
    let paso = if r > 6 { 2 } else { 1 };
    let mut mejor = (-1.0f32, 0isize, 0isize);
    let mut y = -r;
    while y <= r { let mut x = -r; while x <= r { let v = ncc(x, y); if v > mejor.0 { mejor = (v, x, y) } x += paso } y += paso }
    if paso > 1 { let (x0, y0) = (mejor.1, mejor.2); for y in -1..=1 { for x in -1..=1 { let v = ncc((x0 + x).clamp(-r, r), (y0 + y).clamp(-r, r)); if v > mejor.0 { mejor = (v, x0 + x, y0 + y) } } } }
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
    mueve_g(&mut o, &d[6 * n..]);
    o
}

fn mueve_g(o: &mut Rig, g: &[f64]) {
    for l in 0..2 { o.lentes[l].f *= g[3 * l].exp(); o.lentes[l].k1 += g[3 * l + 1]; o.lentes[l].k2 += g[3 * l + 2] }
    o.paso.r = gira(DVec3::new(g[6], g[7], g[8])) * o.paso.r;
    o.paso.t += DVec3::new(g[9], g[10], g[11]);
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

fn ajusta(rig0: &Rig, inicial: &Rig, m: &[Mirada], ps: &[Pareja]) -> Rig {
    let nc = rig0.poses.len();
    let n = 6 * nc + G;
    let mut rig = rig0.clone();
    // Lo que se aparta de la partida, en desviaciones típicas.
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
            let nulo = || (vec![0.0f64; n * n], vec![0.0f64; n]);
            let (mut h, mut g) = ps.par_chunks(ps.len().div_ceil(16).max(1)).map(|ps| {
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
                        let mut q = Rig { poses: vec![rig.poses[ca], rig.poses[cb]], lentes: rig.lentes, paso: rig.paso, de: Vec::new() };
                        if k < 12 {
                            let mut d = [0.0; 6];
                            d[k % 6] = e;
                            // La misma toma vista por las dos cámaras se mueve entera.
                            for t in 0..2 { if t == k / 6 || ca == cb { let t = &mut q.poses[t]; t.r = gira(DVec3::new(d[0], d[1], d[2])) * t.r; t.t += DVec3::new(d[3], d[4], d[5]) } }
                            if ca == cb && k >= 6 { continue }
                            ix[k] = 6 * if k < 6 { ca } else { cb } + k % 6;
                        } else {
                            let mut d = [0.0; G];
                            d[k - 12] = e;
                            mueve_g(&mut q, &d);
                            ix[k] = 6 * nc + k - 12;
                        }
                        let foto = |t: usize, l: usize| { let p = q.poses[t]; if l == 0 { p } else { Pose { r: p.r * q.paso.r, t: p.r * q.paso.t + p.t } } };
                        if let Some(r1) = error(&foto(0, la), &foto(1, lb), &q.lentes[la], &q.lentes[lb], m, p, 1.0) { j[k] = blanco((r1 - r) / e, eje, p.s) }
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
    rig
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
pub fn alinea(fotos: &[Photo], imgs: &[Imagen], malla: &Mesh) -> (Rig, Cuentas) {
    let m: Vec<Mirada> = fotos.par_iter().zip(imgs).map(|(f, i)| Mirada::nueva(f, i, malla)).collect();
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
    for radio in [0.04, 0.012] {
        let pares = vecinas(&rig, &m, &puntos);
        ps = pares.par_iter().flat_map_iter(|&(a, b)| {
            let v: Vec<Pareja> = puntos[a].iter().filter_map(|&u| busca(&rig, &m, a, b, u, radio)).collect();
            // Pocas parejas entre dos fotos suelen ser casualidades.
            if v.len() < 6 { Vec::new() } else { v }
        }).collect();
        ps.iter_mut().enumerate().for_each(|(i, p)| p.aparte = (i * 2654435761) >> 7 & 15 == 0);
        if ps.len() < 30 { return (inicial, Cuentas::default()) }
        rig = ajusta(&rig, &inicial, &m, &ps);
    }
    let mide = |r: &Rig| -> [f32; 2] {
        let mut e: Vec<f32> = ps.iter().filter(|p| p.aparte).filter_map(|p| { let (e, j) = de_pareja(r, &m, p)?; Some((blanco(e, j, p.s).length() * p.s / m[p.b].k[0] * 8192.0 / std::f64::consts::TAU) as f32) }).collect();
        e.sort_by(f32::total_cmp);
        if e.is_empty() { return [f32::INFINITY; 2] }
        [e[e.len() / 2], e[e.len() * 9 / 10]]
    };
    let mut c = Cuentas { parejas: ps.len(), antes: mide(&inicial), despues: mide(&rig), aceptado: false };
    c.aceptado = c.despues[0] < c.antes[0];
    if c.aceptado { (rig, c) } else { (inicial, c) }
}

fn ultra(f: &Photo) -> bool { f.name.starts_with('u') }

/// La foto con su pose y su lente ajustadas, sin distorsión.
fn endereza(f: &Photo, img: Imagen, rig: &Rig, i: usize) -> (Photo, Imagen) {
    let (l, p) = (rig.lentes[rig.de[i].1], rig.foto(i));
    let mut o = f.clone();
    o.cam_to_world = Mat4::from_mat3_translation(Mat3::from_quat(glam::DQuat::from_mat3(&p.r).as_quat().normalize()), p.t.as_vec3());
    o.intrinsics.fx *= l.f as f32;
    o.intrinsics.fy *= l.f as f32;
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

/// Lo que ve una foto, en la rejilla.
struct Capa {
    /// Distancia al centro (m), completada donde no llega.
    d: Vec<f32>,
    vale: Vec<bool>,
    /// Cuánto se deforma ahí la foto (0 a 255).
    goma: Vec<u8>,
    color: Vec<[u8; 3]>,
    /// Cuánto se corre cada celda para casar con la foto de al lado (celdas a lo ancho y a lo alto). Vacío = nada.
    corre: Vec<[f32; 1]>,
    corre_y: Vec<[f32; 1]>,
}

impl Capa {
    /// Dirección y distancia de lo que esta foto pone en un punto de la rejilla.
    #[inline]
    fn mira(&self, x: f32, y: f32) -> (Vec3, f32) {
        let (x, y) = if self.corre.is_empty() { (x, y) } else { (x + lee_1(&self.corre, x, y), y + lee_1(&self.corre_y, x, y)) };
        (dir(x, y, W as f32, H as f32), lee_d(&self.d, x, y))
    }
}

fn dir(x: f32, y: f32, w: f32, h: f32) -> Vec3 { Zona::ENTERA.direccion(x / w, y / h) }

/// Desenfoque de `s` celdas (medidas en ángulo: hacia los polos, más celdas a lo ancho). Tres medias móviles por eje.
fn suaviza(v: &mut [[f32; 1]], s: f32) {
    if s <= 0.0 { return }
    let radio = |s: f32| ((((4.0 * s * s + 1.0).sqrt() - 1.0) / 2.0).round() as usize).clamp(1, W / 2 - 1);
    v.par_chunks_mut(W).enumerate().for_each(|(y, f)| {
        let r = radio(s / (PI * (y as f32 + 0.5) / H as f32).sin());
        for _ in 0..3 {
            let a: Vec<f64> = f.iter().map(|v| v[0] as f64).collect();
            let mut t: f64 = (0..2 * r + 1).map(|k| a[(W + k - r) % W]).sum();
            for x in 0..W { f[x][0] = (t / (2 * r + 1) as f64) as f32; t += a[(x + r + 1) % W] - a[(x + W - r) % W] }
        }
    });
    let r = radio(s) as isize;
    let borde = |y: isize| y.clamp(0, H as isize - 1) as usize * W;
    for _ in 0..3 {
        let a = v.to_vec();
        let mut t = vec![0.0f64; W];
        for k in -r..=r { let o = borde(k); (0..W).for_each(|x| t[x] += a[o + x][0] as f64) }
        for y in 0..H as isize {
            let (e, q) = (borde(y + r + 1), borde(y - r));
            for x in 0..W { v[y as usize * W + x][0] = (t[x] / (2 * r + 1) as f64) as f32; t[x] += a[e + x][0] as f64 - a[q + x][0] as f64 }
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
fn mediana(q: &mut [[f32; 1]], r: isize, junto: &[bool]) {
    let a = q.to_vec();
    for (i, o) in q.iter_mut().enumerate() {
        if !junto[i] { continue }
        let (x, y) = ((i % W) as isize, (i / W) as isize);
        let ancho = (1.0 / (PI * (y as f32 + 0.5) / H as f32).sin()).min(6.0);
        let lee = |d: isize, b: isize| a[(y + b).clamp(0, H as isize - 1) as usize * W + (x + (d as f32 * ancho).round() as isize).rem_euclid(W as isize) as usize][0];
        let (mut lo, mut hi) = (f32::MAX, 0.0f32);
        for (d, b) in [(0, 0), (r, 0), (-r, 0), (0, r), (0, -r), (r, r), (-r, r), (r, -r), (-r, -r)] { let v = lee(d, b); lo = lo.min(v); hi = hi.max(v) }
        if hi < 1.15 * lo { continue }
        // En redondo: una ventana cuadrada deja esquinas.
        let mut v = [0.0f32; 169];
        let mut n = 0;
        for b in -r..=r { for d in -r..=r { if b * b + d * d <= r * r + 1 { v[n] = lee(d, b); n += 1 } } }
        o[0] = *v[..n].select_nth_unstable_by(n / 2, f32::total_cmp).1;
    }
}

/// Suaviza cada superficie por su lado: promediar lo de delante con el fondo da una distancia que no existe, y la foto se retuerce junto al contorno.
fn alisa(q: &[[f32; 1]], vale: &[bool], s: f32, junto: &[bool], salida: &mut [[f32; 1]]) {
    /// Diferencia relativa que ya es otra superficie.
    const CORTE: f32 = 0.3;
    let mut a = q.to_vec();
    for _ in 0..2 {
        for i in 0..W * H {
            if !junto[i] { continue }
            let (x, y) = ((i % W) as isize, (i / W) as isize);
            let ancho = (1.0 / (PI * (y as f32 + 0.5) / H as f32).sin()).min(8.0);
            let c = a[i][0];
            let (mut t, mut n) = (c * 0.05, 0.05);
            for b in -4..=4isize {
                let yy = y + (b as f32 * s * 0.5).round() as isize;
                if yy < 0 || yy >= H as isize { continue }
                for d in -4..=4isize {
                    let j = yy as usize * W + (x + (d as f32 * s * 0.5 * ancho).round() as isize).rem_euclid(W as isize) as usize;
                    let v = a[j][0];
                    let r = (v - c) / (CORTE * c.max(v));
                    if r.abs() > 2.0 { continue }
                    let p = PESO[(b * b + d * d) as usize] / (1.0 + r * r).powi(2) * if vale[j] { 1.0 } else { 0.02 };
                    t += p * v;
                    n += p;
                }
            }
            salida[i][0] = t / n;
        }
        a.iter_mut().zip(junto).zip(&*salida).for_each(|((a, j), o)| if *j { *a = *o });
    }
}

/// exp(−r²/8) para r² de 0 a 32.
static PESO: std::sync::LazyLock<[f32; 33]> = std::sync::LazyLock::new(|| std::array::from_fn(|r| (-(r as f32) * 0.125).exp()));

fn capa(v: &Vista, f: &Photo, img: &Imagen, p: &Punto, w: &Pesos) -> Capa {
    let d = proyecta(v, p, None, W, H);
    let vale: Vec<bool> = d.iter().map(|d| d.is_finite()).collect();
    let mut q: Vec<[f32; 1]> = d.iter().map(|d| [if d.is_finite() { 1.0 / d } else { 0.0 }]).collect();
    let mut s: Vec<f32> = vale.iter().map(|v| *v as u8 as f32).collect();
    if vale.iter().any(|v| *v) { completa(&mut q, &mut s, W, H, true) }
    // Al detalle de la rejilla: que comparar dos fotos no dependa de cuál es más nítida.
    let c = reduce(img, ((f.width as f32 * W as f32 / (2.0 * PI) / f.intrinsics.fx) as usize).clamp(32, img.w));
    let (a, k) = (f.cam_to_world.inverse(), f.intrinsics.scaled(c.w as f32 / f.width as f32, c.h as f32 / f.height as f32));
    let pinta = |q: &[[f32; 1]]| -> Vec<[u8; 3]> { (0..W * H).map(|i| {
        if !vale[i] { return [0; 3] }
        k.project(a.transform_point3(p.centro + dir((i % W) as f32 + 0.5, (i / W) as f32 + 0.5, W as f32, H as f32) / q[i][0].max(0.01))).map_or([0; 3], |(x, y)| bilineal(&c, x, y).map(|c| c as u8))
    }).collect() };
    // Donde la foto no llega, casi no cuenta.
    let fia: Vec<f32> = vale.iter().map(|v| if *v { 1.0 } else { 0.02 }).collect();
    // Con un suavizado corriente donde la superficie es una; junto a los saltos, cada superficie por su lado.
    let mut crudo = q.clone();
    let mut n: Vec<[f32; 1]> = fia.iter().map(|f| [*f]).collect();
    q.iter_mut().zip(&fia).for_each(|(q, f)| q[0] *= f);
    suaviza(&mut q, w.suave);
    suaviza(&mut n, w.suave);
    q.iter_mut().zip(&n).for_each(|(q, n)| q[0] /= n[0].max(1e-6));
    let junto = saltos(&crudo, &vale, w.suave);
    for _ in 0..2 { mediana(&mut crudo, 5, &junto) }
    alisa(&crudo, &vale, w.suave, &junto, &mut q);
    // Una transición mínima, que quita los escalones de la rejilla.
    suaviza(&mut q, 1.5);
    let color = pinta(&q);
    let d: Vec<f32> = q.iter().map(|q| 1.0 / q[0].max(0.01)).collect();
    // Dónde el relieve pliega o estira la foto: lo que ocupa cada celda en ella, frente a lo que ocuparía si estuviera toda a la misma distancia.
    let en = |j: usize, d: f32| k.project(a.transform_point3(p.centro + dir((j % W) as f32 + 0.5, (j / W) as f32 + 0.5, W as f32, H as f32) * d));
    let goma = (0..W * H).map(|i| {
        let (x, y) = (i % W, i / W);
        if !vale[i] || y + 1 >= H { return 0 }
        let (e, b) = (y * W + (x + 1) % W, i + W);
        let area = |de: f32, db: f32| -> Option<f32> { let (o, u, v) = (en(i, d[i])?, en(e, de)?, en(b, db)?); Some((u.0 - o.0) * (v.1 - o.1) - (u.1 - o.1) * (v.0 - o.0)) };
        let (Some(real), Some(lisa)) = (area(d[e], d[b]), area(d[i], d[i])) else { return 0 };
        let r = if lisa.abs() < 1e-6 { 1.0 } else { real / lisa };
        // De 0 (nada) a 255 (plegada, o a menos de un quinto o más de cinco veces su tamaño).
        if r <= 0.2 { 255 } else { ((r.ln().abs() / 1.6 - 0.35) / 0.65 * 255.0).clamp(0.0, 255.0) as u8 }
    }).collect();
    Capa { d, vale, goma, color, corre: Vec::new(), corre_y: Vec::new() }
}

/// Ganancia de cada foto y canal para que los solapes se vean igual. Mínimos cuadrados sobre logaritmos, con la media en 1.
fn iguala_capas(c: &[Capa]) -> Vec<[f32; 3]> {
    let n = c.len();
    let pares: Vec<(usize, usize, [f64; 3], f64)> = (0..n).flat_map(|a| (a + 1..n).map(move |b| (a, b))).collect::<Vec<_>>().into_par_iter().filter_map(|(a, b)| {
        let mut v: [Vec<f32>; 3] = Default::default();
        for i in (0..W * H).step_by(7) {
            if !c[a].vale[i] || !c[b].vale[i] { continue }
            let (p, q) = (c[a].color[i].map(f32::from), c[b].color[i].map(f32::from));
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
    /// Por estar plegada o estirada como goma.
    pub goma: f32,
    /// De cada paso de costura: fijo y por diferencia de color (de 0 a 1).
    pub fijo: f32,
    pub color: f32,
    /// Suavizado del relieve de cada foto (celdas de 1024 por vuelta).
    pub suave: f32,
    /// Dar a lo negro y a los huecos la distancia de su objeto.
    pub tapa: bool,
    /// Correr un poco las fotos junto a las costuras.
    pub casar: bool,
}
impl Default for Pesos { fn default() -> Self { Self { casar: true, suave: 5.0, tapa: true, giro: 2.0, nitidez: 0.25, borde: 0.3, goma: 10.0, fijo: 0.1, color: 12.0 } } }

/// Foto de cada celda. Propagación de creencias (mínima suma) sobre las mejores candidatas.
fn reparte_capas(p: &Punto, fotos: &[Photo], c: &[Capa], ganancia: &[[f32; 3]], ancho: usize, w: &Pesos) -> Vec<u16> {
    let por_rad = ancho as f32 / (2.0 * PI);
    let a: Vec<Mat4> = fotos.iter().map(|f| f.cam_to_world.inverse()).collect();
    let cand: Vec<[(u16, f32); K]> = (0..W * H).into_par_iter().map(|i| {
        let d = dir((i % W) as f32 + 0.5, (i / W) as f32 + 0.5, W as f32, H as f32);
        let mut v: Vec<(f32, u16, f32)> = Vec::new();
        for (f, c) in c.iter().enumerate() {
            if !c.vale[i] { continue }
            let q = p.centro + d * c.d[i];
            let foto = &fotos[f];
            let Some((x, y)) = foto.intrinsics.project(a[f].transform_point3(q)) else { continue };
            let (fw, fh) = (foto.width as f32, foto.height as f32);
            let b = x.min(y).min(fw - x).min(fh - y) / (0.1 * fw.min(fh));
            if b <= 0.05 { continue }
            let o = q - foto.cam_to_world.w_axis.truncate();
            let giro = (d - o.normalize_or_zero()).length();
            let nitida = foto.intrinsics.fx * c.d[i] / o.length().max(0.05) / por_rad;
            v.push((w.giro * giro + w.nitidez * (-nitida.log2()).max(0.0) + w.borde * (1.0 - b).max(0.0) + w.goma * c.goma[i] as f32 / 255.0, f as u16, c.d[i]));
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
    let ve = |i: usize, f: u16| -> Option<[f32; 3]> { let c = &c[f as usize]; c.vale[i].then(|| [0, 1, 2].map(|k| c.color[i][k] as f32 * ganancia[f as usize][k])) };
    let vecina = |i: usize, e: usize| -> Option<usize> {
        let (x, y) = (i % W, i / W);
        match e { 0 => Some(y * W + (x + W - 1) % W), 1 => Some(y * W + (x + 1) % W), 2 => (y > 0).then(|| i - W), _ => (y + 1 < H).then(|| i + W) }
    };
    let dif = |i: usize, a: u16, b: u16| -> f32 { match (ve(i, a), ve(i, b)) { (Some(a), Some(b)) => (0..3).map(|k| (a[k] - b[k]).abs()).sum::<f32>() / 765.0, _ => 0.25 } };
    // Coste de cada paso de costura hacia la derecha y hacia abajo, entre candidatas.
    let paso: Vec<[[[f32; K]; K]; 2]> = (0..W * H).into_par_iter().map(|i| {
        let mut o = [[[0.0; K]; K]; 2];
        // Cerca de los polos un paso a lo ancho mide poco.
        let estira = (PI * ((i / W) as f32 + 0.5) / H as f32).sin().max(0.05);
        for (e, o) in o.iter_mut().enumerate() {
            let Some(j) = vecina(i, if e == 0 { 1 } else { 3 }) else { continue };
            for s in 0..K { for t in 0..K {
                let (a, b) = (cand[i][s].0, cand[j][t].0);
                if a == b || a == SIN || b == SIN { continue }
                o[s][t] = (w.fijo + w.color * (dif(i, a, b) + dif(j, a, b))) * if e == 0 { 1.0 } else { estira };
            } }
        }
        o
    }).collect();
    let mut msg = vec![[[0.0f32; K]; 4]; W * H];
    let area = |i: usize| (PI * ((i / W) as f32 + 0.5) / H as f32).sin().max(0.05);
    let puntero = Compartido(msg.as_mut_ptr());
    for v in 0..300 {
        // En damero: cada mitad lee solo de la otra y escribe en lo suyo.
        (0..H).into_par_iter().for_each(|y| {
            let puntero = &puntero;
            for x in ((y + v) % 2..W).step_by(2) {
                let i = y * W + x;
                if cand[i][0].0 == SIN { continue }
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
                        *o = (0..K).map(|t| c[t] - base + match e { 0 => paso[j][0][t][s], 1 => paso[i][0][s][t], 2 => paso[j][1][t][s], _ => paso[i][1][s][t] }).fold(f32::INFINITY, f32::min);
                    }
                    unsafe { (*puntero.0.add(i))[e] = o }
                }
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

#[inline]
fn lee_1(d: &[[f32; 1]], x: f32, y: f32) -> f32 { lee_d(d.as_flattened(), x, y) }

/// Distancia en un punto de la rejilla. Sin saltos: una foto es continua, y romperla en cada contorno deja dientes.
#[inline]
fn lee_d(d: &[f32], x: f32, y: f32) -> f32 {
    let (x, y) = (x - 0.5, y - 0.5);
    let (i, j) = (x.floor(), y.floor());
    let (tx, ty) = (x - i, y - j);
    let q = |a: isize, b: isize| d[(j as isize + b).clamp(0, H as isize - 1) as usize * W + (i as isize + a).rem_euclid(W as isize) as usize];
    (q(0, 0) * (1.0 - tx) + q(1, 0) * tx) * (1.0 - ty) + (q(0, 1) * (1.0 - tx) + q(1, 1) * tx) * ty
}

#[allow(clippy::too_many_arguments)]
fn mezcla(p: &Punto, fotos: &[Photo], lee: &(dyn Fn(usize) -> Result<Imagen, String> + Sync), c: &[Capa], quien: &[u16], ganancia: &[[f32; 3]], ancho: usize, sigue: &(dyn Fn(f32) -> bool + Sync)) -> Result<Option<Vec<u8>>, String> {
    let alto = ancho / 2;
    let celda = ancho as f32 / W as f32;
    let mut suma: Vec<Trozo> = (0..=BANDAS).map(|l| Trozo { w: ancho >> l, h: alto >> l, vuelta: true, v: vec![[0.0; 4]; (ancho >> l) * (alto >> l)] }).collect();
    let usadas: Vec<usize> = { let mut u: Vec<usize> = quien.iter().filter(|q| **q != SIN).map(|q| *q as usize).collect(); u.sort_unstable(); u.dedup(); u };
    let un = 1usize << BANDAS;
    for (n, &f) in usadas.iter().enumerate() {
        if !sigue(n as f32 / usadas.len() as f32) { return Ok(None) }
        let img = &lee(f)?;
        // Suavizado de «esta foto pinta aquí»: la costura no sigue los escalones de la rejilla.
        let mia = |x: isize, y: isize| (quien[y.clamp(0, H as isize - 1) as usize * W + x.rem_euclid(W as isize) as usize] == f as u16) as u8 as f32;
        let m: Vec<f32> = (0..W * H).into_par_iter().map(|i| {
            let (x, y) = ((i % W) as isize, (i / W) as isize);
            let mut s = 0.0;
            for b in -1..=1isize { for a in -1..=1isize { s += mia(x + a, y + b) * [2.0, 1.0][a.unsigned_abs()] * [2.0, 1.0][b.unsigned_abs()] } }
            s / 16.0
        }).collect();
        // Trozo que hace falta, con margen para la banda más ancha.
        let margen = (3 * un) as f32 / celda;
        let filas: Vec<usize> = (0..H).filter(|&y| (0..W).any(|x| m[y * W + x] > 0.0)).collect();
        let cols: Vec<bool> = (0..W).map(|x| filas.iter().any(|&y| m[y * W + x] > 0.0)).collect();
        // Empieza tras el hueco más largo.
        let (mut ini, mut hueco, mut racha) = (0usize, 0usize, 0usize);
        for x in 0..2 * W { if cols[x % W] { if racha > hueco { (hueco, ini) = (racha.min(W), x % W) } racha = 0 } else { racha += 1 } }
        let largo = W - hueco.min(W - 1);
        let abajo = |v: f32| (v / un as f32).floor() as isize * un as isize;
        let (y0, y1) = (abajo((filas[0] as f32 - margen) * celda).max(0) as usize, (abajo((filas[filas.len() - 1] as f32 + 1.0 + margen) * celda) + un as isize).min(alto as isize) as usize);
        let (mut x0, mut x1) = (abajo((ini as f32 - margen) * celda), abajo(((ini + largo) as f32 + margen) * celda) + un as isize);
        let vuelta = x1 - x0 >= ancho as isize;
        if vuelta { (x0, x1) = (0, ancho as isize) }
        let (tw, th) = ((x1 - x0) as usize, y1 - y0);
        let (foto, a, g) = (&fotos[f], fotos[f].cam_to_world.inverse(), ganancia[f]);
        let k = foto.intrinsics.scaled(img.w as f32 / foto.width as f32, img.h as f32 / foto.height as f32);
        let mut color = vec![[0.0f32; 3]; tw * th];
        let mut hay = vec![0.0f32; tw * th];
        color.par_chunks_mut(tw).zip(hay.par_chunks_mut(tw)).enumerate().for_each(|(y, (co, ha))| for x in 0..tw {
            let (px, py) = ((x as isize + x0).rem_euclid(ancho as isize) as f32 + 0.5, (y + y0) as f32 + 0.5);
            let (o, d) = c[f].mira(px / celda, py / celda);
            let Some((u, v)) = k.project(a.transform_point3(p.centro + o * d)) else { continue };
            if u < 1.0 || v < 1.0 || u > img.w as f32 - 1.0 || v > img.h as f32 - 1.0 { continue }
            let t = bicubica(img, u, v);
            (0..3).for_each(|k| co[x][k] = t[k] * g[k]);
            ha[x] = 1.0;
        });
        // Fuera de la foto, lo de su borde: si no, la mezcla traería negro.
        completa(&mut color, &mut hay, tw, th, vuelta);
        let lee_m = |x: f32, y: f32| {
            let (x, y) = (x / celda - 0.5, y / celda - 0.5);
            let (i, j) = (x.floor(), y.floor());
            let q = |a: isize, b: isize| m[(j as isize + b).clamp(0, H as isize - 1) as usize * W + (i as isize + a).rem_euclid(W as isize) as usize];
            let (tx, ty) = (x - i, y - j);
            (q(0, 0) * (1.0 - tx) + q(1, 0) * tx) * (1.0 - ty) + (q(0, 1) * (1.0 - tx) + q(1, 1) * tx) * ty
        };
        let v: Vec<Px> = color.par_iter().enumerate().map(|(i, c)| {
            let w = lee_m((i % tw) as f32 + x0 as f32 + 0.5, (i / tw + y0) as f32 + 0.5);
            [c[0], c[1], c[2], ((w - 0.5) * 3.0 + 0.5).clamp(0.0, 1.0)]
        }).collect();
        drop((color, hay));
        let mut nivel = Trozo { w: tw, h: th, vuelta, v };
        for (l, s) in suma.iter_mut().enumerate() {
            let abajo = (l < BANDAS).then(|| mitad(&nivel));
            let (ox, oy, sw) = (x0 >> l, y0 >> l, s.w);
            s.v.par_chunks_mut(sw).skip(oy).take(nivel.h).enumerate().for_each(|(y, fila)| for x in 0..nivel.w {
                let c = nivel.v[y * nivel.w + x];
                if c[3] <= 0.0 { continue }
                let b = abajo.as_ref().map_or([0.0; 4], |a| sube(a, x, y));
                let o = &mut fila[(x as isize + ox).rem_euclid(sw as isize) as usize];
                (0..3).for_each(|k| o[k] += c[3] * (c[k] - b[k]));
                o[3] += c[3];
            });
            if let Some(a) = abajo { nivel = a }
        }
    }
    suma.par_iter_mut().for_each(|s| s.v.par_iter_mut().for_each(|c| if c[3] > 1e-5 { (0..3).for_each(|k| c[k] /= c[3]) } else { *c = [0.0; 4] }));
    // Las bandas anchas, completas también donde no hay foto: ahí queda un fundido.
    let ultima = suma.pop().unwrap();
    let mut v: Vec<[f32; 3]> = ultima.v.iter().map(|c| [c[0], c[1], c[2]]).collect();
    let mut s: Vec<f32> = ultima.v.iter().map(|c| (c[3] > 1e-3) as u8 as f32).collect();
    completa(&mut v, &mut s, ultima.w, ultima.h, true);
    let mut r = Trozo { v: v.iter().map(|v| [v[0], v[1], v[2], 0.0]).collect(), ..ultima };
    while let Some(mut s) = suma.pop() {
        let w = s.w;
        s.v.par_iter_mut().enumerate().for_each(|(i, c)| { let b = sube(&r, i % w, i / w); (0..3).for_each(|k| c[k] += b[k]) });
        r = s;
    }
    Ok(Some(r.v.par_iter().flat_map_iter(|c| [0, 1, 2].map(|k| c[k].round().clamp(0.0, 255.0) as u8)).collect()))
}

// ───────────────────────────── Una parada ─────────────────────────────

pub struct Hecha { pub p: Panorama, pub centro: Vec3, pub cuentas: Cuentas, pub rig: Rig, pub costura: [f32; 2], pub quien: Vec<u16> }

/// Panorámica de una parada con las fotos hechas en ella. `None` = cancelado.
pub fn parada(fotos: &[Photo], lee: &(dyn Fn(usize) -> Result<Imagen, String> + Sync), malla: &Mesh, ancho: usize, pesos: &Pesos, ajustar: bool, sigue: &(dyn Fn(f32) -> bool + Sync)) -> Result<Option<Hecha>, String> {
    if fotos.is_empty() { return Err("sin fotos".into()) }
    let ancho = (ancho >> BANDAS + 1 << BANDAS + 1).max(W);
    // Para decidir basta la mitad; enteras, de una en una al pintar: ochenta fotos no caben en el teléfono.
    let imgs: Vec<Imagen> = (0..fotos.len()).into_par_iter().map(|i| lee(i).map(|i| if i.w > 1280 { reduce(&i, i.w / 2) } else { i })).collect::<Result<_, _>>()?;
    if !sigue(0.05) { return Ok(None) }
    let (rig, cuentas) = alinea(fotos, &imgs, malla);
    let rig = if ajustar { rig } else { sin_ajustar(fotos) };
    if !sigue(0.4) { return Ok(None) }
    let originales = fotos;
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
        if !u { capas[i] = Capa { d: Vec::new(), vale: Vec::new(), goma: Vec::new(), color: Vec::new(), corre: Vec::new(), corre_y: Vec::new() }; imgs[i].rgb = Vec::new() }
    }
    let mira = |c: &[Capa], paso: f32| juntas(&punto, &fotos, &imgs, c, &quien, paso);
    if pesos.casar { for (paso, s) in [(8.0, 16.0), (5.0, 14.0), (3.0, 8.0), (2.0, 5.0), (1.0, 4.0)] { let j = mira(&capas, paso * PX); casa_costuras(&mut capas, &j, s) } }
    let costura = mide_costura(&mira(&capas, 3.0 * PX));
    drop(imgs);
    let Some(rgb) = mezcla(&punto, &fotos, &|f| Ok(endereza(&originales[f], lee(f)?, &rig, f).1), &capas, &quien, &g, ancho, &|x| sigue(0.5 + 0.5 * x))? else { return Ok(None) };
    let (pw, ph, prof) = distancias(malla, punto.centro, Zona::ENTERA, 8.0, 384);
    let (mut si, mut no) = (0.0, 0.0);
    for (i, q) in quien.iter().enumerate() { let s = (PI * ((i / W) as f32 + 0.5) / H as f32).sin(); if *q == SIN { no += s } else { si += s } }
    Ok(Some(Hecha { p: Panorama { w: ancho, h: ancho / 2, rgb, pw, ph, prof, visto: si / (si + no) }, centro: punto.centro, cuentas, rig, costura, quien }))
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
fn juntas(p: &Punto, fotos: &[Photo], imgs: &[Imagen], c: &[Capa], quien: &[u16], paso: f32) -> Vec<Junta> {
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
            let (foto, img, m) = (&fotos[f], &imgs[f], fotos[f].cam_to_world.inverse());
            let k = foto.intrinsics.scaled(img.w as f32 / foto.width as f32, img.h as f32 / foto.height as f32);
            (0..(2 * r + 1) * (2 * r + 1)).map(|q| {
                let q = (o + (der * (q % (2 * r + 1) - r) as f32 + arr * (q / (2 * r + 1) - r) as f32) * paso).normalize();
                let (lon, lat) = angulos(q);
                let (q, d) = c[f].mira(((lon - Zona::ENTERA.lon.0) / (2.0 * PI)).rem_euclid(1.0) * W as f32, (0.5 - lat / PI) * H as f32);
                let (px, py) = k.project(m.transform_point3(p.centro + q * d))?;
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
        let casa = |dx: isize, dy: isize| {
            let (mut s, mut ss, mut st) = (0.0, 0.0, 0.0);
            for q in 0..l * l { let t = tb[((q / l + B + dy) * (2 * (R + B) + 1) + q % l + B + dx) as usize]; s += t; ss += t * t; st += t * (ta[q as usize] - ma) }
            // En un borde recto casan todos los sitios a lo largo de él: el más cercano.
            st / ((ss - s * s / n).max(1.0) * va).sqrt() - 0.0004 * (dx * dx + dy * dy) as f32
        };
        let mut m = (0.0f32, 0isize, 0isize);
        for dy in -B..=B { for dx in -B..=B { let v = casa(dx, dy); if v > m.0 { m = (v, dx, dy) } } }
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

const PX: f32 = 2.0 * PI / 8192.0;

/// Mediana y 90 % del desajuste en las costuras, en píxeles de una esfera de 8192. Es lo que se ve; no depende de cómo se mezcle.
fn mide_costura(j: &[Junta]) -> [f32; 2] {
    let mut v: Vec<f32> = j.iter().map(|j| j.d[0].hypot(j.d[1]) / PX).collect();
    v.sort_by(f32::total_cmp);
    if v.is_empty() { return [f32::NAN; 2] }
    [v[v.len() / 2], v[v.len() * 9 / 10]]
}

/// Corre un poco cada foto junto a sus costuras para que case con la de al lado: la mitad cada una, y nada lejos de ellas.
fn casa_costuras(c: &mut [Capa], juntas: &[Junta], s: f32) {
    c.par_iter_mut().enumerate().for_each(|(f, c)| {
        let (mut dx, mut dy, mut n) = (vec![[0.0f32; 1]; W * H], vec![[0.0f32; 1]; W * H], vec![[0.0f32; 1]; W * H]);
        let mut hay = false;
        for j in juntas {
            let g = if j.a as usize == f { -0.5 } else if j.b as usize == f { 0.5 } else { continue };
            let i = j.y * W + j.x;
            let sen = (PI * (j.y as f32 + 0.5) / H as f32).sin().max(0.2);
            dx[i][0] -= g * j.d[0] / sen * W as f32 / (2.0 * PI);
            dy[i][0] -= g * j.d[1] * H as f32 / PI;
            n[i][0] += 1.0;
            hay = true;
        }
        if !hay { return }
        for v in [&mut dx, &mut dy, &mut n] { suaviza(v, s) }
        // Con una sola medida cerca, poco: puede estar equivocada.
        let poco = 0.25 / (2.0 * PI * s * s);
        if c.corre.is_empty() { (c.corre, c.corre_y) = (vec![[0.0]; W * H], vec![[0.0]; W * H]) }
        for i in 0..W * H {
            let q = 1.0 / (n[i][0] + poco);
            c.corre[i][0] += dx[i][0] * q;
            c.corre_y[i][0] += dy[i][0] * q;
        }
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
        let (_, c) = alinea(&fotos, &imgs, &malla);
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
}
