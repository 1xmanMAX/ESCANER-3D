//! Escanear con ARKit sin que al volver a una zona salga una segunda capa.
//!
//! La posición de ARKit deriva unos centímetros y el volumen ya fundido no se corrige solo. Aquí cada fotograma se coloca contra lo que vieron, de esa misma zona, las
//! tomas clave ANTIGUAS (no contra el volumen, que solo tira de 4 cm y mezcla lo viejo con lo nuevo); si al volver no casa con ellas, se reparte el error por todo el
//! recorrido (grafo de poses con ARKit entre claves seguidas y superficie contra superficie entre las que ven lo mismo) y se rehacen, aparte, solo los bloques
//! tocados, con la profundidad guardada. Nada se aplica si no casa mejor que antes.
//!
//! Ideas, no código: rehacer lo fundido al corregir, de BundleFusion (Dai et al., 2017); casar lo activo con lo antiguo, de ElasticFusion (Whelan et al., 2015); trozos
//! corregibles, de Voxgraph (Reijgwart et al., 2020); la búsqueda crece con lo andado sin ver nada conocido, de KISS-SLAM (Guadagnino et al., 2025).

use crate::camera::Intrinsics;
use crate::odometria::{externa::Gris, escaneo::Escaneo, Fotograma, Odometria, ajuste::{Bloques, V6}, captura::{aprieta, suelta}, resuelve6};
use crate::tsdf::{flying, DepthFrame, FusionOptions, TsdfParams, TsdfVolume};
use glam::{IVec3, Mat4, Quat, Vec3};
use rayon::prelude::*;
use rustc_hash::FxHashSet;
use std::sync::Arc;

#[derive(Clone, Copy, Debug)]
pub struct Ajustes {
    /// Una toma clave cada tanto (m, rad).
    pub clave: (f32, f32),
    /// Segundos entre mapas guardados.
    pub mapa: f64,
    /// Lo que puede fallar ARKit entre fotogramas: por metro andado, y por radián girado (m, rad).
    pub deriva: (f32, f32),
    /// En el grafo: error (m) de una superficie frente a otra, y a cuántas medidas independientes equivale cada pareja.
    pub caras: (f32, f32),
    /// Esperar a que lo de segundo plano acabe cuando le tocaría, para que medir sea repetible: tiempo real multiplicado por esto (0 = no).
    pub lento: f64,
    /// Rehacer lo que se haya movido más de esto (m).
    pub mueve: f32,
    pub cierra: bool,
    /// Van a llegar fotos: solo son clave las tomas que traen una. Sin ellas se corrige solo con la forma, peor.
    pub fotos: bool,
}

impl Default for Ajustes {
    fn default() -> Self {
        Self { clave: (0.1, 0.15), mapa: 0.19, deriva: (0.01, 0.004), caras: (0.005, 60.0), lento: 0.0, mueve: 0.004, cierra: true, fotos: true }
    }
}

/// Mapa de una toma clave a la mitad, para casar otras con él.
struct Clave {
    t: f64,
    /// Cámara → mundo de ARKit.
    arkit: Mat4,
    /// Error típico del paso de ARKit desde la clave anterior (m, rad).
    paso: (f32, f32),
    k: Intrinsics,
    w: usize,
    h: usize,
    /// mm, de confianza alta.
    z: Vec<u16>,
    /// Puntos y normales en los ejes de la cámara.
    nube: Vec<(Vec3, Vec3)>,
    centro: Vec3,
}

/// Lo que el ajuste con fotos necesita de una clave.
struct Nueva {
    f: Fotograma,
    gris: Gris,
    m: Mat4,
}

/// Un mapa entero, comprimido, para volver a fundirlo.
struct Mapa {
    clave: usize,
    /// Respecto a su clave.
    rel: Mat4,
    w: usize,
    h: usize,
    k: Intrinsics,
    z: Vec<u8>,
    /// Un bit por píxel: confianza media.
    media: Vec<u8>,
    /// Fotogramas a los que representa.
    vale: f32,
}

fn env(k: &str, d: f32) -> f32 { std::env::var(k).ok().and_then(|x| x.parse().ok()).unwrap_or(d) }

fn rigida(m: &Mat4) -> (Quat, Vec3) {
    (Quat::from_mat4(m).normalize(), m.w_axis.truncate())
}

fn monta((r, p): (Quat, Vec3)) -> Mat4 {
    Mat4::from_rotation_translation(r.normalize(), p)
}

/// Cuánto separa un movimiento lo que está a 2 m.
fn separa(a: &Mat4, b: &Mat4) -> f32 {
    let ((ra, pa), (rb, pb)) = (rigida(a), rigida(b));
    pa.distance(pb) + 2.0 * ra.angle_between(rb)
}

impl Clave {
    fn nueva(f: &DepthFrame, t: f64) -> Self {
        let (w, h) = (f.width / 2, f.height / 2);
        let z = (0..w * h).map(|i| {
            let (x, y) = (2 * (i % w) + 1, 2 * (i / w) + 1);
            let z = f.depth[y * f.stride + x];
            if z.is_finite() && z > 0.0 && f.confidence.is_none_or(|(c, p)| c[y * p + x] >= 2) { (z * 1000.0).min(65535.0) as u16 } else { 0 }
        }).collect();
        let mut c = Self { t, arkit: f.cam_to_world, paso: (0.0, 0.0), k: f.intrinsics, w, h, z, nube: vec![], centro: Vec3::ZERO };
        let paso = ((w * h) as f32 / 700.0).sqrt().max(1.0) as usize;
        c.nube = (paso / 2 + 2..h - 2).step_by(paso).flat_map(|y| (paso / 2 + 2..w - 2).step_by(paso).map(move |x| y * w + x))
            .filter_map(|i| { let (p, n) = c.cara(i)?; (p.z < 4.0 && n.dot(p) < -0.25 * p.length()).then_some((p, n)) }).collect();
        c.centro = c.nube.iter().map(|q| q.0).sum::<Vec3>() / c.nube.len().max(1) as f32;
        c
    }

    fn en(&self, i: usize) -> Vec3 {
        self.k.unproject((2 * (i % self.w)) as f32 + 1.5, (2 * (i / self.w)) as f32 + 1.5, self.z[i] as f32 * 1e-3)
    }

    /// Punto y normal en el píxel `i`, si no está en un borde.
    fn cara(&self, i: usize) -> Option<(Vec3, Vec3)> {
        let w = self.w;
        let v = [i, i - 2, i + 2, i - 2 * w, i + 2 * w].map(|i| self.z[i]);
        let (lo, hi) = (*v.iter().min()?, *v.iter().max()?);
        if lo < 150 || (hi - lo) as f32 > 0.08 * lo as f32 { return None }
        let n = (self.en(i + 2) - self.en(i - 2)).cross(self.en(i + 2 * w) - self.en(i - 2 * w)).normalize_or_zero();
        let p = self.en(i);
        Some((p, if n.dot(p) > 0.0 { -n } else { n }))
    }

    fn pixel(&self, x: Vec3) -> Option<usize> {
        let (u, v) = self.k.project(x)?;
        let (u, v) = ((u * 0.5) as i32, (v * 0.5) as i32);
        (x.z > 0.1 && u >= 2 && v >= 2 && u + 2 < self.w as i32 && v + 2 < self.h as i32).then_some(v as usize * self.w + u as usize)
    }

    /// Parte de unos puntos (ejes de `m`⁻¹) que esta clave también ve, a menos de 30 cm.
    fn ve(&self, nube: &[(Vec3, Vec3)], m: &Mat4, salto: usize) -> f32 {
        let (mut n, mut si) = (0, 0);
        for (p, _) in nube.iter().step_by(salto) {
            n += 1;
            let x = m.transform_point3(*p);
            if self.pixel(x).is_some_and(|i| self.z[i] > 0 && (self.z[i] as f32 * 1e-3 - x.z).abs() < 0.3) { si += 1 }
        }
        si as f32 / n.max(1) as f32
    }

    /// Cada punto de `nube` (llevado aquí con `m`) contra la superficie que hay en su píxel: (punto original, normal de aquí, distancia). Falso en `f`: no se ve o no es la misma cara.
    fn casa(&self, nube: &[(Vec3, Vec3)], m: &Mat4, alcance: f32, mut f: impl FnMut(&Vec3, Vec3, f32)) {
        for (p, n) in nube {
            let x = m.transform_point3(*p);
            let Some((y, g)) = self.pixel(x).and_then(|i| self.cara(i)) else { continue };
            if g.dot(m.transform_vector3(*n)) < 0.8 { continue }
            let d = g.dot(x - y);
            if d.abs() < alcance && x.distance(y) < alcance + 0.05 + 0.03 * x.z { f(p, g, d) }
        }
    }
}

/// Lo que se da por bueno a esa distancia (m).
fn tolera(z: f32) -> f32 {
    0.008 + 0.004 * z
}

/// Cuánto casa una nube con unas claves: (puntos que se ven cerca de algo, parte de ellos que casa, desvío medio recortado a 5 cm).
fn nota(nube: &[(Vec3, Vec3)], m: &Mat4, refs: &[(&Clave, Mat4)]) -> (usize, f32, f32) {
    let (mut n, mut bien, mut suma) = (0, 0, 0.0);
    for (c, inv) in refs {
        c.casa(nube, &(*inv * *m), 0.25, |p, _, d| {
            n += 1;
            if d.abs() < tolera(p.z) { bien += 1 }
            suma += d.abs().min(0.05);
        });
    }
    (n, bien as f32 / n.max(1) as f32, suma / n.max(1) as f32)
}

/// Coloca una nube contra varias claves a la vez, sin salirse de lo que ARKit puede fallar (m, rad).
fn coloca(nube: &[(Vec3, Vec3)], m0: &Mat4, refs: &[(&Clave, Mat4)], s: (f32, f32)) -> Mat4 {
    let (r0, p0) = rigida(m0);
    let (mut r, mut p) = (r0, p0);
    let ancho = (3.0 * s.0 + 6.0 * s.1).clamp(0.03, 0.3);
    for it in 0..12 {
        let alcance = (ancho * 0.6f32.powi(it)).max(0.03);
        let m = monta((r, p));
        let (h, b, n) = refs.par_iter().map(|(c, inv)| {
            let (mut h, mut b, mut n) = ([[0f64; 6]; 6], [0f64; 6], 0);
            c.casa(nube, &(*inv * m), alcance, |q, g, d| {
                let (x, g) = (r * *q, inv.inverse().transform_vector3(g));
                let j = x.cross(g);
                let j = [j.x, j.y, j.z, g.x, g.y, g.z].map(f64::from);
                let w = 1.0 / (1.0 + (d / (0.5 * alcance)).powi(2)).powi(2) as f64;
                for u in 0..6 {
                    for v in 0..6 { h[u][v] += w * j[u] * j[v] }
                    b[u] -= w * j[u] * d as f64;
                }
                n += 1;
            });
            (h, b, n)
        }).reduce(|| ([[0.0; 6]; 6], [0.0; 6], 0), |mut a, b| {
            for u in 0..6 {
                for v in 0..6 { a.0[u][v] += b.0[u][v] }
                a.1[u] += b.1[u];
            }
            (a.0, a.1, a.2 + b.2)
        });
        if n < 60 { return *m0 }
        // Los errores de los puntos van juntos: entre todos valen por 60.
        let e = 60.0 / n as f64 / (0.006f64 * 0.006);
        let (mut h, mut b) = (h.map(|f| f.map(|x| x * e)), b.map(|x| x * e));
        let (dw, dp) = ((r * r0.inverse()).to_scaled_axis(), p - p0);
        for u in 0..3 {
            let (wr, wt) = (1.0 / (s.1 as f64).powi(2), 1.0 / (s.0 as f64).powi(2));
            h[u][u] += wr;
            b[u] -= wr * dw[u] as f64;
            h[u + 3][u + 3] += wt;
            b[u + 3] -= wt * dp[u] as f64;
        }
        let Some(x) = resuelve6(h, b) else { return *m0 };
        let (w, d) = (Vec3::new(x[0] as f32, x[1] as f32, x[2] as f32), Vec3::new(x[3] as f32, x[4] as f32, x[5] as f32));
        r = (Quat::from_scaled_axis(w) * r).normalize();
        p += d;
        if it > 6 && w.length() < 5e-5 && d.length() < 5e-5 { break }
    }
    monta((r, p))
}

/// Parejas de claves que ven lo mismo, repartidas en el tiempo: hasta `cuantas` por clave, sin las inmediatas.
fn parejas(c: &[Arc<Clave>], m: &[Mat4], cuantas: usize) -> Vec<(usize, usize)> {
    let mira: Vec<(Vec3, Vec3, Mat4)> = c.iter().zip(m).map(|(c, m)| (m.transform_point3(c.centro), m.z_axis.truncate(), m.inverse())).collect();
    (0..c.len()).into_par_iter().flat_map_iter(|i| {
        let v: Vec<usize> = (0..i.saturating_sub(2)).filter(|&j| {
            mira[i].0.distance(mira[j].0) < 1.5 && mira[i].1.dot(mira[j].1) > 0.2 && c[j].ve(&c[i].nube, &(mira[j].2 * m[i]), 17) > 0.35
        }).collect();
        let n = v.len();
        (0..n.min(cuantas)).map(move |q| (i, v[if n <= cuantas { q } else { q * (n - 1) / (cuantas - 1) }]))
    }).collect()
}

/// Desacuerdo medio entre claves, con los puntos que el ajuste no usa (los impares).
fn juzga(c: &[Arc<Clave>], m: &[Mat4], par: &[(usize, usize)]) -> f32 {
    let v: Vec<(usize, f32)> = par.par_iter().map(|&(i, j)| {
        let impar: Vec<_> = c[i].nube.iter().skip(1).step_by(2).copied().collect();
        let (n, _, e) = nota(&impar, &m[i], &[(&c[j], m[j].inverse())]);
        (n, e)
    }).collect();
    let n: usize = v.iter().map(|v| v.0).sum();
    v.iter().map(|v| v.0 as f32 * v.1).sum::<f32>() / n.max(1) as f32
}

/// Reparte el error por todo el recorrido. Devuelve las poses, o nada si no casan mejor.
fn afina(c: &[Arc<Clave>], m0: &[Mat4], a: &Ajustes) -> Option<Vec<Mat4>> {
    let n = c.len();
    let mut m: Vec<(Quat, Vec3)> = m0.iter().map(rigida).collect();
    let rel: Vec<(Quat, Vec3)> = (0..n).map(|k| if k == 0 { (Quat::IDENTITY, Vec3::ZERO) } else { rigida(&(c[k - 1].arkit.inverse() * c[k].arkit)) }).collect();
    let mut par = vec![];
    let vueltas = env("VU", 12.0) as i32;
    for it in 0..vueltas {
        let mm: Vec<Mat4> = m.iter().map(|x| monta(*x)).collect();
        if it % 4 == 0 { par = parejas(c, &mm, 8) }
        let alcance = (env("AL", 0.2) * env("BA", 0.75).powi(it)).max(env("MI", 0.04));
        let mut h = Bloques::nuevos(n);
        let mut b = vec![0f64; 6 * n];
        for u in 0..6 { h.en(0, 0)[u][u] += 1e10 }
        for k in 1..n {
            let ((ra, pa), (rb, pb)) = (m[k - 1], m[k]);
            let e = (ra * rel[k].0).inverse() * rb;
            let e = rb * (if e.w < 0.0 { -e } else { e }).to_scaled_axis();
            // El avance, en los ejes de la clave anterior: si ella gira, lo siguiente gira con ella.
            let av = ra * rel[k].1;
            let ep = pb - pa - av;
            let (et, er) = (env("ET", 1.0), env("ER", 1.0));
            let (wt, wr) = (1.0 / ((c[k].paso.0 * et) as f64).powi(2), 1.0 / ((c[k].paso.1 * er) as f64).powi(2));
            for u in 0..3 {
                let mut j = [0.0; 6];
                j[u] = 1.0;
                let mut t = [0.0; 6];
                t[u + 3] = 1.0;
                // d(av)/dω = ω × av.
                let eje = [Vec3::X, Vec3::Y, Vec3::Z][u];
                let g = av.cross(eje);
                let ta: V6 = [-g.x as f64, -g.y as f64, -g.z as f64, -t[3], -t[4], -t[5]];
                for (jb, ja, r, w) in [(j, j.map(|x| -x), e[u] as f64, wr), (t, ta, ep[u] as f64, wt)] {
                    h.suma(k, k, &jb, &jb, w);
                    h.suma(k - 1, k - 1, &ja, &ja, w);
                    h.suma(k, k - 1, &jb, &ja, w);
                    h.suma(k - 1, k, &ja, &jb, w);
                    for q in 0..6 {
                        b[6 * k + q] -= w * jb[q] * r;
                        b[6 * (k - 1) + q] -= w * ja[q] * r;
                    }
                }
            }
        }
        type Doce = ([[f64; 12]; 12], [f64; 12]);
        let caras: Vec<(usize, usize, Doce)> = par.par_iter().filter_map(|&(i, j)| {
            let (mut h, mut b, mut n) = ([[0f64; 12]; 12], [0f64; 12], 0);
            let par: Vec<_> = c[i].nube.iter().step_by(2).copied().collect();
            let inv = mm[j].inverse();
            c[j].casa(&par, &(inv * mm[i]), alcance, |q, g, d| {
                let (xw, gw) = (m[i].0 * *q, m[j].0 * g);
                let (x, y) = (xw.cross(gw), -(xw + m[i].1 - m[j].1).cross(gw));
                let f = [x.x, x.y, x.z, gw.x, gw.y, gw.z, y.x, y.y, y.z, -gw.x, -gw.y, -gw.z].map(f64::from);
                let w = 1.0 / (1.0 + (d / (0.4 * alcance)).powi(2)).powi(2) as f64;
                for u in 0..12 {
                    for v in 0..12 { h[u][v] += w * f[u] * f[v] }
                    b[u] -= w * f[u] * d as f64;
                }
                n += 1;
            });
            if n < 40 { return None }
            let e = (a.caras.1 / n as f32 / a.caras.0.powi(2)) as f64;
            Some((i, j, (h.map(|f| f.map(|x| x * e)), b.map(|x| x * e))))
        }).collect();
        for (i, j, (hh, bb)) in &caras {
            for (p, x) in [(0, *i), (6, *j)] {
                for (q, y) in [(0, *i), (6, *j)] {
                    let o = h.en(x, y);
                    for u in 0..6 { for v in 0..6 { o[u][v] += hh[p + u][q + v] } }
                }
                for u in 0..6 { b[6 * x + u] += bb[p + u] }
            }
        }
        let x = h.resuelve(&b);
        let mut mayor = 0f32;
        for (m, x) in m.iter_mut().zip(x.chunks_exact(6)) {
            let (w, d) = (Vec3::new(x[0] as f32, x[1] as f32, x[2] as f32), Vec3::new(x[3] as f32, x[4] as f32, x[5] as f32));
            *m = ((Quat::from_scaled_axis(w) * m.0).normalize(), m.1 + d);
            mayor = mayor.max(d.length() + w.length());
        }
        if !mayor.is_finite() || mayor > 3.0 { return None }
        if it > 8 && mayor < 2e-4 { break }
    }
    let m: Vec<Mat4> = m.into_iter().map(monta).collect();
    // Las parejas de las dos soluciones: que no gane por dejar de ver lo que no casa.
    par.extend(parejas(c, m0, 8));
    par.sort_unstable();
    par.dedup();
    if std::env::var("VE").is_ok() { println!("   juez {:.2} → {:.2} mm, {} parejas", 1e3 * juzga(c, m0, &par), 1e3 * juzga(c, &m, &par), par.len()) }
    (juzga(c, &m, &par) < 0.98 * juzga(c, m0, &par)).then_some(m)
}

/// Profundidad de un mapa ya abierto.
struct Vista {
    w: usize,
    h: usize,
    k: Intrinsics,
    z: Vec<f32>,
}

/// Se queda con lo que otras tomas de alrededor también ven: lo que dos o más ven a través, fuera (como `odometria::captura::contrasta`).
fn contrasta(m: &Vista, d: &mut (Vec<f32>, Vec<u8>), p: &Mat4, otras: &[(&Vista, Mat4)], exige: bool) {
    let van: Vec<_> = otras.iter().map(|o| (o.0, o.1.inverse() * *p)).collect();
    let (w, k) = (m.w, m.k);
    d.0.par_iter_mut().zip(&mut d.1).enumerate().with_min_len(1024).for_each(|(i, (z, c))| {
        if *z <= 0.0 { return }
        let q = k.unproject((i % w) as f32 + 0.5, (i / w) as f32 + 0.5, *z);
        let (mut si, mut no, mut miran) = (0, 0, 0);
        for (o, a) in &van {
            let q = a.transform_point3(q);
            let Some((u, v)) = o.k.project(q) else { continue };
            if u < 0.0 || v < 0.0 || u as usize >= o.w || v as usize >= o.h { continue }
            let d = o.z[v as usize * o.w + u as usize];
            miran += 1;
            if d <= 0.0 { continue }
            if (d - q.z).abs() < 0.012 + 0.012 * q.z { si += 1 } else if d > q.z { no += 1 }
        }
        if no >= 2 && no >= si || exige && miran >= 2 && si == 0 { *z = 0.0 } else if no > si { *c = 1.min(*c) }
    });
}

impl Mapa {
    fn nuevo(f: &DepthFrame, clave: usize, rel: Mat4) -> Self {
        let (w, h) = (f.width, f.height);
        let z: Vec<f32> = (0..h).flat_map(|y| f.depth[y * f.stride..][..w].iter().enumerate().map(move |(x, z)| if z.is_finite() && (w > 320 || !flying(f, x, y)) { *z } else { 0.0 })).collect();
        let c: Option<Vec<u8>> = f.confidence.map(|(c, p)| (0..h).flat_map(|y| c[y * p..][..w].iter().copied()).collect());
        let bits: Vec<u8> = c.as_ref().map_or(vec![], |c| c.chunks(8).map(|b| b.iter().enumerate().fold(0, |s, (i, c)| s | ((*c == 1) as u8) << i)).collect());
        Self { clave, rel, w, h, k: f.intrinsics, z: aprieta(&z, c.as_deref(), w), media: miniz_oxide::deflate::compress_to_vec(&bits, 1), vale: 1.0 }
    }
    fn abre(&self) -> (Vec<f32>, Vec<u8>) {
        let z = suelta(&self.z, self.w, self.h).unwrap_or_else(|| vec![0.0; self.w * self.h]);
        let b = miniz_oxide::inflate::decompress_to_vec(&self.media).unwrap_or_default();
        let c = (0..z.len()).map(|i| if b.get(i / 8).is_some_and(|b| b >> (i % 8) & 1 == 1) { 1 } else { 2 }).collect();
        (z, c)
    }
    fn como<'a>(&self, (z, c): &'a (Vec<f32>, Vec<u8>), m: Mat4) -> DepthFrame<'a> {
        DepthFrame { depth: z, width: self.w, height: self.h, stride: self.w, confidence: Some((c, self.w)), min_confidence: 1, intrinsics: self.k, cam_to_world: m, color: None }
    }
    fn vista(&self) -> Vista { Vista { w: self.w, h: self.h, k: self.k, z: self.abre().0 } }
    fn bytes(&self) -> usize { self.z.len() + self.media.len() }
}

/// Lo que se hace aparte.
struct Encargo {
    odo: Odometria,
    /// Tomas que aún no están en `odo`.
    nuevas: Vec<Nueva>,
    claves: Vec<Arc<Clave>>,
    poses: Vec<Mat4>,
    /// Con la pose con la que están ahora en el volumen.
    mapas: Vec<(Arc<Mapa>, Mat4)>,
    params: TsdfParams,
    options: FusionOptions,
    a: Ajustes,
}

struct Hecho {
    odo: Odometria,
    poses: Vec<Mat4>,
    mejora: bool,
    /// Bloques rehechos y su contenido. Los que no están en `vol` quedan vacíos.
    bloques: FxHashSet<IVec3>,
    vol: TsdfVolume,
    segundos: f64,
}

/// Grupos de 4³ bloques.
fn grupos(b: &FxHashSet<IVec3>) -> FxHashSet<IVec3> {
    b.iter().map(|b| *b >> 2).collect()
}

impl Encargo {
    fn hace(mut self) -> Hecho {
        let t0 = std::time::Instant::now();
        let con_fotos = self.a.fotos;
        let nuevas = if con_fotos {
            for n in self.nuevas {
                let antes = self.odo.cuantas_claves().checked_sub(1).map(|i| self.claves[i].arkit);
                self.odo.pon_de_fuera(&n.f, &n.gris, n.m, antes);
            }
            let m = self.odo.ajusta_de_fuera(env("RO", 2.0) as usize);
            let mut par = parejas(&self.claves, &m, 8);
            par.extend(parejas(&self.claves, &self.poses, 8));
            par.sort_unstable();
            par.dedup();
            let (x, y) = (juzga(&self.claves, &self.poses, &par), juzga(&self.claves, &m, &par));
            if std::env::var("VE").is_ok() { println!("   juez {:.2} → {:.2} mm, {} claves", 1e3 * x, 1e3 * y, m.len()) }
            (y < x).then_some(m)
        } else { afina(&self.claves, &self.poses, &self.a) };
        let t1 = t0.elapsed().as_secs_f64();
        let mejora = nuevas.is_some();
        let poses = nuevas.unwrap_or(self.poses);
        let ahora = |m: &Mapa| poses[m.clave] * m.rel;
        let mut vol = TsdfVolume::new(self.params);
        vol.options = self.options;
        // Lo movido, donde estaba y donde va.
        let banda = |m: &Mapa, z: &(Vec<f32>, Vec<u8>), p: Mat4| TsdfVolume::banda(self.params, &self.options, &m.como(z, p));
        let bloques: FxHashSet<IVec3> = self.mapas.par_iter().filter(|(m, f)| separa(f, &ahora(m)) > self.a.mueve).map(|(m, f)| {
            let z = m.abre();
            let mut b = banda(m, &z, *f);
            b.extend(banda(m, &z, ahora(m)));
            b
        }).reduce(FxHashSet::default, |mut a, b| { if a.len() < b.len() { return b.into_iter().chain(a).collect() } a.extend(b); a });
        if !bloques.is_empty() {
            let g = grupos(&bloques);
            // Con lo que ve cada uno por delante, además de su superficie: si no, vuelve lo que ya se había borrado.
            let lado = 4.0 * vol.block_size_m();
            let centros: Vec<Vec3> = g.iter().map(|g| (g.as_vec3() + 0.5) * lado).collect();
            vol.solo = bloques.clone();
            let mut abiertos: std::collections::VecDeque<(usize, Vista)> = Default::default();
            for (i, (m, _)) in self.mapas.iter().enumerate() {
                let p = ahora(m);
                let inv = p.inverse();
                let toca = centros.iter().any(|c| {
                    let x = inv.transform_point3(*c);
                    x.z > -lado && x.z < self.params.max_depth + lado && {
                        let (z, r) = (x.z.max(0.1), lado);
                        let (u, v) = (m.k.fx * x.x / z + m.k.cx, m.k.fy * x.y / z + m.k.cy);
                        let r = m.k.fx * r / z;
                        u > -r && v > -r && u < m.w as f32 + r && v < m.h as f32 + r
                    }
                });
                if !toca { continue }
                let mut z = m.abre();
                if env("CO", 1.0) > 0.0 && m.w <= 320 {
                    let van: Vec<usize> = [-4i32, -2, -1, 1, 2, 4].iter().filter_map(|o| usize::try_from(i as i32 + o).ok().filter(|j| *j < self.mapas.len())).collect();
                    while abiertos.front().is_some_and(|a| a.0 + 4 < i) { abiertos.pop_front(); }
                    for j in i.saturating_sub(4)..(i + 5).min(self.mapas.len()) { if abiertos.iter().all(|a| a.0 != j) { abiertos.push_back((j, self.mapas[j].0.vista())) } }
                    let ve = |j: usize| &abiertos.iter().find(|a| a.0 == j).unwrap().1;
                    let otras: Vec<_> = van.iter().map(|j| (ve(*j), ahora(&self.mapas[*j].0))).collect();
                    contrasta(ve(i), &mut z, &p, &otras, env("EX", 1.0) > 0.0);
                }
                vol.options.confidence_weight = self.options.confidence_weight.map(|w| w * m.vale);
                vol.integrate(&m.como(&z, p));
            }
        }
        if std::env::var("VE").is_ok() { println!("   ajuste {t1:.1} s, rehacer {:.1} s, {} bloques", t0.elapsed().as_secs_f64() - t1, bloques.len()) }
        Hecho { odo: self.odo, poses, mejora, bloques, vol, segundos: t0.elapsed().as_secs_f64() }
    }
}

#[derive(Clone, Copy, Debug, Default)]
pub struct Informe {
    /// Fundido o descartado.
    pub fundido: bool,
    /// Colocado contra una zona vista antes de irse a otra.
    pub vuelta: bool,
    /// Parte de lo que ve que casa con las claves.
    pub casa: f32,
    pub cierres: u32,
    pub rehechos: u32,
}

/// Foto en gris del mismo instante que la profundidad (el plano Y del búfer), con sus intrínsecos.
#[derive(Clone, Copy)]
pub struct Foto<'a> {
    pub gris: &'a [u8],
    pub w: usize,
    pub h: usize,
    pub paso: usize,
    pub k: Intrinsics,
}

pub struct Cierre {
    pub a: Ajustes,
    /// `None` mientras está en segundo plano.
    odo: Option<Odometria>,
    nuevas: Vec<Nueva>,
    claves: Vec<Arc<Clave>>,
    poses: Vec<Mat4>,
    mapas: Vec<(Arc<Mapa>, Mat4)>,
    ultimo_mapa: f64,
    /// Lo del último segundo, abierto.
    cerca: std::collections::VecDeque<(f64, Vista, Mat4)>,
    /// Mundo de ARKit → el corregido.
    pub correccion: Mat4,
    antes: Option<(f64, Mat4)>,
    quieto: f64,
    /// Lo que ha podido fallar ARKit desde la última clave, y desde que se casó con algo (m, rad).
    duda: (f32, f32),
    suelto: (f32, f32),
    pide: bool,
    fondo: Option<(std::thread::JoinHandle<Hecho>, usize, usize, f64)>,
    /// Al medir: hasta cuándo tarda lo que está en marcha.
    llega: Option<f64>,
    grupo: Arc<rayon::ThreadPool>,
    reloj: std::time::Instant,
    ajustadas: usize,
    pub informe: Informe,
    /// Segundos de cada trabajo aparte.
    pub tardado: Vec<f64>,
}

impl Cierre {
    pub fn nuevo(a: Ajustes) -> Self {
        Self {
            odo: Some(Odometria::nueva(None, Escaneo::ajustes())), nuevas: vec![],
            a, claves: vec![], poses: vec![], mapas: vec![], ultimo_mapa: f64::MIN, cerca: Default::default(), correccion: Mat4::IDENTITY, antes: None, quieto: 0.0, duda: (0.0, 0.0), suelto: (0.0, 0.0), pide: false,
            fondo: None, llega: None, grupo: Arc::new(rayon::ThreadPoolBuilder::new().num_threads(2).build().unwrap()), reloj: std::time::Instant::now(), ajustadas: 0, informe: Informe::default(), tardado: vec![],
        }
    }

    pub fn bytes(&self) -> usize {
        self.mapas.iter().map(|m| m.0.bytes()).sum::<usize>() + self.claves.iter().map(|c| c.z.len() * 2 + c.nube.len() * 24).sum::<usize>()
    }
    pub fn cuantas(&self) -> (usize, usize) { (self.claves.len(), self.mapas.len()) }

    /// ¿Se puede fundir? Y lo que ARKit ha podido fallar desde el fotograma anterior.
    fn mide_paso(&mut self, f: &DepthFrame, t: f64) -> bool {
        let m = f.cam_to_world;
        let firme = match self.antes {
            Some((t0, m0)) if t > t0 && t - t0 < 0.35 => {
                let dt = (t - t0) as f32;
                let (d, g) = (m.w_axis.distance(m0.w_axis), rigida(&m).0.angle_between(rigida(&m0).0));
                let mut e = (self.a.deriva.0 * d + self.a.deriva.0 * 0.3 * g + 0.0003, self.a.deriva.1 * g + 0.002 * d + 0.0001);
                if d / dt > 3.0 {
                    // Salto de ARKit: la cámara no se ha movido, ha cambiado el mapa. Se sigue desde donde estaba.
                    self.quieto = t + 0.5;
                    self.correccion = self.correccion * m0 * m.inverse();
                    e = (0.05, 0.02);
                }
                for q in [&mut self.duda, &mut self.suelto] { *q = (q.0 + e.0, q.1 + e.1) }
                t >= self.quieto && d / dt < 1.0 && g / dt < 1.5
            }
            // Un parón: no se sabe qué ha pasado.
            _ => { self.quieto = t + 0.3; for q in [&mut self.duda, &mut self.suelto] { *q = (q.0 + 0.02, q.1 + 0.01) } false }
        };
        self.antes = Some((t, m));
        firme
    }

    /// Coloca el fotograma, lo funde en `vol` y pone en marcha las correcciones. `f` lleva la pose de ARKit; devuelve la corregida.
    pub fn fotograma(&mut self, vol: &mut TsdfVolume, f: &DepthFrame, gris: Option<Foto>, t: f64) -> Mat4 {
        self.recoge(vol, t);
        let firme = self.mide_paso(f, t);
        self.informe = Informe { fundido: false, vuelta: false, casa: 0.0, ..self.informe };
        if !firme { return self.correccion * f.cam_to_world }
        let hoy = Clave::nueva(f, t);
        let mut pose = self.correccion * f.cam_to_world;
        if hoy.nube.len() >= 80 && !self.claves.is_empty() {
            let (p, vuelta) = self.situa(&hoy, pose);
            if vuelta && separa(&p, &pose) > 0.008 { self.pide = true }
            pose = p;
            self.informe.vuelta = vuelta;
        }
        self.correccion = pose * f.cam_to_world.inverse();
        self.guarda(f, gris, t, hoy, pose);
        if env("CO", 1.0) > 0.0 && f.width <= 320 {
            let (w, h) = (f.width, f.height);
            let z: Vec<f32> = (0..h).flat_map(|y| f.depth[y * f.stride..][..w].iter().map(|z| if z.is_finite() { *z } else { 0.0 })).collect();
            let c = f.confidence.map_or(vec![2; w * h], |(c, p)| (0..h).flat_map(|y| c[y * p..][..w].iter().copied()).collect());
            let v = Vista { w, h, k: f.intrinsics, z };
            let mut d = (v.z.clone(), c);
            while self.cerca.front().is_some_and(|c| t - c.0 > 1.2) { self.cerca.pop_front(); }
            let otras: Vec<_> = self.cerca.iter().map(|c| (&c.1, c.2)).collect();
            contrasta(&v, &mut d, &pose, &otras, env("EX", 1.0) > 0.0);
            // Lo quitado queda como confianza nula, no como agujero: el filtro de bordes mira a los vecinos.
            for (i, z) in d.0.iter().enumerate() { if *z == 0.0 { d.1[i] = 0 } }
            vol.integrate(&DepthFrame { depth: &v.z, stride: w, confidence: Some((&d.1, w)), cam_to_world: pose, ..*f });
            if self.cerca.back().is_none_or(|c| t - c.0 > 0.18) { self.cerca.push_back((t, v, pose)) }
        } else {
            vol.integrate(&DepthFrame { cam_to_world: pose, ..*f });
        }
        self.informe.fundido = true;
        self.lanza(vol, t);
        pose
    }

    /// La pose contra las claves que ven lo mismo. Verdadero: contra las de antes de haberse ido a otra parte.
    fn situa(&mut self, hoy: &Clave, pose: Mat4) -> (Mat4, bool) {
        let n = self.claves.len();
        let ven: Vec<usize> = (0..n).into_par_iter().with_min_len(64).filter(|&j| {
            let m = self.poses[j].inverse() * pose;
            m.z_axis.z > 0.2 && self.claves[j].ve(&hoy.nube, &m, 23) > 0.35
        }).collect();
        // Hacia atrás en el tiempo hasta un hueco de 5 s: lo reciente. Antes de él, lo antiguo.
        let mut corte = ven.len();
        let mut t = hoy.t;
        while corte > 0 && t - self.claves[ven[corte - 1]].t < 5.0 { t = self.claves[ven[corte - 1]].t; corte -= 1 }
        let reparte = |v: &[usize]| -> Vec<(&Clave, Mat4)> {
            let q = v.len().min(6);
            (0..q).map(|i| v[if q == v.len() { i } else { i * (v.len() - 1) / (q - 1) }]).map(|j| (&*self.claves[j], self.poses[j].inverse())).collect()
        };
        for (v, vuelta) in [(&ven[..corte], true), (&ven[corte..], false)] {
            if v.is_empty() { continue }
            let refs = reparte(v);
            let s = (self.suelto.0.max(0.002), self.suelto.1.max(0.001));
            let p = coloca(&hoy.nube, &pose, &refs, s);
            let (a, d) = (nota(&hoy.nube, &pose, &refs), nota(&hoy.nube, &p, &refs));
            // Que se vea bastante, que case y que no sea peor que como estaba.
            if d.0 >= 150 && d.1 > 0.5 && d.2 <= a.2 {
                self.suelto = (0.0, 0.0);
                self.informe.casa = d.1;
                return (p, vuelta);
            }
        }
        (pose, false)
    }

    fn guarda(&mut self, f: &DepthFrame, gris: Option<Foto>, t: f64, mut hoy: Clave, pose: Mat4) {
        // Con fotos, solo valen los fotogramas que la traen: sin ella no hay puntos.
        let nueva = (gris.is_some() || !self.a.fotos) && self.poses.last().is_none_or(|p| {
            let ((ra, pa), (rb, pb)) = (rigida(p), rigida(&pose));
            pa.distance(pb) / self.a.clave.0 + ra.angle_between(rb) / self.a.clave.1 > 1.0
        });
        if nueva && hoy.nube.len() >= 80 {
            hoy.paso = (self.duda.0.max(0.001), self.duda.1.max(0.0005));
            self.duda = (0.0, 0.0);
            if let Some(g) = gris {
                let (w, h) = (f.width, f.height);
                let z = (0..w * h).map(|i| {
                    let (x, y) = (i % w, i / w);
                    let z = f.depth[y * f.stride + x];
                    if z.is_finite() && z > 0.0 && f.confidence.is_none_or(|(c, p)| c[y * p + x] >= 2) { z } else { 0.0 }
                }).collect();
                self.nuevas.push(Nueva { f: Fotograma { t, w, h, k: f.intrinsics, z, confianza: None, principal: None, ultra: None }, gris: Gris::de(g.gris, g.w, g.h, g.paso, g.k, 640), m: f.cam_to_world });
            }
            self.claves.push(Arc::new(hoy));
            self.poses.push(pose);
        }
        let Some(c) = self.poses.last() else { return };
        if t - self.ultimo_mapa >= self.a.mapa {
            self.ultimo_mapa = t;
            self.mapas.push((Arc::new(Mapa::nuevo(f, self.poses.len() - 1, c.inverse() * pose)), pose));
        } else if let Some(m) = self.mapas.last_mut().and_then(|m| Arc::get_mut(&mut m.0)) {
            m.vale += 1.0;
        }
    }

    fn lanza(&mut self, vol: &TsdfVolume, t: f64) {
        let toca = self.pide || self.claves.len() >= self.ajustadas + 15;
        if !self.a.cierra || self.fondo.is_some() || !toca || self.claves.len() < 8 { return }
        self.pide = false;
        self.ajustadas = self.claves.len();
        let Some(odo) = self.odo.take() else { return };
        let e = Encargo { odo, nuevas: std::mem::take(&mut self.nuevas), claves: self.claves.clone(), poses: self.poses.clone(), mapas: self.mapas.clone(), params: vol.params, options: vol.options, a: self.a };
        let g = self.grupo.clone();
        self.reloj = std::time::Instant::now();
        self.fondo = Some((std::thread::spawn(move || g.install(|| e.hace())), self.claves.len(), self.mapas.len(), t));
    }

    /// Si lo de segundo plano ha acabado, lo aplica.
    fn recoge(&mut self, vol: &mut TsdfVolume, t: f64) {
        let Some((h, _, _, t0)) = &self.fondo else { return };
        if self.a.lento > 0.0 && self.llega.is_none() {
            // Al medir: el resultado llega cuando habría llegado.
            while !h.is_finished() { std::thread::sleep(std::time::Duration::from_millis(1)) }
            self.llega = Some(t0 + self.a.lento * self.reloj.elapsed().as_secs_f64());
        }
        if !h.is_finished() || self.llega.is_some_and(|x| t < x) { return }
        self.llega = None;
        let (h, nc, nm, _) = self.fondo.take().unwrap();
        let Ok(mut r) = h.join() else { return };
        self.odo = Some(r.odo);
        self.tardado.push(r.segundos);
        if r.mejora { self.informe.cierres += 1 }
        let lleva = r.poses[nc - 1] * self.poses[nc - 1].inverse();
        for p in &mut self.poses[nc..] { *p = lleva * *p }
        self.poses[..nc].copy_from_slice(&r.poses);
        self.correccion = lleva * self.correccion;
        // Lo fundido mientras tanto en esos bloques.
        let ahora = |m: &Mapa| self.poses[m.clave] * m.rel;
        if !r.bloques.is_empty() {
            for (m, _) in &self.mapas[nm..] {
                let p = ahora(m);
                r.vol.options.confidence_weight = vol.options.confidence_weight.map(|w| w * m.vale);
                r.vol.integrate(&m.como(&m.abre(), p));
            }
            vol.changes += 1;
            for b in &r.bloques { vol.cambia(*b, &mut r.vol) }
            self.informe.rehechos += r.bloques.len() as u32;
            for (m, f) in &mut self.mapas[..nm] { if separa(f, &ahora(m)) > self.a.mueve { *f = ahora(m) } }
        }
    }

    /// Todo desde cero con las poses de ahora.
    pub fn funde_todo(&self, como: &TsdfVolume, arkit: bool, contrastado: bool) -> TsdfVolume {
        let mut v = TsdfVolume::new(como.params);
        v.options = como.options;
        let poses: Vec<Mat4> = self.mapas.iter().map(|(m, _)| if arkit { self.claves[m.clave].arkit * m.rel } else { self.poses[m.clave] * m.rel }).collect();
        let d: Vec<Vista> = self.mapas.par_iter().map(|m| m.0.vista()).collect();
        for (i, (m, _)) in self.mapas.iter().enumerate() {
            let mut z = m.abre();
            if contrastado {
                let otras: Vec<_> = [-4i32, -2, -1, 1, 2, 4].iter().filter_map(|o| { let j = usize::try_from(i as i32 + o).ok()?; Some((d.get(j)?, poses[j])) }).collect();
                contrasta(&d[i], &mut z, &poses[i], &otras, env("EXF", 0.0) > 0.0);
            }
            v.options.confidence_weight = como.options.confidence_weight.map(|w| w * m.vale);
            v.integrate(&m.como(&z, poses[i]));
        }
        v
    }

    /// Al terminar: espera a lo pendiente y hace una última corrección con todo.
    pub fn termina(&mut self, vol: &mut TsdfVolume) {
        if !self.a.cierra { return }
        for _ in 0..2 {
            if let Some(f) = &self.fondo { while !f.0.is_finished() { std::thread::sleep(std::time::Duration::from_millis(2)) } }
            self.recoge(vol, f64::MAX);
            self.pide = true;
            self.lanza(vol, 0.0);
        }
        if let Some(f) = &self.fondo { while !f.0.is_finished() { std::thread::sleep(std::time::Duration::from_millis(2)) } }
        self.recoge(vol, f64::MAX);
    }
}
