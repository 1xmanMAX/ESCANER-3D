//! Escanear con ARKit sin que al volver a una zona salga una segunda capa.
//!
//! La posición de ARKit deriva unos centímetros y el volumen ya fundido no se corrige solo. Aquí cada fotograma se coloca contra lo que vieron, de esa misma zona, las
//! tomas clave ANTIGUAS (no contra el volumen, que solo tira de 4 cm y mezcla lo viejo con lo nuevo); si al volver no casa con ellas, se reparte el error por todo el
//! recorrido (grafo de poses con ARKit entre claves seguidas y superficie contra superficie entre las que ven lo mismo) y se rehacen, aparte, solo los bloques
//! tocados, con la profundidad guardada. Nada se aplica si no casa mejor que antes.
//!
//! Ideas, no código: rehacer lo fundido al corregir, de BundleFusion (Dai et al., 2017); casar lo activo con lo antiguo, de ElasticFusion (Whelan et al., 2015); trozos
//! corregibles, de Voxgraph (Reijgwart et al., 2020); la búsqueda crece con lo andado sin ver nada conocido, de KISS-SLAM (Guadagnino et al., 2025).

use crate::camera::{ColorImage, Intrinsics};
use crate::odometria::{externa::Gris, escaneo::Escaneo, Fotograma, Odometria, ajuste::{Bloques, V6}, captura::{aprieta, suelta}, resuelve6};
use crate::tsdf::{flying, DepthFrame, FusionOptions, TsdfParams, TsdfVolume};
use glam::{IVec3, Mat4, Quat, Vec3};
use rayon::prelude::*;
use rustc_hash::FxHashSet;
use std::io::{self, Write};
use std::path::Path;
use std::sync::{atomic::{AtomicU32, Ordering}, Arc};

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
    /// Hilos del segundo plano.
    pub hilos: usize,
}

impl Default for Ajustes {
    fn default() -> Self {
        Self { clave: (0.12, 0.2), mapa: 0.19, deriva: (0.01, 0.004), caras: (0.005, 60.0), lento: 0.0, mueve: 0.01, cierra: true, hilos: 2 }
    }
}

/// Mapa de una toma clave a la mitad, para casar otras con él.
#[derive(Clone)]
struct Clave {
    t: f64,
    /// Cámara → mundo de ARKit, sin sus saltos: `cose` · la que dio.
    arkit: Mat4,
    cose: Mat4,
    /// Desde la anterior hubo un salto o un parón: lo que puede fallar de más (m, rad).
    salto: (f32, f32),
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
    /// Su foto en gris, en JPEG, por si hay que volver a empezar el ajuste.
    foto: Arc<Vec<u8>>,
    kf: Intrinsics,
}

/// Lo que el ajuste con fotos necesita de una clave.
struct Nueva {
    f: Fotograma,
    /// `None`: la de la clave.
    gris: Option<Gris>,
}

impl Nueva {
    /// De una clave ya guardada. Su profundidad tiene uno de cada dos píxeles, el (2x+1, 2y+1): su centro está en 2x+1,5.
    fn de(c: &Clave) -> Self {
        let k = Intrinsics { fx: c.k.fx * 0.5, fy: c.k.fy * 0.5, cx: (c.k.cx - 0.5) * 0.5, cy: (c.k.cy - 0.5) * 0.5 };
        Self { f: Fotograma { t: c.t, w: c.w, h: c.h, k, z: c.z.iter().map(|z| *z as f32 * 1e-3).collect(), confianza: None, principal: None, ultra: None }, gris: None }
    }
}

/// La pose de ARKit `m`, de la hora `t`, con la corrección de las claves `i` e `i` + 1.
fn entre(claves: &[Arc<Clave>], poses: &[Mat4], i: usize, t: f64, m: &Mat4) -> Mat4 {
    let lleva = |i: usize| rigida(&(poses[i] * claves[i].arkit.inverse() * *m));
    let a = lleva(i);
    if i + 1 >= claves.len() || t <= claves[i].t { return monta(a) }
    let b = lleva(i + 1);
    let f = ((t - claves[i].t) / (claves[i + 1].t - claves[i].t).max(1e-6)).clamp(0.0, 1.0) as f32;
    monta((a.0.slerp(b.0, f), a.1.lerp(b.1, f)))
}

/// Un mapa entero, comprimido, para volver a fundirlo.
#[derive(Clone)]
struct Mapa {
    t: f64,
    /// La última clave antes que él.
    clave: usize,
    /// Cámara → mundo de ARKit, sin sus saltos.
    m: Mat4,
    w: usize,
    h: usize,
    k: Intrinsics,
    z: Vec<u8>,
    /// Un bit por píxel: confianza media.
    media: Vec<u8>,
    /// JPEG, un píxel por cada uno del LiDAR. Vacío: sin color.
    color: Vec<u8>,
    /// Fotogramas a los que representa.
    vale: f32,
    /// Por cuánto multiplicar lo guardado.
    escala: f32,
    /// Lo más lejano de cada celda (m).
    lejos: Vec<f32>,
}

const CELDAS: usize = 16;
/// Mapas a cada lado con los que se contrasta uno.
const LADOS: usize = 4;
/// Claves nuevas que entran de una vez en el ajuste.
const GRUPO: usize = 15;
/// Bloques que se rehacen de una vez: unos 170 MB.
const TANDA: usize = 30_000;
/// Los que se guardan como mucho: unos 40 kB cada uno.
const MAPAS: usize = 2400;

/// Un mapa recién llegado, a la espera de los siguientes para contrastarlo.
struct Crudo {
    t: f64,
    m: Mat4,
    v: Vista,
    c: Vec<u8>,
    color: Vec<u8>,
    clave: usize,
    vale: f32,
    /// Con la que se ha fundido, y la que más se aparta de ella en los fotogramas siguientes.
    pose: Mat4,
    otra: Mat4,
}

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
        let mut c = Self { t, arkit: f.cam_to_world, cose: Mat4::IDENTITY, salto: (0.0, 0.0), paso: (0.0, 0.0), k: f.intrinsics, w, h, z, nube: vec![], centro: Vec3::ZERO, foto: Default::default(), kf: f.intrinsics };
        c.mide_nube();
        c
    }

    fn mide_nube(&mut self) {
        let (w, h) = (self.w, self.h);
        let paso = ((w * h) as f32 / 700.0).sqrt().max(1.0) as usize;
        self.nube = (paso / 2 + 2..h - 2).step_by(paso).flat_map(|y| (paso / 2 + 2..w - 2).step_by(paso).map(move |x| y * w + x))
            .filter_map(|i| { let (p, n) = self.cara(i)?; (p.z < 4.0 && n.dot(p) < -0.25 * p.length()).then_some((p, n)) }).collect();
        self.centro = self.nube.iter().map(|q| q.0).sum::<Vec3>() / self.nube.len().max(1) as f32;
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
        (x.z > 0.1 && u >= 2 && v >= 2 && u < self.w as i32 - 2 && v < self.h as i32 - 2).then(|| v as usize * self.w + u as usize)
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
fn coloca(nube: &[(Vec3, Vec3)], m0: &Mat4, inicio: &Mat4, refs: &[(&Clave, Mat4)], s: (f32, f32)) -> Mat4 {
    let (r0, p0) = rigida(m0);
    let (mut r, mut p) = rigida(inicio);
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
        if n < 60 { return *inicio }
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
        let Some(x) = resuelve6(h, b) else { return *inicio };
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
    const VUELTAS: i32 = 12;
    for it in 0..VUELTAS {
        let mm: Vec<Mat4> = m.iter().map(|x| monta(*x)).collect();
        if it % 4 == 0 { par = parejas(c, &mm, 8) }
        let alcance = (0.2 * 0.75f32.powi(it)).max(0.04);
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
            let (wt, wr) = (1.0 / (c[k].paso.0 as f64).powi(2), 1.0 / (c[k].paso.1 as f64).powi(2));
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
    (juzga(c, &m, &par) < 0.98 * juzga(c, m0, &par)).then_some(m)
}

/// Profundidad de un mapa ya abierto.
struct Vista {
    w: usize,
    h: usize,
    k: Intrinsics,
    z: Vec<f32>,
}

/// Se queda con lo que otras tomas de alrededor también ven, como `odometria::captura::contrasta`: devuelve la confianza, 0 = fuera. Más estricto: si dos o más lo tienen
/// delante y ninguna lo ve, tampoco vale. `directo`: lo que aún no confirma nadie entra con poco peso.
fn contrasta(m: &Vista, c: &[u8], p: &Mat4, otras: &[(&Vista, Mat4)], directo: bool) -> Vec<u8> {
    let van: Vec<_> = otras.iter().map(|o| (o.0, o.1.inverse() * *p)).collect();
    let (w, k) = (m.w, m.k);
    m.z.par_iter().zip(c).enumerate().with_min_len(2048).map(|(i, (z, c))| {
        if *z <= 0.0 || *c == 0 { return 0 }
        let q = k.unproject((i % w) as f32 + 0.5, (i / w) as f32 + 0.5, *z);
        let (mut si, mut no, mut miran) = (0, 0, 0);
        for (o, a) in &van {
            let q = a.transform_point3(q);
            let Some((u, v)) = o.k.project(q) else { continue };
            if u < 0.0 || v < 0.0 || u as usize >= o.w || v as usize >= o.h { continue }
            let d = o.z[v as usize * o.w + u as usize];
            if d <= 0.0 { continue }
            miran += 1;
            if (d - q.z).abs() < 0.012 + 0.012 * q.z { si += 1 } else if d > q.z { no += 1 }
        }
        if no >= 2 && no >= si || miran >= 2 && si == 0 { 0 } else if no > si || directo && si == 0 { 1 } else { *c }
    }).collect()
}

/// La foto, con un píxel por cada uno del LiDAR.
fn miniatura(c: &ColorImage, w: usize, h: usize) -> Vec<u8> {
    let rgb: Vec<u8> = (0..w * h).flat_map(|i| {
        c.sample_normalized(((i % w) as f32 + 0.5) / w as f32, ((i / w) as f32 + 0.5) / h as f32).unwrap_or_default().map(|v| v.clamp(0.0, 255.0) as u8)
    }).collect();
    let mut j = vec![];
    if jpeg_encoder::Encoder::new(&mut j, 88).encode(&rgb, w as u16, h as u16, jpeg_encoder::ColorType::Rgb).is_err() { j.clear() }
    j
}

impl Mapa {
    /// Dónde está con las claves en `poses`: la corrección pasa poco a poco de una clave a la siguiente. ARKit puede corregirse varios centímetros en un segundo, sobre todo al
    /// empezar, y eso no lo cuenta la clave de antes.
    fn donde(&self, claves: &[Arc<Clave>], poses: &[Mat4]) -> Mat4 { entre(claves, poses, self.clave, self.t, &self.m) }
    /// Comprime lo que queda tras contrastarlo con lo de alrededor.
    fn guarda(&mut self, z: &[f32], c: &[u8]) {
        let bits: Vec<u8> = c.chunks(8).map(|b| b.iter().enumerate().fold(0, |s, (i, c)| s | ((*c == 1) as u8) << i)).collect();
        self.z = aprieta(z, Some(c), self.w);
        self.media = miniz_oxide::deflate::compress_to_vec(&bits, 1);
        self.lejos = vec![0.0; CELDAS * CELDAS];
        for (i, z) in z.iter().enumerate().filter(|(i, z)| **z > 0.0 && c[*i] > 0) {
            let l = &mut self.lejos[i / self.w * CELDAS / self.h * CELDAS + i % self.w * CELDAS / self.w];
            *l = l.max(*z);
        }
    }
    /// ¿Dice algo de esta esfera (ejes de su cámara)? Lo que tapa la superficie, no.
    fn alcanza(&self, x: Vec3, r: f32) -> bool {
        if x.z < -r { return false }
        let z = x.z.max(0.15);
        let celda = |v: f32, n: usize| v / n as f32 * CELDAS as f32;
        let (u, v) = (celda(self.k.fx * x.x / z + self.k.cx, self.w), celda(self.k.fy * x.y / z + self.k.cy, self.h));
        let (ru, rv) = (celda(self.k.fx * r / z, self.w), celda(self.k.fy * r / z, self.h));
        let hasta = CELDAS as f32 - 1.0;
        if u + ru < 0.0 || v + rv < 0.0 || u - ru > hasta + 1.0 || v - rv > hasta + 1.0 { return false }
        let (a, b, c, d) = ((u - ru).clamp(0.0, hasta) as usize, (u + ru).clamp(0.0, hasta) as usize, (v - rv).clamp(0.0, hasta) as usize, (v + rv).clamp(0.0, hasta) as usize);
        (c..=d).any(|j| self.lejos[j * CELDAS + a..=j * CELDAS + b].iter().any(|l| *l > 0.0 && l + r > x.z))
    }
    fn abre(&self) -> (Vec<f32>, Vec<u8>) {
        let mut z = suelta(&self.z, self.w, self.h).unwrap_or_else(|| vec![0.0; self.w * self.h]);
        if self.escala != 1.0 { z.iter_mut().for_each(|z| *z *= self.escala) }
        let b = miniz_oxide::inflate::decompress_to_vec(&self.media).unwrap_or_default();
        let c = (0..z.len()).map(|i| if b.get(i / 8).is_some_and(|b| b >> (i % 8) & 1 == 1) { 1 } else { 2 }).collect();
        (z, c)
    }
    fn como<'a>(&self, (z, c): &'a (Vec<f32>, Vec<u8>), m: Mat4) -> DepthFrame<'a> {
        DepthFrame { depth: z, width: self.w, height: self.h, stride: self.w, confidence: Some((c, self.w)), min_confidence: 1, intrinsics: self.k, cam_to_world: m, color: None }
    }
    /// Lo funde en `v` con la pose `m`, también el color.
    fn funde(&self, v: &mut TsdfVolume, m: Mat4, pesos: &[f32; 3]) {
        v.options.confidence_weight = pesos.map(|w| w * self.vale);
        let foto = if self.color.is_empty() { None } else { crate::textura::lee_jpeg_bytes(self.color.clone()).ok() };
        let bgra: Option<Vec<u8>> = foto.as_ref().map(|f| f.rgb.chunks_exact(3).flat_map(|c| [c[2], c[1], c[0], 255]).collect());
        let color = foto.as_ref().zip(bgra.as_ref()).map(|(f, d)| ColorImage::Bgra8 { data: d, stride: 4 * f.w, width: f.w, height: f.h });
        v.integrate(&DepthFrame { color, ..self.como(&self.abre(), m) });
    }
    fn bytes(&self) -> usize { self.z.len() + self.media.len() + self.color.len() + 4 * self.lejos.len() }
}

/// Un mapa y las dos poses más distintas con las que se ha fundido: la suya, y la que más se apartó en los fotogramas de alrededor, que no se guardan (la corrección puede
/// saltar entre medias, y su lámina se quedaría sin dueño).
type Puesto = (Arc<Mapa>, Mat4, Mat4);

fn movido((_, a, b): &Puesto, p: &Mat4, tol: f32) -> bool {
    separa(a, p) > tol || separa(b, p) > tol
}

/// Lo que se hace aparte.
struct Encargo {
    odo: Odometria,
    /// Tomas que aún no están en `odo`.
    nuevas: Vec<Nueva>,
    /// Sin ajustar: solo rehacer lo movido.
    ligero: bool,
    /// De la tanda anterior.
    quedan: Vec<IVec3>,
    claves: Vec<Arc<Clave>>,
    poses: Vec<Mat4>,
    /// Con la pose con la que están ahora en el volumen.
    mapas: Vec<Puesto>,
    params: TsdfParams,
    options: FusionOptions,
    /// `TsdfVolume::depth_offset`.
    desfase: f32,
    a: Ajustes,
    fotos: bool,
    entero: bool,
    /// De 0 a 1000.
    va: Arc<AtomicU32>,
    tanda: usize,
}

struct Hecho {
    /// Desacuerdo entre claves (mm) con las poses que había y con las nuevas.
    juicio: (f32, f32),
    /// Las de las claves nuevas, en JPEG.
    fotos: Vec<(usize, Vec<u8>)>,
    /// Los que no han cabido en esta tanda.
    quedan: Vec<IVec3>,
    ligero: bool,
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

/// En conjunto da igual dónde quede el escaneo: se deja donde más claves se queden quietas, que es menos que rehacer.
fn arrima(m: Vec<Mat4>, antes: &[Mat4], tol: f32) -> Vec<Mat4> {
    let quietas = |d: &Mat4| m.iter().zip(antes).map(|(m, a)| (1.0 - separa(&(*d * *m), a) / (2.0 * tol)).max(0.0)).sum::<f32>();
    let d: Vec<Mat4> = m.iter().zip(antes).map(|(m, a)| monta(rigida(&(*a * m.inverse())))).collect();
    let mejor = d.par_iter().map(|d| (quietas(d), d)).max_by(|a, b| a.0.total_cmp(&b.0));
    let d = mejor.map_or(Mat4::IDENTITY, |x| *x.1);
    m.into_iter().map(|m| d * m).collect()
}

/// Una clave, para deducir la escala.
struct Paso {
    t: f64,
    arkit: Vec3,
    modelo: Vec3,
    /// Hubo un salto de ARKit desde la anterior.
    salto: bool,
}

/// (escala, si está clara). Clara: cada mitad del recorrido, por su cuenta, se aparta de 1 más de un 1 % y hacia el mismo lado. En once habitaciones con un LiDAR que mide bien,
/// las dos mitades se llevaban un 0,9 % de media; con uno alargado un 3 %, las dos lo veían siempre.
fn escala_de(c: &[Paso]) -> (f32, bool) {
    // Lo que avanza la cámara según cada uno, en tramos de 40 cm y menos de 15 s.
    let v: Vec<(usize, usize, f32)> = (0..c.len()).filter_map(|i| {
        let j = (i + 1..c.len()).take_while(|j| !c[*j].salto && c[*j].t - c[i].t < 15.0).find(|j| c[*j].arkit.distance(c[i].arkit) > 0.4)?;
        Some((i, j, c[j].arkit.distance(c[i].arkit) / c[j].modelo.distance(c[i].modelo).max(0.1)))
    }).collect();
    let orden = |vale: &dyn Fn(usize, usize) -> bool| {
        let mut x: Vec<f32> = v.iter().filter(|v| vale(v.0, v.1)).map(|v| v.2).collect();
        x.sort_by(f32::total_cmp);
        x
    };
    let x = orden(&|_, _| true);
    if x.len() < 20 { return (1.0, false) }
    let q = |f: f32| x[(x.len() as f32 * f) as usize];
    // Lo que baila la mediana.
    if 0.5 * (q(0.84) - q(0.16)) / (x.len() as f32 / 6.0).sqrt() > 0.01 { return (1.0, false) }
    // Los tramos que cruzan de una mitad a otra no son de ninguna.
    let m = c.len() / 2;
    let lado = |x: Vec<f32>| if x.len() < 10 { 0 } else { match x[x.len() / 2] { e if e > 1.01 => 1, e if e < 0.99 => -1, _ => 0 } };
    let (a, b) = (lado(orden(&|_, j| j < m)), lado(orden(&|i, _| i >= m)));
    (q(0.5), a != 0 && a == b)
}

impl Encargo {
    fn hace(mut self) -> Hecho {
        let t0 = std::time::Instant::now();
        let con_fotos = self.fotos;
        let mut fotos = vec![];
        let mut juicio = (0.0, 0.0);
        let nuevas = if self.ligero { None } else if con_fotos {
            let desde = self.odo.cuantas_claves();
            let mut bien = true;
            // Si se ha juntado mucho, por grupos: decenas de segundos de golpe llegan tan derivados que no se reconocen los puntos de antes y la vuelta no se cierra.
            let de_archivo = self.nuevas.iter().all(|n| n.gris.is_none()) && !self.nuevas.is_empty();
            let mut hasta = desde;
            for n in self.nuevas {
                if !de_archivo && self.odo.cuantas_claves() - hasta >= GRUPO {
                    self.odo.asienta_de_fuera(hasta);
                    hasta = self.odo.cuantas_claves();
                }
                let i = self.odo.cuantas_claves();
                let (c, a) = (&self.claves[i], i.checked_sub(1));
                // Tras un salto, o al cargar, se empieza por donde se colocó mirando lo antiguo. Si no, por el paso de ARKit: partir siempre de lo colocado en directo
                // deja el ajuste peor (de 9 a 12 % de superficie doble en un vídeo de seis minutos).
                let desde = a.map_or(Mat4::IDENTITY, |a| if c.salto.0 > 0.0 || de_archivo { self.poses[a].inverse() * self.poses[i] } else { self.claves[a].arkit.inverse() * c.arkit });
                let Some(gris) = n.gris.or_else(|| Gris::abre(&c.foto, c.kf)) else { bien = false; break };
                if c.foto.is_empty() { fotos.push((i, gris.jpeg())) }
                self.odo.pon_de_fuera(&n.f, &gris, c.arkit, a.map(|a| self.claves[a].arkit), desde, c.salto);
            }
            let m = if bien { self.odo.ajusta_de_fuera(hasta, self.entero) } else { self.poses.clone() };
            let mut par = parejas(&self.claves, &m, 8);
            par.extend(parejas(&self.claves, &self.poses, 8));
            par.sort_unstable();
            par.dedup();
            let (x, y) = (juzga(&self.claves, &self.poses, &par), juzga(&self.claves, &m, &par));
            juicio = (1e3 * x, 1e3 * y);
            // Las de ahora se han colocado mirando justo esto; las nuevas, también las fotos. Por debajo de un 10 % no se distingue cuál es mejor.
            (y < 1.1 * x).then_some(m)
        } else { afina(&self.claves, &self.poses, &self.a) };
        let nuevas = nuevas.map(|m| arrima(m, &self.poses, self.a.mueve));
        let mejora = nuevas.is_some();
        self.va.store(600, Ordering::Relaxed);
        let poses = nuevas.unwrap_or(self.poses);
        let ahora = |m: &Mapa| m.donde(&self.claves, &poses);
        let mut vol = TsdfVolume::new(self.params);
        vol.options = self.options;
        vol.depth_offset = self.desfase;
        // Lo movido, donde estaba y donde va.
        let banda = |m: &Mapa, z: &(Vec<f32>, Vec<u8>), p: Mat4| TsdfVolume::banda(self.params, &self.options, &m.como(z, p));
        let mut bloques: FxHashSet<IVec3> = self.mapas.par_iter().filter(|m| movido(m, &ahora(&m.0), self.a.mueve)).map(|(m, f, g)| {
            let z = m.abre();
            let mut b = banda(m, &z, *f);
            if separa(f, g) > 0.002 { b.extend(banda(m, &z, *g)) }
            b.extend(banda(m, &z, ahora(m)));
            b
        }).reduce(FxHashSet::default, |mut a, b| { if a.len() < b.len() { return b.into_iter().chain(a).collect() } a.extend(b); a });
        bloques.extend(&self.quedan);
        let mut quedan: Vec<IVec3> = vec![];
        if bloques.len() > self.tanda {
            // Todos a la vez serían dos volúmenes en memoria. Por zonas, para que cada tanda abra pocos mapas.
            let mut v: Vec<IVec3> = bloques.into_iter().collect();
            v.sort_unstable_by_key(|b| { let g: IVec3 = *b >> 4; (g.x, g.z, g.y, b.x, b.y, b.z) });
            quedan = v.split_off(self.tanda);
            bloques = v.into_iter().collect();
        }
        if !bloques.is_empty() {
            let g = grupos(&bloques);
            // Con lo que ve cada uno por delante, además de su superficie: si no, vuelve lo que ya se había borrado.
            let lado = 4.0 * vol.block_size_m();
            let centros: Vec<Vec3> = g.iter().map(|g| (g.as_vec3() + 0.5) * lado).collect();
            vol.solo = bloques.clone();
            for (i, (m, ..)) in self.mapas.iter().enumerate() {
                self.va.store((600 + 400 * i / self.mapas.len()) as u32, Ordering::Relaxed);
                let p = ahora(m);
                let inv = p.inverse();
                if !centros.iter().any(|c| m.alcanza(inv.transform_point3(*c), lado * 0.87 + self.params.truncation)) { continue }
                m.funde(&mut vol, p, &self.options.confidence_weight);
            }
        }
        Hecho { juicio, fotos, quedan, ligero: self.ligero, odo: self.odo, poses, mejora, bloques, vol, segundos: t0.elapsed().as_secs_f64() }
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
    mapas: Vec<Puesto>,
    ultimo_mapa: f64,
    /// Lo último, abierto; los `asentados` primeros ya están también en `mapas`.
    crudos: std::collections::VecDeque<(f64, Crudo)>,
    asentados: usize,
    /// Mundo de ARKit → el corregido.
    pub correccion: Mat4,
    /// Lo mismo, del de ARKit sin saltos; y del de ARKit a ese.
    interna: Mat4,
    /// La que salió del último ajuste.
    base: Mat4,
    /// `suelto` al encargar el que está en marcha.
    suelto_antes: (f32, f32),
    cose: Mat4,
    salto: (f32, f32),
    antes: Option<(f64, Mat4)>,
    quieto: f64,
    /// Lo que ha podido fallar ARKit desde la última clave, y desde que se casó con algo (m, rad).
    duda: (f32, f32),
    suelto: (f32, f32),
    pide: bool,
    /// Hay claves movidas a mano que rehacer.
    arregla: bool,
    quedan: Vec<IVec3>,
    vacios: Vec<IVec3>,
    /// Terminando: todos los hilos.
    acaba: bool,
    /// Claves hasta la última colocada contra algo antiguo; y si el fotograma de ahora lo está.
    ancla: usize,
    anclado: bool,
    /// Recién cargado de un archivo.
    retoma: bool,
    /// Por cuánto se multiplica la profundidad que llega.
    pub factor: f32,
    /// La última deducida, aplicada o no.
    pub vista: f32,
    /// Con la primera clave llegó una foto: desde entonces solo son clave las tomas que traen una. Sin fotos se corrige solo con la forma, peor.
    fotos: bool,
    va: Arc<AtomicU32>,
    /// Bloques que ya estaban en el volumen al empezar: no hay con qué rehacerlos.
    ajenos: FxHashSet<IVec3>,
    fondo: Option<(std::thread::JoinHandle<Hecho>, usize, usize, f64)>,
    /// Al medir: hasta cuándo tarda lo que está en marcha.
    llega: Option<f64>,
    /// Lo que está en marcha solo rehace.
    ligero: bool,
    grupo: Arc<rayon::ThreadPool>,
    ajustadas: usize,
    /// Claves que ya han pasado por un ajuste.
    fijas: usize,
    descansa: f64,
    descansa_arreglos: f64,
    pub informe: Informe,
    parte: [f64; 6],
    veces: u32,
    /// Segundos de cada trabajo aparte.
    pub tardado: Vec<f64>,
    /// De cada ajuste: cuándo, desacuerdo antes y después (mm), y si se aplicó.
    pub juicios: Vec<(f64, f32, f32, bool)>,
}

impl Cierre {
    pub fn nuevo(a: Ajustes) -> Self {
        Self {
            odo: Some(Odometria::nueva(None, Escaneo::ajustes())), nuevas: vec![],
            a, claves: vec![], poses: vec![], mapas: vec![], ultimo_mapa: f64::MIN, crudos: Default::default(), asentados: 0, correccion: Mat4::IDENTITY, interna: Mat4::IDENTITY, base: Mat4::IDENTITY, suelto_antes: (0.0, 0.0), cose: Mat4::IDENTITY, salto: (0.0, 0.0), antes: None, quieto: 0.0, duda: (0.0, 0.0), suelto: (0.0, 0.0), pide: false, arregla: false, quedan: vec![], vacios: vec![], acaba: false, ancla: 0, anclado: false, retoma: false, factor: 1.0, vista: 1.0, fotos: false, va: Default::default(), ajenos: Default::default(),
            fondo: None, llega: None, ligero: false, grupo: Arc::new(rayon::ThreadPoolBuilder::new().num_threads(a.hilos).build().unwrap()), ajustadas: 0, fijas: 0, descansa: 0.0, descansa_arreglos: 0.0, informe: Informe::default(), parte: [0.0; 6], veces: 0, tardado: vec![], juicios: vec![],
        }
    }

    pub fn bytes(&self) -> usize {
        self.mapas.iter().map(|m| m.0.bytes()).sum::<usize>() + self.claves.iter().map(|c| c.z.len() * 2 + c.nube.len() * 24 + c.foto.len()).sum::<usize>()
    }
    pub fn reloj(&self) -> String { format!("{:.1?}", self.parte.map(|x| 1e3 * x / self.veces.max(1) as f64)) }
    pub fn trabaja(&self) -> bool { self.fondo.is_some() }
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
                    self.cose = monta(rigida(&(self.cose * m0 * m.inverse())));
                    e = (0.05, 0.02);
                    self.salto = e;
                }
                for q in [&mut self.duda, &mut self.suelto] { *q = (q.0 + e.0, q.1 + e.1) }
                t >= self.quieto && d / dt < 1.0 && g / dt < 1.5
            }
            // Un parón: no se sabe qué ha pasado.
            _ => {
                self.quieto = t + 0.3;
                if self.antes.is_some() { self.salto = (self.salto.0.max(0.02), self.salto.1.max(0.01)) }
                for q in [&mut self.duda, &mut self.suelto] { *q = (q.0 + 0.02, q.1 + 0.01) }
                false
            }
        };
        self.antes = Some((t, m));
        firme
    }

    /// Coloca el fotograma, lo funde en `vol` y pone en marcha las correcciones. `f` lleva la pose de ARKit; devuelve la corregida.
    pub fn fotograma(&mut self, vol: &mut TsdfVolume, f: &DepthFrame, gris: Option<Foto>, t: f64) -> Mat4 {
        self.fotograma_con(vol, f, gris, t, true)
    }

    /// `funde` falso: ya lo hará quien llama, con otra profundidad.
    pub(crate) fn fotograma_con(&mut self, vol: &mut TsdfVolume, f: &DepthFrame, gris: Option<Foto>, t: f64, funde: bool) -> Mat4 {
        let z: Vec<f32>;
        let f = if self.factor == 1.0 { f } else {
            z = f.depth.iter().map(|z| z * self.factor).collect();
            &DepthFrame { depth: &z, ..*f }
        };
        if self.claves.is_empty() && self.mapas.is_empty() {
            self.ajenos = vol.coords.iter().copied().collect();
            self.fotos = gris.is_some();
        }
        let reloj = std::time::Instant::now();
        let mut va = 0.0;
        let mut anota = |s: &mut Self, i: usize| { let x = reloj.elapsed().as_secs_f64(); s.parte[i] += x - va; va = x };
        self.veces += 1;
        self.recoge(vol, t);
        anota(self, 0);
        let firme = self.mide_paso(f, t);
        self.informe = Informe { fundido: false, vuelta: false, casa: 0.0, ..self.informe };
        self.correccion = self.interna * self.cose;
        if !firme { return self.correccion * f.cam_to_world }
        // Desde aquí, con la trayectoria sin saltos.
        let f = &DepthFrame { cam_to_world: self.cose * f.cam_to_world, ..*f };
        let mut hoy = Clave::nueva(f, t);
        hoy.cose = self.cose;
        if self.retoma && !self.claves.is_empty() {
            // Escaneo cargado: la corrección que había donde se está ahora.
            self.retoma = false;
            let i = (0..self.claves.len()).min_by(|a, b| separa(&self.claves[*a].arkit, &f.cam_to_world).total_cmp(&separa(&self.claves[*b].arkit, &f.cam_to_world))).unwrap();
            self.interna = self.poses[i] * self.claves[i].arkit.inverse();
            self.base = self.interna;
        }
        anota(self, 1);
        let mut pose = self.interna * f.cam_to_world;
        if hoy.nube.len() >= 80 && !self.claves.is_empty() {
            let (p, vuelta) = self.situa(&hoy, pose);
            if vuelta && separa(&p, &(self.base * f.cam_to_world)) > 0.01 { self.pide = true }
            if vuelta && separa(&p, &pose) > 0.01 { self.reparte(&(p * f.cam_to_world.inverse())) }
            self.anclado = vuelta;
            pose = p;
            self.informe.vuelta = vuelta;
        }
        self.interna = pose * f.cam_to_world.inverse();
        self.correccion = self.interna * self.cose;
        anota(self, 2);
        self.guarda(f, gris, t, hoy, pose);
        anota(self, 3);
        // Solo lo que las tomas del último segundo confirman.
        let (w, h) = (f.width, f.height);
        let z: Vec<f32> = (0..h).flat_map(|y| f.depth[y * f.stride..][..w].iter().map(|z| if z.is_finite() { *z } else { 0.0 })).collect();
        let c: Vec<u8> = f.confidence.map_or(vec![2; w * h], |(c, p)| (0..h).flat_map(|y| c[y * p..][..w].iter().copied()).collect());
        let v = Vista { w, h, k: f.intrinsics, z };
        let otras: Vec<_> = self.crudos.iter().rev().step_by(2).take_while(|c| t - c.0 < 1.2).map(|c| (&c.1.v, c.1.m)).collect();
        let d = contrasta(&v, &c, &f.cam_to_world, &otras, true);
        anota(self, 4);
        if funde { _ = vol.integrate(&DepthFrame { depth: &v.z, stride: w, confidence: Some((&d, w)), min_confidence: f.min_confidence.max(1), cam_to_world: pose, ..*f }) }
        if t - self.ultimo_mapa >= self.a.mapa && !self.claves.is_empty() {
            self.ultimo_mapa = t;
            self.crudos.push_back((t, Crudo { t, m: f.cam_to_world, v, c, color: f.color.map_or(vec![], |c| miniatura(&c, w, h)), clave: self.claves.len() - 1, vale: 1.0, pose, otra: pose }));
            if self.crudos.len() > 2 * LADOS { self.asienta() }
        } else if let Some((_, c)) = self.crudos.back_mut() {
            c.vale += 1.0;
            let p = self.interna * c.m;
            if separa(&p, &c.pose) > separa(&c.otra, &c.pose) { c.otra = p }
        }
        anota(self, 5);
        self.informe.fundido = true;
        self.lanza(vol, t);
        pose
    }

    /// Acaba de reconocer una zona y ha dado un salto: lo de los últimos segundos está fundido al lado. Se le pasa el salto, creciendo según lo que ARKit haya podido fallar
    /// desde la última clave bien puesta, y se rehace enseguida, sin esperar al ajuste de todo.
    fn reparte(&mut self, nueva: &Mat4) {
        let i = self.ancla.max(self.fijas).min(self.claves.len());
        let total = self.claves[i..].iter().map(|c| c.paso.0).sum::<f32>() + self.duda.0;
        let (rb, pb) = rigida(nueva);
        let mut va = 0.0;
        for (c, p) in self.claves[i..].iter().zip(&mut self.poses[i..]) {
            va += c.paso.0;
            let (r, t) = rigida(p);
            let (rn, tn) = rigida(&(monta((rb, pb)) * c.arkit));
            let f = va / total.max(1e-6);
            *p = monta((r.slerp(rn, f), t.lerp(tn, f)));
            self.arregla = true;
        }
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
            let q = v.len().min(4);
            (0..q).map(|i| v[if q == v.len() { i } else { i * (v.len() - 1) / (q - 1) }]).map(|j| (&*self.claves[j], self.poses[j].inverse())).collect()
        };
        let fijas: Vec<usize> = ven[corte..].iter().copied().filter(|j| *j < self.fijas).collect();
        for (v, vuelta) in [(&ven[..corte], true), (&fijas, false)] {
            if v.is_empty() { continue }
            let refs = reparte(v);
            // Lo que ARKit ha podido fallar desde el último ajuste, no desde el fotograma anterior: si no, milímetro a milímetro se va adonde sea.
            let s = (self.suelto.0 + 0.004, self.suelto.1 + 0.002);
            let p = coloca(&hoy.nube, &(self.base * hoy.arkit), &pose, &refs, s);
            let (a, d) = (nota(&hoy.nube, &pose, &refs), nota(&hoy.nube, &p, &refs));
            // Que se vea bastante, que case y que no sea peor que como estaba.
            if d.0 >= 150 && d.1 > 0.5 && d.2 <= a.2 {
                self.informe.casa = d.1;
                return (p, vuelta);
            }
        }
        (pose, false)
    }

    fn guarda(&mut self, f: &DepthFrame, gris: Option<Foto>, t: f64, mut hoy: Clave, pose: Mat4) {
        // Con fotos, solo valen los fotogramas que la traen: sin ella no hay puntos.
        let nueva = (gris.is_some() || !self.fotos) && self.poses.last().is_none_or(|p| {
            let ((ra, pa), (rb, pb)) = (rigida(p), rigida(&pose));
            // Y aunque apenas se mueva, cada dos segundos.
            let pasa = (t - self.claves.last().map_or(t, |c| c.t)) as f32 / 2.0;
            pasa.min(0.95) + pa.distance(pb) / self.a.clave.0 + ra.angle_between(rb) / self.a.clave.1 > (self.poses.len() as f32 / 130.0).max(1.0)
        });
        if nueva && hoy.nube.len() >= 80 {
            hoy.paso = (self.duda.0.max(0.001), self.duda.1.max(0.0005));
            self.duda = (0.0, 0.0);
            hoy.salto = std::mem::take(&mut self.salto);
            if let Some(g) = gris {
                let (w, h) = (f.width, f.height);
                let z = (0..w * h).map(|i| {
                    let (x, y) = (i % w, i / w);
                    let z = f.depth[y * f.stride + x];
                    if z.is_finite() && z > 0.0 && f.confidence.is_none_or(|(c, p)| c[y * p + x] >= 2) { z } else { 0.0 }
                }).collect();
                let gris = Gris::de(g.gris, g.w, g.h, g.paso, g.k, 640);
                hoy.kf = gris.k;
                self.nuevas.push(Nueva { f: Fotograma { t, w, h, k: f.intrinsics, z, confianza: None, principal: None, ultra: None }, gris: Some(gris) });
            }
            self.claves.push(Arc::new(hoy));
            self.poses.push(pose);
            if self.anclado { self.ancla = self.claves.len() }
        }
    }

    /// Guarda el más antiguo de los pendientes que aún no lo está (el del centro), contrastado con los de antes y los de después.
    fn asienta(&mut self) {
        let i = self.asentados;
        let Some((_, c)) = self.crudos.get(i) else { return };
        let otras: Vec<_> = [-4i32, -2, -1, 1, 2, 4].iter().filter_map(|o| self.crudos.get(usize::try_from(i as i32 + o).ok()?)).filter(|o| (o.0 - self.crudos[i].0).abs() < 2.0).map(|o| (&o.1.v, o.1.m)).collect();
        let d = contrasta(&c.v, &c.c, &c.m, &otras, false);
        let f = DepthFrame { depth: &c.v.z, width: c.v.w, height: c.v.h, stride: c.v.w, confidence: None, min_confidence: 0, intrinsics: c.v.k, cam_to_world: c.m, color: None };
        // Los puntos a medio camino, aquí: comprimido ya no están los vecinos de los que se deduce.
        let z: Vec<f32> = c.v.z.iter().enumerate().map(|(i, z)| if *z > 0.0 && d[i] > 0 && (c.v.w > 320 || !flying(&f, i % c.v.w, i / c.v.w)) { *z } else { 0.0 }).collect();
        // En medio segundo ARKit no falla ni un milímetro; la corrección en directo, en cambio, puede dar un salto al reconocer algo.
        let mut m = Mapa { clave: c.clave, t: c.t, m: c.m, w: c.v.w, h: c.v.h, k: c.v.k, z: vec![], media: vec![], color: c.color.clone(), vale: c.vale, escala: 1.0, lejos: vec![] };
        m.guarda(&z, &d);
        self.mapas.push((Arc::new(m), c.pose, c.otra));
        self.asentados += 1;
        if self.asentados > LADOS {
            self.crudos.pop_front();
            self.asentados -= 1;
        }
    }

    fn lanza(&mut self, vol: &TsdfVolume, t: f64) {
        // Al volver, enseguida; si no, de vez en cuando. Y descansando tanto como se trabaja: es la batería de un teléfono.
        let toca = self.claves.len() >= self.ajustadas + if self.pide { 4 } else { 15 } && t >= self.descansa;
        // El ajuste, si toca, va primero: los arreglos solos no dejan la cosa mejor, y seguidos no le dejarían sitio.
        let ligero = self.arregla && t > 0.0 && !toca && (t >= self.descansa_arreglos || self.acaba);
        if !self.a.cierra || self.fondo.is_some() || !(toca || ligero || t <= 0.0) || self.claves.len() < 8 { return }
        self.arregla = false;
        if !ligero {
            self.pide = false;
            self.ajustadas = self.claves.len();
        }
        if self.mapas.len() > MAPAS {
            // Muy largo: uno de cada dos, y desde ahora a la mitad de ritmo. Se pierde densidad, no recorrido.
            let mut par = false;
            self.mapas.retain(|_| { par = !par; par });
            self.mapas.iter_mut().for_each(|m| if let Some(m) = Arc::get_mut(&mut m.0) { m.vale *= 2.0 });
            self.a.mapa *= 2.0;
        }
        let Some(odo) = self.odo.take() else { return };
        let e = Encargo { odo, ligero, quedan: std::mem::take(&mut self.quedan), nuevas: if ligero { vec![] } else { std::mem::take(&mut self.nuevas) }, claves: self.claves.clone(), poses: self.poses.clone(), mapas: self.mapas.clone(), params: vol.params, options: vol.options, desfase: vol.depth_offset, a: self.a, fotos: self.fotos, entero: t <= 0.0, va: self.va.clone(), tanda: if self.acaba { TANDA / 2 } else { TANDA } };
        self.va.store(0, Ordering::Relaxed);
        self.ligero = ligero;
        if !ligero { self.suelto_antes = self.suelto }
        // Al terminar no hay vista a la que quitar tiempo: todos los hilos.
        if self.acaba {
            self.fondo = Some((std::thread::spawn(move || e.hace()), self.claves.len(), self.mapas.len(), t));
            return;
        }
        let g = self.grupo.clone();
        self.fondo = Some((std::thread::spawn(move || g.install(|| e.hace())), self.claves.len(), self.mapas.len(), t));
    }

    /// Si lo de segundo plano ha acabado, lo aplica.
    fn recoge(&mut self, vol: &mut TsdfVolume, t: f64) {
        let Some((h, _, _, t0)) = &self.fondo else { return };
        if self.a.lento > 0.0 && self.llega.is_none() {
            // Al medir: el resultado llega cuando habría llegado.
            while !h.is_finished() { std::thread::sleep(std::time::Duration::from_millis(1)) }
            // Con una fórmula ajustada a lo que tarda sin nada más en marcha: así no depende de la carga de la máquina.
            self.llega = Some(t0 + self.a.lento * if self.ligero { 0.6 } else { 0.2 + 0.008 * self.claves.len() as f64 });
        }
        if !h.is_finished() || self.llega.is_some_and(|x| t < x) { return }
        self.llega = None;
        let (h, nc, nm, _) = self.fondo.take().unwrap();
        let Ok(mut r) = h.join() else { return };
        self.odo = Some(r.odo);
        for (i, j) in r.fotos.drain(..) { Arc::make_mut(&mut self.claves[i]).foto = Arc::new(j) }
        self.quedan = std::mem::take(&mut r.quedan);
        self.arregla |= !self.quedan.is_empty();
        if t < f64::MAX && r.ligero { self.descansa_arreglos = t + 1.5 }
        if t < f64::MAX && !r.ligero { self.descansa = t + if self.a.lento > 0.0 { self.a.lento * (0.2 + 0.008 * self.claves.len() as f64) } else { r.segundos } }
        self.tardado.push(r.segundos);
        if !r.ligero { self.juicios.push((self.claves[nc - 1].t - self.claves[0].t, r.juicio.0, r.juicio.1, r.mejora)) }
        if !r.ligero { self.fijas = nc }
        if r.mejora { self.informe.cierres += 1 }
        if !r.bloques.is_empty() {
            while self.asentados < self.crudos.len() { self.asienta() }
            self.ultimo_mapa = f64::MIN;
        }
        if !r.ligero {
            let lleva = r.poses[nc - 1] * self.poses[nc - 1].inverse();
            for p in &mut self.poses[nc..] { *p = lleva * *p }
            self.poses[..nc].copy_from_slice(&r.poses);
            self.interna = lleva * self.interna;
        }
        if !r.ligero { self.base = r.poses[nc - 1] * self.claves[nc - 1].arkit.inverse() }
        if r.mejora { self.suelto = (self.suelto.0 - self.suelto_antes.0, self.suelto.1 - self.suelto_antes.1) }
        self.correccion = self.interna * self.cose;
        // Lo fundido mientras tanto en esos bloques.
        let ahora = |m: &Mapa| m.donde(&self.claves, &self.poses);
        if !r.bloques.is_empty() {
            let lado = 4.0 * vol.block_size_m();
            let centros: Vec<Vec3> = grupos(&r.bloques).iter().map(|g| (g.as_vec3() + 0.5) * lado).collect();
            for (m, ..) in &self.mapas[nm..] {
                let p = ahora(m);
                let inv = p.inverse();
                if !centros.iter().any(|c| m.alcanza(inv.transform_point3(*c), lado * 0.87 + vol.params.truncation)) { continue }
                m.funde(&mut r.vol, p, &vol.options.confidence_weight);
            }
            // Los que quedaron vacíos la vez anterior: su memoria, unos cien MB en un escaneo largo.
            let antes = vol.changes;
            self.vacios.retain(|c| !vol.quita_vacio(c, antes));
            vol.changes += 1;
            for b in r.bloques.iter().filter(|b| !self.ajenos.contains(b)) { if vol.cambia(*b, &mut r.vol) { self.vacios.push(*b) } }
            self.informe.rehechos += r.bloques.len() as u32;
            for m in &mut self.mapas[..nm] {
                let p = m.0.donde(&self.claves[..nc], &r.poses);
                if movido(m, &p, self.a.mueve) { (m.1, m.2) = (p, p) }
            }
        }
    }

    /// Por cuánto hay que multiplicar el modelo para que mida lo que dice ARKit, que saca el metro del acelerómetro: el LiDAR del iPhone mide de más, hasta un 3–5 % según la
    /// escena. De lo que avanza la cámara en ratos cortos, a los que la deriva apenas llega. 1 si no hay bastante movimiento o no está claro.
    pub fn escala(&self) -> f32 {
        self.escala_clara().0
    }

    /// Y si las dos mitades del recorrido la ven por separado (`escala_de`).
    pub fn escala_clara(&self) -> (f32, bool) {
        if !self.fotos { return (1.0, false) }
        escala_de(&self.claves.iter().zip(&self.poses).map(|(c, p)| Paso { t: c.t, arkit: rigida(&c.arkit).1, modelo: rigida(p).1, salto: c.salto.0 > 0.0 }).collect::<Vec<_>>())
    }

    /// Una pose de ARKit de la hora `t` (la de una foto, por ejemplo), con la corrección de ahora de las dos claves entre las que cae.
    pub fn corregida(&self, m: Mat4, t: f64) -> Mat4 {
        let n = self.claves.len();
        if n == 0 || t > self.claves[n - 1].t && self.antes.is_some_and(|a| t >= a.0 - 0.1) { return self.correccion * m }
        let j = self.claves.partition_point(|c| c.t <= t).min(n - 1);
        let i = j.saturating_sub(1);
        let (a, b) = (&self.claves[i], &self.claves[j]);
        // Con un salto de ARKit en medio, solo una de las dos habla de su mismo mapa: la que la deja cerca.
        if a.cose != b.cose {
            let [x, y] = [i, j].map(|q| self.poses[q] * self.claves[q].arkit.inverse() * self.claves[q].cose * m);
            return monta(rigida(if separa(&x, &self.poses[i]) < separa(&y, &self.poses[j]) { &x } else { &y }));
        }
        entre(&self.claves, &self.poses, i, t, &(a.cose * m))
    }

    /// Todo desde cero con las poses de ahora, o con las de ARKit.
    pub fn funde_todo(&self, como: &TsdfVolume, arkit: bool) -> TsdfVolume {
        let mut v = TsdfVolume::new(como.params);
        v.options = como.options;
        for (m, ..) in &self.mapas { m.funde(&mut v, if arkit { m.m } else { m.donde(&self.claves, &self.poses) }, &como.options.confidence_weight) }
        v
    }

    /// Al terminar: espera a lo pendiente y hace una última corrección con todo. Falso si se cancela: el volumen queda como estaba, y vale.
    pub fn termina(&mut self, vol: &mut TsdfVolume, sigue: &dyn Fn(f32) -> bool) -> bool {
        while self.asentados < self.crudos.len() { self.asienta() }
        if !self.a.cierra { return true }
        self.acaba = true;
        self.vacios.retain(|c| !vol.quita_vacio(c, u64::MAX));
        let mut parte = 0;
        loop {
            // Primero lo pendiente; luego, todo; y las tandas que hagan falta.
            if parte == 1 { self.lanza(vol, 0.0) } else if parte > 1 { self.lanza(vol, 1e-9) }
            while let Some(f) = &self.fondo && !f.0.is_finished() {
                let va = self.va.load(Ordering::Relaxed) as f32 / 1000.0;
                if !sigue(match parte { 0 => 0.2 * va, 1 => 0.2 + 0.6 * va, _ => 0.8 + 0.2 * va }) { self.acaba = false; return false }
                std::thread::sleep(std::time::Duration::from_millis(20));
            }
            self.llega = None;
            self.recoge(vol, f64::MAX);
            parte += 1;
            if parte > 1 && self.quedan.is_empty() { break }
        }
        self.acaba = false;
        // Si se sigue con este mismo, es como cargarlo: ARKit habrá vuelto a su mapa con unos centímetros de error.
        (self.retoma, self.salto, self.suelto) = (true, (0.05, 0.02), (0.05, 0.02));
        sigue(1.0)
    }

    /// Pasa todo al metro de ARKit: el volumen (basta con el lado del vóxel), las poses, lo guardado y lo que llegue después. Tras `termina`. Devuelve el factor de la profundidad.
    pub fn escala_todo(&mut self, vol: &mut TsdfVolume) -> f32 {
        let (e, clara) = self.escala_clara();
        self.vista = self.factor * e;
        // Menos de dos puntos no se distingue del ruido. No está demostrado que corregir menos empeore: la prueba contra el láser era circular (ver precision.md).
        let e = if (e - 1.0).abs() < 0.02 || !clara { 1.0 } else { (self.factor * e).clamp(0.95, 1.05) / self.factor };
        if e == 1.0 || self.fondo.is_some() { return self.factor }
        self.odo = Some(Odometria::nueva(None, Escaneo::ajustes()));
        self.nuevas.clear();
        self.factor *= e;
        vol.params.voxel_size *= e;
        vol.params.truncation *= e;
        vol.changes += 1;
        let hecho = vol.changes;
        vol.stamps.iter_mut().for_each(|s| *s = hecho);
        let lleva = |m: &mut Mat4| for q in 0..3 { m.w_axis[q] *= e };
        self.poses.iter_mut().for_each(lleva);
        for m in &mut self.mapas {
            let x = Arc::make_mut(&mut m.0);
            x.escala *= e;
            x.lejos.iter_mut().for_each(|l| *l *= e);
            lleva(&mut m.1);
            lleva(&mut m.2);
        }
        for c in &mut self.claves {
            let c = Arc::make_mut(c);
            c.z.iter_mut().for_each(|z| *z = (*z as f32 * e).round() as u16);
            c.mide_nube();
            if self.fotos { self.nuevas.push(Nueva::de(c)) }
        }
        // El ajuste se rehace entero si se sigue escaneando.
        self.crudos.clear();
        (self.asentados, self.ultimo_mapa) = (0, f64::MIN);
        if let (Some(c), Some(p)) = (self.claves.last(), self.poses.last()) { self.base = *p * c.arkit.inverse() }
        self.interna = self.base;
        self.correccion = self.interna * self.cose;
        self.factor
    }

    /// Lo necesario para seguir otro día: claves, fotos en gris y mapas. El volumen se guarda aparte.
    pub fn escribe(&mut self, ruta: &Path) -> io::Result<()> {
        while self.asentados < self.crudos.len() { self.asienta() }
        if self.fondo.is_some() { return Err(io::Error::other("sigue corrigiendo: llamar antes a termina")) }
        let tmp = ruta.with_extension("tmp");
        let mut o = Escribe(io::BufWriter::new(std::fs::File::create(&tmp)?));
        o.0.write_all(MAGIA)?;
        o.n(self.fotos as usize)?;
        o.f(&[self.factor])?;
        o.n(self.claves.len())?;
        for (i, c) in self.claves.iter().enumerate() {
            o.0.write_all(&c.t.to_le_bytes())?;
            for m in [&c.arkit, &c.cose, &self.poses[i]] { o.f(&m.to_cols_array())? }
            o.f(&[c.salto.0, c.salto.1, c.paso.0, c.paso.1, c.k.fx, c.k.fy, c.k.cx, c.k.cy])?;
            o.n(c.w)?;
            o.n(c.h)?;
            o.b(&miniz_oxide::deflate::compress_to_vec(&c.z.iter().flat_map(|z| z.to_le_bytes()).collect::<Vec<_>>(), 2))?;
            o.b(&c.foto)?;
            o.f(&[c.kf.fx, c.kf.fy, c.kf.cx, c.kf.cy])?;
        }
        o.n(self.mapas.len())?;
        for (m, p, q) in &self.mapas {
            o.n(m.clave)?;
            o.0.write_all(&m.t.to_le_bytes())?;
            for m in [&m.m, p, q] { o.f(&m.to_cols_array())? }
            o.f(&[m.k.fx, m.k.fy, m.k.cx, m.k.cy, m.vale, m.escala])?;
            o.n(m.w)?;
            o.n(m.h)?;
            for b in [&m.z, &m.media, &m.color] { o.b(b)? }
            o.f(&m.lejos)?;
        }
        o.0.flush()?;
        drop(o);
        std::fs::rename(tmp, ruta)
    }

    /// Lo guardado con `escribe`. `None` si el archivo no vale.
    pub fn lee(ruta: &Path, a: Ajustes) -> Option<Self> {
        let b = std::fs::read(ruta).ok()?;
        let mut l = Lee(b.strip_prefix(MAGIA)?);
        let mut s = Self::nuevo(a);
        s.fotos = l.n()? == 1;
        s.factor = l.f(1)?[0];
        let lado = |n: usize| (32..=2048).contains(&n).then_some(n);
        for _ in 0..l.n()? {
            let t = f64::from_le_bytes(l.b(8)?.try_into().ok()?);
            let (arkit, cose, pose) = (l.m()?, l.m()?, l.m()?);
            let x = l.f(8)?;
            let k = Intrinsics { fx: x[4], fy: x[5], cx: x[6], cy: x[7] };
            // A la mitad: puede bajar de 32.
            let (w, h) = (lado(2 * l.n()?)? / 2, lado(2 * l.n()?)? / 2);
            let z = miniz_oxide::inflate::decompress_to_vec_with_limit(l.trozo()?, 2 * w * h).ok().filter(|z| z.len() == 2 * w * h)?;
            let mut c = Clave { t, arkit, cose, salto: (x[0], x[1]), paso: (x[2], x[3]), k, w, h, z: z.chunks_exact(2).map(|z| u16::from_le_bytes([z[0], z[1]])).collect(), nube: vec![], centro: Vec3::ZERO, foto: Default::default(), kf: k };
            c.mide_nube();
            c.foto = Arc::new(l.trozo()?.to_vec());
            let x = l.f(4)?;
            c.kf = Intrinsics { fx: x[0], fy: x[1], cx: x[2], cy: x[3] };
            if s.fotos {
                if c.foto.is_empty() { return None }
                s.nuevas.push(Nueva::de(&c));
            }
            s.claves.push(Arc::new(c));
            s.poses.push(pose);
        }
        for _ in 0..l.n()? {
            let clave = l.n().filter(|c| *c < s.claves.len())?;
            let t = f64::from_le_bytes(l.b(8)?.try_into().ok()?);
            let (m, p, q) = (l.m()?, l.m()?, l.m()?);
            let x = l.f(6)?;
            let (w, h) = (lado(l.n()?)?, lado(l.n()?)?);
            let (z, media, color) = (l.trozo()?.to_vec(), l.trozo()?.to_vec(), l.trozo()?.to_vec());
            let lejos = l.f(CELDAS * CELDAS)?;
            s.mapas.push((Arc::new(Mapa { t, clave, m, w, h, k: Intrinsics { fx: x[0], fy: x[1], cx: x[2], cy: x[3] }, z, media, color, vale: x[4], escala: x[5], lejos }), p, q));
        }
        // ARKit vuelve a su mapa con unos centímetros de error, y ha pasado tiempo.
        (s.retoma, s.salto, s.suelto) = (true, (0.05, 0.02), (0.05, 0.02));
        (s.ajustadas, s.fijas) = (s.claves.len(), s.claves.len());
        (!s.claves.is_empty()).then_some(s)
    }
}

const MAGIA: &[u8] = b"ESCCIERRE2\n";

struct Escribe<W: Write>(W);
impl<W: Write> Escribe<W> {
    fn n(&mut self, n: usize) -> io::Result<()> { self.0.write_all(&(n as u32).to_le_bytes()) }
    fn f(&mut self, f: &[f32]) -> io::Result<()> { f.iter().try_for_each(|x| self.0.write_all(&x.to_le_bytes())) }
    fn b(&mut self, b: &[u8]) -> io::Result<()> { self.n(b.len())?; self.0.write_all(b) }
}

struct Lee<'a>(&'a [u8]);
impl<'a> Lee<'a> {
    fn b(&mut self, n: usize) -> Option<&'a [u8]> {
        let (a, b) = self.0.split_at_checked(n)?;
        self.0 = b;
        Some(a)
    }
    fn n(&mut self) -> Option<usize> { Some(u32::from_le_bytes(self.b(4)?.try_into().ok()?) as usize) }
    fn f(&mut self, n: usize) -> Option<Vec<f32>> {
        let v: Vec<f32> = self.b(4 * n)?.chunks_exact(4).map(|b| f32::from_le_bytes([b[0], b[1], b[2], b[3]])).collect();
        v.iter().all(|x| x.is_finite()).then_some(v)
    }
    fn m(&mut self) -> Option<Mat4> { Some(Mat4::from_cols_slice(&self.f(16)?)) }
    fn trozo(&mut self) -> Option<&'a [u8]> { let n = self.n()?; self.b(n) }
}

#[cfg(test)]
mod pruebas {
    use super::*;

    /// Vueltas de 1 m de radio, una clave cada 15 cm. El modelo mide de más lo que diga `largo` en cada punto del recorrido (0–1).
    fn recorrido(n: usize, largo: impl Fn(f32) -> f32) -> (f32, bool) {
        let mut modelo = Vec3::ZERO;
        let sitio = |i: usize| { let a = i as f32 * 0.15; Vec3::new(a.cos(), 0.05 * (3.0 * a).sin(), a.sin()) };
        escala_de(&(0..n).map(|i| {
            if i > 0 { modelo += (sitio(i) - sitio(i - 1)) * largo(i as f32 / n as f32) }
            Paso { t: i as f64 * 0.5, arkit: sitio(i), modelo, salto: false }
        }).collect::<Vec<_>>())
    }

    #[test]
    fn la_escala_vale_si_las_dos_mitades_la_ven() {
        let (e, clara) = recorrido(120, |_| 1.03);
        assert!((e - 1.0 / 1.03).abs() < 0.002 && clara, "{e}");
        let (e, clara) = recorrido(120, |_| 0.97);
        assert!((e - 1.0 / 0.97).abs() < 0.002 && clara, "{e}");
    }

    #[test]
    fn la_escala_no_vale_si_las_mitades_no_estan_de_acuerdo() {
        // Entre todas pasa del 2 %, pero la segunda mitad no lo ve.
        let (e, clara) = recorrido(120, |f| if f < 0.6 { 1.035 } else { 1.0 });
        assert!(e < 0.98 && !clara, "{e}");
        // Y cada una hacia un lado.
        assert!(!recorrido(120, |f| if f < 0.5 { 1.03 } else { 0.97 }).1);
        // Un LiDAR que mide bien.
        let (e, clara) = recorrido(120, |_| 1.0);
        assert!((e - 1.0).abs() < 1e-3 && !clara, "{e}");
    }

    #[test]
    fn en_un_recorrido_corto_no_se_sabe_la_escala() {
        assert_eq!(recorrido(15, |_| 1.03), (1.0, false));
        // Se deduce algo, pero no hay bastante en cada mitad para contrastarlo.
        let (e, clara) = recorrido(24, |_| 1.03);
        assert!((e - 1.0 / 1.03).abs() < 0.002 && !clara, "{e}");
        assert_eq!(recorrido(0, |_| 1.0), (1.0, false));
    }
}
