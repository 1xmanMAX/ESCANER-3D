//! Relieve desde las fotos: vuelve a medir la profundidad comparando las fotos entre sí, con la malla del LiDAR como guía, y funde de nuevo.
//!
//! `acabado` mueve la superficie que ya hay; esto recupera la que falta (tubos, patas, cantos), que el LiDAR confunde con el fondo.
//! Cada píxel lleva un plano (profundidad y normal). Los planos buenos se contagian a los píxeles de al lado y se prueban variaciones al
//! azar (idea de PatchMatch estéreo, Bleyer 2011, y de su reparto en tablero, Galliani 2015). Solo vale lo que varias fotos miden igual
//! cada una por su cuenta; en lo demás queda la malla de partida, con poco peso.

use crate::acabado::{Nivel, Vista};
use crate::camera::Intrinsics;
use crate::mesh::Mesh;
use crate::surface_nets::extract_mesh;
use crate::tsdf::{DepthFrame, FusionOptions, TsdfParams, TsdfVolume};
use glam::{Mat3, Vec2, Vec3};
use rayon::prelude::*;

#[derive(Clone, Copy, Debug)]
pub struct Parametros {
    pub voxel: f32,
    /// Lado mayor de las fotos al buscar.
    pub lado: usize,
    pub vueltas: usize,
    /// Fotos con las que se compara cada una, y cuántas de las mejores cuentan (las demás pueden estar tapadas).
    pub vecinas: usize,
    pub mejores: usize,
    /// Cuánto puede salir algo por delante y por detrás de lo que se ve alrededor en la malla (m).
    pub delante: f32,
    pub detras: f32,
    /// Coste de apartarse de la malla: solo decide donde las fotos no dicen nada.
    pub guia: f32,
    /// Coste máximo (1 − correlación) para creer una medida.
    pub coste_max: f32,
    /// Fotos vecinas que deben medir lo mismo, y con qué margen relativo.
    pub acuerdo: usize,
    pub margen: f32,
    /// Lo mismo para las guías.
    pub acuerdo_guia: usize,
    pub margen_guia: f32,
    /// Más lejos no se busca (m).
    pub max: f32,
    /// Peso de la guía frente a una medida de las fotos: donde varias guías coinciden, y donde está sola.
    pub peso_guia: f32,
    pub peso_suelta: f32,
    /// Peso mínimo para que haya superficie.
    pub peso_min: f32,
    /// Fundir por separado las caras opuestas de una pared fina (FusionOptions::split_sides).
    pub lados: bool,
}

impl Default for Parametros {
    fn default() -> Self {
        Self { voxel: 0.003, lado: 504, vueltas: 3, vecinas: 6, mejores: 3, delante: 0.04, detras: 0.03, guia: 0.04, coste_max: 0.45, acuerdo: 3, margen: 0.004, acuerdo_guia: 2, margen_guia: 0.006, max: 1.5, peso_guia: 0.3, peso_suelta: 0.06, peso_min: 0.3, lados: false }
    }
}

impl Parametros {
    fn para_guia(&self) -> Self {
        Self { acuerdo: self.acuerdo_guia, margen: self.margen_guia, ..*self }
    }
}

#[derive(Clone, Copy, Debug, Default)]
pub struct Informe {
    /// Parte de los píxeles buscados que las fotos han podido medir.
    pub medidos: f32,
}

/// Plano de un píxel: profundidad z, normal hacia la cámara y coste.
#[derive(Clone, Copy)]
pub struct Plano {
    pub z: f32,
    pub n: Vec3,
    pub c: f32,
}

const NADA: Plano = Plano { z: 0.0, n: Vec3::NEG_Z, c: f32::MAX };
/// Radio y paso del parche (píxeles).
const RADIO: i32 = 5;
const PASO: i32 = 2;
const N: usize = ((RADIO + 1) * (RADIO + 1)) as usize;

struct Azar(u32);
impl Azar {
    fn uno(&mut self) -> f32 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 17;
        self.0 ^= self.0 << 5;
        (self.0 >> 8) as f32 / (1 << 24) as f32
    }
    fn dos(&mut self) -> f32 {
        2.0 * self.uno() - 1.0
    }
}

/// Cámara vecina respecto a la de referencia.
struct Rel {
    v: usize,
    r: Mat3,
    t: Vec3,
}

/// Parche de referencia: muestras con peso por parecido (lo del otro lado de un canto no cuenta), sin media.
struct Parche {
    d: [Vec2; N],
    w: [f32; N],
    g: [f32; N],
    var: f32,
}

#[inline]
fn rayo(k: &Intrinsics, q: Vec2) -> Vec3 {
    Vec3::new((q.x - k.cx) / k.fx, (q.y - k.cy) / k.fy, 1.0)
}

fn parche(v: &Nivel, x: i32, y: i32) -> Parche {
    let g = |x: i32, y: i32| v.gris[y.clamp(0, v.h as i32 - 1) as usize * v.w + x.clamp(0, v.w as i32 - 1) as usize] as f32;
    let centro = g(x, y);
    let mut p = Parche { d: [Vec2::ZERO; N], w: [0.0; N], g: [0.0; N], var: 0.0 };
    let (mut i, mut sw, mut sg) = (0, 0.0, 0.0);
    for dy in (-RADIO..=RADIO).step_by(PASO as usize) {
        for dx in (-RADIO..=RADIO).step_by(PASO as usize) {
            let a = g(x + dx, y + dy);
            let w = (-((a - centro) / 30.0).powi(2) - (dx * dx + dy * dy) as f32 / 50.0).exp();
            (p.d[i], p.w[i], p.g[i]) = (Vec2::new(dx as f32, dy as f32), w, a);
            sw += w;
            sg += w * a;
            i += 1;
        }
    }
    let m = sg / sw;
    for i in 0..N {
        p.w[i] /= sw;
        p.g[i] -= m;
        p.var += p.w[i] * p.g[i] * p.g[i];
    }
    p
}

struct Busca<'a> {
    todas: &'a [Nivel],
    yo: &'a Nivel,
    rel: &'a [Rel],
    par: &'a Parametros,
}

impl Busca<'_> {
    /// 1 − correlación media con las mejores vecinas, más la guía.
    fn coste(&self, p: &Parche, q: Vec2, z: f32, n: Vec3, guia: f32) -> f32 {
        let r0 = rayo(&self.yo.k, q);
        let rho = z * n.dot(r0);
        if rho > -0.1 * z * r0.length() {
            return f32::MAX; // demasiado de canto
        }
        let punto = |d: Vec2| {
            let r = rayo(&self.yo.k, q + d);
            let c = n.dot(r);
            (c < -1e-3).then(|| r * (rho / c))
        };
        let l = RADIO as f32;
        let (Some(a), Some(b), Some(c)) = (Some(r0 * z), punto(Vec2::new(l, 0.0)), punto(Vec2::new(0.0, l))) else { return f32::MAX };
        let mut costes = [1.0f32; 12];
        let mut hay = 0;
        for r in self.rel {
            let v = &self.todas[r.v];
            let pr = |x: Vec3| {
                let c = r.r * x + r.t;
                (c.z > 0.05).then(|| Vec2::new(v.k.fx * c.x / c.z + v.k.cx, v.k.fy * c.y / c.z + v.k.cy))
            };
            let (Some(qa), Some(qb), Some(qc)) = (pr(a), pr(b), pr(c)) else { continue };
            let (ex, ey) = ((qb - qa) / l, (qc - qa) / l);
            let area = ex.perp_dot(ey);
            if !(0.15..6.0).contains(&area) {
                continue;
            }
            let (mut s, mut s2, mut sx) = (0.0, 0.0, 0.0);
            let mut fuera = false;
            for i in 0..N {
                let Some(g) = v.lee(qa + ex * p.d[i].x + ey * p.d[i].y) else {
                    fuera = true;
                    break;
                };
                let w = p.w[i] * g;
                s += w;
                s2 += w * g;
                sx += w * p.g[i];
            }
            if fuera {
                continue;
            }
            let var = (s2 - s * s).max(0.0);
            let (ea, eb) = (self.yo.ruido.powi(2), v.ruido.powi(2));
            costes[hay] = (1.0 - sx / ((p.var + ea) * (var + eb)).sqrt()).clamp(0.0, 1.0);
            hay += 1;
        }
        let k = self.par.mejores;
        if hay < 2 {
            return f32::MAX;
        }
        costes[..hay].sort_unstable_by(f32::total_cmp);
        let foto = costes[..k].iter().sum::<f32>() / k as f32;
        foto + if guia > 0.0 { self.par.guia * ((z - guia).abs() / 0.01).min(1.0) } else { self.par.guia }
    }
}

/// Mínimo y máximo de la guía alrededor de cada píxel.
fn alrededor(z: &[f32], w: usize, h: usize, r: usize) -> Vec<(f32, f32)> {
    let une = |a: (f32, f32), b: (f32, f32)| (a.0.min(b.0), a.1.max(b.1));
    let base: Vec<(f32, f32)> = z.iter().map(|z| if z.is_finite() { (*z, *z) } else { (f32::MAX, 0.0) }).collect();
    let filas: Vec<_> = (0..w * h).into_par_iter().map(|i| {
        let (x, y) = (i % w, i / w);
        base[y * w + x.saturating_sub(r)..y * w + (x + r + 1).min(w)].iter().fold((f32::MAX, 0.0), |a, b| une(a, *b))
    }).collect();
    (0..w * h).into_par_iter().map(|i| {
        let (x, y) = (i % w, i / w);
        (y.saturating_sub(r)..(y + r + 1).min(h)).fold((f32::MAX, 0.0), |a, y| une(a, filas[y * w + x]))
    }).collect()
}

/// Fotos con paralaje útil que miran a lo mismo, repartidas alrededor.
fn elige(todas: &[Nivel], i: usize, cuantas: usize, max: f32) -> Vec<Rel> {
    let a = &todas[i];
    // Puntos de la malla que ve esta foto.
    let rt = a.r.transpose();
    let pts: Vec<Vec3> = (0..a.z.len()).step_by(97).filter(|j| a.z[*j] < max).map(|j| {
        let q = Vec2::new((j % a.zw) as f32 + 0.5, (j / a.zw) as f32 + 0.5) * crate::acabado::ZDIV as f32;
        rt * (rayo(&a.k, q) * a.z[j] - a.t)
    }).collect();
    if pts.is_empty() {
        return vec![];
    }
    let mut cand: Vec<(f32, usize, Vec3)> = todas.iter().enumerate().filter(|(j, _)| *j != i).filter_map(|(j, b)| {
        let (mut nota, mut dir) = (0.0, Vec3::ZERO);
        for p in &pts {
            let Some((q, z)) = b.proyecta(*p) else { continue };
            if q.x < 8.0 || q.y < 8.0 || q.x > b.w as f32 - 8.0 || q.y > b.h as f32 - 8.0 {
                continue;
            }
            let (da, db) = ((a.ojo - *p).normalize(), (b.ojo - *p).normalize());
            let g = da.dot(db).clamp(-1.0, 1.0).acos().to_degrees();
            let ang = if g < 12.0 { (g / 12.0).powi(2) } else { (-((g - 12.0) / 16.0).powi(2)).exp() };
            nota += ang * (z / (a.ojo - *p).length()).min(1.0);
            dir += db;
        }
        (nota > 0.05 * pts.len() as f32).then(|| (nota / pts.len() as f32, j, dir.normalize()))
    }).collect();
    let mut out: Vec<(usize, Vec3)> = vec![];
    while out.len() < cuantas && !cand.is_empty() {
        let nota = |c: &(f32, usize, Vec3)| {
            let sep = out.iter().map(|o| o.1.dot(c.2).clamp(-1.0, 1.0).acos().to_degrees()).fold(90.0, f32::min);
            c.0 * (sep / 8.0).min(1.0)
        };
        let k = (0..cand.len()).max_by(|x, y| nota(&cand[*x]).total_cmp(&nota(&cand[*y]))).unwrap();
        if nota(&cand[k]) < 0.03 {
            break;
        }
        let c = cand.swap_remove(k);
        out.push((c.1, c.2));
    }
    out.into_iter().map(|(v, _)| {
        let r = todas[v].r * rt;
        Rel { v, r, t: todas[v].t - r * a.t }
    }).collect()
}

/// Planos de una foto. Vacío si no tiene con quién compararse. `fijos`: los que ya se dan por buenos (coste 0) no se buscan, pero
/// contagian a los de al lado.
fn mide(todas: &[Nivel], i: usize, rel: &[Rel], z: &[f32], fijos: &[Plano], par: &Parametros) -> Vec<Plano> {
    let v = &todas[i];
    let (w, h) = (v.w, v.h);
    if rel.len() < 2 || par.mejores > rel.len() {
        return vec![];
    }
    let cerca = alrededor(z, w, h, 20 * w / 504);
    let guia = |x: usize, y: usize| { let z = z[y * w + x]; if z.is_finite() { z } else { 0.0 } };
    let b = Busca { todas, yo: v, rel, par };
    let rango = |x: usize, y: usize| {
        let (lo, hi) = cerca[y * w + x];
        (lo < par.max).then(|| ((lo - par.delante).max(0.1), hi.min(par.max + 0.3) + par.detras))
    };
    let dentro = |x: usize, y: usize| x >= RADIO as usize && y >= RADIO as usize && x + (RADIO as usize) < w && y + (RADIO as usize) < h;
    let q = |x: usize, y: usize| Vec2::new(x as f32 + 0.5, y as f32 + 0.5);
    let semilla = |x: usize, y: usize, k: usize| Azar(((i * 7919 + y * w + x) as u32).wrapping_mul(2654435761).wrapping_add(k as u32 * 40503 + 1) | 1);
    let normal = |x: usize, y: usize| {
        let p = |x: usize, y: usize| rayo(&v.k, q(x, y)) * guia(x, y);
        let n = (p(x + 3, y) - p(x - 3, y)).cross(p(x, y + 3) - p(x, y - 3)).normalize_or_zero();
        let r = rayo(&v.k, q(x, y)).normalize();
        let n = if n.dot(r) > 0.0 { -n } else { n };
        if n.dot(r) < -0.25 && guia(x, y) > 0.0 { n } else { -r }
    };
    let gira = |n: Vec3, az: &mut Azar, cuanto: f32| (n + Vec3::new(az.dos(), az.dos(), az.dos()) * cuanto).normalize_or(Vec3::NEG_Z);
    let mut est = fijos.to_vec();
    let toca = |x: usize, y: usize| dentro(x, y) && fijos[y * w + x].c == f32::MAX;
    est.par_chunks_mut(w).enumerate().for_each(|(y, fila)| {
        for (x, e) in fila.iter_mut().enumerate() {
            if !toca(x, y) {
                continue;
            }
            let Some((lo, hi)) = rango(x, y) else { continue };
            let mut az = semilla(x, y, 0);
            let p = parche(v, x as i32, y as i32);
            let (g, n) = (guia(x, y), normal(x, y));
            for k in 0..4 {
                let (z, n) = match k {
                    0 if g > 0.0 => (g, n),
                    1 if g > 0.0 => (g + az.dos() * 0.01, gira(n, &mut az, 0.4)),
                    // Uniforme en 1/z: pasos iguales en píxeles.
                    _ => { let u = az.uno(); (1.0 / ((1.0 - u) / lo + u / hi), gira(-rayo(&v.k, q(x, y)).normalize(), &mut az, 0.6)) }
                };
                let c = b.coste(&p, q(x, y), z, n, g);
                if c < e.c {
                    *e = Plano { z, n, c };
                }
            }
        }
    });
    const LADOS: [(i32, i32); 8] = [(1, 0), (-1, 0), (0, 1), (0, -1), (5, 0), (-5, 0), (0, 5), (0, -5)];
    for vuelta in 0..par.vueltas {
        for color in 0..2 {
            let viejo = est.clone();
            est.par_chunks_mut(w).enumerate().for_each(|(y, fila)| {
                for x in (((y + color) & 1)..w).step_by(2) {
                    if !toca(x, y) {
                        continue;
                    }
                    let Some((lo, hi)) = rango(x, y) else { continue };
                    let e = &mut fila[x];
                    let (p, g, r) = (parche(v, x as i32, y as i32), guia(x, y), rayo(&v.k, q(x, y)));
                    for (dx, dy) in LADOS {
                        let (a, c) = (x as i32 + dx, y as i32 + dy);
                        if a < 0 || c < 0 || a >= w as i32 || c >= h as i32 {
                            continue;
                        }
                        let o = viejo[c as usize * w + a as usize];
                        if o.c > 1.0 {
                            continue;
                        }
                        // Su plano, visto desde este píxel.
                        let z = o.z * o.n.dot(rayo(&v.k, q(a as usize, c as usize))) / o.n.dot(r);
                        if !(lo..hi).contains(&z) || ((z - e.z).abs() < 1e-5 && o.n.dot(e.n) > 0.99999) {
                            continue;
                        }
                        let c = b.coste(&p, q(x, y), z, o.n, g);
                        if c < e.c {
                            *e = Plano { z, n: o.n, c };
                        }
                    }
                    if e.c == f32::MAX {
                        continue;
                    }
                    let mut az = semilla(x, y, 1 + vuelta * 2 + color);
                    let s = 0.5f32.powi(vuelta as i32);
                    for k in 0..3 {
                        let z = if k == 1 { e.z } else { (e.z + az.dos() * 0.012 * s).clamp(lo, hi) };
                        let n = if k == 0 { e.n } else { gira(e.n, &mut az, 0.5 * s) };
                        let c = b.coste(&p, q(x, y), z, n, g);
                        if c < e.c {
                            *e = Plano { z, n, c };
                        }
                    }
                }
            });
        }
    }
    est
}

/// Profundidad que al menos `acuerdo` vecinas miden igual (0 = no se sabe), promediada con ellas.
fn contrasta(todas: &[Nivel], est: &[Vec<Plano>], i: usize, rel: &[Rel], par: &Parametros) -> Vec<f32> {
    let v = &todas[i];
    let mut out: Vec<f32> = est[i].par_iter().enumerate().map(|(j, e)| {
        if e.c > par.coste_max {
            return 0.0;
        }
        let q = Vec2::new((j % v.w) as f32 + 0.5, (j / v.w) as f32 + 0.5);
        let x = rayo(&v.k, q) * e.z;
        let (mut n, mut s) = (0, e.z);
        for r in rel {
            let (o, c) = (&todas[r.v], r.r * x + r.t);
            if c.z < 0.05 || est[r.v].is_empty() {
                continue;
            }
            let p = Vec2::new(o.k.fx * c.x / c.z + o.k.cx, o.k.fy * c.y / c.z + o.k.cy);
            if p.x < 0.0 || p.y < 0.0 || p.x >= o.w as f32 || p.y >= o.h as f32 {
                continue;
            }
            let (px, py) = (p.x as usize, p.y as usize);
            let f = est[r.v][py * o.w + px];
            // Se compara con su plano en el punto exacto, no con el centro del píxel.
            let ray = rayo(&o.k, p);
            let z = f.z * f.n.dot(rayo(&o.k, Vec2::new(px as f32 + 0.5, py as f32 + 0.5))) / f.n.dot(ray).min(-1e-3);
            if f.c > par.coste_max || (z - c.z).abs() > par.margen * c.z || (r.r * e.n).dot(f.n) < 0.6 {
                continue;
            }
            n += 1;
            s += (r.r.transpose() * (ray * z - r.t)).z;
        }
        if n >= par.acuerdo { s / (n + 1) as f32 } else { 0.0 }
    }).collect();
    limpia(&mut out, v.w, 40);
    out
}

/// Quita islas de menos de `min` píxeles seguidos en profundidad.
fn limpia(z: &mut [f32], w: usize, min: usize) {
    let mut visto = vec![false; z.len()];
    let mut isla = vec![];
    for i in 0..z.len() {
        if visto[i] || z[i] == 0.0 {
            continue;
        }
        isla.clear();
        isla.push(i);
        visto[i] = true;
        let mut k = 0;
        while k < isla.len() {
            let j = isla[k];
            k += 1;
            let x = j % w;
            for o in [(x > 0).then(|| j - 1), (x + 1 < w).then_some(j + 1), j.checked_sub(w), (j + w < z.len()).then_some(j + w)].into_iter().flatten() {
                if !visto[o] && z[o] > 0.0 && (z[o] - z[j]).abs() < 0.01 * z[j] {
                    visto[o] = true;
                    isla.push(o);
                }
            }
        }
        if isla.len() < min {
            isla.iter().for_each(|j| z[*j] = 0.0);
        }
    }
}

/// Lo medido en una foto.
pub struct Medida {
    /// Profundidad de cada píxel (0 = nada) y de dónde sale: 2 = la miden varias fotos, 1 = varias guías coinciden, 0 = solo la guía.
    pub z: Vec<f32>,
    pub conf: Vec<u8>,
}

/// Las fotos a la escala de la búsqueda, con la malla vista desde cada una.
pub fn vistas(malla: &Mesh, fotos: &[Vista], par: &Parametros) -> Vec<Nivel> {
    fotos.par_iter().map(|f| Nivel::nuevo(f, malla, par.lado)).collect()
}

/// Profundidad ya calculada de una foto (la de la IA), con su mismo encuadre. 0 = nada.
pub struct Guia {
    pub w: usize,
    pub h: usize,
    pub z: Vec<f32>,
}

/// Guía a la resolución de la foto: la de la IA donde la hay; en lo demás, la malla.
fn guia_de(v: &Nivel, g: Option<&Guia>) -> Vec<f32> {
    let mut z = v.guia().2;
    if let Some(g) = g {
        for (i, z) in z.iter_mut().enumerate() {
            let (x, y) = ((i % v.w) * g.w / v.w, (i / v.w) * g.h / v.h);
            let n = g.z[y * g.w + x];
            if n > 0.0 {
                *z = n;
            }
        }
    }
    z
}

/// Planos de un mapa de profundidad, para contrastarlo como si fuera una medida.
fn planos_de(v: &Nivel, z: &[f32]) -> Vec<Plano> {
    let p = |x: usize, y: usize| rayo(&v.k, Vec2::new(x as f32 + 0.5, y as f32 + 0.5)) * z[y * v.w + x];
    (0..v.w * v.h).into_par_iter().map(|i| {
        let (x, y) = (i % v.w, i / v.w);
        if !z[i].is_finite() || z[i] <= 0.0 {
            return NADA;
        }
        let r = rayo(&v.k, Vec2::new(x as f32 + 0.5, y as f32 + 0.5)).normalize();
        let (x0, x1, y0, y1) = (x.saturating_sub(2), (x + 2).min(v.w - 1), y.saturating_sub(2), (y + 2).min(v.h - 1));
        let n = (p(x1, y) - p(x0, y)).cross(p(x, y1) - p(x, y0));
        let n = if n.is_finite() { n.normalize_or(-r) } else { -r };
        let n = if n.dot(r) > 0.0 { -n } else { n };
        Plano { z: z[i], n: if n.dot(r) < -0.15 { n } else { -r }, c: 0.0 }
    }).collect()
}

/// Fotos preparadas para buscar y contrastar.
pub struct Mesa {
    pub v: Vec<Nivel>,
    guia: Vec<Vec<f32>>,
    rel: Vec<Vec<Rel>>,
    /// La guía viene de la IA. La malla no se da por buena aunque coincida consigo misma desde todas las fotos.
    ia: bool,
}

impl Mesa {
    pub fn nueva(malla: &Mesh, fotos: &[Vista], guias: &[Option<Guia>], par: &Parametros) -> Self {
        let v = vistas(malla, fotos, par);
        let rel = (0..v.len()).into_par_iter().map(|i| elige(&v, i, par.vecinas, par.max)).collect();
        let guia = v.par_iter().enumerate().map(|(i, v)| guia_de(v, guias.get(i).and_then(|g| g.as_ref()))).collect();
        Self { v, guia, rel, ia: guias.iter().any(Option::is_some) }
    }

    /// Profundidad de cada píxel buscada en las demás fotos. `sigue(avance)` puede cancelar.
    pub fn busca(&self, par: &Parametros, sigue: &(dyn Fn(f32) -> bool + Sync)) -> Option<Vec<Vec<Plano>>> {
        let base: Vec<Vec<Plano>> = self.v.iter().zip(&self.guia).map(|(v, g)| planos_de(v, g)).collect();
        let mut est = Vec::with_capacity(self.v.len());
        for i in 0..self.v.len() {
            est.push(if par.vueltas == 0 {
                vec![]
            } else {
                // Donde las guías coinciden no hay nada que buscar.
                let bien = contrasta(&self.v, &base, i, &self.rel[i], &par.para_guia());
                let fijos: Vec<Plano> = (0..bien.len()).map(|k| if self.ia && bien[k] > 0.0 { Plano { z: bien[k], ..base[i][k] } } else { NADA }).collect();
                mide(&self.v, i, &self.rel[i], &self.guia[i], &fijos, par)
            });
            if !sigue((i + 1) as f32 / self.v.len() as f32) {
                return None;
            }
        }
        Some(est)
    }

    /// Lo que coincide entre fotos, y si no, entre guías. También, qué parte de los píxeles buscados miden las fotos.
    pub fn contrasta(&self, est: &[Vec<Plano>], par: &Parametros) -> (Vec<Medida>, f32) {
        let (v, rel, guia) = (&self.v, &self.rel, &self.guia);
        let base: Vec<Vec<Plano>> = v.iter().zip(guia).map(|(v, g)| planos_de(v, g)).collect();
        let (mut si, mut todos) = (0, 0);
        let out = (0..v.len()).map(|i| {
            let foto = if est[i].is_empty() { vec![] } else { contrasta(v, est, i, &rel[i], par) };
            let g = contrasta(v, &base, i, &rel[i], &par.para_guia());
            todos += est[i].iter().filter(|e| e.c < f32::MAX).count();
            let mut m = Medida { z: vec![0.0; g.len()], conf: vec![0; g.len()] };
            for k in 0..g.len() {
                (m.z[k], m.conf[k]) = match foto.get(k) {
                    Some(f) if *f > 0.0 => { si += 1; (*f, 2) }
                    _ if g[k] > 0.0 => (g[k], 1),
                    _ if guia[i][k].is_finite() => (guia[i][k], 0),
                    _ => (0.0, 0),
                };
            }
            m
        }).collect();
        (out, si as f32 / todos.max(1) as f32)
    }
}

/// Malla nueva: lo que miden las fotos y, con menos peso, la guía.
pub fn funde(malla: &Mesh, fotos: &[Vista], guias: &[Option<Guia>], par: &Parametros, sigue: &(dyn Fn(f32) -> bool + Sync)) -> Option<(Mesh, Informe)> {
    let mesa = Mesa::nueva(malla, fotos, guias, par);
    let est = mesa.busca(par, &|a| sigue(0.85 * a))?;
    let (z, medidos) = mesa.contrasta(&est, par);
    Some((funde_con(malla, fotos, &mesa.v, &z, par, sigue)?, Informe { medidos }))
}

/// Segunda mitad de `funde`, con las profundidades ya medidas.
pub fn funde_con(malla: &Mesh, fotos: &[Vista], v: &[Nivel], z: &[Medida], par: &Parametros, sigue: &(dyn Fn(f32) -> bool + Sync)) -> Option<Mesh> {
    let mut vol = TsdfVolume::new(TsdfParams { voxel_size: par.voxel, truncation: (4.0 * par.voxel).max(0.015), min_depth: 0.1, max_depth: 4.0, ..Default::default() });
    vol.options = FusionOptions { confidence_weight: [par.peso_suelta, par.peso_guia, 1.0], split_sides: par.lados, ..FusionOptions::object() };
    for (n, (v, z)) in v.iter().zip(z).enumerate() {
        vol.integrate(&DepthFrame { depth: &z.z, width: v.w, height: v.h, stride: v.w, confidence: Some((&z.conf, v.w)), min_confidence: 0, intrinsics: v.k, cam_to_world: fotos[n].cam_a_mundo, color: None });
        if !sigue(0.85 + 0.12 * (n + 1) as f32 / fotos.len() as f32) {
            return None;
        }
    }
    let m = extract_mesh(&vol, par.peso_min);
    let (mut m, _) = crate::edit::remove_loose_parts(&m, 0.0, 150);
    m.taubin_smooth(3, 0.5, -0.53);
    pinta(&mut m, malla);
    Some(m)
}

/// Color del vértice más cercano de la malla de partida (la textura de fotos lo mejora después).
fn pinta(m: &mut Mesh, de: &Mesh) {
    if de.colors.len() != de.positions.len() {
        return;
    }
    const L: f32 = 0.01;
    let celda = |p: Vec3| (p / L).floor().as_ivec3();
    let mut g: rustc_hash::FxHashMap<glam::IVec3, Vec<u32>> = Default::default();
    for (i, p) in de.positions.iter().enumerate() {
        g.entry(celda(Vec3::from(*p))).or_default().push(i as u32);
    }
    m.colors = m.positions.par_iter().map(|p| {
        let p = Vec3::from(*p);
        let c = celda(p);
        let mut mejor = (f32::MAX, [180u8; 3]);
        for k in 0..27 {
            for i in g.get(&(c + glam::IVec3::new(k % 3 - 1, k / 3 % 3 - 1, k / 9 - 1))).into_iter().flatten() {
                let d = Vec3::from(de.positions[*i as usize]).distance_squared(p);
                if d < mejor.0 {
                    mejor = (d, de.colors[*i as usize]);
                }
            }
        }
        mejor.1
    }).collect();
}

// ───────────────────────────── API C (core/include/relieve.h) ─────────────────────────────

/// Fotos como mucho: son unos 10 MB cada una.
const MAX_FOTOS: usize = 60;
/// Entrada y salida de la red.
const RED: (usize, usize, usize, usize) = (256, 192, 1008, 756);

pub type EscRelieveRed = Option<unsafe extern "C" fn(*const std::ffi::c_char, *const f32, *mut f32, *mut std::ffi::c_void) -> u8>;

#[repr(C)]
pub struct EscRelieveInforme {
    pub fotos: u32,
    pub con_red: u32,
    pub medidos: f32,
}

/// Lo que ve la foto en la malla, como si fuera el LiDAR del momento; la red lo completa y se vuelve a su escala.
fn con_red(v: &Nivel, red: &mut dyn FnMut(&[f32], &mut [f32]) -> bool) -> Option<Guia> {
    use crate::depth_prep::*;
    let (w, h, nw, nh) = RED;
    let g = v.guia().2;
    let malla: Vec<f32> = (0..w * h).map(|i| {
        let z = g[(i / w * v.h / h) * v.w + i % w * v.w / w];
        if z.is_finite() { z } else { 0.0 }
    }).collect();
    let mut lleno = malla.clone();
    let (lo, hi) = fill_and_range(&mut lleno, w, h, None, 0)?;
    let mut entra = vec![0f32; w * h];
    normalize(&lleno, lo, hi, &mut entra);
    let mut sale = vec![0f32; nw * nh];
    if !red(&entra, &mut sale) {
        return None;
    }
    sale.iter_mut().for_each(|z| *z = *z * (hi - lo) + lo);
    reject_unsupported(&mut sale, nw, nh, &malla, None, 0, w, h, 1);
    align_to_lidar(&mut sale, nw, nh, &malla, None, w, h, 0.0);
    Some(Guia { w: nw / 2, h: nh / 2, z: (0..nw * nh / 4).map(|i| sale[(i / (nw / 2) * 2) * nw + i % (nw / 2) * 2]).collect() })
}

/// # Safety
/// Punteros como dice `relieve.h`.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_relieve(
    dataset: *const std::ffi::c_char,
    malla: *const crate::ffi::EscMesh,
    voxel: f32,
    red: EscRelieveRed,
    progreso: crate::textura_ffi::EscTexturaProgreso,
    usuario: *mut std::ffi::c_void,
    salida: *mut *mut crate::ffi::EscMesh,
    informe: *mut EscRelieveInforme,
) -> i32 {
    if dataset.is_null() || salida.is_null() {
        return -1;
    }
    unsafe { *salida = std::ptr::null_mut() };
    let Ok(dir) = unsafe { std::ffi::CStr::from_ptr(dataset) }.to_str() else { return -1 };
    let dir = std::path::Path::new(dir);
    let Some(m) = (unsafe { crate::planos::leer(malla) }) else { return -1 };
    let u = usuario as usize;
    let sigue = move |a: f32| progreso.is_none_or(|f| unsafe { f(a, u as *mut std::ffi::c_void) } != 0);
    let (Ok(mut fotos), Ok(quienes)) = (crate::acabado::lee_vistas(dir), crate::colmap::read_photos(dir)) else { return -1 };
    let mut nombres: Vec<String> = quienes.into_iter().map(|p| p.name).collect();
    if fotos.len() > MAX_FOTOS {
        // Repartidas a lo largo del recorrido.
        let n = fotos.len();
        let deja: Vec<bool> = (0..n).map(|i| i * MAX_FOTOS / n != (i + 1) * MAX_FOTOS / n).collect();
        let (mut a, mut b) = (deja.iter(), deja.iter());
        fotos.retain(|_| *a.next().unwrap());
        nombres.retain(|_| *b.next().unwrap());
    }
    if fotos.len() < 4 {
        return -1;
    }
    let mut par = Parametros { voxel: if voxel > 0.0 { voxel } else { 0.003 }, ..Default::default() };
    let mut guias = vec![];
    if let Some(f) = red {
        let v = vistas(&m, &fotos, &par);
        for (i, v) in v.iter().enumerate() {
            let Ok(ruta) = std::ffi::CString::new(dir.join("images").join(&nombres[i]).to_string_lossy().as_bytes()) else { return -1 };
            guias.push(con_red(v, &mut |e, s| unsafe { f(ruta.as_ptr(), e.as_ptr(), s.as_mut_ptr(), u as *mut std::ffi::c_void) } != 0));
            if !sigue(0.4 * (i + 1) as f32 / fotos.len() as f32) {
                return 1;
            }
        }
    }
    let con = guias.iter().flatten().count();
    if con * 2 < fotos.len() {
        // Sin una guía mejor que la malla hay que buscar más.
        guias.clear();
        (par.vueltas, par.delante) = (5, 0.10);
    }
    let desde = if red.is_some() { 0.4 } else { 0.0 };
    let Some((r, i)) = funde(&m, &fotos, &guias, &par, &|a| sigue(desde + (1.0 - desde) * a)) else { return 1 };
    if r.indices.is_empty() {
        return -1;
    }
    if let Some(o) = unsafe { informe.as_mut() } {
        *o = EscRelieveInforme { fotos: fotos.len() as u32, con_red: con as u32, medidos: i.medidos };
    }
    unsafe { *salida = crate::planos::entregar(&r) };
    0
}
