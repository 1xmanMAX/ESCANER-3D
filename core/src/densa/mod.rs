//! Fotogrametría densa a la resolución de las fotos: mide la profundidad de cada píxel comparando las fotos entre sí, de poca a mucha resolución,
//! y la contrasta con lo que miden las vecinas. No necesita LiDAR, solo las poses; una malla puede guiarla.
//!
//! Ideas de los artículos de PatchMatch estéreo (Bleyer 2011), Gipuma (Galliani 2015) y ACMH/ACMM (Xu y Tao 2019); código propio.

pub mod gpu;
pub mod lisas;
#[cfg(test)]
mod pruebas;

use crate::acabado::Vista;
use crate::camera::Intrinsics;
use bytemuck::{Pod, Zeroable};
use glam::{Mat3, Mat4, Vec2, Vec3};
use gpu::{Gpu, Par};
use rayon::prelude::*;
use std::path::Path;

#[derive(Clone, Debug)]
pub struct Ajustes {
    /// Lado mayor de las fotos en la última escala.
    pub lado: usize,
    /// Y en la primera, como mínimo.
    pub menor: usize,
    pub vecinas: usize,
    pub mejores: usize,
    /// Vueltas en la primera escala y en cada una de las siguientes.
    pub vueltas: (u32, u32),
    /// Rondas con consistencia geométrica en la primera escala.
    pub geometricas: usize,
    pub peso_geo: f32,
    pub peso_previo: f32,
    /// Cuánto atan los planos propuestos para lo liso (0 = no se proponen).
    pub peso_liso: f32,
    /// Entre qué distancias se busca (m).
    pub cerca: f32,
    pub lejos: f32,
    /// Coste máximo para creer un plano.
    pub coste_max: f32,
    /// Vecinas que deben medir lo mismo; error relativo de profundidad y desvío de ida y vuelta (píxeles).
    pub acuerdo: usize,
    pub margen: f32,
    pub desvio: f32,
    /// Solo interesa lo de dentro (m, en el mundo): fuera se queda en la primera escala.
    pub caja: Option<(Vec3, Vec3)>,
}

impl Default for Ajustes {
    fn default() -> Self {
        Self { lado: 2016, menor: 480, vecinas: 6, mejores: 3, vueltas: (6, 3), geometricas: 2, peso_geo: 0.15, peso_previo: 0.05, peso_liso: 0.3, cerca: 0.15, lejos: 6.0, coste_max: 0.5, acuerdo: 2, margen: 0.005, desvio: 1.5, caja: None }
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

/// Profundidad de una foto. `z` = 0 donde no se sabe.
#[derive(Clone, Default)]
pub struct Mapa {
    pub w: usize,
    pub h: usize,
    pub z: Vec<f32>,
    pub n: Vec<Vec3>,
    pub c: Vec<f32>,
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

/// Fotos con las que comparar cada una: las que miran a lo mismo con un ángulo útil, repartidas alrededor. `z`: lo que se sabe ya.
fn vecinas(cams: &[Camara], e: &Escala, z: Option<&[Mapa]>, a: &Ajustes) -> Vec<Vec<usize>> {
    // Sin profundidades: el punto que más cerca queda de todos los ejes, y distancias alrededor.
    let (mut h, mut b) = (Mat3::ZERO, Vec3::ZERO);
    for c in cams {
        let d = c.r.row(2);
        let m = Mat3::IDENTITY - Mat3::from_cols(d * d.x, d * d.y, d * d.z);
        h += m;
        b += m * c.ojo;
    }
    let centro = if h.determinant() > 1e-3 * (cams.len() as f32).powi(3) { Some(h.inverse() * b) } else { None };
    (0..cams.len()).into_par_iter().map(|i| {
        let c = &cams[i];
        let rt = c.r.transpose();
        let mut pts = vec![];
        for q in 0..225 {
            let q = Vec2::new((q % 15) as f32 + 0.5, (q / 15) as f32 + 0.5) / 15.0 * Vec2::new(e.w as f32, e.h as f32);
            match z {
                Some(z) if !z.is_empty() => {
                    let m = &z[i];
                    let v = m.z[(q.y * m.h as f32 / e.h as f32) as usize * m.w + (q.x * m.w as f32 / e.w as f32) as usize];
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
fn a16(z: f32, a: &Ajustes) -> u16 {
    if z <= 0.0 { 0 } else { 1 + (((1.0 / z - 1.0 / a.lejos) / (1.0 / a.cerca - 1.0 / a.lejos)).clamp(0.0, 1.0) * 65534.0).round() as u16 }
}

/// Profundidad de cada foto de `cuales` (todas si está vacío; las demás solo se calculan a las escalas anteriores).
/// `sigue(avance)` puede cancelar.
pub fn profundidades(gpu: &Gpu, fotos: &[Vista], cuales: &[usize], a: &Ajustes, sigue: &dyn Fn(f32) -> bool) -> Option<(Vec<Mapa>, Vec<Vec<usize>>)> {
    let cams: Vec<Camara> = fotos.iter().map(|f| Camara::nueva(f.cam_a_mundo)).collect();
    let es = escalas(fotos, a.menor);
    let mut mapas: Vec<Mapa> = vec![];
    let mut vec = vecinas(&cams, &es[0], None, a);
    let coste = |e: &Escala| (e.w * e.h) as f32;
    let total: f32 = es.iter().enumerate().map(|(i, e)| coste(e) * if i == 0 { 1.0 + a.geometricas as f32 } else { 1.0 }).sum::<f32>() * fotos.len() as f32;
    let mut hecho = 0.0;
    let mut lisas: Vec<Vec<(f32, Vec3)>> = vec![];
    for (ne, e) in es.iter().enumerate() {
        for ronda in 0..if ne == 0 { 1 + a.geometricas } else { 1 } {
            if !mapas.is_empty() {
                vec = vecinas(&cams, e, Some(&mapas), a);
            }
            let z16: Vec<Vec<u16>> = mapas.par_iter().map(|m| m.z.iter().zip(&m.c).map(|(z, c)| if *c < 0.8 && *z > 0.0 { a16(*z, a) } else { 0 }).collect()).collect();
            let gris: Vec<&[u8]> = e.gris.iter().map(|g| &g[..]).collect();
            let capas = gpu.capas(e.w, e.h, &gris, mapas.first().map(|m| (m.w, m.h, &z16[..])));
            let ultima = ne + 1 == es.len();
            let mut nuevos = vec![Mapa::default(); fotos.len()];
            for i in 0..fotos.len() {
                hecho += coste(e);
                if (ultima && !cuales.is_empty() && !cuales.contains(&i)) || vec[i].len() < 2 {
                    nuevos[i] = Mapa { w: e.w, h: e.h, z: vec![0.0; e.w * e.h], n: vec![Vec3::NEG_Z; e.w * e.h], c: vec![9.0; e.w * e.h] };
                    continue;
                }
                let mut rel: Vec<Relativa> = vec[i].iter().map(|j| relativa(&cams, e, i, *j)).collect();
                rel.push(relativa(&cams, e, i, i));
                let k = e.k[i];
                let previo: Option<Vec<[f32; 4]>> = mapas.get(i).map(|m| {
                    let si = if ne > 0 { a.caja.map(|c| dentro(m, &fotos[i], c)) } else { None };
                    (0..m.z.len()).map(|p| match lisas.get(i).map(|l| l[p]) {
                        _ if si.as_ref().is_some_and(|s| !s[p]) => [0.0, 0.0, -1.0, -1.0],
                        Some((z, n)) if z > 0.0 => [n.x + 4.0, n.y, n.z, z],
                        _ => [m.n[p].x, m.n[p].y, m.n[p].z, m.z[p]],
                    }).collect()
                });
                let (pw, ph) = mapas.get(i).map_or((1, 1), |m| (m.w as u32, m.h as u32));
                // La misma escala otra vez: se sigue desde donde estaba, sin atarse a ello.
                let nueva = ronda == 0;
                let par = Par {
                    w: e.w as u32, h: e.h as u32, nv: vec[i].len() as u32, y0: 0, color: 0, vuelta: 0, modo: previo.is_some() as u32 * 3, semilla: (i + 97 * ronda + 991 * ne) as u32,
                    cerca: a.cerca, lejos: a.lejos, paso: if mapas.is_empty() { 0.05 } else if nueva { 0.01 } else { 0.015 }, ruido: e.ruido[i], k: [k.fx, k.fy, k.cx, k.cy],
                    pw, ph, peso_previo: if nueva { a.peso_previo } else { 0.0 }, peso_geo: a.peso_geo, mejores: a.mejores as u32, dw: pw, dh: ph, libre: 0.01, peso_liso: a.peso_liso, nada: [0.0; 3],
                };
                let (p, c) = gpu.mide(&capas, &rel, previo.as_deref(), par, if mapas.is_empty() { a.vueltas.0 } else { a.vueltas.1 });
                nuevos[i] = Mapa { w: e.w, h: e.h, z: p.iter().map(|p| p[3].max(0.0)).collect(), n: p.iter().map(|p| Vec3::new(p[0], p[1], p[2])).collect(), c };
                if !sigue(hecho / total) {
                    return None;
                }
            }
            mapas = nuevos;
            if a.peso_liso > 0.0 {
                lisas = (0..fotos.len()).into_par_iter().map(|i| {
                    let m = &mapas[i];
                    if m.c.iter().all(|c| *c > 1.0) { return vec![(0.0, Vec3::NEG_Z); m.z.len()] }
                    let z = contrasta(fotos, &mapas, &vec, i, a);
                    let mut l = lisas::propone(m.w, m.h, &e.gris[i], 255.0 * e.ruido[i], &e.k[i], &z);
                    l.iter_mut().zip(&z).for_each(|(l, z)| if *z > 0.0 { l.0 = 0.0 });
                    l
                }).collect();
            }
        }
    }
    // Lo liso que sigue en su plano se da por medido, a falta de que otras fotos digan lo mismo.
    for (m, l) in mapas.iter_mut().zip(&lisas) {
        for (p, l) in l.iter().enumerate() {
            if l.0 > 0.0 && (m.z[p] - l.0).abs() < 0.01 * l.0 {
                (m.z[p], m.n[p], m.c[p]) = (l.0, l.1, m.c[p].min(0.95 * a.coste_max));
            }
        }
    }
    Some((mapas, vec))
}

/// Píxeles que caen en la caja, y los de alrededor: el fondo pegado al contorno también hace falta.
fn dentro(m: &Mapa, f: &Vista, (lo, hi): (Vec3, Vec3)) -> Vec<bool> {
    let k = f.k.scaled(m.w as f32 / f.w as f32, m.h as f32 / f.h as f32);
    let si: Vec<bool> = m.z.par_iter().enumerate().map(|(p, z)| {
        let x = f.cam_a_mundo.transform_point3(rayo(&k, Vec2::new((p % m.w) as f32 + 0.5, (p / m.w) as f32 + 0.5)) * *z);
        *z > 0.0 && x.cmpge(lo).all() && x.cmple(hi).all()
    }).collect();
    let r = m.w / 80;
    let filas: Vec<bool> = (0..si.len()).into_par_iter().map(|p| { let (x, y) = (p % m.w, p / m.w); si[y * m.w + x.saturating_sub(r)..y * m.w + (x + r + 1).min(m.w)].contains(&true) }).collect();
    (0..si.len()).into_par_iter().map(|p| { let (x, y) = (p % m.w, p / m.w); (y.saturating_sub(r)..(y + r + 1).min(m.h)).any(|y| filas[y * m.w + x]) }).collect()
}

fn relativa(cams: &[Camara], e: &Escala, i: usize, j: usize) -> Relativa {
    let r = cams[j].r * cams[i].r.transpose();
    let t = cams[j].t - r * cams[i].t;
    let f = |n: usize| [r.row(n).x, r.row(n).y, r.row(n).z, t[n]];
    Relativa { f: [f(0), f(1), f(2)], k: [e.k[j].fx, e.k[j].fy, e.k[j].cx, e.k[j].cy], capa: j as u32, ruido: e.ruido[j], nada: [0; 2] }
}

/// Deja solo lo que miden igual al menos `acuerdo` vecinas, promediado con ellas.
pub fn contrasta(fotos: &[Vista], mapas: &[Mapa], vec: &[Vec<usize>], i: usize, a: &Ajustes) -> Vec<f32> {
    let m = &mapas[i];
    let esc = |j: usize| fotos[j].k.scaled(mapas[j].w as f32 / fotos[j].w as f32, mapas[j].h as f32 / fotos[j].h as f32);
    let k = esc(i);
    let ci = fotos[i].cam_a_mundo;
    let rel: Vec<(usize, Intrinsics, Mat4, Mat4)> = vec[i].iter().map(|j| { let r = fotos[*j].cam_a_mundo.inverse() * ci; (*j, esc(*j), r, r.inverse()) }).collect();
    (0..m.z.len()).into_par_iter().map(|p| {
        if m.c[p] > a.coste_max || m.z[p] <= 0.0 {
            return 0.0;
        }
        let q = Vec2::new((p % m.w) as f32 + 0.5, (p / m.w) as f32 + 0.5);
        let x = rayo(&k, q) * m.z[p];
        let (mut n, mut s) = (0, m.z[p]);
        for (j, kj, r, inv) in &rel {
            let (o, c) = (&mapas[*j], r.transform_point3(x));
            if c.z < 0.05 { continue }
            let u = pon(kj, c);
            if u.x < 0.0 || u.y < 0.0 || u.x >= o.w as f32 || u.y >= o.h as f32 { continue }
            let l = u.y as usize * o.w + u.x as usize;
            if o.c[l] > a.coste_max || o.z[l] <= 0.0 { continue }
            // Su plano, en el punto exacto.
            let ray = rayo(kj, u);
            let z = o.z[l] * o.n[l].dot(rayo(kj, Vec2::new(u.x.floor() + 0.5, u.y.floor() + 0.5))) / o.n[l].dot(ray).min(-1e-3);
            if (z - c.z).abs() > a.margen * c.z || r.transform_vector3(m.n[p]).dot(o.n[l]) < 0.6 { continue }
            let y = inv.transform_point3(ray * z);
            if (pon(&k, y) - q).length() > a.desvio { continue }
            n += 1;
            s += y.z;
        }
        if n >= a.acuerdo { s / (n + 1) as f32 } else { 0.0 }
    }).collect()
}

/// Malla con lo contrastado, sin nada más: donde las fotos no miden, queda hueco.
pub fn funde(fotos: &[Vista], mapas: &[Mapa], z: &[Vec<f32>], voxel: f32) -> crate::mesh::Mesh {
    use crate::tsdf::{DepthFrame, FusionOptions, TsdfParams, TsdfVolume};
    let mut vol = TsdfVolume::new(TsdfParams { voxel_size: voxel, truncation: (4.0 * voxel).max(0.006), min_depth: 0.1, max_depth: 6.0, ..Default::default() });
    vol.options = FusionOptions::object();
    for ((f, m), z) in fotos.iter().zip(mapas).zip(z) {
        vol.integrate(&DepthFrame { depth: z, width: m.w, height: m.h, stride: m.w, confidence: None, min_confidence: 0, intrinsics: f.k.scaled(m.w as f32 / f.w as f32, m.h as f32 / f.h as f32), cam_to_world: f.cam_a_mundo, color: None });
    }
    let m = crate::surface_nets::extract_mesh(&vol, 1.5);
    let (mut m, _) = crate::edit::remove_loose_parts(&m, 0.0, 200);
    m.taubin_smooth(2, 0.5, -0.53);
    m
}
