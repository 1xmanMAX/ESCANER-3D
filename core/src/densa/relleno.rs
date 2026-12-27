//! Lo que las fotos no miden lo pone la guía (la malla del LiDAR), entera y aunque la vea una sola foto: una pantalla negra o una pared lisa no pueden
//! desaparecer porque las fotos no digan nada de ellas. Solo se quita lo que las fotos contradicen: ven a través, o miden otra superficie delante.

use super::{Camara, Vista, pon, rayo, ve_malla};
use crate::camera::Intrinsics;
use crate::mesh::Mesh;
use crate::tsdf::{BLOCK, BLOCK_VOXELS, TsdfVolume, WEIGHT_SCALE};
use glam::{Vec2, Vec3};
use rayon::prelude::*;

/// Lo medido en una foto y lo que ve de la guía, a un cuarto de resolución. 0 = nada.
pub struct Testigo {
    pub w: usize,
    pub h: usize,
    pub k: Intrinsics,
    pub cam: Camara,
    pub medido: Vec<f32>,
    pub guia: Vec<f32>,
}

impl Testigo {
    /// `d`: profundidad contrastada, de `w`×`h`.
    pub fn nuevo(f: &Vista, k: &Intrinsics, w: usize, h: usize, d: &[f32], guia: &Mesh) -> Self {
        let (a, b, k, cam) = (w / 4, h / 4, k.scaled(0.25, 0.25), Camara::nueva(f.cam_a_mundo));
        // De cada cuadro, la mediana de lo medido, si es al menos la cuarta parte.
        let medido = (0..a * b).into_par_iter().map(|p| {
            let mut v: Vec<f32> = (0..16).map(|q| d[(p / a * 4 + q / 4) * w + p % a * 4 + q % 4]).filter(|z| *z > 0.0).collect();
            v.sort_by(f32::total_cmp);
            if v.len() >= 4 { v[v.len() / 2] } else { 0.0 }
        }).collect();
        let mut t = Self { w: a, h: b, k, cam, medido, guia: vec![] };
        t.mira(guia);
        t
    }

    /// Cambia de guía.
    pub fn mira(&mut self, guia: &Mesh) {
        self.guia = ve_malla(guia, &self.cam, &self.k, self.w, self.h).into_iter().map(|g| g.0).collect();
    }
}

/// Olvida las medidas de las que no ha salido superficie: no pueden vetar a la guía y dejar un hueco. `fotos`: la malla solo con lo medido.
pub fn solo_lo_que_queda(t: &mut [Testigo], fotos: &Mesh, margen: f32) {
    t.par_iter_mut().for_each(|t| {
        let r = ve_malla(fotos, &t.cam, &t.k, t.w, t.h);
        t.medido.iter_mut().zip(&r).for_each(|(d, r)| if (*d - r.0).abs() > margen { *d = 0.0 });
    });
}

/// Píxel del testigo en el que cae `p` y su profundidad, si lo ve sin otra parte de la guía delante.
fn ve(t: &Testigo, p: Vec3) -> Option<(usize, f32)> {
    let c = t.cam.r * p + t.cam.t;
    if c.z < 0.05 { return None }
    let q = pon(&t.k, c);
    if q.x < 0.0 || q.y < 0.0 || q.x >= t.w as f32 || q.y >= t.h as f32 { return None }
    let i = q.y as usize * t.w + q.x as usize;
    (t.guia[i] > 0.0 && c.z - t.guia[i] < 0.02).then_some((i, c.z))
}

/// La guía sin lo que la mayoría de las fotos que lo ven contradicen. Que dos fotos coincidan en el reflejo de una pantalla no basta para borrarla.
pub fn sin_lo_contradicho(guia: &Mesh, t: &[Testigo]) -> Mesh {
    let fuera: Vec<bool> = guia.positions.par_iter().map(|p| {
        let p = Vec3::from(*p);
        let (mut ven, mut no) = (0, 0);
        for t in t {
            let Some((i, z)) = ve(t, p) else { continue };
            ven += 1;
            let d = t.medido[i];
            // Más allá (se ve a través) o más acá (la superficie de verdad está delante).
            no += (d > z + 0.01 + 0.01 * z || (d > 0.0 && d < z - 0.006 - 0.005 * z)) as u32;
        }
        no >= 2 && 2 * no > ven
    }).collect();
    let mut m = guia.clone();
    m.indices = guia.indices.chunks_exact(3).filter(|t| t.iter().filter(|v| fuera[**v as usize]).count() < 2).flatten().copied().collect();
    m
}

/// Vértices de la guía que ya tienen delante o detrás, a lo largo de su normal y a menos de `alcance`, superficie medida por las fotos que mira al mismo lado.
/// Rellenar con ellos solo pondría una segunda piel; los que quedan a un lado de lo medido no cuentan. Con `testigos`, tampoco los que las propias fotos han
/// medido ahí (a `justo` metros, más de las que dicen otra cosa): eso es un escalón de verdad. Si no dicen nada, no basta.
pub fn repetidos(guia: &Mesh, fotos: &Mesh, alcance: f32, testigos: &[Testigo], justo: f32) -> Vec<bool> {
    const AL_LADO: f32 = 0.004;
    let mut f = fotos.clone();
    f.recompute_normals();
    let fp: Vec<Vec3> = f.positions.iter().map(|p| Vec3::from(*p)).collect();
    let r = Rejilla::nueva(&fp, 0.006);
    let mut g = guia.clone();
    g.recompute_normals();
    g.positions.par_iter().zip(&g.normals).map(|(p, n)| {
        let (p, n) = (Vec3::from(*p), Vec3::from(*n));
        let k = (alcance / 0.004).ceil() as i32;
        let sin_confirmar = || {
            let (mut si, mut no) = (0, 0);
            for t in testigos {
                let c = t.cam.r * p + t.cam.t;
                if c.z < 0.05 || (t.cam.ojo - p).dot(n) <= 0.2 * (t.cam.ojo - p).length() { continue }
                let q = pon(&t.k, c);
                if q.x < 0.0 || q.y < 0.0 || q.x >= t.w as f32 || q.y >= t.h as f32 { continue }
                let d = t.medido[q.y as usize * t.w + q.x as usize];
                if d > 0.0 { if (c.z - d).abs() <= justo { si += 1 } else { no += 1 } }
            }
            si <= no
        };
        (-k..=k).any(|s| {
            let c = p + n * (s as f32 * 0.004);
            (0..8).any(|e| r.en(c + Vec3::new((e & 1) as f32, (e >> 1 & 1) as f32, (e >> 2) as f32) * 0.006 - 0.003).iter().any(|j| {
                let d = fp[*j as usize] - p;
                let h = d.dot(n);
                h.abs() < alcance && (d - n * h).length() < AL_LADO && Vec3::from(f.normals[*j as usize]).dot(n) > 0.5
            }))
        }) && (testigos.is_empty() || sin_confirmar())
    }).collect()
}

/// Profundidad de la guía ya limpia en esa foto, solo dentro de la caja. Las caras con los tres vértices `repetidos` tapan lo de detrás, pero no ponen nada.
pub fn profundidad(t: &Testigo, limpia: &Mesh, repetidos: &[bool], dentro: &(dyn Fn(Vec3) -> bool + Sync)) -> Vec<f32> {
    let rt = t.cam.r.transpose();
    let mudas = Mesh { positions: limpia.positions.clone(), indices: if repetidos.is_empty() { vec![] } else { limpia.indices.chunks_exact(3).filter(|t| t.iter().all(|v| repetidos[*v as usize])).flatten().copied().collect() }, ..Default::default() };
    let muda: Vec<f32> = ve_malla(&mudas, &t.cam, &t.k, t.w, t.h).into_iter().map(|z| z.0).collect();
    ve_malla(limpia, &t.cam, &t.k, t.w, t.h).into_par_iter().enumerate().map(|(i, (z, _))| {
        let q = Vec2::new((i % t.w) as f32 + 0.5, (i / t.w) as f32 + 0.5);
        if z > 0.0 && !(muda[i] > 0.0 && muda[i] <= z + 1e-4) && dentro(rt * (rayo(&t.k, q) * z - t.cam.t)) { z } else { 0.0 }
    }).collect()
}

/// Olvida lo fundido lejos de la superficie que ha quedado de las fotos: los trozos sueltos ya descartados se pegarían a la guía al rellenar, como otra piel.
pub fn olvida_lo_suelto(vol: &mut TsdfVolume, quedan: &Mesh) {
    let (lado, celda) = (vol.params.voxel_size, vol.params.truncation);
    let hay: rustc_hash::FxHashSet<glam::IVec3> = quedan.positions.iter().map(|p| (Vec3::from(*p) / celda).floor().as_ivec3()).collect();
    let coords = &vol.coords;
    vol.blocks.par_iter_mut().zip(coords).for_each(|(b, c)| for v in 0..BLOCK_VOXELS {
        if b.weight[v] == 0 { continue }
        let l = glam::IVec3::new(v as i32 % BLOCK, v as i32 / BLOCK % BLOCK, v as i32 / (BLOCK * BLOCK));
        let q = (((*c * BLOCK + l).as_vec3() + 0.5) * lado / celda).floor().as_ivec3();
        if !(0..27).any(|k| hay.contains(&(q + glam::IVec3::new(k % 3 - 1, k / 3 % 3 - 1, k / 9 - 1)))) { b.weight[v] = 0 }
    });
}

/// La guía ya limpia, llevada al volumen por la distancia de cada vóxel a su superficie, sin pasar por mapas de profundidad: volver a fundirla foto a foto sacaba dos y
/// tres pieles donde solo había una. Cuentan las caras que ve alguna foto, que están dentro y que no repiten lo medido.
pub fn campo(limpia: &Mesh, repetidos: &[bool], t: &[Testigo], params: crate::tsdf::TsdfParams, dentro: &(dyn Fn(Vec3) -> bool + Sync)) -> TsdfVolume {
    let (lado, corte) = (params.voxel_size, params.truncation);
    // Con tres vóxeles a cada lado basta para sacar la superficie.
    let banda = (3.0 * lado).min(corte);
    let mut g = limpia.clone();
    g.recompute_normals();
    let (p, n): (Vec<Vec3>, Vec<Vec3>) = (g.positions.iter().map(|p| Vec3::from(*p)).collect(), g.normals.iter().map(|n| Vec3::from(*n)).collect());
    let vale: Vec<bool> = p.par_iter().map(|p| dentro(*p) && t.iter().any(|t| ve(t, *p).is_some())).collect();
    let caras: Vec<[usize; 3]> = g.indices.chunks_exact(3).map(|c| [c[0] as usize, c[1] as usize, c[2] as usize])
        .filter(|c| c.iter().all(|v| vale[*v]) && !(!repetidos.is_empty() && c.iter().all(|v| repetidos[*v]))).collect();
    // Qué caras tocan cada bloque.
    let ancho = BLOCK as f32 * lado;
    let mut por_bloque = rustc_hash::FxHashMap::<glam::IVec3, Vec<u32>>::default();
    for (i, c) in caras.iter().enumerate() {
        let (lo, hi) = c.iter().fold((Vec3::MAX, Vec3::MIN), |(lo, hi), v| (lo.min(p[*v]), hi.max(p[*v])));
        let (a, b) = (((lo - banda) / ancho).floor().as_ivec3(), ((hi + banda) / ancho).floor().as_ivec3());
        for z in a.z..=b.z { for y in a.y..=b.y { for x in a.x..=b.x { por_bloque.entry(glam::IVec3::new(x, y, z)).or_default().push(i as u32) } } }
    }
    let mut orden: Vec<_> = por_bloque.into_iter().collect();
    orden.sort_unstable_by_key(|(c, _)| (c.z, c.y, c.x));
    let hechos: Vec<(glam::IVec3, Vec<(usize, i16)>)> = orden.par_iter().map(|(b, lista)| {
        let v = (0..BLOCK_VOXELS).filter_map(|v| {
            let l = glam::IVec3::new(v as i32 % BLOCK, v as i32 / BLOCK % BLOCK, v as i32 / (BLOCK * BLOCK));
            let x = ((*b * BLOCK + l).as_vec3() + 0.5) * lado;
            let mut mejor = (banda, 0.0f32);
            for i in lista {
                let c = caras[*i as usize];
                let w = mas_cerca(x, c.map(|v| p[v]));
                let d = x - (p[c[0]] * w.x + p[c[1]] * w.y + p[c[2]] * w.z);
                let e = d.length();
                if e >= mejor.0 { continue }
                let h = d.dot((n[c[0]] * w.x + n[c[1]] * w.y + n[c[2]] * w.z).normalize_or_zero());
                // Más allá del borde de la malla no hay superficie que prolongar.
                if e > 0.7 * lado && h.abs() < 0.5 * e { continue }
                mejor = (e, h);
            }
            (mejor.0 < banda).then(|| (v, ((mejor.0.copysign(mejor.1) / corte).clamp(-1.0, 1.0) * i16::MAX as f32) as i16))
        }).collect();
        (*b, v)
    }).collect();
    let mut vol = TsdfVolume::new(params);
    for (b, v) in hechos {
        if v.is_empty() { continue }
        let i = vol.reserva(b);
        for (k, d) in v { (vol.blocks[i].tsdf[k], vol.blocks[i].weight[k]) = (d, WEIGHT_SCALE as u16) }
    }
    vol
}

/// Punto de un triángulo más cercano a `x`, en coordenadas baricéntricas (Ericson, Real-Time Collision Detection, 5.1.5).
fn mas_cerca(x: Vec3, [a, b, c]: [Vec3; 3]) -> Vec3 {
    let (ab, ac, ax) = (b - a, c - a, x - a);
    let (d1, d2) = (ab.dot(ax), ac.dot(ax));
    if d1 <= 0.0 && d2 <= 0.0 { return Vec3::X }
    let bx = x - b;
    let (d3, d4) = (ab.dot(bx), ac.dot(bx));
    if d3 >= 0.0 && d4 <= d3 { return Vec3::Y }
    let vc = d1 * d4 - d3 * d2;
    if vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0 { let v = d1 / (d1 - d3); return Vec3::new(1.0 - v, v, 0.0) }
    let cx = x - c;
    let (d5, d6) = (ab.dot(cx), ac.dot(cx));
    if d6 >= 0.0 && d5 <= d6 { return Vec3::Z }
    let vb = d5 * d2 - d1 * d6;
    if vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0 { let w = d2 / (d2 - d6); return Vec3::new(1.0 - w, 0.0, w) }
    let va = d3 * d6 - d5 * d4;
    if va <= 0.0 && d4 - d3 >= 0.0 && d5 - d6 >= 0.0 { let w = (d4 - d3) / ((d4 - d3) + (d5 - d6)); return Vec3::new(0.0, 1.0 - w, w) }
    let s = va + vb + vc;
    if s.abs() < 1e-20 { return Vec3::X }
    Vec3::new(va / s, vb / s, vc / s)
}

/// Donde lo fundido de las fotos no llega a `minimo`, completa con lo de la guía hasta ese peso. Pero no donde la mayoría de las fotos ya sabe que hay
/// vacío o que es el interior, justo detrás de la superficie que miden: ahí la guía, unos milímetros desviada, pondría una segunda cáscara.
pub fn completa(vol: &mut TsdfVolume, guia: &TsdfVolume, t: &[Testigo], minimo: f32) {
    let (lado, banda) = (guia.params.voxel_size, guia.params.truncation);
    let sirve: Vec<Vec<bool>> = guia.blocks.par_iter().zip(&guia.coords).map(|(b, c)| (0..BLOCK_VOXELS).map(|v| {
        if b.weight[v] == 0 { return false }
        let l = glam::IVec3::new(v as i32 % BLOCK, v as i32 / BLOCK % BLOCK, v as i32 / (BLOCK * BLOCK));
        let p = ((*c * BLOCK + l).as_vec3() + 0.5) * lado;
        let (mut si, mut no) = (0, 0);
        for t in t {
            let x = t.cam.r * p + t.cam.t;
            if x.z < 0.05 { continue }
            let q = pon(&t.k, x);
            if q.x < 0.0 || q.y < 0.0 || q.x >= t.w as f32 || q.y >= t.h as f32 { continue }
            let i = q.y as usize * t.w + q.x as usize;
            let (d, g) = (t.medido[i], t.guia[i]);
            // Más de 3 cm por detrás de lo que esta foto ve: no dice nada.
            if x.z > d.max(g) + 0.03 { continue }
            if d <= 0.0 || (x.z - d).abs() <= banda { si += 1 } else { no += 1 }
        }
        si >= no
    }).collect()).collect();
    vol.changes += 1;
    for ((b, c), sirve) in guia.blocks.iter().zip(&guia.coords).zip(&sirve) {
        if !sirve.contains(&true) { continue }
        let i = vol.reserva(*c);
        let o = &mut vol.blocks[i];
        for v in 0..BLOCK_VOXELS {
            let w = o.weight(v);
            if !sirve[v] || w >= minimo { continue }
            o.tsdf[v] = ((o.tsdf[v] as f32 * w + b.tsdf[v] as f32 * (minimo - w)) / minimo).round() as i16;
            o.weight[v] = (minimo * WEIGHT_SCALE).ceil() as u16;
        }
        vol.stamps[i] = vol.changes;
    }
}

/// Hasta aquí, dos superficies que miran al mismo lado son la misma.
const MISMA: f32 = 0.05;
/// Lo que puede fallar el LiDAR por sí solo.
const ERROR: f32 = 0.015;
/// Parte de los alrededores que las fotos han de medir para mandar sobre el LiDAR.
const MANDAN: f32 = 0.6;

/// Celdas de lado fijo con lo que cae en cada una.
struct Rejilla {
    lado: f32,
    c: rustc_hash::FxHashMap<glam::IVec3, Vec<u32>>,
}

impl Rejilla {
    fn nueva(p: &[Vec3], lado: f32) -> Self {
        let mut c = rustc_hash::FxHashMap::<glam::IVec3, Vec<u32>>::default();
        for (i, p) in p.iter().enumerate() { c.entry((*p / lado).floor().as_ivec3()).or_default().push(i as u32) }
        Self { lado, c }
    }
    fn en(&self, p: Vec3) -> &[u32] {
        self.c.get(&(p / self.lado).floor().as_ivec3()).map_or(&[], |v| v)
    }
}

/// Una sola superficie donde hay dos. Las fotos y el LiDAR casan a unos milímetros, o a unos centímetros en una habitación: juntos tal cual salen paredes dobles.
///
/// `por_zonas`: aunque manden en el conjunto, se mira en cada sitio si alrededor han medido bastante.
/// Donde las fotos miden casi todo, mandan. Donde miden a trozos manda la guía: el trozo que se aparta más de lo que falla el LiDAR se borra de `vol`, y
/// el que casa se queda, doblando la guía de su alrededor para que empalme. Devuelve la guía ya doblada, si las fotos mandan en el conjunto (`umbral`: lo que
/// tienen que medir frente a la superficie de la guía) y cuánto miden.
pub fn una_sola(vol: &mut TsdfVolume, guia: &Mesh, fotos: &Mesh, umbral: f32, por_zonas: bool, dentro: &(dyn Fn(Vec3) -> bool + Sync)) -> (Mesh, bool, f32) {
    let mut g = guia.clone();
    g.recompute_normals();
    let pos: Vec<Vec3> = g.positions.iter().map(|p| Vec3::from(*p)).collect();
    let nor: Vec<Vec3> = g.normals.iter().map(|n| Vec3::from(*n)).collect();
    // Un punto de las fotos cada 4 mm.
    let mut vistos = rustc_hash::FxHashSet::default();
    let mut f = fotos.clone();
    f.recompute_normals();
    let (fp, fn_): (Vec<Vec3>, Vec<Vec3>) = f.positions.iter().zip(&f.normals).map(|(p, n)| (Vec3::from(*p), Vec3::from(*n)))
        .filter(|(p, _)| vistos.insert((*p / 0.004).floor().as_ivec3())).unzip();
    const CELDA: f32 = 0.012;
    let rf = Rejilla::nueva(&fp, CELDA);
    // Cuánto se apartan las fotos de cada punto de la guía, a lo largo de su normal.
    let aparta: Vec<Option<f32>> = (0..pos.len()).into_par_iter().map(|i| {
        let k = (MISMA / 0.008) as i32;
        let mut mejor: Option<f32> = None;
        for s in (-k..=k).map(|s| s as f32 * 0.008) {
            for &j in rf.en(pos[i] + nor[i] * s) {
                let d = fp[j as usize] - pos[i];
                let h = d.dot(nor[i]);
                if fn_[j as usize].dot(nor[i]) > 0.5 && (d - nor[i] * h).length() < 0.01 && h.abs() < MISMA && mejor.is_none_or(|m| h.abs() < m.abs()) { mejor = Some(h) }
            }
        }
        mejor
    }).collect();
    // Qué parte de lo de alrededor (unos 7 cm, mismo lado) han medido.
    let rg = Rejilla::nueva(&pos, 0.05);
    let miden: Vec<f32> = (0..pos.len()).into_par_iter().map(|i| {
        let (mut n, mut si) = (0, 0);
        for c in 0..27 {
            let o = glam::IVec3::new(c % 3 - 1, c / 3 % 3 - 1, c / 9 - 1).as_vec3() * 0.05;
            for &j in rg.en(pos[i] + o) {
                if nor[j as usize].dot(nor[i]) > 0.5 && pos[j as usize].distance_squared(pos[i]) < 0.07 * 0.07 {
                    n += 1;
                    si += aparta[j as usize].is_some() as u32;
                }
            }
        }
        si as f32 / n.max(1) as f32
    }).collect();
    // De un objeto bien rodeado las fotos miden casi toda la superficie, y el malo suele ser el LiDAR: mandan en todas partes. De una habitación, una parte pequeña.
    let area = |m: &Mesh| m.indices.par_chunks_exact(3).map(|t| {
        let [a, b, c] = [0, 1, 2].map(|i| Vec3::from(m.positions[t[i] as usize]));
        if dentro((a + b + c) / 3.0) { (b - a).cross(c - a).length() as f64 * 0.5 } else { 0.0 }
    }).sum::<f64>();
    let total = area(&f) / area(&g).max(1e-9);
    let mandan = total >= umbral as f64;
    let miden: Vec<f32> = if mandan && !por_zonas { vec![1.0; pos.len()] } else { miden };
    let vale = |i: usize| aparta[i].filter(|a| miden[i] >= MANDAN || a.abs() <= ERROR);
    // Los trozos que no valen se borran de lo fundido.
    let malos: Vec<Vec3> = fp.par_iter().zip(&fn_).filter(|(p, n)| {
        let mut cerca = (f32::MAX, 0);
        for c in 0..27 {
            let o = glam::IVec3::new(c % 3 - 1, c / 3 % 3 - 1, c / 9 - 1).as_vec3() * 0.05;
            for &j in rg.en(**p + o) {
                let j = j as usize;
                let d = pos[j].distance_squared(**p);
                if d < cerca.0 && nor[j].dot(**n) > 0.5 { cerca = (d, j) }
            }
        }
        let j = cerca.1;
        cerca.0 < f32::MAX && miden[j] < MANDAN && (ERROR..MISMA).contains(&(**p - pos[j]).dot(nor[j]).abs())
    }).map(|(p, _)| *p).collect();
    borra(vol, &malos);
    // Y lo que vale tira de la guía, cada vez menos según se aleja por la superficie.
    let mut vecinos: Vec<Vec<u32>> = vec![vec![]; pos.len()];
    for t in g.indices.chunks_exact(3) {
        for (a, b) in [(t[0], t[1]), (t[1], t[2]), (t[2], t[0])] {
            vecinos[a as usize].push(b);
            vecinos[b as usize].push(a);
        }
    }
    let fijo: Vec<Option<f32>> = (0..pos.len()).map(vale).collect();
    let mut tira: Vec<f32> = fijo.iter().map(|f| f.unwrap_or(0.0)).collect();
    // Difusión con fuga: en lo no medido, la media de los vecinos menos un poco. Con aristas de 5–8 mm, a unos 10 cm queda la mitad.
    for _ in 0..150 {
        tira = (0..pos.len()).into_par_iter().map(|i| {
            let v = &vecinos[i];
            if v.is_empty() { return tira[i] }
            let m = v.iter().map(|j| if nor[*j as usize].dot(nor[i]) > 0.5 { tira[*j as usize] } else { 0.0 }).sum::<f32>() / v.len() as f32;
            match fijo[i] { Some(f) => 0.7 * f + 0.3 * m, None => m * 0.998 }
        }).collect();
    }
    for (p, (n, t)) in g.positions.iter_mut().zip(nor.iter().zip(&tira)) { *p = (Vec3::from(*p) + *n * *t).to_array() }
    g.recompute_normals();
    (g, mandan, total as f32)
}

/// Olvida lo fundido alrededor de esos puntos, a todo lo ancho de la banda.
fn borra(vol: &mut TsdfVolume, puntos: &[Vec3]) {
    let lado = vol.params.voxel_size;
    let k = (vol.params.truncation / lado).ceil() as i32 + 1;
    let zonas: rustc_hash::FxHashSet<glam::IVec3> = puntos.iter().map(|p| (*p / lado).floor().as_ivec3()).collect();
    let quita: rustc_hash::FxHashSet<glam::IVec3> = zonas.par_iter().fold(rustc_hash::FxHashSet::default, |mut s, c| {
        for z in -k..=k { for y in -k..=k { for x in -k..=k {
            if x * x + y * y + z * z <= k * k { s.insert(*c + glam::IVec3::new(x, y, z)); }
        } } }
        s
    }).reduce(rustc_hash::FxHashSet::default, |mut a, b| { a.extend(b); a });
    for v in quita {
        if let Some(&i) = vol.index.get(&(v >> 3)) {
            let l = v & (BLOCK - 1);
            let j = crate::tsdf::local_index(l.x, l.y, l.z);
            vol.blocks[i as usize].weight[j] = 0;
        }
    }
}
