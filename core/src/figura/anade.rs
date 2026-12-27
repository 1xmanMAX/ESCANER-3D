//! Completar una malla con otra sin tocarla: la del LiDAR manda donde la hay y la de las fotos solo entra donde falta.
//!
//! Lo nuevo se acerca a la orilla de lo que ya hay (se corrige su separación y la corrección se apaga en unos centímetros), se corta justo antes de llegar
//! y se suelda a los vértices de esa orilla. Si las fotos dan una segunda capa, por moverse la persona, se queda solo la de delante.

use super::{Silueta, alisa_borde, corta, fondo_visto, suaviza};
use crate::mesh::Mesh;
use crate::spatial::HashGrid;
use glam::{IVec3, Vec3};
use rayon::prelude::*;
use rustc_hash::{FxHashMap, FxHashSet};

/// Hasta dónde se busca la superficie que manda (m): más lejos, lo nuevo es otra parte del cuerpo.
const ALCANCE: f32 = 0.05;
/// Lo que se deja entre la orilla y lo nuevo para coserlo (m).
const COSTURA: f32 = 0.004;
/// Dos capas: misma orientación y esta separación (m).
const CAPAS: (f32, f32) = (0.008, 0.04);
/// Un trozo que asoma por fuera, más pequeño que esto (m²), no compensa: en el pelo o un hombro sería un pegote.
const TROZO: f32 = 0.003;
/// Pero si está rodeado de lo que ya había es un hueco de verdad, y basta con esto (m²).
const REMIENDO: f32 = 0.0001;
/// Lo nuevo a menos de esto (m) de su borde libre por todas partes es un fleco: se quita, y los dientes del contorno con él.
const FLECO: f32 = 0.006;

/// Triángulos de una malla, para buscar el punto más cercano con la misma orientación.
struct Superficie<'a> {
    m: &'a Mesh,
    muestras: Vec<Vec3>,
    de: Vec<u32>,
    rejilla: HashGrid,
    normales: Vec<Vec3>,
    orilla: FxHashSet<(u32, u32)>,
    en_orilla: Vec<bool>,
}

struct Cerca {
    q: Vec3,
    n: Vec3,
    /// Cae en la orilla: ahí la superficie se acaba.
    orilla: bool,
}

const PASO: f32 = 0.008;

fn orilla(m: &Mesh) -> FxHashSet<(u32, u32)> {
    let mut c: FxHashMap<(u32, u32), u32> = Default::default();
    m.indices.chunks_exact(3).for_each(|t| (0..3).for_each(|k| *c.entry((t[k].min(t[(k + 1) % 3]), t[k].max(t[(k + 1) % 3]))).or_default() += 1));
    c.into_iter().filter(|e| e.1 == 1).map(|e| e.0).collect()
}

/// Punto del triángulo más cercano a `p`, en baricéntricas (Ericson, Real-Time Collision Detection, 5.1.5).
pub(crate) fn baricentro(p: Vec3, a: Vec3, b: Vec3, c: Vec3) -> [f32; 3] {
    let (ab, ac, ap) = (b - a, c - a, p - a);
    let (d1, d2) = (ab.dot(ap), ac.dot(ap));
    if d1 <= 0.0 && d2 <= 0.0 { return [1.0, 0.0, 0.0] }
    let bp = p - b;
    let (d3, d4) = (ab.dot(bp), ac.dot(bp));
    if d3 >= 0.0 && d4 <= d3 { return [0.0, 1.0, 0.0] }
    let vc = d1 * d4 - d3 * d2;
    if vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0 { let v = d1 / (d1 - d3); return [1.0 - v, v, 0.0] }
    let cp = p - c;
    let (d5, d6) = (ab.dot(cp), ac.dot(cp));
    if d6 >= 0.0 && d5 <= d6 { return [0.0, 0.0, 1.0] }
    let vb = d5 * d2 - d1 * d6;
    if vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0 { let w = d2 / (d2 - d6); return [1.0 - w, 0.0, w] }
    let va = d3 * d6 - d5 * d4;
    if va <= 0.0 && d4 - d3 >= 0.0 && d5 - d6 >= 0.0 { let w = (d4 - d3) / ((d4 - d3) + (d5 - d6)); return [0.0, 1.0 - w, w] }
    let s = 1.0 / (va + vb + vc);
    [va * s, vb * s, vc * s]
}

impl<'a> Superficie<'a> {
    fn nueva(m: &'a Mesh) -> Self {
        let p = |i: u32| Vec3::from(m.positions[i as usize]);
        let (mut muestras, mut de, mut normales) = (vec![], vec![], vec![]);
        for (j, t) in m.indices.chunks_exact(3).enumerate() {
            let (a, b, c) = (p(t[0]), p(t[1]), p(t[2]));
            normales.push((b - a).cross(c - a).normalize_or_zero());
            let n = (a.distance(b).max(b.distance(c)).max(c.distance(a)) / PASO).ceil().clamp(1.0, 200.0) as usize;
            for u in 0..n {
                for v in 0..n - u {
                    let (u, v) = ((u as f32 + 1.0 / 3.0) / n as f32, (v as f32 + 1.0 / 3.0) / n as f32);
                    muestras.push(a + (b - a) * u + (c - a) * v);
                    de.push(j as u32);
                }
            }
        }
        let orilla = orilla(m);
        let mut en_orilla = vec![false; m.positions.len()];
        orilla.iter().for_each(|e| (en_orilla[e.0 as usize], en_orilla[e.1 as usize]) = (true, true));
        Self { m, rejilla: HashGrid::new(&muestras, 0.0125), muestras, de, normales, orilla, en_orilla }
    }

    /// El punto más cercano a menos de `r` en triángulos con la orientación de `n`.
    fn busca(&self, p: Vec3, n: Vec3, r: f32) -> Option<Cerca> {
        let mut mejor: Option<(f32, usize, [f32; 3])> = None;
        // De cerca a lejos: casi siempre basta la primera vuelta.
        for r in [0.0125, 0.025, r] {
            let mut ya = u32::MAX;
            self.rejilla.for_each_within(&self.muestras, p, r + PASO, |i, _| {
                let j = self.de[i as usize];
                if j == ya || self.normales[j as usize].dot(n) < 0.3 { return }
                ya = j;
                let t = &self.m.indices[j as usize * 3..j as usize * 3 + 3];
                let v = [0, 1, 2].map(|k| Vec3::from(self.m.positions[t[k] as usize]));
                let b = baricentro(p, v[0], v[1], v[2]);
                let d = (v[0] * b[0] + v[1] * b[1] + v[2] * b[2]).distance(p);
                if d < r && mejor.is_none_or(|m| d < m.0) { mejor = Some((d, j as usize, b)) }
            });
            if mejor.is_some() { break }
        }
        let (_, j, b) = mejor?;
        let t = &self.m.indices[j * 3..j * 3 + 3];
        let cero: Vec<usize> = (0..3).filter(|k| b[*k] < 1e-4).collect();
        let orilla = match cero[..] {
            [k] => { let (a, c) = (t[(k + 1) % 3], t[(k + 2) % 3]); self.orilla.contains(&(a.min(c), a.max(c))) }
            [x, y] => self.en_orilla[t[3 - x - y] as usize],
            _ => false,
        };
        let q = (0..3).map(|k| Vec3::from(self.m.positions[t[k] as usize]) * b[k]).sum();
        let n = (0..3).map(|k| Vec3::from(self.m.normals[t[k] as usize]) * b[k]).sum::<Vec3>().normalize_or(self.normales[j]);
        Some(Cerca { q, n, orilla })
    }

    /// ¿Hay delante de `p`, muy cerca, otra superficie que mira hacia el mismo lado?
    fn tapado(&self, p: Vec3, n: Vec3) -> bool {
        let mut si = false;
        // Muestras a lo largo de la normal: el cilindro que interesa es estrecho.
        let mut h = CAPAS.0;
        while h < CAPAS.1 && !si {
            let c = p + n * h;
            self.rejilla.for_each_within(&self.muestras, c, 0.008, |i, _| {
                let (j, d) = (self.de[i as usize] as usize, self.muestras[i as usize] - p);
                let a = d.dot(n);
                si |= self.normales[j].dot(n) > 0.6 && a > CAPAS.0 && a < CAPAS.1 && (d - n * a).length() < 0.007;
            });
            h += 0.008;
        }
        si
    }
}

fn area(m: &Mesh, t: &[u32]) -> f32 {
    let p = |k: usize| Vec3::from(m.positions[t[k] as usize]);
    0.5 * (p(1) - p(0)).cross(p(2) - p(0)).length()
}

/// Parte de la malla (0–1) que tiene otra capa delante, a 1–4 cm y mirando hacia el mismo lado: una cara doble.
pub fn capas(m: &Mesh) -> f32 {
    let s = Superficie::nueva(m);
    let (a, b) = m.indices.par_chunks_exact(3).enumerate().map(|(j, t)| {
        let (a, c) = (area(m, t), t.iter().map(|i| Vec3::from(m.positions[*i as usize])).sum::<Vec3>() / 3.0);
        (a * s.tapado(c, s.normales[j]) as u8 as f32, a)
    }).reduce(|| (0.0, 0.0), |x, y| (x.0 + y.0, x.1 + y.1));
    a / b.max(1e-9)
}

/// Apertura: queda lo que está cerca de un núcleo separado del borde libre. La orilla que toca lo que ya había no cuenta como libre.
fn sin_flecos(n: &Mesh, manda: &Superficie) -> Mesh {
    let pos: Vec<Vec3> = n.positions.iter().map(|p| Vec3::from(*p)).collect();
    let mut b: Vec<u32> = orilla(n).into_iter().flat_map(|e| [e.0, e.1]).collect();
    b.sort_unstable();
    b.dedup();
    let libre: Vec<Vec3> = b.par_iter().map(|i| *i as usize).filter(|&i| manda.busca(pos[i], n.normals[i].into(), 2.5 * COSTURA).is_none()).map(|i| pos[i]).collect();
    let r = HashGrid::new(&libre, FLECO);
    let nucleo: Vec<Vec3> = pos.par_iter().copied().filter(|p| r.nearest_within(&libre, *p, FLECO).is_none()).collect();
    let r = HashGrid::new(&nucleo, FLECO);
    let lejos = FLECO * 1.3;
    corta(n, &pos.par_iter().map(|p| lejos - r.nearest_within(&nucleo, *p, 2.0 * lejos).map_or(2.0 * lejos, |d| d.1.sqrt())).collect::<Vec<_>>())
}

fn trozos(m: &Mesh) -> Vec<u32> {
    let mut p: Vec<u32> = (0..m.positions.len() as u32).collect();
    fn raiz(p: &mut [u32], mut i: u32) -> u32 {
        while p[i as usize] != i { p[i as usize] = p[p[i as usize] as usize]; i = p[i as usize] }
        i
    }
    for t in m.indices.chunks_exact(3) {
        for k in 1..3 { let (a, b) = (raiz(&mut p, t[0]), raiz(&mut p, t[k])); p[a as usize] = b }
    }
    (0..p.len() as u32).map(|i| raiz(&mut p, i)).collect()
}

/// `m` (con suelo y todo, intacta: sus vértices y triángulos van primero en el resultado) más lo que le falta a la figura y `nueva` tiene.
/// `nueva`: ya recortada a la figura. `None` si no hay nada que añadir.
pub fn completa(m: &Mesh, nueva: &Mesh, s: &[Silueta]) -> Option<Mesh> {
    let manda = Superficie::nueva(m);
    let mut n = nueva.clone();
    n.recompute_normals();
    // Cuánto queda fuera de lo que manda (m) y cuánto habría que moverlo para enrasar.
    let mide = |n: &Mesh| -> Vec<(f32, Vec3)> { n.positions.par_iter().zip(&n.normals).map(|(p, w)| {
        let p = Vec3::from(*p);
        let Some(c) = manda.busca(p, (*w).into(), ALCANCE) else { return (ALCANCE, Vec3::ZERO) };
        let fuera = c.n * (c.q - p).dot(c.n);
        if !c.orilla { return (-COSTURA, fuera) }
        let lado = (p + fuera).distance(c.q);
        let f = (1.0 - lado / ALCANCE).clamp(0.0, 1.0);
        (lado - COSTURA, fuera * (f * f * (3.0 - 2.0 * f)))
    }).collect() };
    n = corta(&n, &mide(&n).iter().map(|v| v.0).collect::<Vec<_>>());
    if n.indices.is_empty() { return None }
    // Capas: fuera lo que tiene otra delante, sea del LiDAR o de lo nuevo. Antes de mover nada, o junto a la costura quedarían pegadas.
    let propia = Superficie::nueva(&n);
    let sola: Vec<f32> = n.positions.par_iter().zip(&n.normals).map(|(p, w)| {
        let (p, w) = (Vec3::from(*p), Vec3::from(*w));
        if manda.tapado(p, w) || propia.tapado(p, w) { -1.0 } else { 1.0 }
    }).collect();
    // Bien suavizado: puntos sueltos la dejarían llena de poros.
    n = corta(&n, &suaviza(&n, sola, 20));
    crate::huecos::cierra(&mut n, 0.03, &|p, _| fondo_visto(p, s));
    let v = mide(&n);
    let mov: Vec<Vec<f32>> = (0..3).map(|k| suaviza(&n, v.iter().map(|v| v.1[k]).collect(), 8)).collect();
    n.positions.iter_mut().enumerate().for_each(|(i, p)| (0..3).for_each(|k| p[k] += mov[k][i]));
    n.recompute_normals();
    n = sin_flecos(&n, &manda);
    if n.indices.is_empty() { return None }
    alisa_borde(&mut n, 6);
    let mut n = crate::simplificar::simplificar(&n, crate::simplificar::ParamsLigera { error_max: 0.0005, color_max: -1.0, ..Default::default() });
    n.recompute_normals();
    // Costura: cada vértice de la orilla nueva pasa a ser el de la orilla del LiDAR que tiene más cerca.
    let mios: Vec<u32> = (0..m.positions.len() as u32).filter(|i| manda.en_orilla[*i as usize]).collect();
    let puntos: Vec<Vec3> = mios.iter().map(|i| Vec3::from(m.positions[*i as usize])).collect();
    let rejilla = HashGrid::new(&puntos, 0.0125);
    let mut va: Vec<Option<u32>> = vec![None; n.positions.len()];
    for e in orilla(&n) {
        for i in [e.0, e.1] {
            let i = i as usize;
            let (p, w) = (Vec3::from(n.positions[i]), Vec3::from(n.normals[i]));
            va[i] = rejilla.nearest_within(&puntos, p, 0.0125).map(|(j, _)| mios[j as usize]).filter(|j| Vec3::from(m.normals[*j as usize]).dot(w) > 0.0);
        }
    }
    // Se quedan los trozos con tamaño y cosidos a lo que había: nada flotando.
    let de = trozos(&n);
    let mut cuenta: FxHashMap<u32, (f32, u32)> = Default::default();
    n.indices.chunks_exact(3).for_each(|t| cuenta.entry(de[t[0] as usize]).or_default().0 += area(&n, t));
    va.iter().enumerate().filter(|v| v.1.is_some()).for_each(|(i, _)| cuenta.entry(de[i]).or_default().1 += 1);
    let rodeado: FxHashSet<u32> = cuenta.iter().filter(|c| c.1.1 >= 3).map(|c| *c.0).filter(|&k| {
        let suyos: Vec<usize> = (0..de.len()).filter(|i| de[*i] == k).collect();
        let c = suyos.iter().map(|i| Vec3::from(n.positions[*i])).sum::<Vec3>() / suyos.len() as f32;
        let (u, v) = suyos.iter().map(|i| Vec3::from(n.normals[*i])).sum::<Vec3>().normalize_or(Vec3::Z).any_orthonormal_pair();
        // Ocho rumbos desde el centro: con costura en siete, es un hueco.
        let rumbos: FxHashSet<i32> = suyos.iter().filter(|i| va[**i].is_some()).map(|i| { let d = Vec3::from(n.positions[*i]) - c; (d.dot(v).atan2(d.dot(u)) / std::f32::consts::FRAC_PI_4).floor() as i32 }).collect();
        rumbos.len() >= 7
    }).collect();
    let vale = |i: u32| { let k = de[i as usize]; cuenta.get(&k).is_some_and(|c| c.1 >= 3 && c.0 > if rodeado.contains(&k) { REMIENDO } else { TROZO }) };
    let mut r = m.clone();
    r.colors.resize(r.positions.len(), [180; 3]);
    let mut hay: FxHashSet<[u32; 3]> = Default::default();
    for t in n.indices.chunks_exact(3).filter(|t| vale(t[0])) {
        let q = [0, 1, 2].map(|k| {
            let i = t[k] as usize;
            *va[i].get_or_insert_with(|| {
                r.positions.push(n.positions[i]);
                r.colors.push(n.colors.get(i).copied().unwrap_or([180; 3]));
                r.positions.len() as u32 - 1
            })
        });
        let mut o = q;
        o.sort_unstable();
        if o[0] != o[1] && o[1] != o[2] && hay.insert(o) { r.indices.extend(q) }
    }
    if r.indices.len() == m.indices.len() { return None }
    r.recompute_normals();
    // Las rendijas que queden entre las dos orillas; solo cerca de lo nuevo y si ninguna foto ve fondo por ellas.
    let puestos: Vec<Vec3> = r.positions[m.positions.len()..].iter().map(|p| Vec3::from(*p)).collect();
    let cerca: FxHashSet<IVec3> = puestos.iter().flat_map(|p| { let c = (*p / 0.03).floor().as_ivec3(); (0..27).map(move |o| c + IVec3::new(o % 3 - 1, o / 3 % 3 - 1, o / 9 - 1)) }).collect();
    crate::huecos::cierra(&mut r, 0.05, &|p, _| !cerca.contains(&(p / 0.03).floor().as_ivec3()) || fondo_visto(p, s));
    r.colors.resize(r.positions.len(), [180; 3]);
    r.recompute_normals();
    Some(r)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Trozo de cilindro de radio `r` visto por delante, entre dos alturas y con triángulos de `paso`.
    fn tubo(r: f32, y0: f32, y1: f32, paso: f32) -> Mesh {
        let (n, h) = ((2.6 * r / paso) as u32, ((y1 - y0) / paso).round() as u32);
        let mut m = Mesh::default();
        for j in 0..=h {
            for i in 0..=n {
                let a = 2.6 * (i as f32 / n as f32 - 0.5);
                m.positions.push([r * a.sin(), y0 + (y1 - y0) * j as f32 / h as f32, r * a.cos()]);
                if i < n && j < h { let k = j * (n + 1) + i; m.indices.extend([k, k + 1, k + n + 2, k, k + n + 2, k + n + 1]) }
            }
        }
        m.colors = vec![[90; 3]; m.positions.len()];
        m.recompute_normals();
        m
    }

    fn junta(mut a: Mesh, b: &Mesh) -> Mesh {
        let n = a.positions.len() as u32;
        a.positions.extend(&b.positions);
        a.colors.extend(&b.colors);
        a.indices.extend(b.indices.iter().map(|i| i + n));
        a.recompute_normals();
        a
    }

    #[test]
    fn pone_solo_lo_que_falta_y_lo_cose() {
        // Una pierna a la que le faltan 20 cm; las fotos la dan entera, 6 mm más gruesa.
        let m = junta(tubo(0.06, 0.0, 0.3, 0.008), &tubo(0.06, 0.5, 0.9, 0.008));
        let r = completa(&m, &tubo(0.066, 0.0, 0.9, 0.003), &[]).unwrap();
        assert!(r.positions[..m.positions.len()] == m.positions[..] && r.indices[..m.indices.len()] == m.indices[..]);
        let nuevos = &r.positions[m.positions.len()..];
        assert!(nuevos.iter().all(|p| (0.295..0.505).contains(&p[1])), "ha puesto algo donde ya había");
        // En la costura está a la altura de la que había, y en medio donde dicen las fotos.
        let lejos = |lo: f32, hi: f32, r: f32| nuevos.iter().filter(|p| p[1] > lo && p[1] < hi).map(|p| (p[0].hypot(p[2]) - r).abs()).fold(0.0, f32::max);
        assert!(lejos(0.29, 0.31, 0.06) < 0.003 && lejos(0.38, 0.42, 0.066) < 0.002, "{} {}", lejos(0.29, 0.31, 0.06), lejos(0.38, 0.42, 0.066));
        // Una sola pieza: los dos trozos de antes quedan unidos.
        let t = trozos(&r);
        let mut v: Vec<u32> = r.indices.iter().map(|i| t[*i as usize]).collect();
        v.sort_unstable();
        v.dedup();
        assert_eq!(v.len(), 1);
        // Y si no falta nada, nada.
        assert!(completa(&tubo(0.06, 0.0, 0.9, 0.008), &tubo(0.066, 0.0, 0.9, 0.003), &[]).is_none());
    }

    #[test]
    fn ve_las_capas_dobles_y_no_las_pone() {
        let una = tubo(0.1, 0.0, 0.5, 0.005);
        let dos = junta(una.clone(), &tubo(0.08, 0.0, 0.5, 0.005));
        assert!(capas(&una) < 0.01 && (0.35..0.55).contains(&capas(&dos)), "{} {}", capas(&una), capas(&dos));
        let m = junta(tubo(0.1, 0.0, 0.1, 0.008), &tubo(0.1, 0.4, 0.5, 0.008));
        let r = completa(&m, &dos, &[]).unwrap();
        assert!(capas(&r) < 0.02, "{}", capas(&r));
        let dentro: Vec<_> = r.positions.iter().filter(|p| p[0].hypot(p[2]) < 0.095).collect();
        assert!(dentro.is_empty(), "{} {:?}", dentro.len(), dentro[0]);
    }
}
