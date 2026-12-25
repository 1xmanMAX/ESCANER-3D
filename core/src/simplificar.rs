//! Simplificar la malla: colapso de aristas con error cuadrático (Garland y Heckbert, 1997) y un límite de error de verdad.
//!
//! El error cuadrático ordena los colapsos, pero es una media. El límite se comprueba aparte: cada vértice del original queda
//! apuntado en el triángulo que lo cubre, y un colapso solo se acepta si todos los que cubre siguen a menos de `error_max` y
//! con su color. Por eso una pared acaba en pocos triángulos y una curva, un canto o un dibujo conservan los suyos.

use crate::mesh::Mesh;
use crate::planos::{arista_media, entregar, leer};
use glam::{DMat3, DVec3, Vec3};
use rayon::prelude::*;
use rustc_hash::FxHashMap;
use std::cmp::Reverse;
use std::collections::BinaryHeap;

const NADA: u32 = u32::MAX;
/// Puntos apuntados por triángulo: con más se descarta la mitad (la malla original es mucho más densa que el detalle).
const MAX_PUNTOS: usize = 96;
/// Triángulos por trozo al trabajar en paralelo.
const TROZO: usize = 20_000;

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct ParamsLigera {
    /// Separación máxima entre los vértices originales y la malla nueva (m). 0 = 1 mm. En el borde de lo escaneado, que es
    /// un serrucho, se admite además media arista.
    pub error_max: f32,
    /// Error RMS de color por triángulo, 0–255. 0 = 12; negativo = no mirar el color (si va a llevar textura).
    pub color_max: f32,
    /// Parar al llegar a estos triángulos. 0 = seguir mientras se cumpla el error.
    pub triangulos: u32,
    /// Duplica los vértices en los cantos de más de estos grados, para que cada cara tenga su normal. 0 = no.
    pub angulo_canto: f32,
}

/// Forma cuadrática simétrica: distancia² ponderada a un conjunto de planos.
#[derive(Clone, Copy, Default)]
struct Cuadrica {
    a: [f64; 6],
    b: DVec3,
    c: f64,
    w: f64,
}

impl Cuadrica {
    fn plano(n: DVec3, p: DVec3, w: f64) -> Self {
        let d = -n.dot(p);
        Self { a: [n.x * n.x, n.x * n.y, n.x * n.z, n.y * n.y, n.y * n.z, n.z * n.z].map(|v| v * w), b: n * d * w, c: d * d * w, w }
    }
    fn mas(&self, o: &Self) -> Self {
        Self { a: std::array::from_fn(|i| self.a[i] + o.a[i]), b: self.b + o.b, c: self.c + o.c, w: self.w + o.w }
    }
    fn matriz(&self) -> DMat3 {
        let a = &self.a;
        DMat3::from_cols(DVec3::new(a[0], a[1], a[2]), DVec3::new(a[1], a[3], a[4]), DVec3::new(a[2], a[4], a[5]))
    }
    fn error(&self, p: DVec3) -> f64 {
        (p.dot(self.matriz() * p) + 2.0 * self.b.dot(p) + self.c).max(0.0)
    }
}

#[derive(Clone, Copy, PartialEq)]
struct Coste(f64);
impl Eq for Coste {}
impl PartialOrd for Coste {
    fn partial_cmp(&self, o: &Self) -> Option<std::cmp::Ordering> {
        Some(self.cmp(o))
    }
}
impl Ord for Coste {
    fn cmp(&self, o: &Self) -> std::cmp::Ordering {
        self.0.total_cmp(&o.0)
    }
}

/// Punto del triángulo más cercano a `p`, en coordenadas baricéntricas (Ericson, «Real-Time Collision Detection», 5.1.5).
fn baricentricas(p: Vec3, a: Vec3, b: Vec3, c: Vec3) -> [f32; 3] {
    let (ab, ac, ap) = (b - a, c - a, p - a);
    let (d1, d2) = (ab.dot(ap), ac.dot(ap));
    if d1 <= 0.0 && d2 <= 0.0 {
        return [1.0, 0.0, 0.0];
    }
    let bp = p - b;
    let (d3, d4) = (ab.dot(bp), ac.dot(bp));
    if d3 >= 0.0 && d4 <= d3 {
        return [0.0, 1.0, 0.0];
    }
    let vc = d1 * d4 - d3 * d2;
    if vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0 {
        let v = d1 / (d1 - d3).max(1e-30);
        return [1.0 - v, v, 0.0];
    }
    let cp = p - c;
    let (d5, d6) = (ab.dot(cp), ac.dot(cp));
    if d6 >= 0.0 && d5 <= d6 {
        return [0.0, 0.0, 1.0];
    }
    let vb = d5 * d2 - d1 * d6;
    if vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0 {
        let w = d2 / (d2 - d6).max(1e-30);
        return [1.0 - w, 0.0, w];
    }
    let va = d3 * d6 - d5 * d4;
    if va <= 0.0 && d4 - d3 >= 0.0 && d5 - d6 >= 0.0 {
        let w = (d4 - d3) / ((d4 - d3) + (d5 - d6)).max(1e-30);
        return [0.0, 1.0 - w, w];
    }
    let s = 1.0 / (va + vb + vc).max(1e-30);
    [va * s, vb * s, vc * s]
}

/// Un vértice del original, y el triángulo que lo cubre ahora.
#[derive(Clone, Copy)]
struct Punto {
    p: Vec3,
    c: Vec3,
    tol: f32,
    tri: u32,
}

/// Malla con lo que hace falta para seguir reduciéndola.
#[derive(Default)]
struct Pieza {
    pos: Vec<Vec3>,
    col: Vec<Vec3>,
    q: Vec<Cuadrica>,
    borde: Vec<bool>,
    fijo: Vec<bool>,
    tri: Vec<[u32; 3]>,
    puntos: Vec<Punto>,
}

struct Malla {
    pos: Vec<Vec3>,
    col: Vec<Vec3>,
    q: Vec<Cuadrica>,
    tri: Vec<[u32; 3]>,
    vivo: Vec<bool>,
    de: Vec<Vec<u32>>,
    fijo: Vec<bool>,
    borde: Vec<bool>,
    version: Vec<u32>,
    // Puntos apuntados en cada triángulo: lista enlazada.
    cabeza: Vec<u32>,
    siguiente: Vec<u32>,
    puntos_de: Vec<Punto>,
    err: f32,
    color2: f32,
    // Memoria reutilizada en cada intento.
    puntos: Vec<u32>,
    reparto: Vec<u32>,
    nuevos: Vec<(u32, [Vec3; 3], [Vec3; 3])>,
}

impl Malla {
    fn vecinos(&self, v: u32, out: &mut Vec<u32>) {
        out.clear();
        for &t in &self.de[v as usize] {
            out.extend(self.tri[t as usize].iter().filter(|&&x| x != v));
        }
        out.sort_unstable();
        out.dedup();
    }

    /// Dónde poner el vértice que sustituye a la arista, y su coste.
    fn propuesta(&self, a: u32, b: u32) -> (f64, Vec3, Vec3) {
        let (ia, ib) = (a as usize, b as usize);
        let (pa, pb) = (self.pos[ia].as_dvec3(), self.pos[ib].as_dvec3());
        let q = self.q[ia].mas(&self.q[ib]);
        let medio = (pa + pb) * 0.5;
        // Mínimo de la cuádrica, atado un poco al punto medio: en un plano o un canto recto el mínimo no es único.
        let e = 1e-3 * (q.a[0] + q.a[3] + q.a[5]) / 3.0 + 1e-18;
        let m = q.matriz() + DMat3::from_diagonal(DVec3::splat(e));
        let mut mejor = (f64::MAX, pa);
        for (p, extra) in [(pa, 0.0), (pb, 0.0), (m.inverse() * (medio * e - q.b), 1e-12)] {
            // El óptimo no puede alejarse de la arista.
            if !p.is_finite() || p.distance_squared(medio) > 4.0 * pa.distance_squared(pb) {
                continue;
            }
            let c = q.error(p) / q.w.max(1e-18) + extra;
            if c < mejor.0 {
                mejor = (c, p);
            }
        }
        let l2 = pa.distance_squared(pb);
        let t = if l2 > 0.0 { ((mejor.1 - pa).dot(pb - pa) / l2).clamp(0.0, 1.0) } else { 0.0 };
        let color = self.col[ia].lerp(self.col[ib], t as f32);
        let mut coste = mejor.0 + 1e-4 * l2;
        if self.color2.is_finite() {
            coste += (self.col[ia].distance_squared(self.col[ib]) / self.color2 * self.err * self.err * 0.25) as f64;
        }
        (coste, mejor.1.as_vec3(), color)
    }

    /// Colapsa a–b en `p` si se conservan la topología, la orientación, la distancia y el color.
    fn colapsar(&mut self, a: u32, b: u32, p: Vec3, color: Vec3, va: &mut Vec<u32>, vb: &mut Vec<u32>) -> bool {
        let (ia, ib) = (a as usize, b as usize);
        let comunes = self.de[ia].iter().filter(|&&t| self.tri[t as usize].contains(&b)).count();
        if comunes == 0 || comunes > 2 || (comunes == 2 && self.borde[ia] && self.borde[ib]) {
            return false;
        }
        self.vecinos(a, va);
        self.vecinos(b, vb);
        if va.iter().filter(|x| vb.binary_search(x).is_ok()).count() != comunes || self.de[ia].len() + self.de[ib].len() == 2 * comunes {
            return false;
        }
        self.nuevos.clear();
        self.puntos.clear();
        for (v, otro) in [(a, b), (b, a)] {
            for &t in &self.de[v as usize] {
                let tri = self.tri[t as usize];
                let comun = tri.contains(&otro);
                if !comun || v == a {
                    let mut k = self.cabeza[t as usize];
                    while k != NADA {
                        self.puntos.push(k);
                        k = self.siguiente[k as usize];
                    }
                }
                if comun {
                    continue;
                }
                let viejo = tri.map(|i| self.pos[i as usize]);
                let nuevo: [Vec3; 3] = std::array::from_fn(|k| if tri[k] == v { p } else { viejo[k] });
                let (n0, n1) = ((viejo[1] - viejo[0]).cross(viejo[2] - viejo[0]), (nuevo[1] - nuevo[0]).cross(nuevo[2] - nuevo[0]));
                let largo2 = |t: &[Vec3; 3]| t[0].distance_squared(t[1]).max(t[1].distance_squared(t[2])).max(t[2].distance_squared(t[0]));
                // Forma: altura / lado mayor. Se rechazan las agujas salvo que ya lo fueran.
                let (f0, f1) = (n0.length() / largo2(&viejo).max(1e-20), n1.length() / largo2(&nuevo).max(1e-20));
                if f1 < 0.03 && f1 < f0 || f1 < 1e-4 || f0 > 1e-3 && n0.dot(n1) < 0.3 * n0.length() * n1.length() {
                    return false;
                }
                let c = std::array::from_fn(|k| if tri[k] == v { color } else { self.col[tri[k] as usize] });
                self.nuevos.push((t, nuevo, c));
            }
        }
        // Cada punto apuntado pasa al triángulo nuevo más cercano.
        self.reparto.clear();
        let casi = 1e-4 * self.err * self.err;
        let mut suma = [(0f32, 0u32); 64];
        for &k in &self.puntos {
            let pt = self.puntos_de[k as usize];
            let q = pt.p;
            let mut mejor = (f32::MAX, 0usize, [0f32; 3]);
            for (i, (_, t, _)) in self.nuevos.iter().enumerate() {
                let w = baricentricas(q, t[0], t[1], t[2]);
                let d = (t[0] * w[0] + t[1] * w[1] + t[2] * w[2]).distance_squared(q);
                if d < mejor.0 {
                    mejor = (d, i, w);
                    if d < casi {
                        break; // dentro del triángulo, a efectos prácticos
                    }
                }
            }
            if mejor.0 > pt.tol * pt.tol {
                return false;
            }
            if self.color2.is_finite() && mejor.1 < 64 {
                let (c, w) = (&self.nuevos[mejor.1].2, mejor.2);
                let s = &mut suma[mejor.1];
                s.0 += (c[0] * w[0] + c[1] * w[1] + c[2] * w[2]).distance_squared(pt.c) / 3.0;
                s.1 += 1;
            }
            self.reparto.push(mejor.1 as u32);
        }
        if suma.iter().any(|s| s.0 > self.color2 * s.1 as f32) {
            return false;
        }

        // Aceptado: b desaparece y a se mueve.
        for v in [ia, ib] {
            for k in 0..self.de[v].len() {
                self.cabeza[self.de[v][k] as usize] = NADA;
            }
        }
        let mut cuenta = [0u32; 64];
        for r in &self.reparto {
            cuenta[(*r as usize).min(63)] += 1;
        }
        let mut turno = [0u32; 64];
        for (&k, &r) in self.puntos.iter().zip(&self.reparto) {
            let h = (r as usize).min(63);
            turno[h] += 1;
            if cuenta[h] as usize > MAX_PUNTOS && turno[h] % 2 == 0 && self.puntos_de[k as usize].tol <= self.err {
                continue;
            }
            let t = self.nuevos[r as usize].0 as usize;
            self.siguiente[k as usize] = self.cabeza[t];
            self.cabeza[t] = k;
        }
        let de_b = std::mem::take(&mut self.de[ib]);
        for &t in &de_b {
            let tri = self.tri[t as usize];
            if tri.contains(&a) {
                self.vivo[t as usize] = false;
                for v in tri {
                    if v != b {
                        self.de[v as usize].retain(|&x| x != t);
                    }
                }
            } else {
                for v in &mut self.tri[t as usize] {
                    if *v == b {
                        *v = a;
                    }
                }
                self.de[ia].push(t);
            }
        }
        self.pos[ia] = p;
        self.col[ia] = color;
        self.q[ia] = self.q[ia].mas(&self.q[ib]);
        self.borde[ia] |= self.borde[ib];
        self.version[ia] += 1;
        self.version[ib] = NADA;
        true
    }
}

/// Reduce cada trozo por su cuenta, en paralelo, con el contorno fijo. Las costuras las quita la pasada global posterior.
/// Los puntos apuntados viajan con cada trozo, así que el error se sigue midiendo contra la malla original.
fn por_trozos(p: Pieza, err: f32, color: f32, objetivo: usize) -> Pieza {
    let centro: Vec<Vec3> = p.tri.iter().map(|t| t.iter().map(|&v| p.pos[v as usize]).sum::<Vec3>()).collect();
    let mut ids: Vec<u32> = (0..p.tri.len() as u32).collect();
    let mut grupos: Vec<&mut [u32]> = Vec::new();
    let mut pila = vec![&mut ids[..]];
    while let Some(g) = pila.pop() {
        if g.len() <= TROZO {
            grupos.push(g);
            continue;
        }
        let (lo, hi) = g.iter().fold((Vec3::MAX, Vec3::MIN), |(l, h), &t| (l.min(centro[t as usize]), h.max(centro[t as usize])));
        let eje = (hi - lo).max_position();
        let m = g.len() / 2;
        g.select_nth_unstable_by(m, |&a, &b| centro[a as usize][eje].total_cmp(&centro[b as usize][eje]).then(a.cmp(&b)));
        let (a, b) = g.split_at_mut(m);
        pila.push(a);
        pila.push(b);
    }
    // Vértices de más de un trozo: fijos.
    let (mut dueno, mut frontera, mut grupo_de) = (vec![NADA; p.pos.len()], vec![false; p.pos.len()], vec![(0u32, 0u32); p.tri.len()]);
    for (g, ts) in grupos.iter().enumerate() {
        for (i, &t) in ts.iter().enumerate() {
            grupo_de[t as usize] = (g as u32, i as u32);
            for v in p.tri[t as usize] {
                let d = &mut dueno[v as usize];
                if *d == NADA {
                    *d = g as u32;
                } else if *d != g as u32 {
                    frontera[v as usize] = true;
                }
            }
        }
    }
    let mut pts: Vec<Vec<Punto>> = vec![Vec::new(); grupos.len()];
    for q in &p.puntos {
        let (g, t) = grupo_de[q.tri as usize];
        pts[g as usize].push(Punto { tri: t, ..*q });
    }
    let total = p.tri.len();
    let hechos: Vec<(Pieza, Vec<u32>)> = grupos.par_iter().zip(pts).map(|(ts, puntos)| {
        let mut local: FxHashMap<u32, u32> = FxHashMap::default();
        let mut global = Vec::new();
        let mut s = Pieza { puntos, ..Default::default() };
        for &t in ts.iter() {
            s.tri.push(p.tri[t as usize].map(|v| *local.entry(v).or_insert_with(|| {
                let i = v as usize;
                s.pos.push(p.pos[i]);
                s.col.push(p.col[i]);
                s.q.push(p.q[i]);
                s.borde.push(p.borde[i]);
                s.fijo.push(p.fijo[i] || frontera[i]);
                global.push(v);
                global.len() as u32 - 1
            })));
        }
        // Con objetivo de triángulos, aquí se queda algo largo: el reparto fino lo decide la pasada global.
        let (s, de) = reducir(s, err, color, objetivo * 2 * ts.len() / total);
        let de = de.into_iter().map(|i| global[i as usize]).collect();
        (s, de)
    }).collect();
    let mut out = Pieza::default();
    let mut costura: FxHashMap<u32, u32> = FxHashMap::default();
    for (s, de) in hechos {
        let base_t = out.tri.len() as u32;
        let id: Vec<u32> = de.iter().enumerate().map(|(i, &v)| {
            let mut nuevo = || {
                out.pos.push(s.pos[i]);
                out.col.push(s.col[i]);
                out.q.push(s.q[i]);
                out.borde.push(s.borde[i]);
                out.fijo.push(p.fijo[v as usize]);
                out.pos.len() as u32 - 1
            };
            if frontera[v as usize] { *costura.entry(v).or_insert_with(nuevo) } else { nuevo() }
        }).collect();
        out.tri.extend(s.tri.iter().map(|t| t.map(|v| id[v as usize])));
        out.puntos.extend(s.puntos.iter().map(|q| Punto { tri: q.tri + base_t, ..*q }));
    }
    out
}

/// Colapsa mientras quepa en el error. Devuelve lo que queda y, por vértice, cuál era en la entrada.
fn reducir(p: Pieza, err: f32, color: f32, objetivo: usize) -> (Pieza, Vec<u32>) {
    let n = p.pos.len();
    let mut de: Vec<Vec<u32>> = vec![Vec::new(); n];
    let mut unicas: Vec<(u32, u32)> = Vec::with_capacity(p.tri.len() * 3);
    for (i, t) in p.tri.iter().enumerate() {
        for k in 0..3 {
            de[t[k] as usize].push(i as u32);
            let (a, b) = (t[k], t[(k + 1) % 3]);
            unicas.push((a.min(b), a.max(b)));
        }
    }
    unicas.par_sort_unstable();
    unicas.dedup();
    let mut cabeza = vec![NADA; p.tri.len()];
    let siguiente = p.puntos.iter().enumerate().map(|(i, q)| std::mem::replace(&mut cabeza[q.tri as usize], i as u32)).collect();
    let mut vivos = p.tri.len();
    let mut m = Malla {
        vivo: vec![true; p.tri.len()], pos: p.pos, col: p.col, q: p.q, tri: p.tri, de, fijo: p.fijo, borde: p.borde, version: vec![0; n], cabeza, siguiente,
        puntos_de: p.puntos, err, color2: if color < 0.0 { f32::INFINITY } else { color * color },
        puntos: Vec::new(), reparto: Vec::new(), nuevos: Vec::new(),
    };
    let max = (err * err) as f64;
    let mut cola: BinaryHeap<Reverse<(Coste, u32, u32, u32, u32)>> = unicas.into_par_iter().filter_map(|(a, b)| {
        (!m.fijo[a as usize] && !m.fijo[b as usize]).then(|| Reverse((Coste(m.propuesta(a, b).0), a, b, 0, 0)))
    }).collect::<Vec<_>>().into();
    let (mut va, mut vb) = (Vec::new(), Vec::new());
    while let Some(Reverse((_, a, b, ka, kb))) = cola.pop() {
        if objetivo > 0 && vivos <= objetivo {
            break;
        }
        if m.version[a as usize] != ka || m.version[b as usize] != kb {
            continue;
        }
        let (_, p, c) = m.propuesta(a, b);
        let q = m.q[a as usize].mas(&m.q[b as usize]);
        if !m.borde[a as usize] && !m.borde[b as usize] && q.error(p.as_dvec3()) / q.w.max(1e-18) > max {
            continue;
        }
        let antes = m.de[a as usize].len() + m.de[b as usize].len();
        if !m.colapsar(a, b, p, c, &mut va, &mut vb) {
            continue;
        }
        vivos -= (antes - m.de[a as usize].len()) / 2;
        m.vecinos(a, &mut va);
        for &v in &va {
            if !m.fijo[v as usize] {
                cola.push(Reverse((Coste(m.propuesta(a, v).0), a, v, m.version[a as usize], m.version[v as usize])));
            }
        }
    }

    let mut id = vec![NADA; n];
    let (mut out, mut origen) = (Pieza::default(), Vec::new());
    for t in (0..m.tri.len()).filter(|&t| m.vivo[t]) {
        for v in m.tri[t] {
            let i = v as usize;
            if id[i] == NADA {
                id[i] = origen.len() as u32;
                origen.push(v);
                out.pos.push(m.pos[i]);
                out.col.push(m.col[i]);
                out.q.push(m.q[i]);
                out.borde.push(m.borde[i]);
                out.fijo.push(m.fijo[i]);
            }
        }
        let mut k = m.cabeza[t];
        while k != NADA {
            out.puntos.push(Punto { tri: out.tri.len() as u32, ..m.puntos_de[k as usize] });
            k = m.siguiente[k as usize];
        }
        out.tri.push(m.tri[t].map(|v| id[v as usize]));
    }
    (out, origen)
}

pub fn simplificar(mesh: &Mesh, params: ParamsLigera) -> Mesh {
    if mesh.indices.is_empty() {
        return mesh.clone();
    }
    let n = mesh.positions.len();
    let pos: Vec<Vec3> = mesh.positions.iter().map(|p| Vec3::from(*p)).collect();
    let col: Vec<Vec3> = (0..n).map(|i| mesh.colors.get(i).map_or(Vec3::splat(200.0), |c| Vec3::new(c[0] as f32, c[1] as f32, c[2] as f32))).collect();
    let err = if params.error_max > 0.0 { params.error_max } else { 0.001 };
    let color = if params.color_max == 0.0 { 12.0 } else { params.color_max };
    let tri: Vec<[u32; 3]> = mesh.indices.chunks_exact(3).map(|t| [t[0], t[1], t[2]]).filter(|t| t[0] != t[1] && t[1] != t[2] && t[0] != t[2]).collect();

    let mut q = vec![Cuadrica::default(); n];
    let mut cubre = vec![NADA; n];
    let mut aristas: Vec<(u64, u32)> = Vec::with_capacity(tri.len() * 3);
    for (i, t) in tri.iter().enumerate() {
        let [a, b, c] = t.map(|v| pos[v as usize].as_dvec3());
        let nn = (b - a).cross(c - a);
        let k = Cuadrica::plano(nn.normalize_or_zero(), a, nn.length() * 0.5);
        for &v in t {
            cubre[v as usize] = i as u32;
            q[v as usize] = q[v as usize].mas(&k);
        }
        for k in 0..3 {
            let (x, y) = (t[k].min(t[(k + 1) % 3]), t[k].max(t[(k + 1) % 3]));
            aristas.push(((x as u64) << 32 | y as u64, i as u32));
        }
    }
    aristas.par_sort_unstable();
    let (mut borde, mut fijo) = (vec![false; n], vec![false; n]);
    for g in aristas.chunk_by(|a, b| a.0 == b.0) {
        let (ix, iy) = ((g[0].0 >> 32) as usize, g[0].0 as u32 as usize);
        if g.len() == 1 {
            // Borde abierto: plano perpendicular a la cara, para que el contorno no se encoja.
            let [a, b, c] = tri[g[0].1 as usize].map(|v| pos[v as usize].as_dvec3());
            let (px, py) = (pos[ix].as_dvec3(), pos[iy].as_dvec3());
            let m = (py - px).cross((b - a).cross(c - a)).normalize_or_zero();
            let mut k = Cuadrica::plano(m, px, px.distance_squared(py));
            k.w = 0.0;
            for v in [ix, iy] {
                borde[v] = true;
                q[v] = q[v].mas(&k);
            }
        } else if g.len() > 2 {
            fijo[ix] = true;
            fijo[iy] = true;
        }
    }
    drop(aristas);
    let tol_borde = err.max(0.5 * arista_media(mesh));
    let puntos = (0..n).filter(|&i| cubre[i] != NADA).map(|i| Punto { p: pos[i], c: col[i], tol: if borde[i] { tol_borde } else { err }, tri: cubre[i] }).collect();
    let mut p = Pieza { pos, col, q, borde, fijo, tri, puntos };
    if p.tri.len() > 2 * TROZO {
        p = por_trozos(p, err, color, params.triangulos as usize);
    }
    let p = reducir(p, err, color, params.triangulos as usize).0;
    let mut out = Mesh {
        positions: p.pos.iter().map(|p| p.to_array()).collect(),
        normals: Vec::new(),
        colors: p.col.iter().map(|c| c.to_array().map(|x| x.round().clamp(0.0, 255.0) as u8)).collect(),
        indices: p.tri.into_iter().flatten().collect(),
    };
    if params.angulo_canto > 0.0 {
        partir_cantos(&mut out, params.angulo_canto);
    }
    out.recompute_normals();
    out
}

/// Duplica los vértices de los cantos de más de `grados`. Sin esto, la normal media del canto hace que una cara plana de
/// triángulos grandes se vea sombreada como si fuera curva.
pub fn partir_cantos(m: &mut Mesh, grados: f32) {
    let cos = grados.to_radians().cos();
    let p = |i: u32| Vec3::from(m.positions[i as usize]);
    let nor: Vec<Vec3> = m.indices.chunks_exact(3).map(|t| (p(t[1]) - p(t[0])).cross(p(t[2]) - p(t[0])).normalize_or_zero()).collect();
    // Cada esquina de triángulo empieza sola; se juntan a través de las aristas lisas.
    let mut padre: Vec<u32> = (0..m.indices.len() as u32).collect();
    fn raiz(p: &mut [u32], mut i: u32) -> u32 {
        while p[i as usize] != i {
            p[i as usize] = p[p[i as usize] as usize];
            i = p[i as usize];
        }
        i
    }
    let mut arista: FxHashMap<(u32, u32), (usize, u32, u32)> = FxHashMap::default();
    for t in 0..nor.len() {
        for k in 0..3 {
            let (c0, c1) = ((3 * t + k) as u32, (3 * t + (k + 1) % 3) as u32);
            let (a, b) = (m.indices[c0 as usize], m.indices[c1 as usize]);
            let (key, ca, cb) = if a < b { ((a, b), c0, c1) } else { ((b, a), c1, c0) };
            if let Some(&(o, oa, ob)) = arista.get(&key) {
                if nor[t].dot(nor[o]) > cos {
                    for (x, y) in [(ca, oa), (cb, ob)] {
                        let (x, y) = (raiz(&mut padre, x), raiz(&mut padre, y));
                        padre[x as usize] = y;
                    }
                }
            } else {
                arista.insert(key, (t, ca, cb));
            }
        }
    }
    let mut dueno: Vec<u32> = vec![NADA; m.positions.len()]; // raíz que se queda el vértice original
    let mut copia: FxHashMap<u32, u32> = FxHashMap::default();
    for c in 0..m.indices.len() {
        let (r, v) = (raiz(&mut padre, c as u32), m.indices[c] as usize);
        if dueno[v] == NADA {
            dueno[v] = r;
        }
        if dueno[v] != r {
            m.indices[c] = *copia.entry(r).or_insert_with(|| {
                m.positions.push(m.positions[v]);
                m.colors.push(m.colors[v]);
                m.positions.len() as u32 - 1
            });
        }
    }
}

/// Copia ligera de la malla. Conviene llamar antes a `esc_mesh_aplanar`. Se libera con `esc_mesh_free`.
///
/// # Safety
/// `m` válido.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_mesh_aligerar(m: *const crate::ffi::EscMesh, params: ParamsLigera) -> *mut crate::ffi::EscMesh {
    let Some(mesh) = (unsafe { leer(m) }) else { return std::ptr::null_mut() };
    entregar(&simplificar(&mesh, params))
}
