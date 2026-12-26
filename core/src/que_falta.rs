//! «Qué falta»: mientras se escanea, dónde hay que añadir datos y desde dónde mirarlo.
//!
//! El TSDF no guarda qué espacio vacío se ha observado, así que lo que falta se deduce de la superficie, de dos maneras:
//! - **Bordes.** Una superficie bien vista se cierra. Si un borde de la malla rodea un hueco (la malla queda por fuera), falta un
//!   trozo; si es la malla la que queda por dentro, es el final de lo escaneado, como el borde de un suelo.
//! - **Espaldas.** Se mira el objeto desde fuera en 28 direcciones. Si lo primero que aparece es una superficie vista por detrás,
//!   delante de ella falta algo. Sirve cuando el hueco no lo rodea ningún borde: un lado entero sin ver.
//!
//! Se trabaja con elementos de superficie de 2 vóxeles, guardados por bloque y rehechos solo donde cambia el volumen.
//! La vertical es +Y, como en ARKit.

use crate::ffi::EscScanner;
use crate::linalg::symmetric_eigen3;
use crate::surface_nets::{AXES, CORNERS, Cells, Neighborhood, Signs, cells_of, vertex};
use crate::tsdf::{BLOCK, TsdfVolume, WEIGHT_SCALE, local_index};
use glam::{IVec3, Mat3, Mat4, Vec2, Vec3};
use rayon::prelude::*;
use rustc_hash::FxHashMap;

pub const MAX_ZONES: usize = 5;
/// Zonas menores que esto (diámetro, m) no se avisan: al tamaño del ruido del LiDAR todo son huecos.
const MIN_SIZE: f32 = 0.04;

#[repr(u32)]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Reason {
    /// No hay superficie.
    Missing = 1,
    /// Pocas medidas.
    FewViews = 2,
    /// Solo visto de lejos.
    Far = 3,
    /// Solo visto de refilón.
    Grazing = 4,
    /// El resultado no se parece a las fotos (zonas_error.rs).
    Wrong = 5,
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct Zone {
    pub center: [f32; 3],
    /// Hacia fuera de la superficie que falta o que hay que mejorar.
    pub normal: [f32; 3],
    /// Desde dónde mirar: a unos 45 cm y nunca desde debajo del suelo.
    pub eye: [f32; 3],
    /// Diámetro aproximado (m).
    pub size: f32,
    pub reason: Reason,
}

#[derive(Clone, Copy, Debug)]
pub struct Options {
    /// Punto de interés: el objeto es lo que haya ahí por encima del suelo.
    pub center: Vec3,
    pub radius: f32,
    pub min_weight: f32,
    /// Bloques que se resumen como mucho en esta llamada, los cercanos primero. 0 = todos.
    pub max_blocks: usize,
}

impl Default for Options {
    fn default() -> Self {
        Self { center: Vec3::ZERO, radius: 1.0, min_weight: 0.5, max_blocks: 1000 }
    }
}

/// Trozo de superficie de unos 2×2 vóxeles.
#[derive(Clone, Copy)]
struct Elem {
    p: Vec3,
    n: Vec3,
    weight: f32,
    /// Celda de 2 vóxeles dentro del bloque.
    cell: u8,
    /// Mejor ángulo (coseno) y distancia desde los que se ha visto.
    cos: f32,
    near: f32,
}

/// Arista del borde de la malla, con la malla a su izquierda.
#[derive(Clone, Copy)]
struct Edge {
    ids: [IVec3; 2],
    p: [Vec3; 2],
    n: Vec3,
}

#[derive(Default, Clone)]
struct Summary {
    elems: Vec<Elem>,
    edges: Vec<Edge>,
}

#[derive(Default)]
pub struct Missing {
    volume: u64,
    seen: u64,
    signs: Vec<Signs>,
    dirty: Vec<bool>,
    /// Cambió estando lejos: se mira si algún día queda cerca.
    later: Vec<bool>,
    blocks: Vec<Summary>,
    pub zones: Vec<Zone>,
    /// Parte del objeto ya escaneada (0–1), sin contar la base. Negativo si no se distingue un objeto (p. ej. una habitación).
    pub covered: f32,
    /// Bloques por resumir.
    pub pending: usize,
}

impl Missing {
    /// `camera`: pose actual cámara→mundo (OpenCV); se apunta qué ve y desde dónde. Llamar una vez por segundo.
    pub fn update(&mut self, vol: &TsdfVolume, camera: Option<Mat4>, o: &Options) {
        self.refresh(vol, o);
        let r2 = (o.radius + vol.block_size_m()).powi(2);
        let near: Vec<usize> = (0..vol.blocks.len()).filter(|&i| !self.blocks[i].elems.is_empty() && block_center(vol, i).distance_squared(o.center) < r2).collect();
        if let Some(cam) = camera {
            self.note_view(&near, cam);
        }
        let elems: Vec<Elem> = near.iter().flat_map(|&i| &self.blocks[i].elems).filter(|e| e.p.distance(o.center) < o.radius).copied().collect();
        let edges: Vec<Edge> = near.iter().flat_map(|&i| &self.blocks[i].edges).copied().collect();
        let spacing = 2.0 * vol.params.voxel_size;
        let floor = floor_height(&elems, spacing);
        let object = find_object(&elems, floor, spacing, o);

        let (mut zones, lost) = holes(&edges, o, floor, object.as_deref(), &elems, spacing);
        self.covered = -1.0;
        if let Some(ids) = &object {
            let own: Vec<Elem> = ids.iter().map(|&i| elems[i as usize]).collect();
            let area = own.len() as f32 * spacing * spacing;
            let (backs, seen) = from_outside(&own, spacing, floor);
            let lost = lost.max(backs.iter().map(|z| z.0).sum());
            zones.extend(backs);
            // Por un hueco de un balde se ve la pared de enfrente, que mira hacia fuera y parece buena: cuenta también lo rodeado.
            self.covered = seen.min(area / (area + lost));
            zones.extend(weak(&own, spacing, floor));
        } else {
            zones.extend(weak(&elems, spacing, floor));
        }
        // Lo que falta, antes que lo mejorable; dentro de eso, lo grande. Sin avisar dos veces del mismo sitio.
        zones.sort_by(|a, b| (a.1.reason != Reason::Missing).cmp(&(b.1.reason != Reason::Missing)).then(b.0.total_cmp(&a.0)));
        self.zones.clear();
        for (_, z) in zones {
            let c = Vec3::from(z.center);
            if self.zones.len() < MAX_ZONES && self.zones.iter().all(|k| Vec3::from(k.center).distance(c) > 0.5 * (k.size + z.size).max(0.1)) {
                self.zones.push(z);
            }
        }
    }

    /// Rehace el resumen de los bloques cambiados que caen cerca.
    fn refresh(&mut self, vol: &TsdfVolume, o: &Options) {
        if self.volume != vol.id {
            *self = Self { volume: vol.id, ..Self::default() };
        }
        let n = vol.blocks.len();
        let min_weight = (o.min_weight.max(1e-6) * WEIGHT_SCALE).ceil() as u32;
        self.later.resize(n, true);
        let r = o.radius + 3.0 * vol.block_size_m();
        let mut changed: Vec<usize> = (0..n).filter(|&i| self.later[i] || vol.stamps[i] > self.seen).collect();
        changed.retain(|&i| {
            self.later[i] = block_center(vol, i).distance(o.center) > r;
            !self.later[i]
        });
        self.seen = vol.changes;
        self.signs.resize(n, Signs { seen: [0; 8], positive: [0; 8] });
        self.dirty.resize(n, false);
        self.blocks.resize(n, Summary::default());
        let signs: Vec<Signs> = changed.par_iter().with_min_len(64).map(|&i| Signs::new(&vol.blocks[i], min_weight)).collect();
        for (&i, s) in changed.iter().zip(signs) {
            self.signs[i] = s;
        }
        // Un vóxel influye en las celdas del bloque anterior, y estas en los bordes del siguiente.
        let around: Vec<u32> = changed.par_iter().with_min_len(64).flat_map_iter(|&i| {
            let b = vol.coords[i];
            (0..27).filter_map(move |k| vol.index.get(&(b + IVec3::new(k % 3 - 1, k / 3 % 3 - 1, k / 9 - 1))).copied())
        }).collect();
        around.into_iter().for_each(|i| self.dirty[i as usize] = true);

        let r = o.radius + vol.block_size_m();
        let mut todo: Vec<(f32, usize)> = (0..n).filter(|&i| self.dirty[i]).map(|i| (block_center(vol, i).distance(o.center), i)).filter(|x| x.0 < r).collect();
        self.pending = 0;
        if o.max_blocks > 0 && todo.len() > o.max_blocks {
            todo.select_nth_unstable_by(o.max_blocks, |a, b| a.0.total_cmp(&b.0));
            self.pending = todo.len() - o.max_blocks;
            todo.truncate(o.max_blocks);
        }
        let (signs, old) = (&self.signs, &self.blocks);
        let made: Vec<Summary> = todo.par_iter().with_min_len(16).map(|&(_, i)| summarize(vol, signs, i, &old[i])).collect();
        for ((_, i), s) in todo.into_iter().zip(made) {
            self.blocks[i] = s;
            self.dirty[i] = false;
        }
    }

    /// Apunta desde dónde se ve cada elemento ahora. Sin comprobar si algo lo tapa: basta con que mire hacia la cámara.
    fn note_view(&mut self, near: &[usize], cam: Mat4) {
        let (eye, front) = (cam.w_axis.truncate(), cam.z_axis.truncate().normalize_or_zero());
        for &i in near {
            for e in &mut self.blocks[i].elems {
                let d = eye - e.p;
                let l = d.length().max(1e-3);
                // Dentro de un cono de 30°, que es lo que cubre el LiDAR en vertical.
                if d.dot(front) / l < -0.866 {
                    let cos = e.n.dot(d) / l;
                    if cos > 0.0 {
                        e.cos = e.cos.max(cos);
                        e.near = e.near.min(l);
                    }
                }
            }
        }
    }
}

fn block_center(vol: &TsdfVolume, i: usize) -> Vec3 {
    (vol.coords[i].as_vec3() + 0.5) * vol.block_size_m()
}

fn summarize(vol: &TsdfVolume, signs: &[Signs], i: usize, old: &Summary) -> Summary {
    let mut out = Summary::default();
    let own = &signs[i];
    if own.seen == [0; 8] {
        return out;
    }
    let b = vol.coords[i];
    let id = |c: IVec3| vol.index.get(&(b + c)).map_or(usize::MAX, |&k| k as usize);
    let cells = |c: IVec3| (id(c) != usize::MAX).then(|| cells_of(id(c) as u32, CORNERS.map(|k| signs.get(id(c + k))))).flatten();
    let vs = vol.params.voxel_size;
    let block = |c: IVec3| Neighborhood { blocks: CORNERS.map(|k| vol.blocks.get(id(c + k)).map(|b| &**b)) };
    let mine = cells(IVec3::ZERO);

    if let Some(c) = &mine {
        let nb = block(IVec3::ZERO);
        // Hasta dos caras por celda: las dos de una pared fina.
        let mut bins: [[(Vec3, Vec3, f32, f32); 2]; 64] = [[(Vec3::ZERO, Vec3::ZERO, 0.0, 0.0); 2]; 64];
        for l in c.each() {
            let (p, n, _) = vertex(&nb, l);
            let pair = &mut bins[((l.x >> 1) + (l.y >> 1) * 4 + (l.z >> 1) * 16) as usize];
            let side = (pair[0].3 > 0.0 && pair[0].1.dot(n) < 0.0) as usize;
            let s = &mut pair[side];
            s.0 += (l.as_vec3() + 0.5 + p) * vs;
            s.1 += n;
            s.2 += vol.blocks[i].weight(local_index(l.x, l.y, l.z));
            s.3 += 1.0;
        }
        let corner = (b * BLOCK).as_vec3() * vs;
        for (cell, s) in bins.iter().enumerate().flat_map(|(k, p)| p.iter().map(move |s| (k, s))).filter(|x| x.1.3 > 0.0) {
            let n = s.1.normalize_or_zero();
            // Lo que ya se sabía de cómo se ha visto este sitio.
            let before = old.elems.iter().find(|e| e.cell as usize == cell && e.n.dot(n) > 0.5);
            out.elems.push(Elem { p: corner + s.0 / s.3, n, weight: s.2 / s.3, cell: cell as u8, cos: before.map_or(0.0, |e| e.cos), near: before.map_or(f32::MAX, |e| e.near) });
        }
    }

    // Bordes: donde un quad no se puede formar porque le falta alguna celda. Los lados de los quads que faltan, al revés,
    // son el borde de los que sí están; los que comparten dos quads que faltan se anulan.
    let mut near: [Option<Option<Cells>>; 8] = std::array::from_fn(|_| None);
    near[0] = Some(mine);
    let mut has = |l: IVec3| {
        let k = (l.x < 0) as usize | ((l.y < 0) as usize) << 1 | ((l.z < 0) as usize) << 2;
        near[k].get_or_insert_with(|| cells(-CORNERS[k])).as_ref().is_some_and(|c| c.vertex(l & 7).is_some())
    };
    let mut sides: Vec<[IVec3; 2]> = Vec::new();
    for a in 0..3 {
        let next = signs.get(id(AXES[a]));
        // Cada plano z, desplazado un vóxel hacia +a.
        let shifted = |pick: fn(&Signs) -> &[u64; 8], z: usize| {
            let (m, n) = (pick(own), next.map_or(&[0; 8], pick));
            match a {
                0 => m[z] >> 1 & 0x7f7f_7f7f_7f7f_7f7f | (n[z] & 0x0101_0101_0101_0101) << 7,
                1 => m[z] >> 8 | n[z] << 56,
                _ => if z < 7 { m[z + 1] } else { n[0] },
            }
        };
        for z in 0..8usize {
            let positive = own.positive[z];
            let mut left = own.seen[z] & shifted(|s| &s.seen, z) & (positive ^ shifted(|s| &s.positive, z));
            while left != 0 {
                let k = left.trailing_zeros() as i32;
                left &= left - 1;
                let l = IVec3::new(k & 7, k >> 3, z as i32);
                let (e1, e2) = (AXES[(a + 1) % 3], AXES[(a + 2) % 3]);
                let ring = [l, l - e1, l - e1 - e2, l - e2];
                let ok = ring.map(&mut has);
                if ok == [true; 4] {
                    continue;
                }
                for j in 0..4 {
                    let (u, v) = (j, (j + 1) % 4);
                    if ok[u] && ok[v] {
                        // En `surface_nets::extract` el quad va en este orden si la esquina es negativa. Aquí, al revés.
                        sides.push(if positive >> k & 1 != 0 { [ring[u], ring[v]] } else { [ring[v], ring[u]] });
                    }
                }
            }
        }
    }
    for s in sides {
        let point = |l: IVec3| {
            let c = IVec3::new(l.x >> 3, l.y >> 3, l.z >> 3);
            let (p, n, _) = vertex(&block(c), l & 7);
            (((b * BLOCK + l).as_vec3() + 0.5 + p) * vs, n)
        };
        let (u, v) = (point(s[0]), point(s[1]));
        out.edges.push(Edge { ids: [b * BLOCK + s[0], b * BLOCK + s[1]], p: [u.0, v.0], n: (u.1 + v.1).normalize_or_zero() });
    }
    out
}

/// Altura con más superficie horizontal. `-inf` si no hay suelo a la vista.
fn floor_height(elems: &[Elem], spacing: f32) -> f32 {
    let mut bins: FxHashMap<i32, (u32, f32)> = FxHashMap::default();
    for e in elems.iter().filter(|e| e.n.y > 0.9) {
        let b = bins.entry((e.p.y / 0.015).floor() as i32).or_default();
        b.0 += 1;
        b.1 += e.p.y;
    }
    let at = |k: i32| bins.get(&k).copied().unwrap_or_default();
    let best = bins.keys().map(|&k| (at(k - 1).0 + at(k).0 + at(k + 1).0, k)).max();
    match best {
        Some((n, k)) if n as f32 * spacing * spacing > 0.03 => [k - 1, k, k + 1].map(|k| at(k).1).iter().sum::<f32>() / n as f32,
        _ => f32::NEG_INFINITY,
    }
}

/// Grupos de puntos conectados a menos de una celda de `size`.
fn clusters(points: impl Iterator<Item = Vec3>, size: f32) -> Vec<Vec<u32>> {
    let mut grid: FxHashMap<IVec3, Vec<u32>> = FxHashMap::default();
    for (i, p) in points.enumerate() {
        grid.entry((p / size).floor().as_ivec3()).or_default().push(i as u32);
    }
    let mut keys: Vec<IVec3> = grid.keys().copied().collect();
    keys.sort_unstable_by_key(|k| k.to_array());
    let mut out = Vec::new();
    for k in keys {
        let Some(first) = grid.remove(&k) else { continue };
        let (mut group, mut stack) = (first, vec![k]);
        while let Some(k) = stack.pop() {
            for j in 0..27 {
                let q = k + IVec3::new(j % 3 - 1, j / 3 % 3 - 1, j / 9 - 1);
                if let Some(more) = grid.remove(&q) {
                    group.extend(more);
                    stack.push(q);
                }
            }
        }
        out.push(group);
    }
    out
}

/// Lo que hay sobre el suelo en el punto de interés. `None` si llega a los límites de lo mirado: paredes, no un objeto.
fn find_object(elems: &[Elem], floor: f32, spacing: f32, o: &Options) -> Option<Vec<u32>> {
    let above: Vec<u32> = (0..elems.len() as u32).filter(|&i| elems[i as usize].p.y > floor + spacing.max(0.02)).collect();
    let p = |i: u32| elems[i as usize].p;
    let best = clusters(above.iter().map(|&i| p(i)), (1.5 * spacing).max(0.02)).into_iter()
        .map(|c| c.into_iter().map(|i| above[i as usize]).collect::<Vec<u32>>())
        .filter(|c| c.len() >= 30)
        .max_by(|a, b| {
            let score = |c: &[u32]| {
                let d = c.iter().map(|&i| p(i).distance(o.center)).fold(f32::MAX, f32::min);
                c.len() as f32 / (1.0 + (d / 0.15).powi(2))
            };
            score(a).total_cmp(&score(b))
        })?;
    let far = best.iter().filter(|&&i| p(i).distance(o.center) > 0.92 * o.radius).count();
    (far * 50 < best.len()).then_some(best)
}

fn zone(center: Vec3, normal: Vec3, area: f32, floor: f32, reason: Reason) -> (f32, Zone) {
    let normal = normal.normalize_or(Vec3::Y);
    // Desde abajo no se puede mirar: se busca el mismo lado, algo por encima.
    let look = Vec3::new(normal.x, normal.y.max(0.25), normal.z).normalize();
    let size = 2.0 * (area / std::f32::consts::PI).sqrt();
    let mut eye = center + look * (0.45 + 0.5 * size);
    eye.y = eye.y.max(floor + 0.1);
    (area, Zone { center: center.to_array(), normal: normal.to_array(), eye: eye.to_array(), size, reason })
}

/// Huecos rodeados por un borde de la malla, y superficie que les falta (m²). Con un objeto delante solo cuentan los suyos, no
/// los de alrededor.
fn holes(edges: &[Edge], o: &Options, floor: f32, object: Option<&[u32]>, elems: &[Elem], spacing: f32) -> (Vec<(f32, Zone)>, f32) {
    // Aristas opuestas: interior de la malla.
    let mut open: FxHashMap<[IVec3; 2], Vec<&Edge>> = FxHashMap::default();
    for e in edges {
        match open.get_mut(&[e.ids[1], e.ids[0]]).filter(|v| !v.is_empty()) {
            Some(v) => _ = v.pop(),
            None => open.entry(e.ids).or_default().push(e),
        }
    }
    let edges: Vec<&Edge> = open.into_values().flatten().collect();
    let mut id: FxHashMap<IVec3, u32> = FxHashMap::default();
    let mut parent: Vec<u32> = Vec::new();
    fn root(p: &mut [u32], mut i: u32) -> u32 {
        while p[i as usize] != i {
            p[i as usize] = p[p[i as usize] as usize];
            i = p[i as usize];
        }
        i
    }
    let ends: Vec<[u32; 2]> = edges.iter().map(|e| e.ids.map(|k| *id.entry(k).or_insert_with(|| {
        parent.push(parent.len() as u32);
        parent.len() as u32 - 1
    }))).collect();
    for [a, b] in &ends {
        let (a, b) = (root(&mut parent, *a), root(&mut parent, *b));
        parent[a as usize] = b;
    }
    let mut loops: FxHashMap<u32, Vec<&Edge>> = FxHashMap::default();
    for (e, [a, _]) in edges.iter().zip(&ends) {
        loops.entry(root(&mut parent, *a)).or_default().push(e);
    }
    let own: Option<rustc_hash::FxHashSet<IVec3>> = object.map(|ids| ids.iter().map(|&i| (elems[i as usize].p / (3.0 * spacing)).floor().as_ivec3()).collect());
    let middle = object.map(|ids| ids.iter().map(|&i| elems[i as usize].p).sum::<Vec3>() / ids.len() as f32);
    let (mut out, mut lost) = (Vec::new(), 0.0);
    let mut rest: Vec<&Edge> = Vec::new();
    let mut loops: Vec<Vec<&Edge>> = loops.into_values().collect();
    loops.sort_by_key(|l| l.iter().map(|e| e.ids[0].to_array()).min());
    for l in &loops {
        let length: f32 = l.iter().map(|e| e.p[0].distance(e.p[1])).sum();
        if length < 3.0 * MIN_SIZE {
            continue;
        }
        let c = l.iter().map(|e| (e.p[0] + e.p[1]) * 0.5 * e.p[0].distance(e.p[1])).sum::<Vec3>() / length;
        // Cortado por el límite de lo mirado: no se sabe si se cierra.
        let gap: Vec3 = l.iter().map(|e| e.p[1] - e.p[0]).sum();
        if gap.length() > 0.02 || l.iter().any(|e| e.p[0].distance(o.center) > o.radius) {
            continue;
        }
        if let Some(own) = &own {
            let on = l.iter().filter(|e| own.contains(&(e.p[0] / (3.0 * spacing)).floor().as_ivec3())).count();
            if on * 2 < l.len() {
                continue;
            }
        }
        // Hacia dónde sigue faltando la malla en cada arista: en un hueco, hacia el centro.
        let closing: f32 = l.iter().map(|e| {
            let d = e.p[1] - e.p[0];
            let away = d.cross(e.n).normalize_or_zero();
            away.dot(((e.p[0] + e.p[1]) * 0.5 - c).normalize_or_zero()) * d.length()
        }).sum::<f32>() / length;
        // Tamaño por la dispersión del borde, no por el área que encierra: en una pared fina, el borde de dentro y el de fuera
        // van en sentidos opuestos y se anulan. La dispersión de un círculo da justo su área.
        let mut cov = Mat3::ZERO;
        for e in l {
            let (d, w) = ((e.p[0] + e.p[1]) * 0.5 - c, e.p[0].distance(e.p[1]) / length);
            cov += Mat3::from_cols(d * d.x, d * d.y, d * d.z) * w;
        }
        let (var, axes) = symmetric_eigen3(cov);
        let area = std::f32::consts::TAU * (var.y.max(0.0) * var.z).sqrt();
        if closing > -0.35 {
            rest.extend(l);
        } else if 2.0 * (area / std::f32::consts::PI).sqrt() > MIN_SIZE {
            lost += area;
            // El lado de fuera: el que dicen las caras; si se anulan, el contrario al centro del objeto.
            let faces: Vec3 = l.iter().map(|e| e.n * e.p[0].distance(e.p[1]) / length).sum();
            let side = if faces.dot(axes.x_axis).abs() > 0.3 { faces } else { middle.map_or(Vec3::Y, |m| c - m) };
            out.push(zone(c, axes.x_axis * if axes.x_axis.dot(side) < 0.0 { -1.0 } else { 1.0 }, area, floor, Reason::Missing));
        }
    }
    if let (Some(own), Some(middle)) = (&own, middle) {
        for (c, n, area) in facing(&rest, own, middle, spacing) {
            // Le faltan las dos caras de la pared.
            lost += 2.0 * area;
            out.push(zone(c, n, area, floor, Reason::Missing));
        }
    }
    (out, lost)
}

/// Bordes enfrentados con vacío en medio. En una pared fina, cada corte del hueco es una rendija larga que va por una cara y
/// vuelve por la otra: ningún borde rodea el hueco, pero los dos cortes se miran. Devuelve centro, normal y área.
fn facing(edges: &[&Edge], own: &rustc_hash::FxHashSet<IVec3>, middle: Vec3, spacing: f32) -> Vec<(Vec3, Vec3, f32)> {
    // Trozos de borde de 2 elementos, con hacia dónde sigue faltando la malla.
    let mut nodes: FxHashMap<IVec3, (Vec3, Vec3, f32)> = FxHashMap::default();
    for e in edges {
        let (m, d) = ((e.p[0] + e.p[1]) * 0.5, e.p[1] - e.p[0]);
        let n = nodes.entry((m / (2.0 * spacing)).floor().as_ivec3()).or_default();
        *n = (n.0 + m * d.length(), n.1 + d.cross(e.n), n.2 + d.length());
    }
    let mut nodes: Vec<(Vec3, Vec3)> = nodes.into_values().filter(|n| n.2 > spacing && n.1.length() > 0.3 * n.2).map(|n| (n.0 / n.2, n.1.normalize())).collect();
    nodes.sort_by(|a, b| a.0.to_array().partial_cmp(&b.0.to_array()).unwrap());
    let empty = |p: Vec3| !own.contains(&(p / (3.0 * spacing)).floor().as_ivec3());
    let mut pairs: Vec<(Vec3, [Vec3; 2])> = Vec::new();
    for (i, a) in nodes.iter().enumerate() {
        for b in &nodes[i + 1..] {
            let d = b.0 - a.0;
            let l = d.length();
            if l > MIN_SIZE.max(4.0 * spacing) && l < 0.5 && a.1.dot(d) > 0.6 * l && b.1.dot(d) < -0.6 * l && [0.3, 0.5, 0.7].iter().all(|t| empty(a.0 + d * *t)) {
                pairs.push(((a.0 + b.0) * 0.5, [a.0, b.0]));
            }
        }
    }
    clusters(pairs.iter().map(|p| p.0), 4.0 * spacing).into_iter().filter(|g| g.len() >= 3).filter_map(|g| {
        let k = 1.0 / (2.0 * g.len() as f32);
        let ends = || g.iter().flat_map(|&i| pairs[i as usize].1);
        let c = ends().sum::<Vec3>() * k;
        let mut cov = Mat3::ZERO;
        ends().for_each(|p| { let d = p - c; cov += Mat3::from_cols(d * d.x, d * d.y, d * d.z) * k; });
        let (var, axes) = symmetric_eigen3(cov);
        let area = std::f32::consts::TAU * (var.y.max(0.0) * var.z).sqrt();
        let n = axes.x_axis * if axes.x_axis.dot(c - middle) < 0.0 { -1.0 } else { 1.0 };
        (2.0 * (area / std::f32::consts::PI).sqrt() > MIN_SIZE).then_some((c, n, area))
    }).collect()
}

/// Las 28 direcciones (hacia el objeto se mira en sentido contrario).
fn directions() -> Vec<Vec3> {
    let ring = |n: usize, up: f32, turn: f32| (0..n).map(move |i| {
        let (a, u) = ((i as f32 + turn) * std::f32::consts::TAU / n as f32, up.to_radians());
        Vec3::new(a.cos() * u.cos(), u.sin(), a.sin() * u.cos())
    });
    ring(12, 12.0, 0.0).chain(ring(12, 42.0, 0.5)).chain(ring(4, 75.0, 0.0)).collect()
}

/// Mira el objeto desde fuera: dónde se ven espaldas, y qué parte de lo que se ve está bien.
fn from_outside(own: &[Elem], spacing: f32, floor: f32) -> (Vec<(f32, Zone)>, f32) {
    let dirs = directions();
    // Envolvente: hasta dónde llega el objeto en cada dirección, sin contar el 0,5 % más suelto.
    let reach: Vec<f32> = dirs.par_iter().map(|d| {
        let mut h: Vec<f32> = own.iter().map(|e| e.p.dot(*d)).collect();
        let k = h.len() - 1 - h.len() / 200;
        *h.select_nth_unstable_by(k, f32::total_cmp).1
    }).collect();
    let c = own.iter().map(|e| e.p).sum::<Vec3>() / own.len() as f32;
    let r = own.iter().map(|e| e.p.distance(c)).fold(0.0, f32::max);
    let px = (1.5 * spacing).max(r / 40.0);
    let side = ((2.0 * r / px).ceil() as usize + 3).min(90);
    let views: Vec<(Vec<(Vec3, usize)>, u32, u32)> = dirs.par_iter().enumerate().map(|(v, &d)| {
        let e1 = d.cross(Vec3::Y).normalize();
        let e2 = e1.cross(d);
        // Lo más cercano de frente y de espaldas en cada píxel.
        let mut near = vec![[f32::MIN; 2]; side * side];
        for e in own {
            let (q, z, cos) = (e.p - c, e.p.dot(d), e.n.dot(d));
            let back = (cos < 0.0) as usize;
            if back == 1 && cos > -0.3 {
                continue;
            }
            let g = Vec2::new(q.dot(e1), q.dot(e2)) / px + side as f32 * 0.5 - 0.5;
            let (x, y) = (g.x.floor().max(0.0) as usize, g.y.floor().max(0.0) as usize);
            for (x, y) in [(x, y), (x + 1, y), (x, y + 1), (x + 1, y + 1)] {
                if x < side && y < side {
                    let n = &mut near[y * side + x][back];
                    *n = n.max(z);
                }
            }
        }
        let (mut bad, mut good, mut gone) = (0, 0, Vec::new());
        for (i, &[front, back]) in near.iter().enumerate() {
            if back > f32::MIN && back > front + 2.0 * spacing {
                let at = c + (e1 * ((i % side) as f32 + 0.5 - side as f32 * 0.5) + e2 * ((i / side) as f32 + 0.5 - side as f32 * 0.5)) * px;
                // Donde el rayo entra en la envolvente es donde debería haber superficie.
                let t = dirs.iter().zip(&reach).filter(|(k, _)| k.dot(d) > 0.05).map(|(k, h)| (h - at.dot(*k)) / d.dot(*k)).fold(f32::MAX, f32::min);
                let p = at + d * t.max(back - at.dot(d));
                if p.y > floor {
                    bad += 1;
                    gone.push((p, v));
                }
            } else if front > f32::MIN {
                good += 1;
            }
        }
        (gone, bad, good)
    }).collect();
    let (bad, good) = views.iter().fold((0, 0), |s, v| (s.0 + v.1, s.1 + v.2));
    let gone: Vec<(Vec3, usize)> = views.into_iter().flat_map(|v| v.0).collect();
    let mut out = Vec::new();
    for g in clusters(gone.iter().map(|p| p.0), 1.5 * px) {
        let mut per_view = [0u32; 28];
        g.iter().for_each(|&i| per_view[gone[i as usize].1] += 1);
        // Un velo suelto da espaldas en alguna dirección; un hueco, en varias.
        if per_view.iter().filter(|&&n| n >= 2).count() < 3 {
            continue;
        }
        let area = *per_view.iter().max().unwrap() as f32 * px * px;
        let size = 2.0 * (area / std::f32::consts::PI).sqrt();
        if size < MIN_SIZE {
            continue;
        }
        // El contorno, que se dibuja con 2×2 píxeles, tapa alrededor de uno por cada lado.
        let area = area * (1.0 + 2.0 * px / size).powi(2);
        let center = g.iter().map(|&i| gone[i as usize].0).sum::<Vec3>() / g.len() as f32;
        let normal = per_view.iter().zip(&dirs).map(|(&n, d)| *d * n as f32).sum::<Vec3>();
        out.push(zone(center, normal, area, floor, Reason::Missing));
    }
    (out, good as f32 / (good + bad).max(1) as f32)
}

/// Zonas con superficie, pero mala.
fn weak(own: &[Elem], spacing: f32, floor: f32) -> Vec<(f32, Zone)> {
    let mut out = Vec::new();
    for reason in [Reason::FewViews, Reason::Far, Reason::Grazing] {
        let bad: Vec<&Elem> = own.iter().filter(|e| match reason {
            // Una cuarta parte del peso que la miniatura pinta de verde.
            Reason::FewViews => e.weight < 0.25 * crate::preview::GOOD,
            Reason::Far => e.near > 1.0 && e.near < f32::MAX,
            _ => e.near < f32::MAX && e.cos < 0.34,
        }).collect();
        for g in clusters(bad.iter().map(|e| e.p), 1.5 * spacing) {
            let area = g.len() as f32 * spacing * spacing;
            if 2.0 * (area / std::f32::consts::PI).sqrt() < 1.5 * MIN_SIZE {
                continue;
            }
            let mean = |f: fn(&Elem) -> Vec3| g.iter().map(|&i| f(bad[i as usize])).sum::<Vec3>() / g.len() as f32;
            let (c, n) = (mean(|e| e.p), mean(|e| e.n));
            // El borde de algo es estrecho y mira a todas partes: no es una zona.
            if n.length() > 0.3 {
                out.push(zone(c, n, area, floor, reason));
            }
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::camera::Intrinsics;
    use crate::tsdf::{DepthFrame, FusionOptions, TsdfParams};

    /// Caja de 30×20×25 cm sobre el suelo, vista desde `n` sitios alrededor. `skip`: puntos que el LiDAR no mide.
    fn scan(vol: &mut TsdfVolume, views: impl Iterator<Item = usize>, skip: impl Fn(Vec3) -> bool) {
        let (w, h) = (160usize, 120usize);
        let k = Intrinsics { fx: 120.0, fy: 120.0, cx: 80.0, cy: 60.0 };
        for i in views {
            let a = i as f32 * std::f32::consts::TAU / 16.0;
            let eye = Vec3::new(a.cos() * 0.55, if i % 2 == 0 { 0.2 } else { 0.55 }, a.sin() * 0.55);
            let z = (Vec3::new(0.0, 0.12, 0.0) - eye).normalize();
            let x = z.cross(Vec3::Y).normalize();
            let pose = Mat4::from_cols(x.extend(0.0), z.cross(x).extend(0.0), z.extend(0.0), eye.extend(1.0));
            let depth: Vec<f32> = (0..w * h).map(|j| {
                let d = pose.transform_vector3(k.unproject((j % w) as f32 + 0.5, (j / w) as f32 + 0.5, 1.0));
                let (lo, hi) = (Vec3::new(-0.15, 0.0, -0.1), Vec3::new(0.15, 0.25, 0.1));
                let (t0, t1) = ((lo - eye) / d, (hi - eye) / d);
                let (near, far) = (t0.min(t1).max_element(), t0.max(t1).min_element());
                let floor = if d.y < 0.0 { -eye.y / d.y } else { 0.0 };
                let t = if near < far { near } else { floor };
                if skip(eye + d * t) { 0.0 } else { t }
            }).collect();
            for _ in 0..12 {
                vol.integrate(&DepthFrame { depth: &depth, width: w, height: h, stride: w, confidence: None, min_confidence: 0, intrinsics: k, cam_to_world: pose, color: None });
            }
        }
    }
    fn volume() -> TsdfVolume {
        let mut v = TsdfVolume::new(TsdfParams { voxel_size: 0.01, truncation: 0.04, max_depth: 1.5, ..Default::default() });
        v.options = FusionOptions::object();
        v
    }
    const O: Options = Options { center: Vec3::new(0.0, 0.12, 0.0), radius: 0.8, min_weight: 0.5, max_blocks: 0 };
    fn gaps(m: &Missing) -> Vec<Zone> {
        m.zones.iter().filter(|z| z.reason == Reason::Missing).copied().collect()
    }

    #[test]
    fn whole_box_is_fine_and_a_patch_is_found() {
        let mut v = volume();
        scan(&mut v, 0..16, |_| false);
        let mut m = Missing::default();
        m.update(&v, None, &O);
        assert!(gaps(&m).is_empty() && m.covered > 0.97, "{:?} {}", m.zones, m.covered);

        let patch = Vec3::new(0.0, 0.13, 0.1);
        let mut v = volume();
        scan(&mut v, 0..16, |p| p.distance(patch) < 0.05);
        m.update(&v, None, &O);
        let g = gaps(&m);
        assert_eq!(g.len(), 1, "{g:?}");
        assert!(Vec3::from(g[0].center).distance(patch) < 0.03 && g[0].normal[2] > 0.9 && g[0].eye[2] > 0.4, "{g:?}");
    }

    #[test]
    fn an_unseen_side_is_found_and_goes_away_when_scanned() {
        // Sin medir nada del lado +X.
        let side = |p: Vec3| p.x > 0.149 && p.y > 0.01;
        let (mut v, mut m) = (volume(), Missing::default());
        scan(&mut v, 0..16, side);
        m.update(&v, None, &O);
        let g = gaps(&m);
        assert!(!g.is_empty() && g[0].center[0] > 0.1 && g[0].normal[0] > 0.5 && g[0].eye[0] > 0.4 && g[0].eye[1] > 0.05, "{g:?}");
        let before = m.covered;
        scan(&mut v, 0..16, |_| false);
        m.update(&v, None, &O);
        assert!(gaps(&m).is_empty() && m.covered > before + 0.04, "{:?}", m.zones);
    }

    /// Poco a poco y con límite de trabajo se llega a lo mismo que de una vez.
    #[test]
    fn incremental_equals_from_scratch() {
        let (mut v, mut m) = (volume(), Missing::default());
        for i in 0..16 {
            scan(&mut v, i..i + 1, |p| p.z > 0.099 && p.y > 0.1);
            m.update(&v, None, &Options { max_blocks: 60, ..O });
        }
        while m.pending > 0 {
            m.update(&v, None, &Options { max_blocks: 60, ..O });
        }
        let mut fresh = Missing::default();
        fresh.update(&v, None, &O);
        assert_eq!(m.covered, fresh.covered);
        assert_eq!(format!("{:?}", m.zones), format!("{:?}", fresh.zones));
    }

    /// Solo suelo: sus bordes no son huecos, y no hay objeto.
    #[test]
    fn the_end_of_the_floor_is_not_a_hole() {
        let mut v = volume();
        scan(&mut v, 0..16, |p| p.y > 0.002 || p.x.hypot(p.z) > 0.5);
        // El hueco que deja la caja en el suelo sí es un hueco.
        let mut m = Missing::default();
        m.update(&v, None, &O);
        assert!(m.covered < 0.0);
        assert!(gaps(&m).iter().all(|z| Vec3::from(z.center).length() < 0.15), "{:?}", m.zones);
    }
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct EscMissingOptions {
    pub center: [f32; 3],
    pub radius: f32,
    pub min_weight: f32,
    pub max_blocks: u32,
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct EscMissingResult {
    pub zones: [Zone; MAX_ZONES],
    pub count: u32,
    pub covered: f32,
    pub pending: u32,
}

/// Uno por escaneo. Liberar con `esc_missing_free`.
#[unsafe(no_mangle)]
pub extern "C" fn esc_missing_new() -> *mut Missing {
    Box::into_raw(Box::default())
}

/// # Safety
/// `m` de `esc_missing_new`, o NULL.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_missing_free(m: *mut Missing) {
    if !m.is_null() {
        drop(unsafe { Box::from_raw(m) });
    }
}

/// Qué falta alrededor de `center`. `camera`: pose cámara→mundo (16 f32 por columnas, OpenCV) o NULL. Lee el volumen: en la misma
/// cola que `esc_scanner_integrate`. Devuelve 0, o -1 si los argumentos no valen.
///
/// # Safety
/// Punteros válidos.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_missing_update(m: *mut Missing, s: *const EscScanner, camera: *const f32, o: *const EscMissingOptions, out: *mut EscMissingResult) -> i32 {
    let (Some(m), Some(s), Some(o)) = (unsafe { m.as_mut() }, unsafe { s.as_ref() }, unsafe { o.as_ref() }) else { return -1 };
    let center = Vec3::from(o.center);
    if out.is_null() || !center.is_finite() || !(o.radius > 0.0 && o.radius < 10.0) || !o.min_weight.is_finite() {
        return -1;
    }
    let camera = (!camera.is_null()).then(|| Mat4::from_cols_slice(unsafe { std::slice::from_raw_parts(camera, 16) })).filter(|c| c.is_finite());
    m.update(&s.volume, camera, &Options { center, radius: o.radius, min_weight: o.min_weight, max_blocks: o.max_blocks as usize });
    let empty = Zone { center: [0.0; 3], normal: [0.0; 3], eye: [0.0; 3], size: 0.0, reason: Reason::Missing };
    let result = EscMissingResult { zones: std::array::from_fn(|i| m.zones.get(i).copied().unwrap_or(empty)), count: m.zones.len() as u32, covered: m.covered, pending: m.pending as u32 };
    unsafe { std::ptr::write(out, result) };
    0
}
