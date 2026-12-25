//! Miniatura en directo por trozos: rehace solo lo que ha cambiado desde la última vez.
//!
//! El escaneo se parte en grupos de 4³ bloques, cada uno con su malla cerrada en sí misma (los vértices de la junta se repiten).
//! El volumen apunta en qué fusión cambió cada bloque; un bloque cambiado afecta a su grupo y a los que toca. Para no pasar de
//! un número de triángulos, los grupos lejanos se sacan con celdas 2, 4 u 8 veces mayores.

use crate::mesh::Mesh;
use crate::preview::{GOOD, ramp};
use crate::surface_nets::{AXES, CORNERS, Cells, Neighborhood, Signs, cells_of, vertex};
use crate::tsdf::{BLOCK, TsdfVolume, WEIGHT_SCALE, local_index};
use glam::{IVec3, Vec3};
use rayon::prelude::*;
use rustc_hash::FxHashMap;

/// Bloques por lado de un grupo.
pub const GROUP: i32 = 4;
/// Nivel de detalle más basto: celdas de 8 vóxeles.
const MAX_LEVEL: u8 = 3;
const NONE: u32 = u32::MAX;

#[derive(Clone, Copy, Debug)]
pub struct Options {
    /// Punto de interés: alrededor, todo el detalle; y se actualiza antes.
    pub center: Vec3,
    /// Triángulos que se intenta no superar en total. 0 = sin límite (todo con detalle).
    pub max_triangles: u32,
    /// Grupos que se rehacen como mucho en esta llamada; el resto queda para la siguiente. 0 = todos.
    pub max_groups: u32,
    /// Color de rojo (poco visto o de lejos) a verde, en vez del real.
    pub quality: bool,
    /// Peso mínimo de un vóxel, como en `extract_mesh`.
    pub min_weight: f32,
}

pub struct Group {
    /// Coordenada del grupo: identifica el mismo trozo entre llamadas.
    pub key: IVec3,
    pub level: u8,
    pub mesh: Mesh,
}

#[derive(Clone, Copy)]
struct State {
    level: u8,
    dirty: bool,
    /// Solo le falta cambiar de detalle: corre menos prisa que lo recién escaneado.
    only_level: bool,
    /// Llamadas que lleva esperando turno.
    waiting: u16,
    /// La app tiene una malla suya.
    shown: bool,
    triangles: u32,
    /// Triángulos con todo el detalle. `NONE` = aún no se sabe.
    full: u32,
}

/// Lo que recuerda la miniatura entre llamadas. Los resultados valen hasta la llamada siguiente.
#[derive(Default)]
pub struct LivePreview {
    volume: u64,
    seen: u64,
    settings: Option<(bool, u32)>,
    signs: Vec<Signs>,
    groups: FxHashMap<IVec3, State>,
    /// Distancia hasta la que hay todo el detalle (m).
    reach: f32,
    pub updated: Vec<Group>,
    pub removed: Vec<IVec3>,
}

impl LivePreview {
    /// Triángulos que tiene ahora la app.
    pub fn triangles(&self) -> usize {
        self.groups.values().map(|g| g.triangles as usize).sum()
    }
    /// Grupos que esperan turno.
    pub fn pending(&self) -> usize {
        self.groups.values().filter(|g| g.dirty).count()
    }

    pub fn update(&mut self, vol: &TsdfVolume, o: &Options) {
        self.updated.clear();
        self.removed.clear();
        let min_weight = (o.min_weight.max(1e-6) * WEIGHT_SCALE).ceil() as u32;
        let fresh = self.volume != vol.id;
        if fresh {
            self.removed.extend(self.groups.drain().filter(|g| g.1.shown).map(|g| g.0));
            self.signs.clear();
            self.volume = vol.id;
        }
        let settings = Some((o.quality, min_weight));
        let new_weight = self.settings.is_none_or(|s| s.1 != min_weight);
        if self.settings != settings {
            self.settings = settings;
            self.groups.values_mut().for_each(|g| (g.dirty, g.only_level) = (true, false));
        }

        // Bloques cambiados, y los grupos a los que afectan.
        let changed: Vec<usize> = (0..vol.blocks.len()).filter(|&i| i >= self.signs.len() || vol.stamps[i] > self.seen || new_weight).collect();
        self.seen = vol.changes;
        self.signs.resize(vol.blocks.len(), Signs { seen: [0; 8], positive: [0; 8] });
        let signs: Vec<Signs> = changed.par_iter().with_min_len(64).map(|&i| Signs::new(&vol.blocks[i], min_weight)).collect();
        let size = GROUP as f32 * vol.block_size_m();
        for (&i, s) in changed.iter().zip(signs) {
            self.signs[i] = s;
            self.groups.entry(vol.coords[i].div_euclid(IVec3::splat(GROUP)))
                .or_insert(State { level: 0, dirty: true, only_level: false, waiting: 0, shown: false, triangles: 0, full: NONE });
        }
        for &i in &changed {
            // Las caras de un grupo usan vértices del bloque anterior, y estos, vóxeles del siguiente.
            let (lo, hi) = ((vol.coords[i] - 1).div_euclid(IVec3::splat(GROUP)), (vol.coords[i] + 1).div_euclid(IVec3::splat(GROUP)));
            for z in lo.z..=hi.z {
                for y in lo.y..=hi.y {
                    for x in lo.x..=hi.x {
                        if let Some(g) = self.groups.get_mut(&IVec3::new(x, y, z)) {
                            (g.dirty, g.only_level) = (true, false);
                        }
                    }
                }
            }
        }

        let distance = |k: IVec3| ((k.as_vec3() + 0.5) * size).distance(o.center);
        self.choose_levels(o.max_triangles, distance);

        // Primero lo cercano, y lo que más espera.
        let mut todo: Vec<(f32, IVec3)> = self.groups.iter().filter(|g| g.1.dirty).map(|(k, g)| ((distance(*k) + size) * if g.only_level { 4.0 } else { 1.0 } / (1.0 + g.waiting as f32), *k)).collect();
        let n = if o.max_groups == 0 { todo.len() } else { todo.len().min(o.max_groups as usize) };
        if n < todo.len() {
            todo.select_nth_unstable_by(n, |a, b| a.0.total_cmp(&b.0).then_with(|| a.1.to_array().cmp(&b.1.to_array())));
            for (_, k) in todo.drain(n..) {
                let g = self.groups.get_mut(&k).unwrap();
                g.waiting = g.waiting.saturating_add(1);
            }
        }
        let (signs, groups) = (&self.signs, &self.groups);
        let made: Vec<(Group, u32)> = todo.par_iter().map(|&(_, k)| extract(vol, signs, k, groups[&k].level, o.quality)).collect();
        for (g, full) in made {
            let s = self.groups.get_mut(&g.key).unwrap();
            let triangles = g.mesh.triangle_count() as u32;
            let was = std::mem::replace(s, State { dirty: false, only_level: false, waiting: 0, shown: triangles > 0, triangles, full, ..*s }).shown;
            if triangles > 0 {
                self.updated.push(g);
            } else if was {
                self.removed.push(g.key);
            }
        }
        // Un volumen nuevo puede volver a llenar un grupo del anterior: ese no desaparece.
        if fresh {
            let updated = &self.updated;
            self.removed.retain(|k| updated.iter().all(|g| g.key != *k));
        }
    }

    /// Reparte el detalle: todo hasta `reach` metros, y a partir de ahí la mitad cada vez que se dobla la distancia.
    fn choose_levels(&mut self, max_triangles: u32, distance: impl Fn(IVec3) -> f32) {
        let level = |d: f32, reach: f32| if d < reach { 0 } else { ((d / reach.max(1e-3)).log2() as u8 + 1).min(MAX_LEVEL) };
        if max_triangles == 0 {
            self.reach = f32::INFINITY;
        } else {
            // De un grupo sin sacar se supone una pared que lo cruza.
            let list: Vec<(f32, f32)> = self.groups.iter().map(|(k, g)| (distance(*k), if g.full == NONE { 2000.0 } else { g.full as f32 })).collect();
            // Lo que queda en cada nivel, medido en los grupos ya hechos; sin datos, algo más de la cuarta parte por nivel.
            let mut kept = [(0.0f32, 0.0f32); MAX_LEVEL as usize + 1];
            for g in self.groups.values().filter(|g| !g.dirty && g.full != NONE) {
                kept[g.level as usize].0 += g.triangles as f32;
                kept[g.level as usize].1 += g.full as f32;
            }
            let kept: [f32; MAX_LEVEL as usize + 1] = std::array::from_fn(|l| if kept[l].1 > 5000.0 { kept[l].0 / kept[l].1 } else { 1.3f32.powi((l > 0) as i32) / (1u32 << (2 * l)) as f32 });
            let total = |reach: f32| list.iter().map(|&(d, n)| n * kept[level(d, reach) as usize]).sum::<f32>();
            // Algo por debajo, porque es una estimación; y sin mover lo que ya vale, para no rehacer grupos porque sí.
            let goal = max_triangles as f32 * 0.8;
            let now = total(self.reach);
            if now > goal || (now < 0.6 * goal && self.reach.is_finite()) {
                self.reach = if total(f32::INFINITY) <= goal { f32::INFINITY } else {
                    let (mut lo, mut hi) = (0.0, list.iter().map(|x| x.0).fold(0.0, f32::max) + 1.0);
                    for _ in 0..12 {
                        let mid = 0.5 * (lo + hi);
                        if total(mid) <= goal { lo = mid } else { hi = mid }
                    }
                    lo
                };
            }
            // La estimación puede quedarse corta: al día y aún por encima, se recorta.
            if self.triangles() > max_triangles as usize && self.pending() == 0 {
                self.reach = self.reach.min(list.iter().map(|x| x.0).fold(0.0, f32::max)) * 0.9;
            }
        }
        for (k, g) in self.groups.iter_mut() {
            let d = distance(*k);
            // Margen del 10 %: que un grupo en el límite no cambie de detalle con cada temblor de la mano.
            if g.level < level(d * 0.9, self.reach) || g.level > level(d * 1.1, self.reach) {
                g.level = level(d, self.reach);
                // Sin superficie no hay nada que rehacer.
                if !g.dirty && g.full != 0 {
                    (g.dirty, g.only_level) = (true, true);
                }
            }
        }
    }
}

/// Bloques de un grupo y los que lo rodean, de −1 a 4 por eje.
const SPAN: i32 = GROUP + 2;
#[inline]
fn slot(b: IVec3) -> usize {
    ((b.x + 1) + (b.y + 1) * SPAN + (b.z + 1) * SPAN * SPAN) as usize
}

/// Malla de un grupo y cuántos triángulos tiene con todo el detalle.
fn extract(vol: &TsdfVolume, signs: &[Signs], key: IVec3, level: u8, quality: bool) -> (Group, u32) {
    let origin = key * GROUP;
    let each = |hi: i32| (-1..hi).flat_map(move |z| (-1..hi).flat_map(move |y| (-1..hi).map(move |x| IVec3::new(x, y, z))));
    let mut ids = [NONE; (SPAN * SPAN * SPAN) as usize];
    for b in each(GROUP + 1) {
        ids[slot(b)] = vol.index.get(&(origin + b)).copied().unwrap_or(NONE);
    }
    let near = |b: IVec3| CORNERS.map(|c| ids[slot(b + c)]);
    // Celdas con vértice, las del grupo y las de los bloques anteriores.
    let mut cells: Vec<(IVec3, Cells)> = Vec::new();
    let mut place = [NONE; (SPAN * SPAN * SPAN) as usize];
    let mut total = 0;
    for b in each(GROUP) {
        let i = ids[slot(b)];
        if i == NONE || signs[i as usize].seen == [0; 8] {
            continue;
        }
        if let Some(mut c) = cells_of(i, near(b).map(|i| signs.get(i as usize))) {
            c.first = total;
            total += c.count() as u32;
            place[slot(b)] = cells.len() as u32;
            cells.push((b, c));
        }
    }
    // Las mismas caras que `surface_nets::extract`, solo de las celdas del grupo.
    let mut quads: Vec<[u32; 4]> = Vec::new();
    for (b, c) in cells.iter().filter(|(b, _)| b.min_element() >= 0) {
        let positive = &signs[c.block as usize].positive;
        let at = |l: IVec3| {
            let before = IVec3::new((l.x < 0) as i32, (l.y < 0) as i32, (l.z < 0) as i32);
            cells.get(place[slot(*b - before)] as usize)?.1.vertex(l & 7)
        };
        for (n, l) in c.each().enumerate() {
            let bit = 1u64 << (l.x + l.y * 8);
            for a in (0..3).filter(|a| c.cross[*a][l.z as usize] & bit != 0) {
                let (e1, e2) = (AXES[(a + 1) % 3], AXES[(a + 2) % 3]);
                let (Some(i1), Some(i2), Some(i3)) = (at(l - e1), at(l - e1 - e2), at(l - e2)) else { continue };
                let i0 = c.first + n as u32;
                quads.push(if positive[l.z as usize] & bit != 0 { [i0, i3, i2, i1] } else { [i0, i1, i2, i3] });
            }
        }
    }

    let mut mesh = Mesh { indices: Vec::with_capacity(quads.len() * 6 >> (2 * level)), ..Default::default() };
    // Vértice de la malla para cada celda; con menos detalle, varias celdas comparten uno. Cada celda basta cae entera en un
    // bloque, así que dos grupos vecinos con el mismo detalle calculan lo mismo y la junta no se abre.
    let mut shared = vec![NONE; total as usize];
    let mut used = vec![false; total as usize];
    quads.iter().flatten().for_each(|&i| used[i as usize] = true);
    let vs = vol.params.voxel_size;
    let mut coarse: Vec<(u32, Vec3, Vec3, Vec3, f32)> = Vec::new();
    for (b, c) in &cells {
        let mine = c.first as usize..c.first as usize + c.count();
        if !used[mine.clone()].contains(&true) {
            continue;
        }
        let mut bins = [NONE; 64];
        coarse.clear();
        let nb = Neighborhood { blocks: near(*b).map(|i| vol.blocks.get(i as usize).map(|b| &**b)) };
        if level > 0 {
            for (n, l) in c.each().enumerate().filter(|(n, _)| used[mine.start + n]) {
                let (q, side) = (l >> level as i32, 8 >> level);
                let bin = &mut bins[(q.x + side * (q.y + side * q.z)) as usize];
                if *bin == NONE {
                    *bin = coarse.len() as u32;
                    coarse.push((0, Vec3::ZERO, Vec3::ZERO, Vec3::ZERO, 0.0));
                }
                shared[mine.start + n] = mesh.positions.len() as u32 + *bin;
            }
        }
        for (n, l) in c.each().enumerate() {
            let bin = if level > 0 {
                let (q, side) = (l >> level as i32, 8 >> level);
                bins[(q.x + side * (q.y + side * q.z)) as usize]
            } else {
                NONE
            };
            if level == 0 && !used[mine.start + n] || level > 0 && bin == NONE {
                continue;
            }
            let (p, normal, mut color) = vertex(&nb, l);
            let p = (((origin + *b) * BLOCK + l).as_vec3() + 0.5 + p) * vs;
            if quality {
                let (blk, li) = (&vol.blocks[c.block as usize], local_index(l.x, l.y, l.z));
                color = ramp(goodness(blk.weight(li), blk.nearest(li)));
            }
            if level == 0 {
                shared[mine.start + n] = mesh.positions.len() as u32;
                mesh.positions.push(p.to_array());
                mesh.normals.push(normal.to_array());
                mesh.colors.push(color);
            } else {
                let v = &mut coarse[bin as usize];
                v.0 += 1;
                v.1 += p;
                v.2 += normal;
                v.3 += Vec3::from(color.map(|c| c as f32));
            }
        }
        for (n, p, normal, color, _) in &coarse {
            let k = 1.0 / *n as f32;
            mesh.positions.push((*p * k).to_array());
            mesh.normals.push(normal.normalize_or(Vec3::Y).to_array());
            mesh.colors.push((*color * k).to_array().map(|c| c as u8));
        }
    }
    for q in &quads {
        let [a, b, c, d] = q.map(|i| shared[i as usize]);
        for t in [[a, b, c], [a, c, d]] {
            if t[0] != t[1] && t[1] != t[2] && t[0] != t[2] {
                mesh.indices.extend(t);
            }
        }
    }
    (Group { key, level, mesh }, quads.len() as u32 * 2)
}

/// 0–1. El peso ya cae con la distancia; si además se sabe desde dónde se vio mejor, a partir de 70 cm resta.
fn goodness(weight: f32, nearest: Option<f32>) -> f32 {
    (weight / GOOD).min(1.0).sqrt() * nearest.map_or(1.0, |d| (1.0 - (d - 0.7) * 0.3).clamp(0.4, 1.0))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::camera::{ColorImage, Intrinsics};
    use crate::surface_nets::extract_mesh;
    use crate::tsdf::{DepthFrame, FusionOptions, TsdfParams};
    use glam::Mat4;

    /// Una habitación con una columna, vista girando desde el centro. Cada fotograma ve un trozo.
    fn frame(vol: &mut TsdfVolume, i: usize) {
        let (w, h) = (128usize, 96usize);
        let k = Intrinsics { fx: 100.0, fy: 100.0, cx: 64.0, cy: 48.0 };
        let pose = Mat4::from_rotation_y(i as f32 * 0.21) * Mat4::from_rotation_x((i as f32 * 0.13).sin() * 0.5);
        let depth: Vec<f32> = (0..w * h).map(|j| {
            let d = pose.transform_vector3(k.unproject((j % w) as f32 + 0.5, (j / w) as f32 + 0.5, 1.0));
            let wall = (Vec3::new(1.5, 1.1, 1.3) / d.abs()).min_element();
            let (a, b, c) = (d.x * d.x + d.z * d.z, d.x * 0.6 + d.z * 0.5, 0.6 * 0.6 + 0.5 * 0.5 - 0.04);
            let q = b * b - a * c;
            if q > 0.0 && b > 0.0 { wall.min((b - q.sqrt()) / a) } else { wall }
        }).collect();
        let bgra: Vec<u8> = (0..w * h).flat_map(|j| [(j % 251) as u8, (i * 40 % 256) as u8, 90, 255]).collect();
        vol.integrate(&DepthFrame { depth: &depth, width: w, height: h, stride: w, confidence: None, min_confidence: 0, intrinsics: k, cam_to_world: pose,
            color: Some(ColorImage::Bgra8 { data: &bgra, stride: w * 4, width: w, height: h }) });
    }

    fn volume() -> TsdfVolume {
        let mut v = TsdfVolume::new(TsdfParams { voxel_size: 0.02, truncation: 0.08, ..Default::default() });
        v.options = FusionOptions { carve: 2, ..FusionOptions::object() };
        v
    }

    const ALL: Options = Options { center: Vec3::ZERO, max_triangles: 0, max_groups: 0, quality: false, min_weight: 0.5 };

    /// Triángulos como posiciones, normales y colores exactos, sin importar el orden.
    fn triangles<'a>(m: impl Iterator<Item = &'a Mesh>) -> Vec<[[u32; 9]; 3]> {
        let mut out: Vec<_> = m.flat_map(|m| m.indices.chunks_exact(3).map(|t| std::array::from_fn(|k| {
            let i = t[k] as usize;
            let (p, n, c) = (m.positions[i], m.normals[i], m.colors[i]);
            [p[0].to_bits(), p[1].to_bits(), p[2].to_bits(), n[0].to_bits(), n[1].to_bits(), n[2].to_bits(), c[0] as u32, c[1] as u32, c[2] as u32]
        }))).collect();
        out.sort_unstable();
        out
    }

    /// Lo que tendría la app tras aplicar cada respuesta.
    fn apply(app: &mut FxHashMap<IVec3, (u8, Mesh)>, p: &mut LivePreview) {
        for k in &p.removed {
            assert!(app.remove(k).is_some(), "desaparece un grupo que no estaba");
        }
        for g in p.updated.drain(..) {
            app.insert(g.key, (g.level, g.mesh));
        }
    }

    #[test]
    fn incremental_equals_full() {
        for quality in [false, true] {
            let (mut vol, mut live, mut app) = (volume(), LivePreview::default(), FxHashMap::default());
            let o = Options { quality, ..ALL };
            let mut skipped = 0;
            for i in 0..40 {
                frame(&mut vol, i);
                live.update(&vol, &o);
                skipped += live.groups.len() - live.updated.len();
                apply(&mut app, &mut live);
                if !quality && i % 5 == 4 {
                    assert!(triangles(app.values().map(|g| &g.1)) == triangles([extract_mesh(&vol, 0.5)].iter()), "fotograma {i}");
                }
            }
            let mut again = LivePreview::default();
            again.update(&vol, &o);
            assert!(triangles(app.values().map(|g| &g.1)) == triangles(again.updated.iter().map(|g| &g.mesh)));
            assert!(skipped > live.groups.len(), "debe dejar grupos sin rehacer");
            live.update(&vol, &o);
            assert!(live.updated.is_empty() && live.removed.is_empty() && live.pending() == 0, "sin cambios no hay trabajo");
        }
    }

    #[test]
    fn budget_catches_up_and_detail_drops_with_distance() {
        let (mut vol, mut live, mut app) = (volume(), LivePreview::default(), FxHashMap::default());
        let mut o = Options { center: Vec3::new(1.5, 0.0, 0.0), max_triangles: 12_000, max_groups: 5, ..ALL };
        for i in 0..40 {
            frame(&mut vol, i);
            live.update(&vol, &o);
            assert!(live.updated.len() <= 5);
            apply(&mut app, &mut live);
        }
        assert!(live.pending() > 0);
        for step in 0..2 {
            // Con la cámara quieta se pone al día sola; luego se mira al otro lado.
            for _ in 0..200 {
                live.update(&vol, &o);
                apply(&mut app, &mut live);
            }
            assert_eq!(live.pending(), 0);
            let total: usize = app.values().map(|g| g.1.triangle_count()).sum();
            assert_eq!(total, live.triangles());
            assert!(total <= 12_000 && total > 4_000, "{total} de {}", extract_mesh(&vol, 0.5).triangle_count());
            let size = GROUP as f32 * vol.block_size_m();
            let near = |k: &IVec3| ((k.as_vec3() + 0.5) * size).distance(o.center);
            let mut by_distance: Vec<(f32, u8)> = app.iter().map(|(k, g)| (near(k), g.0)).collect();
            by_distance.sort_by(|a, b| a.0.total_cmp(&b.0));
            assert!(by_distance[0].1 < by_distance.last().unwrap().1, "paso {step}: {by_distance:?}");
            // Cada grupo es el que saldría de cero con su mismo detalle.
            for (k, (level, m)) in &app {
                let g = extract(&vol, &live.signs, *k, *level, false).0;
                assert!(triangles([&g.mesh].into_iter()) == triangles([m].into_iter()));
            }
            o.center = -o.center;
        }
    }

    /// Dos grupos vecinos con el mismo detalle comparten los vértices de la junta también cuando es basto.
    #[test]
    fn coarse_groups_meet() {
        let mut vol = volume();
        (0..40).for_each(|i| frame(&mut vol, i));
        let mut live = LivePreview::default();
        live.update(&vol, &ALL);
        let open = |level: u8| {
            let mut edges: FxHashMap<[[u32; 3]; 2], i32> = FxHashMap::default();
            for k in live.groups.keys() {
                let m = extract(&vol, &live.signs, *k, level, false).0.mesh;
                for t in m.indices.chunks_exact(3) {
                    for j in 0..3 {
                        let [a, b] = [t[j], t[(j + 1) % 3]].map(|i| m.positions[i as usize].map(f32::to_bits));
                        let (key, s) = if a < b { ([a, b], 1) } else { ([b, a], -1) };
                        *edges.entry(key).or_default() += s;
                    }
                }
            }
            (edges.values().filter(|n| **n != 0).count(), edges.len())
        };
        let (fine, _) = open(0);
        let (coarse, total) = open(2);
        assert!(coarse <= fine.max(total / 50), "{coarse} aristas abiertas de {total}; {fine} con todo el detalle");
    }

    #[test]
    fn reset_removes_everything() {
        let (mut vol, mut live, mut app) = (volume(), LivePreview::default(), FxHashMap::default());
        (0..8).for_each(|i| frame(&mut vol, i));
        live.update(&vol, &ALL);
        apply(&mut app, &mut live);
        vol.reset();
        frame(&mut vol, 20);
        frame(&mut vol, 20);
        live.update(&vol, &ALL);
        apply(&mut app, &mut live);
        assert!(triangles(app.values().map(|g| &g.1)) == triangles([extract_mesh(&vol, 0.5)].iter()));
    }
}
