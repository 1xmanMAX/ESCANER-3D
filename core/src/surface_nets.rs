//! Extracción de malla desde el TSDF disperso mediante Naive Surface Nets.
//!
//! Frente a Marching Cubes produce mallas con menos triángulos degenerados y vértices
//! compartidos de forma natural. Cada celda (cubo de 8 vóxeles vecinos) con cambio de
//! signo genera un vértice en la media de los cruces por cero de sus aristas; cada arista
//! de la rejilla con cambio de signo genera un quad con las 4 celdas que la comparten.

use crate::mesh::Mesh;
use crate::tsdf::{local_index, Block, TsdfVolume, BLOCK, WEIGHT_SCALE};
use glam::{IVec3, Vec3};
use rayon::prelude::*;

pub(crate) const CORNERS: [IVec3; 8] = [
    IVec3::new(0, 0, 0),
    IVec3::new(1, 0, 0),
    IVec3::new(0, 1, 0),
    IVec3::new(1, 1, 0),
    IVec3::new(0, 0, 1),
    IVec3::new(1, 0, 1),
    IVec3::new(0, 1, 1),
    IVec3::new(1, 1, 1),
];
pub(crate) const EDGES: [(usize, usize); 12] = [
    (0, 1), (2, 3), (4, 5), (6, 7), // x
    (0, 2), (1, 3), (4, 6), (5, 7), // y
    (0, 4), (1, 5), (2, 6), (3, 7), // z
];

/// Vecindario 2x2x2 de bloques para leer vóxeles en coordenadas locales 0..=8 sin hash.
pub(crate) struct Neighborhood<'a> {
    pub(crate) blocks: [Option<&'a Block>; 8],
}

impl<'a> Neighborhood<'a> {
    fn new(vol: &'a TsdfVolume, b: IVec3) -> Self {
        let mut blocks = [None; 8];
        for (k, o) in CORNERS.iter().enumerate() {
            blocks[k] = vol.index.get(&(b + *o)).map(|&i| &*vol.blocks[i as usize]);
        }
        Self { blocks }
    }

    /// Distancia y color. `find_cells` ya ha comprobado que el vóxel existe.
    #[inline]
    fn get(&self, l: IVec3) -> (f32, [f32; 3]) {
        let bx = (l.x >= BLOCK) as usize;
        let by = (l.y >= BLOCK) as usize;
        let bz = (l.z >= BLOCK) as usize;
        let blk = self.blocks[bx + 2 * by + 4 * bz].expect("vóxel de una celda válida");
        let li = local_index(l.x - bx as i32 * BLOCK, l.y - by as i32 * BLOCK, l.z - bz as i32 * BLOCK);
        (blk.tsdf(li), blk.color(li))
    }
}

/// Un bit por vóxel de un bloque: `[z]`, bit `x + 8·y`.
pub(crate) type Bits = [u64; BLOCK as usize];

/// Vóxeles de un bloque con peso suficiente, y cuáles tienen distancia positiva.
#[derive(Clone, Copy)]
pub(crate) struct Signs {
    pub(crate) seen: Bits,
    pub(crate) positive: Bits,
}

impl Signs {
    pub(crate) fn new(b: &Block, min_weight: u32) -> Self {
        let mut s = Self { seen: [0; 8], positive: [0; 8] };
        for row in 0..64 {
            let w: &[u16; 8] = b.weight[row * 8..][..8].try_into().unwrap();
            let t: &[i16; 8] = b.tsdf[row * 8..][..8].try_into().unwrap();
            let (mut seen, mut positive) = (0u8, 0u8);
            for i in 0..8 {
                seen |= ((w[i] as u32 >= min_weight) as u8) << i;
                positive |= ((t[i] >= 0) as u8) << i;
            }
            s.seen[row / 8] |= (seen as u64) << (row % 8 * 8);
            s.positive[row / 8] |= (positive as u64) << (row % 8 * 8);
        }
        s
    }
}

/// Celdas con vértice de un bloque y el primer índice que les toca en la malla.
pub(crate) struct Cells {
    pub(crate) block: u32,
    pub(crate) first: u32,
    has: Bits,
    /// Celdas cuya arista +x, +y, +z desde la esquina mínima cruza la superficie.
    pub(crate) cross: [Bits; 3],
}

impl Cells {
    /// Índice en la malla del vértice de la celda local (0..=7).
    #[inline]
    pub(crate) fn vertex(&self, l: IVec3) -> Option<u32> {
        let bit = 1u64 << (l.x + l.y * 8);
        let z = l.z as usize;
        if self.has[z] & bit == 0 {
            return None;
        }
        let before: u32 = self.has[..z].iter().map(|m| m.count_ones()).sum();
        Some(self.first + before + (self.has[z] & (bit - 1)).count_ones())
    }
    pub(crate) fn count(&self) -> usize {
        self.has.iter().map(|m| m.count_ones() as usize).sum()
    }
    /// Celdas con vértice, en el orden de sus índices.
    pub(crate) fn each(&self) -> impl Iterator<Item = IVec3> + '_ {
        (0..8).flat_map(|z| {
            let mut left = self.has[z as usize];
            std::iter::from_fn(move || {
                (left != 0).then(|| {
                    let i = left.trailing_zeros() as i32;
                    left &= left - 1;
                    IVec3::new(i & 7, i >> 3, z)
                })
            })
        })
    }
}

/// Reparte `v` en trozos consecutivos de los tamaños dados, para escribirlos en paralelo.
fn split<T>(mut v: &mut [T], sizes: impl Iterator<Item = usize>) -> Vec<&mut [T]> {
    sizes
        .map(|n| {
            let (head, tail) = std::mem::take(&mut v).split_at_mut(n);
            v = tail;
            head
        })
        .collect()
}

/// Extrae la isosuperficie tsdf = 0 usando solo vóxeles con peso >= `min_weight`.
pub fn extract_mesh(vol: &TsdfVolume, min_weight: f32) -> Mesh {
    if vol.sides.iter().any(|s| s.is_some()) {
        return crate::caras::extract(vol, min_weight);
    }
    extract(vol, min_weight, |_| true).0
}

/// Como `extract_mesh`, pero solo genera las caras cuya celda cumple `owns`. Devuelve también la
/// celda de cada vértice: identifica el mismo vértice en teselas vecinas para soldarlas.
pub fn extract_cells(vol: &TsdfVolume, min_weight: f32, owns: impl Fn(IVec3) -> bool + Sync) -> (Mesh, Vec<IVec3>) {
    let (mesh, cells) = extract(vol, min_weight, owns);
    let ids = cells.iter().flat_map(|c| c.each().map(|l| vol.coords[c.block as usize] * BLOCK + l)).collect();
    (mesh, ids)
}

fn extract(vol: &TsdfVolume, min_weight: f32, owns: impl Fn(IVec3) -> bool + Sync) -> (Mesh, Vec<Cells>) {
    let vs = vol.params.voxel_size;
    // El peso se guarda en pasos enteros: comparar con el primer paso que llega al mínimo es exacto.
    let min_weight = (min_weight.max(1e-6) * WEIGHT_SCALE).ceil() as u32;

    // 1) Qué celdas tienen vértice, con operaciones de bits por filas: la gran mayoría de los vóxeles no toca la superficie.
    let signs: Vec<Signs> = vol.blocks.par_iter().map(|b| Signs::new(b, min_weight)).collect();
    let mut cells: Vec<Cells> = (0..vol.blocks.len())
        .into_par_iter()
        .filter_map(|i| find_cells(vol, &signs, i))
        .collect();
    let mut total = 0;
    let mut slot = vec![u32::MAX; vol.blocks.len()];
    for (n, c) in cells.iter_mut().enumerate() {
        c.first = total as u32;
        total += c.count();
        slot[c.block as usize] = n as u32;
    }

    // 2) Vértices, cada bloque en su trozo de la malla.
    let mut mesh = Mesh { positions: vec![[0.0; 3]; total], normals: vec![[0.0; 3]; total], colors: vec![[0; 3]; total], indices: Vec::new() };
    let sizes = || cells.iter().map(|c| c.count());
    let out: Vec<_> = split(&mut mesh.positions, sizes())
        .into_iter()
        .zip(split(&mut mesh.normals, sizes()))
        .zip(split(&mut mesh.colors, sizes()))
        .collect();
    cells.par_iter().zip(out).for_each(|(c, ((positions, normals), colors))| {
        let b = vol.coords[c.block as usize];
        let nb = Neighborhood::new(vol, b);
        for (n, l) in c.each().enumerate() {
            let (pos, normal, color) = vertex(&nb, l);
            // Las muestras del vóxel están en su centro: +0.5.
            positions[n] = (((b * BLOCK + l).as_vec3() + Vec3::splat(0.5) + pos) * vs).to_array();
            normals[n] = normal.to_array();
            colors[n] = color;
        }
    });

    // 3) Quads: la arista de la esquina mínima de la celda c en el eje `a` la comparten
    //    las celdas c, c-e1, c-e2, c-e1-e2 (e1, e2 = los otros dos ejes).
    let quads: Vec<Vec<u32>> = cells
        .par_iter()
        .map(|c| {
            let b = vol.coords[c.block as usize];
            let positive = &signs[c.block as usize].positive;
            // Bloques vecinos hacia −x, −y, −z; se buscan la primera vez que hacen falta.
            let mut near: [Option<Option<&Cells>>; 8] = [None; 8];
            near[0] = Some(Some(c));
            let mut at = |l: IVec3| {
                let k = (l.x < 0) as usize | ((l.y < 0) as usize) << 1 | ((l.z < 0) as usize) << 2;
                (*near[k].get_or_insert_with(|| vol.index.get(&(b - CORNERS[k])).and_then(|&i| cells.get(slot[i as usize] as usize))))?.vertex(l & 7)
            };
            let mut out = Vec::with_capacity(c.count() * 7);
            for (n, l) in c.each().enumerate() {
                let bit = 1u64 << (l.x + l.y * 8);
                let crosses: [bool; 3] = std::array::from_fn(|a| c.cross[a][l.z as usize] & bit != 0);
                if crosses == [false; 3] || !owns(b * BLOCK + l) {
                    continue;
                }
                let i0 = c.first + n as u32;
                for a in (0..3).filter(|a| crosses[*a]) {
                    let (e1, e2) = (AXES[(a + 1) % 3], AXES[(a + 2) % 3]);
                    let (Some(i1), Some(i2), Some(i3)) = (at(l - e1), at(l - e1 - e2), at(l - e2)) else { continue };
                    // Esquina mínima positiva → la superficie mira hacia -eje; si no, hacia +eje.
                    out.extend_from_slice(&if positive[l.z as usize] & bit != 0 { [i0, i3, i2, i0, i2, i1] } else { [i0, i1, i2, i0, i2, i3] });
                }
            }
            out
        })
        .collect();
    mesh.indices = vec![0; quads.iter().map(|q| q.len()).sum()];
    let out = split(&mut mesh.indices, quads.iter().map(|q| q.len()));
    quads.par_iter().zip(out).for_each(|(q, out)| out.copy_from_slice(q));
    (mesh, cells)
}

pub(crate) const AXES: [IVec3; 3] = [IVec3::X, IVec3::Y, IVec3::Z];

/// Celdas del bloque `i` con sus 8 esquinas observadas y de distinto signo.
fn find_cells(vol: &TsdfVolume, signs: &[Signs], i: usize) -> Option<Cells> {
    let own = &signs[i];
    // La esquina mínima de cada celda es de este bloque.
    if own.seen == [0; 8] {
        return None;
    }
    let b = vol.coords[i];
    cells_of(i as u32, std::array::from_fn(|k| if k == 0 { Some(own) } else { vol.index.get(&(b + CORNERS[k])).map(|&j| &signs[j as usize]) }))
}

/// Igual, con el bloque y sus vecinos hacia +x, +y, +z (en el orden de `CORNERS`) ya buscados.
pub(crate) fn cells_of(block: u32, near: [Option<&Signs>; 8]) -> Option<Cells> {
    // Filas de 9 vóxeles: las 8 propias y la primera del vecino.
    let (mut seen, mut positive) = ([[0u32; 9]; 9], [[0u32; 9]; 9]);
    for z in 0..9 {
        for y in 0..9 {
            let k = (y >> 3) << 1 | (z >> 3) << 2;
            let row = |s: Option<&Signs>, pick: fn(&Signs) -> &Bits| s.map_or(0, |s| (pick(s)[z & 7] >> ((y & 7) * 8)) as u32 & 0xff);
            seen[z][y] = row(near[k], |s| &s.seen) | (row(near[k + 1], |s| &s.seen) & 1) << 8;
            positive[z][y] = row(near[k], |s| &s.positive) | (row(near[k + 1], |s| &s.positive) & 1) << 8;
        }
    }
    let mut c = Cells { block, first: 0, has: [0; 8], cross: [[0; 8]; 3] };
    for z in 0..8 {
        for y in 0..8 {
            let four = |m: &[[u32; 9]; 9]| [m[z][y], m[z][y + 1], m[z + 1][y], m[z + 1][y + 1]];
            let (s, p) = (four(&seen), four(&positive));
            let seen = s[0] & s[1] & s[2] & s[3];
            let (all, any) = (p[0] & p[1] & p[2] & p[3], p[0] | p[1] | p[2] | p[3]);
            let has = seen & (seen >> 1) & (any | any >> 1) & !(all & all >> 1) & 0xff;
            let put = |m: &mut Bits, v: u32| m[z] |= ((v & has) as u64) << (y * 8);
            put(&mut c.has, has);
            put(&mut c.cross[0], p[0] ^ p[0] >> 1);
            put(&mut c.cross[1], p[0] ^ p[1]);
            put(&mut c.cross[2], p[0] ^ p[2]);
        }
    }
    (c.has != [0; 8]).then_some(c)
}

/// Posición dentro de la celda (en vóxeles), normal y color del vértice de la celda local `l`.
pub(crate) fn vertex(nb: &Neighborhood, l: IVec3) -> (Vec3, Vec3, [u8; 3]) {
    let mut vals = [0f32; 8];
    let mut c = [0f32; 3];
    for (k, o) in CORNERS.iter().enumerate() {
        let (t, color) = nb.get(l + *o);
        vals[k] = t;
        for (c, v) in c.iter_mut().zip(color) {
            *c += v * 0.125;
        }
    }
    let mut acc = Vec3::ZERO;
    let mut n = 0.0;
    for &(a, bb) in &EDGES {
        let (va, vb) = (vals[a], vals[bb]);
        if (va >= 0.0) != (vb >= 0.0) {
            let t = va / (va - vb);
            acc += CORNERS[a].as_vec3().lerp(CORNERS[bb].as_vec3(), t);
            n += 1.0;
        }
    }
    // Gradiente del TSDF (apunta hacia fuera de la superficie).
    let grad = Vec3::new(
        (vals[1] + vals[3] + vals[5] + vals[7]) - (vals[0] + vals[2] + vals[4] + vals[6]),
        (vals[2] + vals[3] + vals[6] + vals[7]) - (vals[0] + vals[1] + vals[4] + vals[5]),
        (vals[4] + vals[5] + vals[6] + vals[7]) - (vals[0] + vals[1] + vals[2] + vals[3]),
    );
    (acc / n, grad.normalize_or_zero(), c.map(|c| c as u8))
}
