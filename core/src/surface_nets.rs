//! Extracción de malla desde el TSDF disperso mediante Naive Surface Nets.
//!
//! Frente a Marching Cubes produce mallas con menos triángulos degenerados y vértices
//! compartidos de forma natural. Cada celda (cubo de 8 vóxeles vecinos) con cambio de
//! signo genera un vértice en la media de los cruces por cero de sus aristas; cada arista
//! de la rejilla con cambio de signo genera un quad con las 4 celdas que la comparten.

use crate::mesh::Mesh;
use crate::tsdf::{local_index, Block, TsdfVolume, BLOCK};
use glam::{IVec3, Vec3};
use rayon::prelude::*;
use rustc_hash::FxHashMap;

const CORNERS: [IVec3; 8] = [
    IVec3::new(0, 0, 0),
    IVec3::new(1, 0, 0),
    IVec3::new(0, 1, 0),
    IVec3::new(1, 1, 0),
    IVec3::new(0, 0, 1),
    IVec3::new(1, 0, 1),
    IVec3::new(0, 1, 1),
    IVec3::new(1, 1, 1),
];
const EDGES: [(usize, usize); 12] = [
    (0, 1), (2, 3), (4, 5), (6, 7), // x
    (0, 2), (1, 3), (4, 6), (5, 7), // y
    (0, 4), (1, 5), (2, 6), (3, 7), // z
];

/// Vecindario 2x2x2 de bloques para leer vóxeles en coordenadas locales 0..=8 sin hash.
struct Neighborhood<'a> {
    blocks: [Option<&'a Block>; 8],
}

impl<'a> Neighborhood<'a> {
    fn new(vol: &'a TsdfVolume, b: IVec3) -> Self {
        let mut blocks = [None; 8];
        for (k, o) in CORNERS.iter().enumerate() {
            blocks[k] = vol.index.get(&(b + *o)).map(|&i| &*vol.blocks[i as usize]);
        }
        Self { blocks }
    }

    #[inline]
    fn get(&self, l: IVec3) -> Option<(f32, f32, [f32; 3])> {
        let bx = (l.x >= BLOCK) as usize;
        let by = (l.y >= BLOCK) as usize;
        let bz = (l.z >= BLOCK) as usize;
        let blk = self.blocks[bx + 2 * by + 4 * bz]?;
        let li = local_index(l.x - bx as i32 * BLOCK, l.y - by as i32 * BLOCK, l.z - bz as i32 * BLOCK);
        Some((blk.tsdf(li), blk.weight(li), blk.color(li)))
    }
}

struct CellVertex {
    cell: IVec3,
    pos: Vec3,
    normal: Vec3,
    color: [u8; 3],
    /// Signo de las aristas +x, +y, +z que parten de la esquina mínima (para generar quads).
    /// 0 = sin cruce, 1 = cruce con esquina mínima positiva, -1 = negativa.
    edge_sign: [i8; 3],
}

/// Extrae la isosuperficie tsdf = 0 usando solo vóxeles con peso >= `min_weight`.
pub fn extract_mesh(vol: &TsdfVolume, min_weight: f32) -> Mesh {
    extract_cells(vol, min_weight, |_| true).0
}

/// Como `extract_mesh`, pero solo genera las caras cuya celda cumple `owns`. Devuelve también la
/// celda de cada vértice: identifica el mismo vértice en teselas vecinas para soldarlas.
pub fn extract_cells(vol: &TsdfVolume, min_weight: f32, owns: impl Fn(IVec3) -> bool + Sync) -> (Mesh, Vec<IVec3>) {
    let vs = vol.params.voxel_size;
    let min_weight = min_weight.max(1e-6);

    // 1) Vértices por celda, en paralelo por bloque.
    let per_block: Vec<Vec<CellVertex>> = vol
        .coords
        .par_iter()
        .map(|&b| {
            let nb = Neighborhood::new(vol, b);
            let mut out = Vec::new();
            let origin = b * BLOCK;
            let mut vals = [0f32; 8];
            let mut cols = [[0f32; 3]; 8];
            for z in 0..BLOCK {
                for y in 0..BLOCK {
                    'x: for x in 0..BLOCK {
                        let l = IVec3::new(x, y, z);
                        let mut pos_mask = 0u8;
                        for (k, o) in CORNERS.iter().enumerate() {
                            let Some((t, w, c)) = nb.get(l + *o) else { continue 'x };
                            if w < min_weight {
                                continue 'x;
                            }
                            vals[k] = t;
                            cols[k] = c;
                            pos_mask |= ((t >= 0.0) as u8) << k;
                        }
                        if pos_mask == 0 || pos_mask == 0xff {
                            continue;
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
                        let local = acc / n;
                        // Gradiente del TSDF (apunta hacia fuera de la superficie).
                        let grad = Vec3::new(
                            (vals[1] + vals[3] + vals[5] + vals[7]) - (vals[0] + vals[2] + vals[4] + vals[6]),
                            (vals[2] + vals[3] + vals[6] + vals[7]) - (vals[0] + vals[1] + vals[4] + vals[5]),
                            (vals[4] + vals[5] + vals[6] + vals[7]) - (vals[0] + vals[1] + vals[2] + vals[3]),
                        );
                        let mut c = [0f32; 3];
                        for cc in &cols {
                            for k in 0..3 {
                                c[k] += cc[k] * 0.125;
                            }
                        }
                        let s0 = vals[0] >= 0.0;
                        let es = |k: usize| -> i8 {
                            if (vals[k] >= 0.0) == s0 { 0 } else if s0 { 1 } else { -1 }
                        };
                        let g = origin + l;
                        out.push(CellVertex {
                            cell: g,
                            // Las muestras del vóxel están en su centro: +0.5.
                            pos: (g.as_vec3() + Vec3::splat(0.5) + local) * vs,
                            normal: grad.normalize_or_zero(),
                            color: [c[0] as u8, c[1] as u8, c[2] as u8],
                            edge_sign: [es(1), es(2), es(4)],
                        });
                    }
                }
            }
            out
        })
        .collect();

    let total: usize = per_block.iter().map(|v| v.len()).sum();
    let mut mesh = Mesh {
        positions: Vec::with_capacity(total),
        normals: Vec::with_capacity(total),
        colors: Vec::with_capacity(total),
        indices: Vec::new(),
    };
    let mut cell_index: FxHashMap<IVec3, u32> = FxHashMap::default();
    cell_index.reserve(total);
    let mut flat: Vec<CellVertex> = Vec::with_capacity(total);
    for v in per_block.into_iter().flatten() {
        cell_index.insert(v.cell, flat.len() as u32);
        mesh.positions.push(v.pos.to_array());
        mesh.normals.push(v.normal.to_array());
        mesh.colors.push(v.color);
        flat.push(v);
    }

    // 2) Quads: la arista de la esquina mínima de la celda c en el eje `a` la comparten
    //    las celdas c, c-e1, c-e2, c-e1-e2 (e1, e2 = los otros dos ejes).
    let axes = [IVec3::X, IVec3::Y, IVec3::Z];
    let tris: Vec<[u32; 6]> = flat
        .par_iter()
        .enumerate()
        .flat_map_iter(|(i0, v)| {
            let mut out: Vec<[u32; 6]> = Vec::new();
            for a in 0..if owns(v.cell) { 3 } else { 0 } {
                let s = v.edge_sign[a];
                if s == 0 {
                    continue;
                }
                let (e1, e2) = (axes[(a + 1) % 3], axes[(a + 2) % 3]);
                let (Some(&i1), Some(&i2), Some(&i3)) = (
                    cell_index.get(&(v.cell - e1)),
                    cell_index.get(&(v.cell - e1 - e2)),
                    cell_index.get(&(v.cell - e2)),
                ) else {
                    continue;
                };
                let i0 = i0 as u32;
                // Esquina mínima positiva → la superficie mira hacia -eje; si no, hacia +eje.
                if s > 0 {
                    out.push([i0, i3, i2, i0, i2, i1]);
                } else {
                    out.push([i0, i1, i2, i0, i2, i3]);
                }
            }
            out.into_iter()
        })
        .collect();
    mesh.indices = tris.into_iter().flatten().collect();
    (mesh, flat.into_iter().map(|v| v.cell).collect())
}
