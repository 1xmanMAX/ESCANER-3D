//! Malla única de un proyecto: funde los TSDF de todas las secciones (ya colocadas por el grafo de
//! poses) en vez de juntar sus mallas, que dejaría superficies dobles donde solapan.
//!
//! Se procesa por teselas: en memoria solo están la tesela y la sección que se está fundiendo.
//! Las teselas comparten un bloque de margen y se sueldan por celda, así que no quedan costuras.

use crate::mesh::Mesh;
use crate::surface_nets::extract_cells;
use crate::tsdf::{BLOCK, TsdfParams, TsdfVolume};
use glam::{IVec3, Mat4, Vec3};
use rustc_hash::FxHashMap;
use std::io;
use std::path::PathBuf;

pub struct Part {
    pub path: PathBuf,
    /// Sección → proyecto.
    pub transform: Mat4,
    /// Caja de la sección en su marco local.
    pub min: Vec3,
    pub max: Vec3,
}

impl Part {
    fn world_box(&self, margin: f32) -> (Vec3, Vec3) {
        let (mut lo, mut hi) = (Vec3::INFINITY, Vec3::NEG_INFINITY);
        for k in 0..8 {
            let pick = |b: usize| if k >> b & 1 == 0 { self.min } else { self.max };
            let p = self.transform.transform_point3(Vec3::new(pick(0).x, pick(1).y, pick(2).z));
            lo = lo.min(p);
            hi = hi.max(p);
        }
        (lo - margin, hi + margin)
    }
}

/// `tile_m`: lado de la tesela en metros. `keep_loaded`: secciones que se guardan en memoria entre
/// teselas (evita releer del disco).
pub fn fuse(parts: &[Part], params: TsdfParams, tile_m: f32, keep_loaded: usize, min_weight: f32) -> io::Result<Mesh> {
    let mut out = Mesh::default();
    if parts.is_empty() {
        return Ok(out);
    }
    let block_m = params.voxel_size * BLOCK as f32;
    let tile = (tile_m / block_m).ceil().max(4.0) as i32;
    let boxes: Vec<(Vec3, Vec3)> = parts.iter().map(|p| p.world_box(params.truncation)).collect();
    let lo = boxes.iter().fold(Vec3::INFINITY, |a, b| a.min(b.0));
    let hi = boxes.iter().fold(Vec3::NEG_INFINITY, |a, b| a.max(b.1));
    let to_tile = |v: Vec3| (v / (tile as f32 * block_m)).floor().as_ivec3();
    let (t0, t1) = (to_tile(lo), to_tile(hi));

    let mut loaded: Vec<(usize, TsdfVolume)> = Vec::new();
    let mut welded: FxHashMap<IVec3, u32> = FxHashMap::default();
    for tz in t0.z..=t1.z {
        for tx in t0.x..=t1.x {
            for ty in t0.y..=t1.y {
                let b0 = IVec3::new(tx, ty, tz) * tile;
                let region = (b0 - 1, b0 + tile + 1);
                let (rlo, rhi) = (region.0.as_vec3() * block_m, region.1.as_vec3() * block_m);
                let mut vol = TsdfVolume::new(params);
                for (k, part) in parts.iter().enumerate() {
                    if !(boxes[k].0.cmple(rhi).all() && boxes[k].1.cmpge(rlo).all()) {
                        continue;
                    }
                    if !loaded.iter().any(|l| l.0 == k) {
                        if loaded.len() >= keep_loaded.max(1) {
                            loaded.remove(0);
                        }
                        loaded.push((k, TsdfVolume::load(&part.path)?));
                    }
                    let src = &loaded.iter().find(|l| l.0 == k).unwrap().1;
                    vol.merge_transformed(src, part.transform, region);
                }
                let (c0, c1) = (b0 * BLOCK, (b0 + tile) * BLOCK);
                let (mesh, cells) = extract_cells(&vol, min_weight, |c| c.cmpge(c0).all() && c.cmplt(c1).all());
                for i in mesh.indices {
                    let i = i as usize;
                    let idx = *welded.entry(cells[i]).or_insert_with(|| {
                        out.positions.push(mesh.positions[i]);
                        out.normals.push(mesh.normals[i]);
                        out.colors.push(mesh.colors[i]);
                        out.positions.len() as u32 - 1
                    });
                    out.indices.push(idx);
                }
            }
        }
    }
    Ok(out)
}
