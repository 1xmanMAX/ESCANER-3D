//! Proyección del TSDF desde una cámara (trazado de rayos): profundidad y normales limpias, con el
//! ruido del LiDAR ya promediado. Es la guía geométrica del entrenamiento de splats.

use crate::camera::Intrinsics;
use crate::tsdf::{NearBlock, TsdfVolume};
use glam::{IVec3, Mat4, Vec3};
use rayon::prelude::*;

pub struct SurfaceView {
    pub width: usize,
    pub height: usize,
    /// z de cámara (OpenCV) en metros; 0 = sin superficie fiable.
    pub depth: Vec<f32>,
    /// Normal unitaria en el marco de la cámara (xyz por píxel), mirando hacia ella.
    pub normal: Vec<f32>,
}

/// Distancia trilineal (normalizada) si los 8 vóxeles vecinos tienen peso suficiente.
fn sample(near: &mut NearBlock, voxel: f32, p: Vec3, min_weight: f32) -> Option<f32> {
    let q = p / voxel - 0.5;
    let base = q.floor();
    let f = q - base;
    let mut d = 0.0;
    for k in 0..8 {
        let o = IVec3::new(k & 1, (k >> 1) & 1, k >> 2);
        let (t, w) = near.get(base.as_ivec3() + o)?;
        if w < min_weight {
            return None;
        }
        let c = if o.x == 1 { f.x } else { 1.0 - f.x }
            * if o.y == 1 { f.y } else { 1.0 - f.y }
            * if o.z == 1 { f.z } else { 1.0 - f.z };
        d += c * t;
    }
    Some(d)
}

fn cast(vol: &TsdfVolume, near: &mut NearBlock, o: Vec3, dir: Vec3, max_t: f32, min_weight: f32) -> Option<(f32, Vec3)> {
    let vs = vol.params.voxel_size;
    let block_m = vol.block_size_m();
    let mut t = vol.params.min_depth.max(0.05);
    let mut prev: Option<(f32, f32)> = None;
    while t < max_t {
        let p = o + dir * t;
        if !near.has((p / block_m).floor().as_ivec3()) {
            // Bloque vacío: saltar a la salida de ese bloque.
            let b = (p / block_m).floor() * block_m;
            let exit = Vec3::select(dir.cmpgt(Vec3::ZERO), b + block_m, b);
            let s = ((exit - p) / dir).abs();
            t += s.min_element().max(0.0) + vs * 0.1;
            prev = None;
            continue;
        }
        match sample(near, vs, p, min_weight) {
            Some(d) => {
                if let Some((pt, pd)) = prev {
                    if pd > 0.0 && d <= 0.0 {
                        let hit = pt + (t - pt) * pd / (pd - d);
                        let h = o + dir * hit;
                        let mut g = |a: Vec3| Some(sample(near, vs, h + a * vs, min_weight)? - sample(near, vs, h - a * vs, min_weight)?);
                        let n = Vec3::new(g(Vec3::X)?, g(Vec3::Y)?, g(Vec3::Z)?).try_normalize()?;
                        return (n.dot(dir) < 0.0).then_some((hit, n));
                    }
                    if pd < 0.0 && d > 0.0 {
                        return None; // sale por detrás de una superficie: vista desde el reverso
                    }
                }
                prev = Some((t, d));
                t += (d.abs() * vol.params.truncation * 0.8).max(vs * 0.5);
            }
            None => {
                prev = None;
                t += vs * 0.5;
            }
        }
    }
    None
}

pub fn raycast(vol: &TsdfVolume, k: Intrinsics, cam_to_world: Mat4, width: usize, height: usize, min_weight: f32) -> SurfaceView {
    let w2c = cam_to_world.inverse();
    let o = cam_to_world.w_axis.truncate();
    let max_t = vol.params.max_depth * 1.5 + 1.0;
    let px: Vec<(f32, Vec3)> = (0..width * height)
        .into_par_iter()
        .map_init(|| NearBlock::new(vol), |near, i| {
            let dc = Vec3::new(((i % width) as f32 + 0.5 - k.cx) / k.fx, ((i / width) as f32 + 0.5 - k.cy) / k.fy, 1.0);
            let len = dc.length();
            let dw = cam_to_world.transform_vector3(dc / len);
            match cast(vol, near, o, dw, max_t, min_weight) {
                Some((t, n)) => (t / len, w2c.transform_vector3(n)),
                None => (0.0, Vec3::ZERO),
            }
        })
        .collect();
    // El TSDF redondea los bordes y no ve bien lo rasante: ahí no debe corregir a las fotos.
    let ok = |i: usize| {
        let (d, n) = px[i];
        if d <= 0.0 {
            return false;
        }
        let (x, y) = (i % width, i / width);
        let ray = Vec3::new((x as f32 + 0.5 - k.cx) / k.fx, (y as f32 + 0.5 - k.cy) / k.fy, 1.0).normalize();
        if -n.dot(ray) < 0.2 {
            return false;
        }
        let jump = |j: usize| px[j].0 <= 0.0 || (px[j].0 - d).abs() > (0.05 * d).max(0.02);
        !((x > 0 && jump(i - 1)) || (x + 1 < width && jump(i + 1)) || (y > 0 && jump(i - width)) || (y + 1 < height && jump(i + width)))
    };
    let keep: Vec<bool> = (0..px.len()).map(ok).collect();
    let mut depth = Vec::with_capacity(px.len());
    let mut normal = Vec::with_capacity(px.len() * 3);
    for (i, (d, n)) in px.iter().enumerate() {
        depth.push(if keep[i] { *d } else { 0.0 });
        normal.extend_from_slice(&if keep[i] { n.to_array() } else { [0.0; 3] });
    }
    SurfaceView { width, height, depth, normal }
}
