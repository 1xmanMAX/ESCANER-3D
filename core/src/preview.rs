//! Malla de lo escaneado hasta ahora, para enseñarla mientras se escanea.

use crate::mesh::Mesh;
use crate::surface_nets::extract_cells;
use crate::tsdf::{NearBlock, TsdfVolume};
use glam::Vec3;
use rayon::prelude::*;

/// Peso con el que una zona se da por bien vista: a medio metro, unos 2 segundos de LiDAR fiable. Más lejos cuesta más
/// (el peso cae con el cuadrado de la distancia), así que acercarse la mejora antes.
pub(crate) const GOOD: f32 = 16.0;

/// Trozo de escaneo alrededor de `center`, a menos de `radius` metros (se reduce si pasaría de `max_blocks` bloques).
/// `quality`: en vez del color real, de rojo (poco visto) a verde (bien visto).
pub fn preview(vol: &TsdfVolume, center: Vec3, radius: f32, quality: bool, max_blocks: usize) -> Mesh {
    let size = vol.block_size_m();
    let mut d: Vec<f32> = vol.coords.iter().map(|c| ((c.as_vec3() + 0.5) * size).distance(center)).filter(|d| *d < radius).collect();
    let mut radius = radius;
    if d.len() > max_blocks {
        radius = *d.select_nth_unstable_by(max_blocks, f32::total_cmp).1;
    }
    let r = radius / vol.params.voxel_size;
    let c = center / vol.params.voxel_size;
    // `extract_cells` filtra las caras, pero da los vértices de todo el volumen: quedarse solo con los usados.
    let mut mesh = used(extract_cells(vol, 0.5, |g| (g.as_vec3() - c).length_squared() < r * r).0);
    if quality {
        let vs = vol.params.voxel_size;
        let positions = &mesh.positions;
        mesh.colors.par_iter_mut().enumerate().for_each_init(|| NearBlock::new(vol), |near, (i, c)| {
            let g = (Vec3::from(positions[i]) / vs).floor().as_ivec3();
            let w = near.get(g).map_or(0.0, |v| v.1);
            *c = ramp((w / GOOD).min(1.0).sqrt());
        });
    }
    mesh
}

fn used(m: Mesh) -> Mesh {
    let mut new = vec![u32::MAX; m.positions.len()];
    let mut out = Mesh { indices: Vec::with_capacity(m.indices.len()), ..Default::default() };
    for &i in &m.indices {
        let n = &mut new[i as usize];
        if *n == u32::MAX {
            *n = out.positions.len() as u32;
            out.positions.push(m.positions[i as usize]);
            out.normals.push(m.normals[i as usize]);
            out.colors.push(m.colors[i as usize]);
        }
        out.indices.push(*n);
    }
    out
}

/// 0 rojo, 0,5 amarillo, 1 verde.
pub(crate) fn ramp(q: f32) -> [u8; 3] {
    let (a, b, t) = if q < 0.5 { ([225.0, 60.0, 50.0], [245.0, 200.0, 60.0], q * 2.0) } else { ([245.0, 200.0, 60.0], [60.0, 190.0, 100.0], q * 2.0 - 1.0) };
    std::array::from_fn(|k: usize| (a[k] + (b[k] - a[k]) * t) as u8)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::camera::Intrinsics;
    use crate::tsdf::{DepthFrame, TsdfParams};
    use glam::Mat4;

    #[test]
    fn shows_quality_and_respects_radius() {
        let depth = vec![0.6f32; 256 * 192];
        let f = DepthFrame { depth: &depth, width: 256, height: 192, stride: 256, confidence: None, min_confidence: 0,
            intrinsics: Intrinsics { fx: 212.0, fy: 212.0, cx: 128.0, cy: 96.0 }, cam_to_world: Mat4::IDENTITY, color: None };
        let mut vol = TsdfVolume::new(TsdfParams::default());
        vol.integrate(&f);
        let at = Vec3::new(0.0, 0.0, 0.6);
        let poor = preview(&vol, at, 0.2, true, 10_000);
        assert!(!poor.indices.is_empty() && poor.positions.iter().all(|p| Vec3::from(*p).distance(at) < 0.2 + 0.05));
        assert!(poor.colors.iter().all(|c| c[0] > 200 && c[1] < 170), "poco visto debe salir rojizo: {:?}", poor.colors[0]);
        (0..60).for_each(|_| _ = vol.integrate(&f));
        let good = preview(&vol, at, 0.2, true, 10_000);
        assert!(good.colors.iter().filter(|c| c[1] > 180 && c[0] < 90).count() * 10 > good.colors.len() * 9);
        assert!(preview(&vol, at, 0.2, false, 3).indices.len() < good.indices.len() / 2);
    }
}
