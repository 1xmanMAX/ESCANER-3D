//! Zonas del resultado que no se parecen a las fotos, y desde dónde volver a mirarlas.
//!
//! Se dibujan las gaussianas desde cada foto, el error de cada celda se lleva a su punto 3D con la profundidad dibujada y se suma en
//! vóxeles (idea de sumar el error en 3D: EViL, https://arxiv.org/abs/2612.39566; aquí no hay código suyo). Solo ve lo que sale en alguna foto: lo que nadie fotografió no tiene error, y de eso se encarga `que_falta`.

use crate::colmap::{Photo, read_photos};
use crate::que_falta::{MAX_ZONES, Reason, Zone};
use brush_render::camera::Camera;
use brush_train::geometry::render_depth;
use glam::{IVec3, UVec2, Vec3};
use rustc_hash::FxHashMap;
use std::path::Path;

/// Lado (px) de la celda en la que se promedia el error.
const CELL: usize = 4;
/// Lado mayor (px) al que se comparan las fotos.
const SIDE: f32 = 640.0;
/// Lado del vóxel, en celdas de error a la profundidad mediana.
const VOXEL_CELLS: f32 = 4.0;
/// Un vóxel está mal si su error medio pasa de `RATIO` veces el mediano y de `MIN_ERROR`.
const RATIO: f32 = 2.5;
const MIN_ERROR: f32 = 0.05;
/// Vóxeles que forman una zona como poco.
const MIN_VOXELS: usize = 4;
/// Salto de profundidad entre celdas vecinas, respecto a la profundidad, a partir del cual hay un contorno.
const MAX_JUMP: f32 = 0.1;

/// Error visto en un punto: posición, error, foto y hacia dónde queda la cámara.
pub struct Sample {
    pub p: Vec3,
    pub error: f32,
    pub view: u32,
    pub to_camera: Vec3,
}

#[derive(Default)]
struct Cell {
    error: f32,
    n: f32,
    first: u32,
    several: bool,
    look: Vec3,
}

/// Una zona y su error medio (0–1, como `error_map`).
#[derive(Clone, Copy, Debug)]
pub struct ErrorZone {
    pub zone: Zone,
    pub error: f32,
}

/// Error de las gaussianas en las fotos del dataset, punto a punto, y lado de vóxel que le conviene.
pub fn samples(dataset: &Path, ply: &Path) -> Result<(Vec<Sample>, f32), String> {
    let views = read_photos(dataset)?;
    let rt = tokio::runtime::Builder::new_current_thread().enable_all().build().map_err(|e| e.to_string())?;
    let splats = crate::splat_geometry::load_splats(&rt, ply)?;
    let (mut out, mut sizes) = (Vec::new(), Vec::new());
    for (i, v) in views.iter().enumerate() {
        let size = fit(v);
        let photo = image::open(dataset.join("images").join(&v.name)).map_err(|e| e.to_string())?;
        let photo = photo.resize_exact(size.x, size.y, image::imageops::FilterType::Triangle).into_rgb8();
        let cam = crate::splat_geometry::camera(v);
        let img = rt.block_on(crate::splat_geometry::render_rgba(&splats, &cam, size))?;
        let rgb = photo.as_raw();
        let (error, cells) = error_map(&img, |i| [0, 1, 2].map(|k| rgb[i * 3 + k] as f32 / 255.0), size.x as usize, size.y as usize);
        let depth = rt.block_on(render_depth(&splats, &cam, cells, 20.0)).map_err(|e| e.to_string())?;
        let eye = v.cam_to_world.w_axis.truncate();
        let focal = cam.focal(size).x / CELL as f32;
        for (j, ((p, e), z)) in lift(&depth, &cam, cells).zip(&error).zip(&depth).enumerate() {
            if let Some(p) = p.filter(|_| !on_edge(&depth, cells, j)) {
                out.push(Sample { p, error: *e, view: i as u32, to_camera: (eye - p).normalize_or_zero() });
                sizes.push(z * VOXEL_CELLS / focal);
            }
        }
    }
    if sizes.is_empty() {
        return Err("Las fotos no ven el modelo".to_owned());
    }
    let mid = sizes.len() / 2;
    let edge = *sizes.select_nth_unstable_by(mid, f32::total_cmp).1;
    Ok((out, edge))
}

/// Error por celda, 0,8·L1 + 0,2·(1 − SSIM), y tamaño de la rejilla. `pred`: RGBA en coma flotante; `gt(i)`: RGB del píxel i.
/// El SSIM se calcula en ventanas de 3×3 celdas.
fn error_map(pred: &[f32], gt: impl Fn(usize) -> [f32; 3], w: usize, h: usize) -> (Vec<f32>, UVec2) {
    let (cw, ch) = (w / CELL, h / CELL);
    // Por celda y canal: x, y, x², y², xy, |x − y|.
    let mut sums = vec![[[0f32; 6]; 3]; cw * ch];
    for y in 0..ch * CELL {
        for x in 0..cw * CELL {
            let g = gt(y * w + x);
            let cell = &mut sums[y / CELL * cw + x / CELL];
            for k in 0..3 {
                let (a, b) = (pred[(y * w + x) * 4 + k].clamp(0.0, 1.0), g[k]);
                for (s, v) in cell[k].iter_mut().zip([a, b, a * a, b * b, a * b, (a - b).abs()]) {
                    *s += v;
                }
            }
        }
    }
    let mut out = Vec::with_capacity(cw * ch);
    for y in 0..ch {
        for x in 0..cw {
            let mut e = 0.0;
            for k in 0..3 {
                let (mut s, mut n) = ([0f32; 6], 0.0);
                for v in y.saturating_sub(1)..(y + 2).min(ch) {
                    for u in x.saturating_sub(1)..(x + 2).min(cw) {
                        s.iter_mut().zip(sums[v * cw + u][k]).for_each(|(s, v)| *s += v);
                        n += (CELL * CELL) as f32;
                    }
                }
                let [ma, mb, aa, bb, ab, _] = s.map(|v| v / n);
                let (va, vb, cov) = (aa - ma * ma, bb - mb * mb, ab - ma * mb);
                let (c1, c2) = (1e-4, 9e-4);
                let ssim = (2.0 * ma * mb + c1) * (2.0 * cov + c2) / ((ma * ma + mb * mb + c1) * (va + vb + c2));
                e += 0.8 * sums[y * cw + x][k][5] / (CELL * CELL) as f32 + 0.2 * (1.0 - ssim);
            }
            out.push((e / 3.0).max(0.0));
        }
    }
    (out, UVec2::new(cw as u32, ch as u32))
}

/// Punto del mundo que se ve en cada celda, con la profundidad de esa misma rejilla (0 = sin dato).
fn lift(depth: &[f32], camera: &Camera, size: UVec2) -> impl Iterator<Item = Option<Vec3>> {
    let to_world = camera.world_to_local().inverse();
    let (f, c) = (camera.focal(size), camera.center(size));
    depth.iter().enumerate().map(move |(i, z)| {
        let (x, y) = ((i as u32 % size.x) as f32 + 0.5, (i as u32 / size.x) as f32 + 0.5);
        (*z > 0.0).then(|| to_world.transform_point3(Vec3::new((x - c.x) / f.x * z, (y - c.y) / f.y * z, *z)))
    })
}

/// En los contornos la profundidad salta y el error caería en un sitio que no es.
fn on_edge(depth: &[f32], size: UVec2, i: usize) -> bool {
    let (w, x, y) = (size.x as usize, i % size.x as usize, i / size.x as usize);
    let near = (y.saturating_sub(1)..(y + 2).min(size.y as usize)).flat_map(|v| (x.saturating_sub(1)..(x + 2).min(w)).map(move |u| depth[v * w + u]));
    near.into_iter().any(|z| (z - depth[i]).abs() > MAX_JUMP * depth[i])
}

fn fit(v: &Photo) -> UVec2 {
    let s = (SIDE / v.width.max(v.height) as f32).min(1.0);
    UVec2::new((v.width as f32 * s) as u32, (v.height as f32 * s) as u32)
}

/// Zonas con más error, de mayor a menor (como mucho `MAX_ZONES`).
pub fn zones(samples: &[Sample], edge: f32) -> Vec<ErrorZone> {
    let mut cells: FxHashMap<IVec3, Cell> = Default::default();
    for s in samples {
        let c = cells.entry((s.p / edge).floor().as_ivec3()).or_insert_with(|| Cell { first: s.view, ..Default::default() });
        c.error += s.error;
        c.n += 1.0;
        c.several |= s.view != c.first;
        c.look += s.to_camera;
    }
    // Lo que ve una sola foto no se puede contrastar.
    cells.retain(|_, c| c.several);
    if cells.is_empty() {
        return Vec::new();
    }
    let mut means: Vec<f32> = cells.values().map(|c| c.error / c.n).collect();
    let mid = means.len() / 2;
    let typical = *means.select_nth_unstable_by(mid, f32::total_cmp).1;
    let limit = (RATIO * typical).max(MIN_ERROR);
    let mut bad: Vec<IVec3> = cells.iter().filter(|(_, c)| c.error / c.n > limit).map(|(k, _)| *k).collect();
    bad.sort_unstable_by_key(|k| k.to_array());
    let mut free: rustc_hash::FxHashSet<IVec3> = bad.iter().copied().collect();
    let mut out: Vec<(f32, ErrorZone)> = Vec::new();
    for start in bad {
        if !free.remove(&start) {
            continue;
        }
        let mut group = vec![start];
        let mut i = 0;
        while i < group.len() {
            for j in 0..27 {
                let n = group[i] + IVec3::new(j % 3 - 1, j / 3 % 3 - 1, j / 9 - 1);
                if free.remove(&n) {
                    group.push(n);
                }
            }
            i += 1;
        }
        if group.len() < MIN_VOXELS {
            continue;
        }
        let at = |k: &IVec3| (k.as_vec3() + 0.5) * edge;
        let excess = |k: &IVec3| cells[k].error / cells[k].n - typical;
        let total: f32 = group.iter().map(excess).sum();
        let center = group.iter().map(|k| at(k) * excess(k)).sum::<Vec3>() / total;
        let spread = group.iter().map(|k| at(k).distance_squared(center) * excess(k)).sum::<f32>() / total;
        let size = (2.0 * (2.0 * spread).sqrt()).max(0.04);
        let look = group.iter().map(|k| cells[k].look).sum::<Vec3>().normalize_or(Vec3::Y);
        let eye = center + look * (0.45 + 0.5 * size);
        let zone = Zone { center: center.to_array(), normal: look.to_array(), eye: eye.to_array(), size, reason: Reason::Wrong };
        out.push((total, ErrorZone { zone, error: typical + total / group.len() as f32 }));
    }
    out.sort_by(|a, b| b.0.total_cmp(&a.0));
    out.truncate(MAX_ZONES);
    out.into_iter().map(|z| z.1).collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn skips_depth_jumps() {
        let depth: Vec<f32> = (0..8 * 3).map(|i| if i % 8 < 4 { 1.0 } else { 2.0 }).collect();
        let edges: Vec<usize> = (8..16).filter(|i| on_edge(&depth, UVec2::new(8, 3), *i)).map(|i| i - 8).collect();
        assert_eq!(edges, [3, 4]);
    }

    #[test]
    fn finds_the_wrong_patches_in_order() {
        // Pared en z = 0 vista de frente por dos fotos, con dos manchas malas y una celda suelta.
        let mut s = Vec::new();
        for view in 0..2 {
            for i in 0..100 * 100 {
                let p = Vec3::new((i % 100) as f32 * 0.01, (i / 100) as f32 * 0.01, 0.0);
                let near = |x: f32, y: f32, r: f32| p.distance(Vec3::new(x, y, 0.0)) < r;
                let error = if near(0.2, 0.2, 0.05) || near(0.7, 0.6, 0.12) || near(0.9, 0.1, 0.011) { 0.3 } else { 0.02 };
                s.push(Sample { p, error, view, to_camera: Vec3::Z });
            }
        }
        let z = zones(&s, 0.02);
        assert_eq!(z.len(), 2, "{z:?}");
        assert!(Vec3::from(z[0].zone.center).distance(Vec3::new(0.7, 0.6, 0.01)) < 0.02, "{z:?}");
        assert!((0.18..0.3).contains(&z[0].zone.size) && z[1].zone.size < 0.14, "{z:?}");
        assert!(z[0].zone.eye[2] > 0.5 && z[0].error > 0.2);
    }

    #[test]
    fn error_map_marks_the_wrong_cell() {
        let (w, h) = (32, 16);
        let gt = |i: usize| [((i % w) / 2 % 2) as f32; 3];
        let mut pred: Vec<f32> = (0..w * h).flat_map(|i| [gt(i)[0], gt(i)[1], gt(i)[2], 1.0]).collect();
        assert!(error_map(&pred, gt, w, h).0.iter().all(|e| *e < 1e-3));
        for y in 0..4 {
            (0..4).for_each(|x| pred[(y * w + x) * 4] = 0.5);
        }
        let (e, size) = error_map(&pred, gt, w, h);
        assert_eq!((size.x, size.y), (8, 4));
        assert!(e[0] > 0.1 && e.iter().skip(1).all(|v| *v < e[0]) && e[7] < 1e-3);
    }
}
