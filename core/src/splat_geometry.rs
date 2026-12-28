//! Puente entre el TSDF del LiDAR y el entrenador: guía geométrica durante el entrenamiento y
//! malla fina a partir de los splats ya entrenados.

use crate::camera::{ColorImage, Intrinsics};
use crate::colmap::{Photo, read_photos};
use crate::mesh::Mesh;
use crate::raycast::raycast;
use crate::surface_nets::extract_mesh;
use crate::tsdf::{DepthFrame, TsdfParams, TsdfVolume};
use brush_render::camera::{Camera, focal_to_fov};
use brush_render::gaussian_splats::{SplatRenderMode, Splats, TextureMode};
use brush_render::kernels::camera_model::CameraModel;
use brush_train::geometry::{GeometryConfig, GeometryPrior, render_cover, render_depth, set_config};
use glam::{Mat4, UVec2, Vec3, vec2};
use rustc_hash::FxHashMap;
use std::path::Path;
use std::sync::{Arc, Mutex};

/// Vista guardada en 6 bytes por píxel: el trazado de rayos cuesta decenas de ms y cada cámara se
/// repite muchas veces durante el entrenamiento.
struct Packed {
    depth: Vec<u16>, // 0,25 mm
    normal: Vec<[i8; 3]>,
}

const DEPTH_UNIT: f32 = 0.000_25;
const CACHE_BYTES: usize = 128 << 20;

fn intrinsics(c: &Camera, size: UVec2) -> Intrinsics {
    let (f, p) = (c.focal(size), c.center(size));
    Intrinsics { fx: f.x, fy: f.y, cx: p.x, cy: p.y }
}

/// Desactiva la guía al salir, también si el entrenamiento falla.
pub struct GuideGuard;
impl Drop for GuideGuard {
    fn drop(&mut self) {
        set_config(None);
    }
}

/// Usa el TSDF como guía de los entrenamientos hasta que se suelte el valor devuelto.
pub fn enable_guide(tsdf: &Path, min_weight: f32) -> std::io::Result<GuideGuard> {
    let vol = TsdfVolume::load(tsdf)?;
    let voxel = vol.params.voxel_size;
    let cache: Mutex<(FxHashMap<[u32; 9], Arc<Packed>>, usize)> = Mutex::default();
    let provider = move |c: &Camera, size: UVec2| -> Option<GeometryPrior> {
        let (p, r) = (c.position, c.rotation);
        let key = [p.x, p.y, p.z, r.x, r.y, r.z, r.w].map(f32::to_bits);
        let key = [key[0], key[1], key[2], key[3], key[4], key[5], key[6], size.x, size.y];
        let hit = cache.lock().unwrap().0.get(&key).cloned();
        let v = hit.unwrap_or_else(|| {
            let pose = Mat4::from_rotation_translation(c.rotation, c.position);
            let s = raycast(&vol, intrinsics(c, size), pose, size.x as usize, size.y as usize, min_weight);
            let v = Arc::new(Packed {
                depth: s.depth.iter().map(|d| (d / DEPTH_UNIT).round().min(65535.0) as u16).collect(),
                normal: s.normal.chunks_exact(3).map(|n| [n[0], n[1], n[2]].map(|x| (x * 127.0).round() as i8)).collect(),
            });
            let mut c = cache.lock().unwrap();
            let bytes = v.depth.len() * 5;
            if c.1 + bytes < CACHE_BYTES {
                c.1 += bytes;
                c.0.insert(key, v.clone());
            }
            v
        });
        Some(GeometryPrior {
            depth: v.depth.iter().map(|d| *d as f32 * DEPTH_UNIT).collect(),
            normal: v.normal.iter().flat_map(|n| n.map(|x| x as f32 / 127.0)).collect(),
        })
    };
    // Pesos medidos con la prueba `evolucion` (docs/coordinacion/entrenamiento.md): más profundidad acerca la
    // superficie al LiDAR a costa del parecido con las fotos, y también a sus errores si los tiene.
    set_config(Some(GeometryConfig {
        provider: Arc::new(provider),
        every: 2,
        max_size: 400,
        band: (3.0 * voxel).max(0.03),
        depth_weight: 8.0,
        normal_weight: 0.05,
        free_space_weight: 0.1,
        opaque_weight: 0.1,
        flatten_weight: 0.0,
    }));
    Ok(GuideGuard)
}

pub(crate) fn camera(p: &Photo) -> Camera {
    let (_, r, t) = p.cam_to_world.to_scale_rotation_translation();
    let (w, h, k) = (p.width, p.height, p.intrinsics);
    Camera::new(
        t,
        r,
        focal_to_fov(k.fx as f64, w, &CameraModel::Pinhole),
        focal_to_fov(k.fy as f64, h, &CameraModel::Pinhole),
        vec2(k.cx / w as f32, k.cy / h as f32),
        CameraModel::Pinhole,
    )
}

pub(crate) fn load_splats(rt: &tokio::runtime::Runtime, ply: &Path) -> Result<Splats, String> {
    let device = crate::splat::device(rt);
    let bytes = std::fs::read(ply).map_err(|e| e.to_string())?;
    let msg = rt.block_on(brush_serde::load_splat_from_ply(&bytes[..], None)).map_err(|e| e.to_string())?;
    Ok(msg.data.into_splats(&device, SplatRenderMode::Default))
}

/// Imagen de los splats (RGBA en coma flotante) desde una cámara.
pub(crate) async fn render_rgba(splats: &Splats, cam: &Camera, size: UVec2) -> Result<Vec<f32>, String> {
    let r = brush_render::gaussian_splats::render_splats(splats.clone(), cam, size, Vec3::ZERO, None, TextureMode::Float);
    r.await.0.into_data_async().await.map_err(|e| format!("{e:?}"))?.try_to_vec().map_err(|e| format!("{e:?}"))
}

/// Parecido con las fotos (PSNR en dB, media de como mucho `max_views`).
pub fn psnr(dataset: &Path, ply: &Path, max_views: usize) -> Result<f32, String> {
    let views = read_photos(dataset)?;
    let rt = tokio::runtime::Builder::new_current_thread().enable_all().build().map_err(|e| e.to_string())?;
    let splats = load_splats(&rt, ply)?;
    let (mut total, mut n) = (0.0, 0);
    for v in views.iter().step_by(views.len().div_ceil(max_views.max(1))) {
        let photo = image::open(dataset.join("images").join(&v.name)).map_err(|e| e.to_string())?;
        let s = (960.0 / v.width.max(v.height) as f32).min(1.0);
        let size = UVec2::new((v.width as f32 * s) as u32, (v.height as f32 * s) as u32);
        let photo = photo.resize_exact(size.x, size.y, image::imageops::FilterType::Triangle).into_rgb8();
        let img = rt.block_on(render_rgba(&splats, &camera(v), size))?;
        let mse = img.chunks_exact(4).zip(photo.pixels())
            .map(|(a, b)| (0..3).map(|k| (a[k].clamp(0.0, 1.0) - b[k] as f32 / 255.0).powi(2)).sum::<f32>() / 3.0)
            .sum::<f32>() / (size.x * size.y) as f32;
        total += -10.0 * mse.max(1e-10).log10();
        n += 1;
    }
    Ok(total / n.max(1) as f32)
}

/// La escena vista desde las fotos del dataset, a 960 píxeles de lado como mucho. Llama a `f(foto, ancho, alto, RGBA de 0 a 1)`.
pub fn render_photos(dataset: &Path, ply: &Path, max_views: usize, f: impl FnMut(&Photo, usize, usize, Vec<f32>)) -> Result<(), String> {
    render_photos_at(dataset, ply, 960.0, max_views, f)
}

/// Lo mismo con otro lado máximo, en píxeles.
pub fn render_photos_at(dataset: &Path, ply: &Path, side: f32, max_views: usize, mut f: impl FnMut(&Photo, usize, usize, Vec<f32>)) -> Result<(), String> {
    let views = read_photos(dataset)?;
    let rt = tokio::runtime::Builder::new_current_thread().enable_all().build().map_err(|e| e.to_string())?;
    let splats = load_splats(&rt, ply)?;
    for v in views.iter().step_by(views.len().div_ceil(max_views.max(1))) {
        let s = (side / v.width.max(v.height) as f32).min(1.0);
        let size = UVec2::new((v.width as f32 * s) as u32, (v.height as f32 * s) as u32);
        let img = rt.block_on(render_rgba(&splats, &camera(v), size))?;
        f(v, size.x as usize, size.y as usize, img.to_vec());
    }
    Ok(())
}

/// Profundidad de los splats (z en metros, 0 = no opaco) vista desde las fotos del dataset.
/// Llama a `f(foto, ancho, alto, profundidad)` con como mucho `max_views` vistas repartidas.
pub fn render_depths(
    dataset: &Path, ply: &Path, max_depth: f32, max_views: usize, mut f: impl FnMut(&Photo, usize, usize, Vec<f32>),
) -> Result<(), String> {
    let views = read_photos(dataset)?;
    let rt = tokio::runtime::Builder::new_current_thread().enable_all().build().map_err(|e| e.to_string())?;
    let splats = load_splats(&rt, ply)?;
    for v in views.iter().step_by(views.len().div_ceil(max_views.max(1))) {
        let full = UVec2::new(v.width, v.height);
        let s = (960.0 / full.max_element() as f32).min(1.0);
        let size = (full.as_vec2() * s).round().as_uvec2().max(UVec2::splat(16));
        let depth = rt.block_on(render_depth(&splats, &camera(v), size, max_depth * 1.2)).map_err(|e| e.to_string())?;
        f(v, size.x as usize, size.y as usize, depth);
    }
    Ok(())
}

/// Opacidad de la superficie visible: parte de cada píxel que tapan las gaussianas cuyo centro está a
/// menos de `band` metros de la profundidad de referencia `truth(foto, x, y)` (píxeles de la foto).
/// 1 = opaca; lo que falta es luz que la atraviesa o que se queda en gaussianas flotantes.
pub fn surface_cover(
    dataset: &Path, ply: &Path, band: f32, max_views: usize, truth: impl Fn(&Photo, usize, usize) -> f32, mut f: impl FnMut(&Photo, Vec<f32>),
) -> Result<(), String> {
    let views = read_photos(dataset)?;
    let rt = tokio::runtime::Builder::new_current_thread().enable_all().build().map_err(|e| e.to_string())?;
    let splats = load_splats(&rt, ply)?;
    let centers = crate::splat_ply::PlyVertices::read(ply).and_then(|p| p.positions()).map_err(|e| e.to_string())?;
    for v in views.iter().step_by(views.len().div_ceil(max_views.max(1))) {
        let (w2c, k) = (v.cam_to_world.inverse(), v.intrinsics);
        let near = |p: &Vec3| {
            let c = w2c.transform_point3(*p);
            let (x, y) = (c.x / c.z * k.fx + k.cx, c.y / c.z * k.fy + k.cy);
            let inside = c.z > 0.05 && x >= 0.0 && y >= 0.0 && x < v.width as f32 && y < v.height as f32;
            f32::from(inside && (c.z - truth(v, x as usize, y as usize)).abs() < band)
        };
        let mask = centers.iter().map(near).collect();
        let cover = rt.block_on(render_cover(&splats, &camera(v), UVec2::new(v.width, v.height), mask)).map_err(|e| e.to_string())?;
        f(v, cover);
    }
    Ok(())
}

/// Malla a partir de splats entrenados: funde su profundidad en un TSDF fino (como 2DGS y PGSR), con
/// el color de las fotos.
pub fn mesh_from_splats(dataset: &Path, ply: &Path, voxel: f32, max_depth: f32, max_views: usize) -> Result<Mesh, String> {
    let mut vol = TsdfVolume::new(TsdfParams { voxel_size: voxel, truncation: 4.0 * voxel, min_depth: 0.05, max_depth, max_weight: 128.0 });
    render_depths(dataset, ply, max_depth, max_views, |v, w, h, depth| {
        let (sx, sy) = (w as f32 / v.width as f32, h as f32 / v.height as f32);
        let k = Intrinsics { fx: v.intrinsics.fx * sx, fy: v.intrinsics.fy * sy, cx: v.intrinsics.cx * sx, cy: v.intrinsics.cy * sy };
        let depth = drop_grazing(&depth, k, w, h);
        let photo = image::open(dataset.join("images").join(&v.name))
            .ok()
            .map(|i| i.resize_exact(w as u32, h as u32, image::imageops::FilterType::Triangle).into_rgba8().into_raw())
            .map(|mut p| {
                p.chunks_exact_mut(4).for_each(|c| c.swap(0, 2));
                p
            });
        vol.integrate(&DepthFrame {
            depth: &depth, width: w, height: h, stride: w, confidence: None, min_confidence: 0,
            intrinsics: k,
            cam_to_world: v.cam_to_world,
            color: photo.as_ref().map(|p| ColorImage::Bgra8 { data: p, stride: w * 4, width: w, height: h }),
        });
    })?;
    // Al menos dos vistas de acuerdo a ~1 m (peso 0,5 cada una).
    let mut mesh = extract_mesh(&vol, 0.6);
    mesh.taubin_smooth(3, 0.5, -0.53);
    if mesh.positions.is_empty() { Err("los splats no forman una superficie opaca".into()) } else { Ok(mesh) }
}

/// Quita la profundidad vista casi de canto (> 80°) y en los saltos: ahí la media de los splats
/// mezcla dos superficies.
fn drop_grazing(depth: &[f32], k: Intrinsics, w: usize, h: usize) -> Vec<f32> {
    let p = |x: usize, y: usize| {
        let d = depth[y * w + x];
        Vec3::new((x as f32 + 0.5 - k.cx) / k.fx * d, (y as f32 + 0.5 - k.cy) / k.fy * d, d)
    };
    let mut out = vec![0.0; w * h];
    for y in 1..h - 1 {
        for x in 1..w - 1 {
            let c = p(x, y);
            let (l, r, u, d) = (p(x - 1, y), p(x + 1, y), p(x, y - 1), p(x, y + 1));
            if c.z <= 0.0 || [l, r, u, d].iter().any(|q| q.z <= 0.0 || (q.z - c.z).abs() > 0.05 * c.z) {
                continue;
            }
            let n = (r - l).cross(d - u).normalize_or_zero();
            if n.dot(c.normalize()).abs() > 0.17 {
                out[y * w + x] = c.z;
            }
        }
    }
    out
}
