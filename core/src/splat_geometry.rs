//! Puente entre el TSDF del LiDAR y el entrenador: guía geométrica durante el entrenamiento y
//! malla fina a partir de los splats ya entrenados.

use crate::camera::{ColorImage, Intrinsics};
use crate::mesh::Mesh;
use crate::raycast::raycast;
use crate::surface_nets::extract_mesh;
use crate::tsdf::{DepthFrame, TsdfParams, TsdfVolume};
use brush_render::camera::{Camera, focal_to_fov};
use brush_render::gaussian_splats::SplatRenderMode;
use brush_render::kernels::camera_model::CameraModel;
use brush_train::geometry::{GeometryConfig, GeometryPrior, render_depth, set_config};
use glam::{Mat4, Quat, UVec2, Vec3, vec2};
use rustc_hash::FxHashMap;
use std::path::{Path, PathBuf};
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
    set_config(Some(GeometryConfig {
        provider: Arc::new(provider),
        every: 2,
        max_size: 400,
        depth_weight: 0.2,
        normal_weight: 0.05,
        flatten_weight: 0.01,
    }));
    Ok(GuideGuard)
}

pub struct View {
    pub image: PathBuf,
    pub camera: Camera,
    pub size: UVec2,
}

/// Lee `sparse/0/{cameras,images}.txt` (PINHOLE), el formato que escribe la app.
pub fn read_views(dataset: &Path) -> Result<Vec<View>, String> {
    let read = |n: &str| std::fs::read_to_string(dataset.join("sparse/0").join(n)).map_err(|e| format!("{n}: {e}"));
    let nums = |f: &[&str]| -> Option<Vec<f64>> { f.iter().map(|x| x.parse().ok()).collect() };
    let mut cams: FxHashMap<&str, Vec<f64>> = FxHashMap::default();
    let (cameras, images) = (read("cameras.txt")?, read("images.txt")?);
    for l in cameras.lines().filter(|l| !l.starts_with('#')) {
        let f: Vec<&str> = l.split_whitespace().collect();
        if f.len() >= 8 && f[1] == "PINHOLE" {
            cams.insert(f[0], nums(&f[2..8]).ok_or("cameras.txt mal formado")?);
        }
    }
    let mut out = Vec::new();
    for l in images.lines().filter(|l| !l.starts_with('#')) {
        let f: Vec<&str> = l.split_whitespace().collect();
        if f.len() < 10 {
            continue; // línea de puntos 2D (vacía en nuestros datasets)
        }
        let (Some(p), Some(c)) = (nums(&f[1..8]), cams.get(f[8])) else { continue };
        let q = Quat::from_xyzw(p[1] as f32, p[2] as f32, p[3] as f32, p[0] as f32).normalize();
        let t = Vec3::new(p[4] as f32, p[5] as f32, p[6] as f32);
        let size = UVec2::new(c[0] as u32, c[1] as u32);
        out.push(View {
            image: dataset.join("images").join(f[9..].join(" ")),
            camera: Camera::new(
                -(q.inverse() * t),
                q.inverse(),
                focal_to_fov(c[2], size.x, &CameraModel::Pinhole),
                focal_to_fov(c[3], size.y, &CameraModel::Pinhole),
                vec2((c[4] / c[0]) as f32, (c[5] / c[1]) as f32),
                CameraModel::Pinhole,
            ),
            size,
        });
    }
    if out.is_empty() { Err("el dataset no tiene cámaras PINHOLE".into()) } else { Ok(out) }
}

/// Malla a partir de splats entrenados: renderiza la profundidad desde las cámaras de las fotos y la
/// funde en un TSDF fino (como 2DGS y PGSR), con el color de las fotos.
pub fn mesh_from_splats(dataset: &Path, ply: &Path, voxel: f32, max_depth: f32, max_views: usize) -> Result<Mesh, String> {
    let views = read_views(dataset)?;
    let rt = tokio::runtime::Builder::new_current_thread().enable_all().build().map_err(|e| e.to_string())?;
    let device = crate::splat::device(&rt);
    let bytes = std::fs::read(ply).map_err(|e| e.to_string())?;
    let splats = rt
        .block_on(brush_serde::load_splat_from_ply(&bytes[..], None))
        .map_err(|e| e.to_string())?
        .data
        .into_splats(&device, SplatRenderMode::Default);
    let mut vol = TsdfVolume::new(TsdfParams { voxel_size: voxel, truncation: 4.0 * voxel, min_depth: 0.05, max_depth, max_weight: 128.0 });
    let step = views.len().div_ceil(max_views.max(1));
    for v in views.iter().step_by(step) {
        let f = (960.0 / v.size.max_element() as f32).min(1.0);
        let size = (v.size.as_vec2() * f).round().as_uvec2().max(UVec2::splat(16));
        let depth = rt.block_on(render_depth(&splats, &v.camera, size, max_depth * 1.2)).map_err(|e| e.to_string())?;
        let k = intrinsics(&v.camera, size);
        let (w, h) = (size.x as usize, size.y as usize);
        let depth = drop_grazing(&depth, k, w, h);
        let photo = image::open(&v.image)
            .ok()
            .map(|i| i.resize_exact(size.x, size.y, image::imageops::FilterType::Triangle).into_rgba8().into_raw())
            .map(|mut p| {
                p.chunks_exact_mut(4).for_each(|c| c.swap(0, 2));
                p
            });
        vol.integrate(&DepthFrame {
            depth: &depth, width: w, height: h, stride: w, confidence: None, min_confidence: 0,
            intrinsics: k,
            cam_to_world: Mat4::from_rotation_translation(v.camera.rotation, v.camera.position),
            color: photo.as_ref().map(|p| ColorImage::Bgra8 { data: p, stride: w * 4, width: w, height: h }),
        });
    }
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
