//! API C para Swift. Ver `include/escaner_core.h`.
//!
//! Todas las funciones son seguras frente a punteros nulos (devuelven 0/NULL/-1).
//! Un `EscScanner` no es thread-safe: llámalo desde una única cola serie.

use crate::camera::{ColorImage, Intrinsics};
use crate::mesh::Mesh;
use crate::pointcloud::PointCloud;
use crate::surface_nets::extract_mesh;
use crate::tsdf::{DepthFrame, TsdfParams, TsdfVolume};
use glam::Mat4;
use std::ffi::{c_char, CStr};
use std::ptr;
use std::slice;

pub struct EscScanner {
    pub(crate) volume: TsdfVolume,
}

pub struct EscMesh {
    pub(crate) mesh: Mesh,
}

/// Plano de imagen de color. `format`: 0 = sin color, 1 = YCbCr 4:2:0 bi-planar, 2 = BGRA8.
#[repr(C)]
pub struct EscColorImage {
    pub format: u32,
    pub width: u32,
    pub height: u32,
    pub plane0: *const u8,
    pub plane0_stride: u32,
    pub plane1: *const u8,
    pub plane1_stride: u32,
}

#[repr(C)]
pub struct EscDepthFrame {
    pub depth: *const f32,
    pub width: u32,
    pub height: u32,
    /// Bytes por fila del mapa de profundidad.
    pub depth_stride: u32,
    /// Puede ser NULL.
    pub confidence: *const u8,
    pub confidence_stride: u32,
    pub min_confidence: u8,
    /// Intrínsecos a la resolución del mapa de profundidad.
    pub intrinsics: Intrinsics,
    /// Matriz cámara→mundo 4x4 column-major, convención OpenCV.
    pub cam_to_world: [f32; 16],
    pub color: EscColorImage,
}

#[unsafe(no_mangle)]
pub extern "C" fn esc_version() -> *const c_char {
    concat!(env!("CARGO_PKG_VERSION"), "\0").as_ptr() as *const c_char
}

#[unsafe(no_mangle)]
pub extern "C" fn esc_scanner_new(params: TsdfParams) -> *mut EscScanner {
    if !(params.voxel_size > 0.0) || !(params.truncation > 0.0) {
        return ptr::null_mut();
    }
    Box::into_raw(Box::new(EscScanner { volume: TsdfVolume::new(params) }))
}

/// # Safety
/// `s` debe venir de `esc_scanner_new` y no haberse liberado.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_scanner_free(s: *mut EscScanner) {
    if !s.is_null() {
        drop(unsafe { Box::from_raw(s) });
    }
}

/// # Safety
/// `s` válido.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_scanner_reset(s: *mut EscScanner) {
    if let Some(s) = unsafe { s.as_mut() } {
        s.volume.reset();
    }
}

/// Integra un frame. Devuelve bloques actualizados, o -1 si los argumentos no son válidos.
///
/// # Safety
/// Todos los punteros del frame deben ser válidos para las dimensiones y pasos indicados.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_scanner_integrate(s: *mut EscScanner, f: *const EscDepthFrame) -> i64 {
    let (Some(s), Some(f)) = (unsafe { s.as_mut() }, unsafe { f.as_ref() }) else { return -1 };
    unsafe { depth_frame(f) }.map_or(-1, |f| s.volume.integrate(&f) as i64)
}

/// El fotograma que describe `f`, sin copiar nada. `None` si no es válido.
///
/// # Safety
/// Como en `esc_scanner_integrate`; los punteros tienen que valer mientras se use.
pub(crate) unsafe fn depth_frame(f: &EscDepthFrame) -> Option<DepthFrame<'_>> {
    if f.depth.is_null() || f.width == 0 || f.height == 0 || (f.depth_stride as usize) < f.width as usize * 4 {
        return None;
    }
    let (w, h) = (f.width as usize, f.height as usize);
    let stride = f.depth_stride as usize / 4;
    let depth = unsafe { slice::from_raw_parts(f.depth, stride * (h - 1) + w) };
    let confidence = if f.confidence.is_null() {
        None
    } else {
        let cs = f.confidence_stride as usize;
        Some((unsafe { slice::from_raw_parts(f.confidence, cs * (h - 1) + w) }, cs))
    };
    let c = &f.color;
    let (cw, ch) = (c.width as usize, c.height as usize);
    let color = match c.format {
        1 if !c.plane0.is_null() && !c.plane1.is_null() && cw > 1 && ch > 1 => Some(ColorImage::YCbCr420 {
            y: unsafe { slice::from_raw_parts(c.plane0, c.plane0_stride as usize * (ch - 1) + cw) },
            y_stride: c.plane0_stride as usize,
            cbcr: unsafe { slice::from_raw_parts(c.plane1, c.plane1_stride as usize * (ch / 2 - 1) + (cw / 2) * 2) },
            cbcr_stride: c.plane1_stride as usize,
            width: cw,
            height: ch,
        }),
        2 if !c.plane0.is_null() && cw > 0 && ch > 0 => Some(ColorImage::Bgra8 {
            data: unsafe { slice::from_raw_parts(c.plane0, c.plane0_stride as usize * (ch - 1) + cw * 4) },
            stride: c.plane0_stride as usize,
            width: cw,
            height: ch,
        }),
        _ => None,
    };
    Some(DepthFrame {
        depth,
        width: w,
        height: h,
        stride,
        confidence,
        min_confidence: f.min_confidence,
        intrinsics: f.intrinsics,
        cam_to_world: Mat4::from_cols_array(&f.cam_to_world),
        color,
    })
}

/// # Safety
/// `s` válido.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_scanner_block_count(s: *const EscScanner) -> u64 {
    unsafe { s.as_ref() }.map_or(0, |s| s.volume.blocks.len() as u64)
}

/// # Safety
/// `s` válido.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_scanner_memory_bytes(s: *const EscScanner) -> u64 {
    unsafe { s.as_ref() }.map_or(0, |s| s.volume.memory_bytes() as u64)
}

/// Extrae la malla. `smooth_iterations` = pasadas de Taubin (0 = ninguna).
///
/// # Safety
/// `s` válido. El resultado se libera con `esc_mesh_free`.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_scanner_extract_mesh(s: *const EscScanner, min_weight: f32, smooth_iterations: u32) -> *mut EscMesh {
    let Some(s) = (unsafe { s.as_ref() }) else { return ptr::null_mut() };
    let mut mesh = extract_mesh(&s.volume, min_weight);
    if smooth_iterations > 0 {
        mesh.taubin_smooth(smooth_iterations as usize, 0.5, -0.53);
    }
    Box::into_raw(Box::new(EscMesh { mesh }))
}

/// Modo objeto (1): respeta las paredes finas y lo visto de cerca manda sobre lo visto de lejos. 0 = espacios.
///
/// # Safety
/// `s` válido.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_scanner_set_object_mode(s: *mut EscScanner, on: u8) {
    if let Some(s) = unsafe { s.as_mut() } {
        s.volume.options = if on != 0 { crate::tsdf::FusionOptions::object() } else { Default::default() };
    }
}

/// Malla de lo escaneado hasta ahora a menos de `radius` m de `center`, para enseñarla en directo. `quality` ≠ 0: color de
/// rojo (poco visto) a verde (bien visto). NULL si no hay nada. Se libera con `esc_mesh_free`.
///
/// # Safety
/// `s` válido y `center` con 3 floats.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_scanner_preview(s: *const EscScanner, center: *const f32, radius: f32, quality: u8, max_blocks: u32) -> *mut EscMesh {
    let Some(s) = (unsafe { s.as_ref() }) else { return ptr::null_mut() };
    if center.is_null() {
        return ptr::null_mut();
    }
    let c = glam::Vec3::from_slice(unsafe { slice::from_raw_parts(center, 3) });
    let mesh = crate::preview::preview(&s.volume, c, radius, quality != 0, max_blocks as usize);
    if mesh.indices.is_empty() { ptr::null_mut() } else { Box::into_raw(Box::new(EscMesh { mesh })) }
}

/// # Safety
/// `m` de `esc_scanner_extract_mesh`.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_mesh_free(m: *mut EscMesh) {
    if !m.is_null() {
        drop(unsafe { Box::from_raw(m) });
    }
}

macro_rules! mesh_getter {
    ($name:ident, $field:ident, $ty:ty) => {
        /// # Safety
        /// `m` válido; el puntero vive hasta `esc_mesh_free`.
        #[unsafe(no_mangle)]
        pub unsafe extern "C" fn $name(m: *const EscMesh) -> *const $ty {
            unsafe { m.as_ref() }.map_or(ptr::null(), |m| m.mesh.$field.as_ptr() as *const $ty)
        }
    };
}
mesh_getter!(esc_mesh_positions, positions, f32);
mesh_getter!(esc_mesh_normals, normals, f32);
mesh_getter!(esc_mesh_colors, colors, u8);
mesh_getter!(esc_mesh_indices, indices, u32);

/// # Safety
/// `m` válido.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_mesh_vertex_count(m: *const EscMesh) -> u64 {
    unsafe { m.as_ref() }.map_or(0, |m| m.mesh.vertex_count() as u64)
}

/// # Safety
/// `m` válido.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_mesh_triangle_count(m: *const EscMesh) -> u64 {
    unsafe { m.as_ref() }.map_or(0, |m| m.mesh.triangle_count() as u64)
}

unsafe fn path_of<'a>(p: *const c_char) -> Option<&'a str> {
    if p.is_null() {
        return None;
    }
    unsafe { CStr::from_ptr(p) }.to_str().ok()
}

/// Formatos: 0 = PLY malla, 1 = OBJ malla, 2 = PLY nube de puntos filtrada,
/// 3 = PLY Gaussianas iniciales (3DGS). Devuelve 0 si OK, -1 en error.
///
/// # Safety
/// `m` válido, `path` cadena UTF-8 terminada en NUL.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_mesh_export(m: *const EscMesh, path: *const c_char, format: u32) -> i32 {
    let (Some(m), Some(path)) = (unsafe { m.as_ref() }, unsafe { path_of(path) }) else { return -1 };
    let r = match format {
        0 => m.mesh.write_ply(path),
        1 => m.mesh.write_obj(path),
        2 | 3 => {
            let pc = PointCloud::from_mesh(&m.mesh).remove_statistical_outliers(16, 2.0);
            if format == 2 {
                pc.write_ply(path)
            } else {
                // Al entrenar se aligera según la distancia (splat::thin_seed); en escaneos grandes, 8 mm desde el principio.
                let mut seed = pc.voxel_downsample(0.004);
                if seed.len() > 600_000 {
                    seed = pc.voxel_downsample(0.008);
                }
                seed.write_gaussian_init_ply(path, 0.6)
            }
        }
        _ => return -1,
    };
    if r.is_ok() { 0 } else { -1 }
}

// ───────────────────────────── Gaussian Splatting ─────────────────────────────

use crate::splat_ply::{PlyVertices, PruneOptions, PruneStats, RenderSplats, prune_with_surface};

/// Poda "floaters" del PLY de splats `input` usando la nube/malla LiDAR `surface`
/// (cualquier PLY con x/y/z). Escribe `output`. Devuelve 0 si OK, -1 en error.
///
/// # Safety
/// Rutas UTF-8 terminadas en NUL; `stats` puede ser NULL.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_splat_prune(
    input: *const c_char,
    surface: *const c_char,
    output: *const c_char,
    options: PruneOptions,
    stats: *mut PruneStats,
) -> i32 {
    let (Some(i), Some(s), Some(o)) = (unsafe { path_of(input) }, unsafe { path_of(surface) }, unsafe { path_of(output) }) else {
        return -1;
    };
    let run = || -> std::io::Result<PruneStats> {
        let splats = PlyVertices::read(i)?;
        let surf = PlyVertices::read(s)?.positions()?;
        let (keep, st) = prune_with_surface(&splats, &surf, options)?;
        splats.select(&keep).write(o)?;
        Ok(st)
    };
    match run() {
        Ok(st) => {
            if let Some(out) = unsafe { stats.as_mut() } {
                *out = st;
            }
            0
        }
        Err(_) => -1,
    }
}

/// Escena de splats lista para el visor Metal.
pub struct EscSplatScene {
    splats: RenderSplats,
    order: Vec<u32>,
}

/// # Safety
/// `path` UTF-8 terminada en NUL. Liberar con `esc_splat_scene_free`.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_splat_scene_load(path: *const c_char) -> *mut EscSplatScene {
    let Some(p) = (unsafe { path_of(path) }) else { return ptr::null_mut() };
    match PlyVertices::read(p).and_then(|v| RenderSplats::from_ply(&v)) {
        Ok(splats) => {
            let order = (0..splats.positions.len() as u32).collect();
            Box::into_raw(Box::new(EscSplatScene { splats, order }))
        }
        Err(_) => ptr::null_mut(),
    }
}

/// # Safety
/// `s` de `esc_splat_scene_load`.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_splat_scene_free(s: *mut EscSplatScene) {
    if !s.is_null() {
        drop(unsafe { Box::from_raw(s) });
    }
}

/// # Safety
/// `s` válido.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_splat_scene_count(s: *const EscSplatScene) -> u64 {
    unsafe { s.as_ref() }.map_or(0, |s| s.splats.positions.len() as u64)
}

/// Punteros a los datos (válidos hasta `esc_splat_scene_free`): posiciones (3 f32),
/// colores RGBA (4 f32), covarianzas (6 f32).
///
/// # Safety
/// `s` válido.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_splat_scene_data(
    s: *const EscSplatScene,
    positions: *mut *const f32,
    colors: *mut *const f32,
    covariances: *mut *const f32,
) {
    let Some(s) = (unsafe { s.as_ref() }) else { return };
    unsafe {
        if !positions.is_null() {
            *positions = s.splats.positions.as_ptr() as *const f32;
        }
        if !colors.is_null() {
            *colors = s.splats.colors.as_ptr() as *const f32;
        }
        if !covariances.is_null() {
            *covariances = s.splats.covariances.as_ptr() as *const f32;
        }
    }
}

/// Reordena de atrás hacia delante para la cámara dada y devuelve los índices (count elementos).
///
/// # Safety
/// `s` válido; `eye` y `forward` apuntan a 3 floats.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_splat_scene_sort(s: *mut EscSplatScene, eye: *const f32, forward: *const f32) -> *const u32 {
    let (Some(s), false, false) = (unsafe { s.as_mut() }, eye.is_null(), forward.is_null()) else { return ptr::null() };
    let e = unsafe { glam::Vec3::from_slice(slice::from_raw_parts(eye, 3)) };
    let f = unsafe { glam::Vec3::from_slice(slice::from_raw_parts(forward, 3)) };
    s.splats.sort_back_to_front(e, f, &mut s.order);
    s.order.as_ptr()
}

/// Compilación sin el entrenador (más rápida, para desarrollo): mismos símbolos, siempre error.
#[cfg(not(feature = "splat"))]
mod train_stub {
    use super::*;
    use std::ffi::c_void;

    /// # Safety
    /// `out_path` NULL o con capacidad `out_len`.
    #[unsafe(no_mangle)]
    pub unsafe extern "C" fn esc_splat_train(
        _dataset: *const c_char, _options: *const c_void, _progress: *const c_void, _user: *mut c_void,
        out_path: *mut c_char, out_len: usize,
    ) -> i32 {
        let msg = b"Esta compilacion no incluye el entrenador de Gaussian Splatting\0";
        if !out_path.is_null() && out_len >= msg.len() {
            unsafe { ptr::copy_nonoverlapping(msg.as_ptr(), out_path as *mut u8, msg.len()) };
        }
        -1
    }

    #[unsafe(no_mangle)]
    pub extern "C" fn esc_splat_pause(_paused: u8) {}

    #[unsafe(no_mangle)]
    pub extern "C" fn esc_splat_cancel() {}

    #[unsafe(no_mangle)]
    pub extern "C" fn esc_splat_mesh(_ds: *const c_char, _ply: *const c_char, _voxel: f32, _max: f32) -> *mut EscMesh {
        ptr::null_mut()
    }

    #[unsafe(no_mangle)]
    pub extern "C" fn esc_splat_error_zones(_ds: *const c_char, _ply: *const c_char, _out: *mut crate::que_falta::Zone, _errors: *mut f32) -> i32 {
        -1
    }
}

#[cfg(feature = "splat")]
mod train_ffi {
    use super::*;
    use crate::splat::{SplatProgress, TrainOptions, train};
    use std::ffi::c_void;
    use std::sync::atomic::{AtomicBool, Ordering};

    static CANCEL: AtomicBool = AtomicBool::new(false);
    static PAUSE: AtomicBool = AtomicBool::new(false);

    #[repr(C)]
    pub struct EscSplatTrainOptions {
        /// 0 vista previa, 1 estándar, 2 alta, 3 máxima. Los campos != 0 de abajo lo sobrescriben.
        pub preset: u32,
        pub total_steps: u32,
        pub max_resolution: u32,
        pub max_splats: u32,
        /// u32::MAX = usar el del preajuste.
        pub sh_degree: u32,
        pub export_every: u32,
        pub export_dir: *const c_char,
        /// `tsdf.bin` del escaneo como guía geométrica; NULL = solo fotos.
        pub surface_tsdf: *const c_char,
    }

    pub type EscSplatProgressFn = extern "C" fn(progress: SplatProgress, user_data: *mut c_void);

    /// Entrena un Gaussian Splat (bloquea: llamar desde un hilo en segundo plano).
    /// Escribe la ruta del PLY resultante en `out_path` (`out_len` bytes, con NUL).
    /// Devuelve 0 OK, 1 cancelado, -1 error (mensaje en `out_path`).
    ///
    /// # Safety
    /// Cadenas UTF-8 con NUL; `out_path` con capacidad `out_len`; `user_data` válido durante la llamada.
    #[unsafe(no_mangle)]
    pub unsafe extern "C" fn esc_splat_train(
        dataset: *const c_char,
        options: *const EscSplatTrainOptions,
        progress: Option<EscSplatProgressFn>,
        user_data: *mut c_void,
        out_path: *mut c_char,
        out_len: usize,
    ) -> i32 {
        let write_out = |s: &str| {
            if !out_path.is_null() && out_len > 0 {
                let b = s.as_bytes();
                let n = b.len().min(out_len - 1);
                unsafe {
                    ptr::copy_nonoverlapping(b.as_ptr(), out_path as *mut u8, n);
                    *out_path.add(n) = 0;
                }
            }
        };
        let (Some(ds), Some(o)) = (unsafe { path_of(dataset) }, unsafe { options.as_ref() }) else {
            write_out("argumentos inválidos");
            return -1;
        };
        let Some(export_dir) = (unsafe { path_of(o.export_dir) }) else {
            write_out("export_dir inválido");
            return -1;
        };
        let mut opts = TrainOptions::preset(o.preset, export_dir.into());
        if o.total_steps != 0 {
            opts.total_steps = o.total_steps;
        }
        if o.max_resolution != 0 {
            opts.max_resolution = o.max_resolution;
        }
        if o.max_splats != 0 {
            opts.max_splats = o.max_splats;
        }
        if o.sh_degree != u32::MAX {
            opts.sh_degree = o.sh_degree;
        }
        opts.export_every = o.export_every;
        opts.surface_tsdf = unsafe { path_of(o.surface_tsdf) }.map(Into::into);
        CANCEL.store(false, Ordering::Relaxed);
        // Un pánico no debe cruzar la frontera C.
        let result = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
            train(std::path::Path::new(ds), &opts, &CANCEL, &PAUSE, |p| {
                if let Some(cb) = progress {
                    cb(p, user_data);
                }
            })
        }));
        match result {
            Ok(Ok(path)) => {
                write_out(&path.to_string_lossy());
                0
            }
            Ok(Err(e)) => {
                write_out(&e);
                if CANCEL.load(Ordering::Relaxed) { 1 } else { -1 }
            }
            Err(_) => {
                write_out("pánico interno en el entrenamiento");
                -1
            }
        }
    }

    /// Malla fina a partir de un splat entrenado y las cámaras de su dataset. NULL si falla.
    ///
    /// # Safety
    /// Cadenas UTF-8 con NUL.
    #[unsafe(no_mangle)]
    pub unsafe extern "C" fn esc_splat_mesh(dataset: *const c_char, ply: *const c_char, voxel_size: f32, max_depth: f32) -> *mut EscMesh {
        let (Some(ds), Some(p)) = (unsafe { path_of(dataset) }, unsafe { path_of(ply) }) else { return ptr::null_mut() };
        if !(voxel_size > 0.0) || !(max_depth > 0.0) {
            return ptr::null_mut();
        }
        let r = std::panic::catch_unwind(|| {
            crate::splat_geometry::mesh_from_splats(std::path::Path::new(ds), std::path::Path::new(p), voxel_size, max_depth, 200)
        });
        match r {
            Ok(Ok(mesh)) => Box::into_raw(Box::new(EscMesh { mesh })),
            _ => ptr::null_mut(),
        }
    }

    /// Zonas del resultado que menos se parecen a las fotos, de peor a mejor. Devuelve cuántas, o -1 si falla.
    ///
    /// # Safety
    /// Cadenas UTF-8 con NUL; `out` con sitio para 5 zonas; `errors` nulo o con sitio para 5 float.
    #[unsafe(no_mangle)]
    pub unsafe extern "C" fn esc_splat_error_zones(dataset: *const c_char, ply: *const c_char, out: *mut crate::que_falta::Zone, errors: *mut f32) -> i32 {
        let (Some(ds), Some(p)) = (unsafe { path_of(dataset) }, unsafe { path_of(ply) }) else { return -1 };
        if out.is_null() {
            return -1;
        }
        let r = std::panic::catch_unwind(|| crate::zonas_error::samples(std::path::Path::new(ds), std::path::Path::new(p)).map(|(s, edge)| crate::zonas_error::zones(&s, edge)));
        let Ok(Ok(found)) = r else { return -1 };
        for (i, z) in found.iter().enumerate() {
            unsafe {
                out.add(i).write(z.zone);
                if !errors.is_null() {
                    errors.add(i).write(z.error);
                }
            }
        }
        found.len() as i32
    }

    /// Pide cancelar el entrenamiento en curso (se detiene en el siguiente paso).
    #[unsafe(no_mangle)]
    pub extern "C" fn esc_splat_cancel() {
        CANCEL.store(true, Ordering::Relaxed);
    }

    /// Pausa (1) o reanuda (0) el entrenamiento en curso y los siguientes.
    #[unsafe(no_mangle)]
    pub extern "C" fn esc_splat_pause(paused: u8) {
        PAUSE.store(paused != 0, Ordering::Relaxed);
    }
}

// ───────────────────────────── Prompt LiDAR para PromptDA ─────────────────────────────

/// Rellena huecos del mapa LiDAR (in situ) y escribe la versión normalizada [0,1] en `out_normalized`
/// (w*h floats, sin padding). `depth_stride`/`conf_stride` en bytes; `confidence` puede ser NULL.
/// Devuelve 0 y el rango en `out_min`/`out_max`; -1 si no hay píxeles válidos.
///
/// # Safety
/// Punteros válidos para las dimensiones indicadas.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_prompt_prepare(
    depth: *const f32, width: u32, height: u32, depth_stride: u32,
    confidence: *const u8, conf_stride: u32, min_confidence: u8,
    out_normalized: *mut f32, out_min: *mut f32, out_max: *mut f32,
) -> i32 {
    if depth.is_null() || out_normalized.is_null() || out_min.is_null() || out_max.is_null() || width == 0 || height == 0 {
        return -1;
    }
    let (w, h) = (width as usize, height as usize);
    let ds = depth_stride as usize / 4;
    let mut d = vec![0f32; w * h];
    let mut c = (!confidence.is_null()).then(|| vec![0u8; w * h]);
    for y in 0..h {
        let row = unsafe { slice::from_raw_parts(depth.add(y * ds), w) };
        d[y * w..(y + 1) * w].copy_from_slice(row);
        if let Some(c) = c.as_mut() {
            let crow = unsafe { slice::from_raw_parts(confidence.add(y * conf_stride as usize), w) };
            c[y * w..(y + 1) * w].copy_from_slice(crow);
        }
    }
    let Some((lo, hi)) = crate::depth_prep::fill_and_range(&mut d, w, h, c.as_deref(), min_confidence) else { return -1 };
    let out = unsafe { slice::from_raw_parts_mut(out_normalized, w * h) };
    crate::depth_prep::normalize(&d, lo, hi, out);
    unsafe {
        *out_min = lo;
        *out_max = hi;
    }
    0
}

/// Copia un mapa con relleno por fila a filas seguidas.
unsafe fn tight<T: Copy>(p: *const T, w: usize, h: usize, stride_bytes: usize) -> Vec<T> {
    (0..h).flat_map(|y| unsafe { slice::from_raw_parts((p as *const u8).add(y * stride_bytes) as *const T, w) }.iter().copied()).collect()
}

/// Pone a 0 los píxeles de la profundidad de la red que el LiDAR no respalda. Ver `depth_prep::reject_unsupported`.
/// Devuelve cuántos quita. `confidence` NULL = todo fiable; `net` sin relleno por fila.
///
/// # Safety
/// Punteros válidos para las dimensiones indicadas.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_depth_reject_unsupported(
    net: *mut f32, net_width: u32, net_height: u32,
    lidar: *const f32, width: u32, height: u32, lidar_stride: u32,
    confidence: *const u8, conf_stride: u32, min_confidence: u8, radius: u32,
) -> u64 {
    if net.is_null() || lidar.is_null() || net_width == 0 || net_height == 0 || width == 0 || height == 0 {
        return 0;
    }
    let (nw, nh, w, h) = (net_width as usize, net_height as usize, width as usize, height as usize);
    let l = unsafe { tight(lidar, w, h, lidar_stride as usize) };
    let c = (!confidence.is_null()).then(|| unsafe { tight(confidence, w, h, conf_stride as usize) });
    let net = unsafe { slice::from_raw_parts_mut(net, nw * nh) };
    crate::depth_prep::reject_unsupported(net, nw, nh, &l, c.as_deref(), min_confidence, w, h, radius as usize) as u64
}

/// Escala la profundidad de la red al LiDAR corregido con `lidar_offset` (m). Ver `depth_prep::align_to_lidar`.
/// Devuelve la escala aplicada.
///
/// # Safety
/// Punteros válidos para las dimensiones indicadas; `confidence` puede ser NULL.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_depth_align(
    net: *mut f32, net_width: u32, net_height: u32,
    lidar: *const f32, width: u32, height: u32, lidar_stride: u32,
    confidence: *const u8, conf_stride: u32, lidar_offset: f32,
) -> f32 {
    if net.is_null() || lidar.is_null() || net_width == 0 || net_height == 0 || width == 0 || height == 0 {
        return 1.0;
    }
    let (nw, nh, w, h) = (net_width as usize, net_height as usize, width as usize, height as usize);
    let l = unsafe { tight(lidar, w, h, lidar_stride as usize) };
    let c = (!confidence.is_null()).then(|| unsafe { tight(confidence, w, h, conf_stride as usize) });
    let net = unsafe { slice::from_raw_parts_mut(net, nw * nh) };
    crate::depth_prep::align_to_lidar(net, nw, nh, &l, c.as_deref(), w, h, lidar_offset)
}

/// Entrada de EscDepth (5×height×width floats en `out`) a partir del LiDAR, su confianza (NULL = alta) y el
/// escaneo ya fusionado visto desde la cámara (`scene` NULL = nada aún). Pose OpenCV column-major,
/// intrínsecos a la resolución del LiDAR. 0 ok, -1 sin datos.
///
/// # Safety
/// Punteros válidos para las dimensiones indicadas.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_escdepth_prepare(
    depth: *const f32, width: u32, height: u32, depth_stride: u32, confidence: *const u8, conf_stride: u32,
    scene: *const EscScanner, intrinsics: Intrinsics, cam_to_world: *const f32, out: *mut f32, out_log_median: *mut f32,
) -> i32 {
    if depth.is_null() || cam_to_world.is_null() || out.is_null() || out_log_median.is_null() || width == 0 || height == 0 {
        return -1;
    }
    let (w, h) = (width as usize, height as usize);
    let lidar = unsafe { tight(depth, w, h, depth_stride as usize) };
    let conf = if confidence.is_null() { Vec::new() } else { unsafe { tight(confidence, w, h, conf_stride as usize) } };
    let pose = Mat4::from_cols_slice(unsafe { slice::from_raw_parts(cam_to_world, 16) });
    let prior = match unsafe { scene.as_ref() } {
        Some(s) if !s.volume.blocks.is_empty() => crate::raycast::raycast(&s.volume, intrinsics, pose, w, h, 1.0).depth,
        _ => Vec::new(),
    };
    let dst = unsafe { slice::from_raw_parts_mut(out, 5 * w * h) };
    match crate::depth_prep::escdepth_prompt(&lidar, &conf, &prior, w, h, dst) {
        Some(m) => {
            unsafe { *out_log_median = m };
            0
        }
        None => -1,
    }
}

// ───────────────────────────── Comprobar el LiDAR y coordenadas geográficas ─────────────────────────────

#[repr(C)]
pub struct EscPlaneCheck {
    /// Distancia perpendicular del centro óptico a la pared (m), dispersión (m) e inclinación (grados).
    pub distance: f32,
    pub rms: f32,
    pub tilt_deg: f32,
    pub points: u32,
}

/// 0 ok, 1 la zona central no es una pared lisa, -1 error.
///
/// # Safety
/// Punteros válidos para las dimensiones indicadas (`confidence` puede ser NULL).
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_wall_distance(
    depth: *const f32, width: u32, height: u32, depth_stride: u32, confidence: *const u8, conf_stride: u32,
    intrinsics: Intrinsics, out: *mut EscPlaneCheck,
) -> i32 {
    if depth.is_null() || out.is_null() || width == 0 || height == 0 {
        return -1;
    }
    let (w, h) = (width as usize, height as usize);
    let d = unsafe { tight(depth, w, h, depth_stride as usize) };
    let c = (!confidence.is_null()).then(|| unsafe { tight(confidence, w, h, conf_stride as usize) });
    match crate::plane_check::wall_distance(&d, c.as_deref(), w, h, intrinsics) {
        Some(r) => {
            unsafe { *out = EscPlaneCheck { distance: r.distance, rms: r.rms, tilt_deg: r.tilt_deg, points: r.points } };
            0
        }
        None => 1,
    }
}

/// Corrección (m) que se suma a la profundidad de los fotogramas siguientes al fundirlos.
///
/// # Safety
/// `s` válido o NULL.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_scanner_set_depth_offset(s: *mut EscScanner, metres: f32) {
    if let Some(s) = unsafe { s.as_mut() } {
        s.volume.depth_offset = if metres.is_finite() { metres.clamp(-0.1, 0.1) } else { 0.0 };
    }
}

#[repr(C)]
pub struct EscUtm {
    pub zone: u32,
    pub north: u8,
    pub easting: f64,
    pub northing: f64,
}

/// Latitud/longitud en grados → UTM. `zone` 0 = la que corresponde. 0 ok, -1 fuera de rango.
///
/// # Safety
/// `out` válido.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_geo_to_utm(lat: f64, lon: f64, zone: u32, out: *mut EscUtm) -> i32 {
    if out.is_null() || zone > 60 {
        return -1;
    }
    match crate::geodesy::to_utm(lat, lon, (zone > 0).then_some(zone as u8)) {
        Some(u) => {
            unsafe { *out = EscUtm { zone: u.zone as u32, north: u.north as u8, easting: u.easting, northing: u.northing } };
            0
        }
        None => -1,
    }
}

/// Une los splats de varias secciones en un PLY, en el marco del proyecto. Devuelve el nº de gaussianas o -1.
/// `parts[i].path` es aquí el PLY entrenado de cada sección.
///
/// # Safety
/// `parts` válido para `count` elementos; rutas UTF-8 con NUL.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_splat_merge(parts: *const EscProjectPart, count: u32, out: *const c_char) -> i64 {
    if parts.is_null() || out.is_null() || count == 0 {
        return -1;
    }
    let text = |p: *const c_char| if p.is_null() { None } else { unsafe { CStr::from_ptr(p) }.to_str().ok() };
    let mut pieces = Vec::new();
    for p in unsafe { slice::from_raw_parts(parts, count as usize) } {
        let Some(path) = text(p.path) else { return -1 };
        pieces.push(crate::splat_merge::Piece {
            path: path.into(),
            transform: Mat4::from_cols_array(&p.transform),
            min: p.min.into(),
            max: p.max.into(),
        });
    }
    let Some(out) = text(out) else { return -1 };
    crate::splat_merge::merge(&pieces, std::path::Path::new(out)).map_or(-1, |n| n as i64)
}

// ───────────────────────────── Georreferenciación (GCP) y LAS ─────────────────────────────

use crate::georef::{AccuracyStats, GcpRole, GeoTransform, GeorefError, Model};
use glam::{DMat3, DVec3};

#[repr(C)]
#[derive(Clone, Copy)]
pub struct EscGcp {
    /// Posición en el escaneo (mundo ARKit, m).
    pub local: [f64; 3],
    /// Coordenadas conocidas E, N, H en el CRS del proyecto.
    pub survey: [f64; 3],
    /// 0 control, 1 comprobación, 2 desactivado.
    pub role: u32,
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct EscGeoTransform {
    /// Modelo efectivamente usado (0 Yaw4, 1 YawScale5, 2 Rigid6, 3 Similarity7).
    pub model: u32,
    pub scale: f64,
    /// Fila a fila; se aplica sobre ENU provisional (E=x, N=−z, U=y del mundo ARKit).
    pub rotation: [f64; 9],
    pub translation: [f64; 3],
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct EscGcpResidual {
    pub residual: [f64; 3],
    /// NaN si no aplica.
    pub leave_one_out: [f64; 3],
    pub suspect: u8,
}

#[repr(C)]
pub struct EscGeorefReport {
    pub transform: EscGeoTransform,
    pub control: AccuracyStats,
    pub control_loo: AccuracyStats,
    pub check: AccuracyStats,
}

impl From<&EscGeoTransform> for GeoTransform {
    fn from(t: &EscGeoTransform) -> Self {
        let model = match t.model {
            0 => Model::Yaw4,
            1 => Model::YawScale5,
            2 => Model::Rigid6,
            _ => Model::Similarity7,
        };
        GeoTransform {
            model,
            scale: t.scale,
            rotation: DMat3::from_cols_array(&t.rotation).transpose(),
            translation: DVec3::from_array(t.translation),
        }
    }
}

/// Resuelve la transformación local → CRS. `model`: 0..3 como `EscGeoTransform.model`, 4 = automático.
/// `out_residuals` (puede ser NULL) recibe `count` entradas. Devuelve 0 ok, -1 pocos controles,
/// -2 geometría degenerada (colineales), -3 argumentos inválidos.
///
/// # Safety
/// `gcps` válido para `count` elementos; `out_residuals` NULL o válido para `count`.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_georef_solve(
    gcps: *const EscGcp, count: u32, model: u32, out: *mut EscGeorefReport, out_residuals: *mut EscGcpResidual,
) -> i32 {
    if gcps.is_null() || out.is_null() || model > 4 {
        return -3;
    }
    let input = unsafe { slice::from_raw_parts(gcps, count as usize) };
    let list: Vec<crate::georef::Gcp> = input
        .iter()
        .enumerate()
        .map(|(i, g)| crate::georef::Gcp {
            name: format!("{i}"),
            role: match g.role {
                0 => GcpRole::Control,
                1 => GcpRole::Check,
                _ => GcpRole::Disabled,
            },
            local: DVec3::from_array(g.local),
            survey: DVec3::from_array(g.survey),
        })
        .collect();
    let model = [Model::Yaw4, Model::YawScale5, Model::Rigid6, Model::Similarity7, Model::Auto][model as usize];
    let report = match crate::georef::solve(&list, model) {
        Ok(r) => r,
        Err(GeorefError::NotEnoughControl { .. }) => return -1,
        Err(GeorefError::Degenerate) => return -2,
    };
    let t = &report.transform;
    unsafe {
        *out = EscGeorefReport {
            transform: EscGeoTransform {
                model: t.model as u32,
                scale: t.scale,
                rotation: t.rotation.transpose().to_cols_array(),
                translation: t.translation.to_array(),
            },
            control: report.control,
            control_loo: report.control_loo,
            check: report.check,
        };
        if !out_residuals.is_null() {
            let dst = slice::from_raw_parts_mut(out_residuals, count as usize);
            for (d, r) in dst.iter_mut().zip(&report.residuals) {
                *d = EscGcpResidual {
                    residual: r.residual.to_array(),
                    leave_one_out: r.leave_one_out.map_or([f64::NAN; 3], |v| v.to_array()),
                    suspect: r.suspect as u8,
                };
            }
        }
    }
    0
}

/// Aplica la transformación a un punto local (mundo ARKit) → CRS.
///
/// # Safety
/// Punteros válidos.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_georef_apply(t: *const EscGeoTransform, local: *const f64, out: *mut f64) {
    if t.is_null() || local.is_null() || out.is_null() {
        return;
    }
    let tr = GeoTransform::from(unsafe { &*t });
    let p = tr.apply(DVec3::from_slice(unsafe { slice::from_raw_parts(local, 3) }));
    unsafe { slice::from_raw_parts_mut(out, 3).copy_from_slice(&p.to_array()) };
}

/// Exporta los vértices de la malla a LAS 1.2 (XYZ+RGB). `transform` NULL = coordenadas locales
/// (ENU provisional). `scale` 0 = 1 mm. EPSG 0 = sin CRS. Devuelve 0 ok, -1 error.
///
/// # Safety
/// `m` y `path` válidos; `transform` NULL o válido.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_mesh_export_las(
    m: *const EscMesh, path: *const c_char, transform: *const EscGeoTransform, scale: f64,
    epsg_horizontal: u16, epsg_vertical: u16,
) -> i32 {
    if m.is_null() || path.is_null() {
        return -1;
    }
    let mesh = unsafe { &(*m).mesh };
    let Ok(path) = (unsafe { CStr::from_ptr(path) }).to_str() else { return -1 };
    let tr = if transform.is_null() { GeoTransform::identity() } else { GeoTransform::from(unsafe { &*transform }) };
    let pts: Vec<[f64; 3]> = mesh
        .positions
        .iter()
        .map(|p| tr.apply(DVec3::new(p[0] as f64, p[1] as f64, p[2] as f64)).to_array())
        .collect();
    let opts = crate::las::LasOptions { scale, epsg_horizontal, epsg_vertical };
    match crate::las::write_las(std::path::Path::new(path), &pts, Some(&mesh.colors), &opts) {
        Ok(()) => 0,
        Err(_) => -1,
    }
}

// ───────────────────────────── Secciones: persistencia e ICP ─────────────────────────────

use crate::icp::{IcpOptions, align};

/// Guarda el TSDF de la sección. 0 ok, -1 error.
///
/// # Safety
/// `s` y `path` válidos.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_scanner_save(s: *const EscScanner, path: *const c_char) -> i32 {
    if s.is_null() || path.is_null() {
        return -1;
    }
    let Ok(p) = (unsafe { CStr::from_ptr(path) }).to_str() else { return -1 };
    match unsafe { &(*s).volume }.save(std::path::Path::new(p)) {
        Ok(()) => 0,
        Err(_) => -1,
    }
}

/// Guarda el volumen como si el mundo midiera `escala` veces más.
///
/// # Safety
/// `s` y `path` válidos.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_scanner_save_scaled(s: *const EscScanner, path: *const c_char, escala: f32) -> i32 {
    if s.is_null() || path.is_null() || !(escala > 0.5 && escala < 2.0) {
        return -1;
    }
    let Ok(p) = (unsafe { CStr::from_ptr(path) }).to_str() else { return -1 };
    unsafe { &(*s).volume }.save_escalado(std::path::Path::new(p), escala).map_or(-1, |_| 0)
}

/// Carga un TSDF guardado. NULL si falla. Liberar con `esc_scanner_free`.
///
/// # Safety
/// `path` válido.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_scanner_load(path: *const c_char) -> *mut EscScanner {
    if path.is_null() {
        return ptr::null_mut();
    }
    let Ok(p) = (unsafe { CStr::from_ptr(path) }).to_str() else { return ptr::null_mut() };
    match TsdfVolume::load(std::path::Path::new(p)) {
        Ok(volume) => Box::into_raw(Box::new(EscScanner { volume })),
        Err(_) => ptr::null_mut(),
    }
}

#[repr(C)]
pub struct EscIcpResult {
    /// Column-major (como simd_float4x4): T · source ≈ target.
    pub transform: [f32; 16],
    pub fitness: f32,
    pub rmse: f32,
    /// 6×6 fila a fila (ωx ωy ωz tx ty tz).
    pub information: [f64; 36],
    pub conditioning: [f32; 2],
    pub degenerate: u8,
    pub iterations: u32,
}

/// Alinea dos nubes (xyz f32 contiguos). `initial` column-major o NULL (identidad).
/// 0 ok, -1 sin convergencia / pocos puntos.
///
/// # Safety
/// Punteros válidos para los tamaños indicados.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_icp_align(
    source: *const f32, source_count: u64, target: *const f32, target_count: u64,
    initial: *const f32, options: IcpOptions, out: *mut EscIcpResult,
) -> i32 {
    if source.is_null() || target.is_null() || out.is_null() {
        return -1;
    }
    let to_vec = |p: *const f32, n: u64| -> Vec<glam::Vec3> {
        unsafe { slice::from_raw_parts(p, n as usize * 3) }.chunks_exact(3).map(glam::Vec3::from_slice).collect()
    };
    let (src, tgt) = (to_vec(source, source_count), to_vec(target, target_count));
    let init = if initial.is_null() {
        Mat4::IDENTITY
    } else {
        Mat4::from_cols_slice(unsafe { slice::from_raw_parts(initial, 16) })
    };
    let Some(r) = align(&src, &tgt, init, &options) else { return -1 };
    let mut info = [0.0; 36];
    for i in 0..6 {
        info[i * 6..i * 6 + 6].copy_from_slice(&r.information[i]);
    }
    unsafe {
        *out = EscIcpResult {
            transform: r.transform.to_cols_array(),
            fitness: r.fitness,
            rmse: r.rmse,
            information: info,
            conditioning: r.conditioning,
            degenerate: r.degenerate as u8,
            iterations: r.iterations,
        };
    }
    0
}

/// Une varias mallas aplicando a cada una su transformación (column-major, 16 floats; NULL =
/// identidad para todas). Devuelve una malla nueva (liberar con `esc_mesh_free`).
///
/// # Safety
/// `meshes` válido para `count` punteros no nulos; `transforms` NULL o `count`×16 floats.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_mesh_merge(meshes: *const *const EscMesh, transforms: *const f32, count: u32) -> *mut EscMesh {
    if meshes.is_null() {
        return ptr::null_mut();
    }
    let list = unsafe { slice::from_raw_parts(meshes, count as usize) };
    let mut out = Mesh::default();
    for (i, &m) in list.iter().enumerate() {
        if m.is_null() {
            return ptr::null_mut();
        }
        let src = unsafe { &(*m).mesh };
        let t = if transforms.is_null() {
            Mat4::IDENTITY
        } else {
            Mat4::from_cols_slice(unsafe { slice::from_raw_parts(transforms.add(i * 16), 16) })
        };
        let base = out.positions.len() as u32;
        out.positions.extend(src.positions.iter().map(|p| t.transform_point3(glam::Vec3::from(*p)).to_array()));
        out.normals.extend(src.normals.iter().map(|n| t.transform_vector3(glam::Vec3::from(*n)).normalize_or_zero().to_array()));
        out.colors.extend_from_slice(&src.colors);
        out.indices.extend(src.indices.iter().map(|i| i + base));
    }
    Box::into_raw(Box::new(EscMesh { mesh: out }))
}

// ───────────────────────────── Medir y recortar ─────────────────────────────

/// Recorta con una caja girada `yaw` radianes en torno a la vertical. `keep_inside` 0 quita lo de dentro.
/// NULL si no queda nada.
///
/// # Safety
/// `m` válido; `center` y `half` con 3 floats.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_mesh_crop(m: *const EscMesh, center: *const f32, half: *const f32, yaw: f32, keep_inside: u8) -> *mut EscMesh {
    if m.is_null() || center.is_null() || half.is_null() {
        return ptr::null_mut();
    }
    let v = |p: *const f32| glam::Vec3::from_slice(unsafe { slice::from_raw_parts(p, 3) });
    let b = crate::edit::CropBox { center: v(center), half: v(half), yaw };
    let mesh = crate::edit::crop(unsafe { &(*m).mesh }, &b, keep_inside != 0);
    if mesh.indices.is_empty() { ptr::null_mut() } else { Box::into_raw(Box::new(EscMesh { mesh })) }
}

/// Quita los trozos sueltos menores que `min_fraction` del mayor o con menos de `min_triangles`. Escribe cuántos en `removed`.
///
/// # Safety
/// `m` válido; `removed` NULL o válido.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_mesh_remove_loose(m: *const EscMesh, min_fraction: f32, min_triangles: u32, removed: *mut u32) -> *mut EscMesh {
    if m.is_null() {
        return ptr::null_mut();
    }
    let (mesh, n) = crate::edit::remove_loose_parts(unsafe { &(*m).mesh }, min_fraction, min_triangles);
    if !removed.is_null() {
        unsafe { *removed = n as u32 };
    }
    if mesh.indices.is_empty() { ptr::null_mut() } else { Box::into_raw(Box::new(EscMesh { mesh })) }
}

/// Abre una malla PLY exportada por la app. NULL si no lo es.
///
/// # Safety
/// `path` cadena válida.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_mesh_load(path: *const c_char) -> *mut EscMesh {
    if path.is_null() {
        return ptr::null_mut();
    }
    let Ok(p) = (unsafe { CStr::from_ptr(path) }).to_str() else { return ptr::null_mut() };
    Mesh::read_ply(p).map_or(ptr::null_mut(), |mesh| Box::into_raw(Box::new(EscMesh { mesh })))
}

#[repr(C)]
pub struct EscVolume {
    /// m³ por encima y por debajo del plano horizontal; m² de superficie y de planta.
    pub above: f64,
    pub below: f64,
    pub surface: f64,
    pub footprint: f64,
}

/// Volumen entre la malla y el plano horizontal y = `base`.
///
/// # Safety
/// Punteros válidos.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_mesh_volume(m: *const EscMesh, base: f32, out: *mut EscVolume) {
    if !m.is_null() && !out.is_null() {
        let v = crate::edit::volume(unsafe { &(*m).mesh }, base);
        unsafe { *out = EscVolume { above: v.above, below: v.below, surface: v.surface, footprint: v.footprint } };
    }
}

// ───────────────────────────── Aislar un objeto ─────────────────────────────

/// Submalla del objeto tocado, separada de su apoyo. NULL si no es un objeto suelto.
///
/// # Safety
/// `m` válido; `tap` con 3 floats.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_object_segment(m: *const EscMesh, tap: *const f32, voxel_size: f32, max_radius: f32) -> *mut EscMesh {
    if m.is_null() || tap.is_null() || !(voxel_size > 0.0) || !(max_radius > 0.0) {
        return ptr::null_mut();
    }
    let t = glam::Vec3::from_slice(unsafe { slice::from_raw_parts(tap, 3) });
    match crate::object::segment(unsafe { &(*m).mesh }, t, voxel_size, max_radius) {
        Some(mesh) => Box::into_raw(Box::new(EscMesh { mesh })),
        None => ptr::null_mut(),
    }
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct EscPhotoPrompt {
    /// Nombre del archivo en `images/` (UTF-8 con NUL).
    pub name: [c_char; 64],
    pub width: u32,
    pub height: u32,
    /// 1 si el objeto se ve en la foto; si no, el resto no vale.
    pub visible: u8,
    /// Píxeles de la foto: punto sobre el objeto y caja.
    pub point: [f32; 2],
    pub min: [f32; 2],
    pub max: [f32; 2],
}

/// Proyecta el objeto en todas las fotos de un dataset. Devuelve el nº de fotos (puede superar
/// `capacity`; solo se escriben las que caben) o -1.
///
/// # Safety
/// Punteros válidos; `out` con capacidad `capacity`.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_object_prompts(object: *const EscMesh, scene: *const EscScanner, dataset: *const c_char, out: *mut EscPhotoPrompt, capacity: u32) -> i32 {
    if object.is_null() || scene.is_null() || dataset.is_null() || out.is_null() {
        return -1;
    }
    let Ok(ds) = (unsafe { CStr::from_ptr(dataset) }).to_str() else { return -1 };
    let Ok(photos) = crate::colmap::read_photos(std::path::Path::new(ds)) else { return -1 };
    let (o, v) = unsafe { (&(*object).mesh, &(*scene).volume) };
    for (i, p) in photos.iter().take(capacity as usize).enumerate() {
        let mut e = EscPhotoPrompt { name: [0; 64], width: p.width, height: p.height, visible: 0, point: [0.0; 2], min: [0.0; 2], max: [0.0; 2] };
        for (d, s) in e.name.iter_mut().take(63).zip(p.name.bytes()) {
            *d = s as c_char;
        }
        if let Some(q) = crate::object::prompt(o, v, p.intrinsics, p.cam_to_world, p.width as f32, p.height as f32) {
            (e.visible, e.point, e.min, e.max) = (1, q.point.into(), q.min.into(), q.max.into());
        }
        unsafe { out.add(i).write(e) };
    }
    photos.len() as i32
}

// ───────────────────────────── Modelos generados con escala real ─────────────────────────────

/// Malla a partir de memoria (p. ej. un modelo recibido de un servidor); calcula las normales.
/// NULL si los índices no son válidos.
///
/// # Safety
/// `positions`/`colors` con 3×`vertices` elementos e `indices` con 3×`triangles`.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_mesh_new(positions: *const f32, colors: *const u8, vertices: u32, indices: *const u32, triangles: u32) -> *mut EscMesh {
    if positions.is_null() || colors.is_null() || indices.is_null() || vertices == 0 || triangles == 0 {
        return ptr::null_mut();
    }
    let (v, t) = (vertices as usize, triangles as usize);
    let (p, c, i) = unsafe { (slice::from_raw_parts(positions, v * 3), slice::from_raw_parts(colors, v * 3), slice::from_raw_parts(indices, t * 3)) };
    if i.iter().any(|x| *x >= vertices) || p.iter().any(|x| !x.is_finite()) {
        return ptr::null_mut();
    }
    let mut mesh = Mesh {
        positions: p.chunks_exact(3).map(|p| [p[0], p[1], p[2]]).collect(),
        normals: Vec::new(),
        colors: c.chunks_exact(3).map(|c| [c[0], c[1], c[2]]).collect(),
        indices: i.to_vec(),
    };
    mesh.recompute_normals();
    Box::into_raw(Box::new(EscMesh { mesh }))
}

#[repr(C)]
pub struct EscModelFit {
    /// modelo → escaneo, column-major (incluye la escala).
    pub transform: [f32; 16],
    pub scale: f32,
    /// Error medio (m) y el del mejor ajuste con otro rumbo (parecido = objeto simétrico).
    pub error: f32,
    pub second_error: f32,
}

/// Da tamaño y posición reales a un modelo generado ajustándolo al objeto escaneado (y vertical en
/// ambos). 0 ok, -1 si no encaja.
///
/// # Safety
/// Punteros válidos.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_model_fit(model: *const EscMesh, object: *const EscMesh, out: *mut EscModelFit) -> i32 {
    if model.is_null() || object.is_null() || out.is_null() {
        return -1;
    }
    let (m, o) = unsafe { (PointCloud::from_mesh(&(*model).mesh), PointCloud::from_mesh(&(*object).mesh)) };
    match crate::fit_model::fit(&m, &o.positions) {
        Some(f) => {
            unsafe { *out = EscModelFit { transform: f.transform.to_cols_array(), scale: f.scale, error: f.error, second_error: f.second_error } };
            0
        }
        None => -1,
    }
}

// ───────────────────────────── Marcadores AprilTag ─────────────────────────────

use crate::markers::MarkerTracker;

pub struct EscMarkers {
    tracker: MarkerTracker,
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct EscMarker {
    pub id: u32,
    pub views: u32,
    /// Centro del marcador en el marco de las poses.
    pub position: [f64; 3],
    pub sigma: f64,
    pub reprojection_px: f64,
}

#[unsafe(no_mangle)]
pub extern "C" fn esc_markers_new() -> *mut EscMarkers {
    Box::into_raw(Box::new(EscMarkers { tracker: MarkerTracker::default() }))
}

/// # Safety
/// `m` de `esc_markers_new` y sin liberar.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_markers_free(m: *mut EscMarkers) {
    if !m.is_null() {
        drop(unsafe { Box::from_raw(m) });
    }
}

/// # Safety
/// `m` válido.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_markers_clear(m: *mut EscMarkers) {
    if let Some(m) = unsafe { m.as_mut() } {
        m.tracker.clear();
    }
}

/// Busca marcadores tag36h11 en la luminancia de un fotograma y acumula sus observaciones.
/// `cam_to_world` column-major en convención OpenCV. Devuelve cuántos ve, -1 si hay error.
///
/// # Safety
/// `luma` con `stride`×`height` bytes; `cam_to_world` con 16 floats.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_markers_observe(
    m: *mut EscMarkers, luma: *const u8, width: u32, height: u32, stride: u32, intrinsics: Intrinsics, cam_to_world: *const f32,
) -> i32 {
    if m.is_null() || luma.is_null() || cam_to_world.is_null() || stride < width || width == 0 || height == 0 {
        return -1;
    }
    let (w, h, st) = (width as usize, height as usize, stride as usize);
    let data = unsafe { slice::from_raw_parts(luma, st * (h - 1) + w) };
    let pose = Mat4::from_cols_slice(unsafe { slice::from_raw_parts(cam_to_world, 16) }).as_dmat4();
    unsafe { &mut *m }.tracker.observe(data, w, h, st, intrinsics, pose).len() as i32
}

/// Posiciones 3D de los marcadores vistos desde ≥ 3 sitios con paralaje. Devuelve cuántos hay
/// (puede superar `capacity`; solo se escriben los que caben).
///
/// # Safety
/// `out` válido para `capacity` elementos.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_markers_solve(m: *const EscMarkers, out: *mut EscMarker, capacity: u32) -> u32 {
    let Some(m) = (unsafe { m.as_ref() }) else { return 0 };
    let found = m.tracker.solve();
    if !out.is_null() {
        for (i, f) in found.iter().take(capacity as usize).enumerate() {
            let v = EscMarker { id: f.id, views: f.views, position: f.position.to_array(), sigma: f.sigma, reprojection_px: f.reprojection_px };
            unsafe { out.add(i).write(v) };
        }
    }
    found.len() as u32
}

// ───────────────────────────── Grafo de poses y registro global ─────────────────────────────

use crate::posegraph::{self, LoopMeasurement, ProjectGcp, Section};
use glam::DMat4;

#[repr(C)]
#[derive(Clone, Copy)]
pub struct EscGraphSection {
    /// Sección → proyecto, column-major. Entrada y salida.
    pub transform: [f64; 16],
    /// Centro de la sección en su marco local.
    pub center: [f64; 3],
    pub jornada: u32,
    pub in_project_frame: u8,
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct EscGraphLoop {
    pub i: u32,
    pub j: u32,
    /// Salida de `esc_icp_align(source = sección j local, target = sección i local)`.
    pub transform: [f32; 16],
    pub information: [f64; 36],
    /// Salida: χ² final (NaN si no válida) y si se ha usado (0 = rechazada).
    pub chi2: f64,
    pub active: u8,
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct EscGraphGcp {
    pub section: u32,
    pub local: [f64; 3],
    pub survey: [f64; 3],
    pub sigma: f64,
}

/// Optimiza las poses de todas las secciones. `model` como en `esc_georef_solve` (0..4). Pasar solo
/// puntos de control, no los de comprobación. 0 ok, -1 argumentos inválidos.
///
/// # Safety
/// Punteros válidos para sus tamaños (`loops`/`gcps` pueden ser NULL si su tamaño es 0).
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_graph_optimize(
    sections: *mut EscGraphSection, section_count: u32, loops: *mut EscGraphLoop, loop_count: u32,
    gcps: *const EscGraphGcp, gcp_count: u32, model: u32,
) -> i32 {
    if sections.is_null() || section_count == 0 || model > 4
        || (loop_count > 0 && loops.is_null()) || (gcp_count > 0 && gcps.is_null())
    {
        return -1;
    }
    let secs = unsafe { slice::from_raw_parts_mut(sections, section_count as usize) };
    let lps: &mut [EscGraphLoop] = if loop_count == 0 { &mut [] } else { unsafe { slice::from_raw_parts_mut(loops, loop_count as usize) } };
    let pts: &[EscGraphGcp] = if gcp_count == 0 { &[] } else { unsafe { slice::from_raw_parts(gcps, gcp_count as usize) } };
    let mut s: Vec<Section> = secs
        .iter()
        .map(|x| Section {
            pose: DMat4::from_cols_array(&x.transform),
            center: DVec3::from_array(x.center),
            jornada: x.jornada,
            in_project_frame: x.in_project_frame != 0,
        })
        .collect();
    let l: Vec<LoopMeasurement> = lps
        .iter()
        .map(|x| LoopMeasurement {
            i: x.i as usize,
            j: x.j as usize,
            z: Mat4::from_cols_array(&x.transform).as_dmat4(),
            info: std::array::from_fn(|a| std::array::from_fn(|b| x.information[a * 6 + b])),
        })
        .collect();
    let g: Vec<ProjectGcp> = pts
        .iter()
        .map(|x| ProjectGcp {
            section: x.section as usize,
            local: DVec3::from_array(x.local),
            survey: DVec3::from_array(x.survey),
            sigma: x.sigma,
        })
        .collect();
    let model = [Model::Yaw4, Model::YawScale5, Model::Rigid6, Model::Similarity7, Model::Auto][model as usize];
    let r = posegraph::optimize_project(&mut s, &l, &g, model, &posegraph::Options::default());
    for (o, x) in secs.iter_mut().zip(&s) {
        o.transform = x.pose.to_cols_array();
    }
    for (k, o) in lps.iter_mut().enumerate() {
        o.chi2 = r.loop_chi2[k];
        o.active = r.loop_active[k] as u8;
    }
    0
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct EscProjectPart {
    /// TSDF guardado con `esc_scanner_save`.
    pub path: *const c_char,
    /// Sección → proyecto, column-major.
    pub transform: [f32; 16],
    /// Caja de la sección en su marco local.
    pub min: [f32; 3],
    pub max: [f32; 3],
}

/// Funde los TSDF de todas las secciones en una sola malla, por teselas de `tile_m` metros (memoria
/// acotada). NULL si falla. Liberar con `esc_mesh_free`.
///
/// # Safety
/// `parts` válido para `count` elementos con rutas válidas.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_project_fuse(parts: *const EscProjectPart, count: u32, params: TsdfParams, tile_m: f32, min_weight: f32, smooth_iterations: u32) -> *mut EscMesh {
    if parts.is_null() || count == 0 || !(params.voxel_size > 0.0) || !(params.truncation > 0.0) || !(tile_m > 0.0) {
        return ptr::null_mut();
    }
    let mut list = Vec::new();
    for p in unsafe { slice::from_raw_parts(parts, count as usize) } {
        if p.path.is_null() {
            return ptr::null_mut();
        }
        let Ok(path) = (unsafe { CStr::from_ptr(p.path) }).to_str() else { return ptr::null_mut() };
        list.push(crate::project_fuse::Part {
            path: path.into(),
            transform: Mat4::from_cols_array(&p.transform),
            min: p.min.into(),
            max: p.max.into(),
        });
    }
    match crate::project_fuse::fuse(&list, params, tile_m, 3, min_weight) {
        Ok(mut mesh) if !mesh.positions.is_empty() => {
            if smooth_iterations > 0 {
                mesh.taubin_smooth(smooth_iterations as usize, 0.5, -0.53);
            }
            Box::into_raw(Box::new(EscMesh { mesh }))
        }
        _ => ptr::null_mut(),
    }
}

#[repr(C)]
pub struct EscGlobalResult {
    /// Column-major: T · source ≈ target.
    pub transform: [f32; 16],
    pub score: f32,
    pub second_score: f32,
    /// 1 si es fiable (encaja bien y no hay otra solución parecida).
    pub reliable: u8,
}

/// Registro sin pose inicial (y vertical en ambas). `voxel` típico 0.08. 0 ok, -1 sin solución.
///
/// # Safety
/// Punteros válidos.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_global_register(source: *const EscMesh, target: *const EscMesh, voxel: f32, out: *mut EscGlobalResult) -> i32 {
    if source.is_null() || target.is_null() || out.is_null() || !(voxel > 0.0) {
        return -1;
    }
    let (s, t) = unsafe { (PointCloud::from_mesh(&(*source).mesh), PointCloud::from_mesh(&(*target).mesh)) };
    let Some(r) = crate::global_reg::register(&s, &t, voxel) else { return -1 };
    unsafe {
        *out = EscGlobalResult {
            transform: r.transform.to_cols_array(),
            score: r.score,
            second_score: r.second_score,
            reliable: r.is_reliable() as u8,
        };
    }
    0
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn merge_applies_transforms_and_offsets_indices() {
        let tri = Mesh {
            positions: vec![[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]],
            normals: vec![[0.0, 0.0, 1.0]; 3],
            colors: vec![[10, 20, 30]; 3],
            indices: vec![0, 1, 2],
        };
        let a = Box::into_raw(Box::new(EscMesh { mesh: tri.clone() }));
        let b = Box::into_raw(Box::new(EscMesh { mesh: tri }));
        let t = [Mat4::IDENTITY, Mat4::from_rotation_translation(glam::Quat::from_rotation_z(std::f32::consts::FRAC_PI_2), glam::Vec3::new(5.0, 0.0, 0.0))];
        let flat: Vec<f32> = t.iter().flat_map(|m| m.to_cols_array()).collect();
        let list = [a as *const EscMesh, b as *const EscMesh];
        let m = unsafe { esc_mesh_merge(list.as_ptr(), flat.as_ptr(), 2) };
        let merged = unsafe { &(*m).mesh };
        assert_eq!(merged.positions.len(), 6);
        assert_eq!(merged.indices, vec![0, 1, 2, 3, 4, 5]);
        let p = merged.positions[4]; // (1,0,0) girado 90° + (5,0,0) = (5,1,0)
        assert!((p[0] - 5.0).abs() < 1e-6 && (p[1] - 1.0).abs() < 1e-6);
        assert!((merged.normals[4][2] - 1.0).abs() < 1e-6);
        unsafe {
            esc_mesh_free(a);
            esc_mesh_free(b);
            esc_mesh_free(m);
        }
    }
}
