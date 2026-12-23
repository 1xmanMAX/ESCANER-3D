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
    volume: TsdfVolume,
}

pub struct EscMesh {
    mesh: Mesh,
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
    if f.depth.is_null() || f.width == 0 || f.height == 0 || (f.depth_stride as usize) < f.width as usize * 4 {
        return -1;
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
    let frame = DepthFrame {
        depth,
        width: w,
        height: h,
        stride,
        confidence,
        min_confidence: f.min_confidence,
        intrinsics: f.intrinsics,
        cam_to_world: Mat4::from_cols_array(&f.cam_to_world),
        color,
    };
    s.volume.integrate(&frame) as i64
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
            if format == 2 { pc.write_ply(path) } else { pc.write_gaussian_init_ply(path, 0.1) }
        }
        _ => return -1,
    };
    if r.is_ok() { 0 } else { -1 }
}
