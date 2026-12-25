//! Funciones para Swift del refinado de pose (`pose_refine`) y del aviso de zonas sin medir (`unmeasured`).

use crate::ffi::{EscDepthFrame, EscScanner};
use crate::pose_refine::{PoseRefiner, RefineReport};
use crate::tsdf::DepthFrame;
use glam::Mat4;
use std::slice;

/// El fotograma sin color. `None` si las dimensiones no cuadran.
unsafe fn view<'a>(f: &'a EscDepthFrame) -> Option<DepthFrame<'a>> {
    let (w, h, stride, cs) = (f.width as usize, f.height as usize, f.depth_stride as usize / 4, f.confidence_stride as usize);
    if f.depth.is_null() || w == 0 || h == 0 || stride < w || (!f.confidence.is_null() && cs < w) {
        return None;
    }
    Some(DepthFrame {
        depth: unsafe { slice::from_raw_parts(f.depth, stride * (h - 1) + w) },
        width: w,
        height: h,
        stride,
        confidence: (!f.confidence.is_null()).then(|| (unsafe { slice::from_raw_parts(f.confidence, cs * (h - 1) + w) }, cs)),
        min_confidence: f.min_confidence,
        intrinsics: f.intrinsics,
        cam_to_world: Mat4::from_cols_array(&f.cam_to_world),
        color: None,
    })
}

#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct EscRefineReport {
    /// 1 = se ha corregido con este fotograma; 0 = se mantiene la última corrección.
    pub applied: u8,
    /// De 0 a 6 direcciones que la escena no deja corregir (3 = pared lisa).
    pub free_directions: u8,
    /// Parte de los puntos que cae cerca de lo ya escaneado (0–1).
    pub overlap: f32,
    /// Distancia media a la superficie antes y después (m).
    pub before: f32,
    pub after: f32,
}

/// Uno por escaneo. Liberar con `esc_refiner_free`.
#[unsafe(no_mangle)]
pub extern "C" fn esc_refiner_new() -> *mut PoseRefiner {
    Box::into_raw(Box::default())
}

/// # Safety
/// `r` de `esc_refiner_new`, o NULL.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_refiner_free(r: *mut PoseRefiner) {
    if !r.is_null() {
        drop(unsafe { Box::from_raw(r) });
    }
}

/// Calcula la pose con la que fundir `f` y la escribe en `out_pose` (cámara→mundo, 16 f32 por columnas, OpenCV). No funde ni
/// cambia `f`: hay que copiarla en `f->cam_to_world` antes de `esc_scanner_integrate`. `report` puede ser NULL.
/// Devuelve 0, o -1 si los argumentos no valen.
///
/// # Safety
/// Punteros válidos, los de `f` con las dimensiones indicadas; `out_pose` con sitio para 16 f32.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_refiner_refine(r: *mut PoseRefiner, s: *const EscScanner, f: *const EscDepthFrame, out_pose: *mut f32, report: *mut EscRefineReport) -> i32 {
    let (Some(r), Some(s), Some(f)) = (unsafe { r.as_mut() }, unsafe { s.as_ref() }, unsafe { f.as_ref() }) else { return -1 };
    let Some(frame) = (unsafe { view(f) }) else { return -1 };
    if out_pose.is_null() {
        return -1;
    }
    let (pose, RefineReport { applied, overlap, before, after, free_directions }) = r.refine(&s.volume, &frame);
    unsafe { slice::from_raw_parts_mut(out_pose, 16) }.copy_from_slice(&pose.to_cols_array());
    if let Some(out) = unsafe { report.as_mut() } {
        *out = EscRefineReport { applied: applied.into(), free_directions: free_directions as u8, overlap, before, after };
    }
    0
}

/// Marca con 1 en `mask` (`width`×`height` bytes) lo que el LiDAR no consigue medir y el escaneo no tiene. Devuelve la parte
/// marcada de la imagen (0–1), o -1. Es para avisar, un par de veces por segundo: no rellena nada.
///
/// # Safety
/// Punteros válidos, los de `f` con las dimensiones indicadas; `mask` con sitio para `width`×`height`.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_unmeasured_mask(s: *const EscScanner, f: *const EscDepthFrame, min_weight: f32, mask: *mut u8) -> f32 {
    let (Some(s), Some(f)) = (unsafe { s.as_ref() }, unsafe { f.as_ref() }) else { return -1.0 };
    let Some(frame) = (unsafe { view(f) }) else { return -1.0 };
    if mask.is_null() || frame.width < 8 || frame.height < 8 {
        return -1.0;
    }
    let n = frame.width * frame.height;
    crate::unmeasured::mark(&s.volume, &frame, min_weight, unsafe { slice::from_raw_parts_mut(mask, n) })
}
