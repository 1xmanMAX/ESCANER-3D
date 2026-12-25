//! Funciones para Swift del refinado de pose (`pose_refine`) y del aviso de zonas sin medir (`unmeasured`).

use crate::ffi::{esc_scanner_integrate, EscDepthFrame, EscScanner};
use crate::pose_refine::{PoseRefiner, RefineOptions, RefineReport};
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

impl From<RefineReport> for EscRefineReport {
    fn from(r: RefineReport) -> Self {
        Self { applied: r.applied.into(), free_directions: r.free_directions as u8, overlap: r.overlap, before: r.before, after: r.after }
    }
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

/// Olvida la corrección. Llamar al vaciar el escaneo y cuando ARKit relocalice: su mundo ha cambiado y la anterior ya no vale.
///
/// # Safety
/// `r` válido o NULL.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_refiner_reset(r: *mut PoseRefiner) {
    if let Some(r) = unsafe { r.as_mut() } {
        r.reset();
    }
}

/// Todo lo de un fotograma: corrige la pose con el LiDAR y funde. Sustituye a `esc_scanner_integrate`.
///
/// - `lidar`: el fotograma del sensor, con la pose de ARKit. Es el que se compara con lo ya escaneado.
/// - `fuse`: lo que se funde, también con la pose de ARKit; NULL = el mismo `lidar`. Para la profundidad de la red.
/// - `lidar_offset`: lo que se suma a las medidas del LiDAR al comparar (m). Al fundir vale el de `esc_scanner_set_depth_offset`.
/// - `out_correction`: 16 f32 por columnas o NULL. Pose en el modelo = corrección · pose de ARKit: aplicarla a las fotos que se guarden y a
///   lo que se dibuje encima.
/// - `report`: puede ser NULL.
///
/// Los ajustes siguen al modo del escáner (`esc_scanner_set_object_mode`). Devuelve los bloques actualizados, o -1.
///
/// # Safety
/// Punteros válidos, los de los fotogramas con las dimensiones indicadas; `out_correction` con sitio para 16 f32.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_refiner_integrate(
    r: *mut PoseRefiner,
    s: *mut EscScanner,
    lidar: *const EscDepthFrame,
    fuse: *const EscDepthFrame,
    lidar_offset: f32,
    out_correction: *mut f32,
    report: *mut EscRefineReport,
) -> i64 {
    let (Some(r), Some(sc), Some(l)) = (unsafe { r.as_mut() }, unsafe { s.as_mut() }, unsafe { lidar.as_ref() }) else { return -1 };
    let Some(frame) = (unsafe { view(l) }) else { return -1 };
    r.options = if sc.volume.options.two_sided > 0.0 { RefineOptions::object() } else { RefineOptions::default() };
    let offset = std::mem::replace(&mut sc.volume.depth_offset, lidar_offset);
    let done = r.refine(&sc.volume, &frame).1;
    sc.volume.depth_offset = offset;
    if !out_correction.is_null() {
        unsafe { slice::from_raw_parts_mut(out_correction, 16) }.copy_from_slice(&r.correction.to_cols_array());
    }
    if let Some(out) = unsafe { report.as_mut() } {
        *out = done.into();
    }
    // SAFETY: solo tiene números y punteros prestados.
    let mut f = unsafe { std::ptr::read(if fuse.is_null() { lidar } else { fuse }) };
    f.cam_to_world = (r.correction * Mat4::from_cols_array(&f.cam_to_world)).to_cols_array();
    unsafe { esc_scanner_integrate(s, &f) }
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
    let (pose, done) = r.refine(&s.volume, &frame);
    unsafe { slice::from_raw_parts_mut(out_pose, 16) }.copy_from_slice(&pose.to_cols_array());
    if let Some(out) = unsafe { report.as_mut() } {
        *out = done.into();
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

#[cfg(test)]
mod tests {
    use super::*;
    use crate::camera::Intrinsics;
    use crate::ffi::{esc_scanner_free, esc_scanner_new, esc_scanner_set_object_mode, EscColorImage};
    use crate::tsdf::TsdfParams;
    use glam::Vec3;
    use std::ptr;

    #[test]
    fn one_call_refines_and_fuses() {
        // Rincón de tres planos a 1 m; el segundo fotograma llega con 1 cm de deriva en la pose.
        let k = Intrinsics { fx: 212.0, fy: 212.0, cx: 128.0, cy: 96.0 };
        let planes = [(Vec3::new(0.6, 0.0, 0.8), 1.4f32), (Vec3::new(-0.8, 0.0, 0.6), 1.2), (Vec3::Y, 0.4)];
        let depth: Vec<f32> = (0..256 * 192)
            .map(|i| planes.iter().map(|(n, d)| d / n.dot(k.unproject((i % 256) as f32 + 0.5, (i / 256) as f32 + 0.5, 1.0))).filter(|z| *z > 0.0).fold(f32::MAX, f32::min))
            .collect();
        let frame = |x: f32| EscDepthFrame {
            depth: depth.as_ptr(), width: 256, height: 192, depth_stride: 1024, confidence: ptr::null(), confidence_stride: 0, min_confidence: 0, intrinsics: k,
            cam_to_world: Mat4::from_translation(Vec3::X * x).to_cols_array(),
            color: EscColorImage { format: 0, width: 0, height: 0, plane0: ptr::null(), plane0_stride: 0, plane1: ptr::null(), plane1_stride: 0 },
        };
        let (mut c, mut rep) = ([0f32; 16], EscRefineReport::default());
        for object in [0, 1] {
            unsafe {
                let (r, s) = (esc_refiner_new(), esc_scanner_new(TsdfParams::default()));
                esc_scanner_set_object_mode(s, object);
                // Bastantes fotos buenas: hasta pasar el umbral del modo objeto se funde sin corregir, y el modelo no debe moverse.
                (0..60).for_each(|_| assert!(esc_refiner_integrate(r, s, &frame(0.0), ptr::null(), 0.0, ptr::null_mut(), ptr::null_mut()) > 0));
                // Se funde otro fotograma distinto del que se compara. La inercia reparte la corrección entre varios.
                (0..60).for_each(|_| assert!(esc_refiner_integrate(r, s, &frame(0.01), &frame(0.01), 0.0, c.as_mut_ptr(), &mut rep) > 0));
                assert!(rep.overlap > 0.9 && (c[12] + 0.01).abs() < 0.002, "{object}: {c:?}");
                esc_refiner_reset(r);
                assert_eq!((*r).correction, Mat4::IDENTITY);
                assert_eq!(esc_refiner_integrate(r, s, ptr::null(), ptr::null(), 0.0, ptr::null_mut(), ptr::null_mut()), -1);
                esc_refiner_free(r);
                esc_scanner_free(s);
            }
        }
    }
}
