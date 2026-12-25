//! Funciones para Swift de la miniatura por trozos (`preview_groups`). Ver `include/preview.h`.

use crate::ffi::EscScanner;
use crate::preview_groups::{LivePreview, Options};
use glam::Vec3;
use std::ptr;

#[repr(C)]
#[derive(Clone, Copy)]
pub struct EscPreviewOptions {
    pub center: [f32; 3],
    pub max_triangles: u32,
    pub max_groups: u32,
    pub min_weight: f32,
    pub quality: u8,
}

#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct EscPreviewChanges {
    pub updated: u32,
    pub removed: u32,
    pub pending: u32,
    pub triangles: u32,
}

#[repr(C)]
pub struct EscPreviewGroup {
    pub key: [i32; 3],
    /// 0 = todo el detalle; 1, 2, 3 = celdas 2, 4, 8 veces mayores.
    pub level: u32,
    pub vertices: u32,
    pub triangles: u32,
    pub positions: *const f32,
    pub normals: *const f32,
    pub colors: *const u8,
    pub indices: *const u32,
}

/// Uno por pantalla de escaneo. Liberar con `esc_preview_free`.
#[unsafe(no_mangle)]
pub extern "C" fn esc_preview_new() -> *mut LivePreview {
    Box::into_raw(Box::default())
}

/// # Safety
/// `p` de `esc_preview_new`, o NULL.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_preview_free(p: *mut LivePreview) {
    if !p.is_null() {
        drop(unsafe { Box::from_raw(p) });
    }
}

/// Rehace lo que ha cambiado desde la llamada anterior. Lee el volumen: en la misma cola que `esc_scanner_integrate`.
/// Devuelve 0, o -1 si los argumentos no valen.
///
/// # Safety
/// Punteros válidos; `out` puede ser NULL.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_preview_update(p: *mut LivePreview, s: *const EscScanner, o: *const EscPreviewOptions, out: *mut EscPreviewChanges) -> i32 {
    let (Some(p), Some(s), Some(o)) = (unsafe { p.as_mut() }, unsafe { s.as_ref() }, unsafe { o.as_ref() }) else { return -1 };
    let center = Vec3::from(o.center);
    if !center.is_finite() || !o.min_weight.is_finite() {
        return -1;
    }
    p.update(&s.volume, &Options { center, max_triangles: o.max_triangles, max_groups: o.max_groups, quality: o.quality != 0, min_weight: o.min_weight });
    if let Some(out) = unsafe { out.as_mut() } {
        *out = EscPreviewChanges { updated: p.updated.len() as u32, removed: p.removed.len() as u32, pending: p.pending() as u32, triangles: p.triangles() as u32 };
    }
    0
}

/// Grupo `i` (de 0 a `updated`) de la última actualización: sustituye entero al que hubiera con su `key`. Los punteros valen
/// hasta la siguiente `esc_preview_update` o `esc_preview_free`. Devuelve 0, o -1 si no existe.
///
/// # Safety
/// Punteros válidos.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_preview_group(p: *const LivePreview, i: u32, out: *mut EscPreviewGroup) -> i32 {
    let (Some(p), false) = (unsafe { p.as_ref() }, out.is_null()) else { return -1 };
    let Some(g) = p.updated.get(i as usize) else { return -1 };
    let m = &g.mesh;
    unsafe {
        ptr::write(out, EscPreviewGroup {
            key: g.key.to_array(),
            level: g.level as u32,
            vertices: m.vertex_count() as u32,
            triangles: m.triangle_count() as u32,
            positions: m.positions.as_ptr().cast(),
            normals: m.normals.as_ptr().cast(),
            colors: m.colors.as_ptr().cast(),
            indices: m.indices.as_ptr(),
        });
    }
    0
}

/// Clave del grupo `i` (de 0 a `removed`) que ha dejado de existir. Devuelve 0, o -1 si no existe.
///
/// # Safety
/// `key` con sitio para 3 enteros.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_preview_removed(p: *const LivePreview, i: u32, key: *mut i32) -> i32 {
    let (Some(p), false) = (unsafe { p.as_ref() }, key.is_null()) else { return -1 };
    let Some(k) = p.removed.get(i as usize) else { return -1 };
    unsafe { ptr::copy_nonoverlapping(k.to_array().as_ptr(), key, 3) };
    0
}
