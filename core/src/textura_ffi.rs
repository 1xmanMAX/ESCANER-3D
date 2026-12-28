//! API C de la textura. Ver `include/textura.h`.

use crate::mesh::Mesh;
use crate::textura::{Opciones, alinea_dataset, exporta};
use std::ffi::{CStr, c_char, c_void};
use std::path::Path;
use std::slice;

#[repr(C)]
#[derive(Clone, Copy)]
pub struct EscTexturaOpciones {
    /// Lado máximo del atlas; 0 = 4096.
    pub max_lado: u32,
    /// Calidad JPEG 30–100; 0 = 85.
    pub calidad: u32,
    /// Texeles por píxel de foto; 0 = 1.
    pub detalle: f32,
    pub sin_alinear: u8,
    pub sin_nivelar: u8,
    /// Poses de `esc_mesh_bordes`; NULL = ajustarlas aquí.
    pub poses: *const EscPosesFotos,
}

/// Poses de las fotos ya ajustadas, para no repetirlo.
pub struct EscPosesFotos(pub(crate) std::sync::Arc<crate::textura::PosesFotos>);

/// # Safety
/// `p` viene de `esc_mesh_bordes` o es NULL.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_poses_fotos_free(p: *mut EscPosesFotos) {
    if !p.is_null() { drop(unsafe { Box::from_raw(p) }) }
}

#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct EscTexturaInforme {
    pub fotos: u32,
    pub fotos_usadas: u32,
    pub glb_bytes: u64,
    pub usdz_bytes: u64,
    pub sin_foto: f32,
    pub mm_por_texel: f32,
    pub correccion_mm: f32,
    pub correccion_grados: f32,
}

/// Recibe 0..1; devolver 0 cancela. Llega desde varios hilos.
pub type EscTexturaProgreso = Option<unsafe extern "C" fn(f32, *mut c_void) -> u8>;

#[derive(Clone, Copy)]
struct Usuario(*mut c_void);
unsafe impl Send for Usuario {}
unsafe impl Sync for Usuario {}

unsafe fn texto<'a>(p: *const c_char) -> Option<&'a str> {
    if p.is_null() { None } else { unsafe { CStr::from_ptr(p) }.to_str().ok() }
}

/// Copia el mensaje y da el código: 1 si es «cancelado», -1 si no.
unsafe fn avisa_error(m: &str, error: *mut c_char, error_len: usize) -> i32 {
    if !error.is_null() && error_len > 0 {
        let mut n = m.len().min(error_len - 1);
        while !m.is_char_boundary(n) {
            n -= 1;
        }
        unsafe {
            std::ptr::copy_nonoverlapping(m.as_ptr(), error as *mut u8, n);
            *error.add(n) = 0;
        }
    }
    if m == "cancelado" { 1 } else { -1 }
}

#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct EscFotosAlineadas {
    pub fotos: u32,
    pub correccion_mm: f32,
    pub correccion_grados: f32,
}

/// Corrige la deriva de las poses de `dataset` contra la malla `malla_ply`, antes de entrenar gaussianas. Bloqueante.
/// 0 = bien, 1 = cancelado, -1 = error; en los dos últimos casos las poses no cambian.
///
/// # Safety
/// `dataset` y `malla_ply` son UTF-8 acabado en cero; `informe` y `error` pueden ser NULL; `error` tiene `error_len` bytes.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_fotos_alinear(
    dataset: *const c_char, malla_ply: *const c_char, progreso: EscTexturaProgreso, usuario: *mut c_void,
    informe: *mut EscFotosAlineadas, error: *mut c_char, error_len: usize,
) -> i32 {
    let falla = |m: &str| unsafe { avisa_error(m, error, error_len) };
    let (Some(d), Some(p)) = (unsafe { (texto(dataset), texto(malla_ply)) }) else { return falla("argumentos no válidos") };
    let us = Usuario(usuario);
    let avisa = move |x: f32| {
        let us = us;
        progreso.is_none_or(|f| unsafe { f(x, us.0) } != 0)
    };
    match std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
        let malla = Mesh::read_ply(p).map_err(|e| format!("malla: {e}"))?;
        alinea_dataset(Path::new(d), &malla, &avisa)
    })) {
        Ok(Ok((fotos, correccion_mm, correccion_grados))) => {
            if let Some(o) = unsafe { informe.as_mut() } {
                *o = EscFotosAlineadas { fotos: fotos as u32, correccion_mm, correccion_grados };
            }
            0
        }
        Ok(Err(e)) => falla(&e),
        Err(_) => falla("fallo interno al alinear las fotos"),
    }
}

/// Pega las fotos de `dataset` a la malla y escribe GLB y/o USDZ. Bloqueante.
/// 0 = bien, 1 = cancelado, -1 = error (mensaje en `error`).
///
/// # Safety
/// `posiciones` (3 f32) y `colores` (3 u8, puede ser NULL) tienen `n_vertices` elementos; `indices`,
/// `3 × n_triangulos`. `dataset`, `glb` y `usdz` son UTF-8 acabado en cero (`glb` o `usdz` pueden ser NULL).
/// `error` tiene `error_len` bytes.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_textura_exportar(
    dataset: *const c_char,
    posiciones: *const f32,
    colores: *const u8,
    n_vertices: u64,
    indices: *const u32,
    n_triangulos: u64,
    opciones: EscTexturaOpciones,
    glb: *const c_char,
    usdz: *const c_char,
    progreso: EscTexturaProgreso,
    usuario: *mut c_void,
    informe: *mut EscTexturaInforme,
    error: *mut c_char,
    error_len: usize,
) -> i32 {
    let falla = |m: &str| unsafe { avisa_error(m, error, error_len) };
    let (g, u) = unsafe { (texto(glb), texto(usdz)) };
    let Some(d) = (unsafe { texto(dataset) }) else { return falla("falta el dataset") };
    if posiciones.is_null() || indices.is_null() || (g.is_none() && u.is_none()) {
        return falla("argumentos no válidos");
    }
    let nv = n_vertices as usize;
    let malla = Mesh {
        positions: unsafe { slice::from_raw_parts(posiciones, nv * 3) }.chunks_exact(3).map(|p| [p[0], p[1], p[2]]).collect(),
        colors: if colores.is_null() { Vec::new() } else { unsafe { slice::from_raw_parts(colores, nv * 3) }.chunks_exact(3).map(|p| [p[0], p[1], p[2]]).collect() },
        indices: unsafe { slice::from_raw_parts(indices, n_triangulos as usize * 3) }.to_vec(),
        normals: Vec::new(),
    };
    let op = Opciones {
        max_lado: if opciones.max_lado == 0 { 4096 } else { opciones.max_lado as usize },
        detalle: if opciones.detalle > 0.0 { opciones.detalle.min(2.0) } else { 1.0 },
        alinear: opciones.sin_alinear == 0,
        nivelar: opciones.sin_nivelar == 0,
        poses: unsafe { opciones.poses.as_ref() }.map(|p| p.0.clone()),
        ..Default::default()
    };
    let calidad = if opciones.calidad == 0 { 85 } else { opciones.calidad.min(100) as u8 };
    let salidas: Vec<&Path> = [g, u].into_iter().flatten().map(Path::new).collect();
    let us = Usuario(usuario);
    let avisa = move |x: f32| {
        let us = us;
        progreso.is_none_or(|f| unsafe { f(x, us.0) } != 0)
    };
    let r = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| exporta(Path::new(d), &malla, &op, calidad, &salidas, &avisa)));
    match r {
        Ok(Ok((b, i))) => {
            if let Some(o) = unsafe { informe.as_mut() } {
                *o = EscTexturaInforme {
                    fotos: i.fotos as u32,
                    fotos_usadas: i.fotos_usadas as u32,
                    glb_bytes: if g.is_some() { b[0] as u64 } else { 0 },
                    usdz_bytes: if u.is_some() { b[b.len() - 1] as u64 } else { 0 },
                    sin_foto: i.sin_foto,
                    mm_por_texel: i.mm_por_texel,
                    correccion_mm: i.correccion_mm,
                    correccion_grados: i.correccion_grados,
                };
            }
            0
        }
        Ok(Err(e)) => falla(&e),
        Err(_) => falla("fallo interno al texturizar"),
    }
}
