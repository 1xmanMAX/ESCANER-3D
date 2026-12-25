//! Funciones para Swift del ajuste conjunto (`ajuste_conjunto`). Cabecera: include/ajuste.h.

use crate::ajuste_conjunto::{Ajuste, Foto, Informe, Parametros, Rigida};
use crate::camera::Intrinsics;
use glam::{DMat3, DVec3, Mat4};
use std::ffi::c_void;
use std::slice;

/// Devuelve false para cancelar.
pub type EscAjusteProgreso = Option<unsafe extern "C" fn(f32, *mut c_void) -> bool>;

#[unsafe(no_mangle)]
pub extern "C" fn esc_ajuste_parametros() -> Parametros {
    Parametros::default()
}

/// Liberar con `esc_ajuste_libre`.
#[unsafe(no_mangle)]
pub extern "C" fn esc_ajuste_nuevo(p: Parametros) -> *mut Ajuste {
    Box::into_raw(Box::new(Ajuste::nuevo(p)))
}

/// # Safety
/// `a` de `esc_ajuste_nuevo`, o NULL.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_ajuste_libre(a: *mut Ajuste) {
    if !a.is_null() {
        drop(unsafe { Box::from_raw(a) });
    }
}

/// Copia lo que necesita de una foto. Pasos en elementos. Devuelve su número (0, 1, …), o -1 si los argumentos no valen.
///
/// # Safety
/// Punteros válidos con las dimensiones indicadas; `conf` puede ser NULL.
#[unsafe(no_mangle)]
#[allow(clippy::too_many_arguments)]
pub unsafe extern "C" fn esc_ajuste_foto(
    a: *mut Ajuste, prof: *const f32, pw: u32, ph: u32, p_paso: u32, conf: *const u8, c_paso: u32,
    gris: *const u8, gw: u32, gh: u32, g_paso: u32, k: Intrinsics, cam_a_mundo: *const f32,
) -> i32 {
    let Some(a) = (unsafe { a.as_mut() }) else { return -1 };
    let (pw, ph, pp, cp) = (pw as usize, ph as usize, p_paso as usize, c_paso as usize);
    let (gw, gh, gp) = (gw as usize, gh as usize, g_paso as usize);
    if prof.is_null() || gris.is_null() || cam_a_mundo.is_null() || pw < 32 || ph < 32 || gw < 64 || gh < 64 || pp < pw || gp < gw || (!conf.is_null() && cp < pw) {
        return -1;
    }
    let m = Mat4::from_cols_slice(unsafe { slice::from_raw_parts(cam_a_mundo, 16) }).as_dmat4();
    if !m.is_finite() || !(k.fx > 0.0 && k.fy > 0.0) {
        return -1;
    }
    fn junta<T: Copy>(d: &[T], w: usize, h: usize, p: usize) -> Vec<T> {
        (0..h).flat_map(|y| d[y * p..y * p + w].iter().copied()).collect()
    }
    let prof = junta(unsafe { slice::from_raw_parts(prof, pp * (ph - 1) + pw) }, pw, ph, pp);
    let conf = if conf.is_null() { Vec::new() } else { junta(unsafe { slice::from_raw_parts(conf, cp * (ph - 1) + pw) }, pw, ph, cp) };
    let gris = junta(unsafe { slice::from_raw_parts(gris, gp * (gh - 1) + gw) }, gw, gh, gp);
    let r = DMat3::from_quat(glam::DQuat::from_mat3(&DMat3::from_mat4(m)).normalize());
    let pose = Rigida { r, t: DVec3::new(m.w_axis.x, m.w_axis.y, m.w_axis.z) };
    a.agrega(Foto::nueva(&prof, pw, ph, &conf, &gris, gw, gh, k, pose)) as i32
}

/// Devuelve 1 si ha corregido, 0 si lo deja como estaba (no mejoraba, o se ha cancelado), -1 si `a` es NULL.
///
/// # Safety
/// `a` de `esc_ajuste_nuevo`; `informe` puede ser NULL. `progreso` se llama desde este mismo hilo.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_ajuste_resuelve(a: *mut Ajuste, progreso: EscAjusteProgreso, usuario: *mut c_void, informe: *mut Informe) -> i32 {
    let Some(a) = (unsafe { a.as_mut() }) else { return -1 };
    let r = a.resuelve(&mut |v| progreso.is_none_or(|f| unsafe { f(v, usuario) }));
    if let Some(i) = unsafe { informe.as_mut() } {
        *i = r;
    }
    r.aplicado as i32
}

/// Pose corregida de la foto (cámara→mundo, 16 float por columnas, OpenCV). 0 = bien, -1 = argumentos malos.
///
/// # Safety
/// `pose` con sitio para 16 float.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_ajuste_pose(a: *const Ajuste, foto: u32, pose: *mut f32) -> i32 {
    let Some(p) = (unsafe { a.as_ref() }).and_then(|a| a.pose(foto as usize)) else { return -1 };
    if pose.is_null() {
        return -1;
    }
    let m = glam::DMat4::from_mat3_translation(p.r, p.t).as_mat4();
    unsafe { slice::from_raw_parts_mut(pose, 16) }.copy_from_slice(&m.to_cols_array());
    0
}

/// Corrige un mapa de profundidad de esa foto en su sitio, a cualquier resolución con el mismo encuadre (LiDAR o red).
///
/// # Safety
/// `prof` con `paso`×`h` float.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_ajuste_corrige(a: *const Ajuste, foto: u32, prof: *mut f32, w: u32, h: u32, paso: u32) -> i32 {
    let Some(a) = (unsafe { a.as_ref() }) else { return -1 };
    let (w, h, paso) = (w as usize, h as usize, paso as usize);
    if prof.is_null() || w == 0 || h == 0 || paso < w || a.pose(foto as usize).is_none() {
        return -1;
    }
    a.corrige(foto as usize, unsafe { slice::from_raw_parts_mut(prof, paso * (h - 1) + w) }, w, h, paso);
    0
}
