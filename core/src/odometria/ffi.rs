//! API C (include/odometria.h).

use super::{grabacion::Grabadora, Ajustes, Estado, Foto, Fotograma, Muestra, Odometria, Pose};
use crate::camera::Intrinsics;
use glam::{Mat4, Vec4};

pub struct EscOdometria {
    pub(super) o: Odometria,
    ultra: Option<Mat4>,
    graba: Option<Grabadora>,
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct EscOdoImu {
    tiempo: f64,
    giro: [f32; 3],
    gravedad: [f32; 3],
    aceleracion: [f32; 3],
}

#[repr(C)]
pub struct EscOdoImagen {
    gris: *const u8,
    ancho: u32,
    alto: u32,
    paso: u32,
    k: Intrinsics,
    tiempo: f64,
}

#[repr(C)]
pub struct EscOdoFotograma {
    tiempo: f64,
    profundidad: *const f32,
    prof_ancho: u32,
    prof_alto: u32,
    prof_paso: u32,
    confianza: *const u8,
    prof_k: Intrinsics,
    principal: EscOdoImagen,
    ultra: EscOdoImagen,
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct EscOdoPose {
    tiempo: f64,
    pose: [f32; 16],
    estado: i32,
    apoyo: f32,
    version: u32,
}

fn sale(p: &Pose, version: u32) -> EscOdoPose {
    // De los ejes OpenCV a los de ARKit.
    let m = p.m * Mat4::from_diagonal(Vec4::new(1.0, -1.0, -1.0, 1.0));
    EscOdoPose { tiempo: p.t, pose: m.to_cols_array(), estado: p.estado as i32, apoyo: p.apoyo, version }
}

unsafe fn foto(i: &EscOdoImagen, t: f64) -> Option<Foto> {
    let (w, h, paso) = (i.ancho as usize, i.alto as usize, i.paso as usize);
    if i.gris.is_null() || w < 64 || h < 64 || w > 8192 || h > 8192 || paso < w || !(i.k.fx > 1.0 && i.k.fy > 1.0) {
        return None;
    }
    let g = unsafe { std::slice::from_raw_parts(i.gris, paso * (h - 1) + w) };
    Some(Foto { t: if i.tiempo > 0.0 { i.tiempo } else { t }, w, h, k: i.k, gris: g.chunks(paso).flat_map(|f| f[..w].iter().copied()).collect() })
}

/// # Safety
/// Como dice `odometria.h`.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_odo_new(principal_a_ultra: *const f32) -> *mut EscOdometria {
    let ultra = (!principal_a_ultra.is_null()).then(|| Mat4::from_cols_slice(unsafe { std::slice::from_raw_parts(principal_a_ultra, 16) })).filter(|m| {
        // Una matriz de giro, y las cámaras a menos de 10 cm: si llega en milímetros, mejor sin ella.
        let r = glam::Mat3::from_mat4(*m);
        (r * r.transpose()).abs_diff_eq(glam::Mat3::IDENTITY, 0.02) && r.determinant() > 0.0 && m.w_axis.truncate().length() < 0.1
    });
    Box::into_raw(Box::new(EscOdometria { o: Odometria::nueva(ultra, Ajustes::default()), ultra, graba: None }))
}

/// # Safety
/// Como dice `odometria.h`.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_odo_free(o: *mut EscOdometria) {
    if !o.is_null() {
        let mut o = unsafe { Box::from_raw(o) };
        if let Some(g) = o.graba.take() { _ = g.cierra() }
    }
}

/// # Safety
/// Como dice `odometria.h`.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_odo_imu(o: *mut EscOdometria, m: *const EscOdoImu, n: u32) -> i32 {
    let Some(o) = (unsafe { o.as_mut() }) else { return -1 };
    if m.is_null() { return if n == 0 { 0 } else { -1 } }
    for m in unsafe { std::slice::from_raw_parts(m, n as usize) } {
        let m = Muestra { t: m.tiempo, giro: m.giro.into(), gravedad: m.gravedad.into(), aceleracion: m.aceleracion.into() };
        if o.graba.as_mut().is_some_and(|g| g.imu(&m).is_err()) { o.graba = None }
        o.o.imu(m);
    }
    0
}

/// # Safety
/// Como dice `odometria.h`.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_odo_fotograma(o: *mut EscOdometria, f: *const EscOdoFotograma, s: *mut EscOdoPose) -> i32 {
    let (Some(o), Some(f)) = (unsafe { o.as_mut() }, unsafe { f.as_ref() }) else { return -1 };
    if !f.tiempo.is_finite() { return -1 }
    let (w, h, paso) = (f.prof_ancho as usize, f.prof_alto as usize, f.prof_paso as usize / 4);
    let hay = !f.profundidad.is_null() && w > 0;
    if hay && (!(32..=2048).contains(&w) || !(32..=2048).contains(&h) || paso < w || !(f.prof_k.fx > 1.0)) { return -1 }
    let (w, h) = if hay { (w, h) } else { (32, 32) };
    let z = if hay {
        let z = unsafe { std::slice::from_raw_parts(f.profundidad, paso * (h - 1) + w) };
        z.chunks(paso).flat_map(|l| l[..w].iter().map(|z| if z.is_finite() && *z > 0.0 { *z } else { 0.0 })).collect()
    } else {
        vec![0.0; w * h]
    };
    let confianza = (hay && !f.confianza.is_null()).then(|| unsafe { std::slice::from_raw_parts(f.confianza, w * h) }.to_vec());
    let k = if hay { f.prof_k } else { Intrinsics { fx: 32.0, fy: 32.0, cx: 16.0, cy: 16.0 } };
    let f = Fotograma { t: f.tiempo, w, h, k, z, confianza, principal: unsafe { foto(&f.principal, f.tiempo) }, ultra: unsafe { foto(&f.ultra, f.tiempo) } };
    if o.graba.as_mut().is_some_and(|g| g.fotograma(&f).is_err()) { o.graba = None }
    let p = o.o.fotograma(&f);
    if !s.is_null() { unsafe { *s = sale(&p, o.o.version) } }
    p.estado as i32
}

/// # Safety
/// Como dice `odometria.h`.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_odo_poses(o: *const EscOdometria, s: *mut EscOdoPose, cabe: u32) -> i32 {
    let Some(o) = (unsafe { o.as_ref() }) else { return -1 };
    if !s.is_null() {
        for (i, p) in o.o.poses.iter().take(cabe as usize).enumerate() { unsafe { *s.add(i) = sale(p, o.o.version) } }
    }
    o.o.poses.len() as i32
}

/// # Safety
/// Como dice `odometria.h`.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_odo_terminar(o: *mut EscOdometria) -> i32 {
    let Some(o) = (unsafe { o.as_mut() }) else { return -1 };
    if let Some(g) = o.graba.take() { _ = g.cierra() }
    if o.o.poses.iter().all(|p| p.estado == Estado::Arrancando) { return -1 }
    o.o.termina();
    0
}

/// # Safety
/// Como dice `odometria.h`.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_odo_grabar(o: *mut EscOdometria, ruta: *const std::ffi::c_char) -> i32 {
    let Some(o) = (unsafe { o.as_mut() }) else { return -1 };
    if ruta.is_null() { return -1 }
    let Ok(r) = unsafe { std::ffi::CStr::from_ptr(ruta) }.to_str() else { return -1 };
    match Grabadora::nueva(std::path::Path::new(r), o.ultra) {
        Ok(g) => { o.graba = Some(g); 0 }
        Err(_) => -1,
    }
}

