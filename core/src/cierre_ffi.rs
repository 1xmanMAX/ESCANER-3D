//! API C de `cierre` (include/cierre.h).

use crate::camera::ColorImage;
use crate::cierre::{Ajustes, Cierre, Foto};
use crate::ffi::{depth_frame, esc_scanner_integrate, EscDepthFrame, EscScanner};
use crate::textura_ffi::EscTexturaProgreso;
use glam::Mat4;

pub struct EscCierre(Cierre);

#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct EscCierreInforme {
    fundido: u8,
    vuelta: u8,
    trabajando: u8,
    casa: f32,
    version: u32,
    claves: u32,
    megas: f32,
    escala: f32,
    vista: f32,
}

#[unsafe(no_mangle)]
pub extern "C" fn esc_cierre_new() -> *mut EscCierre {
    Box::into_raw(Box::new(EscCierre(Cierre::nuevo(Ajustes::default()))))
}

/// # Safety
/// `c` de `esc_cierre_new`, o NULL.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_cierre_free(c: *mut EscCierre) {
    if !c.is_null() { drop(unsafe { Box::from_raw(c) }) }
}

/// # Safety
/// `c` de `esc_cierre_new`, o NULL.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_cierre_reset(c: *mut EscCierre) {
    if let Some(c) = unsafe { c.as_mut() } { c.0 = Cierre::nuevo(Ajustes::default()) }
}

/// # Safety
/// Como dice `cierre.h`.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_cierre_integrate(
    c: *mut EscCierre, s: *mut EscScanner, lidar: *const EscDepthFrame, fuse: *const EscDepthFrame, tiempo: f64, lidar_offset: f32, correccion: *mut f32, informe: *mut EscCierreInforme,
) -> i32 {
    let (Some(c), Some(sc), Some(l)) = (unsafe { c.as_mut() }, unsafe { s.as_mut() }, unsafe { lidar.as_ref() }) else { return -1 };
    let Some(f) = (unsafe { depth_frame(l) }) else { return -1 };
    if !tiempo.is_finite() || !f.cam_to_world.is_finite() || f.width < 32 || f.height < 32 || f.stride < f.width { return -1 }
    // El brillo ya viene aparte en el búfer de ARKit.
    let foto = match f.color {
        Some(ColorImage::YCbCr420 { y, y_stride, width, height, .. }) if width >= 320 && height >= 240 => {
            Some(Foto { gris: y, w: width, h: height, paso: y_stride, k: f.intrinsics.scaled(width as f32 / f.width as f32, height as f32 / f.height as f32) })
        }
        _ => None,
    };
    let antes = std::mem::replace(&mut sc.volume.depth_offset, lidar_offset);
    c.0.fotograma_con(&mut sc.volume, &f, foto, tiempo, fuse.is_null());
    sc.volume.depth_offset = antes;
    let i = c.0.informe;
    if let (true, Some(e)) = (i.fundido, unsafe { fuse.as_ref() }) {
        // SAFETY: solo tiene números y punteros prestados.
        let mut e = unsafe { std::ptr::read(e) };
        // La misma escala que lo demás.
        let mut z = vec![];
        if c.0.factor != 1.0 && !e.depth.is_null() && e.height > 0 && e.depth_stride >= 4 * e.width {
            let n = e.depth_stride as usize / 4 * (e.height as usize - 1) + e.width as usize;
            z.extend(unsafe { std::slice::from_raw_parts(e.depth, n) }.iter().map(|z| z * c.0.factor));
            e.depth = z.as_ptr();
        }
        e.cam_to_world = (c.0.correccion * Mat4::from_cols_array(&e.cam_to_world)).to_cols_array();
        unsafe { esc_scanner_integrate(s, &e) };
        drop(z);
    }
    if !correccion.is_null() { unsafe { std::slice::from_raw_parts_mut(correccion, 16) }.copy_from_slice(&c.0.correccion.to_cols_array()) }
    unsafe { cuenta(&c.0, informe) };
    i.fundido as i32
}

unsafe fn cuenta(c: &Cierre, informe: *mut EscCierreInforme) {
    let i = c.informe;
    let megas = c.bytes() as f32 / 1048576.0;
    if let Some(o) = unsafe { informe.as_mut() } {
        *o = EscCierreInforme { fundido: i.fundido as u8, vuelta: i.vuelta as u8, trabajando: c.trabaja() as u8, casa: i.casa, version: i.cierres, claves: c.cuantas().0 as u32, megas, escala: c.factor, vista: c.vista };
    }
}

/// # Safety
/// Como dice `cierre.h`.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_cierre_pose(c: *const EscCierre, tiempo: f64, arkit: *const f32, sale: *mut f32) -> i32 {
    let Some(c) = (unsafe { c.as_ref() }) else { return -1 };
    if arkit.is_null() || sale.is_null() { return -1 }
    let m = Mat4::from_cols_slice(unsafe { std::slice::from_raw_parts(arkit, 16) });
    unsafe { std::slice::from_raw_parts_mut(sale, 16) }.copy_from_slice(&c.0.corregida(m, tiempo).to_cols_array());
    0
}

/// # Safety
/// Como dice `cierre.h`.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_cierre_terminar(c: *mut EscCierre, s: *mut EscScanner, progreso: EscTexturaProgreso, usuario: *mut std::ffi::c_void, informe: *mut EscCierreInforme) -> i32 {
    let (Some(c), Some(s)) = (unsafe { c.as_mut() }, unsafe { s.as_mut() }) else { return -1 };
    let bien = c.0.termina(&mut s.volume, &|x| progreso.is_none_or(|f| unsafe { f(x, usuario) } != 0));
    if bien { c.0.escala_todo(&mut s.volume); }
    unsafe { cuenta(&c.0, informe) };
    !bien as i32
}

unsafe fn ruta<'a>(r: *const std::ffi::c_char) -> Option<&'a std::path::Path> {
    if r.is_null() { return None }
    unsafe { std::ffi::CStr::from_ptr(r) }.to_str().ok().map(std::path::Path::new)
}

/// # Safety
/// Como dice `cierre.h`.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_cierre_guarda(c: *mut EscCierre, archivo: *const std::ffi::c_char) -> i32 {
    let (Some(c), Some(r)) = (unsafe { c.as_mut() }, unsafe { ruta(archivo) }) else { return -1 };
    if c.0.escribe(r).is_ok() { 0 } else { -1 }
}

/// # Safety
/// Como dice `cierre.h`.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_cierre_carga(archivo: *const std::ffi::c_char) -> *mut EscCierre {
    unsafe { ruta(archivo) }.and_then(|r| Cierre::lee(r, Ajustes::default())).map_or(std::ptr::null_mut(), |c| Box::into_raw(Box::new(EscCierre(c))))
}

#[cfg(test)]
mod pruebas {
    use super::*;
    use crate::camera::Intrinsics;
    use crate::ffi::{esc_scanner_free, esc_scanner_new, EscColorImage};
    use crate::tsdf::TsdfParams;
    use glam::{Quat, Vec3};
    use rayon::prelude::*;
    use std::ptr;

    const K: Intrinsics = Intrinsics { fx: 212.0, fy: 212.0, cx: 128.0, cy: 96.0 };

    /// Lo más cercano en una habitación de 4 × 2,6 × 5 m con tres muebles.
    fn choca(o: Vec3, d: Vec3) -> f32 {
        let caja = |lo: Vec3, hi: Vec3, dentro: bool| {
            let (a, b) = ((lo - o) / d, (hi - o) / d);
            let (e, s) = (a.min(b).max_element(), a.max(b).min_element());
            if dentro { s } else if e < s && e > 0.0 { e } else { f32::MAX }
        };
        let m = |x: f32, z: f32, a: f32, h: f32| caja(Vec3::new(x - a, 1.3 - h, z - a), Vec3::new(x + a, 1.3, z + a), false);
        caja(Vec3::new(-2.0, -1.3, -2.5), Vec3::new(2.0, 1.3, 2.5), true).min(m(1.2, 1.4, 0.4, 0.9)).min(m(-1.3, 0.2, 0.3, 0.5)).min(m(0.4, -1.9, 0.35, 1.4))
    }

    /// Manchas de 6 cm, distintas en cada sitio.
    fn dibujo(p: Vec3) -> u8 {
        let h = |c: glam::IVec3| (c.x.wrapping_mul(73_856_093) ^ c.y.wrapping_mul(19_349_663) ^ c.z.wrapping_mul(83_492_791)).wrapping_mul(1_103_515_245) as u32 >> 24;
        (40 + h((p / 0.06 + 0.01).floor().as_ivec3()) * 3 / 4) as u8
    }

    /// Dos vueltas a la habitación desde el centro con una posición que deriva hasta 21 cm y 3,4°. Superficie doble al terminar, y cuánto se aparta la última cámara (m).
    fn escanea(corrige: bool, con_foto: bool, largo: f32, deriva: f32) -> (f32, f32) {
        unsafe {
            let s = esc_scanner_new(TsdfParams { voxel_size: 0.02, truncation: 0.08, min_depth: 0.15, max_depth: 4.0, max_weight: 128.0 });
            let c = esc_cierre_new();
            // Lo de segundo plano llega siempre en el mismo fotograma: que no dependa de la carga de la máquina.
            (*c).0.a.lento = 1.0;
            let (mut inf, mut lejos) = (EscCierreInforme::default(), 0.0);
            const N: usize = 170;
            let (cw, ch) = (320usize, 240usize);
            for i in 0..N {
                let f = i as f32 / N as f32;
                let verdad = Mat4::from_rotation_translation(Quat::from_rotation_y(f * 4.0 * std::f32::consts::PI) * Quat::from_rotation_x(0.12 * (9.0 * f).sin()), Vec3::new(0.3 * (f * 12.0).sin(), 0.0, 0.3 * (f * 12.0).cos()));
                let deriva = Mat4::from_rotation_translation(Quat::from_rotation_y(0.06 * deriva * f), Vec3::new(0.2, 0.03, -0.06) * deriva * f);
                let rayo = |k: &Intrinsics, u: usize, v: usize| verdad.transform_vector3(k.unproject(u as f32 + 0.5, v as f32 + 0.5, 1.0));
                let ojo = verdad.w_axis.truncate();
                let z: Vec<f32> = (0..256 * 192).into_par_iter().map(|j| largo * choca(ojo, rayo(&K, j % 256, j / 256))).collect();
                let kc = K.scaled(1.25, 1.25);
                let y: Vec<u8> = if con_foto { (0..cw * ch).into_par_iter().map(|j| { let d = rayo(&kc, j % cw, j / cw); dibujo(ojo + d * choca(ojo, d)) }).collect() } else { vec![128; cw * ch] };
                let uv = vec![128u8; cw * ch / 2];
                let conf = vec![2u8; 256 * 192];
                let color = EscColorImage { format: con_foto as u32, width: cw as u32, height: ch as u32, plane0: y.as_ptr(), plane0_stride: cw as u32, plane1: uv.as_ptr(), plane1_stride: cw as u32 };
                let arkit = deriva * verdad;
                let d = EscDepthFrame { depth: z.as_ptr(), width: 256, height: 192, depth_stride: 1024, confidence: conf.as_ptr(), confidence_stride: 256, min_confidence: 1, intrinsics: K, cam_to_world: arkit.to_cols_array(), color };
                if !corrige {
                    assert!(esc_scanner_integrate(s, &d) >= 0);
                    continue;
                }
                let mut co = [0f32; 16];
                assert!(esc_cierre_integrate(c, s, &d, ptr::null(), 100.0 + i as f64 * 0.15, 0.0, co.as_mut_ptr(), &mut inf) >= 0);
                if i == N - 1 {
                    assert_eq!(esc_cierre_terminar(c, s, None, ptr::null_mut(), &mut inf), 0);
                    let mut p = [0f32; 16];
                    assert_eq!(esc_cierre_pose(c, 100.0 + i as f64 * 0.15, arkit.to_cols_array().as_ptr(), p.as_mut_ptr()), 0);
                    lejos = Mat4::from_cols_array(&p).w_axis.distance(verdad.w_axis);
                    let e = if con_foto { 1.0 / largo } else { 1.0 };
                    assert!((inf.escala - e).abs() < 0.012, "escala {} y no {e}", inf.escala);
                    assert_eq!((*s).volume.params.voxel_size, 0.02 * inf.escala);
                    assert!(inf.escala == 1.0 || (inf.escala - 1.0).abs() >= 0.02, "por debajo del ruido no se toca: {}", inf.escala);
                    assert!(inf.version > 0 && inf.claves > 20 && inf.megas > 1.0, "{} {} {}", inf.version, inf.claves, inf.megas);
                }
            }
            let m = crate::surface_nets::extract_mesh(&(*s).volume, 1.0);
            esc_cierre_free(c);
            esc_scanner_free(s);
            (crate::capas::mide(&m).dobles, lejos)
        }
    }

    #[test]
    fn dos_vueltas_con_deriva_no_dejan_dos_capas() {
        let sin = escanea(false, false, 1.0, 1.0).0;
        let ((forma, a), (fotos, b)) = rayon::join(|| escanea(true, false, 1.0, 1.0), || escanea(true, true, 1.0, 1.0));
        println!("sin corregir {sin}, forma {forma} ({a} m), fotos {fotos} ({b} m)");
        assert!(sin > 0.15, "la prueba no tiene deriva: {sin}");
        assert!(forma < 0.05 && a < 0.15, "forma: {forma}, {a} m");
        assert!(fotos < 0.05 && b < 0.08, "fotos: {fotos}, {b} m");
    }

    #[test]
    fn un_lidar_que_mide_de_mas_se_corrige() {
        let (dobles, lejos) = escanea(true, true, 1.035, 0.15);
        assert!(dobles < 0.05 && lejos < 0.06, "{dobles}, {lejos} m");
    }

    #[test]
    fn datos_malos() {
        unsafe {
            let c = esc_cierre_new();
            assert_eq!(esc_cierre_integrate(c, ptr::null_mut(), ptr::null(), ptr::null(), 0.0, 0.0, ptr::null_mut(), ptr::null_mut()), -1);
            assert_eq!(esc_cierre_terminar(c, ptr::null_mut(), None, ptr::null_mut(), ptr::null_mut()), -1);
            esc_cierre_reset(c);
            esc_cierre_free(c);
            esc_cierre_free(ptr::null_mut());
        }
    }
}
