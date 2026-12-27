//! Para Swift: colocar las fotos de una carpeta y dejarla lista para `densa`. Cabecera: include/colocar.h.

use super::{afina::Gris, coloca, empareja, haces::Lente, repasa, sift, vistas::Pose};
use crate::textura_ffi::EscTexturaProgreso;
use glam::{DMat3, DMat4, DQuat, DVec3};
use rayon::prelude::*;
use std::{ffi::{CStr, c_char, c_void}, path::Path};

#[repr(C)]
#[derive(Clone, Copy, Default, Debug)]
pub struct EscColocaInforme { pub fotos: u32, pub puestas: u32, pub puntos: u32, /// Píxeles, mediana.
    pub error: f32, /// Píxeles.
    pub focal: f32, /// 1 si ha hecho falta suponer la focal.
    pub focal_supuesta: u32, /// 1 si se han usado las poses iniciales.
    pub con_iniciales: u32 }

/// Focal en píxeles de un JPEG, por su equivalente en 35 mm (EXIF 0xA405), para una foto de `lado` píxeles de lado mayor.
pub fn focal_exif(b: &[u8], lado: f64) -> Option<f64> {
    let mut i = 2;
    while i + 4 <= b.len() && b[i] == 0xFF {
        let (m, n) = (b[i + 1], u16::from_be_bytes([b[i + 2], b[i + 3]]) as usize); if m == 0xDA { return None; }
        let s = b.get(i + 4..i + 2 + n)?; i += 2 + n;
        if m != 0xE1 || !s.starts_with(b"Exif\0\0") { continue; }
        let t = &s[6..]; let men = t.starts_with(b"II");
        let u16_ = |o: usize| t.get(o..o + 2).map(|v| if men { u16::from_le_bytes([v[0], v[1]]) } else { u16::from_be_bytes([v[0], v[1]]) });
        let u32_ = |o: usize| t.get(o..o + 4).map(|v| if men { u32::from_le_bytes([v[0], v[1], v[2], v[3]]) } else { u32::from_be_bytes([v[0], v[1], v[2], v[3]]) } as usize);
        let busca = |d: usize, e: u16| (0..u16_(d)? as usize).map(|k| d + 2 + 12 * k).find(|&o| u16_(o) == Some(e));
        let sub = u32_(busca(u32_(4)?, 0x8769)? + 8)?; let mm = u16_(busca(sub, 0xA405)? + 8)? as f64;
        // El equivalente en 35 mm va por la diagonal (43,27 mm); en una foto 4:3, el lado mayor es 0,8 de la diagonal.
        return (mm > 5.0).then_some(mm / (0.8 * 43.267) * lado);
    }
    None
}

/// Coloca las fotos de `d/images` y escribe `d/sparse/0`. El tamaño es arbitrario: la mitad de las cámaras queda a menos de 1 del centro de lo que miran.
pub fn coloca_carpeta(d: &Path, focal: f64, iniciales: Option<&[Pose]>, sigue: &(dyn Fn(f32) -> bool + Sync)) -> Result<Option<EscColocaInforme>, String> {
    let mut fs: Vec<_> = std::fs::read_dir(d.join("images")).map_err(|e| format!("images: {e}"))?.flatten().map(|e| e.path()).filter(|p| p.extension().is_some_and(|e| e.eq_ignore_ascii_case("jpg") || e.eq_ignore_ascii_case("jpeg"))).collect(); fs.sort();
    if fs.len() < 3 { return Err("hacen falta al menos 3 fotos".into()); }
    if iniciales.is_some_and(|p| p.len() != fs.len()) { return Err("las poses iniciales no son tantas como las fotos".into()); }
    let hechas = std::sync::atomic::AtomicUsize::new(0); let para = std::sync::atomic::AtomicBool::new(false); use std::sync::atomic::Ordering::Relaxed;
    let leidas: Vec<Option<(sift::Puntos, usize, usize, Option<f64>, Gris)>> = fs.par_iter().with_max_len(1).map(|f| {
        if para.load(Relaxed) { return None; }
        let b = std::fs::read(f).ok()?; let mut j = zune_jpeg::JpegDecoder::new(zune_jpeg::zune_core::bytestream::ZCursor::new(&b)); let v = j.decode().ok()?; let (w, h) = j.dimensions()?; let n = v.len() / (w * h);
        // Con 1.600 de lado sobra para buscar los puntos; para afinarlos se guarda la foto a 2.100 como mucho. Las más grandes se reducen por medias.
        let reduce = |tope: f64| { let p = (w.max(h) as f64 / tope).ceil().max(1.0) as usize; let (gw, gh) = (w / p, h / p); let mut g = vec![0u8; gw * gh];
            for y in 0..gh { for x in 0..gw { let mut s = 0u32; for b in 0..p { for a in 0..p { let q = &v[((y * p + b) * w + x * p + a) * n..]; s += if n >= 3 { q[0] as u32 * 299 + q[1] as u32 * 587 + q[2] as u32 * 114 } else { q[0] as u32 * 1000 }; } } g[y * gw + x] = (s / (1000 * (p * p) as u32)) as u8; } }
            Gris { w: gw, h: gh, paso: p as f64, v: g } };
        let (g, fina) = (reduce(1600.0), reduce(2100.0)); drop(v); let mut s = sift::puntos(&g.v, g.w, g.h, 5000); let p = g.paso as f32; s.p.iter_mut().for_each(|q| { q.x *= p; q.y *= p; q.escala *= p; });
        if !sigue(0.3 * (hechas.fetch_add(1, Relaxed) + 1) as f32 / fs.len() as f32) { para.store(true, Relaxed); }
        Some((s, w, h, focal_exif(&b, w.max(h) as f64), fina))
    }).collect();
    if para.load(Relaxed) { return Ok(None); }
    // Todas con la misma cámara: el tamaño que más se repite. Las demás se quedan sin colocar.
    let mut veces = std::collections::BTreeMap::new(); for l in leidas.iter().flatten() { *veces.entry((l.1, l.2)).or_insert(0) += 1; }
    let (w, h) = *veces.iter().max_by_key(|t| t.1).ok_or("no se ha podido leer ninguna foto")?.0; let mut fe: Vec<f64> = leidas.iter().flatten().filter(|l| (l.1, l.2) == (w, h)).filter_map(|l| l.3).collect(); fe.sort_by(f64::total_cmp);
    let supuesta = focal <= 0.0 && fe.is_empty(); let f = if focal > 0.0 { focal } else if supuesta { 0.75 * w.max(h) as f64 } else { fe[fe.len() / 2] }; // 26 mm, la principal de casi todos los móviles
    let (puntos, grises): (Vec<sift::Puntos>, Vec<Gris>) = leidas.into_iter().map(|l| l.filter(|l| (l.1, l.2) == (w, h)).map_or((Default::default(), Gris { w: 0, h: 0, paso: 1.0, v: Vec::new() }), |l| (l.0, l.4))).unzip(); let n = puntos.len(); let l = Lente { f, k: 0.0, cx: w as f64 / 2.0, cy: h as f64 / 2.0 };
    let todas = super::candidatas(&puntos, 4); let Some(pares) = empareja(&l, &puntos, &todas, &|p| sigue(0.3 + 0.5 * p)) else { return Ok(None) };
    // Primero, solo con las fotos: si entran casi todas, es lo más exacto. Si no, desde las poses de la red.
    let sin = coloca(&puntos, &pares, l, None, false, &|p| sigue(0.8 + 0.15 * p)); if !sigue(0.95) { return Ok(None); }
    let con = match iniciales { Some(i) if sin.as_ref().is_none_or(|r| (r.puestas() as f64) < 0.9 * n as f64) => coloca(&puntos, &pares, l, Some(i), false, sigue), _ => None };
    let usa_con = con.as_ref().is_some_and(|c| sin.as_ref().is_none_or(|s| c.puestas() > s.puestas())); let mut r = if usa_con { con } else { sin }.ok_or("las fotos no tienen bastante en común")?;
    if r.puestas() < 3 { return Err("las fotos no tienen bastante en común".into()); }
    // Las poses que vienen de una red con pocos puntos se dejan como están: afinar sin su ancla las soltaría.
    if !usa_con { repasa(&mut r, &grises, l.f, false, 2); if !sigue(0.99) { return Ok(None); } if r.puestas() < 3 { return Err("las fotos no tienen bastante en común".into()); } }
    // Marco cómodo: el centro de lo que se ve en el origen, y «arriba» la media del arriba de las fotos.
    let mut xs: [Vec<f64>; 3] = Default::default(); for p in &r.pistas { if let Some(x) = p.x { for i in 0..3 { xs[i].push(x[i]); } } } let c = DVec3::from_array(xs.map(|mut v| { let m = v.len() / 2; *v.select_nth_unstable_by(m, f64::total_cmp).1 }));
    let mut ds: Vec<f64> = r.poses.iter().flatten().map(|p| p.centro().distance(c)).collect(); ds.sort_by(f64::total_cmp); let s = 1.0 / ds[ds.len() / 2].max(1e-12);
    let arriba = r.poses.iter().flatten().map(|p| p.r.transpose() * -DVec3::Y).sum::<DVec3>().try_normalize().unwrap_or(DVec3::Y); let g = DMat3::from_quat(DQuat::from_rotation_arc(arriba, DVec3::Y));
    let sp = d.join("sparse/0"); std::fs::create_dir_all(&sp).map_err(|e| e.to_string())?; let esc = |n: &str, t: String| { let q = sp.join(format!("{n}.tmp")); std::fs::write(&q, t).and_then(|_| std::fs::rename(&q, sp.join(n))).map_err(|e| format!("{n}: {e}")) };
    let mut t = String::from("# Colocadas solo con las fotos: el tamaño no es real\n");
    for (i, (f, p)) in fs.iter().zip(&r.poses).enumerate() { let Some(p) = p else { continue }; let q = DQuat::from_mat3(&(p.r * g.transpose())).normalize(); let v = (p.r * c + p.t) * s; t += &format!("{} {} {} {} {} {} {} {} 1 {}\n\n", i + 1, q.w, q.x, q.y, q.z, v.x, v.y, v.z, f.file_name().unwrap().to_string_lossy()); }
    esc("cameras.txt", format!("1 PINHOLE {w} {h} {0} {0} {1} {2}\n", r.lente.f, r.lente.cx, r.lente.cy))?;
    let mut q = String::new(); for (i, p) in r.pistas.iter().enumerate() { let x = g * (p.x.unwrap() - c) * s; q += &format!("{} {} {} {} 128 128 128 1\n", i + 1, x.x, x.y, x.z); }
    // Qué fotos ven cada punto. Solo para pruebas: apartar fotos sin que sus puntos se cuelen en la semilla.
    if std::env::var_os("ESC_PISTAS").is_some() { esc("pistas.txt", r.pistas.iter().map(|p| p.obs.iter().map(|o| o.0.to_string()).collect::<Vec<_>>().join(" ") + "\n").collect())?; }
    esc("points3D.txt", q)?; esc("images.txt", t)?;
    Ok(Some(EscColocaInforme { fotos: n as u32, puestas: r.puestas() as u32, puntos: r.pistas.len() as u32, error: r.error as f32, focal: r.lente.f as f32, focal_supuesta: supuesta as u32, con_iniciales: usa_con as u32 }))
}

/// # Safety
/// Cadenas terminadas en 0; `iniciales`, NULL o 16 números por foto; `error`, NULL o `cabe` bytes.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_coloca_fotos(dataset: *const c_char, focal: f32, iniciales: *const f32, cuantas: u32, progreso: EscTexturaProgreso, usuario: *mut c_void, informe: *mut EscColocaInforme, error: *mut c_char, cabe: usize) -> i32 {
    let falla = |t: &str| { if !error.is_null() && cabe > 0 { let mut n = t.len().min(cabe - 1); while !t.is_char_boundary(n) { n -= 1; } unsafe { std::ptr::copy_nonoverlapping(t.as_ptr(), error.cast(), n); *error.add(n) = 0 } } -1 };
    if dataset.is_null() { return falla("faltan datos"); }
    let Ok(d) = unsafe { CStr::from_ptr(dataset) }.to_str() else { return falla("ruta no válida") };
    let ini: Option<Vec<Pose>> = (!iniciales.is_null() && cuantas > 0).then(|| unsafe { std::slice::from_raw_parts(iniciales, 16 * cuantas as usize) }.chunks(16).map(|m| { let m = DMat4::from_cols_array(&std::array::from_fn(|i| m[i] as f64)).inverse(); Pose { r: DMat3::from_mat4(m), t: m.w_axis.truncate() } }).collect());
    if ini.as_ref().is_some_and(|v| v.iter().any(|p| !p.t.is_finite() || !p.r.is_finite())) { return falla("poses iniciales no válidas"); }
    // Los hilos solo apuntan por dónde van; el aviso sale siempre de aquí, el hilo que llama.
    let (paso, para) = (std::sync::atomic::AtomicU32::new(0), std::sync::atomic::AtomicBool::new(false)); use std::sync::atomic::Ordering::Relaxed;
    let sigue = |p: f32| { paso.fetch_max((p.clamp(0.0, 1.0) * 1e6) as u32, Relaxed); !para.load(Relaxed) };
    let r = std::thread::scope(|s| {
        let h = s.spawn(|| coloca_carpeta(Path::new(d), focal as f64, ini.as_deref(), &sigue));
        while !h.is_finished() { if let Some(f) = progreso { if unsafe { f(paso.load(Relaxed) as f32 / 1e6, usuario) } == 0 { para.store(true, Relaxed); } } std::thread::sleep(std::time::Duration::from_millis(50)); }
        h.join()
    });
    match r { Err(_) => falla("fallo interno al colocar las fotos"), Ok(Err(e)) => falla(&e), Ok(Ok(None)) => 1, Ok(Ok(Some(i))) => { if !informe.is_null() { unsafe { *informe = i } } 0 } }
}

#[cfg(test)]
mod pruebas {
    use super::*;
    use glam::DVec2;

    #[test]
    fn lee_la_focal_del_exif() {
        // TIFF mínimo: IFD0 con el puntero a EXIF, y EXIF con 26 mm.
        let mut t = b"II*\0\x08\0\0\0".to_vec(); t.extend([1, 0]); t.extend([0x69, 0x87, 4, 0, 1, 0, 0, 0, 26, 0, 0, 0]); t.extend([0, 0, 0, 0]); t.extend([1, 0]); t.extend([0x05, 0xA4, 3, 0, 1, 0, 0, 0, 26, 0, 0, 0]); t.extend([0, 0, 0, 0]);
        let mut b = vec![0xFF, 0xD8, 0xFF, 0xE1]; b.extend(((t.len() + 8) as u16).to_be_bytes()); b.extend(b"Exif\0\0"); b.extend(&t); b.extend([0xFF, 0xDA, 0, 2]);
        let f = focal_exif(&b, 4032.0).unwrap(); assert!((f - 3028.7).abs() < 2.0, "{f}"); assert!(focal_exif(&b[..20], 4032.0).is_none()); assert!(focal_exif(&[0xFF, 0xD8], 1.0).is_none());
    }

    /// Una mesa con dibujo y dos cajas, fotografiadas alrededor: se colocan todas, y las distancias entre cámaras guardan la proporción.
    #[test]
    fn coloca_una_escena_pintada() {
        let d = std::env::temp_dir().join(format!("escaner_colocar_{}", std::process::id())); let _ = std::fs::remove_dir_all(&d); std::fs::create_dir_all(d.join("images")).unwrap();
        let ruido = |x: f64, y: f64, s: u64| { let h = |i: i64, j: i64| { let mut v = (i as u64).wrapping_mul(0x9E3779B97F4A7C15) ^ (j as u64).wrapping_mul(0xC2B2AE3D27D4EB4F) ^ s.wrapping_mul(0x165667B19E3779F9); v ^= v >> 31; v = v.wrapping_mul(0xBF58476D1CE4E5B9); v ^= v >> 29; (v % 1000) as f64 / 1000.0 }; let (i, j) = (x.floor(), y.floor()); let (a, b) = (x - i, y - j); let (i, j) = (i as i64, j as i64); (h(i, j) * (1.0 - a) + h(i + 1, j) * a) * (1.0 - b) + (h(i, j + 1) * (1.0 - a) + h(i + 1, j + 1) * a) * b };
        let pinta = |o: DVec3, v: DVec3| -> f64 {
            let mut m = (f64::INFINITY, 0.0); let mut plano = |n: DVec3, c: f64, dentro: &dyn Fn(DVec3) -> Option<(f64, f64)>, s: u64| { let q = v.dot(n); if q.abs() > 1e-9 { let t = (c - o.dot(n)) / q; if t > 1e-6 && t < m.0 { let p = o + v * t; if let Some((a, b)) = dentro(p) { m = (t, 0.5 * ruido(a * 25.0, b * 25.0, s) + 0.5 * ruido(a * 80.0, b * 80.0, s + 9)); } } } };
            plano(DVec3::Y, 0.0, &|p| Some((p.x, p.z)), 1);
            for (k, (c, h)) in [(DVec3::new(-0.15, 0.1, 0.0), DVec3::new(0.08, 0.1, 0.12)), (DVec3::new(0.18, 0.06, 0.08), DVec3::new(0.1, 0.06, 0.07))].into_iter().enumerate() {
                for e in 0..3 { for g in [-1.0, 1.0] { let mut n = DVec3::ZERO; n[e] = 1.0; let (a, b) = ((e + 1) % 3, (e + 2) % 3); plano(n, c[e] + g * h[e], &|p| ((p[a] - c[a]).abs() <= h[a] && (p[b] - c[b]).abs() <= h[b]).then_some((p[a], p[b])), 10 * k as u64 + 2 * e as u64 + (g > 0.0) as u64 + 3); } }
            }
            m.1
        };
        let (w, h, f) = (480usize, 360usize, 400.0); let mut centros = Vec::new();
        for i in 0..10 {
            let a = 0.17 * i as f64; let o = DVec3::new(0.9 * a.sin(), 0.55 + 0.02 * i as f64, 0.9 * a.cos()); centros.push(o); let z = (DVec3::new(0.0, 0.05, 0.0) - o).normalize(); let x = z.cross(DVec3::Y).normalize(); let y = z.cross(x);
            let g: Vec<u8> = (0..w * h).into_par_iter().map(|k| { let mut s = 0.0; for (a, b) in [(0.25, 0.25), (0.75, 0.25), (0.25, 0.75), (0.75, 0.75)] { let q = DVec2::new(((k % w) as f64 + a - w as f64 / 2.0) / f, ((k / w) as f64 + b - h as f64 / 2.0) / f); s += pinta(o, x * q.x + y * q.y + z); } (s / 4.0 * 255.0) as u8 }).collect();
            jpeg_encoder::Encoder::new_file(d.join(format!("images/{i:05}.jpg")), 95).unwrap().encode(&g, w as u16, h as u16, jpeg_encoder::ColorType::Luma).unwrap();
        }
        let r = coloca_carpeta(&d, 412.0, None, &|_| true).unwrap().unwrap(); assert_eq!(r.puestas, 10, "{r:?}"); assert!((r.focal - 400.0).abs() < 8.0, "{r:?}");
        let ph = crate::colmap::read_photos(&d).unwrap(); let c: Vec<DVec3> = ph.iter().map(|p| p.cam_to_world.w_axis.truncate().as_dvec3()).collect(); let razon = |i: usize, j: usize| c[i].distance(c[j]) / centros[i].distance(centros[j]); let s = razon(0, 9);
        for i in 0..10 { for j in 0..i { assert!((razon(i, j) / s - 1.0).abs() < 0.03, "{i} {j}: {}", razon(i, j) / s); } }
        assert!(coloca_carpeta(&d, 412.0, None, &|_| false).unwrap().is_none()); std::fs::remove_dir_all(&d).unwrap();
    }
}
