use super::*;
use grabacion::{Grabadora, Lectora, Registro};

const K: Intrinsics = Intrinsics { fx: 260.0, fy: 260.0, cx: 160.0, cy: 120.0 };
const KU: Intrinsics = Intrinsics { fx: 130.0, fy: 130.0, cx: 160.0, cy: 120.0 };
const KZ: Intrinsics = Intrinsics { fx: 130.0, fy: 130.0, cx: 80.0, cy: 60.0 };

/// Dibujo liso y sin repeticiones: suma de ondas de varias direcciones.
fn dibujo(a: f32, b: f32, s: f32) -> f32 {
    let o = |f: f32, g: f32, h: f32| (a * f + b * g + h * s).sin();
    128.0 + 28.0 * (o(9.1, 4.3, 1.0) + o(-7.7, 13.9, 2.0) + o(23.3, 17.1, 3.0) + o(31.7, -29.3, 5.0))
}

/// Interior de una caja de `m` a `n`: distancia y punto donde pega el rayo, y su cara.
fn sala(ojo: Vec3, d: Vec3, m: Vec3, n: Vec3) -> (f32, Vec3, usize) {
    let t = Vec3::select(d.cmpgt(Vec3::ZERO), (n - ojo) / d, (m - ojo) / d);
    let k = t.min_position();
    (t[k], ojo + d * t[k], k * 2 + (d[k] > 0.0) as usize)
}

/// Hace la captura entera de una cámara que sigue `pose(t)` por la caja y devuelve la odometría. `liso`: paredes sin dibujo.
fn captura(pose: &dyn Fn(f32) -> (Quat, Vec3), dura: f32, (m, n): (Vec3, Vec3), ultra: bool, liso: bool) -> Odometria {
    let mut lleva = Mat4::from_translation(Vec3::X * 0.012);
    lleva.w_axis.y = 0.001;
    let mut o = Odometria::nueva(ultra.then_some(lleva), Ajustes { espera: true, ..Default::default() });
    let foto = |t: f32, k: Intrinsics, l: Mat4| {
        let (r, p) = pose(t);
        let c = Mat4::from_rotation_translation(r, p) * l.inverse();
        let gris = (0..320 * 240).into_par_iter().map(|i| {
            let d = c.transform_vector3(k.unproject((i % 320) as f32 + 0.5, (i / 320) as f32 + 0.5, 1.0));
            let (_, q, cara) = sala(c.w_axis.truncate(), d, m, n);
            let (a, b) = match cara / 2 { 0 => (q.y, q.z), 1 => (q.x, q.z), _ => (q.x, q.y) };
            if liso { 128 } else { dibujo(a, b, cara as f32 * 1.7).clamp(0.0, 255.0) as u8 }
        }).collect();
        Foto { t: t as f64 + 1.0, w: 320, h: 240, k, gris }
    };
    let de_camara = |v: Vec3| Vec3::new(-v.y, -v.x, -v.z); // la inversa de `a_camara` es ella misma
    let (mut ti, h) = (0.0f32, 0.01f32);
    for i in 0..(dura * 15.0) as usize {
        let t = i as f32 / 15.0;
        while ti <= t + 0.02 {
            let (a, b, c) = (pose(ti - h), pose(ti), pose(ti + h));
            let q = a.0.inverse() * c.0;
            let giro = (if q.w < 0.0 { -q } else { q }).to_scaled_axis() / (2.0 * h);
            let ac = (a.1 + c.1 - 2.0 * b.1) / (h * h) / G;
            // Un giroscopio con algo de error fijo.
            o.imu(Muestra { t: ti as f64 + 1.0, giro: de_camara(giro + Vec3::new(0.0005, -0.001, 0.0005)), gravedad: de_camara(b.0.inverse() * Vec3::NEG_Y), aceleracion: de_camara(b.0.inverse() * -ac) });
            ti += h;
        }
        let (r, p) = pose(t);
        let z = (0..160 * 120).map(|i| {
            let d = KZ.unproject((i % 160) as f32 + 0.5, (i / 160) as f32 + 0.5, 1.0);
            let z = sala(p, r * d, m, n).0;
            // Ruido de 5 mm; más allá de 5 m el LiDAR no llega.
            if z > 5.0 { 0.0 } else { z + 0.005 * ((i * 7919 + i / 3 * 104_729) as f32 * 0.618 + t * 31.0).sin() }
        }).collect();
        o.fotograma(&Fotograma { t: t as f64 + 1.0, w: 160, h: 120, k: KZ, z, confianza: None, principal: Some(foto(t, K, Mat4::IDENTITY)), ultra: ultra.then(|| foto(t + 0.008, KU, lleva)) });
    }
    o
}

/// Error de la última pose respecto a la primera: (m, grados).
fn error(o: &Odometria, pose: &dyn Fn(f32) -> (Quat, Vec3)) -> (f32, f32) {
    let m = |t: f32| Mat4::from_rotation_translation(pose(t).0, pose(t).1);
    let (a, b) = (o.poses[0], *o.poses.last().unwrap());
    let real = m((a.t - 1.0) as f32).inverse() * m((b.t - 1.0) as f32);
    let e = real.inverse() * (a.m.inverse() * b.m);
    let g = Quat::from_mat4(&e);
    (e.w_axis.truncate().length(), 2.0 * g.w.abs().min(1.0).acos().to_degrees())
}

/// Cámara de pie que mira en horizontal hacia `a` (0 = −Z).
fn mira(a: f32) -> Quat {
    Quat::from_rotation_y(a) * Quat::from_rotation_x(std::f32::consts::PI)
}

#[test]
fn una_vuelta_en_el_sitio_se_cierra() {
    // 400° en 14 s, con el cuerpo describiendo un círculo de 15 cm, en una sala de 4×5 m.
    let pose = |t: f32| {
        let a = 0.5 * t;
        (mira(a), Vec3::new(0.15 * a.sin(), 0.02 * (2.0 * a).sin(), 0.15 * a.cos()))
    };
    let mut o = captura(&pose, 14.0, (Vec3::new(-2.0, -1.4, -2.7), Vec3::new(2.0, 1.2, 2.3)), true, false);
    assert!(o.poses.iter().all(|p| p.estado == Estado::Bien), "se pierde");
    let (m, g) = error(&o, &pose);
    assert!(m < 0.02 && g < 0.4, "en directo: {m} m, {g}°");
    o.termina();
    let (m, g) = error(&o, &pose);
    assert!(m < 0.01 && g < 0.2, "al terminar: {m} m, {g}°");
    assert!(o.version > 0);
    // La malla de la captura: las paredes, en su sitio y una sola vez.
    let (malla, casa) = o.funde_todo(0.02, false, &|_| true).unwrap();
    assert!(casa < 0.01, "casa a {casa}");
    let c = crate::capas::mide(&malla);
    assert!(c.dobles < 0.005 && c.area > 25.0, "{c:?}");
    let a_sala = Mat4::from_rotation_translation(pose(0.0).0, pose(0.0).1) * o.poses[0].m.inverse();
    let (lo, hi) = (Vec3::new(-2.0, -1.4, -2.7), Vec3::new(2.0, 1.2, 2.3));
    let lejos = malla.positions.iter().filter(|p| {
        let p = a_sala.transform_point3(Vec3::from(**p));
        (p - lo).abs().min((p - hi).abs()).min_element() > 0.03
    }).count();
    assert!((lejos as f32) < 0.01 * malla.positions.len() as f32, "{lejos} de {} fuera de las paredes", malla.positions.len());
    assert!(!o.vista().indices.is_empty());
}

#[test]
fn en_un_pasillo_no_resbala() {
    // Un pasillo de 1,6 m de ancho y 14 de largo: el LiDAR solo ve paredes paralelas. 8 m andando.
    let pose = |t: f32| (mira(0.1 * (t * 1.3).sin()), Vec3::new(0.03 * (t * 6.0).sin(), 0.02 * (t * 12.0).cos(), 6.0 - 0.8 * (t - 1.0).max(0.0)));
    let caja = (Vec3::new(-0.8, -1.4, -7.0), Vec3::new(0.8, 1.1, 7.0));
    let o = captura(&pose, 11.0, caja, true, false);
    let (m, g) = error(&o, &pose);
    assert!(m < 0.08 && g < 0.5, "{m} m, {g}°");
}

#[test]
fn a_ciegas_no_dice_que_va_bien() {
    // Ese pasillo, liso del todo: nada dice cuánto se avanza.
    let pose = |t: f32| (mira(0.0), Vec3::new(0.0, 0.0, 6.0 - 0.8 * (t - 1.0).max(0.0)));
    let o = captura(&pose, 4.0, (Vec3::new(-0.8, -1.4, -7.0), Vec3::new(0.8, 1.1, 7.0)), true, true);
    assert!(o.poses[10..].iter().all(|p| p.estado != Estado::Bien));
}

#[test]
fn la_lente_va_y_vuelve() {
    let l = Lente { f: 0.045, k1: 0.05, k2: -0.042 };
    for (u, v) in [(10.0, 10.0), (160.0, 120.0), (290.0, 60.0), (30.0, 200.0), (5.0, 235.0)] {
        // En las esquinas de una ultra gran angular el polinomio se acaba: ahí, nada antes que un sitio falso.
        match l.ve(&KU, l.rayo(&KU, u, v) * 2.5) {
            Some((a, b)) => assert!((a - u).hypot(b - v) < 0.05, "{u} {v} → {a} {b}"),
            None => assert!((u - 160.0).hypot(v - 120.0) > 170.0, "{u} {v}"),
        }
    }
}

#[test]
fn la_grabacion_se_repite_igual() {
    let f = std::env::temp_dir().join(format!("odo_{}.odo", std::process::id()));
    let ext = Mat4::from_translation(Vec3::X * 0.01);
    let m = Muestra { t: 5.0, giro: Vec3::X, gravedad: Vec3::Y, aceleracion: Vec3::Z };
    let foto = Foto { t: 5.02, w: 32, h: 24, k: K, gris: (0..32 * 24).map(|i| (100 + i % 32 * 2) as u8).collect() };
    let fr = Fotograma { t: 5.01, w: 4, h: 3, k: KZ, z: (0..12).map(|i| i as f32 * 0.25).collect(), confianza: None, principal: Some(foto), ultra: None };
    let mut g = Grabadora::nueva(&f, Some(ext)).unwrap();
    g.imu(&m).unwrap();
    g.fotograma(&fr).unwrap();
    g.cierra().unwrap();
    let (mut l, e) = Lectora::nueva(std::fs::File::open(&f).unwrap()).unwrap();
    assert_eq!(e, Some(ext));
    assert!(matches!(l.sigue().unwrap(), Some(Registro::Imu(x)) if x == m));
    let Some(Registro::Fotograma(x)) = l.sigue().unwrap() else { panic!() };
    assert!(x.z.iter().zip(&fr.z).all(|(a, b)| (a - b).abs() < 1e-4) && x.t == fr.t && x.ultra.is_none());
    let p = x.principal.unwrap();
    assert!(p.t == 5.02 && p.gris.iter().zip(&fr.principal.unwrap().gris).all(|(a, b)| a.abs_diff(*b) < 6));
    assert!(l.sigue().unwrap().is_none());
    std::fs::remove_file(f).unwrap();
}

/// Un escaneo de ARKit de esa sala, escrito como lo guarda la app: 20 fotos girando, con la deriva y el error de escala del LiDAR que se pidan.
fn guarda_escaneo(dir: &std::path::Path, deriva: f32, escala: f32, tam: f32) {
    let (m, n) = (Vec3::new(-1.5, -1.3, -1.8), Vec3::new(1.5, 1.1, 1.6));
    for d in ["images", "sparse/0", "lidar"] { std::fs::create_dir_all(dir.join(d)).unwrap() }
    let k = Intrinsics { fx: 520.0, fy: 520.0, cx: 320.0, cy: 240.0 };
    let (mut c, mut t) = (String::new(), String::new());
    for i in 0..20 {
        let a = i as f32 * 0.38;
        let (r, p) = (mira(a), Vec3::new(0.7 * a.sin(), 0.05 * (i % 3) as f32, 0.7 * a.cos()));
        let gris: Vec<u8> = (0..640 * 480).into_par_iter().map(|i| {
            let (_, q, cara) = sala(p, r * k.unproject((i % 640) as f32 + 0.5, (i / 640) as f32 + 0.5, 1.0), m, n);
            let (a, b) = match cara / 2 { 0 => (q.y, q.z), 1 => (q.x, q.z), _ => (q.x, q.y) };
            dibujo(a, b, cara as f32 * 1.7).clamp(0.0, 255.0) as u8
        }).collect();
        jpeg_encoder::Encoder::new_file(dir.join(format!("images/{i:05}.jpg")), 95).unwrap().encode(&gris, 640, 480, jpeg_encoder::ColorType::Luma).unwrap();
        let kz = k.scaled(0.4, 0.4);
        let mut b: Vec<u8> = (0..256 * 192).flat_map(|i| (sala(p, r * kz.unproject((i % 256) as f32 + 0.5, (i / 256) as f32 + 0.5, 1.0), m, n).0 * escala * tam).to_le_bytes()).collect();
        b.extend(vec![2u8; 256 * 192]);
        std::fs::write(dir.join(format!("lidar/{i:05}.jpg.lidar")), b).unwrap();
        // ARKit se va yendo poco a poco.
        let f = i as f32 / 19.0;
        let w = Mat4::from_rotation_translation(Quat::from_rotation_y(0.4 * deriva * f) * r, (p + Vec3::new(1.0, 0.0, -0.6) * deriva * f) * tam).inverse();
        let (q, v) = (Quat::from_mat4(&w), w.w_axis);
        c += &format!("{} PINHOLE 640 480 520 520 320 240\n", i + 1);
        t += &format!("{} {} {} {} {} {} {} {} {} {i:05}.jpg\n\n", i + 1, q.w, q.x, q.y, q.z, v.x, v.y, v.z, i + 1);
    }
    std::fs::write(dir.join("sparse/0/cameras.txt"), c).unwrap();
    std::fs::write(dir.join("sparse/0/images.txt"), t).unwrap();
}

#[test]
fn un_escaneo_con_deriva_y_lidar_largo_se_corrige() {
    let dir = std::env::temp_dir().join(format!("esc_escaneo_{}", std::process::id()));
    let ruta = std::ffi::CString::new(dir.to_str().unwrap()).unwrap();
    let corre = |objeto: u8| unsafe {
        let (mut m, mut i) = (std::ptr::null_mut(), escaneo::EscRehaceInforme::default());
        let r = escaneo::esc_rehace(ruta.as_ptr(), 0.01, objeto, None, std::ptr::null_mut(), &mut m, &mut i, std::ptr::null_mut(), 0);
        let hay = !m.is_null();
        // Con color de las fotos: gris con dibujo, no el gris liso de relleno.
        let pintada = hay && { let m = crate::planos::leer(m).unwrap(); m.colors.iter().filter(|c| **c != [180; 3]).count() * 10 > 9 * m.colors.len() && m.colors.iter().any(|c| c[0] < 90) };
        crate::ffi::esc_mesh_free(m);
        assert!(!hay || pintada, "sin color");
        (r, i, hay)
    };
    let lista = || std::fs::read_to_string(dir.join("dataset/sparse/0/images.txt")).unwrap();
    guarda_escaneo(&dir.join("dataset"), 0.08, 1.03, 1.0);
    let arkit = lista();
    let (r, i, hay) = corre(0);
    assert!(r == 0 && hay, "devuelve {r}: casa {} → {}, dobles {} → {}", i.casa_antes, i.casa_despues, i.dobles_antes, i.dobles_despues);
    assert!((i.escala - 1.0 / 1.03).abs() < 0.012, "escala {}", i.escala);
    assert!(i.casa_despues < 0.006 && i.casa_despues < 0.3 * i.casa_antes, "casa {} → {}", i.casa_antes, i.casa_despues);
    // Las fotos quedan con las poses nuevas, y las de ARKit, guardadas.
    assert!(lista() != arkit && std::fs::read_to_string(dir.join("dataset").join(escaneo::DE_ARKIT)).unwrap() == arkit);
    let v = crate::tsdf::TsdfVolume::load(&dir.join(escaneo::VOLUMEN)).unwrap();
    assert!(v.params.voxel_size == 0.01 && v.blocks.len() > 100);
    std::fs::remove_dir_all(&dir).unwrap();
    // Con puntos comunes a todas las fotos, sin pasar por C. Las distancias entre cámaras, a menos de 6 mm de las de verdad (la deriva puesta pasa de 80).
    guarda_escaneo(&dir.join("dataset"), 0.08, 1.03, 1.0);
    let mut e = escaneo::Escaneo::lee(&dir, escaneo::Escaneo::ajustes(), true).unwrap();
    let dicho = e.corrige();
    assert!(dicho.contains("pistas"), "{dicho}");
    let c: Vec<Vec3> = e.poses().iter().map(|m| m.w_axis.truncate()).collect();
    let v: Vec<Vec3> = (0..20).map(|i| (i as f32 * 0.38, i)).map(|(a, i)| Vec3::new(0.7 * a.sin(), 0.05 * (i % 3) as f32, 0.7 * a.cos())).collect();
    // El tamaño lo pone ARKit, que aquí también se desvía: se compara sin él.
    let suma = |p: &[Vec3]| (0..20).flat_map(|i| (0..i).map(move |j| (i, j))).map(|(i, j)| p[i].distance(p[j])).sum::<f32>();
    let e = suma(&v) / suma(&c);
    let peor = (0..20).flat_map(|i| (0..i).map(move |j| (i, j))).map(|(i, j)| (c[i].distance(c[j]) * e - v[i].distance(v[j])).abs()).fold(0.0, f32::max);
    assert!(peor < 0.006 && (e - 1.0).abs() < 0.04, "peor distancia entre cámaras: {peor} m, tamaño {e}");
    std::fs::remove_dir_all(&dir).unwrap();
    // Uno que ya está bien no se toca.
    guarda_escaneo(&dir.join("dataset"), 0.0, 1.0, 1.0);
    let (r, i, hay) = corre(0);
    assert!(r == 2 && !hay && !dir.join("dataset").join(escaneo::DE_ARKIT).exists(), "devuelve {r}: casa {} → {}, dobles {} → {}", i.casa_antes, i.casa_despues, i.dobles_antes, i.dobles_despues);
    std::fs::remove_dir_all(&dir).unwrap();
}

/// Una habitación con un 1 % de más no cambia de tamaño: es ruido. Con un 5 %, sí; y un objeto, con un 1,5 % también.
#[test]
fn la_escala_pequena_solo_se_aplica_a_los_objetos() {
    let dir = std::env::temp_dir().join(format!("esc_escala_{}", std::process::id()));
    let corrige = |escala: f32, tam: f32| {
        guarda_escaneo(&dir.join("dataset"), 0.0, escala, tam);
        let mut e = escaneo::Escaneo::lee(&dir, escaneo::Escaneo::ajustes(), false).unwrap();
        e.corrige();
        let casa = e.casa(&e.poses()).0;
        std::fs::remove_dir_all(&dir).unwrap();
        (e.escala, e.factor, casa)
    };
    let (e, f, casa) = corrige(1.01, 1.0);
    assert!(e == 1.0 && f < 0.997 && casa < 0.004, "habitación, 1 %: aplica {e}, deduce {f}, casa a {casa}");
    let (e, f, casa) = corrige(1.05, 1.0);
    assert!(e == f && (e - 1.0 / 1.05).abs() < 0.012 && casa < 0.006, "habitación, 5 %: aplica {e}, deduce {f}, casa a {casa}");
    let (e, f, casa) = corrige(1.015, 0.3);
    assert!(e == f && (e - 1.0 / 1.015).abs() < 0.007 && casa < 0.003, "objeto, 1,5 %: aplica {e}, deduce {f}, casa a {casa}");
}
