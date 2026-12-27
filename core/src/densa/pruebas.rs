//! Una mesa inclinada con dibujo, una caja encima y una franja lisa, vistas desde ocho sitios; todo exacto. Sin GPU (ni Vulkan por
//! software) las pruebas avisan y no comprueban nada.

use super::*;

const W: usize = 320;
const H: usize = 240;

/// Primer punto que toca el rayo: el suelo inclinado o la tapa de una caja 6 cm más alta.
fn toca(o: Vec3, d: Vec3) -> (f32, Vec3) {
    let n = Vec3::new(0.1, 1.0, 0.05).normalize();
    let suelo = -n.dot(o) / n.dot(d);
    let tapa = (0.06 - o.y) / d.y;
    let p = o + d * tapa;
    if tapa > 0.0 && p.x.abs() < 0.1 && p.z.abs() < 0.08 { (tapa, p) } else { (suelo, o + d * suelo) }
}

/// Dibujo a varias escalas; en la franja, un gris liso.
fn gris(p: Vec3) -> f32 {
    if (0.16..0.24).contains(&p.x) && p.z.abs() < 0.12 {
        return 150.0;
    }
    let f = |e: f32, a: f32| (p.x * e + a).sin() * (p.z * e * 1.3 + 2.0 * a).cos();
    128.0 + 40.0 * f(60.0, 0.3) + 30.0 * f(170.0, 1.1) + 20.0 * f(410.0, 2.0) * f(90.0, 0.7)
}

fn escena() -> (Vec<Vista>, Vec<Vec<f32>>) {
    escena_de(8, 1)
}

/// `n` fotos repartidas por el mismo arco, `e` veces más grandes.
fn escena_de(n: usize, e: usize) -> (Vec<Vista>, Vec<Vec<f32>>) {
    let (w, h) = (W * e, H * e);
    let k = Intrinsics { fx: 260.0, fy: 260.0, cx: 160.0, cy: 120.0 }.scaled(e as f32, e as f32);
    (0..n).into_par_iter().map(|i| {
        let a = i as f32 * 1.54 / (n - 1) as f32 - 0.77;
        let ojo = Vec3::new(0.55 * a.sin(), 0.5 + 0.04 * (i % 2) as f32, 0.55 * a.cos());
        let z = (Vec3::new(0.02, 0.0, 0.0) - ojo).normalize();
        let x = z.cross(Vec3::Y).normalize();
        let m = Mat3::from_cols(x, z.cross(x), z);
        let (mut g, mut d) = (vec![0u8; w * h], vec![0f32; w * h]);
        for p in 0..w * h {
            let q = |dx: f32, dy: f32| m * rayo(&k, Vec2::new((p % w) as f32 + dx, (p / w) as f32 + dy));
            d[p] = toca(ojo, q(0.5, 0.5)).0;
            g[p] = ((0..4).map(|s| gris(toca(ojo, q(0.25 + 0.5 * (s % 2) as f32, 0.25 + 0.5 * (s / 2) as f32)).1)).sum::<f32>() / 4.0) as u8;
        }
        (Vista { w, h, gris: g, k, cam_a_mundo: Mat4::from_translation(ojo) * Mat4::from_mat3(m) }, d)
    }).unzip()
}

fn gpu() -> Option<Gpu> {
    Gpu::nueva().map_err(|e| eprintln!("prueba sin hacer: {e}")).ok()
}

fn ajustes() -> Ajustes {
    Ajustes { lado: W, menor: 160, ..Default::default() }
}

#[test]
fn mide_la_mesa_la_caja_y_la_franja_lisa() {
    let Some(gpu) = gpu() else { return };
    let (mut fotos, verdad) = escena();
    let a = ajustes();
    let (m, vec) = profundidades(&gpu, &mut fotos, None, &[], &[], &a, &|_| true).unwrap();
    let z = contrasta(&fotos, &m, &vec, 3, &a);
    let (mut todo, mut lisa) = (vec![], vec![]);
    for p in 0..W * H {
        let (x, y) = (p % W, p / W);
        if x < 20 || y < 20 || x >= W - 20 || y >= H - 20 { continue }
        let e = if z[p] > 0.0 { (z[p] / verdad[3][p] - 1.0).abs() } else { 1.0 };
        todo.push(e);
        let q = fotos[3].cam_a_mundo.transform_point3(rayo(&fotos[3].k, Vec2::new(x as f32 + 0.5, y as f32 + 0.5)) * verdad[3][p]);
        if (0.175..0.225).contains(&q.x) && q.z.abs() < 0.1 { lisa.push(e) }
    }
    let bien = |e: &[f32], t: f32| e.iter().filter(|e| **e < t).count() as f32 / e.len() as f32;
    assert!(lisa.len() > 300);
    assert!(bien(&todo, 0.005) > 0.85, "a menos del 0,5 %: {}", bien(&todo, 0.005));
    assert!(bien(&lisa, 0.005) > 0.8, "franja lisa: {}", bien(&lisa, 0.005));
}

/// Lo mismo que `coste` en plano.wgsl, sin plano previo ni consistencia.
fn coste_cpu(e: &Escala, rel: &[Relativa], i: usize, x: i32, y: i32, z: f32, n: Vec3, mejores: usize) -> f32 {
    let lee = |g: &[u8], x: i32, y: i32| g[y.clamp(0, e.h as i32 - 1) as usize * e.w + x.clamp(0, e.w as i32 - 1) as usize] as f32 / 255.0;
    let bi = |g: &[u8], p: Vec2| {
        let (q, f) = ((p - 0.5).floor(), (p - 0.5).fract_gl());
        let v = |a: i32, b: i32| lee(g, q.x as i32 + a, q.y as i32 + b);
        (v(0, 0) * (1.0 - f.x) + v(1, 0) * f.x) * (1.0 - f.y) + (v(0, 1) * (1.0 - f.x) + v(1, 1) * f.x) * f.y
    };
    let pasos: Vec<(i32, i32)> = (-5..=5).step_by(2).flat_map(|b| (-5..=5).step_by(2).map(move |a| (a, b))).collect();
    let c = lee(&e.gris[i], x, y);
    let g: Vec<f32> = pasos.iter().map(|(a, b)| lee(&e.gris[i], x + a, y + b)).collect();
    let mut w: Vec<f32> = pasos.iter().zip(&g).map(|((a, b), g)| (-((g - c) * 8.5).powi(2) - (a * a + b * b) as f32 * 0.02).exp()).collect();
    let s: f32 = w.iter().sum();
    w.iter_mut().for_each(|w| *w /= s);
    let m: f32 = w.iter().zip(&g).map(|(w, g)| w * g).sum();
    let var: f32 = w.iter().zip(&g).map(|(w, g)| w * (g - m).powi(2)).sum();
    let q = Vec2::new(x as f32 + 0.5, y as f32 + 0.5);
    let rho = z * n.dot(rayo(&e.k[i], q));
    let mut l: Vec<f32> = rel.iter().filter_map(|r| {
        let f = |a: usize, v: Vec3| r.f[a][0] * v.x + r.f[a][1] * v.y + r.f[a][2] * v.z + r.f[a][3];
        let va = |d: Vec2| {
            let u = rayo(&e.k[i], q + d);
            let p = u * (rho / n.dot(u));
            let c = Vec3::new(f(0, p), f(1, p), f(2, p));
            Vec2::new(r.k[0] * c.x / c.z + r.k[2], r.k[1] * c.y / c.z + r.k[3])
        };
        let o = va(Vec2::ZERO);
        if o.x < 4.0 || o.y < 4.0 || o.x > e.w as f32 - 4.0 || o.y > e.h as f32 - 4.0 { return None }
        let area = ((va(Vec2::new(0.01, 0.0)) - o) / 0.01).perp_dot((va(Vec2::new(0.0, 0.01)) - o) / 0.01).abs();
        if !(0.12..=8.0).contains(&area) { return None }
        let v: Vec<f32> = pasos.iter().map(|(a, b)| bi(&e.gris[r.capa as usize], va(Vec2::new(*a as f32, *b as f32)))).collect();
        let mv: f32 = w.iter().zip(&v).map(|(w, v)| w * v).sum();
        let vv: f32 = w.iter().zip(&v).map(|(w, v)| w * (v - mv).powi(2)).sum();
        let xy: f32 = w.iter().zip(&v).zip(&g).map(|((w, v), g)| w * v * (g - m)).sum();
        Some((1.0 - xy / ((var + e.ruido[i].powi(2)) * (vv + r.ruido.powi(2))).sqrt()).clamp(0.0, 1.0))
    }).collect();
    l.sort_by(f32::total_cmp);
    let m = mejores.min(l.len());
    l[..m].iter().sum::<f32>() / m as f32 + 0.1 * (mejores - m) as f32
}

#[test]
fn el_coste_de_la_gpu_es_el_de_la_cpu() {
    let Some(gpu) = gpu() else { return };
    let (mut fotos, _) = escena();
    let a = Ajustes { ajusta_poses: false,  menor: W, geometricas: 0, peso_liso: 0.0, ..ajustes() };
    let (m, vec) = profundidades(&gpu, &mut fotos, None, &[], &[], &a, &|_| true).unwrap();
    let cams: Vec<Camara> = fotos.iter().map(|f| Camara::nueva(f.cam_a_mundo)).collect();
    let e = &escalas(&fotos, a.menor)[0];
    let rel: Vec<Relativa> = vec[2].iter().map(|j| relativa(&cams, e, 2, *j)).collect();
    let (mut peor, mut mal, mut n) = (vec![], 0, 0);
    for p in (0..W * H).step_by(131) {
        let (x, y) = ((p % W) as i32, (p / W) as i32);
        if !(20..W as i32 - 20).contains(&x) || !(20..H as i32 - 20).contains(&y) || m[2].c(p) > 0.5 { continue }
        n += 1;
        let c = coste_cpu(e, &rel, 2, x, y, m[2].z(p), m[2].n(p), a.mejores);
        if (c - m[2].c(p)).abs() > 0.02 { mal += 1; peor.push((x, y, c, m[2].c(p))) }
    }
    assert!(n > 200 && mal * 50 < n, "{mal} de {n} no coinciden: {peor:?}");
}

/// De la carpeta de la app a la malla por la API C, sin guía y con la caja puesta.
#[test]
fn la_api_entrega_la_malla() {
    if gpu().is_none() { return }
    let dir = std::env::temp_dir().join(format!("densa_{}", std::process::id()));
    std::fs::create_dir_all(dir.join("images")).unwrap();
    std::fs::create_dir_all(dir.join("sparse/0")).unwrap();
    let (fotos, _) = escena();
    let k = fotos[0].k;
    let mut t = String::new();
    for (i, f) in fotos.iter().enumerate() {
        let rgb: Vec<u8> = f.gris.iter().flat_map(|g| [*g; 3]).collect();
        jpeg_encoder::Encoder::new_file(dir.join(format!("images/{i}.jpg")), 95).unwrap().encode(&rgb, W as u16, H as u16, jpeg_encoder::ColorType::Rgb).unwrap();
        let m = f.cam_a_mundo.inverse();
        let (q, p) = (glam::Quat::from_mat4(&m), m.w_axis);
        t += &format!("{} {} {} {} {} {} {} {} 1 {i}.jpg\n\n", i + 1, q.w, q.x, q.y, q.z, p.x, p.y, p.z);
    }
    std::fs::write(dir.join("sparse/0/images.txt"), t).unwrap();
    std::fs::write(dir.join("sparse/0/cameras.txt"), format!("1 PINHOLE {W} {H} {} {} {} {}\n", k.fx, k.fy, k.cx, k.cy)).unwrap();
    let ruta = std::ffi::CString::new(dir.to_str().unwrap()).unwrap();
    let (caja, mut sale, mut error) = ([-0.15f32, -0.1, -0.12, 0.25, 0.1, 0.12], std::ptr::null_mut(), [0 as std::ffi::c_char; 200]);
    let r = unsafe { esc_densa(ruta.as_ptr(), std::ptr::null(), caja.as_ptr(), 0, 0.003, None, std::ptr::null_mut(), &mut sale, error.as_mut_ptr(), 200) };
    // Las poses con las que está hecha la malla, para pintar con ellas.
    let poses = std::fs::read_to_string(dir.join("sparse/0/images_densa.txt")).map(|t| crate::colmap::read_photos_from(&dir, &t).unwrap());
    std::fs::remove_dir_all(&dir).unwrap();
    let poses = poses.expect("images_densa.txt");
    assert!(poses.len() == 8 && poses.iter().zip(&fotos).all(|(p, f)| p.cam_to_world.w_axis.distance(f.cam_a_mundo.w_axis) < 0.002));
    assert_eq!(r, 0, "{:?}", unsafe { std::ffi::CStr::from_ptr(error.as_ptr()) });
    let m = unsafe { crate::planos::leer(sale) }.unwrap();
    unsafe { crate::ffi::esc_mesh_free(sale) };
    let n = Vec3::new(0.1, 1.0, 0.05).normalize();
    // Al suelo o a la tapa (flota: por debajo también se ve el suelo), lejos de los cantos.
    let e: Vec<f32> = m.positions.iter().map(|p| Vec3::from(*p)).filter(|p| (p.x.abs() - 0.1).abs() > 0.015 && (p.z.abs() - 0.08).abs() > 0.015)
        .map(|p| if p.x.abs() < 0.1 && p.z.abs() < 0.08 { (p.y - 0.06).abs().min(n.dot(p).abs()) } else { n.dot(p).abs() }).collect();
    let bien = e.iter().filter(|e| **e < 0.002).count();
    assert!(m.positions.len() > 3000 && bien * 10 > 9 * e.len(), "{bien} de {} a menos de 2 mm", e.len());
}

/// Cámaras movidas unos 3 mm y 0,1°, y corregidas solo con las fotos.
#[test]
fn las_fotos_corrigen_las_poses() {
    let Some(gpu) = gpu() else { return };
    let (mut fotos, _) = escena();
    let buenas: Vec<Mat4> = fotos.iter().map(|f| f.cam_a_mundo).collect();
    for (i, f) in fotos.iter_mut().enumerate() {
        let (s, c) = (i as f32 * 2.4).sin_cos();
        f.cam_a_mundo = Mat4::from_translation(Vec3::new(s, c * 0.7, c * s) * 0.0025) * f.cam_a_mundo * Mat4::from_rotation_x(0.0015 * c) * Mat4::from_rotation_y(0.0015 * s);
    }
    // Lo que importa: dónde cae en una foto lo que mide otra.
    let desvio = |f: &[Vista]| -> f32 {
        let mut e: Vec<f32> = (0..8usize).flat_map(|i| (0..8usize).map(move |j| (i, j))).filter(|(i, j)| i.abs_diff(*j) == 2).map(|(i, j)| {
            let x = Vec3::new(0.05, 0.04, 0.55);
            let y = |a: Mat4, b: Mat4| pon(&f[0].k, (b.inverse() * a).transform_point3(x));
            (y(f[i].cam_a_mundo, f[j].cam_a_mundo) - y(buenas[i], buenas[j])).length()
        }).collect();
        e.sort_by(f32::total_cmp);
        e[e.len() / 2]
    };
    let antes = desvio(&fotos);
    let a = Ajustes { ajusta_poses: false, menor: W, ..ajustes() };
    let (m, vec) = profundidades(&gpu, &mut fotos, None, &[], &[], &a, &|_| true).unwrap();
    let inf = corrige_poses(&mut fotos, &m, &vec, &a).expect("bastantes coincidencias");
    let despues = desvio(&fotos);
    assert!(antes > 0.8 && despues < 0.3 * antes, "{antes} → {despues} píxeles, {inf:?}");
}

/// Memoria máxima del proceso hasta ahora (MB). En Apple incluye lo que la GPU comparte solo en parte.
#[cfg(unix)]
fn pico() -> f64 {
    unsafe extern "C" { fn getrusage(quien: i32, r: *mut i64) -> i32; }
    let mut r = [0i64; 32];
    unsafe { getrusage(0, r.as_mut_ptr()) };
    // Tras dos tiempos de 16 bytes: bytes en Apple, KB en Linux.
    r[4] as f64 / if cfg!(target_vendor = "apple") { 1e6 } else { 1e3 }
}

/// No comprueba nada: mide. 20 fotos de 1920×1440 (2,8 MP) por defecto; DENSA_FOTOS y DENSA_ESCALA (6 = 1920) lo cambian.
///   cargo test --release --features densa --lib cuanto_tarda -- --ignored --nocapture
#[cfg(unix)]
#[test]
#[ignore = "tarda; solo mide"]
fn cuanto_tarda() {
    let gpu = Gpu::nueva().expect("hace falta GPU");
    let v = |n: &str, d: usize| std::env::var(n).ok().and_then(|v| v.parse().ok()).unwrap_or(d);
    let (n, e) = (v("DENSA_FOTOS", 20), v("DENSA_ESCALA", 6));
    let (mut fotos, _) = escena_de(n, e);
    let a = Ajustes { lado: W * e, caja: Some((Vec3::new(-0.15, -0.1, -0.12), Vec3::new(0.25, 0.1, 0.12))), ..Default::default() };
    let dentro: usize = fotos.iter().map(|f| cruza(f.w, f.h, &f.k, f, a.caja.unwrap()).iter().filter(|s| **s).count()).sum();
    println!("{}: {n} fotos de {}×{}, la caja ocupa el {:.0} %; {:.0} MB antes de empezar", gpu.nombre, W * e, H * e, 100.0 * dentro as f64 / (n * W * H * e * e) as f64, pico());
    let t = std::time::Instant::now();
    let marcas = std::cell::RefCell::new(vec![]);
    let (m, vec) = profundidades(&gpu, &mut fotos, None, &[], &[], &a, &|x| { marcas.borrow_mut().push((x, t.elapsed().as_secs_f64())); true }).unwrap();
    let marcas = marcas.into_inner();
    let total = marcas.last().unwrap().1;
    // Las últimas `n` marcas son la escala final.
    let fina = total - marcas[marcas.len() - n - 1].1;
    println!("profundidad: {total:.1} s, {:.2} s por foto ({:.2} en la escala final); {:.0} MB", total / n as f64, fina / n as f64, pico());
    let t = std::time::Instant::now();
    let malla = funde(&fotos, &m, &vec, None, &a, &|_| true).unwrap();
    println!("malla: {:.1} s, {} triángulos; {:.0} MB de pico", t.elapsed().as_secs_f64(), malla.indices.len() / 3, pico());
}

/// Con la focal un 1,5 % corta, las fotos la recuperan y la distancia sigue bien; con la buena, no se inventan otra.
#[test]
fn las_fotos_corrigen_la_focal() {
    let Some(gpu) = gpu() else { return };
    for (mal, tope) in [(1.0 / 1.015, 0.004), (1.0, 0.004)] {
        let (mut fotos, _) = escena();
        let buena = fotos[0].k.fx;
        fotos.iter_mut().for_each(|f| (f.k.fx, f.k.fy) = (f.k.fx * mal, f.k.fy * mal));
        let a = Ajustes { ajusta_poses: false, ajusta_focal: true, menor: W, ..ajustes() };
        let (m, vec) = profundidades(&gpu, &mut fotos, None, &[], &[], &a, &|_| true).unwrap();
        let inf = corrige_poses(&mut fotos, &m, &vec, &a).expect("bastantes coincidencias");
        let e = fotos[0].k.fx / buena - 1.0;
        assert!(e.abs() < tope, "partiendo de {mal}: error de focal {e}, {inf:?}");
    }
}

/// Tres fotos de frente a una pared de 60×40 cm en y = 0…0,4, z = `fondo`. Con `z`, lo que miden: un plano a esa profundidad del mundo.
fn pared(mide: Option<f32>) -> (Vec<Vista>, Vec<Mapa>, Vec<Vec<usize>>, Mesh, Ajustes) {
    let a = Ajustes { voxel: 0.004, banda: 0.012, ..Default::default() };
    let k = Intrinsics { fx: 260.0, fy: 260.0, cx: 160.0, cy: 120.0 };
    let fotos: Vec<Vista> = [-0.12f32, 0.0, 0.12].iter().map(|x| Vista {
        // Mira hacia −z desde 60 cm.
        w: W, h: H, gris: vec![20; W * H], k, cam_a_mundo: Mat4::from_cols_array(&[1.0, 0.0, 0.0, 0.0, 0.0, -1.0, 0.0, 0.0, 0.0, 0.0, -1.0, 0.0, *x, 0.2, 0.6, 1.0]),
    }).collect();
    let mapas = fotos.iter().map(|_| match mide {
        Some(z) => Mapa::entero(W, H, &vec![[0.0, 0.0, -1.0, 0.6 - z]; W * H], &vec![0.1; W * H], &a),
        None => Mapa::vacio(W, H, &a),
    }).collect();
    let mut guia = Mesh::default();
    for i in 0..31u32 * 21 {
        guia.positions.push([(i % 31) as f32 * 0.02 - 0.3, (i / 31) as f32 * 0.02, 0.0]);
        if i % 31 < 30 && i / 31 < 20 { guia.indices.extend([i, i + 1, i + 31, i + 1, i + 32, i + 31]) }
    }
    (fotos, mapas, vec![vec![1, 2], vec![0, 2], vec![0, 1]], guia, Ajustes { acuerdo: 2, ..a })
}

/// Parte de una rejilla de la pared, hasta `x` a cada lado, con malla a menos de 4 mm.
/// La superficie, a puntos cada 3 mm como mucho: contar vértices depende de lo grandes que sean los triángulos.
fn puntos(m: &Mesh) -> Vec<[f32; 3]> {
    m.indices.chunks_exact(3).flat_map(|t| {
        let [a, b, c] = [0, 1, 2].map(|i| Vec3::from(m.positions[t[i] as usize]));
        let n = ((b - a).length().max((c - a).length()).max((c - b).length()) / 0.003).ceil() as i32;
        (0..=n).flat_map(move |i| (0..=n - i).map(move |j| (a + (b - a) * (i as f32 / n as f32) + (c - a) * (j as f32 / n as f32)).to_array())).collect::<Vec<_>>()
    }).collect()
}

fn cubierto(m: &Mesh, z: f32, x: f32) -> f32 {
    let pts: Vec<Vec3> = (0..24 * 16).map(|i| Vec3::new(((i % 24) as f32 / 11.5 - 1.0) * x, (i / 24) as f32 * 0.02 + 0.05, z)).collect();
    let m = puntos(m);
    pts.iter().filter(|p| m.iter().any(|q| (Vec3::from(*q) - **p).length() < 0.006 && (q[2] - z).abs() < 0.004)).count() as f32 / pts.len() as f32
}

/// Una pared negra y lisa: las fotos no miden nada. Tiene que salir la del LiDAR, entera, con solo tres fotos.
#[test]
fn lo_que_las_fotos_no_miden_lo_pone_la_guia() {
    let (fotos, mapas, vec, guia, a) = pared(None);
    let m = funde(&fotos, &mapas, &vec, Some(&guia), &a, &|_| true).unwrap();
    assert!(cubierto(&m, 0.0, 0.23) > 0.98, "solo sale el {:.0} %", 100.0 * cubierto(&m, 0.0, 0.23));
    // Aunque la vea una sola foto.
    let m = funde(&fotos[..1], &mapas[..1], &[vec![]], Some(&guia), &a, &|_| true).unwrap();
    assert!(cubierto(&m, 0.0, 0.23) > 0.98, "con una foto solo sale el {:.0} %", 100.0 * cubierto(&m, 0.0, 0.23));
    // Sin guía, hueco.
    assert!(funde(&fotos, &mapas, &vec, None, &a, &|_| true).unwrap().indices.is_empty());
}

/// Las fotos ven la pared 5 cm más atrás, o 5 cm más adelante, que un LiDAR equivocado: manda lo de las fotos y lo otro desaparece.
#[test]
fn lo_que_las_fotos_contradicen_se_quita() {
    for z in [-0.05, 0.05] {
        let (fotos, mapas, vec, guia, a) = pared(Some(z));
        // Se mira donde alcanzan las tres. Con solo tres fotos, su peso normal no llegaría a hacer superficie; aquí se mira otra cosa.
        let a = Ajustes { pesos: [1.0; 3], ..a };
        let m = funde(&fotos, &mapas, &vec, Some(&guia), &a, &|_| true).unwrap();
        assert!(cubierto(&m, z, 0.19) > 0.98, "de las fotos, el {:.0} %", 100.0 * cubierto(&m, z, 0.19));
        assert!(cubierto(&m, 0.0, 0.23) < 0.02, "del LiDAR equivocado queda el {:.0} %", 100.0 * cubierto(&m, 0.0, 0.23));
    }
}

#[test]
fn el_detalle_de_fabrica_cabe_en_un_telefono() {
    let v = |l: f32| voxel_para(Some((Vec3::ZERO, Vec3::X * l)));
    assert_eq!((v(0.3), v(0.6), v(1.2), v(2.7), voxel_para(None)), (0.001, 0.001, 0.002, 0.002, 0.002));
}

/// Las fotos miden la pared a `z` en franjas: `parte` de cada 16 cm. ¿Cuánta superficie sale doble y a qué distancia queda la que sale?
fn a_franjas(z: f32, parte: f32) -> (f32, f32, f32) {
    let (fotos, _, vec, guia, a) = pared(None);
    let a = Ajustes { pesos: [1.0; 3], ..a };
    let mapas: Vec<Mapa> = fotos.iter().map(|f| {
        let x = f.cam_a_mundo.w_axis.x;
        let hay = |u: usize| ((x + (u as f32 + 0.5 - 160.0) / 260.0 * (0.6 - z)) / 0.16).rem_euclid(1.0) < parte;
        let p: Vec<[f32; 4]> = (0..W * H).map(|_| [0.0, 0.0, -1.0, 0.6 - z]).collect();
        let c: Vec<f32> = (0..W * H).map(|i| if hay(i % W) { 0.1 } else { 2.0 }).collect();
        Mapa::entero(W, H, &p, &c, &a)
    }).collect();
    let m = funde(&fotos, &mapas, &vec, Some(&guia), &a, &|_| true).unwrap();
    // Por columnas de 1 cm en el centro de la pared: qué alturas hay.
    let mut col = std::collections::HashMap::<(i32, i32), (f32, f32, f32, f32)>::new();
    for p in puntos(&m).iter().filter(|p| p[0].abs() < 0.22 && (p[1] - 0.2).abs() < 0.13) {
        let c = col.entry(((p[0] * 100.0).floor() as i32, (p[1] * 100.0).floor() as i32)).or_insert((f32::MAX, f32::MIN, 0.0, 0.0));
        *c = (c.0.min(p[2]), c.1.max(p[2]), c.2 + p[2], c.3 + 1.0);
    }
    let n = col.len() as f32;
    let doble = col.values().filter(|c| c.1 - c.0 > 0.015).count() as f32 / n;
    (doble, n / (44.0 * 26.0), col.values().map(|c| c.2 / c.3).sum::<f32>() / n)
}

#[test]
fn nunca_dos_paredes_donde_hay_una() {
    // Trozos sueltos a 3 cm: más de lo que falla el LiDAR. Se queda el LiDAR.
    let (doble, hay, z) = a_franjas(0.03, 0.3);
    assert!(doble < 0.02 && hay > 0.97 && z.abs() < 0.004, "a 3 cm: doble {doble}, hay {hay}, en {z}");
    // A 1 cm casan: una sola, y el LiDAR se arrima a ellas.
    let (doble, hay, z) = a_franjas(0.01, 0.3);
    assert!(doble < 0.02 && hay > 0.97 && z > 0.003, "a 1 cm: doble {doble}, hay {hay}, en {z}");
    // Lo han medido casi todo: mandan las fotos.
    let (doble, hay, z) = a_franjas(0.03, 0.9);
    assert!(doble < 0.02 && hay > 0.97 && z > 0.027, "casi todo a 3 cm: doble {doble}, hay {hay}, en {z}");
}

/// En una habitación las cámaras no miran a un punto común. Una foto que aún no ha medido nada tiene que encontrar vecinas con la guía.
#[test]
fn en_una_pared_hay_vecinas_aunque_no_se_haya_medido() {
    let k = Intrinsics { fx: 260.0, fy: 260.0, cx: 160.0, cy: 120.0 };
    // Cámaras en fila mirando de frente a una pared a 3 m.
    let fotos: Vec<Vista> = (0..6).map(|i| Vista { w: W, h: H, gris: vec![128; W * H], k, cam_a_mundo: Mat4::from_translation(Vec3::new(0.15 * i as f32, 0.0, 0.0)) }).collect();
    let pared = Mesh { positions: vec![[-9.0, -9.0, 3.0], [9.0, -9.0, 3.0], [9.0, 9.0, 3.0], [-9.0, 9.0, 3.0]], indices: vec![0, 1, 2, 0, 2, 3], ..Default::default() };
    let cams: Vec<Camara> = fotos.iter().map(|f| Camara::nueva(f.cam_a_mundo)).collect();
    let a = ajustes();
    let e = &escalas(&fotos, a.menor)[0];
    let nada: Vec<Mapa> = fotos.iter().map(|_| Mapa::vacio(e.w, e.h, &a)).collect();
    assert!(vecinas(&cams, e, Some(&nada), None, &a).iter().all(|v| v.is_empty()));
    for z in [None, Some(&nada[..])] {
        assert!(vecinas(&cams, e, z, Some(&pared), &a).iter().all(|v| v.len() >= 2));
    }
}

/// Donde las fotos ya han medido, la guía no pone otra piel unos milímetros detrás; a un lado, sí rellena.
#[test]
fn la_guia_repetida_no_cuenta_y_la_de_al_lado_si() {
    // Dos planos que miran a +z: el de las fotos, de 10 cm, y la guía, 6 mm detrás y el doble de ancha.
    let plano = |ancho: usize, z: f32, dado: bool| {
        let n = ancho + 1;
        let positions = (0..n * 21).map(|i| [(i % n) as f32 * 0.005, (i / n) as f32 * 0.005, z]).collect();
        let indices = (0..ancho * 20).flat_map(|c| { let i = (c / ancho * n + c % ancho) as u32; let (b, d, e) = (i + 1, i + n as u32, i + n as u32 + 1); if dado { [i, d, b, b, d, e] } else { [i, b, d, b, e, d] } }).collect();
        Mesh { positions, indices, ..Default::default() }
    };
    let (fotos, guia) = (plano(20, 0.006, false), plano(40, 0.0, false));
    let r = relleno::repetidos(&guia, &fotos, 0.012, &[], 0.0);
    let en = |lo: f32, hi: f32| r.iter().zip(&guia.positions).filter(|(_, p)| p[0] > lo && p[0] < hi && p[1] > 0.01 && p[1] < 0.09).map(|(r, _)| *r).collect::<Vec<_>>();
    assert!(en(0.01, 0.09).iter().all(|r| *r), "detrás de lo medido, repetida");
    assert!(en(0.11, 0.19).iter().all(|r| !*r), "a un lado, hace falta");
    // Más lejos que el alcance, o mirando al revés (la otra cara de una pieza fina): se queda.
    assert!(relleno::repetidos(&guia, &plano(20, 0.02, false), 0.012, &[], 0.0).iter().all(|r| !*r));
    assert!(relleno::repetidos(&guia, &plano(20, 0.006, true), 0.012, &[], 0.0).iter().all(|r| !*r));
}
