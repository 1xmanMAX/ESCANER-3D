//! Pipeline completo de la fase 2 con datos sintéticos:
//! escaneo LiDAR simulado → TSDF → gaussianas iniciales → dataset COLMAP → Brush → poda LiDAR.
//!
//! Ejecutar: `cargo test --release --features splat --test splat_pipeline -- --nocapture`
//! (necesita una GPU o un driver Vulkan por software como lavapipe).
#![cfg(feature = "splat")]

use escaner_core::camera::{ColorImage, Intrinsics};
use escaner_core::pointcloud::PointCloud;
use escaner_core::splat::{TrainOptions, train};
use escaner_core::splat_ply::{PlyVertices, PruneOptions, RenderSplats, prune_with_surface};
use escaner_core::surface_nets::extract_mesh;
use escaner_core::tsdf::{DepthFrame, TsdfParams, TsdfVolume};
use glam::{Mat3, Mat4, Quat, Vec3, Vec4};
use std::fmt::Write;
use std::path::{Path, PathBuf};
use std::sync::atomic::AtomicBool;

const R: f32 = 0.3;
const W: usize = 160;
const H: usize = 120;

fn look_at_cv(pos: Vec3) -> Mat4 {
    let z = (-pos).normalize();
    let up = if z.y.abs() > 0.99 { Vec3::Z } else { -Vec3::Y };
    let x = up.cross(z).normalize();
    let y = z.cross(x);
    Mat4::from_cols(x.extend(0.0), y.extend(0.0), z.extend(0.0), pos.extend(1.0))
}

/// Qué hay detrás de la esfera: nada (negro, sin LiDAR, como un objeto recortado) o una habitación con
/// textura que el LiDAR también ve, como en un escaneo de verdad.
#[derive(Clone, Copy, PartialEq, Debug)]
enum Fondo {
    Negro,
    Habitacion,
}

/// Semilado de la habitación (m).
/// Media habitación (m); SALA=3 la agranda.
static ROOM: std::sync::LazyLock<f32> = std::sync::LazyLock::new(|| std::env::var("SALA").map_or(1.6, |v| v.parse().unwrap()));

fn tile(a: f32, b: f32, f: f32) -> bool {
    ((a * f).floor() as i32 + (b * f).floor() as i32).rem_euclid(2) == 0
}

/// Esfera con textura de tablero de colores: (profundidad, BGRA).
fn render(cam: Mat4, k: Intrinsics, fondo: Fondo) -> (Vec<f32>, Vec<u8>) {
    let o = cam.w_axis.truncate();
    let mut d = vec![0f32; W * H];
    let mut c = vec![0u8; W * H * 4];
    for v in 0..H {
        for u in 0..W {
            let dc = Vec3::new((u as f32 + 0.5 - k.cx) / k.fx, (v as f32 + 0.5 - k.cy) / k.fy, 1.0);
            let dw = (cam * Vec4::new(dc.x, dc.y, dc.z, 0.0)).truncate();
            let (a, b, cc) = (dw.dot(dw), 2.0 * o.dot(dw), o.dot(o) - R * R);
            let disc = b * b - 4.0 * a * cc;
            let i = v * W + u;
            c[i * 4 + 3] = 255;
            let mut rgb = Vec3::ZERO;
            if disc >= 0.0 {
                let t = (-b - disc.sqrt()) / (2.0 * a);
                d[i] = t;
                let p = (o + dw * t).normalize();
                let f = if tile(p.z.atan2(p.x), p.y.asin(), 4.0) { 1.0 } else { 0.35 };
                rgb = (p * 0.5 + 0.5) * f;
            } else if fondo == Fondo::Habitacion {
                let t = (Vec3::splat(*ROOM).copysign(dw) - o) / dw;
                d[i] = t.min_element();
                let p = o + dw * d[i];
                let f = |a: f32, b: f32| if tile(a, b, 3.0) { 1.0 } else { 0.55 };
                rgb = if t.x <= t.y && t.x <= t.z {
                    Vec3::new(0.8, 0.7, 0.5) * f(p.y, p.z)
                } else if t.y <= t.z {
                    Vec3::new(0.5, 0.6, 0.55) * f(p.x, p.z)
                } else {
                    Vec3::new(0.55, 0.65, 0.85) * f(p.x, p.y)
                };
                rgb *= 0.8 + 0.2 * (p.dot(Vec3::new(2.0, 3.0, 5.0))).sin();
            }
            let q = (rgb * 255.0).as_u8vec3();
            c[i * 4..i * 4 + 3].copy_from_slice(&[q.z, q.y, q.x]);
        }
    }
    (d, c)
}

/// Escribe las fotos y poses de un dataset COLMAP y llama a `f` con cada vista.
fn write_views(ds: &Path, cams: &[Mat4], k: Intrinsics, fondo: Fondo, mut f: impl FnMut(Mat4, &[f32], &[u8])) {
    let (images, sparse) = (ds.join("images"), ds.join("sparse/0"));
    std::fs::create_dir_all(&images).unwrap();
    std::fs::create_dir_all(&sparse).unwrap();
    let (mut cameras, mut imgs) = (String::new(), String::new());
    for (id, cam) in cams.iter().enumerate().map(|(i, c)| (i + 1, *c)) {
        let (depth, bgra) = render(cam, k, fondo);
        f(cam, &depth, &bgra);
        let rgb: Vec<u8> = bgra.chunks_exact(4).flat_map(|p| [p[2], p[1], p[0]]).collect();
        let name = format!("{id:05}.png");
        image::save_buffer(images.join(&name), &rgb, W as u32, H as u32, image::ColorType::Rgb8).unwrap();
        let w2c = cam.inverse();
        let q = Quat::from_mat3(&Mat3::from_mat4(w2c));
        let t = w2c.w_axis;
        writeln!(cameras, "{id} PINHOLE {W} {H} {} {} {} {}", k.fx, k.fy, k.cx, k.cy).unwrap();
        writeln!(imgs, "{id} {} {} {} {} {} {} {} {id} {name}\n", q.w, q.x, q.y, q.z, t.x, t.y, t.z).unwrap();
    }
    std::fs::write(sparse.join("cameras.txt"), cameras).unwrap();
    std::fs::write(sparse.join("images.txt"), imgs).unwrap();
    std::fs::write(sparse.join("points3D.txt"), "").unwrap();
}

/// Vistas en tres alturas alrededor de la esfera; `shift` = 0,5 cae entre dos vistas de entrenamiento.
fn orbit(per_ring: usize, shift: f32, dist: f32) -> Vec<Mat4> {
    let ring = |el: f32| (0..per_ring).map(move |i| {
        let az = (i as f32 + el + shift) / per_ring as f32 * std::f32::consts::TAU;
        look_at_cv(Vec3::new(az.cos() * el.cos(), el.sin(), az.sin() * el.cos()) * dist)
    });
    [-0.5, 0.1, 0.7].into_iter().flat_map(ring).collect()
}

/// Defectos del LiDAR medidos en ARKitScenes (ml/escdepth/validar_lidar.py): menos resolución que la foto,
/// bordes redondeados, un desplazamiento por fotograma (σ 8,5 mm) y un error suave por zonas (0,5 %).
/// Sin el sesgo común de ~2 cm, que no se sabe si tiene el iPhone.
fn degrade(depth: &[f32], frame: usize) -> (Vec<f32>, usize, usize) {
    let (w, h) = (W / 2, H / 2);
    let rnd = |i: usize| {
        let x = ((frame * 131 + i * 17 + 7) as f32 * 12.9898).sin() * 43758.547;
        x - x.floor() - 0.5
    };
    let offset = 0.0085 * (0..12).map(rnd).sum::<f32>(); // suma de 12 uniformes: normal de σ = 1
    let waves: Vec<[f32; 3]> = (0..6).map(|j| [rnd(20 + j) * 20.0, rnd(40 + j) * 20.0, rnd(60 + j) * 6.283]).collect();
    let mut out = vec![0.0; w * h];
    for y in 0..h {
        for x in 0..w {
            let z = depth[y * 2 * W + x * 2];
            let (mut sum, mut n) = (0.0, 0);
            for v in (y * 2).saturating_sub(4)..(y * 2 + 6).min(H) {
                for u in (x * 2).saturating_sub(4)..(x * 2 + 6).min(W) {
                    // Solo la misma superficie: mezclar la esfera con la pared crea un velo que el LiDAR real no da.
                    if depth[v * W + u] > 0.0 && (depth[v * W + u] - z).abs() < 0.05 * z {
                        sum += depth[v * W + u];
                        n += 1;
                    }
                }
            }
            if z > 0.0 {
                let (a, b) = (x as f32 / w as f32, y as f32 / h as f32);
                let field = waves.iter().map(|q| (q[0] * a + q[1] * b + q[2]).sin()).sum::<f32>() / 3f32.sqrt();
                out[y * w + x] = sum / n as f32 * (1.0 + 0.005 * field) + offset;
            }
        }
    }
    (out, w, h)
}

struct Scene {
    root: PathBuf,
    ds: PathBuf,
    k: Intrinsics,
    vol: TsdfVolume,
    lidar: PointCloud,
}

/// Escaneo simulado: dataset de entrenamiento, vistas de prueba (`prueba/`) y al doble de cerca que las fotos (`cerca/`), TSDF y semilla.
/// Vídeo corto de frente: un barrido de `arc` grados con `n` fotos, subiendo y bajando un poco.
fn sweep(n: usize, arc: f32, shift: f32, dist: f32) -> Vec<Mat4> {
    (0..n).map(|i| {
        let t = (i as f32 + shift) / n as f32;
        let (az, el) = ((t - 0.5) * arc.to_radians(), 0.2 + 0.2 * (t * std::f32::consts::TAU).sin());
        look_at_cv(Vec3::new(az.cos() * el.cos(), el.sin(), az.sin() * el.cos()) * dist)
    }).collect()
}

/// Deriva suave a lo largo del recorrido (t de 0 a 1): valor cuadrático medio de `mm` y `deg` en total.
fn drift(cam: Mat4, t: f32, mm: f32, deg: f32, seed: u32) -> Mat4 {
    let wave = |j: u32| {
        let r = |n: u32| (((seed * 97 + j * 13 + n * 5 + 3) as f32 * 12.9898).sin() * 43758.547).rem_euclid(1.0);
        ((0.4 + 1.2 * r(1)) * t * std::f32::consts::TAU + r(2) * std::f32::consts::TAU).sin() * (2.0f32 / 3.0).sqrt()
    };
    let (dt, dr) = (Vec3::new(wave(0), wave(1), wave(2)) * mm * 1e-3, Vec3::new(wave(3), wave(4), wave(5)) * deg.to_radians());
    let (_, q, c) = cam.to_scale_rotation_translation();
    Mat4::from_rotation_translation(Quat::from_scaled_axis(dr) * q, c + dt)
}

/// Movimiento rígido que mejor lleva unas cámaras a otras, y lo que queda después (mm y grados de media).
fn rigid(from: &[Mat4], to: &[Mat4]) -> (Mat4, f32, f32) {
    let quat = |m: &Mat4| Quat::from_mat4(m).normalize();
    let mut q = glam::Vec4::ZERO;
    for (a, b) in from.iter().zip(to) {
        let d = quat(b) * quat(a).inverse();
        q += glam::Vec4::from(if d.w < 0.0 { -d } else { d });
    }
    let q = Quat::from_vec4(q).normalize();
    let mean = |v: &[Mat4]| v.iter().map(|m| m.w_axis.truncate()).sum::<Vec3>() / v.len() as f32;
    let g = Mat4::from_rotation_translation(q, mean(to) - q * mean(from));
    let n = from.len() as f32;
    let mm = from.iter().zip(to).map(|(a, b)| (g * *a).w_axis.truncate().distance(b.w_axis.truncate())).sum::<f32>() * 1e3 / n;
    let deg = from.iter().zip(to).map(|(a, b)| quat(&(g * *a)).angle_between(quat(b))).sum::<f32>().to_degrees() / n;
    (g, mm, deg)
}

/// Sustituye las poses de images.txt (cámara → mundo).
fn write_poses(ds: &Path, cams: &[Mat4]) {
    let mut out = String::new();
    for (i, cam) in cams.iter().enumerate() {
        let w2c = cam.inverse();
        let (q, t, id) = (Quat::from_mat4(&w2c).normalize(), w2c.w_axis, i + 1);
        writeln!(out, "{id} {} {} {} {} {} {} {} {id} {id:05}.png\n", q.w, q.x, q.y, q.z, t.x, t.y, t.z).unwrap();
    }
    std::fs::write(ds.join("sparse/0/images.txt"), out).unwrap();
}

/// DERIVA=1 (o la semilla): poses de entrenamiento con deriva; ALINEAR=1: corregidas con las fotos. Las vistas de
/// prueba se recolocan con el movimiento rígido común, porque todo el conjunto puede quedar desplazado.
fn drifted(root: &Path, truth: &[Mat4], used: &[Mat4], vol: &TsdfVolume) {
    let ds = root.join("dataset");
    let mut poses = used.to_vec();
    write_poses(&ds, &poses);
    let (_, mm, deg) = rigid(truth, &poses);
    println!("deriva tras recolocar: {mm:.2} mm, {deg:.3}°");
    if std::env::var("ALINEAR").is_ok_and(|v| v == "1") {
        let photos = escaner_core::colmap::read_photos(&ds).unwrap();
        let read = |i: usize| {
            let im = image::open(ds.join("images").join(&photos[i].name)).unwrap().to_rgb8();
            Ok(escaner_core::textura::Imagen { w: im.width() as usize, h: im.height() as usize, rgb: im.into_raw() })
        };
        let start = std::time::Instant::now();
        let fixed = escaner_core::textura::poses_alineadas(&extract_mesh(vol, 0.5), &photos, &read, &|_| true).unwrap();
        poses = fixed.iter().map(|p| {
            let mut m = Mat4::from_mat3(p.r);
            m.w_axis = p.t.extend(1.0);
            m.inverse()
        }).collect();
        write_poses(&ds, &poses);
        let (_, mm, deg) = rigid(truth, &poses);
        println!("alineadas, tras recolocar: {mm:.2} mm, {deg:.3}° ({:.1} s)", start.elapsed().as_secs_f32());
    }
    let (g, ..) = rigid(truth, &poses);
    for d in ["prueba", "cerca"] {
        let cams: Vec<Mat4> = escaner_core::colmap::read_photos(&root.join(d)).unwrap().iter().map(|p| g * p.cam_to_world).collect();
        write_poses(&root.join(d), &cams);
    }
}

/// BORROSO=1: las fotos del último tramo salen movidas (salvo una de cada 6). FALTAN=1: no hay fotos del último tercio.
fn spoil(ds: &Path, n: usize) {
    if std::env::var("BORROSO").is_ok() {
        for i in (n * 6 / 10..n * 9 / 10).filter(|i| i % 6 != 0) {
            let path = ds.join(format!("images/{:05}.png", i + 1));
            image::imageops::blur(&image::open(&path).unwrap().to_rgb8(), W as f32 / 80.0).save(path).unwrap();
        }
    }
    if std::env::var("FALTAN").is_ok() {
        let path = ds.join("sparse/0/images.txt");
        let text = std::fs::read_to_string(&path).unwrap();
        std::fs::write(path, text.split("\n\n").take(n * 2 / 3).map(|l| format!("{l}\n\n")).collect::<String>()).unwrap();
    }
}

/// `video`: (fotos, grados) de un barrido frontal en vez de la vuelta completa.
fn scene(root: PathBuf, fondo: Fondo, real_lidar: bool, video: Option<(usize, f32)>) -> Scene {
    let path = |per_ring: usize, shift: f32, dist: f32| match video {
        None => orbit(per_ring, shift, dist),
        Some((n, arc)) => sweep(if shift == 0.0 { n } else { 12 }, arc, shift, dist),
    };
    let k = Intrinsics { fx: 140.0, fy: 140.0, cx: W as f32 / 2.0, cy: H as f32 / 2.0 };
    let _ = std::fs::remove_dir_all(&root);
    let ds = root.join("dataset");
    // SEMILLA=app|distancia: malla y semilla del escaneo rápido (vóxel de 5 mm; 8 mm fijos, o INICIO=4 mm y luego según la distancia),
    // agrandadas para que ocupen aquí los mismos píxeles que en la app (focal de 420 px en vez de 720).
    const RAPIDO: f32 = 720.0 / 420.0;
    let rapido = std::env::var("SEMILLA").ok();
    let mut vol = TsdfVolume::new(TsdfParams { voxel_size: if rapido.is_some() { 0.005 * RAPIDO } else { 0.01 }, truncation: 0.04, ..Default::default() });
    let mut frame = 0;
    let truth = path(12, 0.0, 1.1);
    let seed: u32 = std::env::var("DERIVA").map_or(0, |v| v.parse().unwrap());
    let used: Vec<Mat4> = truth.iter().enumerate()
        .map(|(i, c)| if seed == 0 { *c } else { drift(*c, i as f32 / truth.len() as f32, 3.0, 0.1, seed) }).collect();
    write_views(&ds, &truth, k, fondo, |_, depth, bgra| {
        let cam = used[frame]; // ARKit también da estas poses a la fusión
        let (depth, w, h) = if real_lidar { degrade(depth, frame) } else { (depth.to_vec(), W, H) };
        frame += 1;
        vol.integrate(&DepthFrame {
            depth: &depth, width: w, height: h, stride: w, confidence: None, min_confidence: 0,
            intrinsics: k.scaled(w as f32 / W as f32, h as f32 / H as f32), cam_to_world: cam,
            color: Some(ColorImage::Bgra8 { data: bgra, stride: W * 4, width: W, height: H }),
        });
    });
    write_views(&root.join("prueba"), &path(4, 0.5, 1.1), k, fondo, |_, _, _| ());
    write_views(&root.join("cerca"), &path(4, 0.5, 0.6), k, fondo, |_, _, _| ());
    drifted(&root, &truth, &used, &vol);
    spoil(&ds, truth.len());
    let lidar = PointCloud::from_mesh(&extract_mesh(&vol, 0.05));
    lidar.write_ply(root.join("puntos.ply")).unwrap();
    // Las paredes se ven de 3 a 4 veces más lejos: semilla más separada, unos 2 píxeles como en la esfera.
    let part = |keep: &dyn Fn(Vec3) -> bool, voxel: f32| {
        let ids: Vec<usize> = (0..lidar.len()).filter(|i| keep(lidar.positions[*i])).collect();
        PointCloud {
            positions: ids.iter().map(|i| lidar.positions[*i]).collect(),
            normals: ids.iter().map(|i| lidar.normals[*i]).collect(),
            colors: ids.iter().map(|i| lidar.colors[*i]).collect(),
        }.voxel_downsample(voxel)
    };
    let (mut seed, walls) = (part(&|p| p.length() < 2.0 * R, 0.015), part(&|p| p.length() >= 2.0 * R, 0.045));
    seed.positions.extend(walls.positions);
    seed.normals.extend(walls.normals);
    seed.colors.extend(walls.colors);
    if let Some(r) = &rapido {
        seed = lidar.remove_statistical_outliers(16, 2.0).voxel_downsample(if r == "app" { 0.008 } else { std::env::var("INICIO").map_or(0.004, |v| v.parse::<f32>().unwrap() / 1000.0) } * RAPIDO);
    }
    // HUECO=1: la semilla no cubre un trozo de la cara visible de la esfera ni otro de la pared del fondo.
    if std::env::var("HUECO").is_ok() {
        let gone = |p: &Vec3| p.distance(Vec3::new(0.95, 0.3, 0.1).normalize() * R) < 0.12 || p.distance(Vec3::new(-*ROOM, 0.2, 0.7)) < 0.4;
        let keep: Vec<usize> = (0..seed.len()).filter(|i| !gone(&seed.positions[*i])).collect();
        seed = PointCloud {
            positions: keep.iter().map(|i| seed.positions[*i]).collect(),
            normals: keep.iter().map(|i| seed.normals[*i]).collect(),
            colors: keep.iter().map(|i| seed.colors[*i]).collect(),
        };
    }
    seed.write_gaussian_init_ply(ds.join("init.ply"), 0.6).unwrap();
    vol.save(&root.join("tsdf.bin")).unwrap();
    println!("init: {} gaussianas desde {} puntos LiDAR", PlyVertices::read(ds.join("init.ply")).unwrap().count, lidar.len());
    Scene { root, ds, k, vol, lidar }
}

#[test]
fn lidar_to_trained_gaussian_splat() {
    let Scene { root, ds, k, vol, lidar } = scene(std::env::temp_dir().join("escaner_splat_pipeline"), Fondo::Negro, false, None);
    let mesh = extract_mesh(&vol, 0.05);
    let error = |m: &escaner_core::mesh::Mesh| m.positions.iter().map(|p| (Vec3::from(*p).length() - R).abs()).sum::<f32>() / m.positions.len() as f32;
    let mut out = std::path::PathBuf::new();
    let mut errors = Vec::new();
    for guided in [false, true] {
        let mut opts = TrainOptions::preset(0, root.join(if guided { "exports_guia" } else { "exports" }));
        opts.total_steps = std::env::var("PASOS").map_or(300, |p| p.parse().unwrap());
        opts.max_resolution = 160;
        // En la app es 200; con pocos pasos hace falta densificar antes para ejercitar ese código.
        opts.refine_every = if opts.total_steps < 2000 { 100 } else { 200 };
        opts.surface_tsdf = guided.then(|| root.join("tsdf.bin"));
        let mut last = Default::default();
        out = train(&ds, &opts, &AtomicBool::new(false), &AtomicBool::new(false), |p| last = p).expect("entrenamiento");
        println!("guía {guided}: {last:?}");
        assert_eq!(last.stage, 5);
        // Error de la superficie de los splats donde hay esfera (el fondo negro no tiene geometría real).
        let (mut e, mut inside, mut hits) = (Vec::new(), 0usize, 0usize);
        escaner_core::splat_geometry::render_depths(&ds, &out, 3.0, 12, |v, w, h, depth| {
            assert_eq!((w, h), (W, H));
            let truth = render(v.cam_to_world, k, Fondo::Negro).0;
            inside += truth.iter().filter(|t| **t > 0.0).count();
            for (d, t) in depth.iter().zip(&truth).filter(|(d, t)| **d > 0.0 && **t > 0.0) {
                e.push((d - t).abs());
                hits += 1;
            }
        }).unwrap();
        e.sort_by(f32::total_cmp);
        let mean = e.iter().sum::<f32>() / e.len() as f32;
        println!("guía {guided}: profundidad de los splats {:.2} mm de media, mediana {:.2}, p95 {:.2}, cobertura {:.0} %",
            mean * 1e3, e[e.len() / 2] * 1e3, e[e.len() * 95 / 100] * 1e3, 100.0 * hits as f32 / inside as f32);
        println!("guía {guided}: PSNR {:.2} dB", escaner_core::splat_geometry::psnr(&ds, &out, 12).unwrap());
        errors.push(mean);
    }
    println!("malla LiDAR: {:.2} mm", error(&mesh) * 1e3);
    // Con tan pocos pasos la guía ni gana ni pierde (ver docs/ARQUITECTURA.md); aquí se comprueba que la
    // superficie que se lee de los splats es la de verdad. Comparación larga: PASOS=3000.
    if std::env::var("PASOS").is_err() {
        assert!(errors.iter().all(|e| *e < 0.010), "{errors:?}");
    }

    let trained = PlyVertices::read(&out).unwrap();
    assert!(trained.count > 0);
    let opts = PruneOptions { max_distance: 0.03, ..Default::default() };
    let (keep, st) = prune_with_surface(&trained, &lidar.positions, opts).unwrap();
    println!("poda: {st:?}");
    let pruned = trained.select(&keep);
    pruned.write(root.join("splat_podado.ply")).unwrap();
    let rs = RenderSplats::from_ply(&pruned).unwrap();
    assert_eq!(rs.positions.len(), keep.len());
    // Las gaussianas conservadas deben estar cerca de la superficie real de la esfera.
    let mean_err: f32 = rs.positions.iter().map(|p| (Vec3::from(*p).length() - R).abs()).sum::<f32>() / rs.positions.len() as f32;
    println!("error medio de los centros respecto a la esfera: {:.2} mm", mean_err * 1e3);
    assert!(mean_err < 0.02);
}

/// Zonas malas según las fotos de entrenamiento, y su error de verdad en vistas nuevas sin estropear.
fn print_zones(ds: &Path, test: &Path, ply: &Path) {
    use escaner_core::zonas_error::{samples, zones};
    let mean = |v: &[f32]| v.iter().sum::<f32>() / v.len() as f32;
    let start = std::time::Instant::now();
    let (seen, edge) = samples(ds, ply).unwrap();
    let found = zones(&seen, edge);
    println!("zonas en {:.1} s, vóxel de {:.0} mm", start.elapsed().as_secs_f32(), edge * 1e3);
    let (truth, _) = samples(test, ply).unwrap();
    println!("  error medio en vistas nuevas: {:.3}", mean(&truth.iter().map(|s| s.error).collect::<Vec<_>>()));
    for z in &found {
        let c = Vec3::from(z.zone.center);
        let there: Vec<f32> = truth.iter().filter(|s| s.p.distance(c) < 0.5 * z.zone.size).map(|s| s.error).collect();
        println!("  zona {c:.2} de {:.0} cm, error {:.3}, desde {:.2}: en vistas nuevas {:.3} ({} puntos)",
            z.zone.size * 100.0, z.error, Vec3::from(z.zone.eye), mean(&there), there.len());
    }
    for z in zones(&truth, edge) {
        println!("  de verdad: {:.2} de {:.0} cm, error {:.3}", Vec3::from(z.zone.center), z.zone.size * 100.0, z.error);
    }
}

/// CARPETA = lo que deja `evolucion` con GUARDAR=1: repite solo la búsqueda de zonas.
#[test]
#[ignore = "necesita un entrenamiento guardado"]
fn zonas_de_carpeta() {
    let root = PathBuf::from(std::env::var("CARPETA").unwrap());
    let ply = std::fs::read_dir(root.join("exports")).unwrap().map(|e| e.unwrap().path()).max().unwrap();
    print_zones(&root.join("dataset"), &root.join("prueba"), &ply);
    // Lo mismo por la función de C.
    unsafe extern "C" {
        fn esc_splat_error_zones(ds: *const std::ffi::c_char, ply: *const std::ffi::c_char, out: *mut escaner_core::que_falta::Zone, errors: *mut f32) -> i32;
    }
    let c = |p: &Path| std::ffi::CString::new(p.to_str().unwrap()).unwrap();
    let mut out = std::mem::MaybeUninit::<[escaner_core::que_falta::Zone; 5]>::uninit();
    let mut errors = [0f32; 5];
    let n = unsafe { esc_splat_error_zones(c(&root.join("dataset")).as_ptr(), c(&ply).as_ptr(), out.as_mut_ptr().cast(), errors.as_mut_ptr()) };
    println!("por C: {n} zonas, errores {errors:?}");
    assert!((0..=5).contains(&n) && errors.iter().take(n as usize).all(|e| *e > 0.0));
    assert_eq!(unsafe { esc_splat_error_zones(c(Path::new("/no")).as_ptr(), c(&ply).as_ptr(), out.as_mut_ptr().cast(), std::ptr::null_mut()) }, -1);
}

/// Banco de pruebas: evolución de un entrenamiento, medida en vistas que no se usan para entrenar.
/// ESCENA=negro|habitacion PASOS=3000 GUIA=0|1 cargo test --release --features splat --test splat_pipeline -- --ignored --nocapture
/// CADA = pasos entre medidas, REFINAR = pasos entre densificaciones, DESDE = primer paso que se mide, GUARDAR=1 no borra nada, MALLA=1 mide también las mallas,
/// LIDAR=real añade los defectos medidos en ARKitScenes.
#[test]
#[ignore = "tarda minutos; es para comparar configuraciones"]
fn evolucion() {
    let var = |n: &str, d: &str| std::env::var(n).unwrap_or_else(|_| d.to_owned());
    let fondo = if var("ESCENA", "habitacion") == "negro" { Fondo::Negro } else { Fondo::Habitacion };
    let (steps, guided): (u32, bool) = (var("PASOS", "1200").parse().unwrap(), var("GUIA", "0") == "1");
    // ARCO=100 FOTOS=30: vídeo corto de frente.
    let video = std::env::var("ARCO").ok().map(|a| (var("FOTOS", "30").parse().unwrap(), a.parse().unwrap()));
    let Scene { root, ds, k, vol, .. } = scene(std::env::temp_dir().join(format!("escaner_evolucion_{}", std::process::id())), fondo, var("LIDAR", "perfecto") == "real", video);
    let mut opts = TrainOptions::preset(0, root.join("exports"));
    (opts.total_steps, opts.max_resolution, opts.export_every) = (steps, 160, var("CADA", "300").parse().unwrap());
    opts.refine_every = var("REFINAR", "200").parse().unwrap();
    opts.surface_tsdf = guided.then(|| root.join("tsdf.bin"));
    opts.seed_pixels = if std::env::var("SEMILLA").is_ok_and(|v| v == "distancia") { var("PIXELES", "4").parse().unwrap() } else { 0.0 };
    let start = std::time::SystemTime::now();
    let mut last = Default::default();
    train(&ds, &opts, &AtomicBool::new(false), &AtomicBool::new(false), |p| last = p).expect("entrenamiento");
    println!("{fondo:?} guía {guided}: {last:?}");
    println!("  ply | n | tiempo | opacidad p10/p50/p90 | capa visible: media, p10 | esfera: media/mediana/p95 mm, cobertura % | fondo: media mm, % | PSNR entr./prueba/cerca");
    let test = root.join("prueba");
    let mut plys: Vec<_> = std::fs::read_dir(&opts.export_dir).unwrap().map(|e| e.unwrap().path()).collect();
    let from: u32 = var("DESDE", "0").parse().unwrap();
    plys.retain(|p| p.file_stem().unwrap().to_string_lossy().trim_start_matches("splat_").parse::<u32>().unwrap() >= from);
    plys.push(ds.join("init.ply"));
    plys.sort_by_key(|p| (!p.ends_with("init.ply"), p.clone()));
    let views: std::collections::HashMap<_, _> = escaner_core::colmap::read_photos(&test).unwrap().into_iter()
        .map(|p| (p.name.clone(), render(p.cam_to_world, k, fondo).0)).collect();
    let near = |t: f32| t > 0.0 && t < 1.12; // la esfera; las paredes quedan más lejos
    let pct = |v: &mut Vec<f32>, q: f32| { v.sort_by(f32::total_cmp); if v.is_empty() { f32::NAN } else { v[((v.len() - 1) as f32 * q) as usize] } };
    let mean = |v: &[f32]| v.iter().sum::<f32>() / v.len() as f32;
    if var("MALLA", "0") == "1" {
        // Distancia de cada vértice a la superficie exacta, y parte de la esfera que cubre la malla.
        let report = |name: &str, m: &escaner_core::mesh::Mesh| {
            let (mut ball, mut wall) = (Vec::new(), Vec::new());
            let mut cells = std::collections::HashSet::new();
            for p in m.positions.iter().map(|p| Vec3::from(*p)) {
                if p.length() < 2.0 * R {
                    ball.push((p.length() - R).abs() * 1e3);
                    let d = p.normalize();
                    cells.insert(((d.y * 10.0).floor() as i32, (d.z.atan2(d.x) * 5.0).floor() as i32));
                } else {
                    wall.push((p.abs().max_element() - *ROOM).abs() * 1e3);
                }
            }
            println!("  malla {name}: esfera {:.2}/{:.2}/{:.2} mm (media/mediana/p95, {} vértices, {} sectores) | pared {:.2}/{:.2}/{:.2} ({})",
                mean(&ball), pct(&mut ball, 0.5), pct(&mut ball, 0.95), ball.len(), cells.len(),
                mean(&wall), pct(&mut wall, 0.5), pct(&mut wall, 0.95), wall.len());
        };
        report("TSDF LiDAR", &extract_mesh(&vol, 0.05));
        for ply in plys.iter().filter(|p| !p.ends_with("init.ply")) {
            match escaner_core::splat_geometry::mesh_from_splats(&ds, ply, 0.005, 5.0, 99) {
                Ok(m) => report(&ply.file_stem().unwrap().to_string_lossy(), &m),
                Err(e) => println!("  malla {}: {e}", ply.display()),
            }
        }
    }
    if var("ZONAS", "0") == "1" {
        print_zones(&ds, &test, plys.last().unwrap());
    }
    for ply in plys {
        let p = PlyVertices::read(&ply).unwrap();
        let mut op: Vec<f32> = p.column("opacity").unwrap().into_iter().map(escaner_core::splat_ply::sigmoid).collect();
        let mut cover = Vec::new();
        escaner_core::splat_geometry::surface_cover(&test, &ply, 0.03, 99, |v, x, y| views[&v.name][y * W + x], |v, c| {
            cover.extend(c.iter().zip(&views[&v.name]).filter(|(_, t)| near(**t)).map(|(c, _)| *c));
        }).unwrap();
        let (mut e, mut bg, mut n, mut nb) = (Vec::new(), Vec::new(), 0, 0);
        escaner_core::splat_geometry::render_depths(&test, &ply, 6.0, 99, |v, _, _, d| {
            for (d, t) in d.iter().zip(&views[&v.name]).filter(|(_, t)| **t > 0.0) {
                let (err, count) = if near(*t) { (&mut e, &mut n) } else { (&mut bg, &mut nb) };
                *count += 1;
                if *d > 0.0 { err.push((d - t).abs() * 1e3) }
            }
        }).unwrap();
        let psnr = |d: &Path| escaner_core::splat_geometry::psnr(d, &ply, 12).unwrap();
        let secs = std::fs::metadata(&ply).unwrap().modified().unwrap().duration_since(start).map_or(0.0, |d| d.as_secs_f32());
        println!("  {} | {} | {secs:.0} s | {:.2}/{:.2}/{:.2} | {:.3} {:.3} | {:.1}/{:.1}/{:.1} {:.0} | {:.1} {:.0} | {:.2}/{:.2}/{:.2}",
            ply.file_stem().unwrap().to_string_lossy(), p.count, pct(&mut op, 0.1), pct(&mut op, 0.5), pct(&mut op, 0.9),
            mean(&cover), pct(&mut cover, 0.1), mean(&e), pct(&mut e, 0.5), pct(&mut e, 0.95), 100.0 * e.len() as f32 / n as f32,
            mean(&bg), 100.0 * bg.len() as f32 / nb.max(1) as f32, psnr(&ds), psnr(&test), psnr(&root.join("cerca")));
    }
    if std::env::var("GUARDAR").is_ok() {
        println!("resultados en {}", root.display());
    } else {
        let _ = std::fs::remove_dir_all(&root);
    }
}
