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

/// Esfera con textura de tablero de colores sobre fondo negro: (profundidad, BGRA).
fn render(cam: Mat4, k: Intrinsics) -> (Vec<f32>, Vec<u8>) {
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
            if disc >= 0.0 {
                let t = (-b - disc.sqrt()) / (2.0 * a);
                d[i] = t;
                let p = (o + dw * t).normalize();
                let lon = p.z.atan2(p.x);
                let lat = p.y.asin();
                let check = ((lon * 4.0).floor() as i32 + (lat * 4.0).floor() as i32).rem_euclid(2) == 0;
                let base = [(p.x * 0.5 + 0.5) * 255.0, (p.y * 0.5 + 0.5) * 255.0, (p.z * 0.5 + 0.5) * 255.0];
                let f = if check { 1.0 } else { 0.35 };
                c[i * 4] = (base[2] * f) as u8;
                c[i * 4 + 1] = (base[1] * f) as u8;
                c[i * 4 + 2] = (base[0] * f) as u8;
            }
        }
    }
    (d, c)
}

#[test]
fn lidar_to_trained_gaussian_splat() {
    let k = Intrinsics { fx: 140.0, fy: 140.0, cx: W as f32 / 2.0, cy: H as f32 / 2.0 };
    let root = std::env::temp_dir().join("escaner_splat_pipeline");
    let _ = std::fs::remove_dir_all(&root);
    let ds = root.join("dataset");
    let images = ds.join("images");
    let sparse = ds.join("sparse/0");
    std::fs::create_dir_all(&images).unwrap();
    std::fs::create_dir_all(&sparse).unwrap();

    let mut vol = TsdfVolume::new(TsdfParams { voxel_size: 0.01, truncation: 0.04, ..Default::default() });
    let mut cams = String::new();
    let mut imgs = String::new();
    let mut id = 1;
    for el in [-0.5f32, 0.1, 0.7] {
        for i in 0..12 {
            let az = (i as f32 + el) / 12.0 * std::f32::consts::TAU;
            let cam = look_at_cv(Vec3::new(az.cos() * el.cos(), el.sin(), az.sin() * el.cos()) * 1.1);
            let (depth, bgra) = render(cam, k);
            vol.integrate(&DepthFrame {
                depth: &depth, width: W, height: H, stride: W, confidence: None, min_confidence: 0,
                intrinsics: k, cam_to_world: cam,
                color: Some(ColorImage::Bgra8 { data: &bgra, stride: W * 4, width: W, height: H }),
            });
            let rgb: Vec<u8> = bgra.chunks_exact(4).flat_map(|p| [p[2], p[1], p[0]]).collect();
            let name = format!("{id:05}.png");
            image::save_buffer(images.join(&name), &rgb, W as u32, H as u32, image::ColorType::Rgb8).unwrap();
            let w2c = cam.inverse();
            let q = Quat::from_mat3(&Mat3::from_mat4(w2c));
            let t = w2c.w_axis;
            writeln!(cams, "{id} PINHOLE {W} {H} {} {} {} {}", k.fx, k.fy, k.cx, k.cy).unwrap();
            writeln!(imgs, "{id} {} {} {} {} {} {} {} {id} {name}\n", q.w, q.x, q.y, q.z, t.x, t.y, t.z).unwrap();
            id += 1;
        }
    }
    std::fs::write(sparse.join("cameras.txt"), cams).unwrap();
    std::fs::write(sparse.join("images.txt"), imgs).unwrap();
    std::fs::write(sparse.join("points3D.txt"), "").unwrap();

    let mesh = extract_mesh(&vol, 0.05);
    let lidar = PointCloud::from_mesh(&mesh);
    lidar.write_ply(root.join("puntos.ply")).unwrap();
    lidar.voxel_downsample(0.015).write_gaussian_init_ply(ds.join("init.ply"), 0.6).unwrap();
    let init = PlyVertices::read(ds.join("init.ply")).unwrap().count;
    println!("init: {init} gaussianas desde {} puntos LiDAR", lidar.len());

    vol.save(&root.join("tsdf.bin")).unwrap();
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
        out = train(&ds, &opts, &AtomicBool::new(false), |p| last = p).expect("entrenamiento");
        println!("guía {guided}: {last:?}");
        assert_eq!(last.stage, 5);
        // Error de la superficie de los splats donde hay esfera (el fondo negro no tiene geometría real).
        let (mut e, mut inside, mut hits) = (Vec::new(), 0usize, 0usize);
        escaner_core::splat_geometry::render_depths(&ds, &out, 3.0, 12, |v, w, h, depth| {
            assert_eq!((w, h), (W, H));
            let truth = render(v.cam_to_world, k).0;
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
