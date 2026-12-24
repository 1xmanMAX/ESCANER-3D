//! Escaneo sintético de una esfera: verifica precisión de la fusión y de la malla.

use escaner_core::camera::{ColorImage, Intrinsics};
use escaner_core::pointcloud::PointCloud;
use escaner_core::surface_nets::extract_mesh;
use escaner_core::tsdf::{DepthFrame, TsdfParams, TsdfVolume};
use glam::{Mat4, Vec3, Vec4};

const R: f32 = 0.3;
const W: usize = 256;
const H: usize = 192;

fn look_at_cv(pos: Vec3, target: Vec3) -> Mat4 {
    let z = (target - pos).normalize();
    let up = if z.y.abs() > 0.99 { Vec3::Z } else { -Vec3::Y };
    let x = up.cross(z).normalize(); // up = "abajo" (y de OpenCV)
    let y = z.cross(x);
    Mat4::from_cols(x.extend(0.0), y.extend(0.0), z.extend(0.0), pos.extend(1.0))
}

fn render(cam: Mat4, k: Intrinsics) -> Vec<f32> {
    let o = cam.w_axis.truncate();
    let mut d = vec![0f32; W * H];
    for v in 0..H {
        for u in 0..W {
            let dc = Vec3::new((u as f32 + 0.5 - k.cx) / k.fx, (v as f32 + 0.5 - k.cy) / k.fy, 1.0);
            let dw = (cam * Vec4::new(dc.x, dc.y, dc.z, 0.0)).truncate();
            let (a, b, c) = (dw.dot(dw), 2.0 * o.dot(dw), o.dot(o) - R * R);
            let disc = b * b - 4.0 * a * c;
            if disc >= 0.0 {
                d[v * W + u] = (-b - disc.sqrt()) / (2.0 * a);
            }
        }
    }
    d
}

#[test]
fn color_not_biased_by_colorless_frames() {
    let k = Intrinsics { fx: 212.0, fy: 212.0, cx: 128.0, cy: 96.0 };
    let mut vol = TsdfVolume::new(TsdfParams { voxel_size: 0.01, truncation: 0.04, ..Default::default() });
    let cam = look_at_cv(Vec3::new(0.0, 0.0, 1.0), Vec3::ZERO);
    let depth = render(cam, k);
    let red: Vec<u8> = (0..W * H).flat_map(|_| [0u8, 0, 255, 255]).collect();
    for color in [false, true] {
        vol.integrate(&DepthFrame {
            depth: &depth, width: W, height: H, stride: W, confidence: None, min_confidence: 0,
            intrinsics: k, cam_to_world: cam,
            color: color.then_some(ColorImage::Bgra8 { data: &red, stride: W * 4, width: W, height: H }),
        });
    }
    let mesh = extract_mesh(&vol, 0.05);
    let mean_r = mesh.colors.iter().map(|c| c[0] as f32).sum::<f32>() / mesh.vertex_count() as f32;
    assert!(mean_r > 240.0, "color oscurecido: rojo medio {mean_r}");
}

/// La corrección del LiDAR aleja la superficie de la cámara exactamente lo indicado.
#[test]
fn depth_offset_moves_the_surface() {
    let k = Intrinsics { fx: 212.0, fy: 212.0, cx: 128.0, cy: 96.0 };
    let depth = vec![1.0f32; W * H];
    for offset in [0.0f32, 0.02] {
        let mut vol = TsdfVolume::new(TsdfParams { voxel_size: 0.01, truncation: 0.04, ..Default::default() });
        vol.depth_offset = offset;
        vol.integrate(&DepthFrame {
            depth: &depth, width: W, height: H, stride: W, confidence: None, min_confidence: 0,
            intrinsics: k, cam_to_world: Mat4::IDENTITY, color: None,
        });
        let m = extract_mesh(&vol, 0.05);
        let z = m.positions.iter().map(|p| p[2]).sum::<f32>() / m.vertex_count() as f32;
        assert!((z - 1.0 - offset).abs() < 5e-4, "{z}");
    }
}

#[test]
fn tsdf_save_load_roundtrip() {
    let vol = scan(0.01);
    let path = std::env::temp_dir().join("escaner_seccion.tsdf");
    vol.save(&path).unwrap();
    let back = TsdfVolume::load(&path).unwrap();
    let (a, b) = (extract_mesh(&vol, 0.05), extract_mesh(&back, 0.05));
    assert_eq!(a.positions, b.positions);
    assert_eq!(a.colors, b.colors);
    assert_eq!(back.frames_integrated, vol.frames_integrated);
    let _ = std::fs::remove_file(path);
}

#[test]
fn raycast_matches_true_surface() {
    let vol = scan(0.01);
    let k = Intrinsics { fx: 212.0, fy: 212.0, cx: 128.0, cy: 96.0 };
    // Cámara en un ángulo que no se usó para escanear.
    let cam = look_at_cv(Vec3::new(0.55, 0.35, 0.78), Vec3::ZERO);
    let truth = render(cam, k);
    let t0 = std::time::Instant::now();
    let view = escaner_core::raycast::raycast(&vol, k, cam, W, H, 0.05);
    let ms = t0.elapsed().as_secs_f32() * 1e3;
    let (mut err, mut angle, mut n) = (0.0, 0.0, 0);
    let w2c = cam.inverse();
    for i in 0..W * H {
        if view.depth[i] > 0.0 {
            assert!(truth[i] > 0.0, "superficie inventada en {i}");
            err += (view.depth[i] - truth[i]).abs();
            let dc = Vec3::new(((i % W) as f32 + 0.5 - k.cx) / k.fx, ((i / W) as f32 + 0.5 - k.cy) / k.fy, 1.0) * truth[i];
            let want = w2c.transform_vector3(cam.transform_point3(dc) / R);
            angle += Vec3::from_slice(&view.normal[i * 3..]).dot(want).clamp(-1.0, 1.0).acos().to_degrees();
            n += 1;
        }
    }
    let hits = truth.iter().filter(|d| **d > 0.0).count();
    println!("raycast: {n}/{hits} píxeles, {:.2} mm, {:.2}°, {ms:.1} ms", err / n as f32 * 1e3, angle / n as f32);
    assert!(n as f32 > 0.75 * hits as f32 && err / (n as f32) < 0.001 && angle / (n as f32) < 3.0);
}

/// Dos secciones de la misma esfera en marcos distintos se funden en una sola superficie cerrada.
#[test]
fn fused_project_has_single_watertight_surface() {
    use escaner_core::project_fuse::{Part, fuse};
    let vol = scan(0.01);
    let path = std::env::temp_dir().join("escaner_fusion.tsdf");
    vol.save(&path).unwrap();
    let poses = [
        Mat4::from_rotation_translation(glam::Quat::from_euler(glam::EulerRot::YXZ, 0.6, 0.02, -0.01), Vec3::new(0.013, 0.021, -0.007)),
        Mat4::from_rotation_translation(glam::Quat::from_rotation_y(-0.35), Vec3::new(0.013, 0.021, -0.007)),
    ];
    let part = |t: Mat4| Part { path: path.clone(), transform: t, min: Vec3::splat(-0.32), max: Vec3::splat(0.32) };
    let mesh = fuse(&poses.map(part), vol.params, 0.25, 2, 0.05).unwrap();
    let centre = Vec3::new(0.013, 0.021, -0.007);
    let errs: Vec<f32> = mesh.positions.iter().map(|p| ((Vec3::from(*p) - centre).length() - R).abs()).collect();
    let mean = errs.iter().sum::<f32>() / errs.len() as f32;
    let max = errs.iter().cloned().fold(0.0, f32::max);
    // Cerrada: cada arista la comparten exactamente dos triángulos (con teselas de 25 cm soldadas).
    let mut edges = std::collections::HashMap::new();
    for t in mesh.indices.chunks_exact(3) {
        for (a, b) in [(t[0], t[1]), (t[1], t[2]), (t[2], t[0])] {
            *edges.entry((a.min(b), a.max(b))).or_insert(0) += 1;
        }
    }
    let open = edges.values().filter(|&&n| n == 1).count();
    println!("fusión: {} vértices, error medio {:.2} mm, máx {:.2} mm, aristas abiertas {open}", errs.len(), mean * 1e3, max * 1e3);
    assert!(mean < 0.001 && max < 0.005, "{mean} {max}");
    assert_eq!(open, 0);
    // Una sola capa: el nº de vértices es el de una esfera, no el de dos.
    assert!(errs.len() < 20_000, "{}", errs.len());
    let _ = std::fs::remove_file(path);
}

fn scan(voxel: f32) -> TsdfVolume {
    let k = Intrinsics { fx: 212.0, fy: 212.0, cx: 128.0, cy: 96.0 };
    let mut vol = TsdfVolume::new(TsdfParams { voxel_size: voxel, truncation: 4.0 * voxel, ..Default::default() });
    let red: Vec<u8> = (0..W * H).flat_map(|_| [0u8, 0, 255, 255]).collect();
    for el in [-0.6f32, 0.0, 0.6] {
        for i in 0..16 {
            let az = i as f32 / 16.0 * std::f32::consts::TAU;
            let pos = Vec3::new(az.cos() * el.cos(), el.sin(), az.sin() * el.cos()) * 1.0;
            let cam = look_at_cv(pos, Vec3::ZERO);
            let depth = render(cam, k);
            vol.integrate(&DepthFrame {
                depth: &depth,
                width: W,
                height: H,
                stride: W,
                confidence: None,
                min_confidence: 0,
                intrinsics: k,
                cam_to_world: cam,
                color: Some(ColorImage::Bgra8 { data: &red, stride: W * 4, width: W, height: H }),
            });
        }
    }
    vol
}

#[test]
fn sphere_reconstruction_is_accurate() {
    let voxel = 0.01;
    let vol = scan(voxel);
    let mesh = extract_mesh(&vol, 0.05);
    assert!(mesh.triangle_count() > 2000, "pocos triángulos: {}", mesh.triangle_count());

    let mut max_err = 0f32;
    let mut sum_err = 0f32;
    for p in &mesh.positions {
        let e = (Vec3::from(*p).length() - R).abs();
        max_err = max_err.max(e);
        sum_err += e;
    }
    let mean_err = sum_err / mesh.vertex_count() as f32;
    println!("vértices {} tri {} error medio {:.2} mm, máx {:.2} mm",
        mesh.vertex_count(), mesh.triangle_count(), mean_err * 1e3, max_err * 1e3);
    assert!(mean_err < 0.15 * voxel, "error medio {mean_err}");
    assert!(max_err < 0.75 * voxel, "error máx {max_err}");

    // Orientación: triángulos y normales hacia fuera.
    let mut outward = 0;
    for t in mesh.indices.chunks_exact(3) {
        let [a, b, c] = [t[0], t[1], t[2]].map(|i| Vec3::from(mesh.positions[i as usize]));
        if (b - a).cross(c - a).dot(a + b + c) > 0.0 {
            outward += 1;
        }
    }
    assert!(outward as f32 > 0.99 * mesh.triangle_count() as f32, "winding {outward}/{}", mesh.triangle_count());
    for (p, n) in mesh.positions.iter().zip(&mesh.normals) {
        assert!(Vec3::from(*n).dot(Vec3::from(*p).normalize()) > 0.8);
    }
    // Color fusionado (rojo puro).
    let red = mesh.colors.iter().filter(|c| c[0] > 200 && c[1] < 30 && c[2] < 30).count();
    assert!(red as f32 > 0.95 * mesh.vertex_count() as f32);

    // Exportaciones.
    let dir = std::env::temp_dir().join("escaner_test");
    std::fs::create_dir_all(&dir).unwrap();
    let mut m2 = mesh.clone();
    m2.taubin_smooth(5, 0.5, -0.53);
    m2.write_ply(dir.join("sphere.ply")).unwrap();
    let back = escaner_core::mesh::Mesh::read_ply(dir.join("sphere.ply")).unwrap();
    assert!(back.positions == m2.positions && back.indices == m2.indices && back.colors == m2.colors);
    m2.write_obj(dir.join("sphere.obj")).unwrap();
    assert!(escaner_core::mesh::Mesh::read_ply(dir.join("sphere.obj")).is_err());
    let pc = PointCloud::from_mesh(&mesh).remove_statistical_outliers(16, 2.0);
    pc.write_gaussian_init_ply(dir.join("sphere_gs.ply"), 0.1).unwrap();
    assert!(pc.len() > mesh.vertex_count() * 9 / 10);
}
