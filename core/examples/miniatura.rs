//! Cuánto tarda la miniatura por trozos frente a la completa, con muchos bloques ya reservados.
//!   cargo run --release --example miniatura
use escaner_core::{camera::Intrinsics, preview::preview, preview_groups::*, tsdf::*};
use glam::{Mat4, Vec3};
use std::time::Instant;

fn main() {
    let (w, h) = (256usize, 192usize);
    let k = Intrinsics { fx: 212.0, fy: 212.0, cx: 128.0, cy: 96.0 };
    // Una habitación con una columna, recorrida girando.
    let half = Vec3::new(2.6, 1.3, 2.2);
    let shot = |i: usize| {
        let eye = Vec3::new((i as f32 * 0.011).sin() * 1.2, 0.1, (i as f32 * 0.017).sin() * 0.9);
        let pose = Mat4::from_translation(eye) * Mat4::from_rotation_y(i as f32 * 0.035) * Mat4::from_rotation_x((i as f32 * 0.02).sin() * 0.7);
        let depth: Vec<f32> = (0..w * h).map(|j| {
            let d = pose.transform_vector3(k.unproject((j % w) as f32 + 0.5, (j / w) as f32 + 0.5, 1.0));
            ((half * d.signum() - eye) / d).min_element() * (1.0 + 0.002 * ((j * 7919 + i * 31) % 17) as f32 / 17.0)
        }).collect();
        (pose, depth)
    };
    for voxel in [0.02f32, 0.01] {
        let mut vol = TsdfVolume::new(TsdfParams { voxel_size: voxel, truncation: (4.0 * voxel).max(0.015), min_depth: 0.15, max_depth: 4.0, max_weight: 128.0 });
        let run = |vol: &mut TsdfVolume, i: usize| {
            let (pose, depth) = shot(i);
            vol.integrate(&DepthFrame { depth: &depth, width: w, height: h, stride: w, confidence: None, min_confidence: 0, intrinsics: k, cam_to_world: pose, color: None });
            pose
        };
        (0..400).for_each(|i| _ = run(&mut vol, i));
        let near = |p: Mat4| p.transform_point3(Vec3::new(0.0, 0.0, 1.5));
        let t = Instant::now();
        let full = preview(&vol, near(shot(400).0), 100.0, true, usize::MAX);
        println!("vóxel {} mm: {} bloques, {} triángulos; miniatura completa {:.1} ms", voxel * 1e3, vol.blocks.len(), full.triangle_count(), t.elapsed().as_secs_f64() * 1e3);
        for (max_triangles, max_groups, step) in [(0, 0, 5), (150_000, 0, 5), (150_000, 24, 5), (150_000, 24, 1), (150_000, 48, 1)] {
            let mut live = LivePreview::default();
            let mut o = Options { center: near(shot(400).0), max_triangles, max_groups: 0, quality: true, min_weight: 0.5 };
            let t = Instant::now();
            live.update(&vol, &o);
            let first = t.elapsed().as_secs_f64() * 1e3;
            o.max_groups = max_groups;
            let (mut ms, mut groups) = (Vec::new(), 0);
            // Una actualización cada `step` fotogramas nuevos, como en un escaneo en marcha.
            for n in 0..200 / step {
                for j in 0..step { o.center = near(run(&mut vol, 400 + n * step + j)); }
                let t = Instant::now();
                live.update(&vol, &o);
                ms.push(t.elapsed().as_secs_f64() * 1e3);
                groups += live.updated.len();
            }
            ms.sort_by(f64::total_cmp);
            println!("  límite {max_triangles:>6} triángulos, {max_groups:>2} grupos, cada {step} fotogramas: la primera {first:>5.1} ms; después mediana {:>5.1}, peor {:>5.1} ms; {:.0} grupos por vez, {} triángulos, {} pendientes", ms[ms.len() / 2], ms[ms.len() - 1], groups as f32 / ms.len() as f32, live.triangles(), live.pending());
        }
    }
}
