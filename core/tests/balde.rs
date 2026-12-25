//! El balde que le salió deformado a un usuario: pared de 2 mm visto por fuera y por dentro, con ruido y deriva. Los umbrales dejan un
//! margen sobre lo medido con varias semillas (docs/coordinacion/precision.md). Para explorar, `examples/balde.rs`.
#[allow(dead_code)]
mod objetos;

use escaner_core::{pose_refine::{PoseRefiner, RefineOptions}, tsdf::FusionOptions};
use objetos::{capture, scan, Measured, Scan, Shape};

/// 180 fotos, vóxel de 5 mm, modo objeto con la pose corregida, como la app.
fn bucket(drift: f32, reopen: bool) -> Measured {
    let (shots, truth) = capture(Shape::Bucket, false, true, 1);
    let mut refiner = PoseRefiner::default();
    refiner.options = RefineOptions::object();
    let r = scan(Shape::Bucket, &shots, &truth, Scan {
        voxel: 0.005, options: FusionOptions::object(), refiner: Some(refiner), drift, jump: 0.0, reopen_at: reopen.then_some(120), flat: false,
    });
    println!("deriva {drift}, reabrir {reopen}: {r:?}");
    r
}

#[test]
fn stays_round_without_drift() {
    let r = bucket(0.0, false);
    assert!(r.mean < 1.8 && r.oval_centred < 1.5 && r.outside > 90.0 && r.inside > 90.0, "{r:?}");
}

#[test]
fn stays_round_with_drift_even_if_reopened() {
    // Se cierra justo antes de la vuelta por dentro: si se perdiera de qué cara es cada vóxel, se mezclarían.
    let r = bucket(0.01, true);
    assert!(r.mean < 2.5 && r.oval_centred < 2.0 && r.outside > 88.0 && r.inside > 88.0, "{r:?}");
}
