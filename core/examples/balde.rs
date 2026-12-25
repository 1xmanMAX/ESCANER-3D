//! Objetos sintéticos escaneados con LiDAR ruidoso y poses con deriva: ¿conservan la forma? Idea: prueba real de un usuario al que
//! un balde le salió deformado.
//!   cargo run --release --example balde -- <formas> <derivas en mm> <vóxel en mm> <variante>…
//!   cargo run --release --example balde -- balde,caja 0,10 5 espacio objeto objeto,pose,prior=0.03
//! Formas: balde (Ø22–30 cm, 28 de alto, pared de 2 mm, visto también por dentro), cilindro, caja (20 cm), taza (Ø8, pared de 3 mm, con asa).
//! SEMILLA=n cambia el ruido.
//! Con `:brillo` lo que mira de frente a la cámara da confianza baja y mide mal; con `:mitad` hay la mitad de fotogramas; con `:salto` ARKit salta 2 cm a mitad; con `:reabrir`
//! se guarda y se vuelve a abrir antes de la última vuelta.
#[path = "../tests/objetos/mod.rs"]
mod objetos;

use escaner_core::{pose_refine::{PoseRefiner, RefineOptions}, tsdf::FusionOptions};
use objetos::{capture, scan, Scan, Shape};

fn configure(text: &str) -> (FusionOptions, Option<PoseRefiner>, bool) {
    let (mut o, mut r, mut flat) = (FusionOptions::default(), None, false);
    for c in text.split(',') {
        let (k, v) = c.split_once('=').unwrap_or((c, "1"));
        let v: f32 = v.parse().unwrap();
        let p = r.get_or_insert_with(PoseRefiner::default);
        match k {
            "espacio" => r = None,
            "objeto" => (o, r) = (FusionOptions::object(), None),
            "planos" => (flat, r) = (true, None),
            "caras" => (o.two_sided, r) = (v, None),
            "cerca" => (o.nearer, r) = (v, None),
            "conserva" => (o.nearer_keep, r) = (v, None),
            "potencia" => (o.nearer_power, r) = (v, None),
            "pose" => p.options = RefineOptions::object(),
            "prior" => p.options.prior = v,
            "inercia" => p.options.inertia = v,
            "umbral" => p.options.gate = v / 1000.0,
            "reparto" => p.options.balance = v,
            "obs" => p.options.min_observability = v,
            "puntos" => p.options.points = v as usize,
            _ => panic!("no conozco {k}"),
        }
    }
    (o, r, flat)
}

fn main() {
    let mut a: Vec<String> = std::env::args().skip(1).collect();
    if a.len() < 4 {
        a = ["balde,cilindro,caja,taza,balde:brillo,balde:mitad", "0,10", "5", "espacio", "objeto", "objeto,pose"].map(String::from).into();
    }
    let seed = std::env::var("SEMILLA").map_or(0, |s| s.parse().unwrap());
    let voxel = a[2].parse::<f32>().unwrap() / 1000.0;
    println!("mm: error medio y p95 | sin contar el movimiento de todo el objeto: medio, p95 | % cubierto por fuera y por dentro | ovalado, y sin desplazamiento");
    for case in a[0].split(',') {
        let shape = match case.split(':').next().unwrap() { "balde" => Shape::Bucket, "cilindro" => Shape::Cylinder, "caja" => Shape::Cube, "taza" => Shape::Mug, s => panic!("{s}") };
        let (shots, truth) = capture(shape, case.contains("brillo"), case.contains("mitad"), seed);
        let jump = if case.contains("salto") { 0.02 } else { 0.0 };
        for drift in a[1].split(',').map(|d| d.parse::<f32>().unwrap() / 1000.0) {
            println!("— {case}, deriva {} mm, vóxel {} mm", drift * 1e3, voxel * 1e3);
            for name in &a[3..] {
                let (o, refiner, flat) = configure(name);
                let r = scan(shape, &shots, &truth, Scan { voxel, options: o, refiner, drift, jump, reopen_at: case.contains("reabrir").then_some(shots.len() * 2 / 3), flat });
                let oval = if matches!(shape, Shape::Bucket | Shape::Cylinder) { format!("{:6.2} {:6.2}", r.oval, r.oval_centred) } else { "     —      —".into() };
                println!("{name:<48} {:6.2} {:6.2} | {:6.2} {:6.2} | {:5.1} {:5.1} | {oval} | pose hasta {:.1} | {:.1} + {:.1} ms", r.mean, r.p95, r.shape_mean, r.shape_p95, r.outside, r.inside, r.pose, r.ms[0], r.ms[1]);
            }
        }
    }
}
