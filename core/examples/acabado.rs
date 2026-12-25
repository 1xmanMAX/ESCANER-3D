//! Afina una malla con las fotos de un dataset de la app: acabado <dataset> <malla.ply> <salida.ply> [clave=valor …]
use escaner_core::{acabado::*, mesh::Mesh};
use std::path::Path;

fn main() {
    let a: Vec<String> = std::env::args().collect();
    let dir = Path::new(&a[1]);
    let t = std::time::Instant::now();
    let fotos = lee_vistas(dir).unwrap();
    let malla = Mesh::read_ply(&a[2]).unwrap();
    let mut p = Parametros::default();
    for c in &a[4..] {
        let (k, v) = c.split_once('=').unwrap();
        let v: f32 = v.parse().unwrap();
        match k {
            "alcance" => p.alcance = v / 1e3,
            "lidar" => p.sigma_lidar = v / 1e3,
            "suave" => p.sigma_suave = v / 1e3,
            "vecinas" => p.vecinas = v as usize,
            "ncc" => p.ncc_min = v,
            "consenso" => p.consenso = v,
            "lado" => p.lado = v as usize,
            "apoyo" => p.apoyo = v,
            "ruido" => p.ruido = v,
            "vueltas" => p.vueltas = v as usize,
            _ => panic!("no conozco {k}"),
        }
    }
    let leer = t.elapsed().as_secs_f32();
    let (m, i) = acaba(&malla, &fotos, &p, &|_| true).unwrap();
    m.write_ply(&a[3]).unwrap();
    println!("{} vértices, medidos {:.0} %, σ {:.2} mm, movido {:.2} mm, {leer:.1} + {:.1} s", m.positions.len(), i.medidos * 100.0, i.sigma * 1e3, i.movido * 1e3, t.elapsed().as_secs_f32() - leer);
}
