//! cargo run --release --features densa --example densa -- <dataset> <salida> [lado=1008] [fotos=5,20] [clave=valor …]
//! Escribe `z_NNN.f32` (contrastada), `b_NNN.f32` (sin contrastar) y `c_NNN.f32` (coste) de cada foto, a la última escala.
use escaner_core::densa::{Ajustes, Mapa, contrasta, funde, gpu::Gpu, lee_fotos, profundidades};
use std::{io::Write, path::Path, time::Instant};

fn main() {
    let v: Vec<String> = std::env::args().skip(1).collect();
    let (mut a, mut cuales, mut voxel, mut lee) = (Ajustes::default(), vec![], 0.002, false);
    for x in &v[2..] {
        let (c, n) = x.split_once('=').expect("clave=valor");
        let f = || n.parse::<f32>().unwrap();
        match c {
            "lado" => a.lado = f() as usize,
            "fotos" => cuales = n.split(',').map(|n| n.parse().unwrap()).collect(),
            "vecinas" => a.vecinas = f() as usize,
            "mejores" => a.mejores = f() as usize,
            "v0" => a.vueltas.0 = f() as u32,
            "v1" => a.vueltas.1 = f() as u32,
            "geo" => a.geometricas = f() as usize,
            "pgeo" => a.peso_geo = f(),
            "pprevio" => a.peso_previo = f(),
            "pliso" => a.peso_liso = f(),
            "menor" => a.menor = f() as usize,
            "lejos" => a.lejos = f(),
            "cmax" => a.coste_max = f(),
            "acuerdo" => a.acuerdo = f() as usize,
            "margen" => a.margen = f(),
            "caja" => { let q: Vec<f32> = n.split(',').map(|n| n.parse().unwrap()).collect(); a.caja = Some((glam::Vec3::from_slice(&q), glam::Vec3::from_slice(&q[3..]))) }
            "lee" => lee = true,
            "voxel" => voxel = f(),
            "desvio" => a.desvio = f(),
            _ => panic!("{c}"),
        }
    }
    let (t, sal) = (Instant::now(), Path::new(&v[1]));
    std::fs::create_dir_all(sal).unwrap();
    let fotos = lee_fotos(Path::new(&v[0]), a.lado).unwrap();
    let carga = |n: String| -> Vec<f32> { bytemuck::pod_collect_to_vec(&std::fs::read(sal.join(n)).unwrap()) };
    let (m, vec) = if lee {
        (0..fotos.len()).map(|i| {
            let (n, v) = (carga(format!("n_{i:03}.f32")), carga(format!("v_{i:03}.f32")));
            (Mapa { w: fotos[i].w, h: fotos[i].h, z: carga(format!("b_{i:03}.f32")), n: n.chunks_exact(3).map(glam::Vec3::from_slice).collect(), c: carga(format!("c_{i:03}.f32")) }, v.iter().map(|v| *v as usize).collect())
        }).unzip()
    } else {
        let gpu = Gpu::nueva().unwrap();
        println!("{}, {} fotos de {}×{}, {:.1} s en leer", gpu.nombre, fotos.len(), fotos[0].w, fotos[0].h, t.elapsed().as_secs_f32());
        profundidades(&gpu, &fotos, &cuales, &a, &|x| { let _ = std::fs::write(sal.join("avance"), format!("{:.1} % a {:.0} s\n", 100.0 * x, t.elapsed().as_secs_f32())); true }).unwrap()
    };
    println!("medido en {:.1} s; vecinas de la 0: {:?}", t.elapsed().as_secs_f32(), vec[0]);
    let z: Vec<Vec<f32>> = (0..m.len()).map(|i| {
        let mut z = contrasta(&fotos, &m, &vec, i, &a);
        // Solo la caja: lo demás no se mide aquí.
        if let Some((lo, hi)) = a.caja {
            let (k, c) = (fotos[i].k, fotos[i].cam_a_mundo);
            z.iter_mut().enumerate().for_each(|(p, z)| {
                let x = c.transform_point3(glam::Vec3::new(((p % m[i].w) as f32 + 0.5 - k.cx) / k.fx, ((p / m[i].w) as f32 + 0.5 - k.cy) / k.fy, 1.0) * *z);
                if !(x.cmpge(lo).all() && x.cmple(hi).all()) { *z = 0.0 }
            });
        }
        z
    }).collect();
    if cuales.is_empty() {
        let malla = funde(&fotos, &m, &z, voxel);
        malla.write_ply(&sal.join("malla.ply")).unwrap();
        println!("fundido en {:.1} s: {} triángulos", t.elapsed().as_secs_f32(), malla.indices.len() / 3);
    }
    let guarda = |n: String, z: &[f32]| std::fs::File::create(sal.join(n)).unwrap().write_all(bytemuck::cast_slice(z)).unwrap();
    for i in 0..m.len() {
        if cuales.is_empty() || cuales.contains(&i) {
            guarda(format!("z_{i:03}.f32"), &z[i]);
            if lee { continue }
            guarda(format!("v_{i:03}.f32"), &vec[i].iter().map(|v| *v as f32).collect::<Vec<_>>());
            guarda(format!("n_{i:03}.f32"), &m[i].n.iter().flat_map(|n| n.to_array()).collect::<Vec<_>>());
            guarda(format!("b_{i:03}.f32"), &m[i].z);
            guarda(format!("c_{i:03}.f32"), &m[i].c);
        }
    }
}
