//! Mide el relieve con las fotos de un dataset de la app y funde de nuevo: relieve <dataset> <malla.ply> <salida.ply> [clave=valor …]
//! `ia=1`: usa como guía `<dataset>/profundidad/NNNNN.bin` (ancho y alto u32, y f32 en metros). `guarda=1`: deja lo
//! buscado en `planos.bin` y lo contrastado en `relieve.bin`. `relee=1`: parte de lo buscado y repite el contraste y la fusión.
use escaner_core::{acabado::lee_vistas, mesh::Mesh, relieve::*};
use std::path::Path;

fn main() {
    let a: Vec<String> = std::env::args().collect();
    let t = std::time::Instant::now();
    let dir = Path::new(&a[1]);
    let fotos = lee_vistas(dir).unwrap();
    let malla = Mesh::read_ply(&a[2]).unwrap();
    let mut p = Parametros::default();
    let (mut ia, mut guarda, mut relee) = (false, false, false);
    for c in &a[4..] {
        let (k, v) = c.split_once('=').unwrap();
        let v: f32 = v.parse().unwrap();
        match k {
            "ia" => ia = v > 0.0,
            "guarda" => guarda = v > 0.0,
            "relee" => relee = v > 0.0,
            "voxel" => p.voxel = v / 1e3,
            "lado" => p.lado = v as usize,
            "vueltas" => p.vueltas = v as usize,
            "vecinas" => p.vecinas = v as usize,
            "mejores" => p.mejores = v as usize,
            "delante" => p.delante = v / 1e3,
            "detras" => p.detras = v / 1e3,
            "guia" => p.guia = v,
            "coste" => p.coste_max = v,
            "acuerdo" => p.acuerdo = v as usize,
            "margen" => p.margen = v,
            "acuerdog" => p.acuerdo_guia = v as usize,
            "margeng" => p.margen_guia = v,
            "pguia" => p.peso_guia = v,
            "psuelta" => p.peso_suelta = v,
            "lados" => p.lados = v > 0.0,
            "pmin" => p.peso_min = v,
            _ => panic!("no conozco {k}"),
        }
    }
    let f = |b: &[u8]| -> Vec<f32> { b.chunks_exact(4).map(|c| f32::from_le_bytes(c.try_into().unwrap())).collect() };
    let g: Vec<Option<Guia>> = (0..fotos.len()).map(|i| {
        let b = ia.then(|| std::fs::read(dir.join(format!("profundidad/{i:05}.bin"))).unwrap())?;
        let u = |k: usize| u32::from_le_bytes(b[k..k + 4].try_into().unwrap()) as usize;
        Some(Guia { w: u(0), h: u(4), z: f(&b[8..]) })
    }).collect();
    let mesa = Mesa::nueva(&malla, &fotos, &g, &p);
    let est: Vec<Vec<Plano>> = if relee {
        let x = f(&std::fs::read(dir.join("planos.bin")).unwrap());
        let mut j = 0;
        mesa.v.iter().map(|v| {
            let n = 5 * v.guia().2.len();
            j += n;
            x[j - n..j].chunks_exact(5).map(|c| Plano { z: c[0], n: glam::Vec3::new(c[1], c[2], c[3]), c: c[4] }).collect()
        }).collect()
    } else {
        mesa.busca(&p, &|_| true).unwrap()
    };
    let medir = t.elapsed().as_secs_f32();
    let (z, medidos) = mesa.contrasta(&est, &p);
    if guarda {
        let mut o: Vec<u8> = Vec::new();
        est.iter().flatten().for_each(|e| [e.z, e.n.x, e.n.y, e.n.z, e.c].iter().for_each(|x| o.extend(x.to_le_bytes())));
        std::fs::write(dir.join("planos.bin"), o).unwrap();
    }
    if guarda || relee {
        let mut o = Vec::new();
        for (v, m) in mesa.v.iter().zip(&z) {
            let (w, h, _) = v.guia();
            o.extend((w as u32).to_le_bytes());
            o.extend((h as u32).to_le_bytes());
            m.z.iter().for_each(|x| o.extend(x.to_le_bytes()));
            o.extend(&m.conf);
        }
        std::fs::write(dir.join("relieve.bin"), o).unwrap();
    }
    let m = funde_con(&malla, &fotos, &mesa.v, &z, &p, &|_| true).unwrap();
    m.write_ply(&a[3]).unwrap();
    println!("{} vértices, medidos {:.0} %, {medir:.0} + {:.0} s", m.positions.len(), medidos * 100.0, t.elapsed().as_secs_f32() - medir);
}
