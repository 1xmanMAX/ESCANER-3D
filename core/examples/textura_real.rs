//! Fotos reales: la textura de la app sobre una misma malla con distintas poses, juzgada en fotos apartadas (1 de cada 8: las de ese resto).
//!   cargo run --release --example textura_real -- BASE malla.ply poses.f32 MASCARAS salida [detalle [suavidad [variantes,… [resto=4]]]]
//! BASE: dataset con las poses de partida; poses.f32: las que corrigió densa (cámara → mundo, 4×4 por filas). MASCARAS: NNNNN.pgm del objeto.
//! La pose de la foto apartada tampoco se sabe con exactitud: en cada variante se recoloca contra su propio modelo, igual para todas.
mod comun;
use comun::*;
use escaner_core::colmap::{Photo, read_photos};
use escaner_core::mesh::Mesh;
use escaner_core::textura::{Imagen, Opciones, lee_jpeg, poses_alineadas, texturiza};
use glam::Mat4;
use rayon::prelude::*;
use std::path::Path;

fn main() {
    let a: Vec<String> = std::env::args().skip(1).collect();
    let (base, sal) = (Path::new(&a[0]), Path::new(&a[4]));
    let n = |i: usize, d: f32| a.get(i).map_or(d, |x| x.parse().unwrap());
    let (detalle, suavidad) = (n(5, 1.0), n(6, 0.01));
    let partida = read_photos(base).unwrap();
    let malla = Mesh::read_ply(&a[1]).unwrap();
    let p: Vec<f32> = std::fs::read(&a[2]).unwrap().chunks_exact(4).map(|b| f32::from_le_bytes(b.try_into().unwrap())).collect();
    let densa: Vec<Photo> = partida.iter().zip(p.chunks_exact(16)).map(|(f, p)| { let mut f = f.clone(); f.cam_to_world = Mat4::from_cols_slice(p).transpose(); f }).collect();
    assert_eq!(densa.len(), partida.len());
    let imgs: Vec<Imagen> = partida.par_iter().map(|f| lee_jpeg(&base.join("images").join(&f.name)).unwrap()).collect();
    let (fuera, dentro): (Vec<usize>, Vec<usize>) = (0..partida.len()).partition(|i| i % 8 == n(8, 4.0) as usize);
    for (nombre, poses, alinea) in [("partida", &partida, false), ("hoy", &partida, true), ("densa", &densa, false), ("densa_alineada", &densa, true)] {
        if a.get(7).is_some_and(|v| !v.split(',').any(|x| x == nombre)) { continue }
        let d = sal.join(nombre);
        std::fs::create_dir_all(&d).unwrap();
        let t = std::time::Instant::now();
        let mut l: Vec<Photo> = dentro.iter().map(|&i| poses[i].clone()).collect();
        let lee = |i: usize| Ok(imgs[dentro[i]].clone());
        if alinea { let p = poses_alineadas(&malla, &l, &lee, &|_| true).unwrap(); l.iter_mut().zip(&p).for_each(|(f, p)| f.cam_to_world = mat(p)) }
        let (tex, _) = texturiza(&malla, &l, &lee, &Opciones { alinear: false, detalle, suavidad, ..Default::default() }, &|_| true).unwrap();
        println!("{nombre}: atlas {}×{}, {:.0} s", tex.ancho, tex.alto, t.elapsed().as_secs_f32());
        for &i in &fuera {
            let k = partida[i].intrinsics;
            let q = recoloca(&tex, &imgs[i], k, poses[i].cam_to_world);
            println!("  foto {i}: recolocada {:.2} mm", 1e3 * (q.w_axis - poses[i].cam_to_world.w_axis).length());
            guarda(&d.join(format!("m{i:03}.ppm")), imgs[i].w, imgs[i].h, &vista(&tex, q, k, imgs[i].w, imgs[i].h));
            guarda(&d.join(format!("f{i:03}.ppm")), imgs[i].w, imgs[i].h, &imgs[i].rgb);
            std::fs::copy(Path::new(&a[3]).join(format!("{i:05}.pgm")), d.join(format!("z{i:03}.pgm"))).unwrap();
        }
    }
}
