//! `silueta::recorta` con las máscaras de un caso real (pruebas/volumen/caso_real.py).
//!   cargo run --release --example recorte_silueta -- BASE malla.ply MASCARAS altura_de_la_mesa salida.ply [margen_mm=1.5 fotos=3 parte=0.1 borrar=0 vueltas=8 tope_mm= franja_mm= pasadas=1]
mod comun;
use escaner_core::{colmap::read_photos, mesh::Mesh, silueta::*, textura::{lee_jpeg, poses_alineadas}};
use rayon::prelude::*;
use std::path::Path;

fn main() {
    let a: Vec<String> = std::env::args().skip(1).collect();
    let base = Path::new(&a[0]);
    let f = |k: &str, d: f32| a[5..].iter().find_map(|x| x.strip_prefix(k)?.strip_prefix('=')).map_or(d, |x| x.parse().unwrap());
    let malla = Mesh::read_ply(&a[1]).unwrap();
    let l = read_photos(base).unwrap();
    let imgs: Vec<_> = l.par_iter().map(|f| lee_jpeg(&base.join("images").join(&f.name)).unwrap()).collect();
    let p = poses_alineadas(&malla, &l, &|i| Ok(imgs[i].clone()), &|_| true).unwrap();
    // A la mitad: el error de la máscara y de la pose es mayor que un píxel.
    let fotos: Vec<Mascara> = (0..l.len()).into_par_iter().filter_map(|i| {
        let b = std::fs::read(Path::new(&a[2]).join(format!("{i:05}.pgm"))).ok()?;
        let (w, h) = (imgs[i].w, imgs[i].h);
        let b = &b[b.len() - w * h..];
        let m = (0..w / 2 * (h / 2)).map(|j| b[(j / (w / 2) * 2) * w + j % (w / 2) * 2]).collect();
        Some(Mascara { w: w / 2, h: h / 2, k: l[i].intrinsics.scaled(0.5, 0.5), cam_to_world: comun::mat(&p[i]), m })
    }).collect();
    let d = Parametros::default();
    let par = Parametros { margen: f("margen_mm", 1e3 * d.margen) / 1e3, fotos: f("fotos", d.fotos as f32) as usize, parte: f("parte", d.parte), tope: f("tope_mm", 1e6) / 1e3, borrar: f("borrar", 0.0) > 0.0, vueltas: f("vueltas", d.vueltas as f32) as usize };
    let mesa: f32 = a[3].parse().unwrap();
    let t = std::time::Instant::now();
    let toca = |q: glam::Vec3| q.y > mesa + 0.008;
    let franja = f("franja_mm", 0.0) / 1e3;
    let mut m = malla;
    for _ in 0..f("pasadas", 1.0) as usize {
        // Máscaras de una red: se corrigen antes, contra la malla de esta pasada.
        let buenas: Vec<Mascara> = fotos.par_iter().filter_map(|x| {
            let mut x = Mascara { w: x.w, h: x.h, k: x.k, cam_to_world: x.cam_to_world, m: x.m.clone() };
            (franja <= 0.0 || corrige(&m, &mut x, franja, &toca)).then_some(x)
        }).collect();
        let (n, i) = recorta(&m, &buenas, &par, &toca);
        println!("{} de {} máscaras · {} vértices fuera de {}, movidos {:.2} mm · {:.1} s", buenas.len(), fotos.len(), i.fuera, n.positions.len(), 1e3 * i.movido, t.elapsed().as_secs_f32());
        m = n;
    }
    m.write_ply(&a[4]).unwrap();
}
