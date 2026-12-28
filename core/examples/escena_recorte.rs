//! Qué se pierde al preparar una escena de gaussianas para el .html, paso a paso, en fotos apartadas. Pintado por el núcleo (escena_html::pinta) a 640 de lado.
//!   cargo run --release --example escena_recorte -- escena.ply PRUEBA [tope,tope,…]
//! PRUEBA: dataset con las fotos apartadas. El recorrido, donde lo busca escena_html::camaras. PSNR frente a la foto y frente a la escena entera (color medio, sin cuantizar).
use escaner_core::{colmap::read_photos, escena_html::{Camara, Gaussiana, camaras, desempaqueta, empaqueta, lee, pinta}, splat_ply::PlyVertices, textura::lee_jpeg};
use glam::{Quat, Vec3};
use rayon::prelude::*;
use std::path::Path;

fn main() {
    let a: Vec<String> = std::env::args().skip(1).collect();
    let (ply, prueba) = (PlyVertices::read(&a[0]).unwrap(), Path::new(&a[1]));
    let fotos: Vec<(Camara, Vec<Vec3>)> = read_photos(prueba).unwrap().par_iter().map(|f| {
        let k = f.intrinsics;
        let c = Camara { ojo: f.cam_to_world.w_axis.truncate(), r: Quat::from_mat4(&f.cam_to_world), media: [f.width as f32 / 2.0 / k.fx, f.height as f32 / 2.0 / k.fy] };
        let (i, v) = (lee_jpeg(&prueba.join("images").join(&f.name)).unwrap(), pinta(&[], &c, 640.0));
        // La cámara de `pinta` va centrada: la foto se lee corrida lo que se aparta su centro.
        let (dx, dy) = (k.cx - f.width as f32 / 2.0, k.cy - f.height as f32 / 2.0);
        let (sx, sy) = (i.w as f32 / v.w as f32, i.h as f32 / v.h as f32);
        let rgb = (0..v.w * v.h).map(|q| {
            let (mut s, mut n) = (Vec3::ZERO, 0.0);
            for oy in [0.25, 0.75] { for ox in [0.25, 0.75] {
                let (x, y) = ((((q % v.w) as f32 + ox) * sx + dx) as usize, (((q / v.w) as f32 + oy) * sy + dy) as usize);
                let o = (y.min(i.h - 1) * i.w + x.min(i.w - 1)) * 3;
                s += Vec3::new(i.rgb[o] as f32, i.rgb[o + 1] as f32, i.rgb[o + 2] as f32) / 255.0;
                n += 1.0;
            } }
            s / n
        }).collect();
        (c, rgb)
    }).collect();
    let psnr = |a: &[Vec3], b: &[Vec3]| -10.0 * (a.iter().zip(b).map(|(a, b)| a.clamp(Vec3::ZERO, Vec3::ONE).distance_squared(*b) / 3.0).sum::<f32>() / a.len() as f32).max(1e-10).log10();
    let ve = |g: &[Gaussiana]| -> Vec<Vec<Vec3>> { fotos.par_iter().map(|f| pinta(g, &f.0, 640.0).rgb).collect() };
    let cam = camaras(Path::new(&a[0])).unwrap();
    let t = std::time::Instant::now();
    let e = lee(&ply, cam.clone(), usize::MAX).unwrap();
    let seg = t.elapsed().as_secs_f32();
    // La entera, con lo que no se ve desde el recorrido y el color de orden 0.
    let i = |n: &str| ply.index_of(n).unwrap();
    let (px, dc, sc, ro) = ([i("x"), i("y"), i("z")], [i("f_dc_0"), i("f_dc_1"), i("f_dc_2")], [i("scale_0"), i("scale_1"), i("scale_2")], [i("rot_1"), i("rot_2"), i("rot_3"), i("rot_0")]);
    let v3 = |r: usize, k: [usize; 3]| Vec3::from(k.map(|k| ply.get(r, k)));
    let cruda: Vec<Gaussiana> = (0..ply.count).map(|r| Gaussiana { p: v3(r, px), s: v3(r, sc), q: Quat::from_array(ro.map(|k| ply.get(r, k))).normalize(), c: v3(r, dc) * 0.282_094_8 + 0.5, a: 1.0 / (1.0 + (-ply.get(r, i("opacity"))).exp()) }).collect();
    let base = ve(&e.g);
    let mide = |nombre: &str, g: &[Gaussiana]| {
        let v = ve(g);
        let m = |f: &dyn Fn(usize) -> f32| (0..v.len()).map(f).sum::<f32>() / v.len() as f32;
        println!("{nombre:44} {:8} gaussianas | frente a la foto {:.2} dB | frente a la entera {:.2} dB", g.len(), m(&|i| psnr(&v[i], &fotos[i].1)), m(&|i| psnr(&v[i], &base[i])));
        let mut p: Vec<f32> = (0..v.len()).map(|i| psnr(&v[i], &base[i])).collect();
        p.sort_unstable_by(f32::total_cmp);
        println!("{:44} cuarto peor {:.2} dB", "", p[..(p.len() / 4).max(1)].iter().sum::<f32>() / (p.len() / 4).max(1) as f32);
    };
    println!("{} gaussianas, {} fotos del recorrido, {} apartadas; elegir tarda {seg:.1} s", ply.count, cam.len(), fotos.len());
    mide("entera, color de orden 0", &cruda);
    mide("entera, color medio", &e.g);
    let b = empaqueta(&e);
    mide(&format!("  y cuantizada ({:.1} MB, {:.1} en base64)", b.len() as f32 / 1e6, b.len() as f32 * 4e-6 / 3.0), &desempaqueta(&b).unwrap().g);
    for t in a.get(2).map_or(vec![], |s| s.split(',').map(|x| x.parse::<usize>().unwrap()).collect()) {
        if t >= e.g.len() { continue }
        let c = lee(&ply, cam.clone(), t).unwrap();
        mide(&format!("{t}: las que más pintan, y el resto fundido"), &c.g);
        let mut o = e.g.clone();
        let vale = |g: &Gaussiana| g.a * ((g.s.x + g.s.y + g.s.z) * 2.0 / 3.0).exp();
        o.sort_by(|a, b| vale(b).total_cmp(&vale(a)));
        o.truncate(t);
        mide("  las mayores y más opacas, y el resto fuera", &o);
    }
}
