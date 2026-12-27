//! Solo el color: cuánto se aparta el modelo de fotos apartadas (1 de cada 8), en vistas pequeñas y desenfocadas, que no notan un píxel de desajuste.
//!   cargo run --release --example textura_color -- BASE malla.ply [LIMPIAS|-] [atlas.ppm|-] [vistas/]
//! LIMPIAS: carpeta con las mismas fotos sin tocar, si a las de BASE se les ha cambiado la exposición o el blanco a propósito.
//! Error de luz (ΔL) y de tinte (Δab) en Lab: con una ganancia para todo el modelo, y con una por foto (lo que queda es de unas zonas a otras).
mod comun;
use comun::*;
use escaner_core::{colmap::{Photo, read_photos}, esfera::{alinea, endereza, ultra}, mesh::Mesh, textura::{Imagen, Opciones, lee_jpeg, texturiza}};
use rayon::prelude::*;
use std::path::Path;

fn lab(c: [f32; 3]) -> [f32; 3] {
    let l = c.map(|x| { let x = (x / 255.0).clamp(0.0, 1.0); if x <= 0.04045 { x / 12.92 } else { ((x + 0.055) / 1.055).powf(2.4) } });
    let f = |t: f32| if t > 0.008856 { t.cbrt() } else { 7.787 * t + 16.0 / 116.0 };
    let (x, y, z) = (f((0.4124 * l[0] + 0.3576 * l[1] + 0.1805 * l[2]) / 0.9505), f(0.2126 * l[0] + 0.7152 * l[1] + 0.0722 * l[2]), f((0.0193 * l[0] + 0.1192 * l[1] + 0.9505 * l[2]) / 1.089));
    [116.0 * y - 16.0, 500.0 * (x - y), 200.0 * (y - z)]
}

fn mediana(mut v: Vec<f32>) -> f32 { if v.is_empty() { return f32::NAN } let m = v.len() / 2; *v.select_nth_unstable_by(m, f32::total_cmp).1 }

fn main() {
    let a: Vec<String> = std::env::args().skip(1).collect();
    let base = Path::new(&a[0]);
    let malla = Mesh::read_ply(&a[1]).unwrap();
    let fotos = read_photos(base).unwrap();
    let abre = |d: &Path| -> Vec<Imagen> { fotos.par_iter().map(|f| lee_jpeg(&d.join(&f.name)).unwrap()).collect() };
    let imgs = abre(&base.join("images"));
    let limpias = a.get(2).filter(|x| *x != "-").map(|d| abre(Path::new(d)));
    // El ajuste, con las limpias si las hay: aquí solo se juzga el color.
    let buenas = limpias.as_ref().unwrap_or(&imgs);
    let (rig, _) = alinea(&fotos, &|i| Ok(buenas[i].clone()), &malla, &|_| true).unwrap();
    let rectas: Vec<(Photo, Imagen)> = (0..fotos.len()).into_par_iter().map(|i| endereza(&fotos[i], imgs[i].clone(), &rig, i)).collect();
    let (mut n, mut fuera) = ([0; 2], vec![false; fotos.len()]);
    for (i, f) in fotos.iter().enumerate() { let c = ultra(f) as usize; fuera[i] = n[c] % 8 == 4; n[c] += 1 }
    let l: Vec<usize> = (0..fotos.len()).filter(|&i| !fuera[i]).collect();
    let f: Vec<Photo> = l.iter().map(|&i| rectas[i].0.clone()).collect();
    let (tex, inf) = texturiza(&malla, &f, &|i| Ok(rectas[l[i]].1.clone()), &Opciones { alinear: false, detalle: 0.3, max_lado: 2048, ..Default::default() }, &|_| true).unwrap();
    println!("sin foto {:.2} % del área", inf.sin_foto * 100.0);
    // Pares de color (modelo, foto) en bloques de 20×20 px de una vista de 480 de ancho.
    let negro = [const { std::sync::atomic::AtomicUsize::new(0) }; 2];
    let vistas: Vec<(bool, Vec<([f32; 3], [f32; 3])>)> = (0..fotos.len()).into_par_iter().filter(|&i| fuera[i]).map(|i| {
        let g = &rectas[i].0;
        let img = endereza(&fotos[i], buenas[i].clone(), &rig, i).1;
        let (w, h) = (480usize, 480 * img.h / img.w);
        let m = vista(&tex, g.cam_to_world, g.intrinsics.scaled(w as f32 / g.width as f32, h as f32 / g.height as f32), w, h);
        // Superficie que se ve sin foto (la malla de prueba no lleva color).
        negro[0].fetch_add(m.chunks_exact(3).filter(|c| *c == [0, 0, 0]).count(), std::sync::atomic::Ordering::Relaxed);
        negro[1].fetch_add(m.chunks_exact(3).filter(|c| *c != [255, 0, 255]).count(), std::sync::atomic::Ordering::Relaxed);
        if let Some(d) = a.get(4) { std::fs::create_dir_all(d).unwrap(); guarda(&Path::new(d).join(format!("v{i:03}.ppm")), w, h, &m) }
        let mut o = Vec::new();
        for by in 0..h / 20 { for bx in 0..w / 20 {
            let (mut p, mut q, mut n) = ([0.0f32; 3], [0.0f32; 3], 0.0);
            for y in by * 20..by * 20 + 20 { for x in bx * 20..bx * 20 + 20 {
                let c = &m[(y * w + x) * 3..][..3];
                if c == [255, 0, 255] || c == [0, 0, 0] { continue }
                let (u, v) = (x * img.w / w, y * img.h / h);
                let d = &img.rgb[(v * img.w + u) * 3..][..3];
                (0..3).for_each(|k| { p[k] += c[k] as f32; q[k] += d[k] as f32 });
                n += 1.0;
            } }
            if n < 300.0 { continue }
            let (p, q) = (p.map(|x| x / n), q.map(|x| x / n));
            if (0..3).all(|k| p[k] > 8.0 && q[k] > 8.0 && q[k] < 245.0 && p[k] < 250.0) { o.push((p, q)) }
        } }
        (ultra(&fotos[i]), o)
    }).collect();
    let n = negro.map(|n| n.into_inner() as f32);
    println!("a la vista sin foto: {:.2} %", 100.0 * n[0] / n[1]);
    for (nombre, de) in [("principal", false), ("ultra", true)] {
        let v: Vec<&Vec<_>> = vistas.iter().filter(|v| v.0 == de && v.1.len() > 20).map(|v| &v.1).collect();
        if v.is_empty() { continue }
        let gana = |v: &mut dyn Iterator<Item = &([f32; 3], [f32; 3])>| { let v: Vec<_> = v.collect(); [0, 1, 2].map(|k| mediana(v.iter().map(|(p, q)| q[k] / p[k]).collect())) };
        let mide = |g: &dyn Fn(usize) -> [f32; 3]| {
            let mut e: Vec<(f32, f32)> = Vec::new();
            for (i, v) in v.iter().enumerate() { let g = g(i); for (p, q) in v.iter() { let (a, b) = (lab([0, 1, 2].map(|k| p[k] * g[k])), lab(*q)); e.push(((a[0] - b[0]).abs(), (a[1] - b[1]).hypot(a[2] - b[2]))) } }
            let m = |f: fn(&(f32, f32)) -> f32| e.iter().map(f).sum::<f32>() / e.len() as f32;
            (m(|e| e.0), m(|e| e.1))
        };
        let todo = gana(&mut v.iter().flat_map(|v| v.iter()));
        let cada: Vec<[f32; 3]> = v.iter().map(|v| gana(&mut v.iter())).collect();
        let (x, y) = (mide(&|_| todo), mide(&|i| cada[i]));
        println!("{nombre:9} {} vistas: ΔL {:.2}  Δab {:.2} | por foto: ΔL {:.2}  Δab {:.2}", v.len(), x.0, x.1, y.0, y.1);
    }
    if let Some(d) = a.get(3).filter(|x| *x != "-") { let mut o = format!("P6\n{} {}\n255\n", tex.ancho, tex.alto).into_bytes(); o.extend(&tex.atlas); std::fs::write(d, o).unwrap() }
}
