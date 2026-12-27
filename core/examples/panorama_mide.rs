//! Mide el motor de recorridos con fotos apartadas: pinta lo que se ve desde la posición de cada una, sin usarlas, y lo lleva a su encuadre.
//!   cargo run --release --example panorama_mide -- <dataset> <malla.ply> <salida> [cada=8 radio=8 por_foto=1]
//! Escribe fNNN.ppm (foto), mNNN.ppm (lo pintado); los mide pruebas/volumen/aspecto.py.
use escaner_core::{colmap::{Photo, read_photos}, mesh::Mesh, panorama::*, textura::{Imagen, lee_jpeg}};
use glam::Vec3;
use rayon::prelude::*;
use std::path::Path;

fn main() {
    let a: Vec<String> = std::env::args().skip(1).collect();
    let f = |k: &str, d: f32| a[3..].iter().find_map(|x| x.strip_prefix(k)?.strip_prefix('=')).map_or(d, |x| x.parse().unwrap());
    let (d, sal) = (Path::new(&a[0]), Path::new(&a[2]));
    std::fs::create_dir_all(sal).unwrap();
    let malla = Mesh::read_ply(&a[1]).unwrap();
    let todas = read_photos(d).unwrap();
    let cada = f("cada", 8.0) as usize;
    let fuera: Vec<usize> = (0..todas.len()).filter(|i| i % cada == cada / 2).collect();
    let dentro: Vec<Photo> = (0..todas.len()).filter(|i| i % cada != cada / 2).map(|i| todas[i].clone()).collect();
    let t = std::time::Instant::now();
    let (mut visto, mut n) = (0.0, 0);
    let radio = f("radio", 8.0);
    let aj = |ancho| Ajustes { ancho, lejos: 8.0, margen: 1, apura: true, por_foto: f("por_foto", 1.0) > 0.0, negro: false };
    // Las fotos, en memoria: aquí se releen muchas veces.
    let imgs: Vec<Imagen> = dentro.par_iter().map(|f| lee_jpeg(&d.join("images").join(&f.name)).unwrap()).collect();
    let vistas = prepara(&dentro, &|j| Ok(imgs[j].clone()), &|_| None, &malla, &aj(0), &|_| true).unwrap().unwrap();
    println!("preparadas en {:.1} s", t.elapsed().as_secs_f32());
    for &i in &fuera {
        {
            let p = Punto { centro: todas[i].cam_to_world.w_axis.truncate(), zona: zona_de(&todas[i]) };
            // La misma resolución que la foto en su centro.
            let ancho = (todas[i].intrinsics.fx * (p.zona.lon.1 - p.zona.lon.0)).min(5120.0) as usize & !1;
            let cerca: Vec<usize> = (0..vistas.len()).filter(|&j| vistas[j].centro.distance(p.centro) < radio).collect();
            let v = pinta(std::slice::from_ref(&p), &cerca.iter().map(|&j| &vistas[j]).collect::<Vec<_>>(), &|j| Ok(imgs[cerca[j]].clone()), &malla, &aj(ancho), &|_| true).unwrap().unwrap().pop().unwrap();
            let foto = lee_jpeg(&d.join("images").join(&todas[i].name)).unwrap();
            guarda(&sal.join(format!("f{i:04}.ppm")), foto.w, foto.h, &foto.rgb);
            guarda(&sal.join(format!("m{i:04}.ppm")), foto.w, foto.h, &encuadra(&v, p.zona, &todas[i], foto.w, foto.h));
            visto += v.visto;
            n += 1;
        }
    }
    println!("{n} fotos apartadas de {}, visto {:.1} %, {:.1} s", todas.len(), 100.0 * visto / n as f32, t.elapsed().as_secs_f32());
}

/// Trozo de esfera que abarca una foto.
fn zona_de(f: &Photo) -> Zona {
    let c = f.cam_to_world;
    let (l0, _) = angulos(c.z_axis.truncate());
    let (w, h) = (f.width as f32, f.height as f32);
    let (mut lon, mut lat) = ((0.0f32, 0.0f32), (9.0f32, -9.0f32));
    for i in 0..=40 {
        let s = i as f32 / 40.0;
        for (x, y) in [(s, 0.0), (s, 1.0), (0.0, s), (1.0, s)] {
            let (a, b) = angulos(c.transform_vector3(f.intrinsics.unproject(x * w, y * h, 1.0)));
            let a = (a - l0 + std::f32::consts::PI).rem_euclid(std::f32::consts::TAU) - std::f32::consts::PI;
            (lon, lat) = ((lon.0.min(a), lon.1.max(a)), (lat.0.min(b), lat.1.max(b)));
        }
    }
    // Si se ve el cenit o el suelo justo debajo, hacen falta todas las direcciones.
    let i = c.inverse();
    for (y, hasta) in [(Vec3::Y, 1.0), (Vec3::NEG_Y, -1.0)] {
        let q = i.transform_vector3(y);
        if q.z > 0.0 && f.intrinsics.project(q).is_some_and(|(x, y)| x >= 0.0 && y >= 0.0 && x <= w && y <= h) {
            lon = (-std::f32::consts::PI, std::f32::consts::PI);
            if hasta > 0.0 { lat.1 = std::f32::consts::FRAC_PI_2 } else { lat.0 = -std::f32::consts::FRAC_PI_2 }
        }
    }
    Zona { lon: (l0 + lon.0 - 0.01, l0 + lon.1 + 0.01), lat: ((lat.0 - 0.01).max(-std::f32::consts::FRAC_PI_2), (lat.1 + 0.01).min(std::f32::consts::FRAC_PI_2)) }
}

fn encuadra(v: &Panorama, z: Zona, f: &Photo, w: usize, h: usize) -> Vec<u8> {
    let img = Imagen { w: v.w, h: v.h, rgb: v.rgb.clone() };
    let k = f.intrinsics.scaled(w as f32 / f.width as f32, h as f32 / f.height as f32);
    (0..w * h).into_par_iter().flat_map_iter(|i| {
        let (lon, lat) = angulos(f.cam_to_world.transform_vector3(k.unproject((i % w) as f32 + 0.5, (i / w) as f32 + 0.5, 1.0)));
        let u = (lon - z.lon.0).rem_euclid(std::f32::consts::TAU) / (z.lon.1 - z.lon.0);
        bilineal(&img, u * v.w as f32, (z.lat.1 - lat) / (z.lat.1 - z.lat.0) * v.h as f32).map(|c| c.round().clamp(0.0, 255.0) as u8)
    }).collect()
}

fn guarda(p: &Path, w: usize, h: usize, rgb: &[u8]) {
    let mut o = format!("P6\n{w} {h}\n255\n").into_bytes();
    o.extend(rgb);
    std::fs::write(p, o).unwrap();
}

fn bilineal(i: &Imagen, x: f32, y: f32) -> [f32; 3] {
    let (x, y) = ((x - 0.5).clamp(0.0, i.w as f32 - 1.001), (y - 0.5).clamp(0.0, i.h as f32 - 1.001));
    let (a, b, s, t) = (x as usize, y as usize, x.fract(), y.fract());
    let g = |a: usize, b: usize, k: usize| i.rgb[(b * i.w + a) * 3 + k] as f32;
    [0, 1, 2].map(|k| (g(a, b, k) * (1.0 - s) + g(a + 1, b, k) * s) * (1.0 - t) + (g(a, b + 1, k) * (1.0 - s) + g(a + 1, b + 1, k) * s) * t)
}
