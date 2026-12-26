//! Bordes hinchados y color del fondo, con las máscaras reales del objeto.
//!   cargo run --release --example bordes_real -- BASE malla.ply MASCARAS lo,hi salida
//! lo,hi: caja del objeto verdadero (x0,y0,z0,x1,y1,z1). Escribe por foto `sNNN.pgm`: 255 = malla del objeto (sin la mesa), 0 = nada.
//! Color ajeno: se texturiza como siempre, pero al pintar cada foto se cambia por su máscara; lo que sale negro venía del fondo.
mod comun;
use comun::*;
use escaner_core::colmap::{Photo, read_photos};
use escaner_core::mesh::Mesh;
use escaner_core::notas;
use escaner_core::textura::{Imagen, Opciones, lee_jpeg, poses_alineadas, texturiza};
use glam::Vec3;
use rayon::prelude::*;
use std::path::Path;
use std::sync::atomic::{AtomicU32, Ordering::Relaxed};

fn pgm(p: &Path) -> Vec<u8> {
    let b = std::fs::read(p).unwrap();
    let mut i = 0;
    for _ in 0..4 { while !b[i].is_ascii_whitespace() { i += 1 } i += 1 }
    b[i..].to_vec()
}

fn main() {
    let a: Vec<String> = std::env::args().skip(1).collect();
    let (base, sal) = (Path::new(&a[0]), Path::new(&a[4]));
    std::fs::create_dir_all(sal).unwrap();
    let c: Vec<f32> = a[3].split(',').map(|x| x.parse().unwrap()).collect();
    let (lo, hi) = (Vec3::from_slice(&c), Vec3::from_slice(&c[3..]));
    let mut malla = Mesh::read_ply(&a[1]).unwrap();
    // Lo que se quede sin foto no cuenta como color del fondo.
    malla.colors = vec![[255; 3]; malla.positions.len()];
    let mut l: Vec<Photo> = read_photos(base).unwrap();
    let imgs: Vec<Imagen> = l.par_iter().map(|f| lee_jpeg(&base.join("images").join(&f.name)).unwrap()).collect();
    let mas: Vec<Vec<u8>> = (0..l.len()).into_par_iter().map(|i| pgm(&Path::new(&a[2]).join(format!("{i:05}.pgm")))).collect();
    let p = poses_alineadas(&malla, &l, &|i| Ok(imgs[i].clone()), &|_| true).unwrap();
    l.iter_mut().zip(&p).for_each(|(f, p)| f.cam_to_world = mat(p));
    // La primera lectura decide; la segunda pinta.
    let veces: Vec<AtomicU32> = l.iter().map(|_| AtomicU32::new(0)).collect();
    let lee = |i: usize| Ok(if veces[i].fetch_add(1, Relaxed) == 0 { imgs[i].clone() } else { Imagen { w: imgs[i].w, h: imgs[i].h, rgb: mas[i].iter().flat_map(|m| [*m; 3]).collect() } });
    let (t, inf) = texturiza(&malla, &l, &lee, &Opciones { alinear: false, nivelar: false, ..Default::default() }, &|_| true).unwrap();
    let corte: f32 = std::env::var("CORTE").map_or(0.012, |x| x.parse().unwrap());
    let r: Vec<[f64; 6]> = l.par_iter().enumerate().map(|(i, f)| {
        let (w, h) = (imgs[i].w, imgs[i].h);
        let m = notas::dibuja(&t.posiciones, &t.indices, f.cam_to_world, f.intrinsics, w, h);
        let mut s = vec![0u8; w * h];
        let mut o = [0f64; 6];
        for j in 0..w * h {
            if mas[i][j] > 0 { o[4] += 1.0; if m.cara[j] == u32::MAX { o[5] += 1.0 } }
            if m.cara[j] == u32::MAX { continue }
            let q = f.cam_to_world.transform_point3(f.intrinsics.unproject((j % w) as f32 + 0.5, (j / w) as f32 + 0.5, m.z[j]));
            // Sin la mesa: por encima de 12 mm, como el medidor común.
            if q.y < lo.y + corte || q.cmplt(lo - 0.02).any() || q.cmpgt(hi + 0.02).any() { continue }
            s[j] = 255;
            if mas[i][j] > 0 {
                o[0] += 1.0;
                if textura(&t, &m, j, f.cam_to_world, f.intrinsics).is_some_and(|c| c.x < 100.0) { o[1] += 1.0 }
            } else { o[2] += 1.0; o[3] += (m.z[j] / f.intrinsics.fx) as f64 }
        }
        let mut b = format!("P5\n{w} {h}\n255\n").into_bytes();
        b.extend(&s);
        std::fs::write(sal.join(format!("s{i:03}.pgm")), b).unwrap();
        o
    }).collect();
    let s = r.iter().fold([0f64; 6], |a, b| std::array::from_fn(|k| a[k] + b[k]));
    println!("sobresale {:.1} % de la silueta · color ajeno {:.2} % del objeto · mm por píxel {:.3} · sin foto {:.2} % · agujeros {:.2} %", 100.0 * s[2] / s[0], 100.0 * s[1] / s[0], 1e3 * s[3] / s[2], 100.0 * inf.sin_foto, 100.0 * s[5] / s[4]);
}
