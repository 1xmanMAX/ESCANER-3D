//! Textura con las dos cámaras (`NNNNN.jpg` principal, `uNNNNN.jpg` ultra gran angular), juzgada en fotos apartadas de cada una (1 de cada 8).
//!   cargo run --release --example textura_dos -- BASE malla.ply salida [variantes,…]
//! Variantes: `p` solo la principal, como hoy; `pu` las dos tal cual; `pr` y `pur`, lo mismo con poses y lentes ajustadas antes a la vez (esfera::alinea); `nuevo`, lo que
//! hace `texturiza` con las dos (`pu` es entonces lo mismo).
//! Escribe por variante y cámara fNNN.ppm (foto) y mNNN.ppm (modelo, magenta donde no hay nada) para pruebas/volumen/aspecto.py.
mod comun;
use comun::*;
use escaner_core::colmap::{Photo, read_photos};
use escaner_core::esfera::{alinea, endereza, ultra};
use escaner_core::mesh::Mesh;
use escaner_core::textura::{Imagen, Opciones, lee_jpeg, texturiza};
use rayon::prelude::*;
use std::path::Path;

fn main() {
    let a: Vec<String> = std::env::args().skip(1).collect();
    let (base, sal) = (Path::new(&a[0]), Path::new(&a[2]));
    let malla = Mesh::read_ply(&a[1]).unwrap();
    let fotos = read_photos(base).unwrap();
    let imgs: Vec<Imagen> = fotos.par_iter().map(|f| lee_jpeg(&base.join("images").join(&f.name)).unwrap()).collect();
    let t = std::time::Instant::now();
    let (rig, c) = alinea(&fotos, &|i| Ok(imgs[i].clone()), &malla, &|_| true).unwrap();
    println!("ajuste de las dos cámaras: {c:?}\n{:?}; {:.0} s", rig.lentes, t.elapsed().as_secs_f32());
    let rectas: Vec<(Photo, Imagen)> = fotos.iter().zip(&imgs).enumerate().map(|(i, (f, g))| endereza(f, g.clone(), &rig, i)).collect();
    // Apartadas: una de cada ocho de cada cámara.
    let (mut n, mut fuera) = ([0; 2], vec![false; fotos.len()]);
    for (i, f) in fotos.iter().enumerate() { let c = ultra(f) as usize; fuera[i] = n[c] % 8 == 4; n[c] += 1 }
    for v in ["p", "pu", "pr", "pur", "nuevo"] {
        if a.get(3).is_some_and(|l| !l.split(',').any(|x| x == v)) { continue }
        let (dos, buenas) = ((v.contains("u")), v.ends_with('r'));
        let de = |i: usize| if buenas { (&rectas[i].0, &rectas[i].1) } else { (&fotos[i], &imgs[i]) };
        let l: Vec<usize> = (0..fotos.len()).filter(|&i| !fuera[i] && (dos || !ultra(&fotos[i]))).collect();
        let f: Vec<Photo> = l.iter().map(|&i| de(i).0.clone()).collect();
        let t = std::time::Instant::now();
        let (tex, inf) = texturiza(&malla, &f, &|i| Ok(de(l[i]).1.clone()), &Opciones { alinear: !buenas, ..Default::default() }, &|_| true).unwrap();
        println!("{v}: {} fotos, sin foto {:.1} % del área, atlas {}×{}, {:.0} s", l.len(), inf.sin_foto * 100.0, tex.ancho, tex.alto, t.elapsed().as_secs_f32());
        for i in (0..fotos.len()).filter(|&i| fuera[i]) {
            let d = sal.join(format!("{v}_{}", if ultra(&fotos[i]) { "ultra" } else { "principal" }));
            std::fs::create_dir_all(&d).unwrap();
            // Contra la foto sin distorsión, y recolocada contra cada modelo: igual para todas.
            let (g, img) = (&rectas[i].0, &rectas[i].1);
            let q = recoloca(&tex, img, g.intrinsics, g.cam_to_world);
            guarda(&d.join(format!("m{i:03}.ppm")), img.w, img.h, &vista(&tex, q, g.intrinsics, img.w, img.h));
            guarda(&d.join(format!("f{i:03}.ppm")), img.w, img.h, &img.rgb);
        }
    }
}
