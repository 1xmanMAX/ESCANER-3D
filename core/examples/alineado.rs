//! Compara maneras de alinear las fotos: textura con unas y mira cuánto se parece a otras que no se usaron (1 de cada 8).
//!   cargo run --release --example alineado -- CASO metodo [metodo…]
//! Métodos: nada, fotos (`alinear_fotos`, el anterior), conjunto (`ajuste_conjunto` con el LiDAR), conjunto_malla (con la malla como profundidad),
//! conjunto+fotos, exactas, o el nombre de una subcarpeta con `sparse/0` (poses calculadas fuera).
//! CASO lo prepara pruebas/alineado/comparar.py. Las poses de cada método quedan en `poses_<metodo>.txt` (4×4 por filas).
mod comun;
use comun::*;
use escaner_core::alinear_fotos::Pose;
use escaner_core::colmap::{Photo, read_photos};
use escaner_core::grabacion::lee_npy;
use escaner_core::mesh::Mesh;
use escaner_core::notas;
use escaner_core::textura::{Imagen, Opciones, ProfundidadFoto, lee_jpeg, poses_por_brillo, poses_conjuntas, texturiza};
use glam::{DVec3, Mat4};
use rayon::prelude::*;
use std::path::Path;
use std::time::Instant;

fn main() {
    let a: Vec<String> = std::env::args().skip(1).collect();
    let caso = Path::new(&a[0]);
    let todas = read_photos(caso).unwrap();
    let verdad = read_photos(&caso.join("exactas")).unwrap();
    let malla = Mesh::read_ply(caso.join("malla.ply")).unwrap();
    let imgs: Vec<Imagen> = todas.par_iter().map(|f| lee_jpeg(&caso.join("images").join(&f.name)).unwrap()).collect();
    let (fuera, dentro): (Vec<usize>, Vec<usize>) = (0..todas.len()).partition(|i| i % 8 == 4);
    let sel = |l: &[Photo]| -> Vec<Photo> { dentro.iter().map(|&i| l[i].clone()).collect() };
    let (arkit, real) = (sel(&todas), sel(&verdad));
    let lee = |i: usize| Ok(imgs[dentro[i]].clone());
    let prof = |i: usize| -> Option<ProfundidadFoto> {
        let n = Path::new(&todas[dentro[i]].name).with_extension("npy");
        let (d, w, h) = lee_npy(&caso.join("prof").join(&n)).ok()?;
        let c = lee_npy(&caso.join("conf").join(&n)).ok()?.0.iter().map(|x| *x as u8).collect();
        Some((d, c, w, h))
    };
    let nada = |_: usize| None;
    let centros: Vec<f32> = real.iter().map(|f| f.cam_to_world.w_axis.truncate().length()).collect();
    let cerca = 0.5 * centros.iter().sum::<f32>() / centros.len() as f32;
    for metodo in &a[1..] {
        let t = Instant::now();
        let mut l = arkit.clone();
        let pon = |l: &mut Vec<Photo>, p: Vec<Pose>| l.iter_mut().zip(&p).for_each(|(f, p)| f.cam_to_world = mat(p));
        let mut nota = String::new();
        match metodo.as_str() {
            "nada" => {}
            "exactas" => l = real.clone(),
            "fotos" => { let p = poses_por_brillo(&malla, &l, &lee, &|_| true).unwrap(); pon(&mut l, p) }
            "conjunto" | "conjunto+fotos" | "conjunto_malla" => {
                let (p, i) = poses_conjuntas(&malla, &l, &lee, if metodo == "conjunto_malla" { &nada } else { &prof }, &|_| true).unwrap();
                nota = format!("aplicado {} control {:.3}→{:.3}", i.aplicado, i.control_antes, i.control_despues);
                pon(&mut l, p);
                if metodo == "conjunto+fotos" { let p = poses_por_brillo(&malla, &l, &lee, &|_| true).unwrap(); pon(&mut l, p) }
            }
            otro => l = sel(&read_photos(&caso.join(otro)).unwrap()),
        }
        let seg = t.elapsed().as_secs_f32();
        // Marco del modelo respecto al verdadero: el sitio de todo el conjunto no cuenta como error.
        let puntos = |l: &[Photo]| -> Vec<DVec3> {
            l.iter().zip(&centros).flat_map(|(f, d)| {
                let m = f.cam_to_world.as_dmat4();
                let (o, z, x, y) = (m.w_axis.truncate(), m.z_axis.truncate() * *d as f64, m.x_axis.truncate() * *d as f64 * 0.3, m.y_axis.truncate() * *d as f64 * 0.3);
                [o, o + z, o + z + x, o + z + y]
            }).collect()
        };
        let (pr, pm) = (puntos(&real), puntos(&l));
        let (q, d) = encaja(&pr, &pm);
        let rms = |k: usize| 1000.0 * (pr.iter().zip(&pm).skip(k).step_by(4).map(|(a, b)| (q * *a + d - *b).length_squared()).sum::<f64>() / l.len() as f64).sqrt();
        let g = Mat4::from_rotation_translation(q.as_quat(), d.as_vec3());
        std::fs::write(caso.join(format!("poses_{metodo}.txt")), l.iter().map(|f| f.cam_to_world.transpose().to_cols_array().map(|x| x.to_string()).join(" ")).collect::<Vec<_>>().join("\n")).unwrap();
        let (tex, _) = texturiza(&malla, &l, &lee, &Opciones { alinear: false, ..Default::default() }, &|_| true).unwrap();
        let r: Vec<(f64, f64, Option<f32>)> = fuera.iter().map(|&i| {
            let (pose, k) = (g * verdad[i].cam_to_world, verdad[i].intrinsics);
            let (p, n) = compara(&tex, &imgs[i], pose, k, cerca);
            (p, n, notas::foto(&tex, &imgs[i], pose, k))
        }).collect();
        let m = |f: &dyn Fn(&(f64, f64, Option<f32>)) -> f64| r.iter().map(f).sum::<f64>() / r.len() as f64;
        let hay: Vec<f64> = r.iter().filter_map(|x| x.2.map(|v| v as f64)).collect();
        println!("RES,{},{metodo},{:.3},{:.3},{:.2},{:.3},{:.3},{seg:.1},{nota}", caso.file_name().unwrap().to_string_lossy(), rms(1), rms(0), m(&|x| x.0), m(&|x| x.1), hay.iter().sum::<f64>() / hay.len().max(1) as f64);
    }
}
