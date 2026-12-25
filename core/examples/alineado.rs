//! Compara maneras de alinear las fotos: textura con unas y mira cuánto se parece a otras que no se usaron (1 de cada 8).
//!   cargo run --release --example alineado -- CASO metodo [metodo…]
//! Métodos: nada, fotos (`alinear_fotos`, el anterior), conjunto (`ajuste_conjunto` con el LiDAR), conjunto_malla (con la malla como profundidad),
//! conjunto+fotos, exactas, o el nombre de una subcarpeta con `sparse/0` (poses calculadas fuera).
//! CASO lo prepara pruebas/alineado/comparar.py. Las poses de cada método quedan en `poses_<metodo>.txt` (4×4 por filas).
use escaner_core::alinear_fotos::Pose;
use escaner_core::colmap::{Photo, read_photos};
use escaner_core::grabacion::lee_npy;
use escaner_core::mesh::Mesh;
use escaner_core::notas;
use escaner_core::textura::{Imagen, Opciones, ProfundidadFoto, lee_jpeg, poses_por_brillo, poses_conjuntas, texturiza};
use glam::{DMat3, DQuat, DVec3, DVec4, Mat4, Vec2, Vec3};
use rayon::prelude::*;
use std::path::Path;
use std::time::Instant;

fn mat(p: &Pose) -> Mat4 {
    (Mat4::from_translation(p.t) * Mat4::from_mat3(p.r)).inverse()
}

/// Movimiento rígido que mejor lleva `a` sobre `b` (cuaternión de Horn, por iteración de potencias).
fn encaja(a: &[DVec3], b: &[DVec3]) -> (DQuat, DVec3) {
    let n = a.len() as f64;
    let (ca, cb) = (a.iter().sum::<DVec3>() / n, b.iter().sum::<DVec3>() / n);
    let mut h = DMat3::ZERO;
    a.iter().zip(b).for_each(|(p, q)| h += DMat3::from_cols((*p - ca) * (*q - cb).x, (*p - ca) * (*q - cb).y, (*p - ca) * (*q - cb).z));
    let s = |i: usize, j: usize| h.col(j)[i]; // Σ a_i b_j
    let m = [
        DVec4::new(s(0, 0) - s(1, 1) - s(2, 2), s(0, 1) + s(1, 0), s(2, 0) + s(0, 2), s(1, 2) - s(2, 1)),
        DVec4::new(s(0, 1) + s(1, 0), s(1, 1) - s(0, 0) - s(2, 2), s(1, 2) + s(2, 1), s(2, 0) - s(0, 2)),
        DVec4::new(s(2, 0) + s(0, 2), s(1, 2) + s(2, 1), s(2, 2) - s(0, 0) - s(1, 1), s(0, 1) - s(1, 0)),
        DVec4::new(s(1, 2) - s(2, 1), s(2, 0) - s(0, 2), s(0, 1) - s(1, 0), s(0, 0) + s(1, 1) + s(2, 2)),
    ];
    let d = m.iter().map(|r| r.abs().element_sum()).fold(0.0, f64::max);
    let mut q = DVec4::W;
    for _ in 0..5000 {
        q = (DVec4::new(m[0].dot(q), m[1].dot(q), m[2].dot(q), m[3].dot(q)) + q * d).normalize();
    }
    let r = DQuat::from_vec4(q);
    (r, cb - r * ca)
}

fn textura(m: &escaner_core::glb::MallaTexturizada, mapa: &notas::Mapa, i: usize, pose: Mat4, k: escaner_core::camera::Intrinsics) -> Option<Vec3> {
    let f = mapa.cara[i];
    if f == u32::MAX {
        return None;
    }
    let t = [0, 1, 2].map(|j| m.indices[f as usize * 3 + j] as usize);
    let q = t.map(|t| Vec3::from(m.posiciones[t]));
    let p = pose.transform_point3(k.unproject((i % mapa.w) as f32 + 0.5, (i / mapa.w) as f32 + 0.5, mapa.z[i]));
    let n = (q[1] - q[0]).cross(q[2] - q[0]);
    let (b1, b2) = ((p - q[0]).cross(q[2] - q[0]).dot(n) / n.length_squared(), (q[1] - q[0]).cross(p - q[0]).dot(n) / n.length_squared());
    let uv = Vec2::from(m.uv[t[0]]) * (1.0 - b1 - b2) + Vec2::from(m.uv[t[1]]) * b1 + Vec2::from(m.uv[t[2]]) * b2;
    let c = (uv * Vec2::new(m.ancho as f32, m.alto as f32) - 0.5).clamp(Vec2::ZERO, Vec2::new(m.ancho as f32 - 1.001, m.alto as f32 - 1.001));
    let g = |x: usize, y: usize| {
        let o = ((c.y as usize + y) * m.ancho + c.x as usize + x) * 3;
        Vec3::new(m.atlas[o] as f32, m.atlas[o + 1] as f32, m.atlas[o + 2] as f32)
    };
    let (a, b) = (c.x.fract(), c.y.fract());
    Some((g(0, 0) * (1.0 - a) + g(1, 0) * a) * (1.0 - b) + (g(0, 1) * (1.0 - a) + g(1, 1) * a) * b)
}

/// (PSNR, nitidez) de una foto apartada, con una ganancia por canal. Nitidez: gradiente de la textura entre el de la foto, donde esta tiene dibujo.
fn compara(m: &escaner_core::glb::MallaTexturizada, img: &Imagen, pose: Mat4, k: escaner_core::camera::Intrinsics, objeto: f32) -> (f64, f64) {
    let mapa = notas::dibuja(&m.posiciones, &m.indices, pose, k, img.w, img.h);
    let r: Vec<Option<Vec3>> = (0..img.w * img.h).into_par_iter().map(|i| {
        // Solo lo que rodean las cámaras: el resto de la habitación está visto de lejos.
        let p = pose.transform_point3(k.unproject((i % img.w) as f32 + 0.5, (i / img.w) as f32 + 0.5, mapa.z[i]));
        (mapa.z[i] < 20.0 && Vec2::new(p.x, p.z).length() < objeto).then(|| textura(m, &mapa, i, pose, k)).flatten()
    }).collect();
    let foto = |i: usize| Vec3::new(img.rgb[i * 3] as f32, img.rgb[i * 3 + 1] as f32, img.rgb[i * 3 + 2] as f32);
    let (mut a, mut b) = (Vec3::ZERO, Vec3::ONE);
    r.iter().enumerate().for_each(|(i, c)| if let Some(c) = c { a += *c * foto(i); b += *c * *c });
    let g = a / b;
    let (mut e, mut n, mut gr, mut gf) = (0f64, 0f64, 0f64, 0f64);
    let l = |c: Vec3| c.dot(Vec3::new(0.3, 0.59, 0.11));
    for i in 0..r.len() - img.w - 1 {
        let (Some(c), Some(x), Some(y)) = (r[i], r[i + 1], r[i + img.w]) else { continue };
        e += ((c * g - foto(i)).length_squared() / 3.0) as f64;
        n += 1.0;
        let grad = |c: f32, x: f32, y: f32| ((x - c).powi(2) + (y - c).powi(2)).sqrt() as f64;
        let f = grad(l(foto(i)), l(foto(i + 1)), l(foto(i + img.w)));
        if f > 4.0 {
            gf += f;
            gr += grad(l(c * g), l(x * g), l(y * g));
        }
    }
    (10.0 * (65025.0 / (e / n.max(1.0)).max(1e-6)).log10(), gr / gf.max(1e-6))
}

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
