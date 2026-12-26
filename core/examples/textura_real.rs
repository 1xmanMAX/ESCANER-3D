//! Fotos reales: la textura de la app sobre una misma malla con distintas poses, juzgada en fotos apartadas (1 de cada 8).
//!   cargo run --release --example textura_real -- BASE malla.ply poses.f32 MASCARAS salida [detalle [suavidad [variantes,…]]]
//! BASE: dataset con las poses de partida; poses.f32: las que corrigió densa (cámara → mundo, 4×4 por filas). MASCARAS: NNNNN.pgm del objeto.
//! La pose de la foto apartada tampoco se sabe con exactitud: en cada variante se recoloca contra su propio modelo, igual para todas.
mod comun;
use comun::*;
use escaner_core::camera::Intrinsics;
use escaner_core::colmap::{Photo, read_photos};
use escaner_core::glb::MallaTexturizada;
use escaner_core::mesh::Mesh;
use escaner_core::notas;
use escaner_core::textura::{Imagen, Opciones, lee_jpeg, poses_alineadas, texturiza};
use glam::{Mat4, Quat, Vec3};
use rayon::prelude::*;
use std::path::Path;

fn mitad(i: &Imagen) -> Imagen {
    let (w, h) = (i.w / 2, i.h / 2);
    let g = |x: usize, y: usize, c: usize| i.rgb[(y * i.w + x) * 3 + c] as u32;
    Imagen { w, h, rgb: (0..w * h * 3).map(|k| { let (c, x, y) = (k % 3, k / 3 % w * 2, k / 3 / w * 2); ((g(x, y, c) + g(x + 1, y, c) + g(x, y + 1, c) + g(x + 1, y + 1, c) + 2) / 4) as u8 }).collect() }
}

/// Mueve la cámara hasta que el modelo dibujado coincide con la foto (Gauss-Newton sobre el color, de borroso a nítido).
fn recoloca(m: &MallaTexturizada, foto: &Imagen, k: Intrinsics, mut pose: Mat4) -> Mat4 {
    let mut niveles = vec![(Imagen { w: foto.w, h: foto.h, rgb: foto.rgb.clone() }, k)];
    for _ in 0..3 { let (i, k) = niveles.last().unwrap(); let n = (mitad(i), k.scaled(0.5, 0.5)); niveles.push(n) }
    for (img, k) in niveles[1..].iter().rev() {
        for _ in 0..12 {
            let mapa = notas::dibuja(&m.posiciones, &m.indices, pose, *k, img.w, img.h);
            let c = |i: usize| Vec3::new(img.rgb[i * 3] as f32, img.rgb[i * 3 + 1] as f32, img.rgb[i * 3 + 2] as f32);
            let pares: Vec<(usize, Vec3)> = (0..img.w * img.h).into_par_iter().filter_map(|i| {
                let (x, y) = (i % img.w, i / img.w);
                (x > 0 && y > 0 && x + 1 < img.w && y + 1 < img.h).then(|| textura(m, &mapa, i, pose, *k).map(|c| (i, c))).flatten()
            }).collect();
            let (a, b) = pares.iter().fold((Vec3::ZERO, Vec3::splat(1e-3)), |s, (i, r)| (s.0 + *r * c(*i), s.1 + *r * *r));
            let g = a / b;
            let (h, v) = pares.par_iter().fold(|| ([[0f64; 6]; 6], [0f64; 6]), |mut s, (i, r)| {
                let p = k.unproject((i % img.w) as f32 + 0.5, (i / img.w) as f32 + 0.5, mapa.z[*i]);
                let (gx, gy, e) = ((c(i + 1) - c(i - 1)) * 0.5, (c(i + img.w) - c(i - img.w)) * 0.5, c(*i) - *r * g);
                for q in 0..3 {
                    let (u, w) = (gx[q] * k.fx / p.z, gy[q] * k.fy / p.z);
                    let n = Vec3::new(u, w, -(u * p.x + w * p.y) / p.z);
                    let t = p.cross(n);
                    let j = [t.x, t.y, t.z, n.x, n.y, n.z].map(|x| x as f64);
                    let peso = 1.0 / (1.0 + (e[q] / 12.0).powi(2)) as f64;
                    for a in 0..6 { s.1[a] -= peso * j[a] * e[q] as f64; for b in 0..6 { s.0[a][b] += peso * j[a] * j[b] } }
                }
                s
            }).reduce(|| ([[0f64; 6]; 6], [0f64; 6]), |mut a, b| { for i in 0..6 { a.1[i] += b.1[i]; for j in 0..6 { a.0[i][j] += b.0[i][j] } } a });
            let Some(d) = resuelve(h, v) else { break };
            // Los puntos se mueven ξ respecto a la cámara: la cámara, al revés.
            let w = Vec3::new(d[0] as f32, d[1] as f32, d[2] as f32);
            let t = Vec3::new(d[3] as f32, d[4] as f32, d[5] as f32);
            pose *= Mat4::from_rotation_translation(Quat::from_scaled_axis(w), t).inverse();
            if w.length() < 1e-5 && t.length() < 1e-5 { break }
        }
    }
    pose
}

fn resuelve(mut a: [[f64; 6]; 6], mut b: [f64; 6]) -> Option<[f64; 6]> {
    for i in 0..6 { a[i][i] *= 1.0 + 1e-4 }
    for i in 0..6 {
        let p = (i..6).max_by(|x, y| a[*x][i].abs().total_cmp(&a[*y][i].abs()))?;
        if a[p][i].abs() < 1e-9 { return None }
        a.swap(i, p);
        b.swap(i, p);
        for j in i + 1..6 { let f = a[j][i] / a[i][i]; for k in i..6 { a[j][k] -= f * a[i][k] } b[j] -= f * b[i] }
    }
    for i in (0..6).rev() { b[i] = (b[i] - (i + 1..6).map(|k| a[i][k] * b[k]).sum::<f64>()) / a[i][i] }
    Some(b)
}

fn guarda(p: &Path, w: usize, h: usize, rgb: &[u8]) {
    let mut o = format!("P6\n{w} {h}\n255\n").into_bytes();
    o.extend(rgb);
    std::fs::write(p, o).unwrap();
}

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
    let (fuera, dentro): (Vec<usize>, Vec<usize>) = (0..partida.len()).partition(|i| i % 8 == 4);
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
