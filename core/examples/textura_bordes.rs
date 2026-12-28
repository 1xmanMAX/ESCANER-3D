//! Pone las fotos a una malla como la app y la pinta desde vistas nuevas, para mirar qué pasa en los bordes finos (pruebas/bordes_finos/).
//!   textura_bordes DATASET malla.ply SALIDA vistas.txt [pasos=borde,plano,ligera] [poses=hora_y_pose.txt] [alinear=1] [lado=8192] [detalle=0.5] [k=1400,1400,500,400] [tam=1000,800]
//! pasos: lo que se le hace antes a la malla, en ese orden (lightened(textured:) hace los tres). poses: 16 números por columnas, cámara → mundo, por foto; delante puede ir la hora.
mod comun;
use comun::*;
use escaner_core::{camera::Intrinsics, colmap::read_photos, limpieza::repasa_borde, mesh::Mesh, notas, planos, simplificar, textura::{Opciones, lee_jpeg, texturiza}};
use glam::Mat4;
use std::path::Path;

fn main() {
    let a: Vec<String> = std::env::args().skip(1).collect();
    let da = |k: &str| a[4..].iter().find_map(|x| x.strip_prefix(&format!("{k}=")).map(str::to_string));
    let num = |k: &str, d: f32| da(k).map_or(d, |x| x.parse().unwrap());
    let lista = |k: &str, d: &str| -> Vec<f32> { da(k).unwrap_or(d.into()).split(',').map(|x| x.parse().unwrap()).collect() };
    let matrices = |r: &str| -> Vec<Mat4> { std::fs::read_to_string(r).unwrap().lines().map(|l| { let v: Vec<f32> = l.split_whitespace().map(|x| x.parse().unwrap()).collect(); Mat4::from_cols_slice(&v[v.len() - 16..]) }).collect() };
    let (base, sal) = (Path::new(&a[0]), Path::new(&a[2]));
    std::fs::create_dir_all(sal).unwrap();
    let mut m = Mesh::read_ply(&a[1]).unwrap();
    m.recompute_normals();
    for p in da("pasos").unwrap_or_default().split(',') {
        match p {
            "borde" => if let Some(q) = repasa_borde(&m, 0.0) { m = q },
            "plano" => _ = planos::aplanar(&mut m, planos::ParamsPlanos { tolerancia: 0.006, ..Default::default() }),
            "ligera" => m = simplificar::simplificar(&m, simplificar::ParamsLigera { error_max: 0.001, color_max: -1.0, ..Default::default() }),
            _ => {}
        }
        m.recompute_normals();
    }
    if da("pasos").is_some() { m.write_ply(sal.join("malla.ply")).unwrap() }
    let (k, tam) = (lista("k", "1400,1400,500,400"), lista("tam", "1000,800"));
    let (k, w, h) = (Intrinsics { fx: k[0], fy: k[1], cx: k[2], cy: k[3] }, tam[0] as usize, tam[1] as usize);
    let vistas = matrices(&a[3]);
    // Profundidad de la malla: la forma, sin fotos.
    for (i, v) in vistas.iter().enumerate() { std::fs::write(sal.join(format!("z{i}.f32")), notas::dibuja(&m.positions, &m.indices, *v, k, w, h).z.iter().flat_map(|z| z.to_le_bytes()).collect::<Vec<u8>>()).unwrap() }
    if num("solo_forma", 0.0) > 0.0 { return }
    let mut fotos = read_photos(base).unwrap();
    if let Some(p) = da("poses") { let p = matrices(&p); assert_eq!(p.len(), fotos.len()); fotos.iter_mut().zip(p).for_each(|(f, p)| f.cam_to_world = p) }
    let t = std::time::Instant::now();
    let op = Opciones { alinear: num("alinear", 1.0) > 0.0, max_lado: num("lado", 8192.0) as usize, detalle: num("detalle", 0.5), ..Default::default() };
    let (tex, i) = texturiza(&m, &fotos, &|i| lee_jpeg(&base.join("images").join(&fotos[i].name)), &op, &|_| true).unwrap();
    println!("{} triángulos, {} de {} fotos, {:.2} mm por texel, alinear movió {:.1} mm y {:.2}°, {:.0} s", m.indices.len() / 3, i.fotos_usadas, i.fotos, i.mm_por_texel, i.correccion_mm, i.correccion_grados, t.elapsed().as_secs_f32());
    for (i, v) in vistas.iter().enumerate() { guarda(&sal.join(format!("m{i}.ppm")), w, h, &vista(&tex, *v, k, w, h)) }
}
