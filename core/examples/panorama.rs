//! Recorrido 360 o foto 3D desde un dataset y una malla: `panorama <dataset> <malla.ply> <salida> recorrido|foto3d [ancho] [paso]`.
//! Si la malla no existe, la hace con `dataset/lidar/<foto>.lidar` («Guardar LiDAR para entrenar»).
use escaner_core::{mesh::Mesh, panorama};
use std::path::Path;

fn main() {
    let a: Vec<String> = std::env::args().skip(1).collect();
    if a.len() < 4 {
        return eprintln!("panorama <dataset> <malla.ply> <salida> recorrido|foto3d [ancho] [paso]");
    }
    if !Path::new(&a[1]).exists() {
        funde(Path::new(&a[0])).write_ply(&a[1]).unwrap();
    }
    let m = Mesh::read_ply(&a[1]).expect("malla");
    let ancho = a.get(4).map_or(4096, |x| x.parse().unwrap());
    let t = std::time::Instant::now();
    if a[3] == "foto3d" {
        let d = panorama::foto3d(Path::new(&a[0]), &m, Path::new(&a[2]), ancho, &|_| true).unwrap().unwrap();
        d.write_ply(Path::new(&a[2]).join("delante.ply")).unwrap();
        println!("delante: {} triángulos; {}", d.triangle_count(), std::fs::read_to_string(Path::new(&a[2]).join("foto3d.json")).unwrap());
    } else {
        println!("{:?}", panorama::recorrido(Path::new(&a[0]), &m, Path::new(&a[2]), a.get(5).map_or(1.0, |x| x.parse().unwrap()), ancho, &|_| true).unwrap());
    }
    println!("{:.1} s", t.elapsed().as_secs_f32());
}

/// Como la app en un espacio: vóxel de 1 cm y hasta 4 m.
fn funde(d: &Path) -> Mesh {
    use escaner_core::tsdf::{DepthFrame, TsdfParams, TsdfVolume};
    let mut v = TsdfVolume::new(TsdfParams { voxel_size: 0.01, truncation: 0.04, min_depth: 0.15, max_depth: 4.0, ..Default::default() });
    let mut n = 0;
    for f in escaner_core::colmap::read_photos(d).unwrap() {
        let Ok(b) = std::fs::read(d.join("lidar").join(f.name.clone() + ".lidar")) else { continue };
        // De pie o tumbado: el lado mayor es de 256.
        let (w, h) = if f.width > f.height { (256, 192) } else { (192, 256) };
        let z: Vec<f32> = b[..w * h * 4].chunks_exact(4).map(|c| f32::from_le_bytes(c.try_into().unwrap())).collect();
        let k = f.intrinsics.scaled(w as f32 / f.width as f32, h as f32 / f.height as f32);
        v.integrate(&DepthFrame { depth: &z, width: w, height: h, stride: w, confidence: Some((&b[w * h * 4..], w)), min_confidence: 1, intrinsics: k, cam_to_world: f.cam_to_world, color: None });
        n += 1;
    }
    let mut m = escaner_core::surface_nets::extract_mesh(&v, 1.0);
    m.taubin_smooth(3, 0.5, -0.53);
    println!("malla de {n} fotos: {} triángulos", m.triangle_count());
    m
}
