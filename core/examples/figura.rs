//! cargo run --release --example figura -- <dataset con masks/> <escaneo.ply> <densa.ply> <salida.ply> <0 entera|1 lo que falta> [poses.f32]
//! Lo que hace `esc_figura_afina` después de la fotogrametría, con una malla de densa ya calculada (y las poses que dejó, de examples/densa).
use escaner_core::{colmap::read_photos, figura, mesh::Mesh};
use std::{path::Path, time::Instant};

fn main() {
    let v: Vec<String> = std::env::args().skip(1).collect();
    let (t, d) = (Instant::now(), Path::new(&v[0]));
    let lee = |p: &str| { let mut m = Mesh::read_ply(p).unwrap(); m.recompute_normals(); m };
    let (m, n, fotos) = (lee(&v[1]), lee(&v[2]), read_photos(d).unwrap());
    let s = figura::lee_siluetas(d, &d.join("masks")).unwrap();
    println!("{} siluetas, caja {:?}", s.len(), figura::caja(&m, &s));
    let poses: Vec<glam::Mat4> = match v.get(5) {
        Some(p) => std::fs::read(p).unwrap().chunks_exact(64).map(|b| glam::Mat4::from_cols_array(&std::array::from_fn(|i| f32::from_le_bytes(b[i * 4..i * 4 + 4].try_into().unwrap()))).transpose()).collect(),
        None => fotos.iter().map(|f| f.cam_to_world).collect(),
    };
    assert_eq!(poses.len(), fotos.len());
    let r = figura::termina(&m, &n, if v[4] == "0" { figura::Modo::Entera } else { figura::Modo::Falta }, &s, &fotos, &poses, d, &|_| true).unwrap().unwrap();
    if v[4] != "0" { assert!(r.positions[..m.positions.len()] == m.positions[..] && r.indices[..m.indices.len()] == m.indices[..], "ha tocado lo que había") }
    println!("{} triángulos en {:.1} s", r.indices.len() / 3, t.elapsed().as_secs_f32());
    r.write_ply(Path::new(&v[3])).unwrap();
}
