//! Prepara una captura propia para entrenar EscDepth: proyecta el TSDF del escaneo completo en cada
//! foto y guarda la profundidad de referencia junto al LiDAR que grabó la app.
//!
//! cargo run --release --example exportar_entrenamiento -- <carpeta de la sección> [ancho=1008] [alto=756]
//!
//! Por cada foto escribe `entrenamiento/<nombre>.gt` (f32, ancho×alto, metros, 0 = sin dato) y
//! `entrenamiento/indice.csv` con nombre, tamaño e intrínsecos a esa resolución.

use escaner_core::camera::Intrinsics;
use escaner_core::{colmap::read_photos, raycast::raycast, tsdf::TsdfVolume};
use std::fmt::Write;
use std::path::PathBuf;

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let dir = PathBuf::from(args.first().ok_or("falta la carpeta de la sección")?);
    let (w, h) = (args.get(1).map_or(Ok(1008), |v| v.parse())?, args.get(2).map_or(Ok(756), |v| v.parse())?);
    let vol = TsdfVolume::load(&dir.join("tsdf.bin"))?;
    let out = dir.join("dataset/entrenamiento");
    std::fs::create_dir_all(&out)?;
    let mut index = String::from("nombre,ancho,alto,fx,fy,cx,cy\n");
    let photos = read_photos(&dir.join("dataset"))?;
    for p in &photos {
        let (sx, sy) = (w as f32 / p.width as f32, h as f32 / p.height as f32);
        let k = Intrinsics { fx: p.intrinsics.fx * sx, fy: p.intrinsics.fy * sy, cx: p.intrinsics.cx * sx, cy: p.intrinsics.cy * sy };
        // Peso alto: solo superficie vista muchas veces, que es la que sirve de verdad.
        let view = raycast(&vol, k, p.cam_to_world, w, h, 3.0);
        let bytes: Vec<u8> = view.depth.iter().flat_map(|d| d.to_le_bytes()).collect();
        std::fs::write(out.join(format!("{}.gt", p.name)), bytes)?;
        writeln!(index, "{},{w},{h},{},{},{},{}", p.name, k.fx, k.fy, k.cx, k.cy)?;
    }
    std::fs::write(out.join("indice.csv"), index)?;
    println!("{} fotos → {}", photos.len(), out.display());
    Ok(())
}
