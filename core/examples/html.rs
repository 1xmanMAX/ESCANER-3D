//! html <.esc3d | .foto3d | carpeta de un recorrido | .ply> <salida.html> [título]
use escaner_core::{html, mesh::Mesh};
fn main() {
    let a: Vec<String> = std::env::args().skip(1).collect();
    let t = a.get(2).map_or("Escaneo 3D", |s| s);
    let h = if a[0].ends_with(".ply") { html::de_malla(&Mesh::read_ply(&a[0]).unwrap(), t) } else { html::de_archivo(a[0].as_ref(), t) }.unwrap();
    println!("{:.2} MB", h.len() as f32 / 1e6);
    std::fs::write(&a[1], h).unwrap();
}
