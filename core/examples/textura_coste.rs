//! Lo que cuesta la textura tal como la pide la app: segundos, memoria máxima y el rato más largo sin atender a cancelar.
//!   cargo run --release --example textura_coste -- BASE malla.ply salida.ppm [max_lado=8192 [detalle=0.5]]
use escaner_core::{colmap::read_photos, mesh::Mesh, textura::{Opciones, lee_jpeg, texturiza}};
use std::{path::Path, sync::Mutex, time::Instant};

fn main() {
    let a: Vec<String> = std::env::args().skip(1).collect();
    let n = |i: usize, d: f32| a.get(i).map_or(d, |x| x.parse().unwrap());
    let base = Path::new(&a[0]);
    let (malla, fotos) = (Mesh::read_ply(&a[1]).unwrap(), read_photos(base).unwrap());
    let lee = |i: usize| lee_jpeg(&base.join("images").join(&fotos[i].name));
    let memoria = |k: &str| std::fs::read_to_string("/proc/self/status").unwrap().lines().find(|l| l.starts_with(k)).unwrap()[6..].trim().trim_end_matches(" kB").parse::<f32>().unwrap() / 1e3;
    let t = Instant::now();
    // Última llamada y el hueco más largo, con en qué punto del avance.
    let hueco = Mutex::new((Instant::now(), 0.0f32, 0.0f32, 0.0f32));
    let (tex, inf) = texturiza(&malla, &fotos, &lee, &Opciones { max_lado: n(3, 8192.0) as usize, detalle: n(4, 0.5), ..Default::default() }, &|x| {
        let mut h = hueco.lock().unwrap();
        let s = h.0.elapsed().as_secs_f32();
        if s > h.1 { (h.1, h.2) = (s, h.3) }
        if x > h.3 + 0.045 { println!("  {:3.0} %  {:5.0} s  ahora {:5.0} MB  máximo {:5.0} MB", x * 100.0, t.elapsed().as_secs_f32(), memoria("VmRSS"), memoria("VmHWM")); h.3 = x }
        h.0 = Instant::now();
        true
    }).unwrap();
    let h = hueco.lock().unwrap();
    println!("{} fotos, atlas {}×{}, sin foto {:.1} %: {:.0} s, máximo {:.0} MB; sin poder cancelar, hasta {:.1} s (al {:.0} %); fases {:?}", fotos.len(), tex.ancho, tex.alto, inf.sin_foto * 100.0, t.elapsed().as_secs_f32(), memoria("VmHWM"), h.1, h.2 * 100.0, inf.tiempos);
    let mut o = format!("P6\n{} {}\n255\n", tex.ancho, tex.alto).into_bytes();
    o.extend(&tex.atlas);
    std::fs::write(&a[2], o).unwrap();
}
