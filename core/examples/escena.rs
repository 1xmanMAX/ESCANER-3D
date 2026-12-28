//! Entrena una escena de gaussianas con un dataset (images/ y sparse/0, con points3D.txt o init.ply) y la pinta desde las cámaras de otro, para medirla en fotos apartadas.
//!   escena ENTRENA PRUEBA SALIDA [nivel=0] [pasos=0] [lado=0] [pinta=960]     → SALIDA/pinta/<foto>.png y el PLY
//! nivel: el preajuste de la app (0 = vista previa, 1 = estándar…); pasos y lado lo cambian. pinta: lado de las imágenes para medir. ply=RUTA: no entrena, solo pinta ese PLY.
use escaner_core::{splat::{TrainOptions, train}, splat_geometry::render_photos_at};
use std::{path::Path, sync::atomic::AtomicBool};

/// MB de este proceso según Linux: VmHWM = pico; RssAnon = lo que hay ahora sin contar archivos. Con la GPU por software incluye su memoria.
fn mb(k: &str) -> u64 { std::fs::read_to_string("/proc/self/status").ok().and_then(|s| s.lines().find_map(|l| l.strip_prefix(k)?.trim_start_matches(':').split_whitespace().next()?.parse::<u64>().ok())).unwrap_or(0) / 1024 }

fn main() {
    let a: Vec<String> = std::env::args().skip(1).collect(); let op = |k: &str| a.iter().find_map(|x| x.strip_prefix(&format!("{k}="))).map_or(0u32, |v| v.parse().unwrap()); let s = Path::new(&a[2]);
    let mut o = TrainOptions::preset(op("nivel"), s.join("ply")); if op("pasos") > 0 { o.total_steps = op("pasos"); } if op("lado") > 0 { o.max_resolution = op("lado"); }
    let (t, mut n, mut ultimo) = (std::time::Instant::now(), 0, 0); let hecho = a.iter().find_map(|x| x.strip_prefix("ply=")).map(std::path::PathBuf::from); let ply = if let Some(p) = hecho { p } else { train(Path::new(&a[0]), &o, &AtomicBool::new(false), &AtomicBool::new(false), |p| { n = n.max(p.num_splats); if p.iter >= ultimo + 500 { ultimo = p.iter; eprintln!("paso {} de {}, {} gaussianas, {:.0} s, {} MB ahora, pico {} MB", p.iter, p.total, p.num_splats, p.elapsed_s, mb("RssAnon"), mb("VmHWM")); } }).unwrap() };
    println!("{} pasos, {n} gaussianas, {:.0} s, {:.1} MB, pico de memoria {} MB", o.total_steps, t.elapsed().as_secs_f32(), std::fs::metadata(&ply).unwrap().len() as f32 / 1e6, mb("VmHWM")); let d = s.join("pinta"); std::fs::create_dir_all(&d).unwrap();
    render_photos_at(Path::new(&a[1]), &ply, if op("pinta") > 0 { op("pinta") as f32 } else { 960.0 }, usize::MAX, |v, w, h, px| { let b: Vec<u8> = px.chunks_exact(4).flat_map(|p| [p[0], p[1], p[2]].map(|c| (c.clamp(0.0, 1.0) * 255.0).round() as u8)).collect(); image::RgbImage::from_raw(w as u32, h as u32, b).unwrap().save(d.join(&v.name).with_extension("png")).unwrap(); }).unwrap();
}
