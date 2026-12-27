//! Una parada con las dos cámaras: `esfera <dataset> <malla.ply> <salida.jpg> [ancho=5120 ajusta=1 solo=u|p giro=… nitidez=… borde=… fijo=… color=… suave=…]`.
use escaner_core::{colmap::read_photos, esfera::*, mesh::Mesh, panorama::escribe_jpeg, textura::lee_jpeg};
use std::path::Path;

fn main() {
    let a: Vec<String> = std::env::args().skip(1).collect();
    let t = |k: &str| a[3..].iter().find_map(|x| x.strip_prefix(k)?.strip_prefix('='));
    let f = |k: &str, d: f32| t(k).map_or(d, |x| x.parse().unwrap());
    let d = Path::new(&a[0]);
    let mut fotos = read_photos(d).unwrap();
    if let Some(s) = t("solo") { fotos.retain(|f| f.name.starts_with('u') == (s == "u")) }
    // Solo las fotos de alrededor de un sitio.
    if t("x").is_some() { let c = glam::Vec3::new(f("x", 0.0), f("y", 0.0), f("z", 0.0)); fotos.retain(|p| p.cam_to_world.w_axis.truncate().distance(c) < 0.7) }
    let m = Mesh::read_ply(&a[1]).unwrap();
    let b = Pesos::default();
    let p = Pesos { giro: f("giro", b.giro), nitidez: f("nitidez", b.nitidez), borde: f("borde", b.borde), goma: f("goma", b.goma), fijo: f("fijo", b.fijo), color: f("color", b.color), suave: f("suave", b.suave), tapa: f("tapa", 1.0) > 0.0, casar: f("casar", 1.0) > 0.0, ultra: f("ultra", b.ultra), cerca: f("cerca", b.cerca), nudos: f("nudos", b.nudos), resto: f("resto", b.resto), junta: f("junta", b.junta), rigidez: escaner_core::rectas::Rigidez { suave: f("rigida", b.rigidez.suave), recta: f("recta", b.rigidez.recta), creible: f("creible", b.rigidez.creible) } };
    let i = std::time::Instant::now();
    let h = parada(&fotos, &|i| lee_jpeg(&d.join("images").join(&fotos[i].name)), &m, f("ancho", 5120.0) as usize, &p, f("ajusta", 1.0) > 0.0, &|_| true).unwrap().unwrap();
    println!("{:?}\nlentes {:?}\npaso {:?} {:?}", h.cuentas, h.rig.lentes, h.rig.paso.t, glam::DQuat::from_mat3(&h.rig.paso.r).to_scaled_axis() * 57.3);
    println!("costura: mediana {:.1}, 90 % {:.1} px (de 8192); visto {:.1} %; {:.1} s", h.costura[0], h.costura[1], h.p.visto * 100.0, i.elapsed().as_secs_f32());
    println!("rectas: flecha de lo cercano {:.2} / {:.2} / {:.2} % (mediana, 90, 97), de todo {:.2} % (97); perdidos {:?}", h.rectitud[0], h.rectitud[1], h.rectitud[2], h.rectitud[3], PERDIDOS);
    escribe_jpeg(Path::new(&a[2]), &h.p.rgb, h.p.w, h.p.h, 92, true).unwrap();
    // Para depurar: qué foto pinta cada celda (u16, 1024×512).
    if let Some(q) = t("quien") { std::fs::write(q, h.quien.iter().flat_map(|q| q.to_le_bytes()).collect::<Vec<u8>>()).unwrap(); println!("{}", fotos.iter().enumerate().map(|(i, f)| format!("{i}={}", f.name)).collect::<Vec<_>>().join(" ")) }
}
