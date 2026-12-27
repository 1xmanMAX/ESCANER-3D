//! Rehace un escaneo de ARKit (`esc_rehace`): escaneo <carpeta> <salida> [vóxel=0.005] [objeto=1] [clave=valor…]. Deja antes.ply y despues.ply, la use o no la app.
use escaner_core::odometria::escaneo::Escaneo;
use std::path::Path;

fn main() {
    let a: Vec<String> = std::env::args().collect();
    let voxel: f32 = a.get(3).map_or(0.005, |x| x.parse().unwrap());
    let objeto = a.get(4).is_none_or(|x| x == "1");
    let out = Path::new(&a[2]);
    std::fs::create_dir_all(out).unwrap();
    let t = std::time::Instant::now();
    let mut o = Escaneo::ajustes();
    for kv in a.iter().skip(5) {
        let (k, v) = kv.split_once('=').unwrap();
        if k == "lente" { continue }
        let f: f32 = v.parse().unwrap();
        match k { "contrasta" | "metro" | "malla" | "pistas" | "spista" => {} "focal" => o.s_lente[0] = f, "caras" => o.caras.1 = f, "scaras" => o.caras.0 = f, "px" => o.s_px = f, "puntos" => o.puntos = f as usize, "giro" => o.s_giro.0 = f, "paso" => o.s_paso.0 = f, "paso2" => o.s_paso.1 = f, _ => panic!("no conozco {k}") }
    }
    let mut e = Escaneo::lee(Path::new(&a[1]), o, a.iter().any(|x| x == "pistas=1")).unwrap();
    if let Some(x) = a.iter().find_map(|x| x.strip_prefix("lente=")) { let v: Vec<f32> = x.split(',').map(|x| x.parse().unwrap()).collect(); e.s_lente = [v[0], v[1], v[2]] }
    if let Some(x) = a.iter().find_map(|x| x.strip_prefix("spista=")) { e.s_pista = x.parse().unwrap() }
    e.contrasta = !a.iter().any(|x| x == "contrasta=0");
    e.metro_lidar = a.iter().any(|x| x == "metro=1");
    let antes = e.antes();
    println!("{} fotos, {:.1} s en leer", antes.len(), t.elapsed().as_secs_f32());
    let (x, m0) = (e.casa(&antes), e.funde(&antes, voxel, objeto));
    let t = std::time::Instant::now();
    println!("{} | {:.1} s", e.corrige(), t.elapsed().as_secs_f32());
    let ahora = e.poses();
    let mueve = |i: usize| antes[i].w_axis.truncate().distance(ahora[i].w_axis.truncate()) * 100.0;
    let y = e.casa(&ahora);
    println!("la profundidad casa a {:.2} → {:.2} cm (p90 {:.1} → {:.1}); cámaras movidas {:.1} cm de media, {:.1} la que más", x.0 * 100.0, y.0 * 100.0, x.1 * 100.0, y.1 * 100.0,
        (0..antes.len()).map(mueve).sum::<f32>() / antes.len() as f32, (0..antes.len()).map(mueve).fold(0.0, f32::max));
    let txt: String = ahora.iter().zip(&e.nombres).map(|(m, n)| format!("{n} {}\n", m.transpose().to_cols_array().map(|x| format!("{x:.7}")).join(" "))).collect();
    std::fs::write(out.join("poses.txt"), txt).unwrap();
    std::fs::write(out.join("puntos.f32"), e.puntos().iter().flat_map(|p| p.to_array()).flat_map(f32::to_le_bytes).collect::<Vec<u8>>()).unwrap();
    // Las poses corregidas, cámara a mundo, por filas (para paredes.py).
    std::fs::write(out.join("poses.f32"), ahora.iter().flat_map(|m| m.transpose().to_cols_array()).flat_map(f32::to_le_bytes).collect::<Vec<u8>>()).unwrap();
    if a.iter().any(|x| x == "malla=0") { return }
    m0.write_ply(out.join("antes.ply")).unwrap();
    e.funde(&ahora, voxel, objeto).write_ply(out.join("despues.ply")).unwrap();
}
