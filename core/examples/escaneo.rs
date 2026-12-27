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
        let f: f32 = v.parse().unwrap();
        match k { "contrasta" => {} "focal" => o.s_lente[0] = f, "caras" => o.caras.1 = f, "scaras" => o.caras.0 = f, "px" => o.s_px = f, "puntos" => o.puntos = f as usize, "giro" => o.s_giro.0 = f, "paso" => o.s_paso.0 = f, "paso2" => o.s_paso.1 = f, _ => panic!("no conozco {k}") }
    }
    let mut e = Escaneo::lee(Path::new(&a[1]), o).unwrap();
    e.contrasta = !a.iter().any(|x| x == "contrasta=0");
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
    // Las poses corregidas, cámara a mundo, por filas (para paredes.py).
    std::fs::write(out.join("poses.f32"), ahora.iter().flat_map(|m| m.transpose().to_cols_array()).flat_map(f32::to_le_bytes).collect::<Vec<u8>>()).unwrap();
    m0.write_ply(out.join("antes.ply")).unwrap();
    e.funde(&ahora, voxel, objeto).write_ply(out.join("despues.ply")).unwrap();
}
