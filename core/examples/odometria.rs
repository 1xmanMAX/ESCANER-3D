//! Repite una grabación (`esc_odo_grabar`) y escribe la trayectoria: t, estado, apoyo y la pose cámara → mundo (OpenCV) por filas.
//!   odometria grabacion.odo salida.txt [clave=valor…]
use escaner_core::odometria::{grabacion::{Lectora, Registro}, Ajustes, Odometria};
use std::io::Write;

fn main() {
    let a: Vec<String> = std::env::args().collect();
    let mut o = Ajustes::default();
    let (mut sin_ultra, mut sin_principal, mut confia, mut salta) = (false, false, false, 1);
    for kv in &a[3..] {
        let (k, v) = kv.split_once('=').expect("clave=valor");
        let f: f32 = v.parse().unwrap();
        match k {
            "puntos" => o.puntos = f as usize, "lidar" => o.lidar = f as usize, "vale" => o.lidar_vale = f, "px" => o.s_px = f, "slidar" => o.s_lidar = f, "avance" => o.s_avance = f,
            "gravedad" => o.s_gravedad = f, "giro" => o.s_giro.0 = f, "giro2" => o.s_giro.1 = f, "lectura" => o.lectura = f, "retraso" => o.retraso = f as f64, "afina" => o.afina = f > 0.0, "voxel" => o.voxel = f,
            "ultra" => sin_ultra = f == 0.0, "principal" => sin_principal = f == 0.0, "confianza" => confia = f > 0.0, "salta" => salta = f as usize,
            _ => panic!("no conozco {k}"),
        }
    }
    let (mut l, ext) = Lectora::nueva(std::io::BufReader::new(std::fs::File::open(&a[1]).unwrap())).unwrap();
    let mut odo = Odometria::nueva(ext.filter(|_| !sin_ultra), o);
    let mut s = std::io::BufWriter::new(std::fs::File::create(&a[2]).unwrap());
    let (mut n, mut ms, mut cuenta) = (0, vec![], [0usize; 4]);
    while let Some(r) = l.sigue().unwrap() {
        match r {
            Registro::Imu(m) => odo.imu(m),
            Registro::Fotograma(mut f) => {
                n += 1;
                if (n - 1) % salta != 0 { continue }
                if sin_principal { f.principal = None }
                // La app no la recibe: AVFoundation no la da.
                if !confia { f.confianza = None }
                let t = std::time::Instant::now();
                let p = odo.fotograma(&f);
                ms.push(t.elapsed().as_secs_f32() * 1e3);
                cuenta[p.estado as usize] += 1;
                let i = odo.informe;
                let m = p.m.transpose().to_cols_array();
                writeln!(s, "{} {} {} {} {} {:.3} {}", p.t, p.estado as i32, i.vistos, i.buenos, i.puntos, i.solape, m.map(|x| format!("{x:.6}")).join(" ")).unwrap();
            }
        }
    }
    ms.sort_by(f32::total_cmp);
    println!("{} fotogramas: {:.0} ms de mediana, {:.0} el 5 % peor; arrancando {}, bien {}, dudosa {}, perdida {}", ms.len(), ms[ms.len() / 2], ms[ms.len() * 95 / 100], cuenta[0], cuenta[1], cuenta[2], cuenta[3]);
}
