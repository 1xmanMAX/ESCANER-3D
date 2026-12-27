//! Repite una grabación (`esc_odo_grabar`) y escribe la trayectoria: t, estado, apoyo y la pose cámara → mundo (OpenCV) por filas.
//!   odometria grabacion.odo salida.txt [clave=valor…]
use escaner_core::odometria::{grabacion::{Lectora, Registro}, Ajustes, Odometria};
use std::io::Write;

fn main() {
    let a: Vec<String> = std::env::args().collect();
    let mut o = Ajustes::default();
    let (mut sin_ultra, mut sin_principal, mut confia, mut salta, mut final_) = (false, false, false, 1, true);
    let (mut desde, mut hasta) = (0f64, 1e9f64);
    let (mut refe, mut malla, mut poses) = (None, None, None::<String>);
    let mut lente = [escaner_core::odometria::Lente::default(); 2];
    for kv in &a[3..] {
        let (k, v) = kv.split_once('=').expect("clave=valor");
        if k == "desde" { desde = v.parse().unwrap(); continue }
        if k == "hasta" { hasta = v.parse().unwrap(); continue }
        if k == "poses" { poses = Some(v.to_string()); continue }
        if k == "malla" { malla = Some(v.to_string()); continue }
        if k == "ref" { refe = Some(v.to_string()); continue }
        if k == "lente" { let x: Vec<f32> = v.split(',').map(|x| x.parse().unwrap()).collect(); lente = std::array::from_fn(|i| escaner_core::odometria::Lente { f: x[3 * i], k1: x[3 * i + 1], k2: x[3 * i + 2] }); continue }
        let f: f32 = v.parse().unwrap();
        match k {
            "puntos" => o.puntos = f as usize, "lidar" => o.lidar = f as usize, "vale" => o.lidar_vale = f, "px" => o.s_px = f, "slidar" => o.s_lidar = f, "avance" => o.s_avance = f,
            "gravedad" => o.s_gravedad = f, "giro" => o.s_giro.0 = f, "giro2" => o.s_giro.1 = f, "scaras" => o.caras.0 = f, "caras" => o.caras.1 = f, "aparte" => o.aparte = f as usize, "espera" => o.espera = f > 0.0, "lectura" => o.lectura = f, "clave" => o.clave = (f, f), "retraso" => o.retraso = f as f64, "afina" => o.afina = f > 0.0, "voxel" => o.voxel = f,
            "ultra" => sin_ultra = f == 0.0, "principal" => sin_principal = f == 0.0, "confianza" => confia = f > 0.0, "salta" => salta = f as usize, "final" => final_ = f > 0.0,
            _ => panic!("no conozco {k}"),
        }
    }
    let (mut l, ext) = Lectora::nueva(std::io::BufReader::new(std::fs::File::open(&a[1]).unwrap())).unwrap();
    let mut odo = Odometria::nueva(ext.filter(|_| !sin_ultra), o);
    odo.lente = lente;
    let mut s = std::io::BufWriter::new(std::fs::File::create(&a[2]).unwrap());
    // Con las poses de otra pasada (su salida.txt), solo la malla.
    if let (Some(p), Some(f)) = (&poses, &malla) {
        let m: Vec<(f64, glam::Mat4)> = std::fs::read_to_string(p).unwrap().lines().map(|l| {
            let x: Vec<f64> = l.split_whitespace().map(|x| x.parse().unwrap()).collect();
            (x[0], glam::Mat4::from_cols_array(&std::array::from_fn(|i| x[6 + i] as f32)).transpose())
        }).collect();
        let mut j = 0;
        while let Some(r) = l.sigue().unwrap() {
            if let Registro::Fotograma(mut f) = r {
                while j + 1 < m.len() && m[j].0 < f.t - 1e-4 { j += 1 }
                if !confia { f.confianza = None }
                if (m[j].0 - f.t).abs() < 1e-3 && (desde..hasta).contains(&(f.t - m[0].0)) { odo.pon_mapa(&f, m[j].1) }
            }
        }
        let (m, c) = odo.funde_todo(0.01, false, &|_| true).unwrap();
        m.write_ply(f).unwrap();
        println!("malla: casa a {:.2} cm", c * 100.0);
        return;
    }
    let (mut n, mut ms, mut cuenta, mut filas) = (0, vec![], [0usize; 4], vec![]);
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
                filas.push(format!("{} {} {} {} {:.3}", p.estado as i32, i.vistos, i.buenos, i.puntos, i.solape));
            }
        }
    }
    if final_ {
        let t = std::time::Instant::now();
        println!("{}", odo.termina());
        println!("ajuste final: {:.1} s", t.elapsed().as_secs_f32());
    }
    let (mapas, bytes) = odo.rollo();
    let t = std::time::Instant::now();
    let v = odo.vista();
    println!("rollo: {mapas} mapas, {} MB; vista en directo: {} triángulos en {:.0} ms", bytes >> 20, v.indices.len() / 3, t.elapsed().as_secs_f32() * 1e3);
    drop(v);
    if let Some(f) = malla {
        let t = std::time::Instant::now();
        let (m, c) = odo.funde_todo(0.01, false, &|_| true).unwrap();
        m.write_ply(f).unwrap();
        println!("malla: casa a {:.2} cm, {:.1} s", c * 100.0, t.elapsed().as_secs_f32());
    }
    if let Some(r) = refe {
        // Trayectoria de ARKitScenes: t, eje·ángulo y traslación, mundo → cámara.
        let v: Vec<(f64, glam::Quat, glam::Vec3)> = std::fs::read_to_string(r).unwrap().lines().map(|l| {
            let x: Vec<f64> = l.split_whitespace().map(|x| x.parse().unwrap()).collect();
            let q = glam::Quat::from_scaled_axis(glam::DVec3::new(x[1], x[2], x[3]).as_vec3()).inverse();
            (x[0], q, -(q * glam::DVec3::new(x[4], x[5], x[6]).as_vec3()))
        }).collect();
        let en = |v: &[(f64, glam::Quat, glam::Vec3)], t: f64| {
            let i = v.partition_point(|x| x.0 <= t);
            let (a, b) = (v.get(i.checked_sub(1)?)?, v.get(i)?);
            let f = ((t - a.0) / (b.0 - a.0)) as f32;
            (b.0 - a.0 < 0.35).then(|| glam::Mat4::from_rotation_translation(a.1.slerp(b.1, f), a.2.lerp(b.2, f)))
        };
        let mia: Vec<_> = odo.poses.iter().map(|p| (p.t, glam::Quat::from_mat4(&p.m), p.m.w_axis.truncate())).collect();
        println!("juez, px (menos de 2 s, más de 10 s): ARKit {:?} | esta {:?}", odo.juzga(&|t| en(&v, t)), odo.juzga(&|t| en(&mia, t)));
    }
    for (p, f) in odo.poses.iter().zip(&filas) {
        writeln!(s, "{} {f} {}", p.t, p.m.transpose().to_cols_array().map(|x| format!("{x:.6}")).join(" ")).unwrap();
    }
    ms.sort_by(f32::total_cmp);
    println!("{} fotogramas: {:.0} ms de mediana, {:.0} el 5 % peor; arrancando {}, bien {}, dudosa {}, perdida {}", ms.len(), ms[ms.len() / 2], ms[ms.len() * 95 / 100], cuenta[0], cuenta[1], cuenta[2], cuenta[3]);
}
