//! Coloca fotos sin poses:  coloca CARPETA_DE_FOTOS focal_en_píxeles SALIDA.txt [poses_iniciales.txt] [maximo=5000] [k=1] [todas=1] [afina=2] [seguidas=4]
//! Como la app, escribiendo sparse/0 dentro de la carpeta que tiene images/:  coloca carpeta=1 DATASET focal_o_0
//! SALIDA: «focal k error_px»; y por foto, «nombre r00 … r22 tx ty tz» (mundo a cámara) o «nombre -». Las iniciales, en ese mismo formato y sin la primera línea.
use escaner_core::colocar::{afina::Gris, candidatas, coloca, empareja, repasa, haces::Lente, sift, vistas::Pose};
use glam::{DMat3, DVec3};
use rayon::prelude::*;
use std::{fmt::Write, time::Instant};

fn main() {
    let a: Vec<String> = std::env::args().skip(1).collect(); let op = |k: &str, d: usize| a.iter().find_map(|x| x.strip_prefix(&format!("{k}="))).map_or(d, |v| v.parse().unwrap()); let sueltos: Vec<&String> = a.iter().filter(|x| !x.contains('=')).collect();
    if op("carpeta", 0) == 1 {
        let t = Instant::now(); let r = escaner_core::colocar::ffi::coloca_carpeta(std::path::Path::new(sueltos[0]), sueltos[1].parse().unwrap(), None, &|_| true);
        match r { Ok(Some(i)) => println!("{i:?} en {:.1} s", t.elapsed().as_secs_f32()), Ok(None) => unreachable!(), Err(e) => { println!("ERROR {e}"); std::process::exit(2) } }
        return;
    }
    let mut fs: Vec<_> = std::fs::read_dir(sueltos[0]).unwrap().map(|e| e.unwrap().path()).filter(|p| p.extension().is_some_and(|e| e == "jpg")).collect(); fs.sort(); let t = Instant::now();
    let fotos: Vec<(sift::Puntos, usize, usize, Gris)> = fs.par_iter().map(|f| {
        let b = std::fs::read(f).unwrap(); let mut d = zune_jpeg::JpegDecoder::new(zune_jpeg::zune_core::bytestream::ZCursor::new(&b)); let v = d.decode().unwrap(); let (w, h) = d.dimensions().unwrap(); let n = v.len() / (w * h);
        let g: Vec<u8> = v.chunks(n).map(|p| if n >= 3 { ((p[0] as u32 * 299 + p[1] as u32 * 587 + p[2] as u32 * 114 + 500) / 1000) as u8 } else { p[0] }).collect(); let s = sift::puntos(&g, w, h, op("maximo", 5000)); (s, w, h, Gris { w, h, paso: 1.0, v: g })
    }).collect();
    let (w, h) = (fotos[0].1 as f64, fotos[0].2 as f64); let (puntos, grises): (Vec<_>, Vec<_>) = fotos.into_iter().map(|f| (f.0, f.3)).unzip(); let t1 = t.elapsed().as_secs_f32();
    let l = Lente { f: sueltos[1].parse().unwrap(), k: 0.0, cx: w / 2.0, cy: h / 2.0 }; let n = puntos.len(); let todas: Vec<(usize, usize)> = if op("todas", 0) == 1 { (0..n).flat_map(|i| (i + 1..n).map(move |j| (i, j))).collect() } else { candidatas(&puntos, op("seguidas", 4)) }; let pares = empareja(&l, &puntos, &todas, &|_| true).unwrap(); let t2 = t.elapsed().as_secs_f32();
    let ini: Option<Vec<Pose>> = sueltos.get(3).map(|f| std::fs::read_to_string(f).unwrap().lines().map(|l| { let v: Vec<f64> = l.split_whitespace().skip(1).map(|x| x.parse().unwrap()).collect(); Pose { r: DMat3::from_cols_slice(&v[..9]).transpose(), t: DVec3::from_slice(&v[9..]) } }).collect());
    let mut r = coloca(&puntos, &pares, l, ini.as_deref(), op("k", 0) == 1, &|_| true);
    if let (Some(r), n @ 1..) = (&mut r, op("afina", 0)) { let (t, e) = (Instant::now(), r.error); let p = repasa(r, &grises, l.f, op("k", 0) == 1, n); println!("afinar: encaja el {:.0} %, error {e:.2} → {:.2} px, {:.1} s", 100.0 * p, r.error, t.elapsed().as_secs_f32()); }
    let mut s = String::new();
    println!("{n} fotos, {:.0} puntos por foto en {t1:.1} s; {} de {} parejas en {:.1} s; colocar {:.1} s", puntos.iter().map(|p| p.p.len()).sum::<usize>() as f32 / n as f32, pares.len(), todas.len(), t2 - t1, t.elapsed().as_secs_f32() - t2);
    match r {
        None => { println!("no se ha podido"); writeln!(s, "nan 0 nan").unwrap(); for f in &fs { writeln!(s, "{} -", f.file_name().unwrap().to_str().unwrap()).unwrap(); } }
        Some(r) => {
            println!("{} puestas, {} puntos, error mediano {:.2} px, focal {:.1}, k {:.4}", r.puestas(), r.pistas.len(), r.error, r.lente.f, r.lente.k); writeln!(s, "{} {} {}", r.lente.f, r.lente.k, r.error).unwrap();
            if op("puntos", 0) == 1 { let mut q = String::new(); for p in r.poses.iter().flatten() { let c = p.centro(); writeln!(q, "c {} {} {}", c.x, c.y, c.z).unwrap(); } for x in r.pistas.iter().filter_map(|p| p.x) { writeln!(q, "x {} {} {}", x.x, x.y, x.z).unwrap(); } std::fs::write(format!("{}.xyz", sueltos[2]), q).unwrap(); }
            for (f, p) in fs.iter().zip(&r.poses) { write!(s, "{}", f.file_name().unwrap().to_str().unwrap()).unwrap(); match p { None => writeln!(s, " -").unwrap(), Some(p) => { for v in p.r.transpose().to_cols_array().iter().chain(&p.t.to_array()) { write!(s, " {v}").unwrap(); } s.push('\n'); } } }
        }
    }
    std::fs::write(sueltos[2], s).unwrap();
}
