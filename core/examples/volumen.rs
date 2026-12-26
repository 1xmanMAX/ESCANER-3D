//! Optimiza forma y color contra las fotos (`volumen_fotos`) y guarda la malla y las vistas apartadas (1 de cada 8).
//!   cargo run --release --example volumen -- CASO salida x0,y0,z0,x1,y1,z1 [clave=valor…]
//! CASO lo prepara pruebas/alineado/comparar.py. Claves: vox, pasos, beta0, beta1, lr0, lr1, eik, suave, rayos, malla (otra partida: solo fotos), inicio, poses=exactas|nada|fichero, apego, limite, sobre, afina, cadena, relieve, prolonga, tex.
mod comun;
use comun::*;
use escaner_core::colmap::{Photo, read_photos};
use escaner_core::{acabado, relieve};
use escaner_core::mesh::Mesh;
use escaner_core::grabacion::lee_npy;
use escaner_core::textura::{Imagen, Opciones, lee_jpeg, poses_alineadas, texturiza};
use escaner_core::volumen_fotos::{Nivel, Parametros, Puntos, Vista, Volumen, optimiza, pon_fondo};
use glam::{DVec3, Mat4, Vec3};
use rayon::prelude::*;
use std::{collections::HashMap, path::Path, time::Instant};

fn ppm(p: &Path, w: usize, h: usize, rgb: impl Iterator<Item = f32>) {
    let mut o = format!("P6\n{w} {h}\n255\n").into_bytes();
    o.extend(rgb.map(|x| (x.clamp(0.0, 1.0) * 255.0) as u8));
    std::fs::write(p, o).unwrap();
}

/// Lo que cae en la caja (con 2 cm de margen).
fn zona(m: &Mesh, lo: Vec3, hi: Vec3) -> Mesh {
    let mut z = Mesh::default();
    let mut id = vec![u32::MAX; m.positions.len()];
    let cae = |i: u32| { let p = Vec3::from(m.positions[i as usize]); p.cmpge(lo - 0.02).all() && p.cmple(hi + 0.02).all() };
    for t in m.indices.chunks_exact(3).filter(|t| t.iter().all(|&i| cae(i))) {
        for &i in t {
            if id[i as usize] == u32::MAX { id[i as usize] = z.positions.len() as u32; z.positions.push(m.positions[i as usize]); z.colors.push(m.colors[i as usize]); }
            z.indices.push(id[i as usize]);
        }
    }
    z.recompute_normals();
    z
}

fn main() {
    let a: Vec<String> = std::env::args().skip(1).collect();
    let (caso, sal) = (Path::new(&a[0]), Path::new(&a[1]));
    std::fs::create_dir_all(sal).unwrap();
    let z: Vec<f32> = a[2].split(',').map(|x| x.parse().unwrap()).collect();
    let (lo, hi) = (Vec3::new(z[0], z[1], z[2]), Vec3::new(z[3], z[4], z[5]));
    let kv: HashMap<&str, &str> = a[3..].iter().filter_map(|x| x.split_once('=')).collect();
    let f = |k: &str, d: f32| kv.get(k).map_or(d, |x| x.parse().unwrap());
    let todas = read_photos(caso).unwrap();
    let verdad = read_photos(&caso.join("exactas")).unwrap();
    // `malla`: otra partida en vez del LiDAR (por ejemplo, de una red con solo las fotos).
    let malla = Mesh::read_ply(kv.get("malla").map_or(caso.join("malla.ply"), |p| p.into())).unwrap();
    let imgs: Vec<Imagen> = todas.par_iter().map(|f| lee_jpeg(&caso.join("images").join(&f.name)).unwrap()).collect();
    let (fuera, dentro): (Vec<usize>, Vec<usize>) = (0..todas.len()).partition(|i| i % 8 == 4);
    let sel = |l: &[Photo]| -> Vec<Photo> { dentro.iter().map(|&i| l[i].clone()).collect() };
    let (mut l, real) = (sel(&todas), sel(&verdad));
    let t = Instant::now();
    match kv.get("poses").copied() {
        Some("exactas") => l = real.clone(),
        Some("nada") => {}
        // Fichero con una matriz 4×4 (cámara → mundo, por filas) por foto.
        Some(p) => {
            let t = std::fs::read_to_string(p).unwrap();
            let todas: Vec<Vec<f32>> = t.lines().map(|l| l.split_whitespace().map(|x| x.parse().unwrap()).collect()).collect();
            dentro.iter().zip(&mut l).for_each(|(&i, f)| f.cam_to_world = Mat4::from_cols_slice(&todas[i]).transpose());
        }
        _ => poses_alineadas(&malla, &l.clone(), &|i| Ok(imgs[dentro[i]].clone()), &|_| true).unwrap().iter().zip(&mut l).for_each(|(p, f)| f.cam_to_world = mat(p)),
    }
    println!("poses {:.1} s", t.elapsed().as_secs_f32());
    let puntos = |l: &[Photo]| -> Vec<DVec3> {
        l.iter().flat_map(|f| { let m = f.cam_to_world.as_dmat4(); let o = m.w_axis.truncate(); [o, o + m.z_axis.truncate(), o + m.x_axis.truncate() * 0.3] }).collect()
    };
    let (q, d) = encaja(&puntos(&real), &puntos(&l));
    let g = Mat4::from_rotation_translation(q.as_quat(), d.as_vec3());
    let haz = |i: usize, pose: Mat4| Vista { w: imgs[i].w, h: imgs[i].h, k: todas[i].intrinsics, cam_to_world: pose, rgb: imgs[i].rgb.iter().map(|x| *x as f32 / 255.0).collect(), fondo: vec![f32::NAN; imgs[i].rgb.len()] };
    let mut vistas: Vec<Vista> = dentro.iter().zip(&l).map(|(&i, f)| haz(i, f.cam_to_world)).collect();
    if f("fondo", 1.0) > 0.0 { pon_fondo(&malla, &mut vistas, lo, hi) }
    let (vox, pasos) = (f("vox", 0.003), f("pasos", 100.0) as usize);
    let (b0, b1, l0, l1) = (f("beta0", 0.7), f("beta1", 0.3), f("lr0", 0.08), f("lr1", 0.02));
    // Hasta tres niveles: vóxel doble con fotos borrosas, vóxel doble y vóxel final.
    let n = |v: f32, pixel: f32, p: f32, b: (f32, f32)| Nivel { voxel: v, pixel, pasos: (p * pasos as f32) as usize, beta: (b.0 * v, b.1 * v), lr: (l0, l1), suave: if v > 1.5 * vox { f("suave0", 0.04) } else { f("suave", 0.1) } };
    let mut niveles = vec![n(2.0 * vox, 0.9 * vox, 1.0, (b0, b1)), n(vox, 0.45 * vox, 1.0, (b0, b1))];
    if f("borroso", 0.0) > 0.0 { niveles.insert(0, n(2.0 * vox, 1.8 * vox, f("borroso", 1.0), (f("beta00", 1.0), b0))) }
    // Con una partida buena basta el nivel fino.
    if f("fino", 0.0) > 0.0 { niveles.drain(..niveles.len() - 1); }
    let par = Parametros { niveles, eikonal: f("eik", 0.1), piso: f("piso", 1.0), apego: f("apego", 0.0), limite: f("limite", f32::INFINITY), sobre_partida: f("sobre", 0.0) > 0.0, rayos: f("rayos", 120_000.0) as usize };
    // Las dos con textura, solo en la zona: la habitación entera no cabe en memoria a escala 2.
    let base = zona(&malla, lo, hi);
    let fotos: Vec<acabado::Vista> = vistas.par_iter().map(|v| {
        let mut o = Vista { w: v.w, h: v.h, k: v.k, cam_to_world: v.cam_to_world, rgb: v.rgb.clone(), fondo: v.fondo.clone() };
        while o.w > 1100 { o = o.mitad() }
        acabado::Vista { w: o.w, h: o.h, gris: o.rgb.chunks_exact(3).map(|c| ((c[0] * 0.299 + c[1] * 0.587 + c[2] * 0.114) * 255.0) as u8).collect(), k: o.k, cam_a_mundo: o.cam_to_world }
    }).collect();
    let t = Instant::now();
    let mut malla = malla;
    if f("relieve", 0.0) > 0.0 {
        // Sin red: solo fotos y LiDAR, como `esc_relieve` cuando no hay modelo.
        malla = relieve::funde(&malla, &fotos, &[], &relieve::Parametros { vueltas: 5, delante: 0.10, ..Default::default() }, &|_| true).unwrap().0;
    }
    if f("afina", 1.0) > 0.0 {
        let z = zona(&malla, lo, hi);
        malla = z;
        let par = acabado::Parametros { alcance: f("alcance", 0.02), ..Default::default() };
        let (m, i) = acabado::acaba(&malla, &fotos, &par, &|_| true).unwrap();
        println!("{i:?}");
        let z = m;
        malla = z;
    }
    malla.write_ply(sal.join("previa.ply")).unwrap();
    println!("previa {:.1} s", t.elapsed().as_secs_f32());
    let inicio = kv.get("inicio").map_or(malla, |p| Mesh::read_ply(p).unwrap());
    let t = Instant::now();
    let mut ini = Puntos::de_malla(&inicio, &vistas, vox.min(0.004) * 0.8, lo, hi);
    let puestos = ini.prolonga(lo, hi, 0.004, f("prolonga", 30.0) as usize);
    println!("prolongados {puestos} de {} · {:.1} s", ini.p.len(), t.elapsed().as_secs_f32());
    Volumen::de_puntos(&ini, par.niveles[0].voxel, lo, hi).malla().write_ply(sal.join("inicio.ply")).unwrap();
    let t = Instant::now();
    let mut paso = 0;
    let mut dice = |x: f32, e: f32| {
        paso += 1;
        if paso % 20 == 1 { println!("{:3.0} %  error {:.4}  {:.1} s", x * 100.0, e, t.elapsed().as_secs_f32()) }
        true
    };
    let afina = |m: &Mesh, alcance: f32| acabado::acaba(m, &fotos, &acabado::Parametros { alcance, ..Default::default() }, &|_| true).unwrap().0;
    let v = if f("cadena", 1.0) > 0.0 && par.niveles.len() > 1 {
        // Volumen grueso → afinar por parches → volumen fino.
        let u = par.niveles.len() - 1;
        let a = Parametros { niveles: par.niveles[..u].to_vec(), ..par.clone() };
        let m = afina(&optimiza(&ini, &vistas, lo, hi, &a, &mut dice).unwrap().malla(), f("alcance2", 0.012));
        m.write_ply(sal.join("media.ply")).unwrap();
        optimiza(&Puntos::de_malla(&m, &vistas, vox.min(0.004) * 0.8, lo, hi), &vistas, lo, hi, &Parametros { niveles: vec![par.niveles[u]], ..par.clone() }, &mut dice).unwrap()
    } else {
        optimiza(&ini, &vistas, lo, hi, &par, &mut dice).unwrap()
    };
    println!("optimizar {:.1} s", t.elapsed().as_secs_f32());
    let m = v.malla();
    m.write_ply(sal.join("volumen.ply")).unwrap();
    let m = if f("alcance3", 0.0) > 0.0 { afina(&m, f("alcance3", 0.0)) } else { m };
    m.write_ply(sal.join("malla.ply")).unwrap();
    // Las dos mallas con la textura de siempre, para compararlas en las fotos apartadas.
    let t = Instant::now();
    let op = Opciones { alinear: false, ..Default::default() };
    let tex: Vec<_> = if f("tex", 1.0) > 0.0 { [("b", &base), ("m", &m)].map(|(n, m)| (n, texturiza(m, &l, &|i| Ok(imgs[dentro[i]].clone()), &op, &|_| true).unwrap().0)).into() } else { vec![] };
    println!("texturas {:.1} s", t.elapsed().as_secs_f32());
    for &i in &fuera {
        let x = haz(i, g * verdad[i].cam_to_world);
        ppm(&sal.join(format!("v{i:03}.ppm")), x.w, x.h, v.dibuja(&x, b1 * vox).into_iter());
        ppm(&sal.join(format!("f{i:03}.ppm")), x.w, x.h, x.rgb.iter().copied());
        for (n, m) in &tex { ppm(&sal.join(format!("{n}{i:03}.ppm")), x.w, x.h, comun::vista(m, x.cam_to_world, x.k, x.w, x.h).into_iter().map(|c| c as f32 / 255.0)) }
        // Fotos reales: la máscara del objeto viene hecha.
        let mascara = caso.join("z").join(Path::new(&todas[i].name).with_extension("pgm"));
        if mascara.exists() { std::fs::copy(mascara, sal.join(format!("z{i:03}.pgm"))).unwrap(); continue }
        // Píxeles cuya superficie verdadera está en la zona.
        let (z, w, h) = lee_npy(&caso.join("verdad").join(Path::new(&todas[i].name).with_extension("npy"))).unwrap();
        let mut o = format!("P5\n{} {}\n255\n", x.w, x.h).into_bytes();
        o.extend((0..x.w * x.h).map(|j| {
            let (a, b) = (j % x.w, j / x.w);
            let p = verdad[i].cam_to_world.transform_point3(x.k.unproject(a as f32 + 0.5, b as f32 + 0.5, z[b * h / x.h * w + a * w / x.w]));
            if p.cmpge(lo).all() && p.cmple(hi).all() { 255u8 } else { 0 }
        }));
        std::fs::write(sal.join(format!("z{i:03}.pgm")), o).unwrap();
    }
}
