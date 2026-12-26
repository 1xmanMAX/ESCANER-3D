//! Superficie falsa junto a los cantos y color que no le toca, contra la verdad de pruebas/escaneo_virtual.
//!   cargo run --release --example bordes -- CASO variante [variante…]
//! Variantes: `antes` (sin reverso), `reverso`, `ligera` (aligerada, como en la app), `nivelar=0`, `sueltas=600` (quitar trozos con menos triángulos), unidas con `+`. CASO lo prepara pruebas/alineado/comparar.py.
//!
//! «Canto» = a menos de 4 cm de un salto de profundidad de más de 2 cm en alguna foto. «Color ajeno» = el color pintado no se parece a
//! ninguno de los que hay de verdad a menos de 6 mm de ese sitio.
mod comun;
use comun::*;
use escaner_core::colmap::{Photo, read_photos};
use escaner_core::grabacion::lee_npy;
use escaner_core::mesh::Mesh;
use escaner_core::notas;
use escaner_core::spatial::HashGrid;
use escaner_core::textura::{Imagen, Opciones, lee_jpeg, poses_alineadas, texturiza};
use glam::{DVec3, IVec3, Mat4, Vec2, Vec3};
use rayon::prelude::*;
use rustc_hash::FxHashMap;
use std::path::Path;
use std::time::Instant;

struct Verdad {
    p: Vec<Vec3>,
    c: Vec<Vec3>,
    n: Vec<Vec3>,
    canto: Vec<bool>,
    rejilla: HashGrid,
    cantos: Vec<Vec3>,
    rejilla_cantos: HashGrid,
}

/// Todo lo que las fotos ven de verdad en la zona, en el marco del modelo.
fn verdad(caso: &Path, fotos: &[Photo], imgs: &[Imagen], g: Mat4, radio: f32) -> Verdad {
    let l: Vec<(IVec3, Vec3, Vec3, bool, Vec3)> = fotos.par_iter().zip(imgs).flat_map_iter(|(f, img)| {
        let (z, w, h) = lee_npy(&caso.join("verdad").join(Path::new(&f.name).with_extension("npy"))).unwrap();
        let mut o = Vec::new();
        for y in (3..h - 3).step_by(2) {
            for x in (3..w - 3).step_by(2) {
                let i = y * w + x;
                if !(z[i] > 0.0 && z[i] < 5.0) {
                    continue;
                }
                let p = f.cam_to_world.transform_point3(f.intrinsics.unproject(x as f32 + 0.5, y as f32 + 0.5, z[i]));
                if Vec2::new(p.x, p.z).length() > radio || p.y > 0.7 {
                    continue;
                }
                let canto = [i - 2, i + 2, i - 2 * w, i + 2 * w].iter().any(|&j| z[j] > z[i] + 0.02 || z[j] <= 0.0);
                // Normal, para no confundir las dos caras de una tapa de 6 mm. En un canto, hacia la cámara.
                let q = |x: usize, y: usize| f.cam_to_world.transform_point3(f.intrinsics.unproject(x as f32 + 0.5, y as f32 + 0.5, z[y * w + x]));
                let mut n = (q(x, y + 1) - q(x, y - 1)).cross(q(x + 1, y) - q(x - 1, y)).normalize_or_zero();
                let hacia = (f.cam_to_world.w_axis.truncate() - p).normalize();
                if canto || n.dot(hacia) < 0.1 { n = hacia }
                o.push(((p / 0.002).floor().as_ivec3(), p, Vec3::new(img.rgb[i * 3] as f32, img.rgb[i * 3 + 1] as f32, img.rgb[i * 3 + 2] as f32), canto, n));
            }
        }
        o
    }).collect();
    // Hasta 4 colores por celda de 2 mm: el mismo sitio cambia algo de una foto a otra (brillos).
    let mut n: FxHashMap<(IVec3, IVec3), u8> = FxHashMap::default();
    let (mut p, mut c, mut canto, mut nn) = (Vec::new(), Vec::new(), Vec::new(), Vec::new());
    for (k, q, col, e, m) in l {
        let v = n.entry((k, m.round().as_ivec3())).or_default();
        if *v < 4 {
            *v += 1;
            p.push(g.transform_point3(q));
            c.push(col);
            canto.push(e);
            nn.push(g.transform_vector3(m));
        }
    }
    let cantos: Vec<Vec3> = p.iter().zip(&canto).filter(|x| *x.1).map(|x| *x.0).collect();
    Verdad { rejilla: HashGrid::new(&p, 0.01), rejilla_cantos: HashGrid::new(&cantos, 0.02), p, c, n: nn, canto, cantos }
}

/// Diferencia de color, con el brillo a un tercio: el reflejo de un plástico negro cambia de una foto a otra y no es un color ajeno.
fn distinto(a: Vec3, b: Vec3) -> f32 {
    let d = a - b;
    let gris = d.element_sum() / 3.0;
    ((d - gris).length_squared() + 3.0 * (gris / 3.0).powi(2)).sqrt()
}
const AJENO: f32 = 28.0;

/// De los píxeles de una foto apartada que son objeto (no suelo), % que la malla pinta con un color que no hay alrededor en la foto, y % sin
/// nada o con lo que hay detrás.
fn mirada(caso: &Path, tex: &escaner_core::glb::MallaTexturizada, f: &Photo, img: &Imagen, g: Mat4, radio: f32) -> (f64, f64) {
    let (z, w, h) = lee_npy(&caso.join("verdad").join(Path::new(&f.name).with_extension("npy"))).unwrap();
    let (pose, k) = (g * f.cam_to_world, f.intrinsics);
    let mapa = notas::dibuja(&tex.posiciones, &tex.indices, pose, k, w, h);
    let foto = |i: usize| Vec3::new(img.rgb[i * 3] as f32, img.rgb[i * 3 + 1] as f32, img.rgb[i * 3 + 2] as f32);
    let l: Vec<Option<(bool, bool)>> = (0..w * h).into_par_iter().map(|i| {
        let (x, y) = (i % w, i / w);
        if x < 4 || y < 4 || x >= w - 4 || y >= h - 4 || !(z[i] > 0.0) {
            return None;
        }
        let p = f.cam_to_world.transform_point3(k.unproject(x as f32 + 0.5, y as f32 + 0.5, z[i]));
        if p.y < 0.004 || p.y > 0.7 || Vec2::new(p.x, p.z).length() > radio {
            return None;
        }
        if mapa.cara[i] == u32::MAX || mapa.z[i] > z[i] + 0.03 {
            return Some((false, true));
        }
        let c = textura(tex, &mapa, i, pose, k)?;
        let d = (y - 4..=y + 4).flat_map(|v| (x - 4..=x + 4).map(move |u| v * w + u)).map(|j| distinto(foto(j), c)).fold(f32::MAX, f32::min);
        Some((d > AJENO, false))
    }).collect();
    if let Some(d) = std::env::var_os("MAPAS") {
        // Rojo: color ajeno. Azul: hueco. Verde: ajeno visto por el revés de la cara.
        let im: Vec<u8> = (0..w * h).flat_map(|i| {
            let c = foto(i) * 0.4 + 60.0;
            let reves = mapa.cara[i] != u32::MAX && {
                let t = [0, 1, 2].map(|j| Vec3::from(tex.posiciones[tex.indices[mapa.cara[i] as usize * 3 + j] as usize]));
                (t[1] - t[0]).cross(t[2] - t[0]).dot(pose.w_axis.truncate() - t[0]) < 0.0
            };
            match l[i] { Some((true, _)) if reves => [0, 255, 0], Some((true, _)) => [255, 0, 0], Some((_, true)) => [0, 0, 255], _ => c.to_array().map(|x| x as u8) }
        }).collect();
        std::fs::write(Path::new(&d).join(format!("{}_{}", caso.file_name().unwrap().to_string_lossy(), f.name)), escaner_core::glb::jpeg(&im, w, h, 92).unwrap()).unwrap();
    }
    let n = l.iter().flatten().count().max(1) as f64;
    (100.0 * l.iter().flatten().filter(|x| x.0).count() as f64 / n, 100.0 * l.iter().flatten().filter(|x| x.1).count() as f64 / n)
}

fn main() {
    let a: Vec<String> = std::env::args().skip(1).collect();
    let caso = Path::new(&a[0]);
    let nombre = caso.file_name().unwrap().to_string_lossy();
    let (arkit, real) = (read_photos(caso).unwrap(), read_photos(&caso.join("exactas")).unwrap());
    let entera = Mesh::read_ply(caso.join("malla.ply")).unwrap();
    let imgs: Vec<Imagen> = arkit.par_iter().map(|f| lee_jpeg(&caso.join("images").join(&f.name)).unwrap()).collect();
    let (fuera, dentro): (Vec<usize>, Vec<usize>) = (0..arkit.len()).partition(|i| i % 8 == 4);
    let puntos = |l: &[Photo]| -> Vec<DVec3> {
        l.iter().flat_map(|f| { let m = f.cam_to_world.as_dmat4(); let (o, z, x, y) = (m.w_axis.truncate(), m.z_axis.truncate(), m.x_axis.truncate() * 0.3, m.y_axis.truncate() * 0.3); [o, o + z, o + z + x, o + z + y] }).collect()
    };
    let (q, d) = encaja(&puntos(&real), &puntos(&arkit));
    let g = Mat4::from_rotation_translation(q.as_quat(), d.as_vec3());
    let radio = 0.5 * real.iter().map(|f| f.cam_to_world.w_axis.truncate().length()).sum::<f32>() / real.len() as f32;
    // Solo los objetos y lo que tienen alrededor: las paredes multiplican el tiempo y no se miden.
    let original = {
        let i = g.inverse();
        let dentro: Vec<bool> = entera.positions.iter().map(|p| i.transform_point3((*p).into())).map(|p| Vec2::new(p.x, p.z).length() < radio + 0.35 && p.y < 0.9).collect();
        let indices = entera.indices.chunks_exact(3).filter(|t| t.iter().all(|&i| dentro[i as usize])).flatten().copied().collect();
        Mesh { indices, ..entera.clone() }
    };
    let v = verdad(caso, &real, &imgs, g, radio);
    let sel: Vec<Photo> = dentro.iter().map(|&i| arkit[i].clone()).collect();
    let lee = |i: usize| Ok(imgs[dentro[i]].clone());
    let poses = poses_alineadas(&entera, &sel, &lee, &|_| true).unwrap();
    let mut buenas = sel.clone();
    buenas.iter_mut().zip(&poses).for_each(|(f, p)| f.cam_to_world = mat(p));
    println!("{:<10} {:<26} {:>8} {:>8} {:>8} {:>8} {:>8} {:>6} {:>6} {:>5} {:>7} {:>7} {:>7} {:>6} {:>6} {:>6}", "caso", "variante", ">5mm", ">10mm", ">20mm", "ajeno", "aj.canto", "mal%", "hueco%", "MB", "cub5", "cub10", "cubC10", "PSNR", "parec", "s");
    for var in &a[1..] {
        let mut op = Opciones { alinear: false, ..Default::default() };
        let t = Instant::now();
        let malla = prepara(&original, var, &mut op);
        let (tex, inf) = texturiza(&malla, &buenas, &lee, &op, &|_| true).unwrap();
        let seg = t.elapsed().as_secs_f32();
        let mb = tex.glb(&escaner_core::glb::jpeg(&tex.atlas, tex.ancho, tex.alto, 85).unwrap()).len() as f32 / 1e6;
        eprintln!("{} caras, {} reversos, {} trozos, {}×{}", tex.indices.len() / 3, inf.reversos, inf.trozos, tex.ancho, tex.alto);
        // Muestras de la malla con textura, una cada 3 mm.
        const PASO: f32 = 0.003;
        let tri: Vec<[usize; 3]> = tex.indices.chunks_exact(3).map(|t| [t[0] as usize, t[1] as usize, t[2] as usize]).collect();
        let (mut acum, mut s) = (0.5f32, 0x9E37_79B9u32);
        let mut azar = || { s ^= s << 13; s ^= s >> 17; s ^= s << 5; s as f32 / u32::MAX as f32 };
        let mut m: Vec<(Vec3, Vec3, Vec3)> = Vec::new();
        for t in &tri {
            let p = t.map(|i| Vec3::from(tex.posiciones[i]));
            let nor = (p[1] - p[0]).cross(p[2] - p[0]).normalize_or_zero();
            acum += (p[1] - p[0]).cross(p[2] - p[0]).length() * 0.5 / (PASO * PASO);
            while acum >= 1.0 {
                acum -= 1.0;
                let (a, b) = (azar().sqrt(), azar());
                let b = Vec3::new(1.0 - a, a * (1.0 - b), a * b);
                let q = p[0] * b.x + p[1] * b.y + p[2] * b.z;
                let r = g.inverse().transform_point3(q);
                if Vec2::new(r.x, r.z).length() < radio - 0.05 && r.y < 0.65 && r.y > -0.05 {
                    m.push((q, color_en(&tex, *t, b), nor));
                }
            }
        }
        let r: Vec<(f32, bool, bool)> = m.par_iter().map(|(q, c, n)| {
            // Lo más cercano que mira al mismo lado; si no hay, lo que haya.
            let mut cerca = (0.05f32 * 0.05, None);
            for x in [0.012, 0.05] {
                v.rejilla.for_each_within(&v.p, *q, x, |i, d| if d < cerca.0 && v.n[i as usize].dot(*n) > 0.2 { cerca = (d, Some(i)) });
                if cerca.1.is_some() { break }
            }
            let (dist, sitio) = (cerca.0.sqrt(), cerca.1.map_or(*q, |i| v.p[i as usize]));
            let mut dif = f32::MAX;
            v.rejilla.for_each_within(&v.p, sitio, 0.006, |i, _| if v.n[i as usize].dot(*n) > 0.0 { dif = dif.min(distinto(v.c[i as usize], *c)) });
            (dist, dif > AJENO, v.rejilla_cantos.nearest_within(&v.cantos, *q, 0.04).is_some())
        }).collect();
        let cm2 = |f: &dyn Fn(&(f32, bool, bool)) -> bool| r.iter().filter(|x| f(x)).count() as f32 * PASO * PASO * 1e4;
        // Cobertura: lo que hay de verdad y tiene malla al lado.
        let mp: Vec<Vec3> = m.iter().map(|x| x.0).collect();
        let rm = HashGrid::new(&mp, 0.01);
        let c: Vec<(f32, bool)> = (0..v.p.len()).into_par_iter().step_by(7).filter(|&i| { let r = g.inverse().transform_point3(v.p[i]); Vec2::new(r.x, r.z).length() < radio - 0.07 })
            .map(|i| (rm.nearest_within(&mp, v.p[i], 0.011).map_or(1.0, |x| x.1.sqrt()), v.canto[i])).collect();
        let pct = |f: &dyn Fn(&&(f32, bool)) -> bool, d: f32| { let l: Vec<_> = c.iter().filter(f).collect(); 100.0 * l.iter().filter(|x| x.0 < d).count() as f32 / l.len().max(1) as f32 };
        let n: Vec<(f64, f64, f64, f64)> = fuera.iter().map(|&i| {
            let (pose, k) = (g * real[i].cam_to_world, real[i].intrinsics);
            let (mal, hueco) = mirada(caso, &tex, &real[i], &imgs[i], g, radio);
            (compara(&tex, &imgs[i], pose, k, radio).0, notas::foto(&tex, &imgs[i], pose, k).unwrap_or(0.0) as f64, mal, hueco)
        }).collect();
        println!("{nombre:<10} {var:<26} {:>8.0} {:>8.0} {:>8.0} {:>8.0} {:>8.0} {:>6.2} {:>6.2} {mb:>5.2} {:>7.1} {:>7.1} {:>7.1} {:>6.2} {:>6.3} {seg:>6.1}",
            cm2(&|x| x.0 > 0.005 && x.2), cm2(&|x| x.0 > 0.01 && x.2), cm2(&|x| x.0 > 0.02 && x.2), cm2(&|x| x.1), cm2(&|x| x.1 && x.2), n.iter().map(|x| x.2).sum::<f64>() / n.len() as f64, n.iter().map(|x| x.3).sum::<f64>() / n.len() as f64,
            pct(&|_| true, 0.006), pct(&|_| true, 0.0105), pct(&|x| x.1, 0.0105), n.iter().map(|x| x.0).sum::<f64>() / n.len() as f64, n.iter().map(|x| x.1).sum::<f64>() / n.len() as f64);
        if std::env::var_os("GUARDA").is_some() {
            let dir = caso.join("salida");
            std::fs::create_dir_all(&dir).unwrap();
            let j = escaner_core::glb::jpeg(&tex.atlas, tex.ancho, tex.alto, 90).unwrap();
            tex.escribe(dir.join(format!("{var}.glb")), &j).unwrap();
            for &i in &fuera[..3] {
                let im = vista(&tex, g * real[i].cam_to_world, real[i].intrinsics, imgs[i].w, imgs[i].h);
                std::fs::write(dir.join(format!("{var}_{i}.jpg")), escaner_core::glb::jpeg(&im, imgs[i].w, imgs[i].h, 92).unwrap()).unwrap();
            }
        }
    }
}

fn prepara(m: &Mesh, var: &str, op: &mut Opciones) -> Mesh {
    let mut m = m.clone();
    for x in var.split('+') {
        let (k, v) = x.split_once('=').unwrap_or((x, "1"));
        let v: f32 = v.parse().unwrap();
        match k {
            "antes" => op.reverso = false,
            "reverso" => op.reverso = v != 0.0,
            "nivelar" => op.nivelar = v != 0.0,
            "sueltas" => m = escaner_core::edit::remove_loose_parts(&m, 0.0, v as u32).0,
            // Como la app antes de poner las fotos.
            "ligera" => m = escaner_core::simplificar::simplificar(&m, escaner_core::simplificar::ParamsLigera { error_max: 0.001, color_max: -1.0, triangulos: 0, angulo_canto: 0.0 }),
            _ => panic!("no conozco {k}"),
        }
    }
    m
}
