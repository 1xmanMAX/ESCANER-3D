//! Tiempos de la fusión, la malla y el trazado de rayos en una habitación sintética, y comprobación de que un cambio de
//! código no altera el resultado.
//!
//!   cargo run --release --example rendimiento                       # tiempos (ms, mediana)
//!   cargo run --release --example rendimiento -- guardar DIR        # vuelca volúmenes, mallas y vistas
//!   cargo run --release --example rendimiento -- comparar DIR       # y los compara con los de otra versión
//!
//! En x86, `RUSTFLAGS="-C target-cpu=x86-64-v2"` se parece más al iPhone: vectores de 128 bits y redondeo por hardware.

use escaner_core::camera::{ColorImage, Intrinsics};
use escaner_core::pose_refine::PoseRefiner;
use escaner_core::raycast::raycast;
use escaner_core::surface_nets::extract_mesh;
use escaner_core::tsdf::{DepthFrame, TsdfParams, TsdfVolume};
use glam::{IVec3, Mat4, Vec3};
use rayon::prelude::*;
use std::path::Path;
use std::time::Instant;

const CW: usize = 1920;
const CH: usize = 1440;

/// Distancia con signo de una habitación de 4 × 2,6 × 3 m con muebles.
fn scene(p: Vec3) -> f32 {
    let half = Vec3::new(2.0, 1.3, 1.5);
    let room = (half - p.abs()).min_element();
    let cube = |c: Vec3, h: Vec3| {
        let q = (p - c).abs() - h;
        q.max(Vec3::ZERO).length() + q.max_element().min(0.0)
    };
    let table = cube(Vec3::new(0.3, 0.55, 0.7), Vec3::new(0.6, 0.03, 0.35));
    let leg = cube(Vec3::new(0.0, 0.95, 0.7), Vec3::new(0.03, 0.4, 0.03));
    let sofa = cube(Vec3::new(-1.3, 0.95, 0.5), Vec3::new(0.4, 0.35, 0.8));
    let ball = p.distance(Vec3::new(0.35, 0.37, 0.65)) - 0.15;
    // Relieve suave de la pared para que no todo sea plano.
    room.min(table).min(leg).min(sofa).min(ball) + 0.004 * ((p.x * 9.0).sin() * (p.y * 11.0).sin() + (p.z * 13.0).sin())
}

struct Shot {
    depth: Vec<f32>,
    conf: Vec<u8>,
    w: usize,
    h: usize,
    k: Intrinsics,
    pose: Mat4,
}

fn pose(i: usize) -> Mat4 {
    let a = i as f32 * 0.035;
    let eye = Vec3::new(-0.6 + 0.5 * (a * 1.3).sin(), -0.25 + 0.2 * (a * 2.1).cos(), -0.7 + 0.15 * a.cos());
    let to = Vec3::new(1.2 * (a * 0.9).sin(), 0.35 + 0.3 * (a * 1.7).sin(), 0.9);
    let z = (to - eye).normalize();
    let x = Vec3::Y.cross(z).normalize();
    Mat4::from_cols(x.extend(0.0), z.cross(x).extend(0.0), z.extend(0.0), eye.extend(1.0))
}

fn shot(i: usize, w: usize, h: usize) -> Shot {
    let pose = pose(i);
    let f = 212.0 * w as f32 / 256.0;
    let k = Intrinsics { fx: f, fy: f, cx: w as f32 / 2.0, cy: h as f32 / 2.0 };
    let o = pose.w_axis.truncate();
    let px: Vec<(f32, u8)> = (0..w * h)
        .into_par_iter()
        .map(|j| {
            let ray = Vec3::new(((j % w) as f32 + 0.5 - k.cx) / k.fx, ((j / w) as f32 + 0.5 - k.cy) / k.fy, 1.0);
            let len = ray.length();
            let dir = pose.transform_vector3(ray / len);
            let mut t = 0.05;
            for _ in 0..200 {
                let d = scene(o + dir * t);
                if d < 2e-4 {
                    break;
                }
                t += d * 0.8;
            }
            let n = (j as u32 ^ (i as u32).wrapping_mul(7919)).wrapping_mul(2654435761) >> 12;
            let noise = (n & 1023) as f32 / 1023.0 - 0.5;
            let z = t / len;
            // Un 3 % sin medida o de confianza media, en manchas.
            let patch = (j % w * 64 / w) * 31 + (j / w * 48 / h) * 17 + i;
            let conf = if patch % 61 == 0 { 0 } else if patch % 67 == 0 { 1 } else { 2 };
            (if patch % 97 == 0 { 0.0 } else { z + noise * 0.002 * z * z }, conf)
        })
        .collect();
    Shot { depth: px.iter().map(|p| p.0).collect(), conf: px.iter().map(|p| p.1).collect(), w, h, k, pose }
}

fn median(mut t: Vec<f64>) -> f64 {
    t.sort_by(f64::total_cmp);
    t[t.len() / 2]
}

struct Case {
    name: &'static str,
    w: usize,
    h: usize,
    voxel: f32,
}

const CASES: [Case; 4] = [
    Case { name: "lidar_10mm", w: 256, h: 192, voxel: 0.01 },
    Case { name: "hd_10mm", w: 1008, h: 756, voxel: 0.01 },
    Case { name: "hd_5mm", w: 1008, h: 756, voxel: 0.005 },
    Case { name: "hd_2.5mm", w: 1008, h: 756, voxel: 0.0025 },
];

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let mode = args.first().map_or("tiempos", |s| s.as_str());
    let dir = args.get(1).map_or(Path::new("."), Path::new);
    let y: Vec<u8> = (0..CW * CH).map(|i| (60 + (i % CW / 24 * 13 + i / CW / 24 * 29) % 150) as u8).collect();
    let cbcr: Vec<u8> = (0..CW * CH / 2).map(|i| (100 + (i / 90) % 56) as u8).collect();
    let color = ColorImage::YCbCr420 { y: &y, y_stride: CW, cbcr: &cbcr, cbcr_stride: CW, width: CW, height: CH };
    println!("{:<12} {:>9} {:>9} {:>9} {:>9} {:>9} {:>9}", "caso", "integrar", "p90", "malla", "rayos", "ajuste", "bloques");
    for c in &CASES {
        let shots: Vec<Shot> = (0..12).map(|i| shot(i * 5, c.w, c.h)).collect();
        let frame = |s: &'_ Shot| -> DepthFrame<'static> {
            // Los datos viven lo que dura el caso.
            let (depth, conf): (&'static [f32], &'static [u8]) = (s.depth.clone().leak(), s.conf.clone().leak());
            DepthFrame { depth, width: s.w, height: s.h, stride: s.w, confidence: Some((conf, s.w)), min_confidence: 1, intrinsics: s.k, cam_to_world: s.pose, color: None }
        };
        let frames: Vec<DepthFrame> = shots.iter().map(|s| DepthFrame { color: Some(color), ..frame(s) }).collect();
        // Los parámetros de la app (RustScanner.params).
        let mut vol = TsdfVolume::new(TsdfParams { voxel_size: c.voxel, truncation: (c.voxel * 4.0).max(0.015), min_depth: 0.15, max_depth: 4.0, max_weight: 128.0 });
        if mode != "tiempos" {
            // El turno de repaso depende del orden en que se reservan los bloques: con 1 se repasan todos.
            vol.options.carve = 1;
            frames.iter().for_each(|f| _ = vol.integrate(f));
            check(mode == "comparar", &vol, c, dir);
            continue;
        }
        // Una vuelta para reservar y luego se mide sobre bloques ya reservados.
        frames.iter().for_each(|f| _ = vol.integrate(f));
        let laps = if c.w == 256 { 20 } else { 4 };
        let mut times = Vec::new();
        for f in (0..laps).flat_map(|_| &frames) {
            let t = Instant::now();
            vol.integrate(f);
            times.push(t.elapsed().as_secs_f64() * 1e3);
        }
        times.sort_by(f64::total_cmp);
        let p90 = times[times.len() * 9 / 10];
        let time = |n: usize, f: &mut dyn FnMut(usize)| {
            median((0..n).map(|i| { let t = Instant::now(); f(i); t.elapsed().as_secs_f64() * 1e3 }).collect())
        };
        let mesh = time(7, &mut |_| { std::hint::black_box(extract_mesh(&vol, 1.0)); });
        let rays = time(12, &mut |i| { std::hint::black_box(raycast(&vol, frames[i].intrinsics.scaled(512.0 / c.w as f32, 384.0 / c.h as f32), frames[i].cam_to_world, 512, 384, 1.0)); });
        let refine = time(12, &mut |i| { std::hint::black_box(PoseRefiner::default().refine(&vol, &frames[i])); });
        println!("{:<12} {:>9.2} {:>9.2} {:>9.2} {:>9.2} {:>9.2} {:>9}", c.name, median(times), p90, mesh, rays, refine, vol.blocks.len());
    }
}

fn check(compare: bool, vol: &TsdfVolume, c: &Case, dir: &Path) {
    let file = |e: &str| dir.join(format!("{}.{e}", c.name));
    let k = Intrinsics { fx: 424.0, fy: 424.0, cx: 256.0, cy: 192.0 };
    let bytes = |v: &[f32]| v.iter().flat_map(|x| x.to_le_bytes()).collect::<Vec<u8>>();
    if !compare {
        std::fs::create_dir_all(dir).unwrap();
        vol.save(&file("tsdf")).unwrap();
        // Desde el guardado, que descarta los bloques vacíos: es lo que leerá la comparación.
        let vol = TsdfVolume::load(&file("tsdf")).unwrap();
        let (mesh, view) = (extract_mesh(&vol, 1.0), raycast(&vol, k, pose(27), 512, 384, 1.0));
        let positions: Vec<f32> = mesh.positions.iter().flatten().copied().collect();
        std::fs::write(file("pos"), bytes(&positions)).unwrap();
        std::fs::write(file("idx"), mesh.indices.iter().flat_map(|x| x.to_le_bytes()).collect::<Vec<u8>>()).unwrap();
        std::fs::write(file("rayos"), bytes(&view.depth)).unwrap();
        println!("{}: guardado, {} bloques", c.name, vol.blocks.len());
        return;
    }
    let old = TsdfVolume::load(&file("tsdf")).unwrap();
    let observed = |v: &TsdfVolume, b: usize| (0..512).any(|i| v.blocks[b].weight(i) > 0.0);
    let extra = (0..vol.blocks.len()).filter(|&b| observed(vol, b) && !old.index.contains_key(&vol.coords[b])).count();
    let (mut missing, mut dt, mut dw, mut dc, mut differ, mut flips, mut n) = (0, 0f32, 0f32, 0f32, 0, 0, 0);
    for (b, coord) in old.coords.iter().enumerate() {
        let Some(&j) = vol.index.get(coord) else { missing += 1; continue };
        let (p, q) = (&old.blocks[b], &vol.blocks[j as usize]);
        for i in 0..512 {
            // Un vóxel que cae justo en la frontera entre dos píxeles puede leer el de al lado: se cuenta aparte.
            let t = (p.tsdf(i) - q.tsdf(i)).abs() * 32767.0;
            let w = (p.weight(i) - q.weight(i)).abs() * 256.0;
            n += (p.weight(i) > 0.0) as usize;
            differ += (t > 0.5) as usize;
            if t > 3.5 || w > 3.5 {
                flips += 1;
                continue;
            }
            (dt, dw) = (dt.max(t), dw.max(w));
            for k in 0..3 {
                dc = dc.max((p.color(i)[k] - q.color(i)[k]).abs());
            }
        }
    }
    println!("{}: bloques {} / {} (faltan {missing}, sobran {extra}); vóxeles {n}, distintos {differ}, en frontera de píxel {flips}; máx. distancia {dt:.0} pasos, peso {dw:.0} pasos, color {dc:.2}", c.name, vol.blocks.len(), old.blocks.len());

    // Malla y rayos sobre el MISMO volumen guardado: deben salir iguales. Los vértices se comparan en orden de celda.
    let read = |e: &str| -> Vec<f32> { std::fs::read(file(e)).unwrap().chunks_exact(4).map(|b| f32::from_le_bytes(b.try_into().unwrap())).collect() };
    let sorted = |v: &[f32]| { let mut p: Vec<IVec3> = v.chunks_exact(3).map(|p| (Vec3::from_slice(p) * 1e5).round().as_ivec3()).collect(); p.sort_by_key(|p| p.to_array()); p };
    let (a, m) = (sorted(&read("pos")), extract_mesh(&old, 1.0));
    let b = sorted(&m.positions.iter().flatten().copied().collect::<Vec<_>>());
    let off = if a.len() == b.len() { a.iter().zip(&b).map(|(p, q)| (*p - *q).abs().max_element()).max().unwrap_or(0) } else { i32::MAX };
    let v = raycast(&old, k, pose(27), 512, 384, 1.0);
    // Los píxeles que solo una de las dos versiones da por buenos se cuentan; en el resto se mide la diferencia.
    let (mut rays, mut lost, mut moved) = (0f32, 0, 0);
    for (a, b) in read("rayos").iter().zip(&v.depth) {
        if (*a > 0.0) != (*b > 0.0) {
            lost += 1;
        } else {
            rays = rays.max((a - b).abs());
            moved += ((a - b).abs() > 1e-5) as usize;
        }
    }
    println!("    mismo volumen: vértices {} / {}, triángulos {} / {}, desvío máx. {off} (0,01 mm); rayos: desvío máx. {:.3} mm, {moved} de más de 0,01 mm, {lost} solo en una versión", b.len(), a.len(), m.indices.len() / 3, std::fs::metadata(file("idx")).unwrap().len() / 12, rays * 1e3);
    let mesh = extract_mesh(vol, 1.0);
    println!("    volumen nuevo: vértices {}, triángulos {}", mesh.positions.len(), mesh.indices.len() / 3);
}
