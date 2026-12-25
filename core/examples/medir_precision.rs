//! Error de la fusión con LiDAR y poses reales (ARKitScenes «raw») frente al láser, con el núcleo de la app.
//!   cargo run --release --example medir_precision -- <raw> <vóxel en m> <vídeo,vídeo…> "" nuevo nuevo,carve=0 …
//! Cada variante es una lista de cambios sobre la fusión original («nuevo» parte de los valores por defecto). Usa los 10 fotogramas
//! por segundo que traen pose exacta. Necesita lowres_depth, confidence, highres_depth, lowres_wide_intrinsics y lowres_wide.traj.
use escaner_core::camera::Intrinsics;
use escaner_core::pose_refine::PoseRefiner;
use escaner_core::raycast::raycast;
use escaner_core::tsdf::{DepthFrame, FusionOptions, TsdfParams, TsdfVolume};
use glam::{Mat4, Quat, Vec3};
use rayon::prelude::*;
use std::path::{Path, PathBuf};
use std::sync::{LazyLock};
use std::time::Instant;

const W: usize = 256;
const H: usize = 192;
/// La app funde hasta 60 fotogramas por segundo y aquí hay 10: los umbrales de peso se escalan para que signifiquen lo mismo.
static RATE: LazyLock<f32> = LazyLock::new(|| std::env::var("RITMO").map_or(6.0, |v| v.parse().unwrap()));

struct Shot {
    t: f64,
    depth: Vec<f32>,
    conf: Vec<u8>,
    k: Intrinsics,
    pose: Mat4,
}

fn files(dir: PathBuf) -> Vec<(f64, PathBuf)> {
    let mut v: Vec<_> = std::fs::read_dir(&dir)
        .unwrap_or_else(|e| panic!("{dir:?}: {e}"))
        .map(|e| e.unwrap().path())
        .map(|p| (p.file_stem().unwrap().to_str().unwrap().split('_').nth(1).unwrap().parse().unwrap(), p))
        .collect();
    v.sort_by(|a: &(f64, _), b| a.0.total_cmp(&b.0));
    v
}

fn nearest(v: &[(f64, PathBuf)], t: f64) -> &(f64, PathBuf) {
    let i = v.partition_point(|x| x.0 < t);
    [i.saturating_sub(1), i.min(v.len() - 1)].map(|i| &v[i]).into_iter().min_by(|a, b| (a.0 - t).abs().total_cmp(&(b.0 - t).abs())).unwrap()
}

/// PNG de 16 bits en milímetros, reducido a 256×192 cogiendo el píxel central.
fn depth(p: &Path) -> Vec<f32> {
    let im = image::open(p).unwrap().into_luma16();
    let (w, h) = (im.width() as usize, im.height() as usize);
    (0..W * H).map(|i| im.as_raw()[(2 * (i / W) + 1) * h / (2 * H) * w + (2 * (i % W) + 1) * w / (2 * W)] as f32 / 1000.0).collect()
}

/// (fotogramas con pose exacta, fotos con láser)
fn load(root: &Path, evals: usize) -> (Vec<Shot>, Vec<Shot>) {
    let traj: Vec<(f64, Quat, Vec3)> = std::fs::read_to_string(root.join("lowres_wide.traj"))
        .unwrap()
        .lines()
        .map(|l| {
            let v: Vec<f64> = l.split_whitespace().map(|x| x.parse().unwrap()).collect();
            let f = |i: usize| Vec3::new(v[i] as f32, v[i + 1] as f32, v[i + 2] as f32);
            let m = Mat4::from_rotation_translation(Quat::from_scaled_axis(f(1)), f(4)).inverse();
            let (_, r, t) = m.to_scale_rotation_translation();
            (v[0], r, t)
        })
        .collect();
    let (lidar, conf, laser, cams) =
        (files(root.join("lowres_depth")), files(root.join("confidence")), files(root.join("highres_depth")), files(root.join("lowres_wide_intrinsics")));
    let shot = |t: f64, p: &Path, pose: Mat4, c: bool| {
        let k: Vec<f32> = std::fs::read_to_string(&nearest(&cams, t).1).unwrap().split_whitespace().map(|x| x.parse().unwrap()).collect();
        Shot {
            t,
            depth: depth(p),
            conf: if c { image::open(&nearest(&conf, t).1).unwrap().into_luma8().into_raw() } else { vec![] },
            k: Intrinsics { fx: k[2], fy: k[3], cx: k[4], cy: k[5] },
            pose,
        }
    };
    let laser: Vec<_> = laser.into_iter().filter(|l| l.0 > traj[0].0 + 1.0 && l.0 < traj.last().unwrap().0).collect();
    let picked: Vec<_> = (0..evals).map(|i| &laser[(2 * i + 1) * laser.len() / (2 * evals)]).collect();
    let end = picked.last().unwrap().0;
    let frames = traj
        .par_iter()
        .filter(|p| p.0 <= end + 0.05)
        .filter_map(|(t, r, x)| {
            let l = nearest(&lidar, *t);
            ((l.0 - t).abs() < 0.003).then(|| shot(l.0, &l.1, Mat4::from_rotation_translation(*r, *x), true))
        })
        .collect();
    let evals = picked
        .par_iter()
        .map(|(t, p)| {
            let i = traj.partition_point(|x| x.0 < *t).clamp(1, traj.len() - 1);
            let (a, b) = (&traj[i - 1], &traj[i]);
            let f = ((t - a.0) / (b.0 - a.0)) as f32;
            shot(*t, p, Mat4::from_rotation_translation(a.1.slerp(b.1, f), a.2.lerp(b.2, f)), false)
        })
        .collect();
    (frames, evals)
}

/// Resuelve J·x = b por mínimos cuadrados con pesos (6 incógnitas), eliminación de Gauss.
fn solve(rows: &[([f32; 6], f32)], w: &[f32]) -> [f64; 6] {
    let mut a = [[0f64; 7]; 6];
    for ((j, b), w) in rows.iter().zip(w) {
        for i in 0..6 {
            for k in 0..6 {
                a[i][k] += (w * j[i] * j[k]) as f64;
            }
            a[i][6] += (w * j[i] * b) as f64;
        }
    }
    (0..6).for_each(|i| a[i][i] += 1e-4 * rows.len() as f64 * 0.01);
    for i in 0..6 {
        for r in 0..6 {
            if r != i {
                let f = a[r][i] / a[i][i];
                (0..7).for_each(|c| a[r][c] -= f * a[i][c]);
            }
        }
    }
    std::array::from_fn(|i| a[i][6] / a[i][i])
}

/// [medio, p95, % por encima de 2 cm] lejos de cantos y medio en cantos, en mm; y % del láser cubierto a menos de 1 y 2 cm.
/// También el error de cada píxel (NaN = sin dato), para comparar dos variantes en los mismos.
/// `shape`: quita antes el movimiento rígido que mejor encaja modelo y láser; queda solo la deformación.
fn compare(vol: &TsdfVolume, e: &Shot, pose: Mat4, shape: bool) -> Option<([f64; 6], Vec<f32>)> {
    let mut pose = pose;
    let mut offset = 0.0;
    for it in 0.. {
        // Uno de cada cuatro píxeles, en el centro exacto del que se compara.
        let k = Intrinsics { fx: e.k.fx / 2.0, fy: e.k.fy / 2.0, cx: e.k.cx / 2.0 + 0.25, cy: e.k.cy / 2.0 + 0.25 };
        let s = raycast(vol, k, pose, W / 2, H / 2, 0.5 / *RATE);
        let at = |i: usize| i / W / 2 * (W / 2) + i % W / 2;
        let ray = |i: usize| Vec3::new(((i % W) as f32 + 0.5 - e.k.cx) / e.k.fx, ((i / W) as f32 + 0.5 - e.k.cy) / e.k.fy, 1.0);
        let edge = |i: usize| {
            let (x, y) = (i % W, i / W);
            (y.saturating_sub(2)..(y + 3).min(H)).any(|v| (x.saturating_sub(2)..(x + 3).min(W)).any(|u| (e.depth[v * W + u] - e.depth[i]).abs() > 0.05 * e.depth[i]))
        };
        let known: Vec<usize> = (0..W * H).filter(|&i| i % W % 2 == 0 && i / W % 2 == 0 && e.depth[i] > 0.0 && e.depth[i] < 4.0).collect();
        let mut hit: Vec<(usize, Vec3, f32)> = Vec::new();
        for &i in &known {
            if s.depth[at(i)] > 0.0 {
                let n = Vec3::from_slice(&s.normal[3 * at(i)..]);
                hit.push((i, n, (s.depth[at(i)] - e.depth[i]) * n.dot(ray(i))));
            }
        }
        if hit.len() < 500 {
            return None;
        }
        if shape && it < 2 {
            // Punto a plano, robusto: lleva los puntos del láser a la superficie del modelo.
            let rows: Vec<_> = hit.iter().filter(|h| h.2.abs() < 0.08).map(|(i, n, r)| {
                let c = (ray(*i) * e.depth[*i]).cross(*n);
                ([c.x, c.y, c.z, n.x, n.y, n.z], *r)
            }).collect();
            let mut w = vec![1f32; rows.len()];
            let mut x = [0f64; 6];
            for _ in 0..6 {
                x = solve(&rows, &w);
                for (w, (j, b)) in w.iter_mut().zip(&rows) {
                    let r = b - (0..6).map(|k| j[k] * x[k] as f32).sum::<f32>();
                    *w = (1.0 + (r / 0.012).powi(2)).powi(-2);
                }
            }
            let v = |i: usize| Vec3::new(x[i] as f32, x[i + 1] as f32, x[i + 2] as f32);
            pose *= Mat4::from_rotation_translation(Quat::from_scaled_axis(v(0)), v(3));
            continue;
        }
        if !shape {
            let mut z: Vec<f32> = hit.iter().map(|h| s.depth[at(h.0)] - e.depth[h.0]).collect();
            let m = z.len() / 2;
            offset = *z.select_nth_unstable_by(m, f32::total_cmp).1;
        }
        let (mut flat, mut edges, mut near) = (vec![], vec![], [0; 2]);
        let mut each = vec![f32::NAN; W * H];
        for (i, n, r) in &hit {
            let r = 1e3 * (r - offset * n.dot(ray(*i))).abs() as f64;
            each[*i] = r as f32;
            near[0] += usize::from(r < 10.0);
            near[1] += usize::from(r < 20.0);
            if edge(*i) { edges.push(r) } else { flat.push(r) }
        }
        let mean = |v: &[f64]| v.iter().sum::<f64>() / v.len().max(1) as f64;
        flat.sort_by(f64::total_cmp);
        let bad = flat.iter().filter(|r| **r > 20.0).count() as f64 / flat.len() as f64;
        return Some(([mean(&flat), flat[flat.len() * 95 / 100], 100.0 * bad, mean(&edges), 100.0 * near[0] as f64 / known.len() as f64, 100.0 * near[1] as f64 / known.len() as f64], each));
    }
    None
}

fn configure(text: &str, voxel: f32, min: &mut u8) -> (TsdfVolume, Option<PoseRefiner>) {
    let mut p = TsdfParams { voxel_size: voxel, truncation: (4.0 * voxel).max(0.015), min_depth: 0.15, max_depth: 4.0, max_weight: 128.0 / *RATE };
    let mut o = FusionOptions::PLAIN;
    let mut r = None;
    for c in text.split(',').filter(|c| !c.is_empty()) {
        let (k, v) = c.split_once('=').unwrap_or((c, "1"));
        let v: f32 = v.parse().unwrap();
        let tr = |r: &mut Option<PoseRefiner>, f: &dyn Fn(&mut PoseRefiner)| f(r.get_or_insert_default());
        match k {
            "nuevo" => (o, r) = (FusionOptions::default(), Some(PoseRefiner::default())),
            "conf0" => o.confidence_weight[0] = v,
            "conf1" => o.confidence_weight[1] = v,
            "carve" => o.carve = v as u32,
            "max" => p.max_weight = v / *RATE,
            "trunc" => p.truncation = v,
            "pose" => r = (v > 0.0).then(PoseRefiner::default),
            "caras" => o.two_sided = v,
            "cerca" => o.nearer = v,
            "inercia" => tr(&mut r, &|r| r.options.inertia = v),
            "umbral" => tr(&mut r, &|r| r.options.gate = v / 1000.0),
            "reparto" => tr(&mut r, &|r| r.options.balance = v),
            "obs" => tr(&mut r, &|r| r.options.min_observability = v),
            "prior" => tr(&mut r, &|r| r.options.prior = v),
            "puntos" => tr(&mut r, &|r| r.options.points = v as usize),
            "min" => *min = v as u8,
            _ => panic!("no conozco {k}"),
        }
    }
    let mut vol = TsdfVolume::new(p);
    vol.options = o;
    (vol, r)
}

fn main() {
    let a: Vec<String> = std::env::args().skip(1).collect();
    let (root, voxel, videos, variants) = (Path::new(&a[0]), a[1].parse::<f32>().unwrap(), a[2].split(','), &a[3..]);
    let evals = std::env::var("FOTOS").map_or(16, |v| v.parse().unwrap());
    let mut sums = vec![vec![]; variants.len()];
    for id in videos {
        let (frames, laser) = load(&root.join(id), evals);
        let mut base: Vec<Option<([f64; 6], Vec<f32>)>> = vec![];
        for (v, name) in variants.iter().enumerate() {
            let mut min = 1;
            let (mut vol, mut refiner) = configure(name, voxel, &mut min);
            let (mut next, mut live, mut fixes) = (0, vec![], vec![]);
            let (mut t_fuse, mut t_pose, mut moved, mut used) = (0.0, 0.0, 0f32, 0);
            for (i, f) in frames.iter().enumerate() {
                let mut d = DepthFrame { depth: &f.depth, width: W, height: H, stride: W, confidence: Some((&f.conf, W)), min_confidence: min, intrinsics: f.k, cam_to_world: f.pose, color: None };
                if let Some(r) = &mut refiner {
                    let t0 = Instant::now();
                    let (pose, rep) = r.refine(&vol, &d);
                    t_pose += t0.elapsed().as_secs_f64();
                    used += usize::from(rep.applied);
                    d.cam_to_world = pose;
                    moved = moved.max(pose.w_axis.truncate().distance(f.pose.w_axis.truncate()));
                }
                let t0 = Instant::now();
                vol.integrate(&d);
                t_fuse += t0.elapsed().as_secs_f64();
                while next < laser.len() && (i + 1 == frames.len() || frames[i + 1].t > laser[next].t) {
                    let fix = refiner.as_ref().map_or(Mat4::IDENTITY, |r| r.correction);
                    live.push(compare(&vol, &laser[next], fix * laser[next].pose, false));
                    fixes.push(fix);
                    next += 1;
                }
            }
            let last: Vec<_> = laser.par_iter().zip(&fixes).map(|(e, f)| compare(&vol, e, *f * e.pose, true)).collect();
            let mean = |v: &[Option<([f64; 6], Vec<f32>)>]| -> [f64; 6] { let ok: Vec<_> = v.iter().flatten().collect(); std::array::from_fn(|k| ok.iter().map(|x| x.0[k]).sum::<f64>() / ok.len().max(1) as f64) };
            let (l, s, n) = (mean(&live), mean(&last), frames.len() as f64);
            let all: Vec<_> = live.into_iter().chain(last).collect();
            if v == 0 {
                base = all.clone();
            }
            // Diferencia de error medio con la primera variante, solo en los píxeles que tienen las dos.
            let same = |r: std::ops::Range<usize>| {
                let d: Vec<f64> = r.filter_map(|i| {
                    let (a, b) = (&base[i].as_ref()?.1, &all[i].as_ref()?.1);
                    let d: Vec<f64> = a.iter().zip(b).filter(|(a, b)| !a.is_nan() && !b.is_nan()).map(|(a, b)| (b - a) as f64).collect();
                    Some(d.iter().sum::<f64>() / d.len().max(1) as f64)
                }).collect();
                d.iter().sum::<f64>() / d.len().max(1) as f64
            };
            let common = [same(0..laser.len()), same(laser.len()..2 * laser.len())];
            let row: Vec<f64> = l.into_iter().chain(s).chain([1e3 * t_fuse / n, 1e3 * t_pose / n]).chain(common).collect();
            if std::env::var("DETALLE").is_ok() {
                println!("{id} {name:28} {}  corrige {:.0} mm como mucho, en {used} de {}", row.iter().map(|x| format!("{x:6.2}")).collect::<Vec<_>>().join(" "), moved * 1e3, frames.len());
            }
            sums[v].push(row);
        }
    }
    println!("vóxel {voxel} m, {} vídeos, {evals} fotos cada uno. mm: medio, p95, % > 2 cm, medio en cantos, % del láser cubierto a 1 y a 2 cm\n{:44}| al escanear (sin desfase)           | malla final (solo forma)            | ms fundir, pose | en los mismos píxeles", sums[0].len(), "");
    for (name, s) in variants.iter().zip(&sums) {
        let m = |k: usize| s.iter().map(|r| r[k]).sum::<f64>() / s.len() as f64;
        let wins = |k: usize| s.iter().filter(|a| a[k] < -0.005).count();
        println!("{name:44}|{} |{} |{:5.1} {:4.1} | {:+6.2} {:+6.2} mejor en {} y {}", (0..6).map(|k| format!("{:7.2}", m(k))).collect::<String>(), (6..12).map(|k| format!("{:7.2}", m(k))).collect::<String>(), m(12), m(13), m(14), m(15), wins(14), wins(15));
    }
}
