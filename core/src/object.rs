//! Aislar un objeto con un toque: se separa en 3D de la superficie en la que se apoya y se proyecta
//! en cada foto como punto + caja, las indicaciones que necesita el segmentador (MobileSAM). Al salir
//! todas del mismo objeto 3D, las máscaras son coherentes entre fotos.

use crate::camera::Intrinsics;
use crate::mesh::Mesh;
use crate::raycast::raycast;
use crate::tsdf::TsdfVolume;
use glam::{Mat4, Vec2, Vec3};

/// Submalla del objeto tocado en `tap`. `None` si el toque cae en el suelo o en una pared.
pub fn segment(mesh: &Mesh, tap: Vec3, voxel: f32, max_radius: f32) -> Option<Mesh> {
    let n = mesh.positions.len();
    let p = |i: usize| Vec3::from(mesh.positions[i]);
    let near: Vec<usize> = (0..n).filter(|&i| p(i).distance(tap) < max_radius).collect();
    let seed = *near.iter().min_by(|a, b| p(**a).distance_squared(tap).total_cmp(&p(**b).distance_squared(tap)))?;

    // Plano de apoyo: la altura horizontal con más superficie por debajo del punto tocado.
    let bin = voxel * 1.5;
    let mut heights = std::collections::HashMap::<i32, f32>::new();
    for &i in &near {
        let y = p(i).y;
        if mesh.normals[i][1] > 0.9 && y < p(seed).y - 2.0 * voxel {
            *heights.entry((y / bin).floor() as i32).or_default() += 1.0;
        }
    }
    let score = |b: i32| heights.get(&b).unwrap_or(&0.0) + heights.get(&(b + 1)).unwrap_or(&0.0);
    let floor = heights.keys().map(|b| (*b, score(*b))).max_by(|a, b| a.1.total_cmp(&b.1)).map(|(b, _)| (b + 2) as f32 * bin);
    let above = |i: usize| floor.is_none_or(|f| p(i).y > f + voxel);

    // Componente conexa por aristas de la malla, sin cruzar el apoyo.
    let mut adjacency: Vec<Vec<u32>> = vec![Vec::new(); n];
    for t in mesh.indices.chunks_exact(3) {
        for (a, b) in [(t[0], t[1]), (t[1], t[2]), (t[2], t[0])] {
            adjacency[a as usize].push(b);
            adjacency[b as usize].push(a);
        }
    }
    let mut inside = vec![false; n];
    let mut stack = vec![seed];
    inside[seed] = true;
    let mut touches_limit = false;
    while let Some(i) = stack.pop() {
        for &j in &adjacency[i] {
            let j = j as usize;
            if inside[j] || !above(j) {
                continue;
            }
            if p(j).distance(tap) >= max_radius {
                touches_limit = true;
                continue;
            }
            inside[j] = true;
            stack.push(j);
        }
    }
    // Una pared o el propio suelo siguen más allá del radio: no es un objeto suelto.
    if touches_limit || inside.iter().filter(|x| **x).count() < 20 {
        return None;
    }
    let mut map = vec![u32::MAX; n];
    let mut out = Mesh::default();
    for i in (0..n).filter(|&i| inside[i]) {
        map[i] = out.positions.len() as u32;
        out.positions.push(mesh.positions[i]);
        out.normals.push(mesh.normals[i]);
        out.colors.push(mesh.colors[i]);
    }
    for t in mesh.indices.chunks_exact(3) {
        if t.iter().all(|&i| inside[i as usize]) {
            out.indices.extend(t.iter().map(|&i| map[i as usize]));
        }
    }
    Some(out)
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Prompt {
    /// Punto del objeto a la vista, en píxeles.
    pub point: Vec2,
    pub min: Vec2,
    pub max: Vec2,
    /// Fracción de la superficie proyectada que no tapa otra cosa.
    pub visible: f32,
}

/// Punto y caja del objeto en una foto. `None` si no se ve o está casi todo tapado.
pub fn prompt(object: &Mesh, vol: &TsdfVolume, k: Intrinsics, cam_to_world: Mat4, width: f32, height: f32) -> Option<Prompt> {
    let w2c = cam_to_world.inverse();
    // Mapa de profundidad pequeño de toda la escena para saber qué vértices se ven.
    let s = 200.0 / width;
    let (dw, dh) = (200usize, (height * s).round() as usize);
    let ks = Intrinsics { fx: k.fx * s, fy: k.fy * s, cx: k.cx * s, cy: k.cy * s };
    let depth = raycast(vol, ks, cam_to_world, dw, dh, 0.5).depth;
    let tol = vol.params.voxel_size * 3.0;
    let (mut lo, mut hi) = (Vec2::INFINITY, Vec2::NEG_INFINITY);
    let (mut seen, mut facing) = (Vec::new(), 0);
    let eye = cam_to_world.w_axis.truncate();
    for (q, n) in object.positions.iter().zip(&object.normals) {
        let q = Vec3::from(*q);
        if Vec3::from(*n).dot(eye - q) <= 0.0 {
            continue;
        }
        let c = w2c.transform_point3(q);
        let Some((u, v)) = k.project(c) else { continue };
        if u < 0.0 || v < 0.0 || u >= width || v >= height {
            continue;
        }
        facing += 1;
        let d = depth[((v * s) as usize).min(dh - 1) * dw + ((u * s) as usize).min(dw - 1)];
        // 0 = borde o sin dato: no demuestra que esté tapado.
        if d > 0.0 && d < c.z - tol {
            continue;
        }
        let px = Vec2::new(u, v);
        lo = lo.min(px);
        hi = hi.max(px);
        seen.push(px);
    }
    let visible = seen.len() as f32 / facing.max(1) as f32;
    if seen.len() < 20 || visible < 0.3 || (hi - lo).min_element() < 8.0 {
        return None;
    }
    // El vértice visible más cercano al centro de masas: seguro que cae sobre el objeto.
    let mean = seen.iter().sum::<Vec2>() / seen.len() as f32;
    let point = *seen.iter().min_by(|a, b| a.distance_squared(mean).total_cmp(&b.distance_squared(mean)))?;
    let margin = Vec2::splat(0.02 * (hi - lo).max_element());
    let size = Vec2::new(width - 1.0, height - 1.0);
    Some(Prompt { point, min: (lo - margin).max(Vec2::ZERO), max: (hi + margin).min(size), visible })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::surface_nets::extract_mesh;
    use crate::tsdf::{DepthFrame, TsdfParams};

    /// Mesa (y = 0) con una caja de 20×15×12 cm y otra más alta al lado; vista desde alrededor.
    fn scene() -> (TsdfVolume, Intrinsics, Vec<Mat4>) {
        let boxes = [(Vec3::new(-0.1, 0.0, -0.06), Vec3::new(0.1, 0.15, 0.06)), (Vec3::new(0.25, 0.0, -0.1), Vec3::new(0.4, 0.35, 0.1))];
        let k = Intrinsics { fx: 200.0, fy: 200.0, cx: 128.0, cy: 96.0 };
        let mut vol = TsdfVolume::new(TsdfParams { voxel_size: 0.01, truncation: 0.04, ..Default::default() });
        let mut cams = Vec::new();
        for i in 0..14 {
            let a = i as f32 / 14.0 * std::f32::consts::TAU;
            let pos = Vec3::new(a.cos() * 0.9 + 0.1, 0.7, a.sin() * 0.9);
            let z = (Vec3::new(0.1, 0.05, 0.0) - pos).normalize();
            let x = Vec3::NEG_Y.cross(z).normalize();
            let cam = Mat4::from_cols(x.extend(0.0), z.cross(x).extend(0.0), z.extend(0.0), pos.extend(1.0));
            let depth: Vec<f32> = (0..256 * 192)
                .map(|i| {
                    let d = cam.transform_vector3(Vec3::new(((i % 256) as f32 + 0.5 - k.cx) / k.fx, ((i / 256) as f32 + 0.5 - k.cy) / k.fy, 1.0));
                    let mut t = if d.y < 0.0 { -pos.y / d.y } else { f32::MAX };
                    let hit = pos + d * t;
                    if hit.x.abs() > 1.2 || hit.z.abs() > 1.2 {
                        t = 0.0;
                    }
                    for (l, h) in boxes {
                        let (a, b) = ((l - pos) / d, (h - pos) / d);
                        let (n, f) = (a.min(b).max_element(), a.max(b).min_element());
                        if n < f && n > 0.0 && (t == 0.0 || n < t) {
                            t = n;
                        }
                    }
                    t
                })
                .collect();
            vol.integrate(&DepthFrame {
                depth: &depth, width: 256, height: 192, stride: 256, confidence: None, min_confidence: 0,
                intrinsics: k, cam_to_world: cam, color: None,
            });
            cams.push(cam);
        }
        (vol, k, cams)
    }

    #[test]
    fn isolates_tapped_object_and_prompts_views() {
        let (vol, k, cams) = scene();
        let mesh = extract_mesh(&vol, 0.3);
        let obj = segment(&mesh, Vec3::new(0.0, 0.15, 0.0), 0.01, 0.8).expect("objeto");
        let (mut lo, mut hi) = (Vec3::INFINITY, Vec3::NEG_INFINITY);
        for p in &obj.positions {
            lo = lo.min((*p).into());
            hi = hi.max((*p).into());
        }
        println!("objeto {lo} … {hi}");
        // Solo la caja tocada: ni la mesa ni la caja vecina.
        assert!((lo.x + 0.1).abs() < 0.015 && (hi.x - 0.1).abs() < 0.015 && (hi.y - 0.15).abs() < 0.01 && lo.y > 0.005 && lo.y < 0.05);
        assert!(segment(&mesh, Vec3::new(-0.6, 0.0, 0.5), 0.01, 0.8).is_none(), "la mesa no es un objeto");

        let prompts: Vec<_> = cams.iter().filter_map(|c| prompt(&obj, &vol, k, *c, 256.0, 192.0)).collect();
        assert!(prompts.len() >= 10, "{}", prompts.len());
        for (c, p) in cams.iter().zip(cams.iter().map(|c| prompt(&obj, &vol, k, *c, 256.0, 192.0))) {
            let Some(p) = p else { continue };
            // La caja 2D contiene la proyección del centro y el punto cae dentro.
            let (u, v) = k.project(c.inverse().transform_point3(Vec3::new(0.0, 0.08, 0.0))).unwrap();
            assert!(p.min.x < u && u < p.max.x && p.min.y < v && v < p.max.y);
            assert!(p.point.cmpge(p.min).all() && p.point.cmple(p.max).all());
        }
        // Desde detrás de la caja alta, parte del objeto queda tapado.
        let least = prompts.iter().map(|p| p.visible).fold(1.0, f32::min);
        println!("{} vistas, visibilidad mínima {least:.2}", prompts.len());
        assert!(prompts.len() < cams.len() || least < 0.95);
    }
}
