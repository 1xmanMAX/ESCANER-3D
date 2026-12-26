//! Lo que comparten los ejemplos que comparan una malla con textura con las fotos y la verdad.
#![allow(dead_code)]
use escaner_core::alinear_fotos::Pose;
use escaner_core::notas;
use escaner_core::textura::Imagen;
use glam::{DMat3, DQuat, DVec3, DVec4, Mat4, Vec2, Vec3};
use rayon::prelude::*;

pub fn mat(p: &Pose) -> Mat4 {
    (Mat4::from_translation(p.t) * Mat4::from_mat3(p.r)).inverse()
}

/// Movimiento rígido que mejor lleva `a` sobre `b` (cuaternión de Horn, por iteración de potencias).
pub fn encaja(a: &[DVec3], b: &[DVec3]) -> (DQuat, DVec3) {
    let n = a.len() as f64;
    let (ca, cb) = (a.iter().sum::<DVec3>() / n, b.iter().sum::<DVec3>() / n);
    let mut h = DMat3::ZERO;
    a.iter().zip(b).for_each(|(p, q)| h += DMat3::from_cols((*p - ca) * (*q - cb).x, (*p - ca) * (*q - cb).y, (*p - ca) * (*q - cb).z));
    let s = |i: usize, j: usize| h.col(j)[i]; // Σ a_i b_j
    let m = [
        DVec4::new(s(0, 0) - s(1, 1) - s(2, 2), s(0, 1) + s(1, 0), s(2, 0) + s(0, 2), s(1, 2) - s(2, 1)),
        DVec4::new(s(0, 1) + s(1, 0), s(1, 1) - s(0, 0) - s(2, 2), s(1, 2) + s(2, 1), s(2, 0) - s(0, 2)),
        DVec4::new(s(2, 0) + s(0, 2), s(1, 2) + s(2, 1), s(2, 2) - s(0, 0) - s(1, 1), s(0, 1) - s(1, 0)),
        DVec4::new(s(1, 2) - s(2, 1), s(2, 0) - s(0, 2), s(0, 1) - s(1, 0), s(0, 0) + s(1, 1) + s(2, 2)),
    ];
    let d = m.iter().map(|r| r.abs().element_sum()).fold(0.0, f64::max);
    let mut q = DVec4::W;
    for _ in 0..5000 {
        q = (DVec4::new(m[0].dot(q), m[1].dot(q), m[2].dot(q), m[3].dot(q)) + q * d).normalize();
    }
    let r = DQuat::from_vec4(q);
    (r, cb - r * ca)
}

pub fn textura(m: &escaner_core::glb::MallaTexturizada, mapa: &notas::Mapa, i: usize, pose: Mat4, k: escaner_core::camera::Intrinsics) -> Option<Vec3> {
    let f = mapa.cara[i];
    if f == u32::MAX {
        return None;
    }
    let t = [0, 1, 2].map(|j| m.indices[f as usize * 3 + j] as usize);
    let q = t.map(|t| Vec3::from(m.posiciones[t]));
    let p = pose.transform_point3(k.unproject((i % mapa.w) as f32 + 0.5, (i / mapa.w) as f32 + 0.5, mapa.z[i]));
    let n = (q[1] - q[0]).cross(q[2] - q[0]);
    let (b1, b2) = ((p - q[0]).cross(q[2] - q[0]).dot(n) / n.length_squared(), (q[1] - q[0]).cross(p - q[0]).dot(n) / n.length_squared());
    Some(color_en(m, t, Vec3::new(1.0 - b1 - b2, b1, b2)))
}

/// Color del atlas en un punto (baricéntricas) de una cara.
pub fn color_en(m: &escaner_core::glb::MallaTexturizada, t: [usize; 3], b: Vec3) -> Vec3 {
    let uv = Vec2::from(m.uv[t[0]]) * b.x + Vec2::from(m.uv[t[1]]) * b.y + Vec2::from(m.uv[t[2]]) * b.z;
    let c = (uv * Vec2::new(m.ancho as f32, m.alto as f32) - 0.5).clamp(Vec2::ZERO, Vec2::new(m.ancho as f32 - 1.001, m.alto as f32 - 1.001));
    let g = |x: usize, y: usize| {
        let o = ((c.y as usize + y) * m.ancho + c.x as usize + x) * 3;
        Vec3::new(m.atlas[o] as f32, m.atlas[o + 1] as f32, m.atlas[o + 2] as f32)
    };
    let (a, b) = (c.x.fract(), c.y.fract());
    (g(0, 0) * (1.0 - a) + g(1, 0) * a) * (1.0 - b) + (g(0, 1) * (1.0 - a) + g(1, 1) * a) * b
}

/// Imagen RGB de la malla con textura (magenta donde no hay nada).
pub fn vista(m: &escaner_core::glb::MallaTexturizada, pose: Mat4, k: escaner_core::camera::Intrinsics, w: usize, h: usize) -> Vec<u8> {
    let mapa = notas::dibuja(&m.posiciones, &m.indices, pose, k, w, h);
    (0..w * h).into_par_iter().flat_map_iter(|i| textura(m, &mapa, i, pose, k).map_or([255, 0, 255], |c| c.to_array().map(|x| x as u8))).collect()
}

/// (PSNR, nitidez) de una foto apartada, con una ganancia por canal. Nitidez: gradiente de la textura entre el de la foto, donde esta tiene dibujo.
pub fn compara(m: &escaner_core::glb::MallaTexturizada, img: &Imagen, pose: Mat4, k: escaner_core::camera::Intrinsics, objeto: f32) -> (f64, f64) {
    let mapa = notas::dibuja(&m.posiciones, &m.indices, pose, k, img.w, img.h);
    let r: Vec<Option<Vec3>> = (0..img.w * img.h).into_par_iter().map(|i| {
        // Solo lo que rodean las cámaras: el resto de la habitación está visto de lejos.
        let p = pose.transform_point3(k.unproject((i % img.w) as f32 + 0.5, (i / img.w) as f32 + 0.5, mapa.z[i]));
        (mapa.z[i] < 20.0 && Vec2::new(p.x, p.z).length() < objeto).then(|| textura(m, &mapa, i, pose, k)).flatten()
    }).collect();
    let foto = |i: usize| Vec3::new(img.rgb[i * 3] as f32, img.rgb[i * 3 + 1] as f32, img.rgb[i * 3 + 2] as f32);
    let (mut a, mut b) = (Vec3::ZERO, Vec3::ONE);
    r.iter().enumerate().for_each(|(i, c)| if let Some(c) = c { a += *c * foto(i); b += *c * *c });
    let g = a / b;
    let (mut e, mut n, mut gr, mut gf) = (0f64, 0f64, 0f64, 0f64);
    let l = |c: Vec3| c.dot(Vec3::new(0.3, 0.59, 0.11));
    for i in 0..r.len() - img.w - 1 {
        let (Some(c), Some(x), Some(y)) = (r[i], r[i + 1], r[i + img.w]) else { continue };
        e += ((c * g - foto(i)).length_squared() / 3.0) as f64;
        n += 1.0;
        let grad = |c: f32, x: f32, y: f32| ((x - c).powi(2) + (y - c).powi(2)).sqrt() as f64;
        let f = grad(l(foto(i)), l(foto(i + 1)), l(foto(i + img.w)));
        if f > 4.0 {
            gf += f;
            gr += grad(l(c * g), l(x * g), l(y * g));
        }
    }
    (10.0 * (65025.0 / (e / n.max(1.0)).max(1e-6)).log10(), gr / gf.max(1e-6))
}

