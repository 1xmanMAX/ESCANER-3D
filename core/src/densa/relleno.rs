//! Lo que las fotos no miden lo pone la guía (la malla del LiDAR), entera y aunque la vea una sola foto: una pantalla negra o una pared lisa no pueden
//! desaparecer porque las fotos no digan nada de ellas. Solo se quita lo que las fotos contradicen: ven a través, o miden otra superficie delante.

use super::{Camara, Vista, pon, rayo, ve_malla};
use crate::camera::Intrinsics;
use crate::mesh::Mesh;
use crate::tsdf::{BLOCK, BLOCK_VOXELS, TsdfVolume, WEIGHT_SCALE};
use glam::{Vec2, Vec3};
use rayon::prelude::*;

/// Lo medido en una foto y lo que ve de la guía, a un cuarto de resolución. 0 = nada.
pub struct Testigo {
    pub w: usize,
    pub h: usize,
    pub k: Intrinsics,
    pub cam: Camara,
    pub medido: Vec<f32>,
    pub guia: Vec<f32>,
}

impl Testigo {
    /// `d`: profundidad contrastada, de `w`×`h`.
    pub fn nuevo(f: &Vista, k: &Intrinsics, w: usize, h: usize, d: &[f32], guia: &Mesh) -> Self {
        let (a, b, k, cam) = (w / 4, h / 4, k.scaled(0.25, 0.25), Camara::nueva(f.cam_a_mundo));
        // De cada cuadro, la mediana de lo medido, si es al menos la cuarta parte.
        let medido = (0..a * b).into_par_iter().map(|p| {
            let mut v: Vec<f32> = (0..16).map(|q| d[(p / a * 4 + q / 4) * w + p % a * 4 + q % 4]).filter(|z| *z > 0.0).collect();
            v.sort_by(f32::total_cmp);
            if v.len() >= 4 { v[v.len() / 2] } else { 0.0 }
        }).collect();
        let guia = ve_malla(guia, &cam, &k, a, b).into_iter().map(|g| g.0).collect();
        Self { w: a, h: b, k, cam, medido, guia }
    }
}

/// Olvida las medidas de las que no ha salido superficie: no pueden vetar a la guía y dejar un hueco. `fotos`: la malla solo con lo medido.
pub fn solo_lo_que_queda(t: &mut [Testigo], fotos: &Mesh, margen: f32) {
    t.par_iter_mut().for_each(|t| {
        let r = ve_malla(fotos, &t.cam, &t.k, t.w, t.h);
        t.medido.iter_mut().zip(&r).for_each(|(d, r)| if (*d - r.0).abs() > margen { *d = 0.0 });
    });
}

/// Píxel del testigo en el que cae `p` y su profundidad, si lo ve sin otra parte de la guía delante.
fn ve(t: &Testigo, p: Vec3) -> Option<(usize, f32)> {
    let c = t.cam.r * p + t.cam.t;
    if c.z < 0.05 { return None }
    let q = pon(&t.k, c);
    if q.x < 0.0 || q.y < 0.0 || q.x >= t.w as f32 || q.y >= t.h as f32 { return None }
    let i = q.y as usize * t.w + q.x as usize;
    (t.guia[i] > 0.0 && c.z - t.guia[i] < 0.02).then_some((i, c.z))
}

/// La guía sin lo que la mayoría de las fotos que lo ven contradicen. Que dos fotos coincidan en el reflejo de una pantalla no basta para borrarla.
pub fn sin_lo_contradicho(guia: &Mesh, t: &[Testigo]) -> Mesh {
    let fuera: Vec<bool> = guia.positions.par_iter().map(|p| {
        let p = Vec3::from(*p);
        let (mut ven, mut no) = (0, 0);
        for t in t {
            let Some((i, z)) = ve(t, p) else { continue };
            ven += 1;
            let d = t.medido[i];
            // Más allá (se ve a través) o más acá (la superficie de verdad está delante).
            no += (d > z + 0.01 + 0.01 * z || (d > 0.0 && d < z - 0.006 - 0.005 * z)) as u32;
        }
        no >= 2 && 2 * no > ven
    }).collect();
    let mut m = guia.clone();
    m.indices = guia.indices.chunks_exact(3).filter(|t| t.iter().filter(|v| fuera[**v as usize]).count() < 2).flatten().copied().collect();
    m
}

/// Profundidad de la guía ya limpia en esa foto, solo dentro de la caja.
pub fn profundidad(t: &Testigo, limpia: &Mesh, dentro: &(dyn Fn(Vec3) -> bool + Sync)) -> Vec<f32> {
    let rt = t.cam.r.transpose();
    ve_malla(limpia, &t.cam, &t.k, t.w, t.h).into_par_iter().enumerate().map(|(i, (z, _))| {
        let q = Vec2::new((i % t.w) as f32 + 0.5, (i / t.w) as f32 + 0.5);
        if z > 0.0 && dentro(rt * (rayo(&t.k, q) * z - t.cam.t)) { z } else { 0.0 }
    }).collect()
}

/// Donde lo fundido de las fotos no llega a `minimo`, completa con lo de la guía hasta ese peso. Pero no donde la mayoría de las fotos ya sabe que hay
/// vacío o que es el interior, justo detrás de la superficie que miden: ahí la guía, unos milímetros desviada, pondría una segunda cáscara.
pub fn completa(vol: &mut TsdfVolume, guia: &TsdfVolume, t: &[Testigo], minimo: f32) {
    let (lado, banda) = (guia.params.voxel_size, guia.params.truncation);
    let sirve: Vec<Vec<bool>> = guia.blocks.par_iter().zip(&guia.coords).map(|(b, c)| (0..BLOCK_VOXELS).map(|v| {
        if b.weight[v] == 0 { return false }
        let l = glam::IVec3::new(v as i32 % BLOCK, v as i32 / BLOCK % BLOCK, v as i32 / (BLOCK * BLOCK));
        let p = ((*c * BLOCK + l).as_vec3() + 0.5) * lado;
        let (mut si, mut no) = (0, 0);
        for t in t {
            let x = t.cam.r * p + t.cam.t;
            if x.z < 0.05 { continue }
            let q = pon(&t.k, x);
            if q.x < 0.0 || q.y < 0.0 || q.x >= t.w as f32 || q.y >= t.h as f32 { continue }
            let i = q.y as usize * t.w + q.x as usize;
            let (d, g) = (t.medido[i], t.guia[i]);
            // Más de 3 cm por detrás de lo que esta foto ve: no dice nada.
            if x.z > d.max(g) + 0.03 { continue }
            if d <= 0.0 || (x.z - d).abs() <= banda { si += 1 } else { no += 1 }
        }
        si >= no
    }).collect()).collect();
    vol.changes += 1;
    for ((b, c), sirve) in guia.blocks.iter().zip(&guia.coords).zip(&sirve) {
        if !sirve.contains(&true) { continue }
        let i = vol.reserva(*c);
        let o = &mut vol.blocks[i];
        for v in 0..BLOCK_VOXELS {
            let w = o.weight(v);
            if !sirve[v] || w >= minimo { continue }
            o.tsdf[v] = ((o.tsdf[v] as f32 * w + b.tsdf[v] as f32 * (minimo - w)) / minimo).round() as i16;
            o.weight[v] = (minimo * WEIGHT_SCALE).ceil() as u16;
        }
        vol.stamps[i] = vol.changes;
    }
}
