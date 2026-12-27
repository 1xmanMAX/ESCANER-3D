//! El ajuste conjunto (puntos de la foto + LiDAR) para poses que vienen de fuera, tomas clave de una en una: lo usa `cierre` mientras se escanea con ARKit.

use super::{nube, Clave, Fotograma, Odometria, Piramide, Tapa, Vista};
use crate::camera::Intrinsics;
use glam::{Mat4, Quat, Vec3};
use std::sync::Arc;

/// Foto en gris, ya reducida.
pub(crate) struct Gris {
    pub w: usize,
    pub h: usize,
    pub k: Intrinsics,
    pub g: Vec<u8>,
}

impl Gris {
    pub(crate) fn jpeg(&self) -> Vec<u8> {
        let mut j = vec![];
        if jpeg_encoder::Encoder::new(&mut j, 92).encode(&self.g, self.w as u16, self.h as u16, jpeg_encoder::ColorType::Luma).is_err() { j.clear() }
        j
    }
    pub(crate) fn abre(j: &[u8], k: Intrinsics) -> Option<Self> {
        let g = crate::textura::lee_jpeg_bytes(j.to_vec()).ok()?;
        Some(Self { w: g.w, h: g.h, k, g: g.rgb.iter().step_by(3).copied().collect() })
    }

    /// Media por cuadros hasta `lado` px o menos.
    pub(crate) fn de(g: &[u8], w: usize, h: usize, paso: usize, k: Intrinsics, lado: usize) -> Self {
        let p = w.max(h).div_ceil(lado).max(1);
        let (nw, nh) = (w / p, h / p);
        let q = (p * p) as u32;
        let s = (0..nw * nh).map(|i| {
            let (x, y) = (i % nw * p, i / nw * p);
            ((0..p).map(|j| g[(y + j) * paso + x..][..p].iter().map(|v| *v as u32).sum::<u32>()).sum::<u32>() / q) as u8
        }).collect();
        Self { w: nw, h: nh, k: k.scaled(1.0 / p as f32, 1.0 / p as f32), g: s }
    }
}

impl Odometria {
    pub(crate) fn cuantas_claves(&self) -> usize { self.claves.len() }

    /// Añade una toma: su profundidad (solo la fiable), su foto y su pose de fuera. `antes`: la de fuera en la clave anterior.
    /// Se coloca donde diga lo ya corregido más `desde` (el paso que se le supone). `duda`: lo que puede fallar de más ese paso (m, rad).
    pub(crate) fn pon_de_fuera(&mut self, f: &Fotograma, gris: &Gris, m: Mat4, antes: Option<Mat4>, desde: Mat4, duda: (f32, f32)) {
        let (r, p) = match (self.claves.last(), antes) {
            (Some(c), Some(_)) => {
                let x = Mat4::from_rotation_translation(c.r, c.p) * desde;
                (Quat::from_mat4(&x).normalize(), x.w_axis.truncate())
            }
            _ => (Quat::from_mat4(&m).normalize(), m.w_axis.truncate()),
        };
        let vista = Vista { pir: Arc::new(Piramide::nueva(&gris.g, gris.w, gris.h, gris.w, gris.k)), cam: 0, giro: Quat::IDENTITY, dt: 0.0, w: Vec3::ZERO, fila: 0.0, alto: gris.h as f32 };
        (self.r, self.p, self.v) = (r, p, Vec3::ZERO);
        let n = self.claves.len();
        self.alta(std::slice::from_ref(&vista), f, n);
        let giro = antes.map_or(Quat::IDENTITY, |a| Quat::from_mat4(&(a.inverse() * m)).normalize());
        self.pasos.push((antes.map_or(Vec3::ZERO, |a| (a.inverse() * m).w_axis.truncate()), duda.0));
        let t = Tapa::de(f);
        let s_giro = duda.1 + self.a.s_giro.0 + self.a.s_giro.1 * giro.angle_between(Quat::IDENTITY);
        let arriba = Quat::from_mat4(&m).normalize().inverse() * Vec3::NEG_Y;
        self.claves.push(Clave { i: n, r, p, v: Vec3::ZERO, g: arriba, giro, s_giro, vistas: vec![vista], z: t.z.into_owned(), zw: t.w, k: t.k, obs: vec![], nube: nube(f) });
        self.adelgaza();
    }

    /// Un ajuste corto, entre un grupo de claves nuevas y el siguiente.
    pub(crate) fn asienta_de_fuera(&mut self, desde: usize) {
        self.recoloca();
        self.reencuentra_desde(1, desde);
        self.ajusta(4);
    }

    /// Ajuste tras añadir claves (de `desde` en adelante). `entero`: volver a buscar los puntos de todas, no solo los de las nuevas.
    pub(crate) fn ajusta_de_fuera(&mut self, desde: usize, entero: bool) -> Vec<Mat4> {
        self.recoloca();
        self.reencuentra_desde(1, if entero { 0 } else { desde });
        self.ajusta(8);
        if entero {
            self.reencuentra(1);
            self.ajusta(8);
        }
        self.claves.iter().map(|c| Mat4::from_rotation_translation(c.r, c.p)).collect()
    }
}
