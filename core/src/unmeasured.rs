//! Señala en pantalla lo que el LiDAR no consigue medir: una pantalla apagada, un mueble negro, un espejo.
//!
//! Ahí ARKit da confianza baja, la fusión la descarta y queda un hueco. No se rellena: con LiDAR real frente a láser, ni esa
//! medida (unos 8 cm de error mediano) ni el plano de lo que la rodea dieron una superficie en la que confiar
//! (docs/coordinacion/precision.md). Avisar deja al usuario cambiar de ángulo, usar fotos o tapar el brillo.

use crate::raycast::raycast;
use crate::tsdf::{DepthFrame, TsdfVolume};

/// Marca con 1 en `mask` (anchura × altura del fotograma) los píxeles sin medida fiable que el escaneo tampoco tiene ya
/// por haberlos visto desde otro sitio. `f.cam_to_world` es la pose con la que se funde. Devuelve la parte marcada de la imagen (0–1).
///
/// Los cantos no cuentan: siempre tienen confianza baja y se resuelven al moverse. Tampoco lo que está fuera de
/// alcance ni lo que viene sin profundidad (0), que puede ser el cielo o una ventana.
pub fn mark(vol: &TsdfVolume, f: &DepthFrame, min_weight: f32, mask: &mut [u8]) -> f32 {
    let (w, h) = (f.width, f.height);
    mask[..w * h].fill(0);
    let raw = |u: usize, v: usize| f.depth[v * f.stride + u];
    let low = |u: usize, v: usize| f.confidence.is_some_and(|(c, cs)| c[v * cs + u] < f.min_confidence.max(1));
    let seen = raycast(vol, f.intrinsics, f.cam_to_world, w, h, min_weight);
    let mut missing = vec![false; w * h];
    for v in 0..h {
        for u in 0..w {
            let d = raw(u, v);
            missing[v * w + u] = low(u, v) && d > 0.0 && d <= vol.params.max_depth && seen.depth[v * w + u] <= 0.0;
        }
    }
    // Solo manchas: el píxel y todo lo que tiene a menos de `r` píxeles LiDAR, sin saltos de profundidad.
    let r = (w / 128).max(1);
    let mut count = 0;
    for v in r..h - r {
        for u in r..w - r {
            let solid = (v - r..=v + r).step_by(r).all(|y| {
                (u - r..=u + r).step_by(r).all(|x| {
                    let (a, b) = (raw(u, v), raw(x, y));
                    missing[y * w + x] && (a - b).abs() <= 0.06 * a
                })
            });
            if solid {
                mask[v * w + u] = 1;
                count += 1;
            }
        }
    }
    count as f32 / (w * h) as f32
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::camera::Intrinsics;
    use crate::tsdf::TsdfParams;
    use glam::{Mat4, Vec3};

    #[test]
    fn marks_the_dark_screen_until_it_is_measured() {
        // Pared a 1 m con un rectángulo de confianza baja, y una línea suelta (como la de un canto) que no cuenta.
        let (w, h) = (256, 192);
        let depth = vec![1.0f32; w * h];
        let dark: Vec<u8> = (0..w * h).map(|i| if ((90..170).contains(&(i % w)) && (60..130).contains(&(i / w))) || i % w == 30 { 0 } else { 2 }).collect();
        let frame = |conf, x: f32| DepthFrame { depth: &depth, width: w, height: h, stride: w, confidence: Some((conf, w)), min_confidence: 1,
            intrinsics: Intrinsics { fx: 212.0, fy: 212.0, cx: 128.0, cy: 96.0 }, cam_to_world: Mat4::from_translation(Vec3::X * x), color: None };
        let mut vol = TsdfVolume::new(TsdfParams::default());
        (0..5).for_each(|_| _ = vol.integrate(&frame(&dark, 0.0)));
        let mut mask = vec![9; w * h];
        let part = mark(&vol, &frame(&dark, 0.0), 0.5, &mut mask);
        assert!((0.08..0.115).contains(&part), "{part}");
        assert_eq!((mask[96 * w + 128], mask[96 * w + 30], mask[96 * w + 60]), (1, 0, 0));
        let clear = vec![2; w * h];
        // Desde otro sitio sí se mide: deja de marcarse.
        (0..5).for_each(|_| _ = vol.integrate(&frame(&clear, 0.05)));
        assert!(mark(&vol, &frame(&dark, 0.0), 0.5, &mut mask) < 0.002);
    }
}
