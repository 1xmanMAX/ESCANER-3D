//! Distancia de la cámara a una pared, para comprobar el LiDAR con una cinta métrica.
//!
//! Se ajusta un plano a la zona central y se devuelve la distancia perpendicular: no hace falta apuntar
//! perfectamente de frente.

use crate::camera::Intrinsics;
use crate::linalg::symmetric_eigen3;
use glam::{Mat3, Vec3};

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PlaneCheck {
    /// Distancia perpendicular del centro óptico al plano (m).
    pub distance: f32,
    /// Dispersión de los puntos respecto al plano (m, RMS).
    pub rms: f32,
    /// Ángulo entre el eje de la cámara y la normal de la pared (grados).
    pub tilt_deg: f32,
    pub points: u32,
}

/// `depth` en metros fila a fila (0 = sin dato). `None` si la zona central no es una pared lisa.
pub fn wall_distance(depth: &[f32], confidence: Option<&[u8]>, w: usize, h: usize, k: Intrinsics) -> Option<PlaneCheck> {
    let mut pts = Vec::new();
    for y in h * 3 / 10..h * 7 / 10 {
        for x in w * 3 / 10..w * 7 / 10 {
            let i = y * w + x;
            let d = depth[i];
            if d > 0.05 && d.is_finite() && confidence.is_none_or(|c| c[i] >= 2) {
                pts.push(Vec3::new((x as f32 + 0.5 - k.cx) / k.fx * d, (y as f32 + 0.5 - k.cy) / k.fy * d, d));
            }
        }
    }
    let total = (h * 7 / 10 - h * 3 / 10) * (w * 7 / 10 - w * 3 / 10);
    let mut result = None;
    // Tres vueltas quitando lo que se aparta del plano (un interruptor, un cuadro).
    for _ in 0..3 {
        if pts.len() < total / 2 {
            return None;
        }
        let c = pts.iter().sum::<Vec3>() / pts.len() as f32;
        let mut cov = Mat3::ZERO;
        for p in &pts {
            let d = *p - c;
            cov += Mat3::from_cols(d * d.x, d * d.y, d * d.z);
        }
        let n = symmetric_eigen3(cov * (1.0 / pts.len() as f32)).1.col(0).normalize_or_zero();
        let rms = (pts.iter().map(|p| n.dot(*p - c).powi(2)).sum::<f32>() / pts.len() as f32).sqrt();
        result = Some(PlaneCheck {
            distance: n.dot(c).abs(),
            rms,
            tilt_deg: n.z.abs().clamp(0.0, 1.0).acos().to_degrees(),
            points: pts.len() as u32,
        });
        let limit = (2.5 * rms).max(0.004);
        pts.retain(|p| n.dot(*p - c).abs() < limit);
    }
    result.filter(|r| r.rms < 0.03 && r.tilt_deg < 35.0)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn measures_tilted_wall_ignoring_a_switch() {
        let k = Intrinsics { fx: 210.0, fy: 210.0, cx: 128.0, cy: 96.0 };
        let n = Vec3::new(0.2, -0.1, 1.0).normalize();
        let depth: Vec<f32> = (0..256 * 192)
            .map(|i| {
                let r = Vec3::new(((i % 256) as f32 + 0.5 - k.cx) / k.fx, ((i / 256) as f32 + 0.5 - k.cy) / k.fy, 1.0);
                let noise = (((i * 7919) % 101) as f32 / 101.0 - 0.5) * 0.006;
                // Interruptor de 2 cm de grueso en una esquina de la zona central.
                let bump = if (90..110).contains(&(i % 256)) && (70..90).contains(&(i / 256)) { -0.02 } else { 0.0 };
                1.5 / n.dot(r) + noise + bump
            })
            .collect();
        let r = wall_distance(&depth, None, 256, 192, k).unwrap();
        assert!((r.distance - 1.5).abs() < 0.001 && (r.tilt_deg - 12.6).abs() < 0.5, "{r:?}");
        // Una esquina no es una pared.
        let corner: Vec<f32> = (0..256 * 192).map(|i| 1.5 + ((i % 256) as f32 - 128.0).abs() * 0.01).collect();
        assert!(wall_distance(&corner, None, 256, 192, k).is_none());
    }
}
