//! Marcadores AprilTag como puntos de control, medidos por triangulación de muchas vistas.
//!
//! Tocar la malla da ±1 vóxel. Aquí cada fotograma aporta el centro del marcador con precisión
//! subpíxel y se resuelve el punto 3D que minimiza el error de reproyección en todas las vistas
//! (robusto, con σ estimada). El centro no depende de saber el tamaño impreso.
//!
//! Familia tag36h11: la más extendida, con 11 bits de distancia (sin falsos positivos en la práctica).

use crate::camera::Intrinsics;
use glam::{DMat3, DMat4, DVec2, DVec3};
use kornia_apriltag::family::TagFamilyKind;
use kornia_apriltag::{AprilTagDecoder, DecodeTagsConfig};
use kornia_image::{Image, ImageSize};
use rustc_hash::FxHashMap;

#[derive(Clone, Debug)]
pub struct TagDetection {
    pub id: u32,
    /// Centro en píxeles (el centro del primer píxel es 0.5, 0.5).
    pub center: DVec2,
    /// Lado medio en píxeles.
    pub size_px: f64,
}

struct Observation {
    pixel: DVec2,
    k: Intrinsics,
    world_to_cam: DMat4,
    centre: DVec3,
}

#[derive(Clone, Debug)]
pub struct Marker {
    pub id: u32,
    /// Posición en el marco de las poses (mundo ARKit de la sección).
    pub position: DVec3,
    /// Desviación típica estimada (m), la peor de las tres direcciones.
    pub sigma: f64,
    /// Error medio de reproyección (px).
    pub reprojection_px: f64,
    pub views: u32,
}

#[derive(Default)]
pub struct MarkerTracker {
    decoder: Option<(ImageSize, AprilTagDecoder)>,
    seen: FxHashMap<u32, Vec<Observation>>,
}

/// Marcadores muy pequeños en la imagen: el centro pierde precisión.
const MIN_SIZE_PX: f64 = 24.0;
/// Separación angular mínima entre vistas para fijar la distancia.
const MIN_PARALLAX_DEG: f64 = 5.0;
/// Por debajo de esto el error de las poses de ARKit domina al de píxel.
const PIXEL_SIGMA: f64 = 0.5;

impl MarkerTracker {
    pub fn detect(&mut self, luma: &[u8], width: usize, height: usize, stride: usize) -> Vec<TagDetection> {
        let size = ImageSize { width, height };
        if self.decoder.as_ref().is_none_or(|d| d.0 != size) {
            let decoder = DecodeTagsConfig::new(vec![TagFamilyKind::Tag36H11]).and_then(|c| AprilTagDecoder::new(c, size));
            let Ok(d) = decoder else { return Vec::new() };
            self.decoder = Some((size, d));
        }
        let data: Vec<u8> = (0..height).flat_map(|y| luma[y * stride..y * stride + width].iter().copied()).collect();
        let Ok(img) = Image::<u8, 1>::new(size, data) else { return Vec::new() };
        let decoder = &mut self.decoder.as_mut().unwrap().1;
        let found = decoder.decode(&img).unwrap_or_default();
        decoder.clear();
        found
            .into_iter()
            .filter(|d| d.hamming <= 1 && d.decision_margin > 20.0)
            .map(|d| {
                let c = d.quad.corners.map(|c| DVec2::new(c.x as f64, c.y as f64));
                // Centro proyectivo: cruce de las diagonales (la media de esquinas está sesgada).
                let (a, b) = (c[2] - c[0], c[3] - c[1]);
                let t = (c[1] - c[0]).perp_dot(b) / a.perp_dot(b);
                let size_px = (0..4).map(|i| (c[(i + 1) % 4] - c[i]).length()).sum::<f64>() / 4.0;
                TagDetection { id: d.id as u32, center: c[0] + a * t, size_px }
            })
            .collect()
    }

    /// Detecta y acumula las observaciones de un fotograma. Pose cámara → mundo en OpenCV.
    pub fn observe(&mut self, luma: &[u8], width: usize, height: usize, stride: usize, k: Intrinsics, cam_to_world: DMat4) -> Vec<TagDetection> {
        let found = self.detect(luma, width, height, stride);
        for d in found.iter().filter(|d| d.size_px >= MIN_SIZE_PX) {
            let centre = cam_to_world.w_axis.truncate();
            let list = self.seen.entry(d.id).or_default();
            // Vistas casi repetidas no aportan y sesgarían la σ.
            if list.len() < 200 && list.iter().all(|o| o.centre.distance(centre) > 0.03) {
                list.push(Observation { pixel: d.center, k, world_to_cam: cam_to_world.inverse(), centre });
            }
        }
        found
    }

    pub fn clear(&mut self) {
        self.seen.clear();
    }

    pub fn solve(&self) -> Vec<Marker> {
        let mut out: Vec<Marker> = self.seen.iter().filter_map(|(id, o)| triangulate(*id, o)).collect();
        out.sort_by_key(|m| m.id);
        out
    }
}

fn ray(o: &Observation) -> DVec3 {
    let c = DVec3::new((o.pixel.x - o.k.cx as f64) / o.k.fx as f64, (o.pixel.y - o.k.cy as f64) / o.k.fy as f64, 1.0);
    o.world_to_cam.inverse().transform_vector3(c).normalize()
}

fn triangulate(id: u32, obs: &[Observation]) -> Option<Marker> {
    if obs.len() < 3 {
        return None;
    }
    let rays: Vec<DVec3> = obs.iter().map(ray).collect();
    let spread = rays.iter().flat_map(|a| rays.iter().map(move |b| a.dot(*b))).fold(1.0, f64::min);
    if spread > MIN_PARALLAX_DEG.to_radians().cos() {
        return None;
    }
    // Inicio: punto más cercano a todos los rayos.
    let (mut a, mut b) = (DMat3::ZERO, DVec3::ZERO);
    for (o, d) in obs.iter().zip(&rays) {
        let p = DMat3::IDENTITY - DMat3::from_cols(*d * d.x, *d * d.y, *d * d.z);
        a += p;
        b += p * o.centre;
    }
    let mut x = a.inverse() * b;

    // Gauss-Newton sobre la reproyección con pesos de Cauchy (c = 1 px).
    let mut info = DMat3::ZERO;
    let (mut sum, mut weight) = (0.0, 0.0);
    for _ in 0..20 {
        let (mut h, mut g) = (DMat3::ZERO, DVec3::ZERO);
        (sum, weight) = (0.0, 0.0);
        for o in obs {
            let c = o.world_to_cam.transform_point3(x);
            if c.z <= 0.05 {
                return None;
            }
            let (fx, fy) = (o.k.fx as f64, o.k.fy as f64);
            let r = DVec2::new(fx * c.x / c.z + o.k.cx as f64, fy * c.y / c.z + o.k.cy as f64) - o.pixel;
            let w = 1.0 / (1.0 + r.length_squared());
            let rot = DMat3::from_mat4(o.world_to_cam).transpose();
            let ju = rot * DVec3::new(fx / c.z, 0.0, -fx * c.x / (c.z * c.z));
            let jv = rot * DVec3::new(0.0, fy / c.z, -fy * c.y / (c.z * c.z));
            for (j, e) in [(ju, r.x), (jv, r.y)] {
                h += DMat3::from_cols(j * j.x, j * j.y, j * j.z) * w;
                g += j * (w * e);
            }
            sum += w * r.length_squared();
            weight += w;
        }
        let step = h.inverse() * g;
        x -= step;
        info = h;
        if step.length() < 1e-7 {
            break;
        }
    }
    let rms = (sum / weight).sqrt();
    if !x.is_finite() || rms > 5.0 {
        return None;
    }
    let cov = info.inverse() * rms.max(PIXEL_SIGMA).powi(2);
    let sigma = cov.x_axis.x.max(cov.y_axis.y).max(cov.z_axis.z).sqrt();
    Some(Marker { id, position: x, sigma, reprojection_px: rms, views: obs.len() as u32 })
}

#[cfg(test)]
mod tests {
    use super::*;

    /// tag36h11 nº 7 con su margen blanco (10×10).
    const TAG7: [&str; 10] = [
        "1111111111", "1000000001", "1000010001", "1000011001", "1001010001", "1010111001", "1000011101", "1001010001", "1000000001", "1111111111",
    ];
    const W: usize = 960;
    const H: usize = 720;

    /// Imagen de una pared clara con el marcador (lado negro 8/10 del total), con 3×3 submuestras.
    fn render(k: Intrinsics, c2w: DMat4, tag_to_world: DMat4, side: f64, noise: &mut u32) -> Vec<u8> {
        let inv = tag_to_world.inverse();
        let o = inv.transform_point3(c2w.w_axis.truncate());
        let m = inv * c2w;
        (0..W * H)
            .map(|i| {
                let mut s = 0.0;
                for sub in 0..9 {
                    let (u, v) = ((i % W) as f64 + (sub % 3) as f64 / 3.0 + 1.0 / 6.0, (i / W) as f64 + (sub / 3) as f64 / 3.0 + 1.0 / 6.0);
                    let d = m.transform_vector3(DVec3::new((u - k.cx as f64) / k.fx as f64, (v - k.cy as f64) / k.fy as f64, 1.0));
                    let p = o - d * (o.z / d.z);
                    // Celda del patrón: 10 celdas en total, 8 dentro del borde negro.
                    let (cx, cy) = (p.x / side * 8.0 + 5.0, p.y / side * 8.0 + 5.0);
                    let inside = (0.0..10.0).contains(&cx) && (0.0..10.0).contains(&cy);
                    s += if inside && TAG7[cy as usize].as_bytes()[cx as usize] == b'0' { 35.0 } else if inside { 215.0 } else { 150.0 };
                }
                *noise = noise.wrapping_mul(1664525).wrapping_add(1013904223);
                (s / 9.0 + (*noise >> 24) as f64 / 255.0 * 12.0 - 6.0).clamp(0.0, 255.0) as u8
            })
            .collect()
    }

    #[test]
    fn locates_marker_to_millimetres() {
        let k = Intrinsics { fx: 720.0, fy: 720.0, cx: 481.3, cy: 357.8 };
        let truth = DVec3::new(0.4, 1.2, -2.0);
        // Pared vertical algo girada; y del patrón hacia abajo.
        let tag = DMat4::from_translation(truth) * DMat4::from_rotation_y(0.3) * DMat4::from_rotation_x(std::f64::consts::PI);
        let mut tracker = MarkerTracker::default();
        let mut noise = 7;
        let mut centre_err = 0.0;
        for i in 0..7 {
            let pos = DVec3::new(-0.9 + 0.35 * i as f64, 1.0 + 0.1 * (i % 3) as f64, -0.3 + 0.08 * i as f64);
            let z = (truth + DVec3::new(0.1, -0.05, 0.0) - pos).normalize();
            let x = DVec3::NEG_Y.cross(z).normalize();
            let c2w = DMat4::from_cols(x.extend(0.0), z.cross(x).extend(0.0), z.extend(0.0), pos.extend(1.0));
            let img = render(k, c2w, tag, 0.16, &mut noise);
            let c = c2w.inverse().transform_point3(truth);
            let want = DVec2::new(720.0 * c.x / c.z + 481.3, 720.0 * c.y / c.z + 357.8);
            let found = tracker.observe(&img, W, H, W, k, c2w);
            assert_eq!(found.iter().map(|d| d.id).collect::<Vec<_>>(), [7], "vista {i}");
            println!("vista {i}: {:.0} px, desvío {:?}", found[0].size_px, found[0].center - want);
            centre_err += (found[0].center - want).length() / 7.0;
        }
        let m = &tracker.solve()[0];
        let e = (m.position - truth).length();
        println!("marcador: error {:.2} mm, σ {:.2} mm, reproyección {:.2} px, centro {centre_err:.3} px", e * 1e3, m.sigma * 1e3, m.reprojection_px);
        assert!(e < 0.002 && m.views == 7);
        assert!(centre_err < 0.3);
    }

    #[test]
    fn needs_parallax() {
        let k = Intrinsics { fx: 720.0, fy: 720.0, cx: 480.0, cy: 360.0 };
        let o = |x: f64| Observation {
            pixel: DVec2::new(480.0 - 720.0 * x / 2.0, 360.0), k,
            world_to_cam: DMat4::from_translation(DVec3::new(-x, 0.0, 0.0)), centre: DVec3::new(x, 0.0, 0.0),
        };
        assert!(triangulate(1, &[o(0.0), o(0.03), o(0.06)]).is_none());
        assert!(triangulate(1, &[o(0.0), o(0.3), o(0.6)]).is_some());
    }
}
