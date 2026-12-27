//! Afinado de los puntos con las propias fotos, sin red. SIFT sitúa cada punto por su cuenta en cada foto y falla unas décimas de píxel; aquí, con la geometría ya
//! casi buena, el trozo de foto que rodea al punto se lleva a las demás y se encaja (Lucas y Kanade, 1981, con ganancia y brillo). La idea de repasar las pistas
//! contra las imágenes es de Pixel-Perfect SfM (Lindenberger y otros, ICCV 2021), que lo hace con mapas de una red. Código propio.

use super::{haces::{Lente, Pista}, vistas::Pose};
use glam::{DMat2, DVec2, DVec3};
use rayon::prelude::*;

/// Una foto en gris. `paso`: cuántos píxeles de los de las observaciones mide cada uno de los suyos.
pub struct Gris { pub w: usize, pub h: usize, pub paso: f64, pub v: Vec<u8> }

impl Gris {
    /// Valor y pendiente en un sitio, en píxeles suyos.
    fn lee(&self, p: DVec2) -> Option<(f64, DVec2)> {
        let (x, y) = (p.x - 0.5, p.y - 0.5); if self.v.is_empty() || !(x >= 1.0 && y >= 1.0 && x < self.w as f64 - 2.0 && y < self.h as f64 - 2.0) { return None; }
        let (i, j) = (x as usize, y as usize); let (a, b) = (x - i as f64, y - j as f64); let q = |x: usize, y: usize| self.v[y * self.w + x] as f64;
        let (p00, p10, p01, p11) = (q(i, j), q(i + 1, j), q(i, j + 1), q(i + 1, j + 1));
        let g = DVec2::new((p10 - p00) * (1.0 - b) + (p11 - p01) * b, (p01 - p00) * (1.0 - a) + (p11 - p10) * a); Some(((p00 * (1.0 - a) + p10 * a) * (1.0 - b) + (p01 * (1.0 - a) + p11 * a) * b, g))
    }
    fn media(&self) -> Gris { let (w, h) = (self.w / 2, self.h / 2); Gris { w, h, paso: 2.0 * self.paso, v: (0..w * h).map(|k| { let (x, y) = (2 * (k % w), 2 * (k / w)); let q = |x: usize, y: usize| self.v[y * self.w + x] as u32; ((q(x, y) + q(x + 1, y) + q(x, y + 1) + q(x + 1, y + 1) + 2) / 4) as u8 }).collect() } }
}

const R: i32 = 6;
const N: usize = ((2 * R + 1) * (2 * R + 1)) as usize;

/// Encaja en `g`, cerca de `p`, el trozo `t` (con su peso) deformado por `m`: píxeles de la foto de referencia → píxeles de esta. Devuelve el sitio y el parecido.
fn encaja(t: &[f64; N], w: &[f64; N], g: &Gris, p: DVec2, m: DMat2) -> Option<(DVec2, f64)> {
    let (mut p, mut m) = (p, m); let p0 = p; let mut ncc = -1.0; let sw: f64 = w.iter().sum(); let mt = t.iter().zip(w).map(|(t, w)| t * w).sum::<f64>() / sw; let vt = t.iter().zip(w).map(|(t, w)| w * (t - mt) * (t - mt)).sum::<f64>() / sw; if vt < 9.0 { return None; }
    for v in 0..12 {
        // Seis incógnitas: el sitio y la deformación. La ganancia y el brillo salen de igualar media y contraste.
        let mut s = [(0.0, DVec2::ZERO); N]; for (k, s) in s.iter_mut().enumerate() { let o = DVec2::new((k as i32 % (2 * R + 1) - R) as f64, (k as i32 / (2 * R + 1) - R) as f64); *s = g.lee(p + m * o)?; }
        let ms = s.iter().zip(w).map(|(s, w)| s.0 * w).sum::<f64>() / sw; let (mut vs, mut c) = (0.0, 0.0); for k in 0..N { let d = s[k].0 - ms; vs += w[k] * d * d; c += w[k] * d * (t[k] - mt); } vs /= sw; c /= sw; if vs < 4.0 { return None; }
        ncc = c / (vs * vt).sqrt(); if ncc < 0.5 { return None; } let ga = c / vt;
        let mut h = vec![0.0; 36]; let mut b = [0.0; 6];
        for k in 0..N { let o = DVec2::new((k as i32 % (2 * R + 1) - R) as f64, (k as i32 / (2 * R + 1) - R) as f64); let e = (s[k].0 - ms) - ga * (t[k] - mt); let j = [s[k].1.x, s[k].1.y, s[k].1.x * o.x, s[k].1.y * o.x, s[k].1.x * o.y, s[k].1.y * o.y]; for a in 0..6 { b[a] -= w[k] * j[a] * e; for q in 0..6 { h[6 * a + q] += w[k] * j[a] * j[q]; } } }
        // La deformación ya viene de la geometría: solo se corrige un poco.
        let r = 0.05 * (h[0] + h[7]) * R as f64; for a in 0..6 { h[7 * a] *= 1.001; h[7 * a] += if a > 1 { r } else { 1e-6 }; }
        let d = super::haces::cholesky(&mut h, &b, 6)?; p += DVec2::new(d[0], d[1]); m += DMat2::from_cols(DVec2::new(d[2], d[3]), DVec2::new(d[4], d[5]));
        if p.distance(p0) > 3.0 { return None; } if v > 1 && d[0].hypot(d[1]) < 0.003 { break; }
    }
    Some((p, ncc))
}

/// Repasa las observaciones de cada pista. Las que no encajan se quedan como estaban en las pistas donde casi ninguna encaja, y se quitan en las demás.
pub fn afina(l: &Lente, poses: &[Option<Pose>], ps: &mut [Pista], fotos: &[Gris]) -> (usize, usize) {
    let medias: Vec<Gris> = fotos.par_iter().map(|g| g.media()).collect();
    ps.par_iter_mut().map(|p| {
        let Some(x) = p.x else { return (0, 0) }; let n = p.obs.len(); let cam = |o: &(u32, u32, DVec2)| poses[o.0 as usize].unwrap();
        // Superficie de cara a la media de quienes la miran; de referencia, la foto que la ve más de frente y más grande.
        let normal = p.obs.iter().map(|o| (cam(o).centro() - x).normalize()).sum::<DVec3>().normalize_or_zero(); if normal == DVec3::ZERO { return (0, n); }
        let vale = |o: &(u32, u32, DVec2)| { let c = cam(o); let d = c.centro() - x; l.f / d.length() * d.normalize().dot(normal).max(0.0) / fotos[o.0 as usize].paso }; let ir = (0..n).max_by(|&a, &b| vale(&p.obs[a]).total_cmp(&vale(&p.obs[b]))).unwrap(); let (or, cr) = (p.obs[ir], cam(&p.obs[ir]));
        // En la foto que ve más pequeño, el trozo debe seguir siendo de unos píxeles: se toma de la referencia a media resolución si sobra.
        let menor = p.obs.iter().map(vale).fold(f64::INFINITY, f64::min); let gr = if vale(&or) > 1.7 * menor { &medias[or.0 as usize] } else { &fotos[or.0 as usize] };
        let ur = or.2 / gr.paso; let mut t = [0.0; N]; let mut w = [0.0; N];
        for k in 0..N { let o = DVec2::new((k as i32 % (2 * R + 1) - R) as f64, (k as i32 / (2 * R + 1) - R) as f64); let Some(q) = gr.lee(ur + o) else { return (0, n) }; t[k] = q.0; w[k] = (-o.length_squared() / (2.0 * 3.5 * 3.5)).exp(); }
        // El plano, del píxel de la referencia al de cada foto.
        let en_plano = |u: DVec2| { let (c, d) = (cr.centro(), cr.rayo(l.normal(u * gr.paso))); let q = d.dot(normal); (q.abs() > 0.15).then(|| c + d * ((x - c).dot(normal) / q)) };
        let Some(x0) = en_plano(ur) else { return (0, n) }; let (Some(xa), Some(xb)) = (en_plano(ur + DVec2::X), en_plano(ur + DVec2::Y)) else { return (0, n) };
        let nuevos: Vec<Option<DVec2>> = p.obs.iter().enumerate().map(|(i, o)| {
            if i == ir { return Some(o.2); }
            let c = cam(o); let mut g = &fotos[o.0 as usize]; let ve = |x: DVec3| l.ve(c.lleva(x)); let (u, a, b) = (ve(x0)?, ve(xa)?, ve(xb)?); let mut m = DMat2::from_cols(a - u, b - u) * (1.0 / g.paso);
            if m.determinant() > 2.5 { g = &medias[o.0 as usize]; m = DMat2::from_cols(a - u, b - u) * (1.0 / g.paso); } let e = m.determinant(); if !(0.15..6.0).contains(&e) { return None; }
            let (q, ncc) = encaja(&t, &w, g, o.2 / g.paso, m)?; (ncc > 0.8).then_some(q * g.paso)
        }).collect();
        let bien = nuevos.iter().flatten().count(); if bien < 2 || bien * 3 < n { return (0, n); }
        p.obs = p.obs.iter().zip(&nuevos).filter_map(|(o, u)| u.map(|u| (o.0, o.1, u))).collect(); (bien, n)
    }).reduce(|| (0, 0), |a, b| (a.0 + b.0, a.1 + b.1))
}
