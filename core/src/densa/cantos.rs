//! Último paso de cada foto: los píxeles del fondo pegados a un canto.
//!
//! La ventana con la que se compara un píxel abarca unos cinco a cada lado. Si el fondo es liso y el canto fuerte, el parecido lo pone el canto,
//! y el fondo de al lado hereda la profundidad del objeto: el canto engorda. Aquí, junto a un salto de profundidad, cada píxel se
//! queda en el lado al que se parece en color. Es la mediana ponderada por color de los artículos de estéreo (Ma y otros, 2013), con planos en
//! vez de profundidades sueltas; código propio.

use super::{Ajustes, Mapa, NADA, rayo};
use crate::camera::Intrinsics;
use glam::Vec2;
use rayon::prelude::*;

#[derive(Clone, Copy, Debug)]
pub struct Cantos {
    /// Hasta dónde se mira (píxeles) y cuántas veces.
    pub radio: i32,
    pub vueltas: usize,
    /// Niveles de gris que ya son otro color.
    pub gris: f32,
    /// Salto de profundidad, relativo.
    pub salto: f32,
    /// Cuánto más tiene que pesar el otro lado para cambiarse.
    pub ventaja: f32,
}

impl Default for Cantos {
    fn default() -> Self {
        Self { radio: 9, vueltas: 3, gris: 12.0, salto: 0.01, ventaja: 1.5 }
    }
}

/// Devuelve cuántos píxeles han cambiado de lado.
pub fn afila(m: &mut Mapa, gris: &[u8], k: &Intrinsics, a: &Ajustes, c: &Cantos) -> usize {
    let (w, h) = (m.w as i32, m.h as i32);
    if gris.len() != m.w * m.h { return 0 }
    let mut total = 0;
    for _ in 0..c.vueltas {
        let z: Vec<f32> = (0..m.w * m.h).into_par_iter().map(|p| if m.c[p] == NADA || m.c(p) > a.coste_max { 0.0 } else { m.z(p) }).collect();
        let cambia: Vec<(usize, usize, u16)> = (0..m.w * m.h).into_par_iter().filter_map(|p| {
            let zp = z[p];
            if zp <= 0.0 { return None }
            let (x, y) = ((p % m.w) as i32, (p / m.w) as i32);
            // ¿Hay un salto cerca? Ocho direcciones, a dos distancias.
            let r = c.radio;
            let mira = |dx: i32, dy: i32| { let (a, b) = (x + dx, y + dy); if a < 0 || b < 0 || a >= w || b >= h { 0.0 } else { z[(b * w + a) as usize] } };
            let hay = [r, r / 2].iter().any(|&r| [(r, 0), (-r, 0), (0, r), (0, -r), (r, r), (-r, r), (r, -r), (-r, -r)].iter().any(|d| { let v = mira(d.0, d.1); v > 0.0 && (v - zp).abs() > c.salto * zp.min(v) }));
            if !hay { return None }
            let np = m.n(p);
            let rp = rayo(k, Vec2::new(x as f32 + 0.5, y as f32 + 0.5));
            let dp = zp * np.dot(rp);
            let (mut mio, mut otro, mut mejor) = (0.0f32, 0.0f32, (0.0f32, usize::MAX, 0.0f32));
            for dy in (-r..=r).step_by(2) {
                for dx in (-r..=r).step_by(2) {
                    let (a, b) = (x + dx, y + dy);
                    if (dx == 0 && dy == 0) || a < 0 || b < 0 || a >= w || b >= h { continue }
                    let q = (b * w + a) as usize;
                    if z[q] <= 0.0 { continue }
                    let g = (gris[q] as f32 - gris[p] as f32) / c.gris;
                    let s = (-g * g - (dx * dx + dy * dy) as f32 / (r * r) as f32).exp();
                    if s < 1e-3 { continue }
                    // El plano de este píxel, visto desde el otro.
                    let rq = rayo(k, Vec2::new(a as f32 + 0.5, b as f32 + 0.5));
                    let den = np.dot(rq);
                    let zm = if den < -1e-3 { dp / den } else { zp };
                    if (zm - z[q]).abs() < 0.5 * c.salto * z[q] || (zp - z[q]).abs() < 0.5 * c.salto * z[q] { mio += s; continue }
                    let nq = m.n(q);
                    let den = nq.dot(rp);
                    if den > -0.05 { continue }
                    let zq = z[q] * nq.dot(rq) / den;
                    if (zq - zp).abs() < c.salto * zp || (zq - z[q]).abs() > 0.1 * z[q] { continue }
                    otro += s;
                    if s > mejor.0 { mejor = (s, q, zq) }
                }
            }
            (otro > c.ventaja * mio && mejor.1 != usize::MAX).then(|| (p, mejor.1, super::a16(mejor.2, m.rango)))
        }).collect();
        for (p, q, z) in &cambia { (m.z[*p], m.n[*p], m.c[*p]) = (*z, m.n[*q], m.c[*q]) }
        total += cambia.len();
        if cambia.is_empty() { break }
    }
    total
}
