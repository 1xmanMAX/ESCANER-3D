//! Preparación del "prompt" LiDAR para PromptDA: relleno de huecos y normalización min/max.
//!
//! Medido con el script de conversión (ml/promptda): con un 1 % de píxeles inválidos el
//! original de PromptDA (min/max sobre todos los píxeles) da 95 mm de error medio; con min/max
//! sobre píxeles válidos 37 mm; con relleno por vecino válido más cercano 0,1 mm.

use std::collections::VecDeque;

/// Sustituye cada píxel inválido (<= 0, NaN o confianza < `min_conf`) por el valor del píxel
/// válido más cercano (BFS multi-fuente, vecindad 4). Devuelve (min, max) de los válidos.
pub fn fill_and_range(depth: &mut [f32], w: usize, h: usize, conf: Option<&[u8]>, min_conf: u8) -> Option<(f32, f32)> {
    let n = w * h;
    assert!(depth.len() >= n);
    let mut valid = vec![false; n];
    let mut queue = VecDeque::with_capacity(n);
    let (mut lo, mut hi) = (f32::MAX, f32::MIN);
    for i in 0..n {
        let d = depth[i];
        let ok = d.is_finite() && d > 0.0 && conf.is_none_or(|c| c[i] >= min_conf);
        if ok {
            valid[i] = true;
            queue.push_back(i);
            lo = lo.min(d);
            hi = hi.max(d);
        }
    }
    if queue.is_empty() {
        return None;
    }
    while let Some(i) = queue.pop_front() {
        let (x, y) = (i % w, i / w);
        let d = depth[i];
        let mut visit = |j: usize| {
            if !valid[j] {
                valid[j] = true;
                depth[j] = d;
                queue.push_back(j);
            }
        };
        if x > 0 { visit(i - 1); }
        if x + 1 < w { visit(i + 1); }
        if y > 0 { visit(i - w); }
        if y + 1 < h { visit(i + w); }
    }
    Some((lo, hi))
}

/// Normaliza a [0,1] con el rango dado (entrada del modelo).
pub fn normalize(depth: &[f32], lo: f32, hi: f32, out: &mut [f32]) {
    let inv = 1.0 / (hi - lo).max(1e-6);
    for (o, d) in out.iter_mut().zip(depth) {
        *o = (d - lo) * inv;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn fills_holes_with_nearest_valid() {
        let (w, h) = (4, 3);
        let mut d = vec![1.0, 0.0, 0.0, 2.0, 0.0, f32::NAN, 0.0, 0.0, 3.0, 0.0, 0.0, 0.0];
        let (lo, hi) = fill_and_range(&mut d, w, h, None, 0).unwrap();
        assert_eq!((lo, hi), (1.0, 3.0));
        assert!(d.iter().all(|v| *v >= 1.0 && *v <= 3.0));
        assert_eq!(d[1], 1.0); // vecino de 1.0
        assert_eq!(d[7], 2.0); // vecino de 2.0
        assert_eq!(d[9], 3.0); // vecino de 3.0
        let mut n = vec![0.0; d.len()];
        normalize(&d, lo, hi, &mut n);
        assert!(n.iter().all(|v| (0.0..=1.0).contains(v)));
        assert!(fill_and_range(&mut vec![0.0; 4], 2, 2, None, 0).is_none());
    }
}
