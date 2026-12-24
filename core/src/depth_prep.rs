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

/// Pone a 0 la profundidad de la red (`net`, nw×nh) donde el LiDAR no la respalda. Devuelve cuántos píxeles quita.
///
/// PromptDA siempre contesta algo: en el cielo o más allá del alcance del LiDAR se inventa paredes. Un píxel vale si
/// el LiDAR es fiable ahí y su profundidad cabe entre la menor y la mayor a menos de `radius` píxeles LiDAR, con un
/// 3 % + 1 cm de margen. En un borde caben las dos superficies, así que la red sigue eligiendo dónde cortar.
#[allow(clippy::too_many_arguments)]
pub fn reject_unsupported(net: &mut [f32], nw: usize, nh: usize, lidar: &[f32], conf: Option<&[u8]>, min_conf: u8, w: usize, h: usize, radius: usize) -> usize {
    use rayon::prelude::*;
    const NONE: (f32, f32) = (f32::MAX, f32::MIN);
    let join = |a: (f32, f32), b: (f32, f32)| (a.0.min(b.0), a.1.max(b.1));
    let own: Vec<_> = (0..w * h)
        .map(|i| if lidar[i].is_finite() && lidar[i] > 0.0 && conf.is_none_or(|c| c[i] >= min_conf) { (lidar[i], lidar[i]) } else { NONE })
        .collect();
    // Mínimo y máximo de la ventana, primero por filas y luego por columnas.
    let rows: Vec<_> = (0..w * h)
        .map(|i| {
            let (x, y) = (i % w, i / w);
            (x.saturating_sub(radius)..(x + radius + 1).min(w)).fold(NONE, |a, k| join(a, own[y * w + k]))
        })
        .collect();
    let range: Vec<_> = (0..w * h)
        .map(|i| {
            let (x, y) = (i % w, i / w);
            (y.saturating_sub(radius)..(y + radius + 1).min(h)).fold(NONE, |a, k| join(a, rows[k * w + x]))
        })
        .collect();
    net.par_chunks_mut(nw)
        .take(nh)
        .enumerate()
        .map(|(y, row)| {
            let mut n = 0;
            for (x, d) in row.iter_mut().enumerate() {
                let i = (y * h / nh) * w + x * w / nw;
                let (lo, hi) = range[i];
                if own[i] == NONE || !(*d >= lo * 0.97 - 0.01 && *d <= hi * 1.03 + 0.01) {
                    *d = 0.0;
                    n += 1;
                }
            }
            n
        })
        .sum()
}

/// Escala la profundidad de la red para que coincida en mediana con el LiDAR más `lidar_offset` (m), y devuelve la escala.
///
/// El error constante de PromptDA crece con la distancia (≈ 0,9 % en pruebas/escaneo_virtual), así que restar unos
/// milímetros fijos no basta. Solo tiene sentido si se ha comprobado antes que el LiDAR mide bien.
#[allow(clippy::too_many_arguments)]
pub fn align_to_lidar(net: &mut [f32], nw: usize, nh: usize, lidar: &[f32], conf: Option<&[u8]>, w: usize, h: usize, lidar_offset: f32) -> f32 {
    let mut ratios: Vec<f32> = (0..w * h)
        .filter(|&i| conf.is_none_or(|c| c[i] == 2) && lidar[i].is_finite() && lidar[i] > 0.0)
        .filter_map(|i| {
            let (x, y) = ((2 * (i % w) + 1) * nw / (2 * w), (2 * (i / w) + 1) * nh / (2 * h));
            let d = net[y * nw + x];
            (d > 0.0).then(|| (lidar[i] + lidar_offset) / d)
        })
        .collect();
    if ratios.len() < w * h / 100 {
        return 1.0;
    }
    let mid = ratios.len() / 2;
    // Más de un 5 % no es el error que se corrige aquí, sino otra cosa.
    let scale = ratios.select_nth_unstable_by(mid, f32::total_cmp).1.clamp(0.95, 1.05);
    net.iter_mut().for_each(|d| *d *= scale);
    scale
}

/// Entrada de EscDepth: 5 canales (LiDAR y TSDF en log relativo a la mediana, confianza y máscaras), como
/// `make_prompt` de ml/escdepth/model.py. `tsdf` vacío = sin escaneo previo. Devuelve el log de la mediana.
pub fn escdepth_prompt(lidar: &[f32], conf: &[u8], tsdf: &[f32], w: usize, h: usize, out: &mut [f32]) -> Option<f32> {
    let n = w * h;
    let good = |d: f32| d.is_finite() && d > 0.0;
    let prior = |i: usize| tsdf.get(i).copied().filter(|d| good(*d)).unwrap_or(0.0);
    let mut any: Vec<f32> = (0..n).map(|i| if good(lidar[i]) { lidar[i] } else { prior(i) }).collect();
    let mut known: Vec<f32> = any.iter().copied().filter(|d| *d > 0.0).collect();
    if known.is_empty() || out.len() < 5 * n {
        return None;
    }
    let mid = (known.len() - 1) / 2;
    let log_med = known.select_nth_unstable_by(mid, f32::total_cmp).1.ln();
    fill_and_range(&mut any, w, h, None, 0)?;
    let rel = |d: f32| if d > 0.0 { d.max(1e-3).ln() - log_med } else { 0.0 };
    for i in 0..n {
        out[i] = rel(any[i]);
        out[n + i] = conf.get(i).map_or(1.0, |c| *c as f32 / 2.0);
        out[2 * n + i] = f32::from(good(lidar[i]));
        out[3 * n + i] = rel(prior(i));
        out[4 * n + i] = f32::from(prior(i) > 0.0);
    }
    Some(log_med)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn network_depth_is_scaled_to_lidar() {
        let truth = |x: f32| 1.0 + x;
        let lidar: Vec<f32> = (0..40 * 30).map(|i| if i % 7 == 0 { 3.0 } else { truth(((i % 40) as f32 + 0.5) / 40.0) - 0.02 }).collect();
        let mut net: Vec<f32> = (0..160 * 120).map(|i| truth(((i % 160) as f32 + 0.5) / 160.0) * 1.01).collect();
        let s = align_to_lidar(&mut net, 160, 120, &lidar, None, 40, 30, 0.02);
        assert!((s - 1.0 / 1.01).abs() < 0.003, "{s}");
        // Casi sin LiDAR no se toca.
        assert_eq!(align_to_lidar(&mut net, 160, 120, &[0.0; 1200], None, 40, 30, 0.0), 1.0);
    }


    #[test]
    fn unsupported_network_depth_is_rejected() {
        // LiDAR 8×4: objeto a 1 m a la izquierda, fondo a 2 m, y las dos últimas columnas sin medida fiable.
        let (w, h) = (8, 4);
        let lidar: Vec<f32> = (0..w * h).map(|i| if i % w < 3 { 1.0 } else { 2.0 }).collect();
        let conf: Vec<u8> = (0..w * h).map(|i| if i % w < 6 { 2 } else { 0 }).collect();
        // Red al doble: acierta, mueve el borde un poco, y en una esquina se inventa una pared a 1,5 m.
        let mut net: Vec<f32> = (0..16 * 8).map(|i| if i % 16 < 7 { 1.01 } else { 2.0 }).collect();
        net[0] = 1.5;
        let n = reject_unsupported(&mut net, 16, 8, &lidar, Some(&conf), 1, w, h, 1);
        assert_eq!(net[0], 0.0);
        assert!(net[1..12].iter().all(|d| *d > 0.0), "{:?}", &net[..16]);
        assert!(net[12..16].iter().all(|d| *d == 0.0));
        assert_eq!(n, 1 + 4 * 8);
    }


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

    #[test]
    fn escdepth_prompt_layout() {
        let lidar = [2.0, 0.0, 4.0, 1.0];
        let mut out = vec![0.0; 20];
        let m = escdepth_prompt(&lidar, &[2, 0, 1, 2], &[0.0, 3.0, 0.0, 0.0], 4, 1, &mut out).unwrap();
        assert!((m - 2f32.ln()).abs() < 1e-6); // mediana inferior, como torch.median
        assert!((out[1] - 1.5f32.ln()).abs() < 1e-6 && (out[2] - 2f32.ln()).abs() < 1e-6);
        assert_eq!(out[4..8], [1.0, 0.0, 0.5, 1.0]);
        assert_eq!(out[8..12], [1.0, 0.0, 1.0, 1.0]);
        assert_eq!(out[16..20], [0.0, 1.0, 0.0, 0.0]);
        assert!(escdepth_prompt(&[0.0; 4], &[], &[], 4, 1, &mut out).is_none());
    }
}
