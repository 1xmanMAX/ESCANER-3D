//! Zonas sin dibujo (la trasera de un monitor, una mesa blanca): ahí las fotos no coinciden en nada, pero sus bordes sí se miden.
//! Se separan las manchas de color uniforme, se ajustan planos a lo medido en cada una y cada píxel toma el plano medido más cercano. Es una
//! propuesta: solo se acepta si las fotos vecinas llegan por su cuenta al mismo sitio.
//! La idea de un plano previo en lo liso es de ACMP (Xu y Tao 2020) y TAPA-MVS (Romanoni y Matteucci 2019); aquí, por manchas y sin triangular.

use glam::{Vec2, Vec3};

use super::rayo;
use crate::camera::Intrinsics;

/// Plano: n·x = d, en la cámara.
#[derive(Clone, Copy)]
struct P {
    n: Vec3,
    d: f32,
}

/// Profundidad y normal propuestas para cada píxel liso (z = 0: nada que proponer). `z`: lo ya contrastado; 0 donde no se sabe.
pub fn propone(w: usize, h: usize, gris: &[u8], ruido: f32, k: &Intrinsics, z: &[f32]) -> Vec<(f32, Vec3)> {
    let g = |x: usize, y: usize| gris[y * w + x] as f32;
    // Liso: con el gris promediado de 3×3, casi sin cambio.
    let mut s = vec![0f32; w * h];
    for y in 1..h - 1 {
        for x in 1..w - 1 {
            s[y * w + x] = (g(x - 1, y - 1) + g(x, y - 1) + g(x + 1, y - 1) + g(x - 1, y) + g(x, y) + g(x + 1, y) + g(x - 1, y + 1) + g(x, y + 1) + g(x + 1, y + 1)) / 9.0;
        }
    }
    let tope = 1.5 + 2.0 * ruido;
    let liso: Vec<bool> = (0..w * h).map(|i| {
        let (x, y) = (i % w, i / w);
        x >= 3 && y >= 3 && x + 3 < w && y + 3 < h && (s[i + 2] - s[i - 2]).abs() < tope && (s[i + 2 * w] - s[i - 2 * w]).abs() < tope
    }).collect();
    let mut de = vec![u32::MAX; w * h];
    let mut out = vec![(0f32, Vec3::NEG_Z); w * h];
    let punto = |i: usize| rayo(k, Vec2::new((i % w) as f32 + 0.5, (i / w) as f32 + 0.5));
    let mut azar = 0x9E37_79B9u32;
    let mut mancha: Vec<usize> = vec![];
    for i0 in 0..w * h {
        if !liso[i0] || de[i0] != u32::MAX {
            continue;
        }
        mancha.clear();
        mancha.push(i0);
        de[i0] = i0 as u32;
        let mut a = 0;
        while a < mancha.len() {
            let i = mancha[a];
            a += 1;
            for o in [i - 1, i + 1, i - w, i + w] {
                if liso[o] && de[o] == u32::MAX && (s[o] - s[i]).abs() < 1.0 {
                    de[o] = i0 as u32;
                    mancha.push(o);
                }
            }
        }
        if mancha.len() < 300 {
            continue;
        }
        let mut pts: Vec<(usize, Vec3)> = mancha.iter().filter(|i| z[**i] > 0.0).map(|i| (*i, punto(*i) * z[*i])).collect();
        // Lo medido justo al borde: un anillo de unos píxeles alrededor.
        for i in &mancha {
            for o in [i - 3, i + 3, i - 3 * w, i + 3 * w] {
                if de[o] != i0 as u32 && z[o] > 0.0 { pts.push((o, punto(o) * z[o])) }
            }
        }
        if pts.len() < 40 {
            continue;
        }
        // Hasta cuatro planos, del que más explica al que menos.
        let mut quedan: Vec<usize> = (0..pts.len()).collect();
        let mut fuente = vec![];
        for _ in 0..4 {
            if quedan.len() < 40 || quedan.len() * 12 < pts.len() {
                break;
            }
            let mut mejor = (0, P { n: Vec3::Z, d: 0.0 });
            let paso = (quedan.len() / 600).max(1);
            for _ in 0..200 {
                let mut uno = || { azar ^= azar << 13; azar ^= azar >> 17; azar ^= azar << 5; pts[quedan[azar as usize % quedan.len()]].1 };
                let (a, b, c) = (uno(), uno(), uno());
                let n = (b - a).cross(c - a).normalize_or_zero();
                if n == Vec3::ZERO || n.dot(a.normalize()).abs() < 0.12 { continue }
                let p = P { n, d: n.dot(a) };
                let hay = quedan.iter().step_by(paso).filter(|i| cerca(&p, pts[**i].1)).count();
                if hay > mejor.0 { mejor = (hay, p) }
            }
            let mut p = mejor.1;
            for _ in 0..3 {
                let d: Vec<Vec3> = quedan.iter().map(|i| pts[*i].1).filter(|x| cerca(&p, *x)).collect();
                if d.len() < 30 { break }
                p = ajusta(&d, p);
            }
            let (si, no): (Vec<usize>, Vec<usize>) = quedan.iter().partition(|i| cerca(&p, pts[**i].1));
            if si.len() < 30 {
                break;
            }
            let p = if p.n.z > 0.0 { P { n: -p.n, d: -p.d } } else { p };
            fuente.extend(si.iter().map(|i| (pts[*i].0, p)));
            quedan = no;
        }
        // Lo que ningún plano explica es curvo o está mal medido: ahí no se propone nada.
        if fuente.len() * 10 < pts.len() * 6 {
            continue;
        }
        let planos: Vec<P> = fuente.iter().map(|f| f.1).collect();
        let mut cual: rustc_hash::FxHashMap<usize, u32> = Default::default();
        let mut cola: Vec<usize> = vec![];
        for (j, f) in fuente.iter().enumerate() {
            if cual.insert(f.0, j as u32).is_none() { cola.push(f.0) }
        }
        // De los medidos hacia dentro, por la mancha.
        let mut a = 0;
        while a < cola.len() {
            let i = cola[a];
            a += 1;
            let c = cual[&i];
            let salto: &[usize] = if de[i] == i0 as u32 { &[1] } else { &[1, 2, 3] };
            for k in salto {
                for o in [i.wrapping_sub(*k), i + k, i.wrapping_sub(k * w), i + k * w] {
                    if o < w * h && de[o] == i0 as u32 && !cual.contains_key(&o) {
                        cual.insert(o, c);
                        cola.push(o);
                    }
                }
            }
        }
        for i in &mancha {
            let Some(c) = cual.get(i) else { continue };
            let p = planos[*c as usize];
            let r = punto(*i);
            let v = p.d / p.n.dot(r);
            if v > 0.05 && v.is_finite() && p.n.dot(r.normalize()) < -0.08 { out[*i] = (v, p.n) }
        }
    }
    out
}

fn cerca(p: &P, x: Vec3) -> bool {
    (p.n.dot(x) - p.d).abs() < 0.004 * x.z
}

fn ajusta(x: &[Vec3], antes: P) -> P {
    let c = x.iter().sum::<Vec3>() / x.len() as f32;
    let (a, b) = antes.n.any_orthonormal_pair();
    let (mut aa, mut ab, mut bb, mut ah, mut bh) = (0f64, 0f64, 0f64, 0f64, 0f64);
    for q in x {
        let d = *q - c;
        let (u, v, t) = (d.dot(a) as f64, d.dot(b) as f64, d.dot(antes.n) as f64);
        (aa, ab, bb, ah, bh) = (aa + u * u, ab + u * v, bb + v * v, ah + u * t, bh + v * t);
    }
    let det = aa * bb - ab * ab;
    if det <= 1e-6 * (aa + bb).powi(2) {
        return antes; // casi en línea recta: no fija un plano
    }
    let (s, t) = (((ah * bb - bh * ab) / det) as f32, ((bh * aa - ah * ab) / det) as f32);
    let n = (antes.n - a * s - b * t).normalize();
    P { n, d: n.dot(c) }
}
