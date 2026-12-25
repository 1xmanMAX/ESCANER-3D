//! Corrige la deriva de la pose de cada foto contra la malla: todas las fotos que ven un punto deben dar el
//! mismo brillo. Idea de Zhou y Koltun 2014 («Color Map Optimization»), reescrita: muestras densas en vez de
//! vértices, de gruesa a fina, cada foto contra la media de las demás, y ancla suave a la pose de ARKit.

use crate::camera::Intrinsics;
use glam::{Mat3, Quat, Vec3};
use rayon::prelude::*;

/// Imagen de un canal, 8 bits.
#[derive(Clone)]
pub struct Gris {
    pub w: usize,
    pub h: usize,
    pub d: Vec<u8>,
}

impl Gris {
    /// Mitad de tamaño promediando 2×2.
    pub fn mitad(&self) -> Gris {
        let (w, h) = (self.w / 2, self.h / 2);
        let mut d = Vec::with_capacity(w * h);
        for y in 0..h {
            let (a, b) = (&self.d[2 * y * self.w..], &self.d[(2 * y + 1) * self.w..]);
            for x in 0..w {
                d.push(((a[2 * x] as u32 + a[2 * x + 1] as u32 + b[2 * x] as u32 + b[2 * x + 1] as u32 + 2) / 4) as u8);
            }
        }
        Gris { w, h, d }
    }

    /// Bilineal; (u, v) en píxeles con el centro del primero en 0,5.
    #[inline]
    pub fn lee(&self, u: f32, v: f32) -> f32 {
        let x = (u - 0.5).clamp(0.0, self.w as f32 - 1.001);
        let y = (v - 0.5).clamp(0.0, self.h as f32 - 1.001);
        let (i, j) = (x as usize, y as usize);
        let (fx, fy) = (x - i as f32, y - j as f32);
        let k = j * self.w + i;
        let g = |k: usize| self.d[k] as f32;
        (g(k) * (1.0 - fx) + g(k + 1) * fx) * (1.0 - fy) + (g(k + self.w) * (1.0 - fx) + g(k + self.w + 1) * fx) * fy
    }
}

/// Pose mundo → cámara (OpenCV).
#[derive(Clone, Copy, Debug)]
pub struct Pose {
    pub r: Mat3,
    pub t: Vec3,
}

impl Pose {
    #[inline]
    pub fn a_camara(&self, p: Vec3) -> Vec3 {
        self.r * p + self.t
    }
    pub fn centro(&self) -> Vec3 {
        self.r.transpose() * -self.t
    }
}

/// Lo que ve una foto: índices de las muestras visibles y su peso.
pub struct Vistas {
    pub muestras: Vec<u32>,
    pub pesos: Vec<f32>,
}

pub struct Foto<'a> {
    /// Del nivel más fino al más grueso, cada uno la mitad del anterior.
    pub piramide: &'a [Gris],
    /// Intrínsecos del nivel 0 de la pirámide.
    pub k: Intrinsics,
    pub vistas: &'a Vistas,
}

const SIGMA_T: f64 = 0.006;
const SIGMA_R: f64 = 0.006;
const SIGMA_I: f64 = 8.0;

/// Devuelve las poses corregidas. Una foto que no mejora se queda como estaba.
pub fn alinea(puntos: &[Vec3], fotos: &[Foto], inicio: &[Pose], sigue: &(dyn Fn(f32) -> bool + Sync)) -> Vec<Pose> {
    let mut poses = inicio.to_vec();
    let niveles = fotos.iter().map(|f| f.piramide.len()).min().unwrap_or(0);
    if niveles == 0 || fotos.len() < 2 {
        return poses;
    }
    let mut ab = vec![(1.0f32, 0.0f32); fotos.len()];
    let total: usize = (0..niveles).map(|l| if l == 0 { 6 } else { 12 }).sum();
    let mut hechas = 0;
    for nivel in (0..niveles).rev() {
        for _ in 0..if nivel == 0 { 6 } else { 12 } {
            let valores = lee_todas(puntos, fotos, &poses, nivel);
            let (s, w) = suma(puntos.len(), fotos, &valores, &ab);
            let pasos: Vec<(Pose, (f32, f32))> = (0..fotos.len())
                .into_par_iter()
                .map(|i| paso(puntos, &fotos[i], poses[i], inicio[i], ab[i], &valores[i], &s, &w, nivel))
                .collect();
            for (i, (p, c)) in pasos.into_iter().enumerate() {
                (poses[i], ab[i]) = (p, c);
            }
            hechas += 1;
            if !sigue(hechas as f32 / total as f32) {
                return inicio.to_vec();
            }
        }
    }
    // Comprobación: el parecido con las demás fotos tiene que subir, y la corrección ser creíble.
    let valores = lee_todas(puntos, fotos, &poses, 0);
    let antes = lee_todas(puntos, fotos, inicio, 0);
    let (s, w) = suma(puntos.len(), fotos, &valores, &ab);
    (0..fotos.len())
        .map(|i| {
            let ncc = |v: &[f32]| parecido(fotos[i].vistas, &valores[i], v, ab[i], &s, &w);
            let (d, a) = diferencia(&poses[i], &inicio[i]);
            if ncc(&valores[i]) >= ncc(&antes[i]) && d < 0.03 && a < 0.03 { poses[i] } else { inicio[i] }
        })
        .collect()
}

/// Distancia entre centros (m) y ángulo (rad).
pub fn diferencia(a: &Pose, b: &Pose) -> (f32, f32) {
    let q = Quat::from_mat3(&(a.r * b.r.transpose()));
    ((a.centro() - b.centro()).length(), 2.0 * q.xyz().length().min(1.0).asin())
}

fn escala(k: Intrinsics, nivel: usize) -> Intrinsics {
    let e = 1.0 / (1u32 << nivel) as f32;
    k.scaled(e, e)
}

/// Brillo de cada muestra visible (NaN si cae fuera de la foto).
fn lee_todas(puntos: &[Vec3], fotos: &[Foto], poses: &[Pose], nivel: usize) -> Vec<Vec<f32>> {
    fotos
        .par_iter()
        .zip(poses)
        .map(|(f, pose)| {
            let (g, k) = (&f.piramide[nivel], escala(f.k, nivel));
            f.vistas
                .muestras
                .iter()
                .map(|&m| match k.project(pose.a_camara(puntos[m as usize])) {
                    Some((u, v)) if u > 1.5 && v > 1.5 && u < g.w as f32 - 1.5 && v < g.h as f32 - 1.5 => g.lee(u, v),
                    _ => f32::NAN,
                })
                .collect()
        })
        .collect()
}

fn suma(n: usize, fotos: &[Foto], valores: &[Vec<f32>], ab: &[(f32, f32)]) -> (Vec<f32>, Vec<f32>) {
    let (mut s, mut w) = (vec![0.0; n], vec![0.0; n]);
    for ((f, v), (a, b)) in fotos.iter().zip(valores).zip(ab) {
        for ((&m, &p), &x) in f.vistas.muestras.iter().zip(&f.vistas.pesos).zip(v) {
            if x.is_finite() {
                s[m as usize] += p * (a * x + b);
                w[m as usize] += p;
            }
        }
    }
    (s, w)
}

/// Correlación entre una foto y la media de las otras.
fn parecido(vistas: &Vistas, propios: &[f32], v: &[f32], (a, b): (f32, f32), s: &[f32], w: &[f32]) -> f64 {
    let (mut n, mut sx, mut sy, mut sxx, mut syy, mut sxy) = (0f64, 0f64, 0f64, 0f64, 0f64, 0f64);
    for (j, &m) in vistas.muestras.iter().enumerate() {
        let (p, m) = (vistas.pesos[j], m as usize);
        let resto = if propios[j].is_finite() { w[m] - p } else { w[m] };
        if !v[j].is_finite() || resto < 1e-3 {
            continue;
        }
        let r = (s[m] - if propios[j].is_finite() { p * (a * propios[j] + b) } else { 0.0 }) / resto;
        let (x, y) = (v[j] as f64, r as f64);
        (n, sx, sy, sxx, syy, sxy) = (n + 1.0, sx + x, sy + y, sxx + x * x, syy + y * y, sxy + x * y);
    }
    if n < 50.0 {
        return 0.0;
    }
    (sxy - sx * sy / n) / ((sxx - sx * sx / n) * (syy - sy * sy / n)).max(1e-9).sqrt()
}

/// Un paso de Gauss-Newton: giro, traslación, ganancia y desplazamiento de una foto.
#[allow(clippy::too_many_arguments)]
fn paso(puntos: &[Vec3], f: &Foto, pose: Pose, inicio: Pose, (a, b): (f32, f32), v: &[f32], s: &[f32], w: &[f32], nivel: usize) -> (Pose, (f32, f32)) {
    let (g, k) = (&f.piramide[nivel], escala(f.k, nivel));
    let (mut h, mut q) = ([[0f64; 8]; 8], [0f64; 8]);
    let mut peso_total = 0f64;
    for (j, &m) in f.vistas.muestras.iter().enumerate() {
        let (p, m) = (f.vistas.pesos[j], m as usize);
        let resto = w[m] - p;
        if !v[j].is_finite() || resto < 1e-3 {
            continue;
        }
        let refe = (s[m] - p * (a * v[j] + b)) / resto;
        let r = a * v[j] + b - refe;
        let c = pose.a_camara(puntos[m]);
        let Some((x, y)) = k.project(c) else { continue };
        let gx = 0.5 * (g.lee(x + 1.0, y) - g.lee(x - 1.0, y)) * a;
        let gy = 0.5 * (g.lee(x, y + 1.0) - g.lee(x, y - 1.0)) * a;
        // Derivada respecto al punto en cámara, y de ahí a giro (c × d) y traslación (d).
        let d = Vec3::new(gx * k.fx, gy * k.fy, -(gx * k.fx * c.x + gy * k.fy * c.y) / c.z) / c.z;
        let o = c.cross(d);
        let jac = [o.x, o.y, o.z, d.x, d.y, d.z, v[j], 1.0].map(|z| z as f64);
        let peso = (p * resto.min(1.0) * (12.0 / r.abs().max(12.0))) as f64;
        peso_total += peso;
        for i in 0..8 {
            q[i] -= peso * jac[i] * r as f64;
            for l in i..8 {
                h[i][l] += peso * jac[i] * jac[l];
            }
        }
    }
    if peso_total < 20.0 {
        return (pose, (a, b));
    }
    // Los píxeles vecinos no son independientes: la foto entera cuenta como 2000 medidas.
    let e = 2000.0 / peso_total.max(2000.0) / (SIGMA_I * SIGMA_I);
    for i in 0..8 {
        q[i] *= e;
        for l in i..8 {
            h[i][l] *= e;
            h[l][i] = h[i][l];
        }
    }
    let dq = Quat::from_mat3(&(pose.r * inicio.r.transpose()));
    let giro = dq.xyz() * 2.0 * dq.w.signum();
    let tras = pose.r * (inicio.centro() - pose.centro());
    for i in 0..3 {
        h[i][i] += 1.0 / (SIGMA_R * SIGMA_R);
        q[i] -= giro[i] as f64 / (SIGMA_R * SIGMA_R);
        h[i + 3][i + 3] += 1.0 / (SIGMA_T * SIGMA_T);
        q[i + 3] -= tras[i] as f64 / (SIGMA_T * SIGMA_T);
    }
    h[6][6] += 1.0 / 0.01;
    q[6] -= (a as f64 - 1.0) / 0.01;
    h[7][7] += 1.0 / 25.0;
    q[7] -= b as f64 / 25.0;
    let Some(x) = resuelve(h, q) else { return (pose, (a, b)) };
    let dr = Mat3::from_quat(Quat::from_scaled_axis(Vec3::new(x[0] as f32, x[1] as f32, x[2] as f32)));
    let t = Vec3::new(x[3] as f32, x[4] as f32, x[5] as f32);
    (Pose { r: dr * pose.r, t: dr * pose.t + t }, (a + x[6] as f32, b + x[7] as f32))
}

/// Gauss con pivote parcial.
pub(crate) fn resuelve<const N: usize>(mut a: [[f64; N]; N], mut b: [f64; N]) -> Option<[f64; N]> {
    for i in 0..N {
        let p = (i..N).max_by(|&x, &y| a[x][i].abs().total_cmp(&a[y][i].abs()))?;
        a.swap(i, p);
        b.swap(i, p);
        if a[i][i].abs() < 1e-12 {
            return None;
        }
        for j in i + 1..N {
            let m = a[j][i] / a[i][i];
            for l in i..N {
                a[j][l] -= m * a[i][l];
            }
            b[j] -= m * b[i];
        }
    }
    for i in (0..N).rev() {
        for l in i + 1..N {
            b[i] -= a[i][l] * b[l];
        }
        b[i] /= a[i][i];
    }
    Some(b)
}
