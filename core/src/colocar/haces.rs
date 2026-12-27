//! Ajuste de haces: poses, focal (y distorsión) comunes y puntos a la vez, con error robusto. Los puntos se quitan antes con el complemento de Schur.
//! Las rondas de triangular, ajustar y filtrar siguen a Keystone (Aung y otros, 2026) en la versión de VGGT-μ (Dillén, Nordström y otros, 2026; MIT). Código propio.

use super::vistas::Pose;
use glam::{DMat3, DQuat, DVec2, DVec3};
use rayon::prelude::*;

/// Una lente para todas las fotos, en píxeles.
#[derive(Clone, Copy, Debug)]
pub struct Lente { pub f: f64, pub k: f64, pub cx: f64, pub cy: f64 }

impl Lente {
    pub fn ve(&self, p: DVec3) -> Option<DVec2> {
        if p.z <= 1e-9 { return None; }
        let n = p.truncate() / p.z; Some(n * (self.f * (1.0 + self.k * n.length_squared())) + DVec2::new(self.cx, self.cy))
    }
    /// De píxeles a coordenadas normalizadas.
    pub fn normal(&self, u: DVec2) -> DVec2 {
        let d = (u - DVec2::new(self.cx, self.cy)) / self.f; let mut n = d;
        if self.k != 0.0 { for _ in 0..8 { n = d / (1.0 + self.k * n.length_squared()); } }
        n
    }
}

/// Un punto del espacio y dónde lo ve cada foto (foto, número de punto en ella, píxel).
#[derive(Clone, Default, Debug)]
pub struct Pista { pub x: Option<DVec3>, pub obs: Vec<(u32, u32, DVec2)> }

pub struct Opciones { pub focal: bool, pub distorsion: bool, pub vueltas: usize, /// Píxeles a partir de los que el error pesa menos.
    pub robusto: f64, pub focal0: f64, /// Poses aproximadas de una red: tiran un poco de las suyas, y mandan donde faltan puntos.
    pub ancla: Option<Ancla> }

#[derive(Clone)]
pub struct Ancla { pub poses: Vec<Pose>, /// Error esperable del giro (radianes) y del centro.
    pub giro: f64, pub centro: f64 }

impl Ancla {
    /// Lo que se aparta una pose, en errores esperables.
    fn aparta(&self, i: usize, c: &Pose) -> (DVec3, DVec3) { let q = DQuat::from_mat3(&(c.r * self.poses[i].r.transpose())); (q.to_scaled_axis() / self.giro, (c.centro() - self.poses[i].centro()) / self.centro) }
    fn coste(&self, poses: &[Option<Pose>]) -> f64 { poses.iter().enumerate().filter_map(|(i, c)| c.map(|c| { let (a, b) = self.aparta(i, &c); a.length_squared() + b.length_squared() })).sum() }
}

fn cruz(v: DVec3) -> DMat3 { DMat3::from_cols(DVec3::new(0.0, v.z, -v.y), DVec3::new(-v.z, 0.0, v.x), DVec3::new(v.y, -v.x, 0.0)) }

const LEJOS: f64 = 1e4;
fn coste(l: &Lente, poses: &[Option<Pose>], ps: &[Pista], s: f64) -> f64 {
    ps.par_iter().map(|p| { let Some(x) = p.x else { return 0.0 }; p.obs.iter().map(|o| { let q = poses[o.0 as usize].and_then(|c| l.ve(c.lleva(x))).map_or(LEJOS, |u| (u - o.2).length_squared() / (s * s)); 2.0 * ((1.0 + q.min(LEJOS)).sqrt() - 1.0) }).sum::<f64>() }).sum()
}

const PRIOR: f64 = 25.0; // la focal de la foto suele fallar un 2–3 %; con pocas fotos o una mesa plana, sola se escapa
fn previo(l: &Lente, o: &Opciones) -> f64 { PRIOR * (((l.f / o.focal0 - 1.0) / 0.02).powi(2) * o.focal as u8 as f64 + (l.k / 0.05).powi(2) * o.distorsion as u8 as f64) }

/// Mueve las fotos con pose (menos la primera, que fija el marco) y los puntos con sitio. Todas las observaciones deben ser de fotos con pose.
pub fn ajusta(l: &mut Lente, poses: &mut [Option<Pose>], ps: &mut [Pista], o: &Opciones) -> f64 {
    let cual: Vec<usize> = (0..poses.len()).filter(|&i| poses[i].is_some()).collect(); let mut sitio = vec![usize::MAX; poses.len()]; for (k, &i) in cual.iter().enumerate() { sitio[i] = k; }
    if cual.len() < 2 { return f64::INFINITY; } let (nc, q) = (cual.len(), 2); let n = 6 * nc + q; let s2 = o.robusto * o.robusto; let mut lam = 1e-4; let ancla = |p: &[Option<Pose>]| o.ancla.as_ref().map_or(0.0, |a| a.coste(p)); let mut c0 = coste(l, poses, ps, o.robusto) + previo(l, o) + ancla(poses);
    for _ in 0..o.vueltas {
        // Por punto: inversa de su bloque, su gradiente y su unión con cada cámara.
        struct Trozo { h: Vec<f64>, b: Vec<f64> }
        let nuevo = || Trozo { h: vec![0.0; n * n], b: vec![0.0; n] };
        let hecho = ps.par_chunks(256).fold(nuevo, |mut z, ps| {
            let mut fila: Vec<(usize, [[f64; 3]; 6])> = Vec::new();
            for p in ps {
                let Some(x) = p.x else { continue }; let mut v = DMat3::ZERO; let mut gx = DVec3::ZERO; let mut wl = [[0f64; 3]; 2]; fila.clear();
                for ob in &p.obs {
                    let c = poses[ob.0 as usize].unwrap(); let rx = c.r * x; let y = rx + c.t; if y.z <= 1e-9 { continue; }
                    let nn = y.truncate() / y.z; let r2 = nn.length_squared(); let g = 1.0 + l.k * r2; let e = nn * (l.f * g) + DVec2::new(l.cx, l.cy) - ob.2; let w = 1.0 / (1.0 + e.length_squared() / s2).sqrt() / s2;
                    // d(píxel)/d(punto en la cámara), por filas
                    let (a, b, d) = (l.f * (g + 2.0 * l.k * nn.x * nn.x), l.f * 2.0 * l.k * nn.x * nn.y, l.f * (g + 2.0 * l.k * nn.y * nn.y));
                    let jp = [DVec3::new(a, b, -(a * nn.x + b * nn.y)) / y.z, DVec3::new(b, d, -(b * nn.x + d * nn.y)) / y.z]; let rt = c.r.transpose(); let jx = [rt * jp[0], rt * jp[1]]; let cr = cruz(rx);
                    let jw = [cr * jp[0], cr * jp[1]]; // (−[Rx]ₓ)ᵀ·j = [Rx]ₓ·j
                    let jc: [[f64; 6]; 2] = std::array::from_fn(|i| [jw[i].x, jw[i].y, jw[i].z, jp[i].x, jp[i].y, jp[i].z]); let jl = [[nn.x * g, l.f * r2 * nn.x], [nn.y * g, l.f * r2 * nn.y]]; let er = [e.x, e.y];
                    let k = 6 * sitio[ob.0 as usize]; let mut wc = [[0f64; 3]; 6];
                    for i in 0..2 {
                        let jxa = jx[i].to_array(); v += DMat3::from_cols(jx[i] * jx[i].x, jx[i] * jx[i].y, jx[i] * jx[i].z) * w; gx += jx[i] * (w * er[i]);
                        for a in 0..6 { let u = w * jc[i][a]; z.b[k + a] -= u * er[i]; for b in 0..6 { z.h[(k + a) * n + k + b] += u * jc[i][b]; } for b in 0..2 { z.h[(k + a) * n + 6 * nc + b] += u * jl[i][b]; z.h[(6 * nc + b) * n + k + a] += u * jl[i][b]; } for b in 0..3 { wc[a][b] += u * jxa[b]; } }
                        for a in 0..2 { let u = w * jl[i][a]; z.b[6 * nc + a] -= u * er[i]; for b in 0..2 { z.h[(6 * nc + a) * n + 6 * nc + b] += u * jl[i][b]; } for b in 0..3 { wl[a][b] += u * jxa[b]; } }
                    }
                    fila.push((k, wc));
                }
                if fila.len() < 2 { continue; }
                let m = v + DMat3::from_diagonal(DVec3::new(v.x_axis.x, v.y_axis.y, v.z_axis.z) * 1e-4 + DVec3::splat(1e-12)); if m.determinant() <= 0.0 { continue; } let inv = m.inverse(); let ig = (inv * gx).to_array();
                let por = |w: &[f64; 3]| (inv * DVec3::from_array(*w)).to_array(); let pto = |a: &[f64; 3], b: &[f64; 3]| a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
                for (ka, wa) in &fila {
                    let ya = wa.map(|w| por(&w));
                    for a in 0..6 { z.b[ka + a] += pto(&wa[a], &ig); for b in 0..2 { let s = pto(&ya[a], &wl[b]); z.h[(ka + a) * n + 6 * nc + b] -= s; z.h[(6 * nc + b) * n + ka + a] -= s; } }
                    for (kb, wb) in &fila { for a in 0..6 { let f = &mut z.h[(ka + a) * n + kb..][..6]; for b in 0..6 { f[b] -= pto(&ya[a], &wb[b]); } } }
                }
                for a in 0..2 { let ya = por(&wl[a]); z.b[6 * nc + a] += pto(&wl[a], &ig); for b in 0..2 { z.h[(6 * nc + a) * n + 6 * nc + b] -= pto(&ya, &wl[b]); } }
            }
            z
        }).reduce(nuevo, |mut a, b| { a.h.iter_mut().zip(&b.h).for_each(|(a, b)| *a += b); a.b.iter_mut().zip(&b.b).for_each(|(a, b)| *a += b); a });
        let (mut h, mut b) = (hecho.h, hecho.b); let (a, d) = (6 * nc, 6 * nc + 1); let (u, v) = (PRIOR / (0.02 * o.focal0).powi(2), PRIOR / (0.05f64 * 0.05));
        h[a * n + a] += u; b[a] -= u * (l.f - o.focal0); h[d * n + d] += v; b[d] -= v * l.k;
        let fija = |h: &mut [f64], b: &mut [f64], i: usize| { for j in 0..n { h[i * n + j] = 0.0; h[j * n + i] = 0.0; } h[i * n + i] = 1.0; b[i] = 0.0; };
        if let Some(an) = &o.ancla {
            for (k, &i) in cual.iter().enumerate() {
                let c = poses[i].unwrap(); let (g, d) = an.aparta(i, &c); let rt = c.r.transpose(); let k = 6 * k; let (jw, jt) = (rt * cruz(c.t) * -1.0 * (1.0 / an.centro), rt * (-1.0 / an.centro));
                for f in 0..3 {
                    let j = [jw.row(f).x, jw.row(f).y, jw.row(f).z, jt.row(f).x, jt.row(f).y, jt.row(f).z]; h[(k + f) * n + k + f] += 1.0 / (an.giro * an.giro); b[k + f] -= g[f] / an.giro;
                    for a in 0..6 { b[k + a] -= j[a] * d[f]; for q in 0..6 { h[(k + a) * n + k + q] += j[a] * j[q]; } }
                }
            }
        } else { for i in 0..6 { fija(&mut h, &mut b, i); } }
        if !o.focal { fija(&mut h, &mut b, a); } if !o.distorsion { fija(&mut h, &mut b, d); }
        let mut mejora = None;
        while lam < 1e8 {
            let mut m = h.clone(); for i in 0..n { m[i * n + i] += lam * h[i * n + i].max(1e-6); }
            if let Some(dc) = cholesky(&mut m, &b, n) {
                let mut l2 = *l; l2.f += dc[a]; l2.k += dc[d]; let mut p2 = poses.to_vec();
                for (k, &i) in cual.iter().enumerate() { let c = poses[i].unwrap(); let g = &dc[6 * k..]; p2[i] = Some(Pose { r: DMat3::from_quat(DQuat::from_scaled_axis(DVec3::new(g[0], g[1], g[2]))) * c.r, t: c.t + DVec3::new(g[3], g[4], g[5]) }); }
                // El paso de cada punto, dado el de las cámaras.
                let xs: Vec<Option<DVec3>> = ps.par_iter().map(|p| {
                    let x = p.x?; let mut v = DMat3::ZERO; let mut gx = DVec3::ZERO; let mut hay = 0;
                    for ob in &p.obs {
                        let c = poses[ob.0 as usize].unwrap(); let rx = c.r * x; let y = rx + c.t; if y.z <= 1e-9 { continue; } hay += 1;
                        let nn = y.truncate() / y.z; let r2 = nn.length_squared(); let g = 1.0 + l.k * r2; let e = nn * (l.f * g) + DVec2::new(l.cx, l.cy) - ob.2; let w = 1.0 / (1.0 + e.length_squared() / s2).sqrt() / s2;
                        let (a_, b_, d_) = (l.f * (g + 2.0 * l.k * nn.x * nn.x), l.f * 2.0 * l.k * nn.x * nn.y, l.f * (g + 2.0 * l.k * nn.y * nn.y));
                        let jp = [DVec3::new(a_, b_, -(a_ * nn.x + b_ * nn.y)) / y.z, DVec3::new(b_, d_, -(b_ * nn.x + d_ * nn.y)) / y.z]; let q = &dc[6 * sitio[ob.0 as usize]..]; let (dw, dt) = (DVec3::new(q[0], q[1], q[2]), DVec3::new(q[3], q[4], q[5])); let mueve = dw.cross(rx) + dt;
                        let dl = nn * (g * dc[a] + l.f * r2 * dc[d]); let er = [e.x + jp[0].dot(mueve) + dl.x, e.y + jp[1].dot(mueve) + dl.y];
                        for i in 0..2 { let j = c.r.transpose() * jp[i]; v += DMat3::from_cols(j * j.x, j * j.y, j * j.z) * w; gx += j * (w * er[i]); }
                    }
                    if hay < 2 { return Some(x); }
                    let m = v + DMat3::from_diagonal(DVec3::new(v.x_axis.x, v.y_axis.y, v.z_axis.z) * 1e-4 + DVec3::splat(1e-12)); Some(if m.determinant() > 0.0 { x - m.inverse() * gx } else { x })
                }).collect();
                let viejo: Vec<Option<DVec3>> = ps.iter().map(|p| p.x).collect(); ps.iter_mut().zip(xs).for_each(|(p, x)| p.x = x);
                let c1 = if l2.f > 0.3 * o.focal0 { coste(&l2, &p2, ps, o.robusto) + previo(&l2, o) + ancla(&p2) } else { f64::INFINITY };
                if c1 < c0 { *l = l2; poses.copy_from_slice(&p2); lam = (lam / 10.0f64).max(1e-10); mejora = Some((c0 - c1) / c0); c0 = c1; break; }
                ps.iter_mut().zip(viejo).for_each(|(p, x)| p.x = x);
            }
            lam *= 10.0;
        }
        match mejora { Some(m) if m > 1e-5 => {} _ => break }
    }
    c0
}

/// Solo la pose de una foto, con los puntos quietos.
pub fn solo_pose(l: &Lente, p: &mut Pose, vistos: &[(DVec3, DVec2)], robusto: f64) {
    let s2 = robusto * robusto; let c = |p: &Pose| vistos.iter().map(|(x, u)| { let q = l.ve(p.lleva(*x)).map_or(LEJOS, |v| (v - *u).length_squared() / s2); 2.0 * ((1.0 + q.min(LEJOS)).sqrt() - 1.0) }).sum::<f64>();
    let (mut c0, mut lam) = (c(p), 1e-4);
    for _ in 0..20 {
        let (mut h, mut b) = (vec![0.0; 36], vec![0.0; 6]);
        for (x, u) in vistos {
            let rx = p.r * *x; let y = rx + p.t; if y.z <= 1e-9 { continue; }
            let n = y.truncate() / y.z; let g = 1.0 + l.k * n.length_squared(); let e = n * (l.f * g) + DVec2::new(l.cx, l.cy) - *u; let w = 1.0 / (1.0 + e.length_squared() / s2).sqrt() / s2; let f = l.f * g / y.z;
            for (j, e) in [(DVec3::new(f, 0.0, -f * n.x), e.x), (DVec3::new(0.0, f, -f * n.y), e.y)] { let r = rx.cross(j); let j = [r.x, r.y, r.z, j.x, j.y, j.z]; for a in 0..6 { b[a] -= w * j[a] * e; for q in 0..6 { h[6 * a + q] += w * j[a] * j[q]; } } }
        }
        let mut m = h.clone(); for i in 0..6 { m[7 * i] += lam * h[7 * i].max(1e-9); }
        let Some(d) = cholesky(&mut m, &b, 6) else { lam *= 10.0; if lam > 1e6 { break; } continue };
        let q = Pose { r: DMat3::from_quat(DQuat::from_scaled_axis(DVec3::new(d[0], d[1], d[2]))) * p.r, t: p.t + DVec3::new(d[3], d[4], d[5]) }; let c1 = c(&q);
        if c1 < c0 { let fin = c0 - c1 < 1e-7 * c0; *p = q; c0 = c1; lam /= 10.0; if fin { break; } } else { lam *= 10.0; if lam > 1e6 { break; } }
    }
}

/// Resuelve m·x = b con m simétrica definida positiva (se estropea).
pub fn cholesky(m: &mut [f64], b: &[f64], n: usize) -> Option<Vec<f64>> {
    for j in 0..n {
        let (antes, resto) = m.split_at_mut(j * n + n); let fj = &mut antes[j * n..]; let d = fj[j] - fj[..j].iter().map(|x| x * x).sum::<f64>(); if !(d > 0.0) { return None; }
        let d = d.sqrt(); fj[j] = d; let fj = &fj[..j];
        let paso = |f: &mut [f64]| { let s: f64 = f[..j].iter().zip(fj).map(|(a, b)| a * b).sum(); f[j] = (f[j] - s) / d; };
        if (n - j) * j > 20_000 { resto.par_chunks_mut(n).for_each(paso) } else { resto.chunks_mut(n).for_each(paso) }
    }
    let mut x = b.to_vec();
    for i in 0..n { let s: f64 = m[i * n..][..i].iter().zip(&x).map(|(a, b)| a * b).sum(); x[i] = (x[i] - s) / m[i * n + i]; }
    for i in (0..n).rev() { x[i] /= m[i * n + i]; let q = x[i]; for j in 0..i { x[j] -= m[i * n + j] * q; } }
    x.iter().all(|v| v.is_finite()).then_some(x)
}
