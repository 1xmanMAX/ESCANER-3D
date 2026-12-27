//! Puntos SIFT (Lowe, «Distinctive Image Features from Scale-Invariant Keypoints», IJCV 2004; patente caducada en 2020) con el descriptor RootSIFT de
//! Arandjelović y Zisserman (CVPR 2012), y sus parejas entre dos fotos. Código propio.

use rayon::prelude::*;

pub const LARGO: usize = 128;

/// Un punto en píxeles de la foto (el centro del primer píxel es 0,5).
#[derive(Clone, Copy, Debug)]
pub struct Punto { pub x: f32, pub y: f32, pub escala: f32, pub giro: f32 }

#[derive(Clone, Default)]
pub struct Puntos { pub p: Vec<Punto>, /// 128 por punto.
    pub d: Vec<i16> }

#[derive(Clone)]
struct Capa { w: usize, h: usize, v: Vec<f32> }

impl Capa {
    fn en(&self, x: usize, y: usize) -> f32 { self.v[y * self.w + x] }

    fn borrosa(&self, s: f32) -> Capa {
        let r = (3.5 * s).ceil() as usize;
        let mut n: Vec<f32> = (0..=r).map(|i| (-(i as f32 * i as f32) / (2.0 * s * s)).exp()).collect();
        let t = n[0] + 2.0 * n[1..].iter().sum::<f32>();
        n.iter_mut().for_each(|x| *x /= t);
        let (w, h) = (self.w, self.h);
        let mut a = vec![0f32; w * h];
        a.par_chunks_mut(w).enumerate().for_each(|(y, o)| {
            let f = &self.v[y * w..][..w];
            for (x, o) in o.iter_mut().enumerate() {
                let mut q = f[x] * n[0];
                if x >= r && x + r < w { for (i, n) in n.iter().enumerate().skip(1) { q += n * (f[x - i] + f[x + i]); } }
                else { for (i, n) in n.iter().enumerate().skip(1) { q += n * (f[x.saturating_sub(i)] + f[(x + i).min(w - 1)]); } }
                *o = q;
            }
        });
        let mut b = vec![0f32; w * h];
        b.par_chunks_mut(w).enumerate().for_each(|(y, o)| {
            for (o, a) in o.iter_mut().zip(&a[y * w..][..w]) { *o = a * n[0]; }
            for (i, &n) in n.iter().enumerate().skip(1) {
                let (s, t) = (&a[y.saturating_sub(i) * w..][..w], &a[(y + i).min(h - 1) * w..][..w]);
                for ((o, s), t) in o.iter_mut().zip(s).zip(t) { *o += n * (s + t); }
            }
        });
        Capa { w, h, v: b }
    }

    fn doble(&self) -> Capa {
        let (w, h) = (2 * self.w, 2 * self.h);
        let mut v = vec![0f32; w * h];
        v.par_chunks_mut(w).enumerate().for_each(|(y, o)| {
            let fy = (y as f32 * 0.5 - 0.25).clamp(0.0, (self.h - 1) as f32); let y0 = fy as usize; let y1 = (y0 + 1).min(self.h - 1); let ty = fy - y0 as f32;
            for (x, o) in o.iter_mut().enumerate() {
                let fx = (x as f32 * 0.5 - 0.25).clamp(0.0, (self.w - 1) as f32); let x0 = fx as usize; let x1 = (x0 + 1).min(self.w - 1); let tx = fx - x0 as f32;
                *o = (self.en(x0, y0) * (1.0 - tx) + self.en(x1, y0) * tx) * (1.0 - ty) + (self.en(x0, y1) * (1.0 - tx) + self.en(x1, y1) * tx) * ty;
            }
        });
        Capa { w, h, v }
    }

    fn mitad(&self) -> Capa {
        let (w, h) = (self.w / 2, self.h / 2);
        Capa { w, h, v: (0..w * h).map(|i| self.en(2 * (i % w), 2 * (i / w))).collect() }
    }
}

const ESCALAS: usize = 3;
const SIGMA: f32 = 1.6;
const CONTRASTE: f32 = 0.02 / ESCALAS as f32;
const CANTO: f32 = 10.0;

/// `gris` de 0 a 255. Las fotos de menos de 1.300 píxeles de lado se amplían antes al doble, como en el artículo. Se quedan los `maximo` puntos de mayor escala.
pub fn puntos(gris: &[u8], w: usize, h: usize, maximo: usize) -> Puntos {
    let base = Capa { w, h, v: gris.iter().map(|&g| g as f32 / 255.0).collect() };
    let doble = w.max(h) < 1300;
    let (mut capa, mut paso) = if doble { (base.doble().borrosa((SIGMA * SIGMA - 1.0).sqrt()), 0.5f32) } else { (base.borrosa((SIGMA * SIGMA - 0.25).sqrt()), 1.0) };
    let cero = 0.5 * paso; let k = 2f32.powf(1.0 / ESCALAS as f32);
    let mut todos: Vec<(Punto, [i16; LARGO])> = Vec::new();
    while capa.w.min(capa.h) >= 24 {
        let mut g = vec![capa];
        for i in 1..ESCALAS + 3 { let s = SIGMA * k.powi(i as i32 - 1); let n = g[i - 1].borrosa(s * (k * k - 1.0).sqrt()); g.push(n); }
        let d: Vec<Capa> = (0..ESCALAS + 2).map(|i| Capa { w: g[0].w, h: g[0].h, v: g[i + 1].v.iter().zip(&g[i].v).map(|(a, b)| a - b).collect() }).collect();
        let (w, h) = (g[0].w, g[0].h);
        // Todos los niveles, de abajo arriba: con muchos puntos, los de la escala fina sobran.
        let hechos: Vec<(Punto, [i16; LARGO])> = (1..=ESCALAS).flat_map(|s| {
            let (g, d) = (&g, &d);
            (5..h - 5).into_par_iter().flat_map_iter(move |y| {
                let mut o = Vec::new();
                for x in 5..w - 5 {
                    let v = d[s].en(x, y);
                    if v.abs() < 0.8 * CONTRASTE || !extremo(d, s, x, y, v) { continue; }
                    let Some((fx, fy, fs)) = refina(d, s, x, y) else { continue };
                    let sg = SIGMA * k.powf(fs); let c = &g[(fs.round() as usize).clamp(0, ESCALAS + 2)];
                    for a in orienta(c, fx, fy, sg) {
                        if let Some(q) = describe(c, fx, fy, sg, a) { o.push((Punto { x: fx * paso + cero, y: fy * paso + cero, escala: sg * paso, giro: a }, q)); }
                    }
                }
                o
            }).collect::<Vec<_>>()
        }).collect();
        todos.extend(hechos);
        capa = g[ESCALAS].mitad();
        paso *= 2.0; // se queda uno de cada dos píxeles, empezando por el 0: el píxel 0 no se mueve
    }
    todos.sort_by(|a, b| b.0.escala.total_cmp(&a.0.escala));
    todos.truncate(maximo);
    Puntos { p: todos.iter().map(|t| t.0).collect(), d: todos.iter().flat_map(|t| t.1).collect() }
}

fn extremo(d: &[Capa], s: usize, x: usize, y: usize, v: f32) -> bool {
    let (mut may, mut men) = (true, true);
    for c in &d[s - 1..=s + 1] {
        for j in y - 1..=y + 1 {
            for i in x - 1..=x + 1 {
                let q = c.v[j * c.w + i];
                if q > v { may = false } else if q < v { men = false }
                if !may && !men { return false; }
            }
        }
    }
    (v > 0.0 && may) || (v < 0.0 && men)
}

fn refina(d: &[Capa], s: usize, x: usize, y: usize) -> Option<(f32, f32, f32)> {
    let (mut s, mut x, mut y) = (s, x, y);
    for _ in 0..5 {
        let e = |ds: i32, dx: i32, dy: i32| d[(s as i32 + ds) as usize].en((x as i32 + dx) as usize, (y as i32 + dy) as usize);
        let v = e(0, 0, 0);
        let g = [0.5 * (e(0, 1, 0) - e(0, -1, 0)), 0.5 * (e(0, 0, 1) - e(0, 0, -1)), 0.5 * (e(1, 0, 0) - e(-1, 0, 0))];
        let (xx, yy, ss) = (e(0, 1, 0) + e(0, -1, 0) - 2.0 * v, e(0, 0, 1) + e(0, 0, -1) - 2.0 * v, e(1, 0, 0) + e(-1, 0, 0) - 2.0 * v);
        let xy = 0.25 * (e(0, 1, 1) - e(0, -1, 1) - e(0, 1, -1) + e(0, -1, -1));
        let xs = 0.25 * (e(1, 1, 0) - e(1, -1, 0) - e(-1, 1, 0) + e(-1, -1, 0));
        let ys = 0.25 * (e(1, 0, 1) - e(1, 0, -1) - e(-1, 0, 1) + e(-1, 0, -1));
        let m = glam::Mat3::from_cols_array(&[xx, xy, xs, xy, yy, ys, xs, ys, ss]);
        if m.determinant().abs() < 1e-20 { return None; }
        let o = -(m.inverse() * glam::Vec3::from_array(g));
        if o.abs().max_element() < 0.6 {
            let t = v + 0.5 * (g[0] * o.x + g[1] * o.y + g[2] * o.z); let (tr, det) = (xx + yy, xx * yy - xy * xy);
            if t.abs() < CONTRASTE || det <= 0.0 || tr * tr * CANTO >= (CANTO + 1.0).powi(2) * det { return None; }
            return Some((x as f32 + o.x, y as f32 + o.y, s as f32 + o.z));
        }
        let m = |v: usize, o: f32, a: usize, b: usize| { let q = v as i64 + o.round().clamp(-2.0, 2.0) as i64; (q >= a as i64 && q <= b as i64).then_some(q as usize) };
        x = m(x, o.x, 5, d[0].w - 6)?; y = m(y, o.y, 5, d[0].h - 6)?; s = m(s, o.z, 1, ESCALAS)?;
    }
    None
}

fn pendiente(c: &Capa, x: usize, y: usize) -> (f32, f32) { (c.en(x + 1, y) - c.en(x - 1, y), c.en(x, y + 1) - c.en(x, y - 1)) }

fn orienta(c: &Capa, x: f32, y: f32, s: f32) -> Vec<f32> {
    let sg = 1.5 * s; let r = (3.0 * sg).round() as i32; let (cx, cy) = (x.round() as i32, y.round() as i32); let mut h = [0f32; 36];
    for j in (cy - r).max(1)..=(cy + r).min(c.h as i32 - 2) {
        for i in (cx - r).max(1)..=(cx + r).min(c.w as i32 - 2) {
            let (dx, dy) = pendiente(c, i as usize, j as usize); let d2 = (i as f32 - x).powi(2) + (j as f32 - y).powi(2);
            let a = dy.atan2(dx).rem_euclid(std::f32::consts::TAU) / std::f32::consts::TAU * 36.0;
            h[(a as usize) % 36] += (dx * dx + dy * dy).sqrt() * (-d2 / (2.0 * sg * sg)).exp();
        }
    }
    for _ in 0..4 { let q = h; for i in 0..36 { h[i] = 0.25 * (q[(i + 35) % 36] + q[(i + 1) % 36]) + 0.5 * q[i]; } }
    let m = h.iter().cloned().fold(0.0, f32::max); let mut o: Vec<(f32, f32)> = Vec::new();
    for i in 0..36 {
        let (a, b, d) = (h[(i + 35) % 36], h[i], h[(i + 1) % 36]);
        if b > a && b >= d && b >= 0.8 * m && b > 0.0 { o.push((b, (i as f32 + 0.5 + 0.5 * (a - d) / (a - 2.0 * b + d)) / 36.0 * std::f32::consts::TAU)); }
    }
    o.sort_by(|a, b| b.0.total_cmp(&a.0)); o.truncate(2); o.into_iter().map(|t| t.1).collect()
}

fn describe(c: &Capa, x: f32, y: f32, s: f32, giro: f32) -> Option<[i16; LARGO]> {
    let celda = 3.0 * s; let r = ((celda * 5.0 * 0.5f32.sqrt()).round() as i32).min(c.w.max(c.h) as i32); let (cx, cy) = (x.round() as i32, y.round() as i32); let (sn, cs) = giro.sin_cos();
    let mut h = [0f32; 6 * 6 * 8];
    for j in (cy - r).max(1)..=(cy + r).min(c.h as i32 - 2) {
        for i in (cx - r).max(1)..=(cx + r).min(c.w as i32 - 2) {
            let (dx, dy) = (i as f32 - x, j as f32 - y); let (u, v) = ((cs * dx + sn * dy) / celda, (-sn * dx + cs * dy) / celda);
            let (bu, bv) = (u + 1.5, v + 1.5);
            if bu <= -1.0 || bu >= 4.0 || bv <= -1.0 || bv >= 4.0 { continue; }
            let (gx, gy) = pendiente(c, i as usize, j as usize); let m = (gx * gx + gy * gy).sqrt() * (-(u * u + v * v) / 8.0).exp();
            let a = (gy.atan2(gx) - giro).rem_euclid(std::f32::consts::TAU) / std::f32::consts::TAU * 8.0;
            let (u0, v0, a0) = (bu.floor(), bv.floor(), a.floor()); let (fu, fv, fa) = (bu - u0, bv - v0, a - a0);
            for (dv, pv) in [(0, 1.0 - fv), (1, fv)] {
                for (du, pu) in [(0, 1.0 - fu), (1, fu)] {
                    let q = (((v0 as i32 + 1 + dv) * 6 + u0 as i32 + 1 + du) * 8) as usize; let a0 = a0 as usize % 8;
                    h[q + a0] += m * pv * pu * (1.0 - fa); h[q + (a0 + 1) % 8] += m * pv * pu * fa;
                }
            }
        }
    }
    let mut d = [0f32; LARGO];
    for v in 0..4 { for u in 0..4 { d[(v * 4 + u) * 8..][..8].copy_from_slice(&h[((v + 1) * 6 + u + 1) * 8..][..8]); } }
    let n = d.iter().map(|x| x * x).sum::<f32>().sqrt();
    if n < 1e-9 { return None; }
    d.iter_mut().for_each(|x| *x = (*x / n).min(0.2));
    let n = d.iter().sum::<f32>();
    let mut o = [0i16; LARGO];
    for (o, d) in o.iter_mut().zip(&d) { *o = ((d / n).sqrt() * 512.0).round().min(511.0) as i16; }
    Some(o)
}

#[inline]
fn producto(a: &[i16; LARGO], b: &[i16; LARGO]) -> i32 { let mut s = 0i32; for i in 0..LARGO { s += a[i] as i32 * b[i] as i32; } s }

/// ¿Merece la pena comparar dos fotos enteras? Se prueban antes los puntos de mayor escala, que son pocos y los más estables (Wu, «Towards Linear-Time Incremental
/// Structure from Motion», 3DV 2013). Los puntos vienen ordenados por escala.
pub fn se_parecen(a: &Puntos, b: &Puntos) -> bool { let corta = |p: &Puntos| { let n = p.p.len().min(800); Puntos { p: p.p[..n].to_vec(), d: p.d[..n * LARGO].to_vec() } }; parejas(&corta(a), &corta(b)).len() >= 4 }

/// Parejas (punto de `a`, punto de `b`): cada uno es el mejor del otro, y claramente mejor que el segundo (0,8 en ángulo).
pub fn parejas(a: &Puntos, b: &Puntos) -> Vec<(u32, u32)> {
    let (na, nb) = (a.p.len(), b.p.len());
    if na < 2 || nb < 2 { return Vec::new(); }
    let mut fa = vec![(0i32, 0i32, 0u32); na]; let mut fb = vec![(0i32, 0i32, 0u32); nb];
    for i0 in (0..na).step_by(64) {
        for j0 in (0..nb).step_by(64) {
            for i in i0..(i0 + 64).min(na) {
                let da: &[i16; LARGO] = a.d[i * LARGO..][..LARGO].try_into().unwrap(); let j1 = (j0 + 64).min(nb); let mut v = [0i32; 64];
                for (v, d) in v.iter_mut().zip(b.d[j0 * LARGO..j1 * LARGO].chunks_exact(LARGO)) { *v = producto(da, d.try_into().unwrap()); }
                for (j, &s) in (j0..j1).zip(&v) {
                    let q = &mut fa[i]; if s > q.0 { *q = (s, q.0, j as u32); } else if s > q.1 { q.1 = s; }
                    let q = &mut fb[j]; if s > q.0 { *q = (s, q.0, i as u32); } else if s > q.1 { q.1 = s; }
                }
            }
        }
    }
    let ang = |s: i32| (s as f32 / (512.0 * 512.0)).min(1.0).acos();
    let claro = |q: &(i32, i32, u32)| { let d = ang(q.0); d < 0.7 && d < 0.8 * ang(q.1) };
    (0..na).filter(|&i| claro(&fa[i]) && fb[fa[i].2 as usize].2 == i as u32 && claro(&fb[fa[i].2 as usize])).map(|i| (i as u32, fa[i].2)).collect()
}
