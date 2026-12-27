//! Geometría de dos fotos y de una foto con puntos conocidos: matriz esencial con cinco puntos (Nistér, PAMI 2004), pose con tres puntos (Grunert, en la
//! forma de Haralick y otros, IJCV 1994) y triangulación. Los rayos van en coordenadas normalizadas (x/z, y/z). Código propio.

use glam::{DMat3, DVec2, DVec3};

/// Generador sencillo y repetible (xorshift).
pub struct Azar(pub u64);
impl Azar {
    pub fn en(&mut self, n: usize) -> usize { self.0 ^= self.0 << 13; self.0 ^= self.0 >> 7; self.0 ^= self.0 << 17; ((self.0 >> 11) % n as u64) as usize }
    pub fn distintos<const N: usize>(&mut self, n: usize) -> [usize; N] {
        let mut o = [usize::MAX; N];
        for i in 0..N { loop { let q = self.en(n); if !o[..i].contains(&q) { o[i] = q; break; } } }
        o
    }
}

/// Pose de una cámara: x_cámara = r·X + t.
#[derive(Clone, Copy, Debug)]
pub struct Pose { pub r: DMat3, pub t: DVec3 }
impl Pose {
    pub const CERO: Pose = Pose { r: DMat3::IDENTITY, t: DVec3::ZERO };
    pub fn lleva(&self, x: DVec3) -> DVec3 { self.r * x + self.t }
    pub fn centro(&self) -> DVec3 { -(self.r.transpose() * self.t) }
    pub fn rayo(&self, u: DVec2) -> DVec3 { (self.r.transpose() * u.extend(1.0)).normalize() }
}

fn eval(p: &[f64], z: f64) -> f64 { p.iter().rev().fold(0.0, |s, c| s * z + c) }

/// Raíces reales de un polinomio (coeficientes de menor a mayor grado): Durand-Kerner y un repaso de Newton.
pub fn raices(p: &[f64]) -> Vec<f64> {
    let m = p.iter().fold(0f64, |a, b| a.max(b.abs()));
    let mut n = p.len();
    while n > 1 && p[n - 1].abs() <= 1e-13 * m { n -= 1; }
    if n < 2 { return Vec::new(); }
    let p: Vec<f64> = p[..n].iter().map(|c| c / p[n - 1]).collect(); let g = n - 1;
    // Cambio de escala para que las raíces ronden el 1.
    let e = p[..g].iter().enumerate().map(|(i, c)| c.abs().powf(1.0 / (g - i) as f64)).fold(0.0, f64::max).max(1e-12);
    let q: Vec<f64> = p.iter().enumerate().map(|(i, c)| c * e.powi(i as i32 - g as i32)).collect();
    let mul = |a: (f64, f64), b: (f64, f64)| (a.0 * b.0 - a.1 * b.1, a.0 * b.1 + a.1 * b.0);
    let mut z: Vec<(f64, f64)> = (0..g).map(|i| { let a = std::f64::consts::TAU * i as f64 / g as f64 + 0.4; (0.9 * a.cos(), 0.9 * a.sin()) }).collect();
    for _ in 0..100 {
        let mut cambio = 0f64;
        for i in 0..g {
            let mut v = (0.0, 0.0);
            for c in q.iter().rev() { v = mul(v, z[i]); v.0 += c; }
            let mut d = (1.0, 0.0);
            for j in 0..g { if j != i { d = mul(d, (z[i].0 - z[j].0, z[i].1 - z[j].1)); } }
            let n = d.0 * d.0 + d.1 * d.1;
            if n < 1e-300 { z[i].0 += 1e-6; continue; }
            let s = mul(v, (d.0 / n, -d.1 / n)); z[i].0 -= s.0; z[i].1 -= s.1; cambio = cambio.max(s.0.abs() + s.1.abs());
        }
        if cambio < 1e-9 { break; } // converge al cuadrado: lo que falta lo pone Newton
    }
    let dq: Vec<f64> = q.iter().enumerate().skip(1).map(|(i, c)| c * i as f64).collect();
    z.iter().filter(|z| z.1.abs() < 1e-5 * (1.0 + z.0.abs())).map(|z| {
        let mut x = z.0;
        for _ in 0..3 { let d = eval(&dq, x); if d.abs() < 1e-14 { break; } let s = eval(&q, x) / d; if s.abs() > 1e-3 { break; } x -= s; }
        x * e
    }).collect()
}

// Polinomios en x, y, z hasta grado 3, con los monomios en el orden de Nistér.
const MONO: [(u8, u8, u8); 20] = [(3, 0, 0), (0, 3, 0), (2, 1, 0), (1, 2, 0), (2, 0, 1), (2, 0, 0), (0, 2, 1), (0, 2, 0), (1, 1, 1), (1, 1, 0), (1, 0, 2), (1, 0, 1), (1, 0, 0), (0, 1, 2), (0, 1, 1), (0, 1, 0), (0, 0, 3), (0, 0, 2), (0, 0, 1), (0, 0, 0)];
type Poli = [f64; 20];
fn tabla() -> &'static [[u8; 20]; 20] {
    static T: std::sync::OnceLock<[[u8; 20]; 20]> = std::sync::OnceLock::new();
    T.get_or_init(|| {
        let mut t = [[255u8; 20]; 20];
        for (i, a) in MONO.iter().enumerate() { for (j, b) in MONO.iter().enumerate() { if let Some(k) = MONO.iter().position(|m| *m == (a.0 + b.0, a.1 + b.1, a.2 + b.2)) { t[i][j] = k as u8; } } }
        t
    })
}
fn por(a: &Poli, b: &Poli) -> Poli {
    let t = tabla(); let mut o = [0.0; 20];
    for i in 0..20 { if a[i] != 0.0 { for j in 0..20 { if b[j] != 0.0 && t[i][j] != 255 { o[t[i][j] as usize] += a[i] * b[j]; } } } }
    o
}
fn mas(a: &Poli, b: &Poli, s: f64) -> Poli { std::array::from_fn(|i| a[i] + s * b[i]) }

/// Las matrices esenciales posibles con cinco parejas: b·E·a = 0.
pub fn esencial5(a: &[DVec2; 5], b: &[DVec2; 5]) -> Vec<DMat3> {
    let mut m = [[0f64; 9]; 5];
    for i in 0..5 { let (p, q) = (a[i].extend(1.0), b[i].extend(1.0)); for r in 0..3 { for c in 0..3 { m[i][3 * r + c] = q[r] * p[c]; } } }
    // Base ortonormal de las filas y, con ella, del espacio nulo (Gram-Schmidt dos veces).
    let mut base: Vec<[f64; 9]> = Vec::new();
    let quita = |v: &mut [f64; 9], base: &[[f64; 9]]| for _ in 0..2 { for u in base { let s: f64 = v.iter().zip(u).map(|(a, b)| a * b).sum(); v.iter_mut().zip(u).for_each(|(a, b)| *a -= s * b); } };
    for f in m { let mut v = f; quita(&mut v, &base); let n = v.iter().map(|x| x * x).sum::<f64>().sqrt(); if n < 1e-9 { return Vec::new(); } v.iter_mut().for_each(|x| *x /= n); base.push(v); }
    while base.len() < 9 {
        let mejor = (0..9).map(|i| { let mut v = [0.0; 9]; v[i] = 1.0; quita(&mut v, &base); let n = v.iter().map(|x| x * x).sum::<f64>().sqrt(); (n, v) }).max_by(|a, b| a.0.total_cmp(&b.0)).unwrap();
        base.push(mejor.1.map(|x| x / mejor.0));
    }
    let nulo = &base[5..]; let e = |r: usize, c: usize| { let mut p = [0.0; 20]; p[12] = nulo[0][3 * r + c]; p[15] = nulo[1][3 * r + c]; p[18] = nulo[2][3 * r + c]; p[19] = nulo[3][3 * r + c]; p };
    let e: [[Poli; 3]; 3] = std::array::from_fn(|r| std::array::from_fn(|c| e(r, c)));
    let mut s: Vec<Poli> = Vec::with_capacity(10);
    let menor = |r1: usize, r2: usize, c1: usize, c2: usize| mas(&por(&e[r1][c1], &e[r2][c2]), &por(&e[r1][c2], &e[r2][c1]), -1.0);
    s.push(mas(&mas(&por(&menor(1, 2, 1, 2), &e[0][0]), &por(&menor(1, 2, 0, 2), &e[0][1]), -1.0), &por(&menor(1, 2, 0, 1), &e[0][2]), 1.0));
    let eet: [[Poli; 3]; 3] = std::array::from_fn(|i| std::array::from_fn(|j| (0..3).fold([0.0; 20], |s, k| mas(&s, &por(&e[i][k], &e[j][k]), 1.0))));
    let tr = mas(&mas(&eet[0][0], &eet[1][1], 1.0), &eet[2][2], 1.0);
    for i in 0..3 { for j in 0..3 { let q = (0..3).fold([0.0; 20], |s, k| mas(&s, &por(&eet[i][k], &e[k][j]), 1.0)); s.push(mas(&q, &por(&tr, &e[i][j]), -0.5)); } }
    // Gauss-Jordan en las diez primeras columnas.
    for c in 0..10 {
        let p = (c..10).max_by(|&i, &j| s[i][c].abs().total_cmp(&s[j][c].abs())).unwrap(); s.swap(c, p);
        if s[c][c].abs() < 1e-12 { return Vec::new(); }
        let d = s[c][c]; s[c].iter_mut().for_each(|x| *x /= d);
        let f = s[c];
        for (i, q) in s.iter_mut().enumerate() { if i != c && q[c] != 0.0 { let k = q[c]; q.iter_mut().zip(&f).for_each(|(a, b)| *a -= k * b); } }
    }
    // Tres filas p(z)·x + q(z)·y + r(z) = 0, restando a cada una z veces la siguiente.
    let fila = |i: usize| -> [Vec<f64>; 3] {
        let (e, f) = (&s[i], &s[i + 1]);
        [vec![e[12], e[11] - f[12], e[10] - f[11], -f[10]], vec![e[15], e[14] - f[15], e[13] - f[14], -f[13]], vec![e[19], e[18] - f[19], e[17] - f[18], e[16] - f[17], -f[16]]]
    };
    let f = [fila(4), fila(6), fila(8)];
    let conv = |a: &[f64], b: &[f64]| { let mut o = vec![0.0; a.len() + b.len() - 1]; for (i, x) in a.iter().enumerate() { for (j, y) in b.iter().enumerate() { o[i + j] += x * y; } } o };
    let mut det = vec![0.0; 11];
    for (a, b, c, g) in [(0, 1, 2, 1.0), (1, 2, 0, 1.0), (2, 0, 1, 1.0), (0, 2, 1, -1.0), (2, 1, 0, -1.0), (1, 0, 2, -1.0)] { for (i, v) in conv(&conv(&f[a][0], &f[b][1]), &f[c][2]).iter().enumerate() { det[i] += g * v; } }
    raices(&det).into_iter().filter_map(|z| {
        let v: [DVec3; 3] = std::array::from_fn(|i| DVec3::new(eval(&f[i][0], z), eval(&f[i][1], z), eval(&f[i][2], z)));
        let n = [v[0].cross(v[1]), v[1].cross(v[2]), v[2].cross(v[0])].into_iter().max_by(|a, b| a.length_squared().total_cmp(&b.length_squared())).unwrap();
        if n.z.abs() < 1e-12 * n.length() { return None; }
        let (x, y) = (n.x / n.z, n.y / n.z); let q: [f64; 9] = std::array::from_fn(|i| nulo[0][i] * x + nulo[1][i] * y + nulo[2][i] * z + nulo[3][i]);
        let l = q.iter().map(|x| x * x).sum::<f64>().sqrt(); if !(l > 0.0 && l.is_finite()) { return None; }
        Some(DMat3::from_cols_array(&[q[0], q[3], q[6], q[1], q[4], q[7], q[2], q[5], q[8]]) * (1.0 / l))
    }).collect()
}

/// Cuadrado de la distancia de Sampson, en coordenadas normalizadas.
pub fn sampson(e: &DMat3, a: DVec2, b: DVec2) -> f64 {
    let (p, q) = (a.extend(1.0), b.extend(1.0)); let (l, m) = (*e * p, e.transpose() * q); let n = q.dot(l); n * n / (l.x * l.x + l.y * l.y + m.x * m.x + m.y * m.y).max(1e-24)
}

/// Autovectores de una matriz simétrica, de mayor a menor autovalor (Jacobi).
pub fn propios(m: DMat3) -> ([f64; 3], [DVec3; 3]) {
    let mut a = m.to_cols_array_2d(); let mut v = DMat3::IDENTITY.to_cols_array_2d();
    for _ in 0..30 {
        let (mut p, mut q, mut g) = (0, 1, 0.0);
        for (i, j) in [(0, 1), (0, 2), (1, 2)] { if a[i][j].abs() > g { (p, q, g) = (i, j, a[i][j].abs()); } }
        if g < 1e-18 * (a[0][0].abs() + a[1][1].abs() + a[2][2].abs()) { break; }
        let t = (a[q][q] - a[p][p]) / (2.0 * a[p][q]); let t = t.signum() / (t.abs() + (t * t + 1.0).sqrt()); let c = 1.0 / (t * t + 1.0).sqrt(); let s = t * c;
        for k in 0..3 { let (x, y) = (a[k][p], a[k][q]); a[k][p] = c * x - s * y; a[k][q] = s * x + c * y; }
        for k in 0..3 { let (x, y) = (a[p][k], a[q][k]); a[p][k] = c * x - s * y; a[q][k] = s * x + c * y; }
        for k in 0..3 { let (x, y) = (v[p][k], v[q][k]); v[p][k] = c * x - s * y; v[q][k] = s * x + c * y; }
    }
    let mut o = [0, 1, 2]; o.sort_by(|&i, &j| a[j][j].total_cmp(&a[i][i])); (o.map(|i| a[i][i]), o.map(|i| DVec3::from_array(v[i])))
}

/// Las cuatro poses de la segunda foto respecto a la primera que dan esa esencial (desplazamiento de largo 1).
pub fn descompone(e: &DMat3) -> [Pose; 4] {
    let (l, v) = propios(e.transpose() * *e); let u1 = *e * v[0] / l[0].max(1e-30).sqrt(); let u1 = u1.normalize(); let u2 = *e * v[1]; let u2 = (u2 - u1 * u1.dot(u2)).normalize(); let u3 = u1.cross(u2); let v3 = v[0].cross(v[1]);
    let (u, vt) = (DMat3::from_cols(u1, u2, u3), DMat3::from_cols(v[0], v[1], v3).transpose()); let w = DMat3::from_cols(DVec3::new(0.0, 1.0, 0.0), DVec3::new(-1.0, 0.0, 0.0), DVec3::Z);
    let (r1, r2) = (u * w * vt, u * w.transpose() * vt); [Pose { r: r1, t: u3 }, Pose { r: r1, t: -u3 }, Pose { r: r2, t: u3 }, Pose { r: r2, t: -u3 }]
}

/// El punto más cercano a varios rayos (centro, dirección unitaria).
pub fn cruza(rayos: impl Iterator<Item = (DVec3, DVec3)>) -> Option<DVec3> {
    let (mut a, mut b) = (DMat3::ZERO, DVec3::ZERO);
    for (c, d) in rayos { let p = DMat3::IDENTITY - DMat3::from_cols(d * d.x, d * d.y, d * d.z); a += p; b += p * c; }
    (a.determinant() > 1e-12).then(|| a.inverse() * b)
}

/// Poses posibles de una cámara que ve tres puntos conocidos en los rayos dados.
pub fn pose3(u: &[DVec2; 3], x: &[DVec3; 3]) -> Vec<Pose> {
    let j = u.map(|u| u.extend(1.0).normalize()); let (a2, b2, c2) = (x[1].distance_squared(x[2]), x[0].distance_squared(x[2]), x[0].distance_squared(x[1]));
    if a2.min(b2).min(c2) < 1e-18 || (x[1] - x[0]).cross(x[2] - x[0]).length_squared() < 1e-12 * b2 * c2 { return Vec::new(); }
    let (ca, cb, cg) = (j[1].dot(j[2]), j[0].dot(j[2]), j[0].dot(j[1])); let (k, s, cq, aq) = ((a2 - c2) / b2, (a2 + c2) / b2, c2 / b2, a2 / b2);
    let p = [(1.0 + k).powi(2) - 4.0 * aq * cg * cg, 4.0 * (-k * (1.0 + k) * cb + 2.0 * aq * cg * cg * cb - (1.0 - s) * ca * cg),
        2.0 * (k * k - 1.0 + 2.0 * k * k * cb * cb + 2.0 * (1.0 - cq) * ca * ca - 4.0 * s * ca * cb * cg + 2.0 * (1.0 - aq) * cg * cg),
        4.0 * (k * (1.0 - k) * cb - (1.0 - s) * ca * cg + 2.0 * cq * ca * ca * cb), (k - 1.0).powi(2) - 4.0 * cq * ca * ca];
    raices(&p).into_iter().filter_map(|v| {
        let d = 2.0 * (cg - v * ca); if v <= 0.0 || d.abs() < 1e-12 { return None; }
        let u = ((k - 1.0) * v * v - 2.0 * k * cb * v + 1.0 + k) / d; let q = 1.0 + u * u - 2.0 * u * cg; if u <= 0.0 || q <= 0.0 { return None; }
        let s1 = (c2 / q).sqrt(); let p = [j[0] * s1, j[1] * (u * s1), j[2] * (v * s1)];
        let marco = |p: &[DVec3; 3]| { let a = (p[1] - p[0]).normalize(); let n = a.cross(p[2] - p[0]).normalize(); DMat3::from_cols(a, n, a.cross(n)) };
        let r = marco(&p) * marco(x).transpose(); Some(Pose { r, t: p[0] - r * x[0] })
    }).collect()
}

#[cfg(test)]
mod pruebas {
    use super::*;

    fn escena(az: &mut Azar, plana: bool) -> (Pose, Vec<DVec3>) {
        let mut f = || az.en(1 << 20) as f64 / (1 << 19) as f64 - 1.0;
        let r = DMat3::from_quat(glam::DQuat::from_scaled_axis(DVec3::new(f(), f(), f()) * 0.4)); let t = DVec3::new(f(), f(), 0.3 * f());
        (Pose { r, t }, (0..5).map(|_| DVec3::new(f(), f(), 4.0 + if plana { 0.0 } else { f() })).collect())
    }

    /// Con los cinco puntos en un plano exacto, dos soluciones casi coinciden y la precisión cae a unas milésimas o centésimas: de sobra para RANSAC, que solo la usa de arranque.
    #[test]
    fn cinco_puntos_dan_la_esencial() {
        let mut az = Azar(7); let mut bien = [0; 2];
        for i in 0..200 {
            let plana = i % 2 == 0; let (p, x) = escena(&mut az, plana); let a: [DVec2; 5] = std::array::from_fn(|i| x[i].truncate() / x[i].z); let b: [DVec2; 5] = std::array::from_fn(|i| { let q = p.lleva(x[i]); q.truncate() / q.z });
            let tope = if plana { 0.1 } else { 1e-5 }; bien[plana as usize] += esencial5(&a, &b).iter().any(|e| descompone(e).iter().any(|q| (q.r - p.r).to_cols_array().iter().all(|d| d.abs() < tope))) as usize;
        }
        assert!(bien[0] >= 98 && bien[1] >= 98, "{bien:?} de 100");
    }

    #[test]
    #[ignore = "solo mide tiempo"]
    fn cuanto_tarda() {
        let mut az = Azar(7); let c: Vec<_> = (0..2000).map(|_| { let (p, x) = escena(&mut az, false); let a: [DVec2; 5] = std::array::from_fn(|i| x[i].truncate() / x[i].z); let b: [DVec2; 5] = std::array::from_fn(|i| { let q = p.lleva(x[i]); q.truncate() / q.z }); (a, b) }).collect();
        let t = std::time::Instant::now(); let n: usize = c.iter().map(|(a, b)| esencial5(a, b).len()).sum(); eprintln!("esencial5: {:.0} µs, {:.1} soluciones", t.elapsed().as_secs_f64() * 500.0, n as f64 / 2000.0);
    }

    #[test]
    fn tres_puntos_dan_la_pose() {
        let mut az = Azar(9); let mut bien = 0;
        for _ in 0..200 {
            let (p, x) = escena(&mut az, false); let x = [x[0], x[1], x[2]]; let u = x.map(|x| { let q = p.lleva(x); q.truncate() / q.z });
            bien += pose3(&u, &x).iter().any(|q| q.t.distance(p.t) < 1e-4 && (q.r - p.r).to_cols_array().iter().all(|d| d.abs() < 1e-4)) as usize;
        }
        assert!(bien >= 195, "{bien} de 200");
    }
}
