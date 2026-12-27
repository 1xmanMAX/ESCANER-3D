//! Que lo recto siga recto al llevar una foto a otro punto de vista.
//!
//! Dos piezas: un detector de segmentos y una deformación suave que los respeta. La idea de deformar una malla atendiendo a la vez a la distancia, a
//! la rigidez y a las líneas es de Liu y otros, «Content-Preserving Warps for 3D Video Stabilization» (2009), y Zaragoza y otros, «As-Projective-As-
//! Possible Image Stitching» (2013). El código es propio.
//!
//! Todo ocurre en planos de proyección (x/z, y/z): el de la foto, sin distorsión, y el de una cámara puesta en el centro de la esfera y girada igual.
//! En los dos, una recta del espacio es una recta.

use glam::Vec2;

/// Segmento recto de una imagen, en píxeles.
#[derive(Clone, Copy, Debug)]
pub struct Segmento { pub a: Vec2, pub b: Vec2 }

/// Segmentos de al menos `minimo` píxeles. `v`: brillo, `w`×`h`.
pub fn segmentos(v: &[f32], w: usize, h: usize, minimo: f32) -> Vec<Segmento> {
    if w < 8 || h < 8 { return Vec::new() }
    // Un desenfoque de 3×3: quita el grano sin mover los bordes.
    let mut s = v.to_vec();
    for y in 1..h - 1 { for x in 1..w - 1 {
        let i = y * w + x;
        s[i] = (4.0 * v[i] + 2.0 * (v[i - 1] + v[i + 1] + v[i - w] + v[i + w]) + v[i - w - 1] + v[i - w + 1] + v[i + w - 1] + v[i + w + 1]) / 16.0;
    } }
    let mut g = vec![Vec2::ZERO; w * h];
    for y in 2..h - 2 { for x in 2..w - 2 { let i = y * w + x; g[i] = Vec2::new(s[i + 1] - s[i - 1], s[i + w] - s[i - w]) * 0.5 } }
    // Crestas del gradiente, con el sitio fino a lo largo de él.
    let mut fuertes: Vec<(f32, usize)> = Vec::new();
    let mut fino = vec![Vec2::NAN; w * h];
    for y in 3..h - 3 { for x in 3..w - 3 {
        let i = y * w + x;
        let m = g[i].length();
        if m < 2.0 { continue }
        let n = g[i] / m;
        let lee = |p: Vec2| { let (x, y) = (p.x.floor(), p.y.floor()); let (a, b) = (p.x - x, p.y - y); let j = y as usize * w + x as usize; let f = |j: usize| g[j].length(); (f(j) * (1.0 - a) + f(j + 1) * a) * (1.0 - b) + (f(j + w) * (1.0 - a) + f(j + w + 1) * a) * b };
        let p = Vec2::new(x as f32, y as f32);
        let (a, b) = (lee(p - n), lee(p + n));
        if a > m || b >= m { continue }
        let d = a + b - 2.0 * m;
        fino[i] = p + 0.5 + if d < -1e-3 { n * (0.5 * (a - b) / d).clamp(-0.5, 0.5) } else { Vec2::ZERO };
        fuertes.push((m, i));
    } }
    fuertes.sort_unstable_by(|a, b| b.0.total_cmp(&a.0));
    let mut usado = vec![false; w * h];
    let mut o = Vec::new();
    let mut zona = Vec::new();
    for &(_, i0) in &fuertes {
        if usado[i0] { continue }
        // Crece por vecinos con el mismo rumbo.
        zona.clear();
        zona.push(i0);
        usado[i0] = true;
        let mut suma = g[i0].normalize();
        let mut n = 0;
        while n < zona.len() {
            let i = zona[n];
            n += 1;
            let m = suma.normalize();
            for dy in -2..=2isize { for dx in -2..=2isize {
                let j = (i as isize + dy * w as isize + dx) as usize;
                // cos 14°
                if usado[j] || fino[j].is_nan() || g[j].normalize().dot(m) < 0.97 { continue }
                usado[j] = true;
                suma += g[j].normalize();
                zona.push(j);
            } }
        }
        if (zona.len() as f32) < 0.7 * minimo { continue }
        let mut p: Vec<Vec2> = zona.iter().map(|&i| fino[i]).collect();
        parte(&mut p, minimo, &mut o);
    }
    o
}

/// Centro y rumbo de una nube de puntos.
pub fn recta(p: &[Vec2]) -> (Vec2, Vec2) {
    let c = p.iter().sum::<Vec2>() / p.len().max(1) as f32;
    let (mut a, mut b, mut d) = (0.0, 0.0, 0.0);
    for q in p { let q = *q - c; a += q.x * q.x; b += q.x * q.y; d += q.y * q.y }
    let t = 0.5 * (2.0 * b).atan2(a - d);
    (c, Vec2::new(t.cos(), t.sin()))
}

/// Añade los trozos rectos de una fila de puntos: si se comba, la parte por donde más se aparta.
fn parte(p: &mut [Vec2], minimo: f32, o: &mut Vec<Segmento>) {
    if (p.len() as f32) < 0.6 * minimo { return }
    let (c, d) = recta(p);
    p.sort_unstable_by(|a, b| (*a - c).dot(d).total_cmp(&(*b - c).dot(d)));
    let (t0, t1) = ((p[0] - c).dot(d), (p[p.len() - 1] - c).dot(d));
    if t1 - t0 < minimo { return }
    // Por cuerdas, no por puntos sueltos: el grano no es curvatura.
    let n = p.len();
    let k = (n / 12).max(3);
    let media = |i: usize| { let q = &p[i.saturating_sub(k / 2)..(i + k / 2 + 1).min(n)]; q.iter().sum::<Vec2>() / q.len() as f32 };
    let (e0, e1) = (media(0), media(n - 1));
    let nor = (e1 - e0).normalize_or_zero().perp();
    let (peor, i) = (0..n).step_by(k).map(|i| ((media(i) - e0).dot(nor).abs(), i)).max_by(|a, b| a.0.total_cmp(&b.0)).unwrap();
    if peor > 0.7 {
        if i < k || i + k >= n { return }
        let (a, b) = p.split_at_mut(i);
        parte(a, minimo, o);
        parte(b, minimo, o);
        return;
    }
    // Sin huecos grandes: dos trozos alineados pueden ser de cosas distintas.
    if p.windows(2).any(|q| (q[1] - q[0]).dot(d) > 0.15 * (t1 - t0) + 4.0) || (n as f32) < 0.7 * (t1 - t0) { return }
    o.push(Segmento { a: c + d * t0, b: c + d * t1 });
}

/// Punto del plano de la esfera que enseña `u`: al revés que `f`. Por Newton desde `q`, con pasos que siempre acercan.
pub fn invierte(f: &dyn Fn(Vec2) -> Option<Vec2>, u: Vec2, mut q: Vec2) -> Option<Vec2> {
    const E: f32 = 1e-3;
    let mut r = u - f(q)?;
    for _ in 0..40 {
        if r.length() < 2e-4 { return Some(q) }
        let v = u - r;
        let (x, y) = ((f(q + Vec2::X * E)? - v) / E, (f(q + Vec2::Y * E)? - v) / E);
        let det = x.x * y.y - x.y * y.x;
        // Donde se pliega, hacia donde baja.
        let p = if det.abs() > 1e-3 { Vec2::new((r.x * y.y - r.y * y.x) / det, (r.y * x.x - r.x * x.y) / det) } else { Vec2::new(x.dot(r), y.dot(r)) }.clamp_length_max(0.1);
        let mut t = 1.0;
        loop {
            if let Some(n) = f(q + p * t).map(|v| u - v) && n.length() < r.length() * (1.0 - 0.1 * t) { (q, r) = (q + p * t, n); break }
            t *= 0.5;
            if t < 0.01 { return None }
        }
    }
    None
}

/// Cuánto se comba un segmento ya colocado: largo y flecha (lo que más se aparta de su recta), en radianes vistos desde el centro. `q`: puntos seguidos.
pub fn flecha(q: &[Vec2]) -> Option<(f32, f32)> {
    if q.len() < 5 { return None }
    let (c, d) = recta(q);
    // Una recta vista desde un punto está en un plano que pasa por él.
    let plano = c.extend(1.0).cross(d.extend(0.0)).normalize();
    let peor = q.iter().map(|q| q.extend(1.0).normalize().dot(plano).abs()).fold(0.0f32, f32::max);
    Some((q[0].extend(1.0).angle_between(q[q.len() - 1].extend(1.0)), peor))
}

// ───────────────────────────── Lámina ─────────────────────────────

/// Deformación suave de un plano en otro: rejilla de pesos de una superficie B-spline cúbica.
#[derive(Clone, Debug, Default)]
pub struct Lamina { q0: Vec2, paso: f32, nx: usize, ny: usize, c: Vec<Vec2> }

/// Un dato: el punto `q` enseña `u`, y cuánto cuenta.
#[derive(Clone, Copy, Debug)]
pub struct Dato { pub q: Vec2, pub u: Vec2, pub w: f32 }

#[derive(Clone, Copy, Debug)]
pub struct Rigidez {
    /// Contra doblarse, respecto a los datos.
    pub suave: f32,
    /// De cada tramo de una recta, respecto a los datos.
    pub recta: f32,
    /// Diferencia con la medida que ya no se cree (radianes).
    pub creible: f32,
}

#[inline]
fn pesos(t: f32) -> [f32; 4] {
    let (t2, t3) = (t * t, t * t * t);
    [(1.0 - 3.0 * t + 3.0 * t2 - t3) / 6.0, (4.0 - 6.0 * t2 + 3.0 * t3) / 6.0, (1.0 + 3.0 * t + 3.0 * t2 - 3.0 * t3) / 6.0, t3 / 6.0]
}

/// Lo que se cruza cada nodo con los de alrededor (7×7).
const V: usize = 49;

/// Sistema simétrico de dos incógnitas por nodo.
#[derive(Clone)]
struct Sistema { xx: Vec<[f32; V]>, xy: Vec<[f32; V]>, yy: Vec<[f32; V]>, b: Vec<Vec2> }

impl Lamina {
    #[inline]
    fn donde(&self, q: Vec2) -> Option<(usize, [f32; 4], [f32; 4])> {
        let p = (q - self.q0) / self.paso;
        if !(p.x >= 1.0 && p.y >= 1.0 && p.x < self.nx as f32 - 2.0 && p.y < self.ny as f32 - 2.0) { return None }
        let (i, j) = (p.x as usize, p.y as usize);
        Some(((j - 1) * self.nx + i - 1, pesos(p.x - i as f32), pesos(p.y - j as f32)))
    }
    #[inline]
    pub fn mira(&self, q: Vec2) -> Option<Vec2> {
        let (n, wx, wy) = self.donde(q)?;
        let mut o = Vec2::ZERO;
        for (j, wy) in wy.iter().enumerate() { let f = &self.c[n + j * self.nx..][..4]; o += (f[0] * wx[0] + f[1] * wx[1] + f[2] * wx[2] + f[3] * wx[3]) * *wy }
        Some(o)
    }

    /// Lámina que abarca `lo`–`hi`, sin deformar.
    fn plana(lo: Vec2, hi: Vec2, paso: f32) -> Self {
        let q0 = lo - 2.0 * paso;
        let (nx, ny) = (((hi.x - q0.x) / paso).ceil() as usize + 4, ((hi.y - q0.y) / paso).ceil() as usize + 4);
        Self { q0, paso, nx, ny, c: (0..nx * ny).map(|i| q0 + Vec2::new((i % nx) as f32, (i / nx) as f32) * paso).collect() }
    }

    fn vacio(&self) -> Sistema { let n = self.c.len(); Sistema { xx: vec![[0.0; V]; n], xy: vec![[0.0; V]; n], yy: vec![[0.0; V]; n], b: vec![Vec2::ZERO; n] } }

    /// `q` enseña `u`.
    fn punto(&self, s: &mut Sistema, q: Vec2, u: Vec2, w: f32) {
        let Some((n, wx, wy)) = self.donde(q) else { return };
        for a in 0..16 {
            let (i, ba) = (n + a / 4 * self.nx + a % 4, wx[a % 4] * wy[a / 4] * w);
            s.b[i] += u * ba;
            for b in 0..16 {
                let v = (b / 4 + 3 - a / 4) * 7 + b % 4 + 3 - a % 4;
                let e = ba * wx[b % 4] * wy[b / 4];
                s.xx[i][v] += e;
                s.yy[i][v] += e;
            }
        }
    }

    /// Lo que enseña `q` está en la recta de normal `n` a distancia `d` del origen.
    fn en_recta(&self, s: &mut Sistema, q: Vec2, n: Vec2, d: f32, w: f32) {
        let Some((k, wx, wy)) = self.donde(q) else { return };
        for a in 0..16 {
            let (i, ba) = (k + a / 4 * self.nx + a % 4, wx[a % 4] * wy[a / 4] * w);
            s.b[i] += n * (d * ba);
            for b in 0..16 {
                let v = (b / 4 + 3 - a / 4) * 7 + b % 4 + 3 - a % 4;
                let e = ba * wx[b % 4] * wy[b / 4];
                s.xx[i][v] += e * n.x * n.x;
                s.xy[i][v] += e * n.x * n.y;
                s.yy[i][v] += e * n.y * n.y;
            }
        }
    }

    /// Contra doblarse: segundas diferencias a lo ancho, a lo alto y cruzadas.
    fn rigida(&self, s: &mut Sistema, w: f32) {
        let mut pon = |k: &[(usize, usize, f32)], w: f32| for a in k { for b in k {
            let v = (b.1 + 3 - a.1) * 7 + b.0 + 3 - a.0;
            let i = a.1 * self.nx + a.0;
            s.xx[i][v] += w * a.2 * b.2;
            s.yy[i][v] += w * a.2 * b.2;
        } };
        for y in 0..self.ny { for x in 0..self.nx {
            if x + 2 < self.nx { pon(&[(x, y, 1.0), (x + 1, y, -2.0), (x + 2, y, 1.0)], w) }
            if y + 2 < self.ny { pon(&[(x, y, 1.0), (x, y + 1, -2.0), (x, y + 2, 1.0)], w) }
            if x + 1 < self.nx && y + 1 < self.ny { pon(&[(x, y, 1.0), (x + 1, y, -1.0), (x, y + 1, -1.0), (x + 1, y + 1, 1.0)], 2.0 * w) }
        } }
    }

    fn por(&self, s: &Sistema, p: &[Vec2], o: &mut [Vec2]) {
        for (i, o) in o.iter_mut().enumerate() {
            let (x, y) = ((i % self.nx) as isize, (i / self.nx) as isize);
            let mut r = p[i] * 1e-5;
            for b in 0..7isize {
                let yy = y + b - 3;
                if yy < 0 || yy >= self.ny as isize { continue }
                for a in 0..7isize {
                    let xx = x + a - 3;
                    if xx < 0 || xx >= self.nx as isize { continue }
                    let (v, q) = ((b * 7 + a) as usize, p[(yy * self.nx as isize + xx) as usize]);
                    r += Vec2::new(s.xx[i][v] * q.x + s.xy[i][v] * q.y, s.xy[i][v] * q.x + s.yy[i][v] * q.y);
                }
            }
            *o = r;
        }
    }

    /// Gradiente conjugado desde lo que hay.
    fn resuelve(&mut self, s: &Sistema, vueltas: usize) {
        let n = self.c.len();
        let mut ap = vec![Vec2::ZERO; n];
        self.por(s, &self.c, &mut ap);
        let mut r: Vec<Vec2> = (0..n).map(|i| s.b[i] + self.c[i] * 1e-5 - ap[i]).collect();
        let m: Vec<Vec2> = (0..n).map(|i| Vec2::new(1.0 / (s.xx[i][24] + 1e-5), 1.0 / (s.yy[i][24] + 1e-5))).collect();
        let mut z: Vec<Vec2> = r.iter().zip(&m).map(|(r, m)| *r * *m).collect();
        let mut p = z.clone();
        let punto = |a: &[Vec2], b: &[Vec2]| a.iter().zip(b).map(|(a, b)| a.dot(*b) as f64).sum::<f64>();
        let mut rz = punto(&r, &z);
        let fin = rz * 1e-9;
        for _ in 0..vueltas {
            if rz <= fin || rz <= 0.0 { break }
            self.por(s, &p, &mut ap);
            let a = (rz / punto(&p, &ap).max(1e-30)) as f32;
            for i in 0..n { self.c[i] += p[i] * a; r[i] -= ap[i] * a; z[i] = r[i] * m[i] }
            let nuevo = punto(&r, &z);
            let b = (nuevo / rz) as f32;
            rz = nuevo;
            for i in 0..n { p[i] = z[i] + p[i] * b }
        }
    }
}

/// Lámina de una foto, con lo que hace falta para volver a ajustarla.
#[derive(Clone, Default)]
pub struct Ajuste {
    pub lamina: Lamina,
    base: Option<Box<Sistema>>,
    /// Segmentos rectos, en el plano de la foto.
    rectas: Vec<(Vec2, Vec2)>,
    /// Peso de un dato corriente en un nodo.
    unidad: f32,
    r: Option<Rigidez>,
}

impl Ajuste {
    /// `paso`: separación de los nodos (radianes, más o menos).
    pub fn nuevo(datos: &[Dato], rectas: Vec<(Vec2, Vec2)>, paso: f32, r: Rigidez) -> Option<Self> {
        if datos.len() < 40 { return None }
        let (lo, hi) = datos.iter().fold((Vec2::INFINITY, Vec2::NEG_INFINITY), |m, d| (m.0.min(d.q), m.1.max(d.q)));
        let mut l = Lamina::plana(lo - 0.12, hi + 0.12, paso);
        // Se parte de correr todo lo mismo.
        let medio = datos.iter().map(|d| d.u - d.q).sum::<Vec2>() / datos.len() as f32;
        l.c.iter_mut().for_each(|c| *c += medio);
        let unidad = datos.len() as f32 * paso * paso / ((hi - lo).x * (hi - lo).y).max(paso * paso);
        let mut a = Self { lamina: l, base: None, rectas, unidad, r: Some(r) };
        // Primero sin rectas ni desconfianza; luego, cada vez más exigente.
        for (k, c) in [f32::INFINITY, 4.0, 2.0, 1.0, 1.0].into_iter().enumerate() {
            let mut s = a.lamina.vacio();
            a.lamina.rigida(&mut s, r.suave * unidad);
            for d in datos {
                let e = a.lamina.mira(d.q).map_or(0.0, |u| (u - d.u).length()) / (c * r.creible);
                a.lamina.punto(&mut s, d.q, d.u, d.w / (1.0 + e * e).powi(2));
            }
            a.base = Some(Box::new(s));
            a.vuelve(&[], if k == 0 { 0 } else { 1 });
        }
        Some(a)
    }

    /// Resuelve otra vez con `mas` datos (costuras), atendiendo a las rectas `veces` veces: la recta en que ha de quedar cada segmento sale de cómo
    /// está ahora.
    pub fn vuelve(&mut self, mas: &[Dato], veces: usize) {
        let Some(base) = &self.base else { return };
        let r = self.r.unwrap();
        let mut b = (**base).clone();
        for d in mas { self.lamina.punto(&mut b, d.q, d.u, d.w * self.unidad) }
        if veces == 0 { return self.lamina.resuelve(&b, 60) }
        for _ in 0..veces {
            let mut s = b.clone();
            for &(ua, ub) in &self.rectas {
                let l = &self.lamina;
                let f = |q: Vec2| l.mira(q);
                let n = ((ub - ua).length() / (0.5 * l.paso)).ceil().max(3.0) as usize;
                let mut q: Vec<Vec2> = Vec::with_capacity(n + 1);
                for i in 0..=n {
                    let u = ua.lerp(ub, i as f32 / n as f32);
                    if let Some(p) = invierte(&f, u, q.last().copied().unwrap_or(u)).or_else(|| invierte(&f, u, u)) { q.push(p) }
                }
                if q.len() < 4 { continue }
                let (c, d) = recta(&q);
                let normal = (ub - ua).normalize().perp();
                let w = r.recta * self.unidad;
                for p in &q { self.lamina.en_recta(&mut s, c + d * (*p - c).dot(d), normal, normal.dot(ua), w) }
            }
            self.lamina.resuelve(&s, 60);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn encuentra_los_lados_de_un_rectangulo_girado_y_no_un_circulo() {
        let (w, h) = (200, 160);
        let (c, s) = (0.3f32.cos(), 0.3f32.sin());
        let v: Vec<f32> = (0..w * h).map(|i| {
            let p = Vec2::new((i % w) as f32 + 0.5 - 70.0, (i / w) as f32 + 0.5 - 80.0);
            let q = Vec2::new(p.x * c + p.y * s, p.y * c - p.x * s);
            let borde = (40.0 - q.x.abs()).min(30.0 - q.y.abs());
            let circulo = 18.0 - (p - Vec2::new(95.0, 0.0)).length();
            60.0 + 120.0 * borde.max(circulo).clamp(-0.5, 0.5)
        }).collect();
        let o = segmentos(&v, w, h, 30.0);
        assert_eq!(o.len(), 4, "{o:?}");
        for t in &o {
            let d = (t.b - t.a).normalize();
            let e = d.dot(Vec2::new(c, s)).abs();
            assert!(e > 0.999 || e < 0.04, "{t:?}");
        }
    }

    #[test]
    fn la_lamina_sigue_la_distancia_y_deja_recto_lo_recto() {
        // Un plano cercano visto desde 20 cm al lado, con un bulto falso en la distancia.
        let mapa = |q: Vec2| { let z = 0.7 + 0.2 * q.x; let p = q.extend(1.0) * z / (1.0 - 0.0 * q.y) - glam::Vec3::new(0.2, 0.0, 0.0); Vec2::new(p.x / p.z, p.y / p.z) };
        let datos: Vec<Dato> = (0..60 * 60).map(|i| {
            let q = Vec2::new((i % 60) as f32, (i / 60) as f32) / 60.0 * 1.2 - 0.6;
            let bulto = 0.03 * (-(q - Vec2::new(0.1, 0.0)).length_squared() / 0.01).exp();
            Dato { q, u: mapa(q) + Vec2::new(bulto, 0.0), w: 1.0 }
        }).collect();
        // El canto pasa por el bulto.
        let (qa, qb) = (Vec2::new(0.1, -0.4), Vec2::new(0.1, 0.4));
        let r = Rigidez { suave: 0.3, recta: 30.0, creible: 0.05 };
        let mide = |rectas: Vec<(Vec2, Vec2)>| {
            let a = Ajuste::nuevo(&datos, rectas, 0.06, r).unwrap();
            let f = |q: Vec2| a.lamina.mira(q);
            let q: Vec<Vec2> = (0..=40).map(|i| invierte(&f, mapa(qa).lerp(mapa(qb), i as f32 / 40.0), qa.lerp(qb, i as f32 / 40.0)).unwrap()).collect();
            flecha(&q).unwrap().1
        };
        let (sin, con) = (mide(Vec::new()), mide(vec![(mapa(qa), mapa(qb))]));
        assert!(sin > 0.005 && con < 0.15 * sin, "{sin} {con}");
    }
}
