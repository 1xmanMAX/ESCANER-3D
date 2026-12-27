//! Imágenes en gris a varias escalas, esquinas y encaje de un parche en otra foto.

use crate::camera::Intrinsics;
use glam::{Mat2, Vec2, Vec3};

pub struct Nivel {
    pub w: usize,
    pub h: usize,
    pub d: Vec<u8>,
}

impl Nivel {
    /// Interpolado; (0,0) es el centro del primer píxel. Fuera, `None`.
    #[inline]
    fn en(&self, p: Vec2) -> Option<f32> {
        if !(p.x >= 0.0 && p.y >= 0.0 && p.x < self.w as f32 - 1.0 && p.y < self.h as f32 - 1.0) {
            return None;
        }
        let (x, y) = (p.x as usize, p.y as usize);
        let (a, b) = (p.x - x as f32, p.y - y as f32);
        let i = y * self.w + x;
        let v = |k: usize| self.d[k] as f32;
        Some((1.0 - b) * ((1.0 - a) * v(i) + a * v(i + 1)) + b * ((1.0 - a) * v(i + self.w) + a * v(i + self.w + 1)))
    }
}

/// Cada nivel, la mitad del anterior. Los píxeles van con el centro del primero en (0,5; 0,5), como en `Intrinsics`.
pub struct Piramide {
    pub k: Intrinsics,
    pub n: Vec<Nivel>,
}

pub const NIVELES: usize = 4;
/// Lo mínimo que ha de marcarse una esquina.
const ESQUINA: f32 = 300.0;
/// Medio lado del parche.
const R: i32 = 4;
const LADO: usize = 2 * R as usize;

impl Piramide {
    pub fn nueva(gris: &[u8], w: usize, h: usize, paso: usize, k: Intrinsics) -> Self {
        let mut n = vec![Nivel { w, h, d: (0..h).flat_map(|y| gris[y * paso..y * paso + w].iter().copied()).collect() }];
        for l in 1..NIVELES {
            let a = &n[l - 1];
            let (w, h) = (a.w / 2, a.h / 2);
            let mut d = vec![0u8; w * h];
            for (y, fila) in d.chunks_exact_mut(w).enumerate() {
                let (s, t) = (&a.d[2 * y * a.w..][..a.w], &a.d[(2 * y + 1) * a.w..][..a.w]);
                for (x, o) in fila.iter_mut().enumerate() {
                    *o = ((s[2 * x] as u16 + s[2 * x + 1] as u16 + t[2 * x] as u16 + t[2 * x + 1] as u16 + 2) / 4) as u8;
                }
            }
            n.push(Nivel { w, h, d });
        }
        Self { k, n }
    }

    pub fn dentro(&self, p: Vec2, margen: f32) -> bool {
        p.x > margen && p.y > margen && p.x < self.n[0].w as f32 - margen && p.y < self.n[0].h as f32 - margen
    }

    /// Esquinas (menor valor propio del tensor de estructura), la mejor de cada celda de `celda` px que `libre` admita, de más a menos marcada.
    pub fn esquinas(&self, celda: usize, libre: &dyn Fn(Vec2) -> bool) -> Vec<Vec2> {
        let a = &self.n[1];
        let (w, h, c) = (a.w, a.h, celda / 2);
        let g = |x: usize, y: usize| {
            let v = |x: usize, y: usize| a.d[y * w + x] as f32;
            (v(x + 1, y) - v(x - 1, y), v(x, y + 1) - v(x, y - 1))
        };
        // Tensor sumado en 5×5 por filas y columnas.
        let mut t = vec![[0f32; 3]; w * h];
        for y in 1..h - 1 {
            for x in 1..w - 1 {
                let (gx, gy) = g(x, y);
                t[y * w + x] = [gx * gx, gx * gy, gy * gy];
            }
        }
        let suma = |t: &[[f32; 3]], paso: usize| -> Vec<[f32; 3]> {
            (0..w * h).map(|i| {
                if i < 2 * paso || i + 2 * paso >= w * h { return [0.0; 3] }
                std::array::from_fn(|k| t[i - 2 * paso][k] + t[i - paso][k] + t[i][k] + t[i + paso][k] + t[i + 2 * paso][k])
            }).collect()
        };
        let t = suma(&suma(&t, 1), w);
        let mut out: Vec<(f32, Vec2)> = vec![];
        for cy in 0..h / c {
            for cx in 0..w / c {
                let mut mejor = (ESQUINA, Vec2::ZERO);
                for y in (cy * c).max(8)..((cy + 1) * c).min(h - 8) {
                    for x in (cx * c).max(8)..((cx + 1) * c).min(w - 8) {
                        let [xx, xy, yy] = t[y * w + x];
                        let m = 0.5 * (xx + yy - ((xx - yy).powi(2) + 4.0 * xy * xy).sqrt());
                        if m > mejor.0 {
                            let p = Vec2::new(2.0 * x as f32 + 1.0, 2.0 * y as f32 + 1.0);
                            if libre(p) { mejor = (m, p) }
                        }
                    }
                }
                if mejor.0 > ESQUINA { out.push(mejor) }
            }
        }
        out.sort_by(|a, b| b.0.total_cmp(&a.0));
        out.into_iter().map(|x| x.1).collect()
    }
}

/// Busca en `foto`, cerca de `p`, el parche de `modelo` centrado en `q`. `a`: cuánto se mueve en `foto` un píxel de `modelo`.
/// Devuelve dónde y cuánto se parece (−1 a 1).
///
/// Encaje inverso (Baker y Matthews, «Lucas-Kanade 20 Years On», IJCV 2004) solo de posición y brillo, con el parche ya deformado, como SVO (Forster et al., ICRA 2014).
pub fn encaja(modelo: &Piramide, q: Vec2, foto: &Piramide, p: Vec2, a: Mat2) -> Option<(Vec2, f32)> {
    let det = a.determinant();
    if !(0.1..10.0).contains(&det.abs()) {
        return None;
    }
    let atras = a.inverse();
    let mut p = p;
    let mut parecido = 0.0;
    for l in (0..3).rev() {
        let e = (1 << l) as f32;
        let f = &foto.n[l];
        // En el modelo, el nivel cuyo píxel mida lo más parecido.
        let lm = ((l as f32 - 0.5 * det.abs().log2()).round().max(0.0) as usize).min(NIVELES - 1);
        let (m, em) = (&modelo.n[lm], (1 << lm) as f32);
        const B: usize = LADO + 2;
        let mut t = [0f32; B * B];
        for (i, t) in t.iter_mut().enumerate() {
            let d = Vec2::new((i % B) as f32 - R as f32 - 0.5, (i / B) as f32 - R as f32 - 0.5);
            *t = m.en((q + atras * (d * e)) / em - 0.5)?;
        }
        let mut g = [[0f32; 2]; LADO * LADO];
        let mut c = [0f32; LADO * LADO];
        for i in 0..LADO * LADO {
            let j = (i / LADO + 1) * B + i % LADO + 1;
            g[i] = [0.5 * (t[j + 1] - t[j - 1]), 0.5 * (t[j + B] - t[j - B])];
            c[i] = t[j];
        }
        let n = (LADO * LADO) as f32;
        let mc = c.iter().sum::<f32>() / n;
        let sc = (c.iter().map(|x| (x - mc).powi(2)).sum::<f32>() / n).sqrt();
        if sc < 3.0 {
            if l == 0 { return None }
            continue;
        }
        let mg = g.iter().fold([0f32; 2], |a, g| [a[0] + g[0] / n, a[1] + g[1] / n]);
        let h = g.iter().fold([0f32; 3], |h, g| {
            let (x, y) = (g[0] - mg[0], g[1] - mg[1]);
            [h[0] + x * x, h[1] + x * y, h[2] + y * y]
        });
        let dh = h[0] * h[2] - h[1] * h[1];
        if dh < 1e-3 * (h[0] + h[2]).powi(2) {
            if l == 0 { return None }
            continue;
        }
        let ini = p;
        for _ in 0..10 {
            let mut v = [0f32; LADO * LADO];
            let base = p / e - 0.5;
            for (i, v) in v.iter_mut().enumerate() {
                *v = f.en(base + Vec2::new((i % LADO) as f32 - R as f32 + 0.5, (i / LADO) as f32 - R as f32 + 0.5))?;
            }
            let mv = v.iter().sum::<f32>() / n;
            let sv = (v.iter().map(|x| (x - mv).powi(2)).sum::<f32>() / n).sqrt().max(1.0);
            parecido = v.iter().zip(&c).map(|(a, b)| (a - mv) * (b - mc)).sum::<f32>() / (n * sv * sc);
            let gan = (sc / sv).clamp(0.5, 2.0);
            let (mut bx, mut by) = (0.0, 0.0);
            for i in 0..LADO * LADO {
                let r = (v[i] - mv) * gan - (c[i] - mc);
                bx += r * g[i][0];
                by += r * g[i][1];
            }
            let d = Vec2::new(h[2] * bx - h[1] * by, h[0] * by - h[1] * bx) / dh;
            p -= d * e;
            if (p - ini).length() > 5.0 * e { return None }
            if d.length_squared() < 4e-4 { break }
        }
    }
    (parecido > 0.75).then_some((p, parecido))
}

/// Lo que la lente se aparta de los intrínsecos: escala de la focal y distorsión radial (Brown), en radios de la imagen a distancia 1. Todo ceros = nada.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Lente {
    pub f: f32,
    pub k1: f32,
    pub k2: f32,
}

impl Lente {
    pub fn ve(&self, k: &Intrinsics, p: Vec3) -> Option<(f32, f32)> {
        self.ve_y_como(k, p).map(|x| (x.0.x, x.0.y))
    }

    /// Dónde se ve `p` (ejes de la cámara) y cuánto cambian las dos coordenadas al moverlo.
    pub fn ve_y_como(&self, k: &Intrinsics, p: Vec3) -> Option<(Vec2, Vec3, Vec3)> {
        if p.z < 0.05 { return None }
        let (x, y) = (p.x / p.z, p.y / p.z);
        let r = x * x + y * y;
        // Donde el polinomio deja de crecer, la lente ya no es eso.
        if r > 4.0 || 1.0 + r * (3.0 * self.k1 + 5.0 * r * self.k2) < 0.15 { return None }
        let d = 1.0 + r * (self.k1 + r * self.k2);
        let e = 2.0 * (self.k1 + 2.0 * r * self.k2);
        let (fx, fy) = (k.fx * (1.0 + self.f), k.fy * (1.0 + self.f));
        let (a, b, c) = (d + x * x * e, x * y * e, d + y * y * e);
        Some((
            Vec2::new(fx * x * d + k.cx, fy * y * d + k.cy),
            Vec3::new(a, b, -(a * x + b * y)) * (fx / p.z),
            Vec3::new(b, c, -(b * x + c * y)) * (fy / p.z),
        ))
    }

    /// Rayo de un píxel, a distancia 1 a lo largo del eje. En las esquinas a las que no llega el polinomio no vale: `ve` no devuelve el mismo píxel.
    pub fn rayo(&self, k: &Intrinsics, u: f32, v: f32) -> Vec3 {
        let (x0, y0) = ((u - k.cx) / (k.fx * (1.0 + self.f)), (v - k.cy) / (k.fy * (1.0 + self.f)));
        // El radio sin distorsión, por Newton; donde el polinomio deja de crecer ya no vale, y se queda ahí.
        let q = x0.hypot(y0);
        let mut r = q;
        for _ in 0..8 {
            let r2 = r * r;
            let e = r * (1.0 + r2 * (self.k1 + r2 * self.k2)) - q;
            r = (r - e / (1.0 + r2 * (3.0 * self.k1 + 5.0 * r2 * self.k2)).max(0.2)).clamp(0.0, 2.0);
        }
        let g = if q > 1e-6 { r / q } else { 1.0 };
        let (x, y) = (x0 * g, y0 * g);
        Vec3::new(x, y, 1.0)
    }
}
