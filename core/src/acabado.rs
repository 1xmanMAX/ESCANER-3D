//! Acabado de precisión: con el escaneo terminado y las poses ya ajustadas, afina la malla con las fotos.
//!
//! Cada vértice busca, a lo largo de su normal, el sitio donde las fotos que lo ven coinciden (parches sobre el plano local y
//! correlación normalizada, como en PMVS). De la curvatura del coste sale cuánto fiarse. Después se reparte entre vecinos con el
//! LiDAR como ancla: donde no hay dibujo la medida no pesa y el vértice se queda donde estaba.
//!
//! La incertidumbre por la curvatura y el consenso a 3σ siguen a DMap (arXiv 2612.35478, ec. 3 y 5), sin su código ni su red.

use crate::atlas::rasteriza;
use crate::camera::Intrinsics;
use crate::colmap::read_photos;
use crate::mesh::Mesh;
use crate::textura::lee_jpeg;
use glam::{Mat4, Vec2, Vec3};
use rayon::prelude::*;
use std::path::Path;

/// Foto en gris con su pose.
pub struct Vista {
    pub w: usize,
    pub h: usize,
    pub gris: Vec<u8>,
    pub k: Intrinsics,
    pub cam_a_mundo: Mat4,
}

#[derive(Clone, Copy, Debug)]
pub struct Parametros {
    /// Búsqueda a cada lado de la superficie (m) en la primera vuelta.
    pub alcance: f32,
    /// Cuánto se aparta de verdad la malla del LiDAR (m, σ): lo que ancla donde las fotos no dicen nada.
    pub sigma_lidar: f32,
    /// Diferencia creíble entre vértices vecinos (m, σ).
    pub sigma_suave: f32,
    /// Fotos vecinas por vértice, además de la de referencia.
    pub vecinas: usize,
    /// Correlación mínima para creer una coincidencia.
    pub ncc_min: f32,
    /// Parte de las fotos que, cada una por su cuenta, deben señalar el mismo sitio (0 = no se mira).
    pub consenso: f32,
    /// Parte de los vértices de alrededor (a dos aristas) que deben haber medido algo parecido. En una zona lisa las coincidencias
    /// casuales salen sueltas.
    pub apoyo: f32,
    /// Cuántas veces el ruido medido en cada foto (σ, en niveles de gris) debe superar el dibujo para contar.
    pub ruido: f32,
    pub vueltas: usize,
    /// Lado del parche en muestras (impar, hasta 15).
    pub lado: usize,
}

impl Default for Parametros {
    fn default() -> Self {
        Self { alcance: 0.012, sigma_lidar: 0.003, sigma_suave: 0.0008, vecinas: 5, ncc_min: 0.4, consenso: 0.6, apoyo: 0.25, ruido: 1.0, vueltas: 2, lado: 7 }
    }
}

#[derive(Clone, Copy, Debug, Default)]
pub struct Informe {
    pub fotos: usize,
    /// Parte de los vértices con una medida de las fotos en la última vuelta.
    pub medidos: f32,
    /// Movimiento medio y σ mediana de lo medido (m).
    pub movido: f32,
    pub sigma: f32,
}

/// Fotos de un dataset de la app (`images/` y `sparse/0/`), en gris y reducidas a lo que usa `acaba`.
pub fn lee_vistas(dataset: &Path) -> Result<Vec<Vista>, String> {
    lee_vistas_a(dataset, FINO)
}

pub(crate) fn lee_vistas_a(dataset: &Path, lado: usize) -> Result<Vec<Vista>, String> {
    read_photos(dataset)?.par_iter().map(|p| lee_vista(dataset, p, lado)).collect()
}

pub(crate) fn lee_vista(dataset: &Path, p: &crate::colmap::Photo, lado: usize) -> Result<Vista, String> {
    let i = lee_jpeg(&dataset.join("images").join(&p.name))?;
    Ok(vista_de(&i, p.intrinsics.scaled(i.w as f32 / p.width as f32, i.h as f32 / p.height as f32), p.cam_to_world, lado))
}

/// `k`: a la resolución de `i`.
pub(crate) fn vista_de(i: &crate::textura::Imagen, k: Intrinsics, cam_a_mundo: Mat4, lado: usize) -> Vista {
    let gris: Vec<u8> = i.rgb.chunks_exact(3).map(|c| ((c[0] as u32 * 77 + c[1] as u32 * 150 + c[2] as u32 * 29) >> 8) as u8).collect();
    let paso = pasos(i.w, i.h, lado);
    let (gris, w, h) = reduce(&gris, i.w, i.h, paso);
    Vista { w, h, gris, k: k.scaled(1.0 / paso as f32, 1.0 / paso as f32), cam_a_mundo }
}

/// Lado mayor de las fotos en la última vuelta.
const FINO: usize = 1008;

fn pasos(w: usize, h: usize, lado: usize) -> usize {
    (w.max(h) as f32 / lado as f32).round().max(1.0) as usize
}

/// Reduce promediando cuadros de `paso`×`paso`.
fn reduce(g: &[u8], w0: usize, h0: usize, paso: usize) -> (Vec<u8>, usize, usize) {
    let (w, h) = (w0 / paso, h0 / paso);
    let mut out = vec![0u8; w * h];
    for (y, fila) in out.chunks_exact_mut(w).enumerate() {
        for (x, o) in fila.iter_mut().enumerate() {
            let s: u32 = (0..paso * paso).map(|i| g[(y * paso + i / paso) * w0 + x * paso + i % paso] as u32).sum();
            *o = ((s + (paso * paso / 2) as u32) / (paso * paso) as u32) as u8;
        }
    }
    (out, w, h)
}

/// Una vista a una escala, con su mapa de profundidad de la malla.
pub struct Nivel {
    pub(crate) w: usize,
    pub(crate) h: usize,
    pub(crate) gris: Vec<u8>,
    /// σ del ruido, en niveles de gris.
    pub(crate) ruido: f32,
    pub(crate) k: Intrinsics,
    pub(crate) r: glam::Mat3,
    pub(crate) t: Vec3,
    pub(crate) ojo: Vec3,
    /// z de la malla a media resolución; infinito = nada.
    pub(crate) z: Vec<f32>,
    pub(crate) zw: usize,
    pub(crate) zh: usize,
}

pub(crate) const ZDIV: usize = 2;

impl Nivel {
    pub(crate) fn nuevo(v: &Vista, malla: &Mesh, lado: usize) -> Nivel {
        let paso = pasos(v.w, v.h, lado);
        let (gris, w, h) = reduce(&v.gris, v.w, v.h, paso);
        let ruido = ruido(&gris, w, h);
        let k = v.k.scaled(1.0 / paso as f32, 1.0 / paso as f32);
        let m = v.cam_a_mundo.inverse();
        let mut n = Nivel { w, h, gris, ruido, k, r: glam::Mat3::from_mat4(m), t: m.w_axis.truncate(), ojo: v.cam_a_mundo.w_axis.truncate(), z: vec![], zw: w / ZDIV, zh: h / ZDIV };
        let mut z = vec![f32::INFINITY; n.zw * n.zh];
        let cam: Vec<Vec3> = malla.positions.iter().map(|p| n.r * Vec3::from(*p) + n.t).collect();
        for t in malla.indices.chunks_exact(3) {
            let c = [cam[t[0] as usize], cam[t[1] as usize], cam[t[2] as usize]];
            if c.iter().any(|c| c.z < 0.05) {
                continue;
            }
            let q = c.map(|c| Vec2::new(n.k.fx * c.x / c.z + n.k.cx, n.k.fy * c.y / c.z + n.k.cy) / ZDIV as f32);
            rasteriza(q, n.zw, n.zh, 0.0, |x, y, b| {
                let d = 1.0 / (b.x / c[0].z + b.y / c[1].z + b.z / c[2].z);
                let i = y * n.zw + x;
                z[i] = z[i].min(d);
            });
        }
        n.z = z;
        n
    }

    /// Ancho, alto y profundidad de la malla en cada píxel (infinito = nada).
    pub fn guia(&self) -> (usize, usize, Vec<f32>) {
        let z = (0..self.w * self.h).map(|i| self.z[(i / self.w / ZDIV).min(self.zh - 1) * self.zw + (i % self.w / ZDIV).min(self.zw - 1)]).collect();
        (self.w, self.h, z)
    }

    pub(crate) fn proyecta(&self, p: Vec3) -> Option<(Vec2, f32)> {
        let c = self.r * p + self.t;
        (c.z > 0.05).then(|| (Vec2::new(self.k.fx * c.x / c.z + self.k.cx, self.k.fy * c.y / c.z + self.k.cy), c.z))
    }

    /// ¿Se ve `p` sin nada delante, y sin un salto a menos de `margen` píxeles?
    fn ve(&self, p: Vec3, margen: f32, holgura: f32) -> bool {
        let Some((q, z)) = self.proyecta(p) else { return false };
        if q.x < margen || q.y < margen || q.x > self.w as f32 - margen || q.y > self.h as f32 - margen {
            return false;
        }
        [(0.0, 0.0), (1.0, 0.0), (-1.0, 0.0), (0.0, 1.0), (0.0, -1.0)].iter().all(|(dx, dy)| {
            let (x, y) = (((q.x + dx * margen) / ZDIV as f32) as usize, ((q.y + dy * margen) / ZDIV as f32) as usize);
            let d = self.z[y.min(self.zh - 1) * self.zw + x.min(self.zw - 1)];
            // Algo claramente delante tapa el parche. Lo de detrás lo tapa el propio parche, y solo estropea su borde.
            d > z - holgura
        })
    }

    #[inline]
    pub(crate) fn lee(&self, q: Vec2) -> Option<f32> {
        let (x, y) = (q.x - 0.5, q.y - 0.5);
        if !(x >= 0.0 && y >= 0.0 && x < (self.w - 1) as f32 && y < (self.h - 1) as f32) {
            return None;
        }
        let (u, v) = (x as usize, y as usize);
        let (a, b) = (x - u as f32, y - v as f32);
        let i = v * self.w + u;
        let g = |i: usize| self.gris[i] as f32;
        Some((g(i) * (1.0 - a) + g(i + 1) * a) * (1.0 - b) + (g(i + self.w) * (1.0 - a) + g(i + self.w + 1) * a) * b)
    }
}

/// σ del ruido de la foto: lo que queda, en sus zonas más lisas, al quitar la pendiente local (Immerkær, 1996). Nunca menos de 1:
/// el redondeo a 8 bits y el JPEG también cuentan.
pub(crate) fn ruido(g: &[u8], w: usize, h: usize) -> f32 {
    const B: usize = 16;
    let mut s: Vec<f32> = (0..(w / B) * (h / B))
        .map(|b| {
            let (x0, y0) = (b % (w / B) * B, b / (w / B) * B);
            let mut t = 0.0;
            for y in y0 + 1..y0 + B - 1 {
                for x in x0 + 1..x0 + B - 1 {
                    let i = y * w + x;
                    let f = |i: usize| g[i] as f32;
                    let l = f(i - w - 1) + f(i - w + 1) + f(i + w - 1) + f(i + w + 1) - 2.0 * (f(i - 1) + f(i + 1) + f(i - w) + f(i + w)) + 4.0 * f(i);
                    t += l * l;
                }
            }
            (t / ((B - 2) * (B - 2)) as f32).sqrt() / 6.0
        })
        .collect();
    let k = s.len() / 5;
    if s.is_empty() { 1.0 } else { s.select_nth_unstable_by(k, f32::total_cmp).1.max(1.0) }
}

/// Muestras del parche más grande.
const MAX: usize = 15 * 15;

/// Parche sin media y su varianza. `None` si se sale o está quemado (un brillo no es dibujo).
fn parche(v: &Nivel, p: Vec3, a: Vec3, b: Vec3, lado: usize) -> Option<([f32; MAX], f32)> {
    let n = lado * lado;
    let mut g = [0f32; MAX];
    let mut quemados = 0;
    // El parche es pequeño: basta proyectar tres puntos y una transformación afín.
    let (o, _) = v.proyecta(p)?;
    let (qa, qb) = (v.proyecta(p + a)?.0 - o, v.proyecta(p + b)?.0 - o);
    let c = (lado / 2) as f32;
    for (i, g) in g[..n].iter_mut().enumerate() {
        *g = v.lee(o + qa * ((i % lado) as f32 - c) / c + qb * ((i / lado) as f32 - c) / c)?;
        quemados += usize::from(*g > 250.0);
    }
    if quemados > n / 8 {
        return None;
    }
    let m = g[..n].iter().sum::<f32>() / n as f32;
    g[..n].iter_mut().for_each(|x| *x -= m);
    let s = g[..n].iter().map(|x| x * x).sum::<f32>() / n as f32;
    Some((g, s))
}

/// Desplazamiento por la normal y su σ.
#[derive(Clone, Copy, Default)]
struct Medida {
    d: f32,
    /// 0 = sin medida.
    sigma: f32,
}

fn mide(vistas: &[Nivel], p: Vec3, n: Vec3, alcance: f32, par: &Parametros) -> Medida {
    const NADA: Medida = Medida { d: 0.0, sigma: 0.0 };
    // Fotos que lo ven, con los píxeles por metro que le dedican.
    let mut ven: Vec<(f32, usize, Vec3)> = vistas
        .iter()
        .enumerate()
        .filter_map(|(i, v)| {
            let rayo = v.ojo - p;
            let (dist, dir) = (rayo.length(), rayo.normalize());
            let cos = dir.dot(n);
            (cos > 0.35 && v.ve(p, 4.0, 0.012)).then(|| (cos * v.k.fx / dist, i, dir))
        })
        .collect();
    if ven.len() < 3 {
        return NADA;
    }
    ven.sort_by(|a, b| b.0.total_cmp(&a.0));
    let (escala, r, dir) = ven[0];
    // Vecinas: paralaje útil (8–45°) y repartidas alrededor, no copias unas de otras.
    let mut otras: Vec<(usize, Vec3, f32)> = Vec::with_capacity(par.vecinas);
    while otras.len() < par.vecinas {
        let nota = |(e, i, d): &(f32, usize, Vec3)| {
            let ang = d.dot(dir).clamp(-1.0, 1.0).acos().to_degrees();
            if *i == r || !(6.0..50.0).contains(&ang) || otras.iter().any(|o| o.0 == *i) {
                return 0.0;
            }
            let lejos = otras.iter().map(|o| o.1.dot(*d).clamp(-1.0, 1.0).acos().to_degrees()).fold(ang, f32::min);
            (lejos / 15.0).min(1.0) * (1.0 - (ang - 22.0).abs() / 60.0) * (e / escala).min(1.0)
        };
        let Some(m) = ven.iter().map(|v| (nota(v), v)).max_by(|a, b| a.0.total_cmp(&b.0)).filter(|m| m.0 > 0.0) else { break };
        otras.push((m.1.1, m.1.2, 0.0));
    }
    if otras.len() < 2 {
        return NADA;
    }
    // Parche en el plano tangente, con una muestra por píxel de la referencia.
    let muestras = par.lado * par.lado;
    let t1 = n.any_orthonormal_vector() * ((par.lado / 2) as f32 / escala.max(1.0));
    let t2 = n.cross(t1);
    // Medio píxel de paralaje por paso en la vecina que más tiene.
    let sen = otras.iter().map(|o| o.1.cross(dir).length()).fold(0.0, f32::max);
    let paso = (0.5 / (escala * sen)).max(alcance / 12.0);
    let m = (alcance / paso).ceil() as i32;
    let total = (2 * m + 1) as usize;
    let eps = |v: usize| (par.ruido * vistas[v].ruido).powi(2);
    // Coste de cada foto con todas las demás, no solo con la de referencia: si esta tiene ruido, no lo estropea todo.
    let quienes: Vec<usize> = std::iter::once(r).chain(otras.iter().map(|o| o.0)).take(8).collect();
    let techo = 0.6f32;
    let mut costes = [[f32::NAN; 32]; 8];
    for i in 0..total.min(32) {
        let q = p + n * ((i as i32 - m) as f32 * paso);
        let mut g = [None; 8];
        for (g, v) in g.iter_mut().zip(&quienes) {
            *g = parche(&vistas[*v], q, t1, t2, par.lado);
        }
        let mut suma = [(0f32, 0); 8];
        for a in 0..quienes.len() {
            let Some((ga, va)) = &g[a] else { continue };
            for b in a + 1..quienes.len() {
                let Some((gb, vb)) = &g[b] else { continue };
                let c = ga[..muestras].iter().zip(&gb[..muestras]).map(|(a, b)| a * b).sum::<f32>() / muestras as f32;
                // Con techo, para que una tapada o con un brillo no mande.
                let c = (1.0 - c / ((va + eps(quienes[a])) * (vb + eps(quienes[b]))).sqrt()).min(techo);
                suma[a] = (suma[a].0 + c, suma[a].1 + 1);
                suma[b] = (suma[b].0 + c, suma[b].1 + 1);
            }
        }
        for (c, (s, k)) in costes.iter_mut().zip(suma) {
            if k >= 2 {
                c[i] = s / k as f32;
            }
        }
    }
    let junto = |i: usize| -> f32 {
        let (mut s, mut k) = (0.0, 0);
        for c in costes.iter().take(quienes.len()) {
            if !c[i].is_nan() {
                s += c[i];
                k += 1;
            }
        }
        if k >= 3 { s / k as f32 } else { f32::NAN }
    };
    let c: Vec<f32> = (0..total.min(32)).map(junto).collect();
    let Some(i) = (0..c.len()).filter(|i| !c[*i].is_nan()).min_by(|a, b| c[*a].total_cmp(&c[*b])) else { return NADA };
    // El mejor en el extremo no es un mínimo.
    if i == 0 || i + 1 >= c.len() || c[i - 1].is_nan() || c[i + 1].is_nan() || c[i] > 1.0 - par.ncc_min {
        return NADA;
    }
    // Ambigüedad: otro mínimo casi igual de bueno lejos de este.
    let otro = (0..c.len()).filter(|k| k.abs_diff(i) > 2 && !c[*k].is_nan()).map(|k| c[k]).fold(f32::MAX, f32::min);
    if otro < c[i] + 0.05 {
        return NADA;
    }
    let curva = c[i - 1] + c[i + 1] - 2.0 * c[i];
    if curva < 1e-4 {
        return NADA;
    }
    let sub = 0.5 * (c[i - 1] - c[i + 1]) / curva;
    let d = ((i as i32 - m) as f32 + sub.clamp(-0.5, 0.5)) * paso;
    // σ² = varianza del ruido / curvatura: el coste es ½·Σ(a−b)² de parches normalizados, con N/2 muestras independientes.
    let vistas_utiles = costes.iter().take(quienes.len()).filter(|k| k[i] < 1.0 - par.ncc_min).count();
    if vistas_utiles < 2 {
        return NADA;
    }
    let h = curva / (paso * paso) * (muestras as f32 / 2.0) * vistas_utiles as f32;
    let s2 = (c[i] + 0.02) / h.max(1e-9);
    let sigma = s2.sqrt();
    // Un brillo se mueve con la cámara: el conjunto puede tener un mínimo que ninguna foto señala por sí sola. Cada una, con su
    // parte de la información, debe quedar a menos de 3σ.
    let margen = (3.0 * sigma * (vistas_utiles as f32).sqrt() / paso).max(1.0);
    let (mut acuerdo, mut validas) = (0, 0);
    for k in costes.iter().take(quienes.len()) {
        if k[i].is_nan() {
            continue;
        }
        validas += 1;
        let suyo = (0..c.len()).filter(|x| !k[*x].is_nan()).min_by(|a, b| k[*a].total_cmp(&k[*b])).unwrap_or(i);
        acuerdo += usize::from(suyo.abs_diff(i) as f32 <= margen);
    }
    if (acuerdo as f32) < par.consenso * validas as f32 {
        return NADA;
    }
    Medida { d, sigma: sigma.clamp(5e-5, 0.02) }
}

/// Vecinos de cada vértice (una arista compartida cuenta dos veces: no importa).
struct Vecinos {
    inicio: Vec<u32>,
    lista: Vec<u32>,
}

impl Vecinos {
    fn nuevo(m: &Mesh) -> Self {
        let mut inicio = vec![0u32; m.positions.len() + 1];
        for t in m.indices.chunks_exact(3) {
            t.iter().for_each(|v| inicio[*v as usize + 1] += 2);
        }
        for i in 1..inicio.len() {
            inicio[i] += inicio[i - 1];
        }
        let mut pon = inicio.clone();
        let mut lista = vec![0u32; m.indices.len() * 2];
        for t in m.indices.chunks_exact(3) {
            for k in 0..3 {
                let v = t[k] as usize;
                lista[pon[v] as usize] = t[(k + 1) % 3];
                lista[pon[v] as usize + 1] = t[(k + 2) % 3];
                pon[v] += 2;
            }
        }
        Self { inicio, lista }
    }
    fn de(&self, i: usize) -> &[u32] {
        &self.lista[self.inicio[i] as usize..self.inicio[i + 1] as usize]
    }
}

/// Quita las medidas que sus vecinas no respaldan.
fn respalda(m: &[Medida], normales: &[Vec3], vec: &Vecinos, par: &Parametros) -> Vec<Medida> {
    (0..m.len())
        .into_par_iter()
        .with_min_len(1024)
        .map_init(Vec::new, |cerca: &mut Vec<u32>, i| {
            if m[i].sigma <= 0.0 || par.apoyo <= 0.0 {
                return m[i];
            }
            cerca.clear();
            for j in vec.de(i) {
                cerca.extend(vec.de(*j as usize));
            }
            cerca.sort_unstable();
            cerca.dedup();
            // Tras un canto hay otra superficie: no opina.
            cerca.retain(|j| *j as usize != i && normales[i].dot(normales[*j as usize]) > 0.7);
            let igual = |j: &&u32| {
                let o = m[**j as usize];
                o.sigma > 0.0 && (o.d - m[i].d).abs() < 3.0 * m[i].sigma.hypot(o.sigma) + 0.0005
            };
            if (cerca.iter().filter(igual).count() as f32) < par.apoyo * cerca.len() as f32 { Medida::default() } else { m[i] }
        })
        .collect()
}

/// Reparte las medidas: fotos (Cauchy sobre su σ), LiDAR (`quedarse` a 0) y suavidad entre vecinos.
fn reparte(m: &[Medida], ya: &[f32], normales: &[Vec3], vec: &Vecinos, par: &Parametros) -> Vec<f32> {
    let (wl, ws) = (par.sigma_lidar.powi(-2), par.sigma_suave.powi(-2));
    let mut d = vec![0f32; m.len()];
    for _ in 0..120 {
        d = (0..m.len())
            .into_par_iter()
            .with_min_len(1024)
            .map(|i| {
                // El ancla es la malla de partida: cuenta lo movido en vueltas anteriores.
                let (mut a, mut b) = (wl, -wl * ya[i]);
                if m[i].sigma > 0.0 {
                    let s = m[i].sigma.powi(2) + 1e-4f32.powi(2);
                    let r = (m[i].d - d[i]).powi(2) / s;
                    let w = 1.0 / (s * (1.0 + r / 9.0));
                    a += w;
                    b += w * m[i].d;
                }
                let v = vec.de(i);
                let k = ws / v.len().max(1) as f32;
                for j in v {
                    // En un canto los vecinos se mueven en otra dirección.
                    let c = normales[i].dot(normales[*j as usize]).max(0.0);
                    a += k * c;
                    b += k * c * d[*j as usize];
                }
                b / a
            })
            .collect();
    }
    d
}

/// Coloca un plano con las fotos: cada punto busca por la normal dónde coinciden, y con los que lo encuentran se ajusta otro. `None` si no
/// hay bastante dibujo, si no se ponen de acuerdo o si se va más de 1,2 cm o 4°.
pub(crate) fn plano_por_fotos(malla: &Mesh, fotos: &[Vista], puntos: &[Vec3], n: Vec3) -> Option<(Vec3, f32)> {
    const ALCANCE: f32 = 0.012;
    if fotos.len() < 3 || puntos.len() < 50 {
        return None;
    }
    let par = Parametros::default();
    let vistas: Vec<Nivel> = fotos.par_iter().map(|f| Nivel::nuevo(f, malla, FINO)).collect();
    let (mut n1, mut centro) = (n, puntos.iter().sum::<Vec3>() / puntos.len() as f32);
    for vuelta in 0..2 {
        // En el plano de esta vuelta.
        let p: Vec<Vec3> = puntos.iter().map(|p| *p - n1 * n1.dot(*p - centro)).collect();
        let m: Vec<(Vec3, f32)> = p.par_iter().with_min_len(16).filter_map(|p| {
            let m = mide(&vistas, *p, n1, if vuelta == 0 { ALCANCE } else { 0.5 * ALCANCE }, &par);
            (m.sigma > 0.0 && m.sigma < 0.002).then(|| (*p + n1 * m.d, m.sigma))
        }).collect();
        if m.len() * 5 < p.len() {
            return None;
        }
        // Plano robusto: mínimos cuadrados con pesos que se van cerrando.
        let (a, b) = (n1.any_orthonormal_vector(), n1.cross(n1.any_orthonormal_vector()));
        let (mut s, mut k) = ([0f64; 3], 0.008f32);
        for _ in 0..15 {
            let mut h = [[0f64; 4]; 3];
            for (q, sigma) in &m {
                let d = *q - centro;
                let j = [d.dot(a), d.dot(b), 0.1].map(f64::from);
                let z = d.dot(n1) as f64;
                let e = (z - (0..3).map(|i| s[i] * j[i]).sum::<f64>()) as f32;
                let w = ((1.0 + (e / k).powi(2)).powi(-2) / (sigma * sigma + 1e-7)) as f64;
                for r in 0..3 {
                    (0..3).for_each(|c| h[r][c] += w * j[r] * j[c]);
                    h[r][3] += w * j[r] * z;
                }
            }
            for i in 0..3 {
                if h[i][i].abs() < 1e-12 {
                    return None;
                }
                for r in 0..3 {
                    if r != i {
                        let f = h[r][i] / h[i][i];
                        (0..4).for_each(|c| h[r][c] -= f * h[i][c]);
                    }
                }
            }
            s = std::array::from_fn(|i| h[i][3] / h[i][i]);
            k = (0.7 * k).max(0.001);
        }
        let nuevo = (n1 - a * s[0] as f32 - b * s[1] as f32).normalize();
        centro += n1 * (s[2] * 0.1) as f32;
        let cerca = m.iter().filter(|(q, _)| nuevo.dot(*q - centro).abs() < 0.0015).count();
        n1 = nuevo;
        if 2 * cerca < m.len() {
            return None;
        }
    }
    let c0 = puntos.iter().sum::<Vec3>() / puntos.len() as f32;
    (n1.dot(n) > 0.9976 && n1.dot(centro - c0).abs() < ALCANCE).then(|| (n1, n1.dot(centro)))
}

/// Devuelve a unos vértices ya aplanados el relieve que las fotos sí ven (unas teclas): hasta 5 mm, bien medido y respaldado por
/// los vértices de alrededor. Los demás se quedan en el plano.
pub(crate) fn confirma_relieve(malla: &mut Mesh, fotos: &[Vista], planos: &[u32]) {
    const ALCANCE: f32 = 0.005;
    const MIN: f32 = 0.0007;
    if fotos.len() < 3 {
        return;
    }
    let par = Parametros { apoyo: 0.2, ..Default::default() };
    malla.recompute_normals();
    let vistas: Vec<Nivel> = fotos.par_iter().map(|f| Nivel::nuevo(f, malla, FINO)).collect();
    let nor: Vec<Vec3> = malla.normals.iter().map(|n| Vec3::from(*n)).collect();
    let medidas: Vec<(u32, Medida)> = planos.par_iter().with_min_len(32).map(|i| (*i, mide(&vistas, malla.positions[*i as usize].into(), nor[*i as usize], ALCANCE, &par))).collect();
    let mut m = vec![Medida::default(); nor.len()];
    medidas.iter().for_each(|(i, x)| m[*i as usize] = *x);
    let vec = Vecinos::nuevo(malla);
    let m = respalda(&m, &nor, &vec, &par);
    for i in planos {
        let (x, i) = (m[*i as usize], *i as usize);
        if x.sigma > 0.0 && x.d.abs() > MIN.max(3.0 * x.sigma) {
            malla.positions[i] = (Vec3::from(malla.positions[i]) + nor[i] * x.d).to_array();
        }
    }
}

/// Afina `malla` con las fotos. `sigue(avance)` puede cancelar devolviendo `false`: entonces `None`.
pub fn acaba(malla: &Mesh, fotos: &[Vista], par: &Parametros, sigue: &(dyn Fn(f32) -> bool + Sync)) -> Option<(Mesh, Informe)> {
    let mut out = malla.clone();
    let mut inf = Informe { fotos: fotos.len(), ..Default::default() };
    if fotos.len() < 3 || malla.positions.is_empty() {
        return Some((out, inf));
    }
    let vec = Vecinos::nuevo(malla);
    let inicio: Vec<Vec3> = malla.positions.iter().map(|p| Vec3::from(*p)).collect();
    for vuelta in 0..par.vueltas {
        // De gruesa a fina: menos píxeles y más alcance al principio.
        let lado = if vuelta == 0 && par.vueltas > 1 { 504 } else { FINO };
        let alcance = if vuelta == 0 { par.alcance } else { par.alcance * 0.35 };
        out.recompute_normals();
        let vistas: Vec<Nivel> = fotos.par_iter().map(|f| Nivel::nuevo(f, &out, lado)).collect();
        let pos: Vec<Vec3> = out.positions.iter().map(|p| Vec3::from(*p)).collect();
        let nor: Vec<Vec3> = out.normals.iter().map(|n| Vec3::from(*n)).collect();
        let base = vuelta as f32 / par.vueltas as f32;
        let mut m = vec![Medida::default(); pos.len()];
        const TROZO: usize = 8192;
        for (c, trozo) in m.chunks_mut(TROZO).enumerate() {
            trozo.par_iter_mut().enumerate().with_min_len(32).for_each(|(k, o)| {
                let i = c * TROZO + k;
                if nor[i] != Vec3::ZERO {
                    *o = mide(&vistas, pos[i], nor[i], alcance, par);
                }
            });
            if !sigue(base + 0.9 / par.vueltas as f32 * ((c + 1) * TROZO).min(pos.len()) as f32 / pos.len() as f32) {
                return None;
            }
        }
        let ya: Vec<f32> = (0..pos.len()).map(|i| (pos[i] - inicio[i]).dot(nor[i])).collect();
        let m = respalda(&m, &nor, &vec, par);
        let d = reparte(&m, &ya, &nor, &vec, par);
        for i in 0..pos.len() {
            out.positions[i] = (pos[i] + nor[i] * d[i]).to_array();
        }
        let mut s: Vec<f32> = m.iter().filter(|m| m.sigma > 0.0).map(|m| m.sigma).collect();
        inf.medidos = s.len() as f32 / m.len() as f32;
        let mid = s.len() / 2;
        inf.sigma = if s.is_empty() { 0.0 } else { *s.select_nth_unstable_by(mid, f32::total_cmp).1 };
    }
    out.recompute_normals();
    inf.movido = out.positions.iter().zip(&inicio).map(|(a, b)| Vec3::from(*a).distance(*b)).sum::<f32>() / inicio.len() as f32;
    Some((out, inf))
}

// ───────────────────────────── API C (core/include/acabado.h) ─────────────────────────────

#[repr(C)]
pub struct EscAcabadoInforme {
    pub fotos: u32,
    pub medidos: f32,
    pub movido_mm: f32,
    pub sigma_mm: f32,
}

/// # Safety
/// Punteros como dice `acabado.h`.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_acabado(
    dataset: *const std::ffi::c_char,
    malla: *const crate::ffi::EscMesh,
    progreso: crate::textura_ffi::EscTexturaProgreso,
    usuario: *mut std::ffi::c_void,
    salida: *mut *mut crate::ffi::EscMesh,
    informe: *mut EscAcabadoInforme,
    error: *mut std::ffi::c_char,
    error_len: usize,
) -> i32 {
    let falla = |m: &str| -> i32 {
        if !error.is_null() && error_len > 0 {
            // Sin partir un carácter UTF-8.
            let mut n = m.len().min(error_len - 1);
            while !m.is_char_boundary(n) {
                n -= 1;
            }
            unsafe {
                std::ptr::copy_nonoverlapping(m.as_ptr(), error.cast(), n);
                *error.add(n) = 0;
            }
        }
        -1
    };
    if dataset.is_null() || salida.is_null() {
        return falla("faltan argumentos");
    }
    unsafe { *salida = std::ptr::null_mut() };
    let Ok(dir) = unsafe { std::ffi::CStr::from_ptr(dataset) }.to_str() else { return falla("ruta no válida") };
    let Some(m) = (unsafe { crate::planos::leer(malla) }) else { return falla("falta la malla") };
    // El puntero solo se devuelve a quien lo dio; la cabecera avisa de que llega desde varios hilos.
    let u = usuario as usize;
    let sigue = move |a: f32| progreso.is_none_or(|f| unsafe { f(a, u as *mut std::ffi::c_void) } != 0);
    if !sigue(0.0) {
        return 1;
    }
    let vistas = match lee_vistas(Path::new(dir)) {
        Ok(v) => v,
        Err(e) => return falla(&e),
    };
    if vistas.len() < 3 {
        return falla("hacen falta al menos 3 fotos");
    }
    let Some((m, i)) = acaba(&m, &vistas, &Parametros::default(), &sigue) else { return 1 };
    if let Some(o) = unsafe { informe.as_mut() } {
        *o = EscAcabadoInforme { fotos: i.fotos as u32, medidos: i.medidos, movido_mm: i.movido * 1e3, sigma_mm: i.sigma * 1e3 };
    }
    unsafe { *salida = crate::planos::entregar(&m) };
    0
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Pared z = 1 fotografiada desde un arco, con o sin dibujo, y malla de partida desplazada `error(x, y)`.
    fn escena(dibujo: bool, error: impl Fn(f32, f32) -> f32) -> (Vec<Vista>, Mesh) {
        let k = Intrinsics { fx: 760.0, fy: 760.0, cx: 252.0, cy: 189.0 };
        let vistas = (0..9)
            .map(|i| {
                let a = (i as f32 - 4.0) * 0.12;
                let ojo = Vec3::new(a.sin(), 0.15 * (i % 3) as f32 - 0.15, 1.0 - a.cos());
                let z = (Vec3::Z - ojo).normalize();
                let x = Vec3::Y.cross(z).normalize();
                let pose = Mat4::from_cols(x.extend(0.0), z.cross(x).extend(0.0), z.extend(0.0), ojo.extend(1.0));
                let gris = (0..504 * 378)
                    .map(|p| {
                        let r = pose.transform_vector3(k.unproject((p % 504) as f32 + 0.5, (p / 504) as f32 + 0.5, 1.0));
                        let q = ojo + r * ((1.0 - ojo.z) / r.z);
                        let f = |a: f32, b: f32, c: f32| (q.x * a + q.y * b + c).sin();
                        let d = f(310.0, 70.0, 0.0) + f(-90.0, 280.0, 1.0) + f(170.0, -210.0, 2.0) + f(530.0, 410.0, 3.0);
                        // Ruido distinto en cada foto; sin dibujo quedan él y un degradado.
                        let n = ((p * 7919 + i * 104729) % 1009) as f32 / 1009.0 - 0.5;
                        (128.0 + if dibujo { 22.0 * d } else { 30.0 * q.x } + 5.0 * n) as u8
                    })
                    .collect();
                Vista { w: 504, h: 378, gris, k, cam_a_mundo: pose }
            })
            .collect();
        let n = 61usize;
        let mut m = Mesh::default();
        for i in 0..n * n {
            let (x, y) = ((i % n) as f32 * 0.005 - 0.15, (i / n) as f32 * 0.005 - 0.15);
            m.positions.push([x, y, 1.0 + error(x, y)]);
            m.colors.push([200; 3]);
            if i % n + 1 < n && i / n + 1 < n {
                let (a, b, c, d) = (i as u32, i as u32 + 1, (i + n) as u32, (i + n) as u32 + 1);
                m.indices.extend([a, c, b, b, c, d]); // mira a las cámaras (−z)
            }
        }
        m.recompute_normals();
        (vistas, m)
    }

    fn desvio(m: &Mesh, f: impl Fn(f32, f32) -> f32) -> f32 {
        let d: Vec<f32> = m.positions.iter().filter(|p| p[0].abs() < 0.12 && p[1].abs() < 0.12).map(|p| (p[2] - 1.0 - f(p[0], p[1])).abs()).collect();
        1e3 * d.iter().sum::<f32>() / d.len() as f32
    }

    fn onda(x: f32, y: f32) -> f32 {
        0.004 * (x * 25.0).sin() * (y * 25.0).cos() + 0.002
    }

    #[test]
    fn las_fotos_corrigen_donde_hay_dibujo() {
        let (v, m) = escena(true, onda);
        assert!(m.normals[1800][2] < -0.9);
        let (r, i) = acaba(&m, &v, &Parametros::default(), &|_| true).unwrap();
        let (antes, ahora) = (desvio(&m, |_, _| 0.0), desvio(&r, |_, _| 0.0));
        assert!(antes > 2.0 && ahora < 0.25 * antes, "{antes} → {ahora} mm, {i:?}");
    }

    #[test]
    fn sin_dibujo_manda_el_lidar() {
        let (v, m) = escena(false, onda);
        let (r, i) = acaba(&m, &v, &Parametros::default(), &|_| true).unwrap();
        assert!(desvio(&r, onda) < 0.05, "{} mm, {i:?}", desvio(&r, onda));
    }

    #[test]
    fn se_puede_cancelar() {
        let (v, m) = escena(true, onda);
        assert!(acaba(&m, &v, &Parametros::default(), &|_| false).is_none());
    }
}
