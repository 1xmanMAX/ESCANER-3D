//! Foto 3D por capas: desde la vista de partida se ve la foto central tal cual; al girar, la figura se mueve sobre un fondo completo.
//!
//! La foto central se parte en figura (con transparencia en el borde: pelo, dedos) y fondo. Cada capa va sobre su relieve, que sale del LiDAR afinado con los
//! bordes de la foto. Lo que la figura tapa, y un margen alrededor de la foto, se rellena con las demás fotos: de cada una se toma lo que ve de ese trozo del
//! fondo, con su color igualado y fundido con el de la central; lo que no ve ninguna se difumina.
//!
//! Ideas: Hedman y Kopf, «Instant 3D Photography» (2018); Kopf y otros, «One Shot 3D Photography» (2020). Borde: He y otros, «Guided Image Filtering» (2010).

use crate::camera::Intrinsics;
use crate::colmap::Photo;
use crate::mesh::Mesh;
use crate::textura::Imagen;
use glam::{Mat3, Mat4, Vec2, Vec3};
use rayon::prelude::*;
use std::path::Path;

#[derive(Clone, Copy, Debug)]
pub struct Ajustes {
    pub central: Option<usize>,
    /// Lado mayor de la foto central en las capas.
    pub lado: usize,
    /// Lo que se añade alrededor, en partes de su lado.
    pub margen: f32,
}

impl Default for Ajustes {
    fn default() -> Self {
        Self { central: None, lado: 2048, margen: 0.15 }
    }
}

/// Una capa: imagen RGBA y relieve con textura.
#[derive(Clone, Default)]
pub struct Capa {
    pub nombre: String,
    pub w: usize,
    pub h: usize,
    pub rgba: Vec<u8>,
    pub transparente: bool,
    pub pos: Vec<[f32; 3]>,
    pub uv: Vec<[f32; 2]>,
    pub ix: Vec<u32>,
}

pub struct Foto {
    pub central: usize,
    pub k: Intrinsics,
    pub w: usize,
    pub h: usize,
    pub cam_a_mundo: Mat4,
    pub sujeto: Vec3,
    pub giro: f32,
    pub visto: f32,
    pub capas: Vec<Capa>,
}

/// Celdas del relieve en el lado mayor de la foto: el LiDAR no da para más.
const CELDAS: usize = 340;
/// Más lejos que esto (m) da igual: es el horizonte.
const LEJOS: f32 = 30.0;
/// Salto de cercanía (1/z, en partes de la del sujeto) que separa dos superficies.
const SALTO: f32 = 0.05;

type C3 = [f32; 3];

fn mezcla(a: C3, b: C3, t: f32) -> C3 {
    std::array::from_fn(|k| a[k] * (1.0 - t) + b[k] * t)
}

/// Media de cada rectángulo al reducir; vecino si se amplía.
fn reduce<const N: usize>(v: &[[f32; N]], w: usize, h: usize, a: usize, b: usize) -> Vec<[f32; N]> {
    (0..a * b).into_par_iter().map(|i| {
        let (x, y) = (i % a, i / a);
        let (x0, y0) = (x * w / a, y * h / b);
        let (x1, y1) = (((x + 1) * w / a).max(x0 + 1), ((y + 1) * h / b).max(y0 + 1));
        let mut s = [0f32; N];
        for y in y0..y1 { for x in x0..x1 { for k in 0..N { s[k] += v[y * w + x][k] } } }
        s.map(|s| s / ((x1 - x0) * (y1 - y0)) as f32)
    }).collect()
}

fn lee_en<const N: usize>(v: &[[f32; N]], w: usize, h: usize, x: f32, y: f32) -> [f32; N] {
    let (x, y) = ((x - 0.5).clamp(0.0, w as f32 - 1.0), (y - 0.5).clamp(0.0, h as f32 - 1.0));
    let (i, j) = ((x as usize).min(w.saturating_sub(2)), (y as usize).min(h.saturating_sub(2)));
    let (a, b) = (x - i as f32, y - j as f32);
    let g = |x: usize, y: usize| &v[y.min(h - 1) * w + x.min(w - 1)];
    let (p, q, r, s) = (g(i, j), g(i + 1, j), g(i, j + 1), g(i + 1, j + 1));
    std::array::from_fn(|k| (p[k] * (1.0 - a) + q[k] * a) * (1.0 - b) + (r[k] * (1.0 - a) + s[k] * a) * b)
}

/// Color de una foto ya reducida `r` veces: a 12 Mpx, pasarla entera a coma flotante ocuparía 150 MB.
fn color(i: &Imagen, r: usize) -> (Vec<C3>, usize, usize) {
    let (w, h) = (i.w / r, i.h / r);
    let v = (0..w * h).into_par_iter().map(|p| {
        let (x, y) = (p % w * r, p / w * r);
        let mut s = [0u32; 3];
        for b in y..y + r { for o in (b * i.w + x..b * i.w + x + r).map(|q| 3 * q) { for k in 0..3 { s[k] += i.rgb[o + k] as u32 } } }
        s.map(|s| s as f32 / (r * r) as f32)
    }).collect();
    (v, w, h)
}

/// Media en un cuadrado de radio `r`, sin depender de `r`.
fn caja<const N: usize>(v: &[[f32; N]], w: usize, h: usize, r: usize) -> Vec<[f32; N]> {
    let pasa = |v: &[[f32; N]], w: usize| -> Vec<[f32; N]> {
        v.par_chunks(w).flat_map_iter(|f| {
            let mut s = [0f64; N];
            f.iter().take(r).for_each(|c| (0..N).for_each(|k| s[k] += c[k] as f64));
            (0..w).map(move |x| {
                if x + r < w { (0..N).for_each(|k| s[k] += f[x + r][k] as f64) }
                if x > r { (0..N).for_each(|k| s[k] -= f[x - r - 1][k] as f64) }
                let n = ((x + r).min(w - 1) - x.saturating_sub(r) + 1) as f64;
                s.map(|s| (s / n) as f32)
            }).collect::<Vec<_>>()
        }).collect()
    };
    let gira = |v: &[[f32; N]], w: usize, h: usize| -> Vec<[f32; N]> { (0..w * h).into_par_iter().map(|i| v[i % h * w + i / h]).collect() };
    gira(&pasa(&gira(&pasa(v, w), w, h), h), h, w)
}

/// Distancia (píxeles) al píxel marcado más cercano, hasta `tope`: por pasadas de chaflán.
fn distancia(si: impl Fn(usize) -> bool, w: usize, h: usize) -> Vec<f32> {
    let mut d: Vec<f32> = (0..w * h).map(|i| if si(i) { 0.0 } else { 1e9 }).collect();
    const D: f32 = std::f32::consts::SQRT_2;
    for y in 0..h {
        for x in 0..w {
            let i = y * w + x;
            let mut m = d[i];
            if x > 0 { m = m.min(d[i - 1] + 1.0) }
            if y > 0 {
                m = m.min(d[i - w] + 1.0);
                if x > 0 { m = m.min(d[i - w - 1] + D) }
                if x + 1 < w { m = m.min(d[i - w + 1] + D) }
            }
            d[i] = m;
        }
    }
    for y in (0..h).rev() {
        for x in (0..w).rev() {
            let i = y * w + x;
            let mut m = d[i];
            if x + 1 < w { m = m.min(d[i + 1] + 1.0) }
            if y + 1 < h {
                m = m.min(d[i + w] + 1.0);
                if x + 1 < w { m = m.min(d[i + w + 1] + D) }
                if x > 0 { m = m.min(d[i + w - 1] + D) }
            }
            d[i] = m;
        }
    }
    d
}

/// Transparencia del borde: el filtro guiado por el color lleva la máscara al contorno de la foto. Solo cambia a menos de `r` píxeles de él.
fn contorno(m: &[f32], img: &[C3], w: usize, h: usize, r: usize) -> Vec<f32> {
    let dura = |i: usize| m[i] > 0.5;
    let (de, df) = (distancia(|i| !dura(i), w, h), distancia(dura, w, h));
    // Medias de I, p, I·p e I·Iᵀ.
    let q: Vec<[f32; 13]> = (0..w * h).into_par_iter().map(|i| {
        let (c, p) = (img[i].map(|c| c / 255.0), m[i]);
        [c[0], c[1], c[2], p, c[0] * p, c[1] * p, c[2] * p, c[0] * c[0], c[0] * c[1], c[0] * c[2], c[1] * c[1], c[1] * c[2], c[2] * c[2]]
    }).collect();
    let b = caja(&q, w, h, r);
    let ab: Vec<[f32; 4]> = b.par_iter().map(|b| {
        let (c, p) = (Vec3::new(b[0], b[1], b[2]), b[3]);
        let cov = Vec3::new(b[4], b[5], b[6]) - c * p;
        const E: f32 = 1e-4;
        let s = |i: usize, x: f32, y: f32| b[i] - x * y;
        let (xx, xy, xz, yy, yz, zz) = (s(7, c.x, c.x) + E, s(8, c.x, c.y), s(9, c.x, c.z), s(10, c.y, c.y) + E, s(11, c.y, c.z), s(12, c.z, c.z) + E);
        let a = Mat3::from_cols(Vec3::new(xx, xy, xz), Vec3::new(xy, yy, yz), Vec3::new(xz, yz, zz)).inverse() * cov;
        [a.x, a.y, a.z, p - a.dot(c)]
    }).collect();
    let ab = caja(&ab, w, h, r);
    (0..w * h).into_par_iter().map(|i| {
        let d = if dura(i) { de[i] } else { df[i] };
        if d > r as f32 { return dura(i) as u8 as f32 }
        let (c, a) = (img[i], ab[i]);
        let v = (a[0] * c[0] + a[1] * c[1] + a[2] * c[2]) / 255.0 + a[3];
        // Lejos del contorno manda la máscara.
        let t = (d / r as f32).powi(2);
        (((v - 0.1) / 0.8) * (1.0 - t) + dura(i) as u8 as f32 * t).clamp(0.0, 1.0)
    }).collect()
}

/// Rellena lo que no se sabe de la forma más suave que respeta lo sabido (`peso` > 0) y los bordes de color (`lazo`: cuánto se parecen dos vecinas, hacia
/// la derecha y hacia abajo). De grueso a fino.
fn suave<const N: usize>(v: &[[f32; N]], peso: &[f32], lazo: Option<&[[f32; 2]]>, w: usize, h: usize, vueltas: usize) -> Vec<[f32; N]> {
    let mut x: Vec<[f32; N]> = if w > 8 && h > 8 {
        let (a, b) = (w.div_ceil(2), h.div_ceil(2));
        let mut q = vec![[0f32; N]; a * b];
        let mut p = vec![0f32; a * b];
        for i in 0..w * h {
            let j = i / w / 2 * a + i % w / 2;
            p[j] += peso[i];
            (0..N).for_each(|k| q[j][k] += peso[i] * v[i][k]);
        }
        q.iter_mut().zip(&p).for_each(|(q, p)| if *p > 0.0 { q.iter_mut().for_each(|q| *q /= p) });
        let l: Option<Vec<[f32; 2]>> = lazo.map(|l| (0..a * b).map(|j| {
            let (x, y) = (j % a * 2, j / a * 2);
            let g = |x: usize, y: usize, k: usize| l[y.min(h - 1) * w + x.min(w - 1)][k];
            [0, 1].map(|k| { let (dx, dy) = if k == 0 { (1, 0) } else { (0, 1) }; (g(x, y, k).min(g(x + dx, y + dy, k)) + g(x + dy, y + dx, k).min(g(x + 1, y + 1, k))) * 0.5 })
        }).collect());
        let g = suave(&q, &p.iter().map(|p| p * 0.25).collect::<Vec<_>>(), l.as_deref(), a, b, vueltas);
        (0..w * h).into_par_iter().map(|i| lee_en(&g, a, b, (i % w) as f32 * 0.5 + 0.25, (i / w) as f32 * 0.5 + 0.25)).collect()
    } else {
        let t: f32 = peso.iter().sum::<f32>().max(1e-9);
        let m: [f32; N] = std::array::from_fn(|k| v.iter().zip(peso).map(|(v, p)| v[k] * p).sum::<f32>() / t);
        vec![m; w * h]
    };
    let l = |i: usize, k: usize| lazo.map_or(1.0, |l| l[i][k]);
    for n in 0..vueltas {
        x = (0..w * h).into_par_iter().map(|i| {
            let (a, b) = (i % w, i / w);
            let (mut s, mut t) = ([0f32; N], 1e-9);
            let mut pon = |c: &[f32; N], p: f32| { t += p; (0..N).for_each(|k| s[k] += p * c[k]) };
            if a > 0 { pon(&x[i - 1], l(i - 1, 0)) }
            if a + 1 < w { pon(&x[i + 1], l(i, 0)) }
            if b > 0 { pon(&x[i - w], l(i - w, 1)) }
            if b + 1 < h { pon(&x[i + w], l(i, 1)) }
            if peso[i] > 0.0 { pon(&v[i], 4.0 * peso[i]) }
            // Un poco menos que la media evita el damero de actualizar todo a la vez.
            let f = if n % 2 == 0 { 0.9 } else { 0.7 };
            std::array::from_fn(|k| x[i][k] * (1.0 - f) + s[k] / t * f)
        }).collect();
    }
    x
}

/// Mediana ponderada de 5×5 en cercanía (1/z): quita el ruido y no redondea los saltos. 0 = no se sabe.
fn mediana(d: &[f32], w: usize, h: usize) -> Vec<f32> {
    (0..w * h).into_par_iter().map(|i| {
        if d[i] <= 0.0 { return 0.0 }
        let (x, y) = ((i % w) as isize, (i / w) as isize);
        let mut v: Vec<(f32, f32)> = (-2..=2).flat_map(|b| (-2..=2).map(move |a| (a, b))).filter_map(|(a, b)| {
            let (p, q) = (x + a, y + b);
            if p < 0 || q < 0 || p >= w as isize || q >= h as isize { return None }
            let e = d[q as usize * w + p as usize];
            (e > 0.0).then(|| (e, (-((e / d[i] - 1.0) / 0.2).powi(2)).exp()))
        }).collect();
        v.sort_by(|a, b| a.0.total_cmp(&b.0));
        let t = 0.5 * v.iter().map(|v| v.1).sum::<f32>();
        let mut s = 0.0;
        v.iter().find(|v| { s += v.1; s >= t }).map_or(d[i], |v| v.0)
    }).collect()
}

struct Otra<'a> {
    foto: &'a Photo,
    n: usize,
}

/// Todo lo que hace falta de fuera, para poder probarlo sin archivos.
pub struct Datos<'a> {
    pub fotos: &'a [Photo],
    pub imagen: &'a (dyn Fn(usize) -> Result<Imagen, String> + Sync),
    /// Blanco = figura.
    pub mascara: &'a (dyn Fn(usize) -> Option<(Vec<u8>, usize, usize)> + Sync),
    /// Profundidad propia de la foto.
    pub prof: &'a (dyn Fn(usize) -> Option<(Vec<f32>, usize, usize)> + Sync),
    pub malla: Option<&'a Mesh>,
}

/// Profundidad de la malla en cada píxel; 0 = nada.
pub fn profundidad(m: &Mesh, k: Intrinsics, pose: Mat4, w: usize, h: usize) -> Vec<f32> {
    let a = pose.inverse();
    let cam: Vec<Vec3> = m.positions.par_iter().map(|p| a.transform_point3((*p).into())).collect();
    crate::recorte::rasterize(m, &cam, k, w, h).into_iter().map(|z| if z.is_finite() { z } else { 0.0 }).collect()
}

/// La figura fuera de la malla: lo que ven las máscaras y 3 cm alrededor.
fn sin_figura(m: &Mesh, d: &Datos) -> Mesh {
    let s: Vec<crate::figura::Silueta> = (0..d.fotos.len()).into_par_iter().filter_map(|i| {
        let ((v, w, h), f) = ((d.mascara)(i)?, &d.fotos[i]);
        crate::figura::Silueta::nueva(&v, w, h, f.intrinsics.scaled(w as f32 / f.width as f32, h as f32 / f.height as f32), f.cam_to_world)
    }).collect();
    crate::figura::sin_figura(m, &s, 0.03)
}

/// Hace la foto 3D. `Ok(None)` = cancelado.
pub fn hace(d: &Datos, a: &Ajustes, sigue: &dyn Fn(f32) -> bool) -> Result<Option<Foto>, String> {
    let con: Vec<usize> = (0..d.fotos.len()).filter(|&i| (d.mascara)(i).is_some_and(|m| { let n = m.0.iter().filter(|v| **v > 127).count(); n * 200 > m.0.len() && n * 100 < m.0.len() * 95 })).collect();
    let lugar = |i: usize| d.fotos[i].cam_to_world.w_axis.truncate();
    let c = match a.central {
        Some(c) if con.contains(&c) => c,
        Some(_) => return Err("la foto elegida no tiene máscara de la figura".into()),
        None => {
            let m = con.iter().map(|&i| lugar(i)).sum::<Vec3>() / con.len().max(1) as f32;
            con.iter().copied().min_by(|&a, &b| lugar(a).distance(m).total_cmp(&lugar(b).distance(m))).ok_or("no se distingue la figura en ninguna foto")?
        }
    };
    let (f, img) = (&d.fotos[c], (d.imagen)(c)?);
    // La foto, al tamaño de trabajo, y el lienzo con su margen.
    let e = (a.lado as f32 / img.w.max(img.h) as f32).min(1.0);
    let (fw, fh) = ((img.w as f32 * e).round() as usize, (img.h as f32 * e).round() as usize);
    // Píxeles de cada celda.
    let celda = (fw.max(fh) as f32 / CELDAS as f32).round().max(4.0) as usize;
    let mar = ((a.margen * fw.max(fh) as f32) as usize).div_ceil(celda) * celda;
    let (gw, gh) = ((fw + 2 * mar).div_ceil(celda), (fh + 2 * mar).div_ceil(celda));
    let (w, h) = (gw * celda, gh * celda);
    let foto = { let (v, a, b) = color(&img, ((1.0 / e) as usize / 2).max(1)); drop(img); reduce(&v, a, b, fw, fh) };
    let kf = f.intrinsics.scaled(fw as f32 / f.width as f32, fh as f32 / f.height as f32);
    let k = Intrinsics { cx: kf.cx + mar as f32, cy: kf.cy + mar as f32, ..kf };
    let kg = k.scaled(1.0 / celda as f32, 1.0 / celda as f32);
    let pose = f.cam_to_world;
    let en_foto = |x: usize, y: usize| (x >= mar && y >= mar && x < mar + fw && y < mar + fh).then(|| (y - mar) * fw + x - mar);

    // Borde de la figura.
    let (mm, mw, mh) = (d.mascara)(c).unwrap();
    let mv: Vec<[f32; 1]> = mm.par_iter().map(|v| [*v as f32 / 255.0]).collect();
    let mf: Vec<f32> = (0..fw * fh).into_par_iter().map(|i| lee_en(&mv, mw, mh, ((i % fw) as f32 + 0.5) * mw as f32 / fw as f32, ((i / fw) as f32 + 0.5) * mh as f32 / fh as f32)[0]).collect();
    let radio = (fw.max(fh) / 128).max(3);
    let alfa = contorno(&mf, &foto, fw, fh, radio);
    let alfa: Vec<f32> = (0..w * h).into_par_iter().map(|i| en_foto(i % w, i / w).map_or(0.0, |j| alfa[j])).collect();
    if !sigue(0.1) { return Ok(None) }

    // Relieves, en celdas: cercanía (1/z).
    let ag = reduce(&alfa.iter().map(|a| [*a]).collect::<Vec<_>>(), w, h, gw, gh);
    let foto_g: Vec<C3> = { let l: Vec<C3> = (0..w * h).into_par_iter().map(|i| { let (x, y) = (i % w, i / w); foto[(y.clamp(mar, mar + fh - 1) - mar) * fw + x.clamp(mar, mar + fw - 1) - mar] }).collect(); reduce(&l, w, h, gw, gh) };
    let cerca = |z: Vec<f32>| -> Vec<f32> { z.into_iter().map(|z| if z > 0.05 { 1.0 / z.min(LEJOS) } else { 0.0 }).collect() };
    let toda = d.malla.map(|m| cerca(profundidad(m, kg, pose, gw, gh)));
    let propia: Option<Vec<f32>> = (d.prof)(c).map(|(z, pw, ph)| cerca((0..gw * gh).map(|i| {
        let (x, y) = (((i % gw * celda + celda / 2) as f32 - mar as f32) / fw as f32, ((i / gw * celda + celda / 2) as f32 - mar as f32) / fh as f32);
        if x < 0.0 || y < 0.0 || x >= 1.0 || y >= 1.0 { 0.0 } else { z[(y * ph as f32) as usize * pw + (x * pw as f32) as usize] }
    }).collect()));
    let ve: Vec<f32> = match (&propia, &toda) {
        (Some(p), Some(t)) => p.iter().zip(t).map(|(p, t)| if *p > 0.0 { *p } else { *t }).collect(),
        (Some(p), None) => p.clone(),
        (None, Some(t)) => t.clone(),
        _ => return Err("falta la profundidad: ni la hay de la foto ni hay malla".into()),
    };
    let ve = mediana(&ve, gw, gh);
    // Parecido entre vecinas: el relieve salta donde salta el color.
    let lazo: Vec<[f32; 2]> = (0..gw * gh).map(|i| {
        let g = |j: usize| { let d: f32 = (0..3).map(|k| (foto_g[i][k] - foto_g[j][k]).powi(2)).sum(); (-d / (2.0 * 18.0f32.powi(2))).exp().max(0.02) };
        [if i % gw + 1 < gw { g(i + 1) } else { 0.0 }, if i / gw + 1 < gh { g(i + gw) } else { 0.0 }]
    }).collect();
    let dentro = distancia(|i| ag[i][0] < 0.9, gw, gh);
    let fuera = distancia(|i| ag[i][0] > 0.02, gw, gh);
    // Lo que ocupa un píxel del LiDAR: a esa distancia del contorno, sus medidas mezclan figura y fondo.
    let sucio = (gw.max(gh) as f32 / 256.0 * 1.5).max(1.5);
    let firmes: Vec<f32> = { let mut v: Vec<f32> = (0..gw * gh).filter(|&i| dentro[i] > sucio && ve[i] > 0.0).map(|i| ve[i]).collect(); v.sort_by(f32::total_cmp); v };
    if firmes.len() < 30 { return Err("la figura casi no tiene profundidad: acércate o ilumina mejor".into()) }
    let medio = firmes[firmes.len() / 2];
    // De la figura solo vale lo que está a su distancia: por el pelo y entre los dedos el LiDAR ve el fondo.
    let (lo, hi) = (firmes[firmes.len() / 50].max(medio * 0.6), firmes[firmes.len() - 1 - firmes.len() / 100].min(medio * 2.2));
    let pf: Vec<f32> = (0..gw * gh).map(|i| if ag[i][0] < 0.5 || ve[i] < lo * 0.97 || ve[i] > hi * 1.03 { 0.0 } else if dentro[i] > sucio { 1.0 } else { 0.03 }).collect();
    let cf: Vec<f32> = suave(&ve.iter().map(|v| [*v]).collect::<Vec<_>>(), &pf, Some(&lazo), gw, gh, 60).into_iter().map(|v| v[0]).collect();
    // Fondo: lo que se ve fuera de la figura, y por detrás lo que vieron las demás.
    let limpia = d.malla.map(|m| sin_figura(m, d));
    let detras = limpia.as_ref().map(|m| mediana(&cerca(profundidad(m, kg, pose, gw, gh)), gw, gh));
    let mut pb = vec![0f32; gw * gh];
    let vb: Vec<[f32; 1]> = (0..gw * gh).map(|i| {
        let t = detras.as_ref().map_or(0.0, |t| t[i]);
        // Nada del fondo puede quedar delante de la figura.
        let vale = |v: f32| v > 0.0 && (fuera[i] > 0.0 || v < cf[i] * 0.97);
        if fuera[i] > sucio && ve[i] > 0.0 { pb[i] = 10.0; [ve[i]] } else if vale(t) { pb[i] = 5.0; [t] } else { [0.0] }
    }).collect();
    // Bajo la figura el color es el de ella: ahí no guía.
    let lazo_b: Vec<[f32; 2]> = lazo.iter().enumerate().map(|(i, l)| if fuera[i] <= 1.0 { [1.0; 2] } else { *l }).collect();
    let mut cb: Vec<f32> = suave(&vb, &pb, Some(&lazo_b), gw, gh, 60).into_iter().map(|v| v[0].max(1.0 / LEJOS)).collect();
    (0..gw * gh).for_each(|i| if ag[i][0] > 0.5 { cb[i] = cb[i].min(cf[i] * 0.97) });
    if !sigue(0.3) { return Ok(None) }

    // Color del fondo: la foto donde no hay figura; lo demás, de las otras.
    let banda = (fw.max(fh) / 500).max(2) as f32;
    let falta_d = distancia(|i| alfa[i] > 0.02, w, h);
    let falta: Vec<bool> = (0..w * h).map(|i| falta_d[i] <= banda || en_foto(i % w, i / w).is_none()).collect();
    let base: Vec<C3> = (0..w * h).into_par_iter().map(|i| en_foto(i % w, i / w).map_or([0.0; 3], |j| foto[j])).collect();
    // El borde de un mueble, entero en el mueble: su color no se queda pintado en la pared.
    let corta = SALTO * medio;
    cb = sin_islas(&cb, corta, 40, gw, gh);
    let cb: Vec<f32> = (0..gw * gh).map(|i| vecinas(i, gw, gh).map(|j| cb[j]).filter(|v| *v > cb[i] + corta).fold(cb[i], f32::max)).collect();
    let todo = vec![false; gw * gh];
    let Some((fondo, visto)) = completa(d, c, &base, &falta, &todo, &cb, celda, k, pose, w, h, &|x| sigue(0.3 + 0.35 * x))? else { return Ok(None) };
    // Detrás de los muebles: la superficie del fondo sigue unos centímetros por debajo de ellos.
    let (bajo, crece) = prolonga(&cb, corta, gw, gh, gw.max(gh) / 16);
    let tras = if crece.iter().filter(|c| **c).count() > 20 {
        let falta: Vec<bool> = (0..w * h).map(|i| crece[i / w / celda * gw + i % w / celda]).collect();
        // Lo de encima no sirve ni como borde ni como color.
        let ajeno: Vec<bool> = (0..gw * gh).map(|i| !crece[i] && vecinas(i, gw, gh).any(|j| crece[j] && cb[i] > bajo[j] + corta)).collect();
        let Some((c, _)) = completa(d, c, &fondo, &falta, &ajeno, &bajo, celda, k, pose, w, h, &|x| sigue(0.65 + 0.25 * x))? else { return Ok(None) };
        Some(c)
    } else { None };

    // Color de la figura sin lo que se cuela del fondo por el borde: foto = alfa · figura + (1 − alfa) · fondo.
    let firme = distancia(|i| alfa[i] < 0.98, w, h);
    let pc: Vec<f32> = firme.iter().map(|d| (*d > 0.0) as u8 as f32).collect();
    let (x0, y0, x1, y1) = (0..w * h).filter(|&i| alfa[i] > 0.004).fold((w, h, 0, 0), |b, i| (b.0.min(i % w), b.1.min(i / w), b.2.max(i % w + 1), b.3.max(i / w + 1)));
    let (x0, y0) = (x0.saturating_sub(celda) / celda * celda, y0.saturating_sub(celda) / celda * celda);
    let (x1, y1) = ((x1 + celda).div_ceil(celda).min(gw) * celda, (y1 + celda).div_ceil(celda).min(gh) * celda);
    let (cw, ch) = (x1 - x0, y1 - y0);
    let corte = |i: usize| (i / cw + y0) * w + i % cw + x0;
    let interior = suave(&(0..cw * ch).map(|i| base[corte(i)]).collect::<Vec<_>>(), &(0..cw * ch).map(|i| pc[corte(i)]).collect::<Vec<_>>(), None, cw, ch, 6);
    let rgba: Vec<u8> = (0..cw * ch).into_par_iter().flat_map_iter(|i| {
        let j = corte(i);
        let al = alfa[j];
        let c = if al > 0.98 { base[j] } else {
            let f: C3 = std::array::from_fn(|k| ((base[j][k] - (1.0 - al) * fondo[j][k]) / al.max(0.05)).clamp(0.0, 255.0));
            // Con poca transparencia fiable, el color de dentro.
            mezcla(interior[i], f, ((al - 0.1) / 0.5).clamp(0.0, 1.0))
        };
        [c[0] as u8, c[1] as u8, c[2] as u8, (al * 255.0).round() as u8]
    }).collect();
    let opaca = |n: &str, v: &[C3]| Capa { nombre: n.into(), w, h, rgba: v.par_iter().flat_map_iter(|c| [c[0].round() as u8, c[1].round() as u8, c[2].round() as u8, 255]).collect(), ..Default::default() };
    let mut capas = vec![];
    if let Some(t) = &tras {
        let mut q = opaca("detras.jpg", t);
        // Entera y sin cortes: así no queda ningún agujero.
        relieve(&mut q, &bajo, gw, gh, 0, 0, gw, gh, f32::MAX, &kg, pose, |_| true);
        capas.push(q);
    }
    let mut q = opaca("fondo.jpg", &fondo);
    relieve(&mut q, &cb, gw, gh, 0, 0, gw, gh, corta, &kg, pose, |_| true);
    let giro = cabe(&q, kf, pose, pose.transform_point3(Vec3::Z / medio), fw, fh);
    capas.push(q);
    let mut fig = Capa { nombre: "figura.png".into(), w: cw, h: ch, rgba, transparente: true, ..Default::default() };
    let hay = distancia(|i| ag[i][0] > 0.0, gw, gh);
    relieve(&mut fig, &cf, gw, gh, x0 / celda, y0 / celda, cw / celda, ch / celda, f32::MAX, &kg, pose, |i| hay[i] <= 1.5);
    capas.push(fig);
    let sujeto = pose.transform_point3(Vec3::Z / medio);
    if !sigue(1.0) { return Ok(None) }
    Ok(Some(Foto { central: c, k: kf, w: fw, h: fh, cam_a_mundo: pose, sujeto, giro, visto, capas }))
}

/// Malla de una capa: un vértice por esquina de celda, a la cercanía media de las que la rodean. Entre dos celdas a más de `corta` no hay unión.
#[allow(clippy::too_many_arguments)]
fn relieve(c: &mut Capa, d: &[f32], gw: usize, gh: usize, x0: usize, y0: usize, cw: usize, ch: usize, corta: f32, k: &Intrinsics, pose: Mat4, hay: impl Fn(usize) -> bool) {
    let mut de = vec![[u32::MAX; 4]; (cw + 1) * (ch + 1)];
    for j in 0..ch {
        for i in 0..cw {
            let yo = (y0 + j) * gw + x0 + i;
            if !hay(yo) { continue }
            let v = [(i, j), (i + 1, j), (i, j + 1), (i + 1, j + 1)].map(|(i, j)| {
                // Las cuatro celdas de la esquina que son de la misma superficie que esta.
                let mut suyas = [false; 4];
                let (mut s, mut n) = (0.0, 0.0);
                for (q, si) in suyas.iter_mut().enumerate() {
                    let (p, q) = ((x0 + i + q % 2).wrapping_sub(1), (y0 + j + q / 2).wrapping_sub(1));
                    if p < gw && q < gh && (d[q * gw + p] - d[yo]).abs() <= corta && (hay(q * gw + p) || corta == f32::MAX) { *si = true; s += d[q * gw + p]; n += 1.0 }
                }
                let e = j * (cw + 1) + i;
                let g = suyas.iter().position(|s| *s).unwrap();
                if de[e][g] == u32::MAX {
                    de[e][g] = c.pos.len() as u32;
                    c.pos.push(pose.transform_point3(k.unproject((x0 + i) as f32, (y0 + j) as f32, n / s)).to_array());
                    c.uv.push([i as f32 / cw as f32, j as f32 / ch as f32]);
                }
                de[e][g]
            });
            c.ix.extend([v[0], v[2], v[1], v[1], v[2], v[3]]);
        }
    }
}

/// Los trozos sueltos de menos de `min` celdas pasan a la superficie que los rodea.
fn sin_islas(d: &[f32], corta: f32, min: usize, w: usize, h: usize) -> Vec<f32> {
    let mut v = d.to_vec();
    let mut de = vec![false; w * h];
    let (mut pila, mut quita) = (vec![], vec![]);
    for i in 0..w * h {
        if de[i] { continue }
        de[i] = true;
        pila.push(i);
        let mut t = vec![];
        while let Some(j) = pila.pop() {
            t.push(j);
            for q in vecinas(j, w, h) { if !de[q] && (d[q] - d[j]).abs() <= corta { de[q] = true; pila.push(q) } }
        }
        if t.len() < min { quita.extend(t) }
    }
    quita.iter().for_each(|&i| v[i] = 0.0);
    while !quita.is_empty() {
        let n: Vec<(usize, f32)> = quita.iter().filter_map(|&i| {
            let mut e: Vec<f32> = vecinas(i, w, h).map(|j| v[j]).filter(|v| *v > 0.0).collect();
            e.sort_by(f32::total_cmp);
            // Ante la duda, la de atrás.
            (!e.is_empty()).then(|| (i, e[(e.len() - 1) / 2]))
        }).collect();
        if n.is_empty() { return d.to_vec() }
        n.into_iter().for_each(|(i, z)| v[i] = z);
        quita.retain(|&i| v[i] <= 0.0);
    }
    v
}

/// Alarga por debajo de lo que tiene delante cada superficie que acaba en un salto. Devuelve la cercanía con lo alargado y qué celdas son.
fn prolonga(d: &[f32], corta: f32, w: usize, h: usize, pasos: usize) -> (Vec<f32>, Vec<bool>) {
    let (mut v, mut es) = (d.to_vec(), vec![false; w * h]);
    for n in 0..pasos {
        let nuevas: Vec<(usize, f32)> = (0..w * h).into_par_iter().filter(|&i| !es[i]).filter_map(|i| {
            let (mut s, mut c) = (0.0, 0.0);
            // La primera vuelta sale de los saltos; las demás, de lo ya alargado.
            for j in vecinas(i, w, h).filter(|&j| (es[j] || n == 0) && v[j] < d[i] - corta) { s += v[j]; c += 1.0 }
            (c > 0.0).then(|| (i, s / c))
        }).collect();
        if nuevas.is_empty() { break }
        for (i, z) in nuevas { v[i] = z; es[i] = true }
    }
    (v, es)
}

/// Cuánto se puede girar alrededor del sujeto, a los lados y arriba y abajo, sin que se acabe el fondo: de 3 a 12 grados.
fn cabe(c: &Capa, k: Intrinsics, pose: Mat4, sujeto: Vec3, w: usize, h: usize) -> f32 {
    let e: Vec<Vec3> = c.uv.iter().zip(&c.pos).filter(|(u, _)| u[0] == 0.0 || u[1] == 0.0 || u[0] == 1.0 || u[1] == 1.0).map(|(_, p)| (*p).into()).collect();
    let bien = |g: f32| [(Vec3::X, g), (Vec3::X, -g), (Vec3::Y, g), (Vec3::Y, -g)].iter().all(|(eje, g)| {
        let r = Mat4::from_translation(sujeto) * Mat4::from_axis_angle(pose.transform_vector3(*eje).normalize(), *g) * Mat4::from_translation(-sujeto) * pose;
        let inv = r.inverse();
        let dentro = e.iter().filter(|p| k.project(inv.transform_point3(**p)).is_some_and(|(x, y)| x > 0.0 && y > 0.0 && x < w as f32 && y < h as f32)).count();
        dentro == 0
    });
    (6..=24).map(|g| (g as f32 * 0.5).to_radians()).take_while(|g| bien(*g)).last().unwrap_or(3f32.to_radians())
}

/// Rellena `falta` con lo que las demás fotos ven de esa superficie. Devuelve la imagen entera y la parte de lo rellenado que sale de fotos.
#[allow(clippy::too_many_arguments, clippy::type_complexity)]
fn completa(d: &Datos, central: usize, base: &[C3], falta: &[bool], ajeno: &[bool], cerca: &[f32], celda: usize, k: Intrinsics, pose: Mat4, w: usize, h: usize, sigue: &dyn Fn(f32) -> bool) -> Result<Option<(Vec<C3>, f32)>, String> {
    let (gw, gh) = (w / celda, h / celda);
    let ojo = pose.w_axis.truncate();
    let d1: Vec<[f32; 1]> = cerca.iter().map(|c| [*c]).collect();
    let punto = |x: f32, y: f32| pose.transform_point3(k.unproject(x, y, 1.0 / lee_en(&d1, gw, gh, x / celda as f32, y / celda as f32)[0]));
    let quiere: Vec<bool> = (0..gw * gh).map(|i| (0..celda * celda).any(|q| falta[(i / gw * celda + q / celda) * w + i % gw * celda + q % celda])).collect();
    let foto_g = reduce(base, w, h, gw, gh);
    let sabe: Vec<bool> = (0..gw * gh).map(|i| !quiere[i] && !ajeno[i]).collect();
    let borde = distancia(|i| quiere[i], gw, gh);
    let puntos: Vec<Vec3> = (0..gw * gh).into_par_iter().map(|i| punto((i % gw * celda) as f32 + 0.5 * celda as f32, (i / gw * celda) as f32 + 0.5 * celda as f32)).collect();
    // Qué ve cada foto de cada celda: color reducido, a la escala de la celda.
    let mut otras: Vec<Otra> = d.fotos.iter().enumerate().filter(|(n, _)| *n != central).map(|(n, foto)| Otra { foto, n }).collect();
    otras.sort_by(|a, b| a.foto.cam_to_world.w_axis.truncate().distance(ojo).total_cmp(&b.foto.cam_to_world.w_axis.truncate().distance(ojo)));
    let total = otras.len().max(1) as f32;
    let mut ven: Vec<Option<(Vec<Option<C3>>, C3)>> = vec![];
    for (j, o) in otras.iter().enumerate() {
        if !sigue(0.6 * j as f32 / total) { return Ok(None) }
        let (f, img) = (o.foto, (d.imagen)(o.n)?);
        // A la escala de la celda: focal de la foto entre la del relieve.
        let r = (f.intrinsics.fx * img.w as f32 / f.width as f32 * celda as f32 / k.fx).max(1.0);
        let (sw, sh) = (((img.w as f32 / r) as usize).max(16), ((img.h as f32 / r) as usize).max(16));
        let peq = { let (v, a, b) = color(&img, (r as usize / 2).max(1)); drop(img); reduce(&v, a, b, sw, sh) };
        let ks = f.intrinsics.scaled(sw as f32 / f.width as f32, sh as f32 / f.height as f32);
        let mas = (d.mascara)(o.n).map(|(m, mw, mh)| {
            let s: Vec<bool> = (0..sw * sh).map(|i| m[(i / sw * mh / sh) * mw + i % sw * mw / sw] > 60).collect();
            distancia(|i| s[i], sw, sh)
        });
        let tapa = match (d.malla, (d.prof)(o.n)) {
            (Some(m), _) => Some((profundidad(m, ks, f.cam_to_world, sw, sh), sw, sh)),
            (None, p) => p,
        };
        let inv = f.cam_to_world.inverse();
        let ancho = (sw.max(sh) as f32 * 0.012).max(2.0);
        let v: Vec<Option<C3>> = puntos.par_iter().map(|p| {
            let q = inv.transform_point3(*p);
            let (x, y) = ks.project(q)?;
            if x < 1.0 || y < 1.0 || x > sw as f32 - 1.0 || y > sh as f32 - 1.0 { return None }
            let i = y as usize * sw + x as usize;
            if mas.as_ref().is_some_and(|m| m[i] < ancho) { return None }
            if let Some((z, tw, th)) = &tapa {
                let z = z[(y / sh as f32 * *th as f32) as usize * tw + (x / sw as f32 * *tw as f32) as usize];
                // Delante hay otra cosa.
                if z > 0.0 && z < q.z * 0.93 - 0.03 { return None }
            }
            Some(lee_en(&peq, sw, sh, x, y))
        }).collect();
        // Ganancia por canal: mediana del cociente donde las dos ven lo mismo.
        let g: C3 = std::array::from_fn(|k| {
            let mut r: Vec<f32> = (0..gw * gh).step_by(3).filter(|&i| sabe[i] && borde[i] > 2.0).filter_map(|i| v[i].map(|c| (foto_g[i][k] + 4.0) / (c[k] + 4.0))).filter(|r| (0.4..2.5).contains(r)).collect();
            if r.len() < 50 { return 1.0 }
            let m = r.len() / 2;
            *r.select_nth_unstable_by(m, f32::total_cmp).1
        });
        ven.push(v.iter().any(Option::is_some).then_some((v, g)));
    }
    // Para cada celda, la foto más cercana de las que coinciden con las demás.
    let trato: Vec<(usize, Vec<(f32, u16)>)> = (0..gw * gh).into_par_iter().filter(|&i| quiere[i]).map(|i| {
        let mut c: Vec<(u16, C3)> = ven.iter().enumerate().filter_map(|(j, v)| { let (v, g) = v.as_ref()?; v[i].map(|c| (j as u16, std::array::from_fn(|k| c[k] * g[k]))) }).collect();
        c.truncate(24);
        let med: C3 = std::array::from_fn(|k| { let mut v: Vec<f32> = c.iter().map(|c| c.1[k]).collect(); if v.is_empty() { return 0.0 } v.sort_by(f32::total_cmp); v[v.len() / 2] });
        (i, c.iter().map(|(j, c)| {
            let e: f32 = (0..3).map(|k| (c[k] - med[k]).abs()).sum::<f32>() / 3.0;
            let lejos = otras[*j as usize].foto.cam_to_world.w_axis.truncate().distance(ojo);
            ((e / 12.0).min(3.0) + lejos * 1.5, *j)
        }).collect())
    }).collect();
    const NADIE: u16 = u16::MAX;
    let mut quien = vec![NADIE; gw * gh];
    trato.iter().for_each(|(i, c)| if let Some(m) = c.iter().min_by(|a, b| a.0.total_cmp(&b.0)) { quien[*i] = m.1 });
    // Que no salte de foto en cada celda.
    for v in 0..24 {
        let n: Vec<(usize, u16)> = trato.par_iter().filter(|(i, _)| (i % gw + i / gw) % 2 == v % 2).filter_map(|(i, c)| {
            let (x, y) = (i % gw, i / gw);
            let vec = [(x > 0).then(|| quien[i - 1]), (x + 1 < gw).then(|| quien[i + 1]), (y > 0).then(|| quien[i - gw]), (y + 1 < gh).then(|| quien[i + gw])];
            c.iter().map(|(e, j)| (e + 0.5 * vec.iter().flatten().filter(|q| **q != *j && **q != NADIE).count() as f32, *j)).min_by(|a, b| a.0.total_cmp(&b.0)).map(|m| (*i, m.1))
        }).collect();
        n.into_iter().for_each(|(i, q)| quien[i] = q);
    }
    let visto = trato.iter().filter(|t| quien[t.0] != NADIE).count() as f32 / trato.len().max(1) as f32;
    // Colores que encajan: se conservan las diferencias entre celdas de la misma foto y se parte del color de la central (Poisson).
    let crudo: Vec<Option<C3>> = (0..gw * gh).map(|i| if quien[i] == NADIE { None } else { ven[quien[i] as usize].as_ref().and_then(|(v, g)| v[i].map(|c| std::array::from_fn(|k| c[k] * g[k]))) }).collect();
    let encaja = poisson(&foto_g, &crudo, &quien, &quiere, ajeno, gw, gh);
    let ajuste: Vec<C3> = (0..gw * gh).map(|i| crudo[i].map_or([0.0; 3], |c| std::array::from_fn(|k| encaja[i][k] - c[k]))).collect();
    let mut out = base.to_vec();
    // Lo que nadie ve, liso. Lo demás, de su foto a toda resolución.
    (0..w * h).filter(|&i| falta[i]).for_each(|i| out[i] = [f32::NAN; 3]);
    let usadas: Vec<usize> = (0..otras.len()).filter(|j| quien.contains(&(*j as u16))).collect();
    for (n, &j) in usadas.iter().enumerate() {
        if !sigue(0.6 + 0.4 * n as f32 / usadas.len() as f32) { return Ok(None) }
        let (f, img) = (otras[j].foto, (d.imagen)(otras[j].n)?);
        let (c, sw, sh) = color(&img, ((f.intrinsics.fx * img.w as f32 / f.width as f32 / k.fx) as usize).max(1));
        drop(img);
        let ks = f.intrinsics.scaled(sw as f32 / f.width as f32, sh as f32 / f.height as f32);
        let (inv, g) = (f.cam_to_world.inverse(), ven[j].as_ref().unwrap().1);
        out.par_iter_mut().enumerate().for_each(|(i, o)| {
            let (x, y) = (i % w, i / w);
            if !falta[i] || quien[y / celda * gw + x / celda] != j as u16 { return }
            let Some((u, v)) = ks.project(inv.transform_point3(punto(x as f32 + 0.5, y as f32 + 0.5))) else { return };
            // La corrección, entre celdas de la misma foto.
            let (a, b) = ((x as f32 + 0.5) / celda as f32 - 0.5, (y as f32 + 0.5) / celda as f32 - 0.5);
            let (mut s, mut t) = ([0f32; 3], 0f32);
            for q in 0..4 {
                let (p, r) = (a.floor() as isize + q % 2, b.floor() as isize + q / 2);
                if p < 0 || r < 0 || p >= gw as isize || r >= gh as isize { continue }
                let c = r as usize * gw + p as usize;
                if quien[c] != j as u16 { continue }
                let e = (1.0 - (a - p as f32).abs()).max(0.0) * (1.0 - (b - r as f32).abs()).max(0.0) + 1e-4;
                t += e;
                (0..3).for_each(|k| s[k] += e * ajuste[c][k]);
            }
            let c = lee_en(&c, sw, sh, u, v);
            *o = std::array::from_fn(|k| (c[k] * g[k] + if t > 0.0 { s[k] / t } else { 0.0 }).clamp(0.0, 255.0));
        });
    }
    let vacio = out.par_iter().any(|c| !c[0].is_finite());
    if vacio {
        let sabe: Vec<f32> = out.par_iter().enumerate().map(|(i, c)| (c[0].is_finite() && !ajeno[i / w / celda * gw + i % w / celda]) as u8 as f32).collect();
        let v: Vec<C3> = out.par_iter().map(|c| if c[0].is_finite() { *c } else { [0.0; 3] }).collect();
        let l = suave(&v, &sabe, None, w, h, 4);
        out.par_iter_mut().zip(l).for_each(|(o, l)| if !o[0].is_finite() { *o = l.map(|c| c.clamp(0.0, 255.0)) });
    }
    Ok(Some((out, visto)))
}

/// Colores de las celdas que faltan: con las diferencias que tenían en su foto y, en el borde, los de la central.
fn poisson(foto: &[C3], crudo: &[Option<C3>], quien: &[u16], quiere: &[bool], ajeno: &[bool], w: usize, h: usize) -> Vec<C3> {
    // El error (lo que falta para encajar) es suave: se resuelve por él, de grueso a fino. Entre dos fotos distintas, el salto se reparte.
    let mut x: Vec<C3> = {
        let v: Vec<C3> = (0..w * h).map(|i| if quiere[i] { [0.0; 3] } else { foto[i] }).collect();
        let hay: Vec<f32> = quiere.iter().zip(ajeno).map(|(q, a)| (!q && !a) as u8 as f32).collect();
        // Diferencia con la central en su orilla, extendida hacia dentro.
        let mut dif = vec![[0f32; 3]; w * h];
        let mut p = vec![0f32; w * h];
        for i in 0..w * h {
            if !quiere[i] { continue }
            let Some(c) = crudo[i] else { continue };
            for j in vecinas(i, w, h) { if !quiere[j] && !ajeno[j] { (0..3).for_each(|k| dif[i][k] += foto[j][k] - c[k]); p[i] += 1.0 } }
            if p[i] > 0.0 { (0..3).for_each(|k| dif[i][k] /= p[i]); p[i] = 1.0 }
        }
        let e = suave(&dif, &p, None, w, h, 20);
        let liso = suave(&v, &hay, None, w, h, 20);
        (0..w * h).map(|i| if !quiere[i] { foto[i] } else { crudo[i].map_or(liso[i], |c| std::array::from_fn(|k| c[k] + e[i][k])) }).collect()
    };
    for _ in 0..200 {
        x = (0..w * h).into_par_iter().map(|i| {
            if !quiere[i] { return foto[i] }
            let (mut s, mut n) = ([0f32; 3], 0f32);
            for j in vecinas(i, w, h).filter(|j| !ajeno[*j]) {
                let g: C3 = match (crudo[i], crudo[j]) { (Some(a), Some(b)) if quien[i] == quien[j] => std::array::from_fn(|k| a[k] - b[k]), _ => [0.0; 3] };
                (0..3).for_each(|k| s[k] += x[j][k] + g[k]);
                n += 1.0;
            }
            std::array::from_fn(|k| if n > 0.0 { 0.2 * x[i][k] + 0.8 * s[k] / n } else { x[i][k] })
        }).collect();
    }
    x
}

fn vecinas(i: usize, w: usize, h: usize) -> impl Iterator<Item = usize> {
    let (x, y) = (i % w, i / w);
    [(x > 0).then(|| i - 1), (x + 1 < w).then(|| i + 1), (y > 0).then(|| i - w), (y + 1 < h).then(|| i + w)].into_iter().flatten()
}

/// Cómo se ve desde otra cámara: lo mismo que pintará la app. Para medir y para mirar. El alfa dice si había algo.
pub fn pinta(f: &Foto, k: Intrinsics, pose: Mat4, w: usize, h: usize) -> Vec<[f32; 4]> {
    let inv = pose.inverse();
    let mut out = vec![[0f32; 4]; w * h];
    for c in &f.capas {
        let cam: Vec<(Vec2, f32)> = c.pos.iter().map(|p| { let q = inv.transform_point3((*p).into()); (k.project(q).map_or(Vec2::NAN, |p| p.into()), q.z) }).collect();
        let img: Vec<[f32; 4]> = c.rgba.chunks_exact(4).map(|c| [c[0] as f32, c[1] as f32, c[2] as f32, c[3] as f32 / 255.0]).collect();
        // Dentro de una capa manda lo de delante.
        let mut z = vec![f32::MAX; w * h];
        let mut uv = vec![Vec2::NAN; w * h];
        for t in c.ix.chunks_exact(3) {
            let v = [cam[t[0] as usize], cam[t[1] as usize], cam[t[2] as usize]];
            if v.iter().any(|v| v.0.is_nan()) { continue }
            let ar = (v[1].0 - v[0].0).perp_dot(v[2].0 - v[0].0);
            if ar.abs() < 1e-9 { continue }
            let (lo, hi) = (v[0].0.min(v[1].0).min(v[2].0), v[0].0.max(v[1].0).max(v[2].0));
            for y in (lo.y - 0.5).ceil().max(0.0) as usize..=((hi.y - 0.5).floor().min(h as f32 - 1.0).max(-1.0) + 1.0) as usize {
                if y >= h { break }
                for x in (lo.x - 0.5).ceil().max(0.0) as usize..=((hi.x - 0.5).floor().min(w as f32 - 1.0).max(-1.0) + 1.0) as usize {
                    if x >= w { break }
                    let p = Vec2::new(x as f32 + 0.5, y as f32 + 0.5);
                    let a = (v[1].0 - p).perp_dot(v[2].0 - p) / ar;
                    let b = (v[2].0 - p).perp_dot(v[0].0 - p) / ar;
                    let g = 1.0 - a - b;
                    if a < -1e-5 || b < -1e-5 || g < -1e-5 { continue }
                    let q = [a / v[0].1, b / v[1].1, g / v[2].1];
                    let d = 1.0 / (q[0] + q[1] + q[2]);
                    let i = y * w + x;
                    if d < z[i] {
                        z[i] = d;
                        uv[i] = (0..3).map(|n| Vec2::from(c.uv[t[n] as usize]) * q[n]).sum::<Vec2>() * d;
                    }
                }
            }
        }
        out.par_iter_mut().zip(uv).for_each(|(o, uv)| {
            if uv.is_nan() { return }
            let c = lee_en(&img, c.w, c.h, uv.x * c.w as f32, uv.y * c.h as f32);
            (0..3).for_each(|n| o[n] = o[n] * (1.0 - c[3]) + c[n] * c[3]);
            o[3] = o[3].max(c[3]);
        });
    }
    out
}

/// Lee un dataset de la app y hace la foto 3D.
pub fn de_dataset(dataset: &Path, malla: Option<&Mesh>, a: &Ajustes, salvo: &[usize], sigue: &dyn Fn(f32) -> bool) -> Result<Option<Foto>, String> {
    let todas = crate::colmap::read_photos(dataset)?;
    let cuales: Vec<usize> = (0..todas.len()).filter(|i| !salvo.contains(i)).collect();
    let fotos: Vec<Photo> = todas.into_iter().enumerate().filter(|f| !salvo.contains(&f.0)).map(|f| f.1).collect();
    let mut a = *a;
    if let Some(c) = a.central { a.central = Some(cuales.iter().position(|i| *i == c).ok_or("no hay tantas fotos")?) }
    let r = hace(&Datos {
        imagen: &|i| crate::textura::lee_jpeg(&dataset.join("images").join(&fotos[i].name)),
        mascara: &|i| crate::recorte::read_mask(&dataset.join("masks").join(Path::new(&fotos[i].name).with_extension("png"))),
        prof: &|i| {
            let b = std::fs::read(dataset.join(format!("profundidad/{:05}.bin", cuales[i]))).ok()?;
            let u = |i: usize| b.get(4 * i..4 * i + 4).map_or(0, |b| u32::from_le_bytes([b[0], b[1], b[2], b[3]]) as usize);
            let (w, h) = (u(0), u(1));
            (w > 15 && h > 15 && b.len() == 8 + 4 * w * h).then(|| (b[8..].chunks_exact(4).map(|b| f32::from_le_bytes([b[0], b[1], b[2], b[3]])).map(|z| if z.is_finite() { z.max(0.0) } else { 0.0 }).collect(), w, h))
        },
        fotos: &fotos, malla,
    }, &a, sigue)?;
    Ok(r.map(|mut r| { r.central = cuales[r.central]; r }))
}

/// Escribe las capas en una carpeta: imágenes, `capas.bin` (relieves) y `capas.json`.
pub fn escribe(f: &Foto, dir: &Path) -> Result<(), String> {
    let mal = |e: std::io::Error| e.to_string();
    std::fs::create_dir_all(dir).map_err(mal)?;
    let mut b: Vec<u8> = b"ESCCAPA1".to_vec();
    let mut n = |v: &[f32]| b.extend(v.iter().flat_map(|v| v.to_le_bytes()));
    let m = f.cam_a_mundo;
    n(&m.w_axis.truncate().to_array());
    n(&m.x_axis.truncate().to_array());
    n(&(-m.y_axis.truncate()).to_array());
    n(&m.z_axis.truncate().to_array());
    n(&f.sujeto.to_array());
    // El campo, con el centro de la foto en medio: la app no puede descentrarlo.
    n(&[2.0 * (0.5 * f.w as f32 / f.k.fx).atan(), 2.0 * (0.5 * f.h as f32 / f.k.fy).atan(), f.giro, f.visto]);
    b.extend((f.capas.len() as u32).to_le_bytes());
    for c in &f.capas {
        let mut nombre = [0u8; 32];
        nombre[..c.nombre.len()].copy_from_slice(c.nombre.as_bytes());
        b.extend(nombre);
        b.extend([c.transparente as u32, c.pos.len() as u32, c.ix.len() as u32].iter().flat_map(|v| v.to_le_bytes()));
        b.extend(c.pos.iter().flatten().flat_map(|v| v.to_le_bytes()));
        b.extend(c.uv.iter().flatten().flat_map(|v| v.to_le_bytes()));
        b.extend(c.ix.iter().flat_map(|v| v.to_le_bytes()));
        let ruta = dir.join(&c.nombre);
        if c.transparente {
            let mut e = png::Encoder::new(std::io::BufWriter::new(std::fs::File::create(&ruta).map_err(mal)?), c.w as u32, c.h as u32);
            e.set_color(png::ColorType::Rgba);
            e.set_compression(png::Compression::Fast);
            e.write_header().and_then(|mut w| w.write_image_data(&c.rgba)).map_err(|e| e.to_string())?;
        } else {
            let rgb: Vec<u8> = c.rgba.chunks_exact(4).flat_map(|c| [c[0], c[1], c[2]]).collect();
            std::fs::write(&ruta, crate::glb::jpeg(&rgb, c.w, c.h, 93).map_err(mal)?).map_err(mal)?;
        }
    }
    std::fs::write(dir.join("capas.bin"), b).map_err(mal)?;
    let q: Vec<String> = f.capas.iter().map(|c| format!("\"{}\"", c.nombre)).collect();
    std::fs::write(dir.join("capas.json"), format!("{{\"version\":1,\"central\":{},\"ancho\":{},\"alto\":{},\"giro\":{},\"visto\":{},\"capas\":[{}]}}", f.central, f.w, f.h, f.giro, f.visto, q.join(","))).map_err(mal)
}

// ───────────────────────────── Para Swift (include/foto_capas.h) ─────────────────────────────

use std::ffi::{CStr, CString, c_char, c_void};

#[repr(C)]
#[derive(Clone, Copy)]
pub struct EscCapasAjustes {
    central: i32,
    lado: u32,
    margen: f32,
}

#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct EscCapasInfo {
    ojo: [f32; 3],
    derecha: [f32; 3],
    arriba: [f32; 3],
    delante: [f32; 3],
    sujeto: [f32; 3],
    campo: [f32; 2],
    giro: f32,
    visto: f32,
    capas: u32,
}

#[repr(C)]
pub struct EscCapa {
    imagen: *const c_char,
    transparente: u8,
    posiciones: *const f32,
    uv: *const f32,
    indices: *const u32,
    vertices: u32,
    triangulos: u32,
}

struct Abierta {
    imagen: CString,
    transparente: bool,
    pos: Vec<f32>,
    uv: Vec<f32>,
    ix: Vec<u32>,
}

pub struct EscCapas {
    info: EscCapasInfo,
    capas: Vec<Abierta>,
}

fn abre(b: &[u8]) -> Option<EscCapas> {
    let mut b = b.strip_prefix(b"ESCCAPA1")?;
    let mut toma = |n: usize| { let r = b.get(..n)?; b = &b[n..]; Some(r) };
    let u = |b: &[u8]| -> Vec<u32> { b.chunks_exact(4).map(|b| u32::from_le_bytes([b[0], b[1], b[2], b[3]])).collect() };
    let v: Vec<f32> = u(toma(76)?).into_iter().map(f32::from_bits).collect();
    let t = |i: usize| [v[i], v[i + 1], v[i + 2]];
    let n = u(toma(4)?)[0];
    let info = EscCapasInfo { ojo: t(0), derecha: t(3), arriba: t(6), delante: t(9), sujeto: t(12), campo: [v[15], v[16]], giro: v[17], visto: v[18], capas: n };
    let mut capas = vec![];
    for _ in 0..n {
        let imagen = CStr::from_bytes_until_nul(toma(32)?).ok()?.to_owned();
        let c = u(toma(12)?);
        let (nv, ni) = (c[1] as usize, c[2] as usize);
        let f = |b: &[u8]| u(b).into_iter().map(f32::from_bits).collect();
        let a = Abierta { imagen, transparente: c[0] != 0, pos: f(toma(nv.checked_mul(12)?)?), uv: f(toma(nv.checked_mul(8)?)?), ix: u(toma(ni.checked_mul(4)?)?) };
        if a.ix.iter().any(|i| *i as usize >= nv) { return None }
        capas.push(a);
    }
    Some(EscCapas { info, capas })
}

/// # Safety
/// Punteros como dice `foto_capas.h`.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_foto_capas(
    dataset: *const c_char, malla: *const crate::ffi::EscMesh, ajustes: *const EscCapasAjustes, salida: *const c_char, progreso: crate::textura_ffi::EscTexturaProgreso,
    usuario: *mut c_void, error: *mut c_char, cabe: usize,
) -> i32 {
    let falla = |t: &str| {
        if !error.is_null() && cabe > 0 {
            let n = (0..=t.len().min(cabe - 1)).rev().find(|n| t.is_char_boundary(*n)).unwrap_or(0);
            unsafe {
                std::ptr::copy_nonoverlapping(t.as_ptr(), error.cast(), n);
                *error.add(n) = 0;
            }
        }
        -1
    };
    if dataset.is_null() || salida.is_null() { return falla("faltan datos") }
    let (Ok(d), Ok(s)) = (unsafe { CStr::from_ptr(dataset) }.to_str(), unsafe { CStr::from_ptr(salida) }.to_str()) else { return falla("faltan datos") };
    let mut a = Ajustes::default();
    if let Some(q) = unsafe { ajustes.as_ref() } {
        a.central = usize::try_from(q.central).ok();
        if q.lado > 0 { a.lado = (q.lado as usize).clamp(256, 8192) }
        if q.margen >= 0.0 { a.margen = q.margen.min(1.0) }
    }
    let m = if malla.is_null() { None } else { unsafe { crate::planos::leer(malla) }.map(|mut m| { m.recompute_normals(); m }) };
    let sigue = |x: f32| progreso.is_none_or(|f| unsafe { f(x, usuario) } != 0);
    match de_dataset(Path::new(d), m.as_ref(), &a, &[], &sigue) {
        Ok(Some(f)) => escribe(&f, Path::new(s)).map_or_else(|e| falla(&e), |_| 0),
        Ok(None) => 1,
        Err(e) => falla(&e),
    }
}

/// # Safety
/// `carpeta` termina en cero.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_capas_abre(carpeta: *const c_char) -> *mut EscCapas {
    if carpeta.is_null() { return std::ptr::null_mut() }
    let Ok(d) = unsafe { CStr::from_ptr(carpeta) }.to_str() else { return std::ptr::null_mut() };
    std::fs::read(Path::new(d).join("capas.bin")).ok().and_then(|b| abre(&b)).map_or(std::ptr::null_mut(), |c| Box::into_raw(Box::new(c)))
}

/// # Safety
/// `c` es de `esc_capas_abre` o NULL.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_capas_free(c: *mut EscCapas) {
    if !c.is_null() { drop(unsafe { Box::from_raw(c) }) }
}

/// # Safety
/// `c` es de `esc_capas_abre`.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_capas_info(c: *const EscCapas, salida: *mut EscCapasInfo) {
    if let (Some(c), Some(s)) = unsafe { (c.as_ref(), salida.as_mut()) } { *s = c.info }
}

/// # Safety
/// `c` es de `esc_capas_abre`.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_capas_capa(c: *const EscCapas, i: u32, salida: *mut EscCapa) -> u8 {
    let (Some(c), Some(s)) = (unsafe { (c.as_ref(), salida.as_mut()) }) else { return 0 };
    let Some(a) = c.capas.get(i as usize) else { return 0 };
    *s = EscCapa { imagen: a.imagen.as_ptr(), transparente: a.transparente as u8, posiciones: a.pos.as_ptr(), uv: a.uv.as_ptr(), indices: a.ix.as_ptr(), vertices: a.pos.len() as u32 / 3, triangulos: a.ix.len() as u32 / 3 };
    1
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Bola de 30 cm a 1,5 m delante de una pared con dibujo, vista desde nueve sitios.
    fn escena() -> (Vec<Photo>, Vec<Imagen>, Vec<Vec<u8>>, Vec<Vec<f32>>) {
        let (w, h) = (320usize, 240usize);
        let k = Intrinsics { fx: 260.0, fy: 260.0, cx: 160.0, cy: 120.0 };
        let mut r = (vec![], vec![], vec![], vec![]);
        for n in 0..9 {
            let ojo = Vec3::new((n as f32 - 4.0) * 0.1, 0.02 * (n % 2) as f32, 0.0);
            // OpenCV: y hacia abajo, z hacia delante (−z del mundo).
            let pose = Mat4::from_cols(Vec3::X.extend(0.0), Vec3::NEG_Y.extend(0.0), Vec3::NEG_Z.extend(0.0), ojo.extend(1.0));
            let (mut rgb, mut m, mut z) = (vec![], vec![], vec![]);
            for i in 0..w * h {
                let d = pose.transform_vector3(k.unproject((i % w) as f32 + 0.5, (i / w) as f32 + 0.5, 1.0));
                let o = ojo - Vec3::new(0.0, 0.0, -1.5);
                let (a, b, c) = (d.dot(d), d.dot(o), o.dot(o) - 0.09);
                let q = b * b - a * c;
                let (t, bola) = if q > 0.0 { ((-b - q.sqrt()) / a, true) } else { (3.0, false) };
                let p = ojo + d * t;
                rgb.extend(if bola { [200, 60, 40] } else { [(128.0 + 90.0 * (p.x * 9.0).sin()) as u8, (128.0 + 90.0 * (p.y * 7.0).cos()) as u8, 90] });
                m.push(bola as u8 * 255);
                z.push(t);
            }
            r.0.push(Photo { name: format!("{n}.jpg"), width: w as u32, height: h as u32, intrinsics: k, cam_to_world: pose });
            r.1.push(Imagen { w, h, rgb });
            r.2.push(m);
            r.3.push(z);
        }
        r
    }

    #[test]
    fn de_frente_es_la_foto_y_de_lado_se_ve_lo_que_tapaba() {
        let (fotos, imagen, mascara, prof) = escena();
        let (w, h) = (320, 240);
        let d = Datos {
            fotos: &fotos, imagen: &|i| Ok(Imagen { w, h, rgb: imagen[i].rgb.clone() }), mascara: &|i| Some((mascara[i].clone(), w, h)), prof: &|i| Some((prof[i].clone(), w, h)), malla: None,
        };
        let f = hace(&d, &Ajustes::default(), &|_| true).unwrap().unwrap();
        assert_eq!((f.central, f.w, f.h), (4, w, h));
        assert!((f.sujeto - Vec3::new(0.0, 0.0, -1.25)).length() < 0.05, "{:?}", f.sujeto);
        let dif = |n: usize, borde: bool| {
            let v = pinta(&f, fotos[n].intrinsics, fotos[n].cam_to_world, w, h);
            assert!(v.iter().filter(|c| c[3] < 0.99).count() * 200 < v.len());
            let e: Vec<f32> = (0..w * h).filter(|i| borde || mascara[n][*i] == 0).map(|i| (0..3).map(|k| (v[i][k] - imagen[n].rgb[3 * i + k] as f32).abs()).sum::<f32>() / 3.0).collect();
            e.iter().sum::<f32>() / e.len() as f32
        };
        assert!(dif(4, true) < 1.5, "de frente {}", dif(4, true));
        // Desde 10 cm al lado asoma pared que la central no veía.
        assert!(dif(3, true) < 5.0 && dif(5, false) < 4.0, "de lado {} {}", dif(3, true), dif(5, false));
        // Arriba y abajo del margen no lo ve ninguna: solo cuenta lo de los lados y lo de detrás.
        assert!(f.visto > 0.25 && f.giro > 0.05, "{} {}", f.visto, f.giro);
        // Se guarda y se vuelve a abrir igual.
        let dir = std::env::temp_dir().join(format!("escaner_capas_{}", std::process::id()));
        escribe(&f, &dir).unwrap();
        let b = std::fs::read(dir.join("capas.bin")).unwrap();
        let q = abre(&b).unwrap();
        assert!(q.capas.len() == f.capas.len() && q.info.capas as usize == f.capas.len() && (q.info.giro - f.giro).abs() < 1e-6);
        assert!(q.capas.iter().zip(&f.capas).all(|(a, b)| a.pos.len() == 3 * b.pos.len() && a.ix == b.ix && a.imagen.to_str() == Ok(&b.nombre) && dir.join(&b.nombre).is_file()));
        assert!(q.capas.last().unwrap().transparente && abre(&b[..b.len() - 4]).is_none());
        std::fs::remove_dir_all(&dir).unwrap();
        assert!(hace(&d, &Ajustes::default(), &|_| false).unwrap().is_none());
    }

    #[test]
    fn corta_en_los_saltos_y_no_en_las_cuestas() {
        let k = Intrinsics { fx: 50.0, fy: 50.0, cx: 10.0, cy: 5.0 };
        let hace = |d: &dyn Fn(usize) -> f32| { let mut c = Capa::default(); relieve(&mut c, &(0..200).map(|i| d(i % 20)).collect::<Vec<_>>(), 20, 10, 0, 0, 20, 10, 0.05, &k, Mat4::IDENTITY, |_| true); c };
        assert_eq!(hace(&|x| 0.5 + 0.01 * x as f32).pos.len(), 21 * 11);
        let c = hace(&|x| if x < 10 { 0.5 } else { 1.0 });
        assert_eq!((c.pos.len(), c.ix.len()), (22 * 11, 200 * 6));
        // Lo alargado pasa por debajo de lo de delante, y solo los pasos pedidos.
        let (v, es) = prolonga(&(0..200).map(|i| if i % 20 < 10 { 0.5 } else { 1.0 }).collect::<Vec<_>>(), 0.05, 20, 10, 4);
        assert!((0..200).all(|i| es[i] == (10..14).contains(&(i % 20)) && (!es[i] || v[i] == 0.5)));
    }
}
