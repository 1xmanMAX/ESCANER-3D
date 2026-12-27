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
    /// Cuánto relieve propio conserva el fondo: 1 = el medido, 0 = un mural liso. La figura conserva siempre el suyo.
    pub fondo: f32,
    /// Partir la figura en capas donde haya aire entre sus partes: para objetos. En una persona dejaría un relleno liso junto al brazo.
    pub partes: bool,
}

impl Default for Ajustes {
    fn default() -> Self {
        Self { central: None, lado: 2048, margen: 0.15, fondo: 0.0, partes: false }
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
    /// Dónde cae su esquina en el lienzo (píxeles).
    pub en: (usize, usize),
    pub pos: Vec<[f32; 3]>,
    pub uv: Vec<[f32; 2]>,
    pub ix: Vec<u32>,
}

pub struct Foto {
    pub central: usize,
    pub k: Intrinsics,
    pub w: usize,
    pub h: usize,
    /// Lo que asoma el lienzo por cada lado de la foto (píxeles).
    pub margen: usize,
    pub cam_a_mundo: Mat4,
    pub sujeto: Vec3,
    pub giro: f32,
    pub visto: f32,
    /// Fotos que casan con la central: las que se han usado.
    pub casan: usize,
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
        _ => {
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
    // Un trozo de la máscara cortado por el marco y suelto del sujeto es fondo: como figura saldría roto. Solo si no lo toca en la foto: por la distancia no se
    // puede saber, porque una mano o una rodilla adelantadas están tan lejos del cuerpo como una silla de otra.
    let (mut alfa, mut ag) = (alfa, ag);
    let sueltos = trozos(&ag, gw, gh);
    if sueltos.len() > 1 {
        let marco = |i: usize| { let (x, y) = (i % gw * celda, i / gw * celda); x < mar + 2 * celda || y < mar + 2 * celda || x + 3 * celda > mar + fw || y + 3 * celda > mar + fh };
        let mut q = vec![false; gw * gh];
        sueltos[1..].iter().filter(|t| t.iter().filter(|i| marco(**i)).count() >= 3).flatten().for_each(|i| q[*i] = true);
        if q.contains(&true) {
            alfa.par_iter_mut().enumerate().for_each(|(i, a)| if q[i / w / celda * gw + i % w / celda] { *a = 0.0 });
            ag = reduce(&alfa.iter().map(|a| [*a]).collect::<Vec<_>>(), w, h, gw, gh);
        }
    }
    let (pieza, piezas) = if a.partes { separa_piezas(&ag, &ve, gw, gh) } else { (vec![NINGUNA; gw * gh], vec![]) };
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
    // Cada pieza, con sus medidas: entre dos a distinta distancia no hay goma.
    let suyo = |p: usize| -> Vec<f32> {
        let q: Vec<f32> = if piezas.len() < 2 { pf.clone() } else { (0..gw * gh).map(|i| if pieza[i] == p as u8 && (ve[i] / piezas[p] - 1.0).abs() < 0.6 { pf[i] } else { 0.0 }).collect() };
        suave(&ve.iter().map(|v| [*v]).collect::<Vec<_>>(), &q, Some(&lazo), gw, gh, 60).into_iter().map(|v| v[0]).collect()
    };
    let relieves: Vec<Vec<f32>> = (0..piezas.len().max(1)).map(suyo).collect();
    let cf: Vec<f32> = (0..gw * gh).map(|i| relieves[if pieza[i] == NINGUNA { 0 } else { pieza[i] as usize }][i]).collect();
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
    let corta = SALTO * medio;
    for _ in 0..2 { cb = dos_lados(&cb, corta, gw, gh) }
    cb = sin_islas(&cb, corta, 40, gw, gh);
    for _ in 0..2 { cb = al_borde(&cb, &foto_g, &fuera, corta, gw, gh) }
    let cb = sin_islas(&cb, corta, 40, gw, gh);
    // Para buscar en las otras fotos, el borde de un mueble es del mueble.
    let ancho: Vec<f32> = (0..gw * gh).map(|i| vecinas(i, gw, gh).map(|j| cb[j]).filter(|v| *v > cb[i] + corta).fold(cb[i], f32::max)).collect();
    let todo = vec![false; gw * gh];
    let Some(casan) = encajes(d, c, &base, &falta, &ancho, celda, k, pose, w, h, &|x| sigue(0.3 + 0.2 * x))? else { return Ok(None) };
    let Some((fondo, visto)) = completa(d, c, &base, &falta, &todo, &casan, &ancho, celda, k, pose, w, h, &|x| sigue(0.5 + 0.25 * x))? else { return Ok(None) };
    // El fondo, casi como un mural: lo que separa figura y fondo se conserva; lo que se abriría entre un mueble y la pared, se reduce. Los colores ya se han
    // buscado con las distancias de verdad.
    let mural = mural(&cb, gw, gh);
    let real = |i: usize, c: f32| mural[i] + (c - mural[i]) / a.fondo.max(0.02);
    let cb: Vec<f32> = (0..gw * gh).map(|i| {
        let v = (mural[i] + (cb[i] - mural[i]) * a.fondo.max(0.02)).max(1.0 / LEJOS);
        // Siempre por detrás de la figura.
        if fuera[i] <= 1.0 { v.min(cf[i] * 0.97) } else { v }
    }).collect();
    // Detrás de los muebles: la superficie del fondo sigue unos centímetros por debajo de ellos. Y los muebles, unas celdas por fuera de su borde, donde
    // la transparencia los recorta por el contorno de la foto y no por las celdas.
    let (bajo, crece) = prolonga(&cb, corta, gw, gh, gw.max(gh) / 16);
    let (alto, sube) = prolonga(&cb.iter().map(|c| -c).collect::<Vec<_>>(), corta, gw, gh, ORLA);
    let alto: Vec<f32> = alto.into_iter().map(|c| -c).collect();
    // La última celda de la orla no lleva mueble: ahí se ve ya lo de detrás.
    let lleva: Vec<bool> = (0..gw * gh).map(|i| sube[i] && vecinas(i, gw, gh).all(|j| (alto[i] - alto[j]).abs() <= corta)).collect();
    let tras = if crece.iter().filter(|c| **c).count() > 20 {
        let muebles = recorte(&crece, &sube, &lleva, &cb, corta, &fondo, celda, w, h);
        // Por detrás hace falta otro color solo donde de verdad hay un mueble delante.
        let falta: Vec<bool> = (0..w * h).map(|i| { let c = i / w / celda * gw + i % w / celda; (crece[c] || sube[c]) && muebles[i] > 0.02 }).collect();
        // Lo de encima no sirve ni como borde ni como color.
        let ajeno: Vec<bool> = (0..gw * gh).map(|i| !crece[i] && vecinas(i, gw, gh).any(|j| crece[j] && cb[i] > bajo[j] + corta)).collect();
        let de_verdad: Vec<f32> = bajo.iter().enumerate().map(|(i, c)| real(i, *c).clamp(1.0 / LEJOS, 10.0)).collect();
        let Some((c, _)) = completa(d, c, &fondo, &falta, &ajeno, &casan, &de_verdad, celda, k, pose, w, h, &|x| sigue(0.75 + 0.2 * x))? else { return Ok(None) };
        Some((c, muebles))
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
    if let Some((t, _)) = &tras {
        // Solo se ve junto a los saltos; lo demás, liso, no ocupa.
        let lejos = distancia(|i| crece[i] || sube[i], gw, gh);
        let liso = caja(&reduce(t, w, h, gw, gh), gw, gh, 3);
        let t: Vec<C3> = (0..w * h).into_par_iter().map(|i| {
            let (x, y) = (i % w, i / w);
            let d = lejos[y / celda * gw + x / celda];
            if d <= 3.0 { t[i] } else { mezcla(t[i], lee_en(&liso, gw, gh, (x as f32 + 0.5) / celda as f32, (y as f32 + 0.5) / celda as f32), ((d - 3.0) / 4.0).min(1.0)) }
        }).collect();
        let mut q = opaca("detras.jpg", &t);
        // Entera y sin cortes: así no queda ningún agujero.
        relieve(&mut q, &bajo, gw, gh, 0, 0, gw, gh, f32::MAX, &kg, pose, |_| true, 0.0);
        aligera(&mut q, k, pose, medio, 20_000);
        capas.push(q);
    }
    let mut q = opaca("fondo.jpg", &fondo);
    // Un cuarto de píxel de lo que se mueve al girar 12 grados, a 1000 píxeles.
    let liso = 0.25 * (fw.max(fh) as f32 / 1000.0).max(1.0) * medio / (k.fx * 12f32.to_radians().tan());
    if let Some((_, m)) = &tras {
        q.transparente = true;
        q.rgba.par_chunks_exact_mut(4).zip(m).for_each(|(c, m)| c[3] = (m * 255.0).round() as u8);
        relieve(&mut q, &alto, gw, gh, 0, 0, gw, gh, corta, &kg, pose, |i| !sube[i] || lleva[i], liso);
    } else {
        relieve(&mut q, &cb, gw, gh, 0, 0, gw, gh, corta, &kg, pose, |_| true, liso);
    }
    let giro = cabe(&q, kf, pose, pose.transform_point3(Vec3::Z / medio), fw, fh);
    capas.push(q);
    let hay = distancia(|i| ag[i][0] > 0.0, gw, gh);
    // De atrás a delante.
    let mut orden: Vec<usize> = (0..piezas.len().max(1)).collect();
    orden.sort_by(|a, b| piezas.get(*a).unwrap_or(&0.0).total_cmp(piezas.get(*b).unwrap_or(&0.0)));
    // Transparencia de lo que está en esa pieza o más cerca, llevada al borde de la foto.
    let r = (w.max(h) / 1000).max(1);
    let (ra, rb) = (w / r, h / r);
    let guia = if orden.len() > 1 { reduce(&base, w, h, ra, rb) } else { vec![] };
    let desde: Vec<Vec<f32>> = (0..=orden.len()).map(|n| {
        if n == 0 { return vec![] }
        let m: Vec<[f32; 1]> = (0..gw * gh).map(|i| [orden[n..].iter().any(|p| pieza[i] == *p as u8) as u8 as f32]).collect();
        if n == orden.len() { return vec![0.0; cw * ch] }
        let e = r as f32 / celda as f32;
        let m: Vec<f32> = (0..ra * rb).into_par_iter().map(|i| lee_en(&m, gw, gh, ((i % ra) as f32 + 0.5) * e, ((i / ra) as f32 + 0.5) * e)[0]).collect();
        let g: Vec<[f32; 1]> = contorno(&m, &guia, ra, rb, (2.0 / e).round().max(2.0) as usize).into_iter().map(|g| [g]).collect();
        (0..cw * ch).into_par_iter().map(|i| { let j = corte(i); lee_en(&g, ra, rb, ((j % w) as f32 + 0.5) / r as f32, ((j / w) as f32 + 0.5) / r as f32)[0] }).collect()
    }).collect();
    for (n, &p) in orden.iter().enumerate() {
        let mut fig = Capa { nombre: if n == 0 { "figura.jpg".into() } else { format!("figura{n}.jpg") }, en: (x0, y0), w: cw, h: ch, rgba: rgba.clone(), transparente: true, ..Default::default() };
        let contorno_f = distancia(|i| ag[i][0] < 0.98, gw, gh);
        let mut cubre: Vec<bool> = hay.iter().map(|h| *h <= 1.5).collect();
        if orden.len() > 1 {
            let suya = distancia(|i| pieza[i] == p as u8, gw, gh);
            // Un poco por detrás de lo que la tapa, con el color de su orilla.
            let largo = gw.max(gh) as f32 / 45.0;
            let lejos: Vec<[f32; 1]> = caja(&suya.iter().map(|d| [*d]).collect::<Vec<_>>(), gw, gh, 1);
            let peso: Vec<f32> = (0..cw * ch).map(|i| { let j = corte(i); (alfa[j] > 0.98 && desde[n + 1][i] < 0.02 && pieza[j / w / celda * gw + j % w / celda] == p as u8) as u8 as f32 }).collect();
            let relleno = suave(&rgba.chunks_exact(4).map(|c| [c[0] as f32, c[1] as f32, c[2] as f32]).collect::<Vec<_>>(), &peso, None, cw, ch, 4);
            fig.rgba.par_chunks_exact_mut(4).enumerate().for_each(|(i, c)| {
                let j = corte(i);
                let delante = desde[n + 1][i];
                let yo = if n == 0 { 1.0 } else { desde[n][i] };
                // Entre celdas, y desvaneciéndose: sin escalera donde se acaba.
                let d = lee_en(&lejos, gw, gh, ((j % w) as f32 + 0.5) / celda as f32, ((j / w) as f32 + 0.5) / celda as f32)[0];
                let queda = 1.0 - ((d / largo - 0.4) / 0.6).clamp(0.0, 1.0);
                // Fuera de su sitio solo sigue por detrás de otra; en el contorno de esa otra contra el fondo, no.
                let a = if (delante > 0.2 && contorno_f[j / w / celda * gw + j % w / celda] <= 2.0) || (d > 1.0 && delante < 0.5) { 0.0 } else { yo * queda };
                let l = [c[0] as f32, c[1] as f32, c[2] as f32];
                // Solo bajo la otra: junto a su borde, el color es el de la foto.
                let m = mezcla(l, relleno[i], ((delante - 0.5) * 2.0).clamp(0.0, 1.0));
                (0..3).for_each(|k| c[k] = m[k] as u8);
                c[3] = (c[3] as f32 * a).round() as u8;
            });
            cubre.iter_mut().zip(&suya).for_each(|(c, s)| *c &= *s <= largo + 1.0);
        }
        relieve(&mut fig, &relieves[p], gw, gh, x0 / celda, y0 / celda, cw / celda, ch / celda, f32::MAX, &kg, pose, |i| cubre[i], 0.0);
        aligera(&mut fig, k, pose, medio, 30_000);
        capas.push(fig);
    }
    let sujeto = pose.transform_point3(Vec3::Z / medio);
    if !sigue(1.0) { return Ok(None) }
    Ok(Some(Foto { central: c, k: kf, w: fw, h: fh, margen: mar, cam_a_mundo: pose, sujeto, giro, visto, casan: casan.iter().flatten().count(), capas }))
}

/// Malla de una capa: un vértice por esquina de celda, a la cercanía media de las que la rodean. Entre dos celdas a más de `corta` no hay unión.
#[allow(clippy::too_many_arguments)]
fn relieve(c: &mut Capa, d: &[f32], gw: usize, gh: usize, x0: usize, y0: usize, cw: usize, ch: usize, corta: f32, k: &Intrinsics, pose: Mat4, hay: impl Fn(usize) -> bool, liso: f32) {
    let mut de = vec![[u32::MAX; 4]; (cw + 1) * (ch + 1)];
    let lado = if liso > 0.0 { bloques_lisos(d, gw, gh, x0, y0, cw, ch, c.w as f32 / cw as f32, corta, liso, &hay) } else { vec![1; cw * ch] };
    // Esquinas que usa algún bloque: si caen en el lado de otro mayor, este también pasa por ellas, y no quedan rendijas.
    let mut usada = vec![false; (cw + 1) * (ch + 1)];
    for n in (0..cw * ch).filter(|&n| lado[n] > 0 && hay((y0 + n / cw) * gw + x0 + n % cw)) {
        let (i, j, l) = (n % cw, n / cw, lado[n] as usize);
        for (a, b) in [(i, j), (i + l, j), (i, j + l), (i + l, j + l)] { usada[b * (cw + 1) + a] = true }
    }
    for j in 0..ch {
        for i in 0..cw {
            let yo = (y0 + j) * gw + x0 + i;
            let l = lado[j * cw + i] as usize;
            if l == 0 || !hay(yo) { continue }
            let mut pon = |c: &mut Capa, i: usize, j: usize| {
                // Las cuatro celdas de la esquina que son de la misma superficie que esta.
                let mut suyas = [false; 4];
                let (mut s, mut n) = (0.0, 0.0);
                for (q, si) in suyas.iter_mut().enumerate() {
                    let (p, q) = ((x0 + i + q % 2).wrapping_sub(1), (y0 + j + q / 2).wrapping_sub(1));
                    // En un bloque no hay saltos: su esquina lejana puede ser muy distinta de su primera celda solo por la cuesta.
                    if p < gw && q < gh && (l > 1 || (d[q * gw + p] - d[yo]).abs() <= corta) && (hay(q * gw + p) || corta == f32::MAX) { *si = true; s += d[q * gw + p]; n += 1.0 }
                }
                let e = j * (cw + 1) + i;
                let g = suyas.iter().position(|s| *s).unwrap();
                if de[e][g] == u32::MAX {
                    de[e][g] = c.pos.len() as u32;
                    c.pos.push(pose.transform_point3(k.unproject((x0 + i) as f32, (y0 + j) as f32, n / s)).to_array());
                    c.uv.push([i as f32 / cw as f32, j as f32 / ch as f32]);
                }
                de[e][g]
            };
            // El contorno, en el sentido de los triángulos: bajando por la izquierda.
            let vuelta: Vec<(usize, usize)> = (0..l).map(|k| (i, j + k)).chain((0..l).map(|k| (i + k, j + l))).chain((0..l).map(|k| (i + l, j + l - k))).chain((0..l).map(|k| (i + l - k, j)))
                .filter(|(a, b)| usada[b * (cw + 1) + a]).collect();
            let v: Vec<u32> = vuelta.iter().map(|&(a, b)| pon(c, a, b)).collect();
            if v.len() == 4 {
                c.ix.extend([v[0], v[1], v[3], v[3], v[1], v[2]]);
            } else {
                let m = pon(c, i + l / 2, j + l / 2);
                (0..v.len()).for_each(|n| c.ix.extend([m, v[n], v[(n + 1) % v.len()]]));
            }
        }
    }
}

/// Celdas que se pueden pintar juntas, en cuadrados de hasta 16: sin saltos dentro ni alrededor, y sin apartarse más de `liso` de un plano. Los vértices que
/// quedan no se mueven: vista de frente, la foto sigue exacta. Devuelve el lado del cuadrado en su primera celda y 0 en las demás.
#[allow(clippy::too_many_arguments)]
fn bloques_lisos(d: &[f32], gw: usize, gh: usize, x0: usize, y0: usize, cw: usize, ch: usize, celda: f32, corta: f32, liso: f32, hay: &impl Fn(usize) -> bool) -> Vec<u8> {
    let mut l = vec![1u8; cw * ch];
    let esquina = |x: usize, y: usize| -> f32 {
        let (mut s, mut n) = (0.0, 0.0);
        for q in 0..4 { let (p, q) = ((x + q % 2).wrapping_sub(1), (y + q / 2).wrapping_sub(1)); if p < gw && q < gh { s += d[q * gw + p]; n += 1.0 } }
        s / n
    };
    for t in [16usize, 8, 4, 2] {
        for j in (0..(ch + 1).saturating_sub(t)).step_by(t) {
            for i in (0..(cw + 1).saturating_sub(t)).step_by(t) {
                if (0..t * t).any(|q| l[(j + q / t) * cw + i + q % t] != 1) { continue }
                let (x, y) = (x0 + i, y0 + j);
                let junto = (y.saturating_sub(1)..(y + t + 1).min(gh)).all(|b| (x.saturating_sub(1)..(x + t + 1).min(gw)).all(|a| {
                    let q = b * gw + a;
                    hay(q) && (a + 1 >= gw || (d[q + 1] - d[q]).abs() <= 0.5 * corta) && (b + 1 >= gh || (d[q + gw] - d[q]).abs() <= 0.5 * corta)
                }));
                if !junto { continue }
                let e = [esquina(x, y), esquina(x + t, y), esquina(x, y + t), esquina(x + t, y + t)];
                // La foto se reparte por el triángulo, no por la vista: si está inclinado, por dentro se corre L·Δ/4 píxeles. Que no se note.
                let (lo, hi) = e.iter().fold((f32::MAX, 0f32), |m, v| (m.0.min(*v), m.1.max(*v)));
                if t as f32 * celda * (hi / lo.max(1e-6) - 1.0) * 0.25 > 0.12 { continue }
                // Los dos triángulos, como los pinta `relieve`: la diagonal une la segunda y la tercera.
                let plano = |a: usize, b: usize| { let (u, v) = (a as f32 / t as f32, b as f32 / t as f32); if u + v <= 1.0 { e[0] + (e[1] - e[0]) * u + (e[2] - e[0]) * v } else { e[3] + (e[2] - e[3]) * (1.0 - u) + (e[1] - e[3]) * (1.0 - v) } };
                if !(0..=t).all(|b| (0..=t).all(|a| (esquina(x + a, y + b) - plano(a, b)).abs() <= liso)) { continue }
                (0..t * t).for_each(|q| l[(j + q / t) * cw + i + q % t] = 0);
                l[j * cw + i] = t as u8;
            }
        }
    }
    l
}

/// Quita los triángulos que no hacen falta. Se mide en la vista: píxeles, y lo que se movería cada punto al girar 12 grados.
fn aligera(c: &mut Capa, k: Intrinsics, pose: Mat4, sujeto: f32, tope: u32) {
    let (inv, fondo) = (pose.inverse(), k.fx / sujeto * 12f32.to_radians().tan());
    // En milésimas: el aligerado está pensado para metros.
    let mut m = Mesh { positions: c.pos.iter().map(|p| { let q = inv.transform_point3((*p).into()); let (x, y) = k.project(q).unwrap_or_default(); [x * 1e-3, y * 1e-3, fondo / q.z * 1e-3] }).collect(), indices: c.ix.clone(), ..Default::default() };
    m.colors = vec![[128; 3]; m.positions.len()];
    m.recompute_normals();
    let error = 0.3e-3 * (c.w.max(c.h) as f32 / 1300.0).max(0.5);
    let m = crate::simplificar::simplificar(&m, crate::simplificar::ParamsLigera { error_max: error, color_max: -1.0, triangulos: 0, angulo_canto: 0.0 });
    // Si aún son muchos, más error: el tope manda.
    let m = if m.indices.len() / 3 > tope as usize { crate::simplificar::simplificar(&m, crate::simplificar::ParamsLigera { error_max: 4.0 * error, color_max: -1.0, triangulos: tope, angulo_canto: 0.0 }) } else { m };
    let (ex, ey) = (c.en.0 as f32, c.en.1 as f32);
    c.uv = m.positions.iter().map(|p| [((p[0] * 1e3 - ex) / c.w as f32).clamp(0.0, 1.0), ((p[1] * 1e3 - ey) / c.h as f32).clamp(0.0, 1.0)]).collect();
    c.pos = m.positions.iter().zip(&c.uv).map(|(p, u)| pose.transform_point3(k.unproject(u[0] * c.w as f32 + ex, u[1] * c.h as f32 + ey, fondo / (p[2] * 1e3))).to_array()).collect();
    c.ix = m.indices;
}

/// Celdas que un mueble se alarga por fuera de su borde para recortarlo con la foto.
const ORLA: usize = 3;

/// Transparencia del fondo: 1 salvo por fuera del borde de los muebles, que sigue el de la foto. `crece`: celdas del mueble junto al salto; `sube`: las de fuera.
#[allow(clippy::too_many_arguments)]
fn recorte(crece: &[bool], sube: &[bool], lleva: &[bool], cerca: &[f32], corta: f32, foto: &[C3], celda: usize, w: usize, h: usize) -> Vec<f32> {
    let (gw, gh) = (w / celda, h / celda);
    // A unos 1300 píxeles basta, y ocupa mucho menos.
    let r = (w.max(h) / 1000).max(1);
    let (a, b) = (w / r, h / r);
    let m: Vec<[f32; 1]> = crece.iter().map(|c| [*c as u8 as f32]).collect();
    let e = r as f32 / celda as f32;
    let m: Vec<f32> = (0..a * b).into_par_iter().map(|i| lee_en(&m, gw, gh, ((i % a) as f32 + 0.5) * e, ((i / a) as f32 + 0.5) * e)[0]).collect();
    let g: Vec<[f32; 1]> = contorno(&m, &reduce(foto, w, h, a, b), a, b, (2.5 / e).round() as usize).into_iter().map(|g| [g]).collect();
    // Solo cuenta junto a un salto: por el otro lado de lo que crece no hay borde ninguno.
    let salto = distancia(|i| vecinas(i, gw, gh).any(|j| (cerca[i] - cerca[j]).abs() > corta), gw, gh);
    (0..w * h).into_par_iter().map(|i| {
        let c = i / w / celda * gw + i % w / celda;
        if sube[c] && !lleva[c] { return 0.0 }
        if !sube[c] && !(crece[c] && salto[c] < 2.0) { return 1.0 }
        // Del lado del mueble, un poco más de la cuenta: su color no se queda pintado en la pared.
        let g = lee_en(&g, a, b, ((i % w) as f32 + 0.5) / r as f32, ((i / w) as f32 + 0.5) / r as f32)[0];
        ((g - 0.15) / 0.3).clamp(0.0, 1.0)
    }).collect()
}

/// Lleva los saltos al borde de la foto. El del LiDAR cae hasta varias celdas al lado: cada celda cercana a un salto es de la superficie cuyo color, un poco
/// más adentro, se le parece más, y de la misma que las vecinas de su color.
fn al_borde(d: &[f32], color: &[C3], fuera: &[f32], corta: f32, w: usize, h: usize) -> Vec<f32> {
    const CERCA: f32 = 4.0;
    const R: isize = 8;
    let salto = distancia(|i| vecinas(i, w, h).any(|j| (d[i] - d[j]).abs() > corta), w, h);
    let dif = |a: usize, b: usize| (0..3).map(|k| (color[a][k] - color[b][k]).powi(2)).sum::<f32>().sqrt();
    // De cada celda dudosa: la cercanía que tendría si fuera de detrás o de delante, y cuánto más se parece a lo de delante (de −1 a 1).
    let c: Vec<(usize, f32, f32, f32)> = (0..w * h).into_par_iter().filter(|&i| salto[i] <= CERCA && fuera[i] > 1.0).filter_map(|i| {
        let (x, y) = ((i % w) as isize, (i / w) as isize);
        let v: Vec<(usize, isize)> = (-R..=R).flat_map(|b| (-R..=R).map(move |a| (a, b))).filter(|(a, b)| x + a >= 0 && y + b >= 0 && x + a < w as isize && y + b < h as isize)
            .map(|(a, b)| (((y + b) * w as isize + x + a) as usize, a * a + b * b)).filter(|v| fuera[v.0] > 1.0).collect();
        // Las dos superficies: las de los lados del salto más cercano.
        let s = v.iter().filter(|v| salto[v.0] == 0.0).min_by_key(|v| v.1)?.0;
        let o = vecinas(s, w, h).max_by(|a, b| (d[*a] - d[s]).abs().total_cmp(&(d[*b] - d[s]).abs()))?;
        let (lo, hi) = (d[s].min(d[o]), d[s].max(d[o]));
        let q = 0.35 * (hi - lo);
        let lado = |z: f32| -> Option<(f32, f32)> {
            let de = |m: f32| -> Vec<(usize, isize)> { v.iter().copied().filter(|v| (d[v.0] - z).abs() < q && salto[v.0] >= m).collect() };
            // De dentro mejor que del borde; en algo estrecho, como una pata, no hay dentro.
            let g = [2.0, 1.0].into_iter().map(de).find(|g| g.len() >= 4)?;
            let mut e: Vec<f32> = g.iter().map(|g| dif(i, g.0)).collect();
            e.sort_by(f32::total_cmp);
            Some((d[g.iter().min_by_key(|g| g.1)?.0], e[..4].iter().sum::<f32>() / 4.0))
        };
        let (a, b) = (lado(lo)?, lado(hi)?);
        Some((i, a.0, b.0, ((a.1 - b.1) / 20.0).clamp(-1.0, 1.0)))
    }).collect();
    let mut v = d.to_vec();
    for n in 0..10 {
        let q: Vec<(usize, f32)> = c.par_iter().filter(|c| (c.0 % w + c.0 / w) % 2 == n % 2).map(|&(i, a, b, p)| {
            let mut s = p + if (d[i] - b).abs() < (d[i] - a).abs() { 0.15 } else { -0.15 };
            for j in vecinas(i, w, h) { s += 0.6 * (-dif(i, j) / 25.0).exp() * if (v[j] - b).abs() < (v[j] - a).abs() { 1.0 } else { -1.0 } }
            (i, if s > 0.0 { b } else { a })
        }).collect();
        q.into_iter().for_each(|(i, z)| v[i] = z);
    }
    v
}

/// Entre dos superficies el LiDAR pone celdas a media distancia, que al girar se estiran como alambres: cada una pasa a la superficie que tiene más cerca.
fn dos_lados(d: &[f32], corta: f32, w: usize, h: usize) -> Vec<f32> {
    const R: isize = 3;
    (0..w * h).into_par_iter().map(|i| {
        let (x, y) = ((i % w) as isize, (i / w) as isize);
        let v = || (-R..=R).flat_map(|b| (-R..=R).map(move |a| (a, b))).filter(|(a, b)| x + a >= 0 && y + b >= 0 && x + a < w as isize && y + b < h as isize).map(|(a, b)| (d[((y + b) * w as isize + x + a) as usize], a * a + b * b));
        let (lo, hi) = v().fold((f32::MAX, 0f32), |m, v| (m.0.min(v.0), m.1.max(v.0)));
        if hi - lo < 2.0 * corta { return d[i] }
        // Una cuesta tiene de todo en medio; un salto, casi nada.
        let q = 0.2 * (hi - lo);
        let (n, medias) = v().fold((0, 0), |c, v| (c.0 + 1, c.1 + (v.0 > lo + q && v.0 < hi - q) as usize));
        if 3 * medias > n || d[i] <= lo + q || d[i] >= hi - q { return d[i] }
        let cerca_de = |alto: bool| v().filter(|v| if alto { v.0 >= hi - q } else { v.0 <= lo + q }).min_by_key(|v| v.1).map_or(d[i], |v| v.0);
        if d[i] - lo > hi - d[i] { cerca_de(true) } else { cerca_de(false) }
    }).collect()
}

/// Superficie suave que sigue al fondo por encima de sus muebles: la mediana de alrededor, muy suavizada. En cercanía, donde un plano sigue siendo un plano.
fn mural(d: &[f32], w: usize, h: usize) -> Vec<f32> {
    let p = (w.max(h) / 60).max(1);
    let (a, b) = (w.div_ceil(p), h.div_ceil(p));
    let q: Vec<f32> = (0..a * b).map(|i| { let mut v: Vec<f32> = (0..p * p).filter_map(|k| { let (x, y) = (i % a * p + k % p, i / a * p + k / p); (x < w && y < h).then(|| d[y * w + x]) }).collect(); v.sort_by(f32::total_cmp); v[v.len() / 2] }).collect();
    let r = (a.max(b) / 8).max(1) as isize;
    // Alrededor de cada punto, simétrico también en los bordes: si no, el suelo se torcería cerca del marco.
    let m: Vec<[f32; 1]> = (0..a * b).into_par_iter().map(|i| {
        let (x, y) = ((i % a) as isize, (i / a) as isize);
        let (rx, ry) = (r.min(x).min(a as isize - 1 - x), r.min(y).min(b as isize - 1 - y));
        let mut v: Vec<f32> = (-ry..=ry).flat_map(|j| (-rx..=rx).map(move |i| (i, j))).map(|(i, j)| q[((y + j) * a as isize + x + i) as usize]).collect();
        v.sort_by(f32::total_cmp);
        [v[v.len() / 2]]
    }).collect();
    let peso = vec![0.02; a * b];
    let m = suave(&m, &peso, None, a, b, 60);
    (0..w * h).into_par_iter().map(|i| lee_en(&m, a, b, ((i % w) as f32 + 0.5) / p as f32, ((i / w) as f32 + 0.5) / p as f32)[0]).collect()
}

const NINGUNA: u8 = u8::MAX;
/// Metros de aire entre dos cosas para que no sean la misma.
const AIRE: f32 = 0.25;

/// Trozos sueltos de la máscara, el sujeto primero: grande y centrado.
fn trozos(ag: &[[f32; 1]], w: usize, h: usize) -> Vec<Vec<usize>> {
    let (mut visto, mut pila, mut out): (Vec<bool>, Vec<usize>, Vec<Vec<usize>>) = (vec![false; w * h], vec![], vec![]);
    for i in 0..w * h {
        // Con muy poco basta para tocarse.
        if visto[i] || ag[i][0] <= 0.02 { continue }
        visto[i] = true;
        pila.push(i);
        let mut t = vec![];
        while let Some(j) = pila.pop() {
            t.push(j);
            for q in vecinas(j, w, h) { if !visto[q] && ag[q][0] > 0.02 { visto[q] = true; pila.push(q) } }
        }
        out.push(t);
    }
    ordena(&mut out, w, h);
    out
}

fn ordena(t: &mut [Vec<usize>], w: usize, h: usize) {
    let nota = |t: &Vec<usize>| t.iter().map(|i| { let (x, y) = ((i % w) as f32 / w as f32 - 0.5, (i / w) as f32 / h as f32 - 0.5); (-(x * x + y * y) * 6.0).exp() }).sum::<f32>();
    t.sort_by(|a, b| nota(b).total_cmp(&nota(a)));
}

/// Parte la figura donde la distancia salta de golpe: dos sillas, alguien detrás de otro. Un brazo pegado al cuerpo sigue unido por el hombro. Devuelve la pieza
/// de cada celda (0 = la principal) y su cercanía.
fn separa_piezas(ag: &[[f32; 1]], ve: &[f32], w: usize, h: usize) -> (Vec<u8>, Vec<f32>) {
    let mut d: Vec<f32> = (0..w * h).map(|i| if ag[i][0] > 0.5 { ve[i] } else { 0.0 }).collect();
    let total = ag.iter().filter(|a| a[0] > 0.5).count();
    let mut p = vec![NINGUNA; w * h];
    let (mut grandes, mut pila, mut visto): (Vec<Vec<usize>>, Vec<usize>, Vec<bool>) = (vec![], vec![], vec![false; w * h]);
    // Las celdas a media distancia, entre dos superficies, harían de puente.
    let borde: Vec<bool> = (0..w * h).map(|i| d[i] > 0.0 && { let v = |f: fn(f32, f32) -> f32, e: f32| vecinas(i, w, h).map(|j| d[j]).filter(|v| *v > 0.0).fold(e, f); v(f32::max, d[i]) > 1.15 * v(f32::min, d[i]) }).collect();
    borde.iter().zip(&mut d).for_each(|(b, d)| if *b { *d = 0.0 });
    for i in 0..w * h {
        if visto[i] || d[i] <= 0.0 { continue }
        visto[i] = true;
        pila.push(i);
        let mut t = vec![];
        while let Some(j) = pila.pop() {
            t.push(j);
            for q in vecinas(j, w, h) { if !visto[q] && d[q] > 0.0 && (d[q] / d[j]).max(d[j] / d[q]) < 1.08 { visto[q] = true; pila.push(q) } }
        }
        if t.len() * 25 > total && t.len() > 150 { grandes.push(t) }
    }
    if grandes.is_empty() { return (p, vec![]) }
    // Solo son cosas distintas si hay aire entre ellas en casi toda su frontera. Un brazo o una pierna saltan en la vista, pero tocan el cuerpo en algún sitio:
    // partirlos ahí dejaría a la vista un relleno liso.
    let mut de_quien = vec![NINGUNA as usize; w * h];
    grandes.iter().enumerate().for_each(|(n, t)| t.iter().for_each(|i| de_quien[*i] = n));
    let cerca = mas_cercano(|i| de_quien[i] != NINGUNA as usize, w, h);
    let mut huecos: std::collections::BTreeMap<(usize, usize), Vec<f32>> = Default::default();
    for i in 0..w * h {
        if ag[i][0] <= 0.5 { continue }
        for j in [i + 1, i + w] {
            if j >= w * h || (j == i + 1 && j % w == 0) || ag[j][0] <= 0.5 { continue }
            let (a, b) = (cerca[i] as usize, cerca[j] as usize);
            if de_quien[a] != de_quien[b] { huecos.entry((de_quien[a].min(de_quien[b]), de_quien[a].max(de_quien[b]))).or_default().push((1.0 / ve[a] - 1.0 / ve[b]).abs()) }
        }
    }
    let mut jefe: Vec<usize> = (0..grandes.len()).collect();
    for ((a, b), mut v) in huecos {
        v.sort_by(f32::total_cmp);
        if v[v.len() / 5] < AIRE { let (x, y) = (jefe[a], jefe[b]); jefe.iter_mut().for_each(|j| if *j == y { *j = x }) }
    }
    let mut juntas: Vec<Vec<usize>> = vec![vec![]; grandes.len()];
    grandes.into_iter().enumerate().for_each(|(n, t)| juntas[jefe[n]].extend(t));
    juntas.retain(|t| !t.is_empty());
    let mut grandes = juntas;
    ordena(&mut grandes, w, h);
    let c: Vec<f32> = grandes.iter().map(|t| { let mut v: Vec<f32> = t.iter().map(|i| ve[*i]).collect(); v.sort_by(f32::total_cmp); v[v.len() / 2] }).collect();
    grandes.iter().enumerate().for_each(|(n, t)| t.iter().for_each(|i| p[*i] = n as u8));
    // Lo que queda, de la más cercana en la foto.
    let de = mas_cercano(|i| p[i] != NINGUNA, w, h);
    let q = (0..w * h).map(|i| if ag[i][0] > 0.0 && de[i] != u32::MAX { p[de[i] as usize] } else { NINGUNA }).collect();
    (q, c)
}

/// Qué celda marcada es la más cercana a cada una (`u32::MAX` = no hay): dos pasadas propagando la de las vecinas.
fn mas_cercano(si: impl Fn(usize) -> bool, w: usize, h: usize) -> Vec<u32> {
    let mut v: Vec<u32> = (0..w * h).map(|i| if si(i) { i as u32 } else { u32::MAX }).collect();
    let d = |i: usize, j: u32| if j == u32::MAX { u64::MAX } else { ((i % w).abs_diff(j as usize % w).pow(2) + (i / w).abs_diff(j as usize / w).pow(2)) as u64 };
    for vuelta in 0..2 {
        for n in 0..w * h {
            let i = if vuelta == 0 { n } else { w * h - 1 - n };
            for (a, b) in [(-1, 0), (-1, -1), (0, -1), (1, -1)] {
                let (a, b) = if vuelta == 0 { (a, b) } else { (-a, -b) };
                let (x, y) = ((i % w) as isize + a, (i / w) as isize + b);
                if x < 0 || y < 0 || x >= w as isize || y >= h as isize { continue }
                let j = v[y as usize * w + x as usize];
                if d(i, j) < d(i, v[i]) { v[i] = j }
            }
        }
    }
    v
}

/// Lo que se ensancha lo que tapa en las otras fotos, en partes de su lado.
const TAPA: f32 = 0.012;

/// De cada píxel, lo más cercano que hay a `r` píxeles. 0 = nada.
fn lo_de_delante(z: &[f32], w: usize, h: usize, r: usize) -> Vec<f32> {
    let m = |a: f32, b: f32| if a <= 0.0 { b } else if b <= 0.0 { a } else { a.min(b) };
    let x: Vec<f32> = (0..w * h).into_par_iter().map(|i| { let (x, y) = (i % w, i / w); z[y * w + x.saturating_sub(r)..y * w + (x + r + 1).min(w)].iter().copied().fold(0.0, m) }).collect();
    (0..w * h).into_par_iter().map(|i| { let (a, y) = (i % w, i / w); (y.saturating_sub(r)..(y + r + 1).min(h)).map(|b| x[b * w + a]).fold(0.0, m) }).collect()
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
    let e: Vec<Vec3> = c.uv.iter().zip(&c.pos).filter(|(u, _)| u[0] < 0.004 || u[1] < 0.004 || u[0] > 0.996 || u[1] > 0.996).map(|(_, p)| (*p).into()).collect();
    let bien = |g: f32| [(Vec3::X, g), (Vec3::X, -g), (Vec3::Y, g), (Vec3::Y, -g)].iter().all(|(eje, g)| {
        let r = Mat4::from_translation(sujeto) * Mat4::from_axis_angle(pose.transform_vector3(*eje).normalize(), *g) * Mat4::from_translation(-sujeto) * pose;
        let inv = r.inverse();
        let dentro = e.iter().filter(|p| k.project(inv.transform_point3(**p)).is_some_and(|(x, y)| x > 0.0 && y > 0.0 && x < w as f32 && y < h as f32)).count();
        dentro == 0
    });
    (6..=24).map(|g| (g as f32 * 0.5).to_radians()).take_while(|g| bien(*g)).last().unwrap_or(3f32.to_radians())
}

/// Lo que hay que mover, en cada celda, lo que trae una foto para que case con la central (píxeles del lienzo), y lo que se apartan ahí los puntos comunes unos
/// de otros después de moverlos. Por zonas: el error de la profundidad no es igual en una mesa que en la pared de detrás.
struct Encaje {
    mueve: Vec<[f32; 2]>,
    error: Vec<f32>,
}

/// Lo que puede quedar desplazado un trozo de otra foto respecto a la central, ya encajado (píxeles de la capa), y lo distinto que puede ser su tono (0–255).
const CASA: (f32, f32) = (1.5, 12.0);

/// Puntos comunes entre la central (`a`) y otra foto ya puesta en su sitio (`b`), en gris y NaN donde no hay nada: x, y, cuánto hay que mover, y diferencia de tono.
fn comunes(a: &[f32], b: &[f32], w: usize, h: usize) -> Vec<[f32; 5]> {
    const R: isize = 6;
    const B: isize = 9;
    let paso = (w.max(h) / 64).max(8);
    // Parche sin media y de norma 1.
    let parche = |v: &[f32], x: isize, y: isize| -> Option<([f32; 169], f32, f32)> {
        if x < R || y < R || x + R >= w as isize || y + R >= h as isize { return None }
        let mut p = [0f32; 169];
        for (n, q) in p.iter_mut().enumerate() { *q = v[(y - R + n as isize / 13) as usize * w + (x - R + n as isize % 13) as usize] }
        let m = p.iter().sum::<f32>() / 169.0;
        if !m.is_finite() { return None }
        p.iter_mut().for_each(|q| *q -= m);
        let n = p.iter().map(|q| q * q).sum::<f32>().sqrt();
        if n < 13.0 * 4.0 { return None }
        p.iter_mut().for_each(|q| *q /= n);
        Some((p, m, n))
    };
    let sitios: Vec<(isize, isize)> = (0..h / paso).flat_map(|y| (0..w / paso).map(move |x| ((x * paso + paso / 2) as isize, (y * paso + paso / 2) as isize))).collect();
    sitios.par_iter().filter_map(|&(x, y)| {
        let (q, m, _) = parche(a, x, y)?;
        // Un canto recto casa igual a lo largo: hace falta dibujo en las dos direcciones.
        let (mut xx, mut xy, mut yy) = (0.0, 0.0, 0.0);
        for j in 1..12 { for i in 1..12 { let n = j * 13 + i; let (gx, gy) = (q[n + 1] - q[n - 1], q[n + 13] - q[n - 13]); xx += gx * gx; xy += gx * gy; yy += gy * gy } }
        let menor = 0.5 * (xx + yy - ((xx - yy).powi(2) + 4.0 * xy * xy).sqrt());
        if menor < 0.08 { return None }
        let nota = |i: isize, j: isize| parche(b, x + i, y + j).map(|(r, n, _)| (q.iter().zip(&r).map(|(a, b)| a * b).sum::<f32>(), n));
        let mut mejor = (0.0f32, 0isize, 0isize, 0.0f32);
        for j in -B..=B { for i in -B..=B { if let Some((s, n)) = nota(i, j) && s > mejor.0 { mejor = (s, i, j, n) } } }
        if mejor.0 < 0.8 || mejor.1.abs() == B || mejor.2.abs() == B { return None }
        // Entre píxeles: el vértice de la parábola.
        let fino = |a: Option<(f32, f32)>, c: Option<(f32, f32)>| match (a, c) { (Some(a), Some(c)) => (0.5 * (a.0 - c.0) / (a.0 - 2.0 * mejor.0 + c.0).min(-1e-6)).clamp(-0.5, 0.5), _ => 0.0 };
        let (dx, dy) = (fino(nota(mejor.1 - 1, mejor.2), nota(mejor.1 + 1, mejor.2)), fino(nota(mejor.1, mejor.2 - 1), nota(mejor.1, mejor.2 + 1)));
        Some([x as f32 + 0.5, y as f32 + 0.5, mejor.1 as f32 + dx, mejor.2 as f32 + dy, mejor.3 - m])
    }).collect()
}


/// Campo de correcciones en una rejilla de `gw`×`gh` con celdas de `lado` píxeles. `None` = no hay puntos para saberlo.
fn campo(p: &[[f32; 5]], gw: usize, gh: usize, lado: f32) -> Option<Encaje> {
    const VECINOS: usize = 9;
    if p.len() < 12 { return None }
    let med = |v: &mut Vec<f32>| { v.sort_by(f32::total_cmp); v[v.len() / 2] };
    let tono = med(&mut p.iter().map(|p| p[4]).collect());
    let cercanos = |x: f32, y: f32, salvo: usize| -> Vec<(f32, usize)> {
        let mut v: Vec<(f32, usize)> = p.iter().enumerate().filter(|q| q.0 != salvo).map(|(i, q)| ((q[0] - x).hypot(q[1] - y), i)).collect();
        let n = VECINOS.min(v.len()) - 1;
        v.select_nth_unstable_by(n, |a, b| a.0.total_cmp(&b.0));
        v.truncate(n + 1);
        v
    };
    // Lo que se aparta cada punto de lo que dicen sus vecinos. Uno de tono distinto es otra cosa.
    let error: Vec<f32> = p.par_iter().enumerate().map(|(i, q)| {
        let v = cercanos(q[0], q[1], i);
        let m = |k: usize| med(&mut v.iter().map(|v| p[v.1][k]).collect());
        (q[2] - m(2)).hypot(q[3] - m(3)) + if (q[4] - tono).abs() > 3.0 * CASA.1 { 10.0 } else { 0.0 }
    }).collect();
    let c: Vec<([f32; 2], f32)> = (0..gw * gh).into_par_iter().map(|i| {
        let (x, y) = (((i % gw) as f32 + 0.5) * lado, ((i / gw) as f32 + 0.5) * lado);
        let v = cercanos(x, y, usize::MAX);
        let e = med(&mut v.iter().map(|v| error[v.1]).collect());
        // Media de los que coinciden, más la de los más cercanos.
        let s = med(&mut v.iter().map(|v| v.0).collect()).max(lado);
        let (mut d, mut t) = ([0f32; 2], 1e-9f32);
        for (l, j) in v {
            let g = (-0.5 * (l / s).powi(2)).exp() / (1.0 + (error[j] / CASA.0).powi(4));
            t += g;
            d[0] += g * p[j][2];
            d[1] += g * p[j][3];
        }
        (d.map(|d| d / t), e)
    }).collect();
    // Sin escalones entre celdas.
    let n = (gw.max(gh) / 64).max(1);
    let mueve = caja(&caja(&c.iter().map(|c| c.0).collect::<Vec<_>>(), gw, gh, n), gw, gh, n);
    Some(Encaje { mueve, error: c.into_iter().map(|c| c.1).collect() })
}

/// Encaje de cada foto con la central, por puntos comunes de lo que ven las dos. `None` = no usarla: mejor un relleno liso que un trozo movido.
#[allow(clippy::too_many_arguments)]
fn encajes(d: &Datos, central: usize, base: &[C3], falta: &[bool], cerca: &[f32], celda: usize, k: Intrinsics, pose: Mat4, w: usize, h: usize, sigue: &dyn Fn(f32) -> bool) -> Result<Option<Vec<Option<Encaje>>>, String> {
    // A unos 1000 píxeles basta: se afina por debajo del píxel.
    let r = (w.max(h) / 1000).max(1);
    let (a, b) = (w / r, h / r);
    let gris = |c: C3| 0.3 * c[0] + 0.59 * c[1] + 0.11 * c[2];
    let g = reduce(base, w, h, a, b);
    let fuera: Vec<bool> = (0..a * b).map(|i| { let (x, y) = (i % a * r, i / a * r); (0..r * r).any(|q| falta[(y + q / r).min(h - 1) * w + (x + q % r).min(w - 1)]) }).collect();
    let ga: Vec<f32> = g.iter().zip(&fuera).map(|(c, f)| if *f { f32::NAN } else { gris(*c) }).collect();
    let (gw, gh) = (w / celda, h / celda);
    let d1: Vec<[f32; 1]> = cerca.iter().map(|c| [*c]).collect();
    let mut out: Vec<Option<Encaje>> = d.fotos.iter().map(|_| None).collect();
    for (n, f) in d.fotos.iter().enumerate() {
        if n == central { continue }
        if !sigue(n as f32 / d.fotos.len() as f32) { return Ok(None) }
        let img = (d.imagen)(n)?;
        let (c, sw, sh) = color(&img, ((f.intrinsics.fx * img.w as f32 / f.width as f32 / k.fx * r as f32) as usize).max(1));
        drop(img);
        let ks = f.intrinsics.scaled(sw as f32 / f.width as f32, sh as f32 / f.height as f32);
        let mas = (d.mascara)(n);
        let inv = f.cam_to_world.inverse() * pose;
        let gb: Vec<f32> = (0..a * b).into_par_iter().map(|i| {
            let (x, y) = (((i % a) as f32 + 0.5) * r as f32, ((i / a) as f32 + 0.5) * r as f32);
            let z = 1.0 / lee_en(&d1, gw, gh, x / celda as f32, y / celda as f32)[0];
            let Some((u, v)) = ks.project(inv.transform_point3(k.unproject(x, y, z))) else { return f32::NAN };
            if u < 1.0 || v < 1.0 || u > sw as f32 - 1.0 || v > sh as f32 - 1.0 { return f32::NAN }
            if let Some((m, mw, mh)) = &mas && m[(v / sh as f32 * *mh as f32) as usize * mw + (u / sw as f32 * *mw as f32) as usize] > 60 { return f32::NAN }
            gris(lee_en(&c, sw, sh, u, v))
        }).collect();
        out[n] = campo(&comunes(&ga, &gb, a, b), gw, gh, celda as f32 / r as f32).map(|mut e| {
            e.mueve.iter_mut().for_each(|m| *m = m.map(|m| m * r as f32));
            e.error.iter_mut().for_each(|e| *e *= r as f32);
            e
        }).filter(|e| e.error.iter().any(|e| *e <= CASA.0));
    }
    Ok(Some(out))
}

/// Rellena `falta` con lo que las demás fotos ven de esa superficie. Devuelve la imagen entera y la parte de lo rellenado que sale de fotos.
#[allow(clippy::too_many_arguments, clippy::type_complexity)]
fn completa(d: &Datos, central: usize, base: &[C3], falta: &[bool], ajeno: &[bool], casan: &[Option<Encaje>], cerca: &[f32], celda: usize, k: Intrinsics, pose: Mat4, w: usize, h: usize, sigue: &dyn Fn(f32) -> bool) -> Result<Option<(Vec<C3>, f32)>, String> {
    let (gw, gh) = (w / celda, h / celda);
    let ojo = pose.w_axis.truncate();
    let d1: Vec<[f32; 1]> = cerca.iter().map(|c| [*c]).collect();
    // Dónde buscar en la foto lo que va en (x, y): con su encaje, y a la distancia que hay ahí.
    let punto = |x: f32, y: f32, e: &Encaje| {
        let [dx, dy] = lee_en(&e.mueve, gw, gh, x / celda as f32, y / celda as f32);
        pose.transform_point3(k.unproject(x + dx, y + dy, 1.0 / lee_en(&d1, gw, gh, x / celda as f32, y / celda as f32)[0]))
    };
    let quiere: Vec<bool> = (0..gw * gh).map(|i| (0..celda * celda).any(|q| falta[(i / gw * celda + q / celda) * w + i % gw * celda + q % celda])).collect();
    let foto_g = reduce(base, w, h, gw, gh);
    let sabe: Vec<bool> = (0..gw * gh).map(|i| !quiere[i] && !ajeno[i]).collect();
    let borde = distancia(|i| quiere[i], gw, gh);
    // Qué ve cada foto de cada celda: color reducido, a la escala de la celda.
    let mut otras: Vec<Otra> = d.fotos.iter().enumerate().filter(|(n, _)| *n != central && casan[*n].is_some()).map(|(n, foto)| Otra { foto, n }).collect();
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
        // Lo que tapa, un poco más ancho de lo que dice el LiDAR: por su borde se colaría el color del mueble en la pared.
        let tapa = match (d.malla, (d.prof)(o.n)) {
            (Some(m), _) => Some((profundidad(m, ks, f.cam_to_world, sw, sh), sw, sh)),
            (None, p) => p,
        }.map(|(z, a, b)| { let r = (a.max(b) as f32 * TAPA).ceil() as usize; (lo_de_delante(&z, a, b, r), a, b) });
        let inv = f.cam_to_world.inverse();
        let ancho = (sw.max(sh) as f32 * 0.012).max(2.0);
        let (e, c2) = (casan[o.n].as_ref().unwrap(), 0.5 * celda as f32);
        let v: Vec<Option<C3>> = (0..gw * gh).into_par_iter().map(|i| {
            if e.error[i] > CASA.0 { return None }
            let q = inv.transform_point3(punto((i % gw * celda) as f32 + c2, (i / gw * celda) as f32 + c2, e));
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
        let tres = c.len() > 2;
        (i, c.iter().filter_map(|(j, c)| {
            let e: f32 = (0..3).map(|k| (c[k] - med[k]).abs()).sum::<f32>() / 3.0;
            // Las demás dicen otra cosa: algo que se ha movido.
            if tres && e > 30.0 { return None }
            let lejos = otras[*j as usize].foto.cam_to_world.w_axis.truncate().distance(ojo);
            Some(((e / 12.0).min(3.0) + lejos * 1.5 + casan[otras[*j as usize].n].as_ref().unwrap().error[i], *j))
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
        let (inv, g, enc) = (f.cam_to_world.inverse(), ven[j].as_ref().unwrap().1, casan[otras[j].n].as_ref().unwrap());
        out.par_iter_mut().enumerate().for_each(|(i, o)| {
            let (x, y) = (i % w, i / w);
            if !falta[i] || quien[y / celda * gw + x / celda] != j as u16 { return }
            let Some((u, v)) = ks.project(inv.transform_point3(punto(x as f32 + 0.5, y as f32 + 0.5, enc))) else { return };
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
                        let u = (0..3).map(|n| Vec2::from(c.uv[t[n] as usize]) * q[n]).sum::<Vec2>() * d;
                        // Lo transparente no tapa lo que tiene detrás en su misma capa.
                        if c.transparente && lee_en(&img, c.w, c.h, u.x * c.w as f32, u.y * c.h as f32)[3] < 0.02 { continue }
                        z[i] = d;
                        uv[i] = u;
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
/// Sin recorte de nadie: la figura es lo que hay en el centro de la foto del medio, hasta donde la distancia salta. Una máscara por foto (vacía si no se ve).
fn por_distancia(m: &Mesh, fotos: &[Photo]) -> Vec<(Vec<u8>, usize, usize)> {
    const LADO: usize = 256;
    let lugar = |f: &Photo| f.cam_to_world.w_axis.truncate();
    let centro = fotos.iter().map(lugar).sum::<Vec3>() / fotos.len().max(1) as f32;
    let Some(c) = fotos.iter().min_by(|a, b| lugar(a).distance(centro).total_cmp(&lugar(b).distance(centro))) else { return vec![] };
    let ve = |f: &Photo| {
        let e = LADO as f32 / f.width.max(f.height) as f32;
        let (w, h) = ((f.width as f32 * e) as usize, (f.height as f32 * e) as usize);
        let k = f.intrinsics.scaled(w as f32 / f.width as f32, h as f32 / f.height as f32);
        (profundidad(m, k, f.cam_to_world, w, h), k, w, h)
    };
    let (z, k, w, h) = ve(c);
    // Lo más cercano de la zona central, sin contar motas sueltas.
    let mut medio: Vec<(f32, usize)> = (0..w * h).filter(|i| (i % w).abs_diff(w / 2) < w / 8 && (i / w).abs_diff(h / 2) < h / 8 && z[*i] > 0.05).map(|i| (z[i], i)).collect();
    if medio.is_empty() { return vec![] }
    medio.sort_by(|a, b| a.0.total_cmp(&b.0));
    let (d, i) = medio[medio.len() / 4];
    let punto = |z: f32, i: usize, w: usize, k: Intrinsics, f: &Photo| f.cam_to_world.transform_point3(Vec3::new(((i % w) as f32 + 0.5 - k.cx) / k.fx * z, ((i / w) as f32 + 0.5 - k.cy) / k.fy * z, z));
    let sujeto = punto(d, i, w, k, c);
    fotos.iter().map(|f| {
        let (z, k, w, h) = ve(f);
        let cerca = |i: usize| z[i] > 0.05 && punto(z[i], i, w, k, f).distance(sujeto) < 0.4 * d;
        let mut m = vec![0u8; w * h];
        let Some(semilla) = (0..w * h).filter(|&i| z[i] > 0.05).min_by(|&a, &b| punto(z[a], a, w, k, f).distance(sujeto).total_cmp(&punto(z[b], b, w, k, f).distance(sujeto))).filter(|&i| cerca(i)) else { return (m, w, h) };
        let mut cola = vec![semilla];
        m[semilla] = 255;
        while let Some(i) = cola.pop() {
            for j in vecinas(i, w, h) {
                if m[j] == 0 && cerca(j) && (z[j] - z[i]).abs() < 0.03 * z[i] { m[j] = 255; cola.push(j) }
            }
        }
        (m, w, h)
    }).collect()
}

pub fn de_dataset(dataset: &Path, malla: Option<&Mesh>, a: &Ajustes, salvo: &[usize], sigue: &dyn Fn(f32) -> bool) -> Result<Option<Foto>, String> {
    let todas = crate::colmap::read_photos(dataset)?;
    let cuales: Vec<usize> = (0..todas.len()).filter(|i| !salvo.contains(i)).collect();
    let fotos: Vec<Photo> = todas.into_iter().enumerate().filter(|f| !salvo.contains(&f.0)).map(|f| f.1).collect();
    let mut a = *a;
    if let Some(c) = a.central { a.central = Some(cuales.iter().position(|i| *i == c).ok_or("no hay tantas fotos")?) }
    let suya = |i: usize| crate::recorte::read_mask(&dataset.join("masks").join(Path::new(&fotos[i].name).with_extension("png")));
    let sin = !(0..fotos.len()).any(|i| suya(i).is_some_and(|m| m.0.iter().any(|v| *v > 127)));
    let apuradas = malla.filter(|_| sin).map(|m| por_distancia(m, &fotos)).unwrap_or_default();
    let r = hace(&Datos {
        imagen: &|i| crate::textura::lee_jpeg(&dataset.join("images").join(&fotos[i].name)),
        mascara: &|i| apuradas.get(i).cloned().or_else(|| suya(i)),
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

/// Marca y versión del archivo `.foto3d`. Detrás: cuántos bloques (u32) y, de cada uno, nombre (24 bytes), modo (u32: 1 = comprimido con deflate), dónde empieza,
/// cuánto ocupa y cuánto ocupa ya abierto (u64). Todo en orden little-endian. Los bloques que no se conozcan se saltan, así que se pueden añadir otros.
///
/// `foto`: 21 f32 (ojo, derecha, arriba, delante, sujeto, campo ×2, giro, visto, y la cámara del lienzo fx, fy, cx, cy… ver `escribe`) y u32 capas.
/// `N.relieve`: u32 vértices, triángulos, ancho, alto, x, y (de la imagen en el lienzo) y f32 cercanía máxima; luego x, y (de 0 a 65535 en la imagen), cercanía
/// (1/z) e índices, cada uno como diferencia con el anterior, en zigzag y por planos de bytes. `N.color`: JPEG. `N.alfa`: PNG de grises, si la capa es transparente.
const MARCA: &[u8; 8] = b"FOTO3D1\n";
const VERSION: u32 = 1;

type Bloque = (String, bool, Vec<u8>);

fn difs(v: impl Iterator<Item = u32>, bytes: usize) -> Vec<u8> {
    let mut antes = 0u32;
    let z: Vec<u32> = v.map(|v| { let d = v.wrapping_sub(antes) as i32; antes = v; ((d << 1) ^ (d >> 31)) as u32 }).collect();
    (0..bytes).flat_map(|b| z.iter().map(move |z| (z >> (8 * b)) as u8)).collect()
}

fn sin_difs(b: &[u8], n: usize, bytes: usize) -> Vec<u32> {
    let mut a = 0u32;
    (0..n).map(|i| {
        let z = (0..bytes).fold(0u32, |z, k| z | (b[k * n + i] as u32) << (8 * k));
        a = a.wrapping_add((z >> 1) ^ (z & 1).wrapping_neg());
        a
    }).collect()
}

fn bloques(f: &Foto) -> Result<Vec<Bloque>, String> {
    let m = f.cam_a_mundo;
    let kl = Intrinsics { cx: f.k.cx + f.margen as f32, cy: f.k.cy + f.margen as f32, ..f.k };
    let campo = [2.0 * (0.5 * f.w as f32 / f.k.fx).atan(), 2.0 * (0.5 * f.h as f32 / f.k.fy).atan()];
    let mut b: Vec<u8> = vec![];
    for v in [m.w_axis.truncate(), m.x_axis.truncate(), -m.y_axis.truncate(), m.z_axis.truncate(), f.sujeto] { b.extend(v.to_array().iter().flat_map(|v| v.to_le_bytes())) }
    b.extend([campo[0], campo[1], f.giro, f.visto, kl.fx, kl.fy, kl.cx, kl.cy].iter().flat_map(|v| v.to_le_bytes()));
    b.extend((f.capas.len() as u32).to_le_bytes());
    let mut out = vec![("foto".to_string(), true, b)];
    let inv = m.inverse();
    for (n, c) in f.capas.iter().enumerate() {
        // Vértices en el orden en que los usan los triángulos: así las diferencias son pequeñas.
        let (mut de, mut orden, mut ix) = (vec![u32::MAX; c.pos.len()], vec![], Vec::with_capacity(c.ix.len()));
        for &i in &c.ix {
            if de[i as usize] == u32::MAX { de[i as usize] = orden.len() as u32; orden.push(i as usize) }
            ix.push(de[i as usize]);
        }
        let cerca: Vec<f32> = orden.iter().map(|&i| 1.0 / inv.transform_point3(c.pos[i].into()).z).collect();
        let tope = cerca.iter().copied().fold(1e-6, f32::max);
        let u = |v: f32| (v.clamp(0.0, 1.0) * 65535.0).round() as u32;
        let mut b: Vec<u8> = [orden.len(), ix.len() / 3, c.w, c.h, c.en.0, c.en.1].iter().flat_map(|v| (*v as u32).to_le_bytes()).collect();
        b.extend(tope.to_le_bytes());
        // La diferencia de dos valores de 16 bits, en zigzag, ocupa 17.
        b.extend(difs(orden.iter().map(|&i| u(c.uv[i][0])), 3));
        b.extend(difs(orden.iter().map(|&i| u(c.uv[i][1])), 3));
        b.extend(difs(cerca.iter().map(|v| u(v / tope)), 3));
        b.extend(difs(ix.into_iter(), 4));
        out.push((format!("{n}.relieve"), true, b));
        let rgb: Vec<u8> = c.rgba.chunks_exact(4).flat_map(|c| [c[0], c[1], c[2]]).collect();
        out.push((format!("{n}.color"), false, crate::glb::jpeg(&rgb, c.w, c.h, 90).map_err(|e| e.to_string())?));
        if c.transparente {
            let mut b = vec![];
            let mut e = png::Encoder::new(&mut b, c.w as u32, c.h as u32);
            e.set_color(png::ColorType::Grayscale);
            e.set_compression(png::Compression::High);
            e.write_header().and_then(|mut w| w.write_image_data(&c.rgba.iter().skip(3).step_by(4).copied().collect::<Vec<_>>())).map_err(|e| e.to_string())?;
            out.push((format!("{n}.alfa"), false, b));
        }
    }
    Ok(out)
}

fn junta(b: &[Bloque]) -> Vec<u8> {
    let datos: Vec<Vec<u8>> = b.iter().map(|b| if b.1 { miniz_oxide::deflate::compress_to_vec(&b.2, 9) } else { b.2.clone() }).collect();
    let mut out = MARCA.to_vec();
    out.extend(VERSION.to_le_bytes());
    out.extend((b.len() as u32).to_le_bytes());
    let mut en = (16 + b.len() * 52) as u64;
    for (b, d) in b.iter().zip(&datos) {
        let mut n = [0u8; 24];
        n[..b.0.len()].copy_from_slice(b.0.as_bytes());
        out.extend(n);
        out.extend((b.1 as u32).to_le_bytes());
        for v in [en, d.len() as u64, b.2.len() as u64] { out.extend(v.to_le_bytes()) }
        en += d.len() as u64;
    }
    datos.iter().for_each(|d| out.extend(d));
    out
}

fn separa(b: &[u8]) -> Option<Vec<Bloque>> {
    let u = |i: usize| Some(u32::from_le_bytes(b.get(i..i + 4)?.try_into().ok()?));
    let l = |i: usize| Some(u64::from_le_bytes(b.get(i..i + 8)?.try_into().ok()?) as usize);
    if !b.starts_with(MARCA) || u(8)? > VERSION { return None }
    let n = u(12)? as usize;
    if n > 1000 { return None }
    (0..n).map(|i| {
        let i = 16 + 52 * i;
        let nombre = CStr::from_bytes_until_nul(b.get(i..i + 24)?).ok()?.to_str().ok()?.to_string();
        let (en, largo, abierto) = (l(i + 28)?, l(i + 36)?, l(i + 44)?);
        let d = b.get(en..en.checked_add(largo)?)?;
        // Un archivo roto no puede pedir memoria sin límite.
        if abierto > 1 << 28 { return None }
        let d = if u(i + 24)? == 1 { miniz_oxide::inflate::decompress_to_vec_with_limit(d, abierto).ok().filter(|v| v.len() == abierto)? } else { d.to_vec() };
        Some((nombre, false, d))
    }).collect()
}

/// Deja en la carpeta las imágenes sueltas, `capas.bin` (el índice y los relieves) y `capas.json`.
pub fn escribe(f: &Foto, dir: &Path) -> Result<(), String> {
    let mal = |e: std::io::Error| e.to_string();
    std::fs::create_dir_all(dir).map_err(mal)?;
    let (mut dentro, mut q) = (vec![], vec![]);
    for b in bloques(f)? {
        let Some((n, t)) = b.0.split_once('.').filter(|t| t.1 != "relieve") else { dentro.push(b); continue };
        std::fs::write(dir.join(archivo_de(n, t)), &b.2).map_err(mal)?;
        q.push(format!("\"{}\"", archivo_de(n, t)));
    }
    std::fs::write(dir.join("capas.bin"), junta(&dentro)).map_err(mal)?;
    std::fs::write(dir.join("capas.json"), format!("{{\"version\":{VERSION},\"central\":{},\"ancho\":{},\"alto\":{},\"giro\":{},\"visto\":{},\"imagenes\":[{}]}}", f.central, f.w, f.h, f.giro, f.visto, q.join(","))).map_err(mal)
}

fn archivo_de(capa: &str, tipo: &str) -> String {
    format!("capa{capa}.{}", if tipo == "alfa" { "png" } else { "jpg" })
}

fn lee_carpeta(dir: &Path) -> Option<Vec<Bloque>> {
    let mut b = separa(&std::fs::read(dir.join("capas.bin")).ok()?)?;
    let n = b.iter().filter(|b| b.0.ends_with(".relieve")).count();
    for i in 0..n {
        let lee = |t: &str| std::fs::read(dir.join(archivo_de(&i.to_string(), t))).ok();
        b.push((format!("{i}.color"), false, lee("color")?));
        if let Some(a) = lee("alfa") { b.push((format!("{i}.alfa"), false, a)) }
    }
    Some(b)
}

/// Todo en un solo archivo.
pub fn empaqueta(dir: &Path, archivo: &Path) -> Result<(), String> {
    let mut b = lee_carpeta(dir).ok_or("en la carpeta no hay una foto 3D")?;
    abre(b.clone()).ok_or("la foto 3D de la carpeta está incompleta")?;
    b.iter_mut().for_each(|b| b.1 = b.0 == "foto" || b.0.ends_with(".relieve"));
    // Que nunca quede un archivo a medias con el nombre bueno.
    let tmp = archivo.with_extension("parte");
    std::fs::write(&tmp, junta(&b)).and_then(|_| std::fs::rename(&tmp, archivo)).map_err(|e| e.to_string())
}

// ───────────────────────────── Para Swift (include/foto_capas.h) ─────────────────────────────

use std::ffi::{CStr, c_char, c_void};

#[repr(C)]
#[derive(Clone, Copy)]
pub struct EscCapasAjustes {
    central: i32,
    lado: u32,
    margen: f32,
    relieve_fondo: f32,
    partes: u32,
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
    imagen: *const u8,
    imagen_bytes: usize,
    alfa: *const u8,
    alfa_bytes: usize,
    posiciones: *const f32,
    uv: *const f32,
    indices: *const u32,
    vertices: u32,
    triangulos: u32,
}

struct Abierta {
    imagen: Vec<u8>,
    alfa: Vec<u8>,
    pos: Vec<f32>,
    uv: Vec<f32>,
    ix: Vec<u32>,
}

pub struct EscCapas {
    info: EscCapasInfo,
    capas: Vec<Abierta>,
}

fn abre(mut b: Vec<Bloque>) -> Option<EscCapas> {
    let mut toma = |n: &str| b.iter_mut().find(|b| b.0 == n).map(|b| std::mem::take(&mut b.2));
    let foto = toma("foto").filter(|f| f.len() >= 96)?;
    let f = |b: &[u8], i: usize| f32::from_le_bytes([b[4 * i], b[4 * i + 1], b[4 * i + 2], b[4 * i + 3]]);
    let u = |b: &[u8], i: usize| f(b, i).to_bits() as usize;
    let t = |i: usize| [f(&foto, i), f(&foto, i + 1), f(&foto, i + 2)];
    let n = u(&foto, 23);
    let info = EscCapasInfo { ojo: t(0), derecha: t(3), arriba: t(6), delante: t(9), sujeto: t(12), campo: [f(&foto, 15), f(&foto, 16)], giro: f(&foto, 17), visto: f(&foto, 18), capas: n as u32 };
    let k = Intrinsics { fx: f(&foto, 19), fy: f(&foto, 20), cx: f(&foto, 21), cy: f(&foto, 22) };
    let (ojo, x, y, z) = (Vec3::from(t(0)), Vec3::from(t(3)), -Vec3::from(t(6)), Vec3::from(t(9)));
    let mut capas = vec![];
    for i in 0..n.min(16) {
        let r = toma(&format!("{i}.relieve")).filter(|r| r.len() >= 28)?;
        let (nv, nt) = (u(&r, 0), u(&r, 1));
        let q = [2, 3, 4, 5].map(|i| u(&r, i) as f32);
        let tope = f(&r, 6);
        let r = &r[28..];
        if r.len() != nv.checked_mul(9)?.checked_add(nt.checked_mul(12)?)? { return None }
        let [a, b, c] = [0, 1, 2].map(|i| sin_difs(&r[3 * nv * i..], nv, 3));
        let ix = sin_difs(&r[9 * nv..], 3 * nt, 4);
        if ix.iter().any(|i| *i as usize >= nv) { return None }
        let uv: Vec<f32> = a.iter().zip(&b).flat_map(|(a, b)| [*a as f32 / 65535.0, *b as f32 / 65535.0]).collect();
        let pos = uv.chunks_exact(2).zip(&c).flat_map(|(uv, c)| {
            let p = k.unproject(uv[0] * q[0] + q[2], uv[1] * q[1] + q[3], 1.0 / (*c as f32 / 65535.0 * tope).max(1e-4));
            (ojo + x * p.x + y * p.y + z * p.z).to_array()
        }).collect();
        capas.push(Abierta { imagen: toma(&format!("{i}.color"))?, alfa: toma(&format!("{i}.alfa")).unwrap_or_default(), pos, uv, ix });
    }
    (capas.len() == n && n > 0).then_some(EscCapas { info, capas })
}

unsafe fn avisa(error: *mut c_char, cabe: usize, t: &str) -> i32 {
    if !error.is_null() && cabe > 0 {
        let n = (0..=t.len().min(cabe - 1)).rev().find(|n| t.is_char_boundary(*n)).unwrap_or(0);
        unsafe {
            std::ptr::copy_nonoverlapping(t.as_ptr(), error.cast(), n);
            *error.add(n) = 0;
        }
    }
    -1
}

/// # Safety
/// Punteros como dice `foto_capas.h`.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_capas_empaqueta(carpeta: *const c_char, archivo: *const c_char, error: *mut c_char, cabe: usize) -> i32 {
    if carpeta.is_null() || archivo.is_null() { return unsafe { avisa(error, cabe, "faltan datos") } }
    let (Ok(c), Ok(a)) = (unsafe { CStr::from_ptr(carpeta) }.to_str(), unsafe { CStr::from_ptr(archivo) }.to_str()) else { return unsafe { avisa(error, cabe, "faltan datos") } };
    match empaqueta(Path::new(c), Path::new(a)) { Ok(()) => 0, Err(e) => unsafe { avisa(error, cabe, &e) } }
}

/// # Safety
/// Punteros como dice `foto_capas.h`.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_foto_capas(
    dataset: *const c_char, malla: *const crate::ffi::EscMesh, ajustes: *const EscCapasAjustes, salida: *const c_char, progreso: crate::textura_ffi::EscTexturaProgreso,
    usuario: *mut c_void, error: *mut c_char, cabe: usize,
) -> i32 {
    let falla = |t: &str| unsafe { avisa(error, cabe, t) };
    if dataset.is_null() || salida.is_null() { return falla("faltan datos") }
    let (Ok(d), Ok(s)) = (unsafe { CStr::from_ptr(dataset) }.to_str(), unsafe { CStr::from_ptr(salida) }.to_str()) else { return falla("faltan datos") };
    let mut a = Ajustes::default();
    if let Some(q) = unsafe { ajustes.as_ref() } {
        a.central = usize::try_from(q.central).ok();
        if q.lado > 0 { a.lado = (q.lado as usize).clamp(256, 8192) }
        if q.margen >= 0.0 { a.margen = q.margen.min(1.0) }
        if q.relieve_fondo >= 0.0 { a.fondo = q.relieve_fondo.min(1.0) }
        a.partes = q.partes != 0;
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
    let d = Path::new(d);
    let b = if d.is_dir() { lee_carpeta(d) } else { std::fs::read(d).ok().and_then(|b| separa(&b)) };
    b.and_then(abre).map_or(std::ptr::null_mut(), |c| Box::into_raw(Box::new(c)))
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
    *s = EscCapa {
        imagen: a.imagen.as_ptr(), imagen_bytes: a.imagen.len(), alfa: if a.alfa.is_empty() { std::ptr::null() } else { a.alfa.as_ptr() }, alfa_bytes: a.alfa.len(),
        posiciones: a.pos.as_ptr(), uv: a.uv.as_ptr(), indices: a.ix.as_ptr(), vertices: a.pos.len() as u32 / 3, triangulos: a.ix.len() as u32 / 3,
    };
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
        // Se guarda y se vuelve a abrir igual, suelta o en un archivo.
        let dir = std::env::temp_dir().join(format!("escaner_capas_{}", std::process::id()));
        escribe(&f, &dir).unwrap();
        let uno = dir.join("a.foto3d");
        empaqueta(&dir, &uno).unwrap();
        let b = std::fs::read(&uno).unwrap();
        for q in [abre(lee_carpeta(&dir).unwrap()).unwrap(), abre(separa(&b).unwrap()).unwrap()] {
            assert!(q.capas.len() == f.capas.len() && (q.info.giro - f.giro).abs() < 1e-6 && (Vec3::from(q.info.sujeto) - f.sujeto).length() < 1e-6);
            for (a, c) in q.capas.iter().zip(&f.capas) {
                assert!(a.ix.len() == c.ix.len() && a.alfa.is_empty() != c.transparente && !a.imagen.is_empty());
                let d = a.ix.iter().zip(&c.ix).map(|(i, j)| { let i = *i as usize; Vec3::new(a.pos[3 * i], a.pos[3 * i + 1], a.pos[3 * i + 2]).distance(c.pos[*j as usize].into()) }).fold(0.0, f32::max);
                assert!(d < 0.001, "{d}");
            }
        }
        // Un archivo cortado, de otra versión o de otra cosa, no se abre ni hace caer la app.
        assert!((0..b.len()).step_by(997).all(|n| separa(&b[..n]).and_then(abre).is_none()));
        assert!(separa(&{ let mut c = b.clone(); c[8] = 9; c }).is_none() && separa(b"hola").is_none());
        std::fs::remove_dir_all(&dir).unwrap();
        assert!(hace(&d, &Ajustes::default(), &|_| false).unwrap().is_none());
    }

    #[test]
    fn corta_en_los_saltos_y_no_en_las_cuestas() {
        let k = Intrinsics { fx: 50.0, fy: 50.0, cx: 10.0, cy: 5.0 };
        let hace = |d: &dyn Fn(usize) -> f32, liso: f32| { let mut c = Capa::default(); relieve(&mut c, &(0..200).map(|i| d(i % 20)).collect::<Vec<_>>(), 20, 10, 0, 0, 20, 10, 0.05, &k, Mat4::IDENTITY, |_| true, liso); c };
        assert_eq!(hace(&|x| 0.5 + 0.01 * x as f32, 0.0).pos.len(), 21 * 11);
        let c = hace(&|x| if x < 10 { 0.5 } else { 1.0 }, 0.0);
        assert_eq!((c.pos.len(), c.ix.len()), (22 * 11, 200 * 6));
        // En bloques: menos triángulos, sin perder superficie ni juntar los dos lados del salto.
        let area = |c: &Capa| c.ix.chunks_exact(3).map(|t| { let u = |i: usize| Vec2::from(c.uv[t[i] as usize]); (u(1) - u(0)).perp_dot(u(2) - u(0)).abs() * 0.5 }).sum::<f32>();
        let l = hace(&|x| if x < 10 { 0.5 } else { 1.0 }, 0.001);
        assert!(l.ix.len() < c.ix.len() / 2 && (area(&l) - 1.0).abs() < 1e-4, "{} {}", l.ix.len(), area(&l));
        assert!(l.ix.chunks_exact(3).all(|t| (l.pos[t[0] as usize][2] - l.pos[t[1] as usize][2]).abs() < 0.1));
        // Una cuesta: en un bloque cambia más que un salto, y sigue entera.
        let l = hace(&|x| 0.5 + 0.02 * x as f32, 0.02);
        assert!(l.ix.len() < 200 * 3 && (area(&l) - 1.0).abs() < 1e-4 && l.pos.iter().flatten().all(|v| v.is_finite()), "{} {}", l.ix.len(), area(&l));
        // Lo alargado pasa por debajo de lo de delante, y solo los pasos pedidos.
        let (v, es) = prolonga(&(0..200).map(|i| if i % 20 < 10 { 0.5 } else { 1.0 }).collect::<Vec<_>>(), 0.05, 20, 10, 4);
        assert!((0..200).all(|i| es[i] == (10..14).contains(&(i % 20)) && (!es[i] || v[i] == 0.5)));
    }

    #[test]
    fn el_mural_sigue_la_cuesta_y_no_los_muebles() {
        // Una pared en cuesta con un mueble delante que ocupa la décima parte.
        let (w, h) = (240, 180);
        let cuesta = |i: usize| 0.3 + 0.2 * (i / w) as f32 / h as f32;
        let d: Vec<f32> = (0..w * h).map(|i| if (100..125).contains(&(i % w)) && (60..85).contains(&(i / w)) { 0.9 } else { cuesta(i) }).collect();
        let m = mural(&d, w, h);
        let peor = (0..w * h).map(|i| (m[i] - cuesta(i)).abs()).fold(0.0, f32::max);
        let salto = (0..w * h).map(|i| vecinas(i, w, h).map(|j| (m[i] - m[j]).abs()).fold(0.0, f32::max)).fold(0.0, f32::max);
        assert!(salto < 0.01 && peor < 0.03, "{peor} {salto}");
    }

    #[test]
    fn separa_dos_objetos_y_no_un_brazo() {
        let (w, h) = (100, 80);
        let ag: Vec<[f32; 1]> = (0..w * h).map(|i| [((10..90).contains(&(i % w)) && (10..70).contains(&(i / w))) as u8 as f32]).collect();
        // Media figura a 1 m y media a 1,5.
        let (p, c) = separa_piezas(&ag, &(0..w * h).map(|i| if i % w < 60 { 1.0 } else { 0.66 }).collect::<Vec<_>>(), w, h);
        assert_eq!(c, vec![1.0, 0.66]);
        assert!((0..w * h).all(|i| if ag[i][0] > 0.0 { p[i] == (i % w >= 60) as u8 } else { p[i] == NINGUNA }));
        // La mitad de la derecha, 25 cm detrás, pero tocando por abajo: un cuerpo.
        let toca = |i: usize| if i % w < 60 { 1.0 } else if i / w > 50 { 0.95 } else { 0.8 };
        // En la máscara, lo suelto va aparte y el sujeto primero.
        let dos: Vec<[f32; 1]> = (0..w * h).map(|i| [(ag[i][0] > 0.0 && !(20..24).contains(&(i % w))) as u8 as f32]).collect();
        assert!(trozos(&ag, w, h).len() == 1 && trozos(&dos, w, h).iter().map(Vec::len).collect::<Vec<_>>() == vec![66 * 60, 10 * 60]);
        assert_eq!(separa_piezas(&ag, &(0..w * h).map(toca).collect::<Vec<_>>(), w, h).1.len(), 1);
        // Un brazo que sale poco a poco del cuerpo hasta 20 cm por delante: la misma pieza.
        let brazo = |i: usize| if (40..50).contains(&(i / w)) { 1.0 + 0.25 * ((i % w) as f32 / 80.0).min(1.0) } else { 1.0 };
        assert_eq!(separa_piezas(&ag, &(0..w * h).map(brazo).collect::<Vec<_>>(), w, h).1.len(), 1);
    }

    #[test]
    fn el_salto_va_al_borde_de_la_foto() {
        // Un mueble oscuro a la derecha de x = 20; el LiDAR pone su borde ondulado, hasta 3 celdas al lado.
        let (w, h) = (40, 40);
        let color: Vec<C3> = (0..w * h).map(|i| if i % w < 20 { [200.0; 3] } else { [60.0; 3] }).collect();
        let d: Vec<f32> = (0..w * h).map(|i| if ((i % w) as f32) < 20.0 + 3.0 * ((i / w) as f32 * 0.6).sin() { 0.4 } else { 0.9 }).collect();
        let mal = |d: &[f32]| (0..w * h).filter(|i| (d[*i] > 0.6) != (i % w >= 20)).count();
        let v = al_borde(&d, &color, &vec![9.0; w * h], 0.03, w, h);
        assert!(mal(&d) > 50 && mal(&v) <= 4, "{} {}", mal(&d), mal(&v));
        // Sin color que lo diga, se queda donde estaba: nada de inventar.
        let v = al_borde(&d, &vec![[128.0; 3]; w * h], &vec![9.0; w * h], 0.03, w, h);
        assert!((0..w * h).filter(|i| (v[*i] > 0.6) != (d[*i] > 0.6)).count() < 40);
    }

    #[test]
    fn encaja_lo_movido_y_rechaza_lo_que_no_casa() {
        let (w, h) = (400, 300);
        let t = |x: f32, y: f32| 128.0 + 50.0 * (x * 0.21).sin() * (y * 0.17).cos() + 40.0 * (x * 0.07 + 0.9 * (y * 0.11).sin()).cos();
        let hace = |f: &dyn Fn(f32, f32) -> (f32, f32)| -> Vec<f32> { (0..w * h).map(|i| { let (x, y) = f((i % w) as f32, (i / w) as f32); t(x, y) }).collect() };
        let a = hace(&|x, y| (x, y));
        let bien = |b: &[f32]| campo(&comunes(&a, b, w, h), w / 4, h / 4, 4.0).map(|e| (e.error.iter().filter(|e| **e < CASA.0).count() as f32 / e.error.len() as f32, e.mueve[75 * w / 8 / 2 + 50]));
        let (parte, m) = bien(&hace(&|x, y| (x - 3.3, y + 1.6))).unwrap();
        assert!(parte > 0.95 && (m[0] - 3.3).abs() < 0.3 && (m[1] + 1.6).abs() < 0.3, "{parte} {m:?}");
        // Movida distinto en cada sitio, pero poco a poco: se sigue.
        assert!(bien(&hace(&|x, y| (x + 0.02 * x - 3.0, y - 0.015 * x))).unwrap().0 > 0.9);
        // Otra imagen, o una pared lisa: fuera.
        assert!(bien(&hace(&|x, y| (y * 1.3, x * 0.7))).is_none_or(|b| b.0 < 0.1));
        assert!(bien(&vec![100.0; w * h]).is_none());
    }
}
