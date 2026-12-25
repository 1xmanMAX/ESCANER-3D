//! Notas de una malla escaneada sin conocer la verdad: qué dicen de ella fotogramas LiDAR y fotos que no se usaron.
//!
//! Cada nota tiene su trampa; por eso no se mira una sola:
//! - `error`: distancia entre lo medido y la malla en los dos sentidos, **contando como 3 cm lo que falta y lo que sobra**. Sin eso
//!   ganaría la malla que borra lo difícil. No ve los errores que comparten todos los fotogramas (un LiDAR que lee corto, una
//!   deriva lenta) ni la parte de la malla que nadie mira (`sin_comprobar`).
//! - `cobertura`: la sube una malla gorda o llena de velos.
//! - `dobles`, `rugosidad`: las mejora un vóxel grande, que no puede dibujar dos capas ni ruido fino.
//! - `bordes`: los reduce no escanear casi nada; el límite del escaneo también cuenta.
//! - fotos: premian la textura bien puesta, y en superficies lisas no dicen nada.

use crate::atlas::{normal_cara, rasteriza, vecinas};
use crate::camera::Intrinsics;
use crate::glb::MallaTexturizada;
use crate::mesh::Mesh;
use crate::spatial::HashGrid;
use crate::textura::Imagen;
use crate::tsdf::{DepthFrame, FusionOptions, weigh};
use glam::{IVec3, Mat3, Mat4, Quat, Vec2, Vec3};
use rayon::prelude::*;
use rustc_hash::FxHashMap;

/// Error máximo que se cuenta (m); lo que falta vale esto.
pub const TOPE: f32 = 0.03;

/// Malla vista desde una cámara: profundidad y triángulo de cada píxel.
pub struct Mapa {
    pub w: usize,
    pub h: usize,
    pub z: Vec<f32>,
    pub cara: Vec<u32>,
}

pub fn dibuja(p: &[[f32; 3]], indices: &[u32], cam_to_world: Mat4, k: Intrinsics, w: usize, h: usize) -> Mapa {
    dibuja_trozos(p, indices, None, cam_to_world, k, w, h)
}

/// Triángulos por trozo de [`trocea`].
const TROZO: usize = 128;

/// Esfera que contiene cada grupo de triángulos seguidos (en nuestras mallas, vecinos). Al dibujar la misma malla desde cientos de
/// fotos, permite saltarse lo que queda fuera de cada una.
pub fn trocea(p: &[[f32; 3]], indices: &[u32]) -> Vec<(Vec3, f32)> {
    indices.par_chunks(TROZO * 3).map(|t| {
        let (lo, hi) = t.iter().map(|&i| Vec3::from(p[i as usize])).fold((Vec3::MAX, Vec3::MIN), |a, q| (a.0.min(q), a.1.max(q)));
        ((lo + hi) * 0.5, (hi - lo).length() * 0.5)
    }).collect()
}

pub fn dibuja_trozos(p: &[[f32; 3]], indices: &[u32], esferas: Option<&[(Vec3, f32)]>, cam_to_world: Mat4, k: Intrinsics, w: usize, h: usize) -> Mapa {
    let m = cam_to_world.inverse();
    let mut o = Mapa { w, h, z: vec![f32::INFINITY; w * h], cara: vec![u32::MAX; w * h] };
    // Planos laterales de la pirámide de visión, hacia dentro.
    let lados = [
        Vec3::new(k.fx, 0.0, k.cx), Vec3::new(-k.fx, 0.0, w as f32 - k.cx),
        Vec3::new(0.0, k.fy, k.cy), Vec3::new(0.0, -k.fy, h as f32 - k.cy),
    ].map(Vec3::normalize);
    for (n, trozo) in indices.chunks(TROZO * 3).enumerate() {
        if let Some(&(c, r)) = esferas.and_then(|e| e.get(n)) {
            let c = m.transform_point3(c);
            if c.z < -r || lados.iter().any(|l| l.dot(c) < -r) {
                continue;
            }
        }
        for (f, t) in trozo.chunks_exact(3).enumerate() {
            let q = [0, 1, 2].map(|i| m.transform_point3(p[t[i] as usize].into()));
            if q.iter().any(|q| q.z < 0.03) {
                continue;
            }
            let s = q.map(|q| Vec2::new(k.fx * q.x / q.z + k.cx, k.fy * q.y / q.z + k.cy));
            if s.iter().all(|s| s.x < 0.0) || s.iter().all(|s| s.y < 0.0) || s.iter().all(|s| s.x > w as f32) || s.iter().all(|s| s.y > h as f32) {
                continue;
            }
            let inv = Vec3::new(1.0 / q[0].z, 1.0 / q[1].z, 1.0 / q[2].z);
            rasteriza(s, w, h, 1e-3, |x, y, b| {
                let (z, i) = (1.0 / b.dot(inv), y * w + x);
                if z < o.z[i] {
                    (o.z[i], o.cara[i]) = (z, (n * TROZO + f) as u32);
                }
            });
        }
    }
    o
}

/// Fotograma apartado: solo confianza alta y sin píxeles voladores.
pub struct Apartado<'a> {
    pub depth: &'a [f32],
    pub conf: &'a [u8],
    pub w: usize,
    pub h: usize,
    pub k: Intrinsics,
    /// Con la corrección que llevara el modelo en ese momento.
    pub cam_to_world: Mat4,
}

/// Esfera (centro, radio) que se puntúa.
pub type Zona = Option<(Vec3, f32)>;

/// Hacia dónde apuntan las cámaras cuando se rodea un objeto: el punto más cercano a todos sus ejes, con radio de la mitad de la
/// distancia mediana. `None` si no rodean nada (ejes casi paralelos, o el punto queda detrás o lejísimos).
pub fn centro_de_atencion(poses: &[Mat4]) -> Zona {
    let (mut a, mut b) = (glam::DMat3::ZERO, glam::DVec3::ZERO);
    for p in poses {
        let (o, d) = (p.w_axis.truncate().as_dvec3(), p.z_axis.truncate().as_dvec3().normalize());
        let m = glam::DMat3::IDENTITY - glam::DMat3::from_cols(d * d.x, d * d.y, d * d.z);
        a += m;
        b += m * o;
    }
    if poses.is_empty() || a.determinant() < 1e-3 * (poses.len() as f64).powi(3) {
        return None;
    }
    let c = (a.inverse() * b).as_vec3();
    let mut l: Vec<f32> = poses.iter().map(|p| p.w_axis.truncate().distance(c)).collect();
    l.sort_unstable_by(f32::total_cmp);
    let r = l[l.len() / 2];
    let delante = poses.iter().filter(|p| (c - p.w_axis.truncate()).dot(p.z_axis.truncate()) > 0.0).count();
    (delante * 10 > poses.len() * 9 && r < 3.0).then_some((c, r * 0.5))
}

#[derive(Clone, Copy, Debug, Default)]
pub struct NotaLidar {
    /// Media de `falta` y `sobra` (mm): la nota principal.
    pub error: f32,
    /// De lo medido a la malla (mm); donde no hay malla a menos de 3 cm, 30. La empeora borrar.
    pub falta: f32,
    /// De la malla a lo medido (mm); 30 donde el LiDAR ve a través. La empeoran los velos y las paredes gordas.
    pub sobra: f32,
    /// `falta` hasta 1 m de la cámara y más allá.
    pub cerca: f32,
    pub lejos: f32,
    /// mm de media sin promediar ni recolocar: ruido del LiDAR, deriva y forma, todo junto.
    pub bruto: f32,
    /// % de lo medido que tiene malla a menos de 3 cm.
    pub cobertura: f32,
    /// % de la malla que ningún fotograma apartado ve: de eso no se sabe nada.
    pub sin_comprobar: f32,
}

/// Suma con signo de lo que se ve en un mismo sitio: el ruido se cancela y queda el error de la malla.
#[derive(Default, Clone, Copy)]
struct Celda {
    suma: f32,
    aciertos: f32,
    fallos: f32,
}

impl Celda {
    fn junta(&mut self, o: &Self) {
        (self.suma, self.aciertos, self.fallos) = (self.suma + o.suma, self.aciertos + o.aciertos, self.fallos + o.fallos);
    }
    /// (error en m, peso)
    fn error(&self) -> (f64, f64) {
        let n = self.aciertos + self.fallos;
        let e = self.suma.abs() + TOPE * self.fallos;
        ((e / n.max(1.0)) as f64, n as f64)
    }
}

pub fn lidar(malla: &Mesh, frames: &[Apartado], zona: Zona) -> NotaLidar {
    type Celdas = FxHashMap<(IVec3, u8), Celda>;
    let normales: Vec<Vec3> = malla.indices.chunks_exact(3).map(|t| {
        let p = |i: usize| Vec3::from(malla.positions[t[i] as usize]);
        (p(1) - p(0)).cross(p(2) - p(0)).normalize_or_zero()
    }).collect();
    let dentro = |p: Vec3| zona.is_none_or(|(c, r)| p.distance(c) < r);
    let (mut mp, mut mn) = puntos(malla, if zona.is_some() { 0.005 } else { 0.015 });
    let mut i = 0;
    mn.retain(|_| { i += 1; dentro(mp[i - 1]) });
    mp.retain(|p| dentro(*p));
    let lado = if zona.is_some() { 0.015 } else { 0.04 };
    struct Parte {
        cerca: Celdas,
        lejos: Celdas,
        malla: Vec<(u32, f32)>,
        bruto: (f64, f64),
    }
    let r: Vec<Parte> = frames.par_iter().map(|f| {
        let df = DepthFrame { depth: f.depth, width: f.w, height: f.h, stride: f.w, confidence: Some((f.conf, f.w)), min_confidence: 2, intrinsics: f.k, cam_to_world: f.cam_to_world, color: None };
        let px = weigh(&df, 0.0, (0.15, 5.0), &FusionOptions { drop_flying: true, ..Default::default() });
        let pts: Vec<(usize, Vec3)> = px.iter().enumerate().filter(|(_, p)| p.weight > 0.0)
            .map(|(i, p)| (i, f.k.unproject((i % f.w) as f32 + 0.5, (i / f.w) as f32 + 0.5, p.depth))).collect();
        let mut pose = f.cam_to_world;
        let mut mapa = dibuja(&malla.positions, &malla.indices, pose, f.k, f.w, f.h);
        let mut bruto = (0.0, 0.0);
        for &(i, p) in pts.iter().step_by(5).filter(|(_, p)| dentro(pose.transform_point3(*p))) {
            bruto = (bruto.0 + compara(i, p, &mapa, &normales, pose, f.k).map_or(TOPE, |x| x.0.abs()) as f64, bruto.1 + 1.0);
        }
        // Se recoloca el fotograma (con todo lo que ve): si no, la deriva taparía las diferencias de forma.
        for _ in 0..2 {
            pose = recoloca(&pts, &mapa, &normales, pose, f.cam_to_world, f.k);
            mapa = dibuja(&malla.positions, &malla.indices, pose, f.k, f.w, f.h);
        }
        let (mut cerca, mut lejos) = (Celdas::default(), Celdas::default());
        for &(i, p) in &pts {
            let q = pose.transform_point3(p);
            if !dentro(q) {
                continue;
            }
            // Sin malla al lado no hay normal: basta con saber desde dónde se mira.
            let (c, n) = match compara(i, p, &mapa, &normales, pose, f.k) {
                Some((d, n)) => (Celda { suma: d, aciertos: 1.0, fallos: 0.0 }, n),
                None => (Celda { suma: 0.0, aciertos: 0.0, fallos: 1.0 }, pose.w_axis.truncate() - q),
            };
            let m = n.abs();
            let eje = if m.x > m.y && m.x > m.z { 0 } else if m.y > m.z { 1 } else { 2 };
            let clave = ((q / lado).floor().as_ivec3(), eje * 2 + (n[eje as usize] > 0.0) as u8);
            if p.z < 1.0 { &mut cerca } else { &mut lejos }.entry(clave).or_default().junta(&c);
        }
        // Al revés: cada punto de la malla que este fotograma ve, contra lo que midió ahí (también con confianza media).
        let inv = pose.inverse();
        let r = Mat3::from_mat4(inv);
        let mut vistos = Vec::new();
        for (j, (&p, &n)) in mp.iter().zip(&mn).enumerate() {
            let c = inv.transform_point3(p);
            let Some((x, y)) = f.k.project(c) else { continue };
            if x < 1.0 || y < 1.0 || x >= f.w as f32 - 1.0 || y >= f.h as f32 - 1.0 {
                continue;
            }
            let i = y as usize * f.w + x as usize;
            let cs = -(r * n).dot(c) / c.length();
            if cs < 0.2 || f.conf[i] == 0 || f.depth[i] <= 0.0 || f.depth[i] > 5.0 || c.z > mapa.z[i] + 0.004 + 2.0 * c.z / f.k.fx / cs {
                continue;
            }
            // Hasta el plano de la malla: así el escorzo no cuenta. Positivo = lo medido queda detrás de la malla.
            let nn = r * n;
            let al_plano = |i: usize| nn.dot(c - f.k.unproject((i % f.w) as f32 + 0.5, (i / f.w) as f32 + 0.5, f.depth[i]));
            let cruz = [i, i - 1, i + 1, i - f.w, i + f.w].map(|q| f.depth[q]);
            let (lo, hi) = cruz.iter().filter(|d| **d > 0.0).fold((f32::MAX, 0f32), |a, d| (a.0.min(*d), a.1.max(*d)));
            // En un canto vale el vecino que más se parece: medio píxel no es un error de la malla.
            let d = if hi - lo < 0.04 { al_plano(i) } else {
                [i, i - 1, i + 1, i - f.w, i + f.w].into_iter().filter(|q| f.depth[*q] > 0.0).map(al_plano).min_by(|a, b| a.abs().total_cmp(&b.abs())).unwrap()
            };
            if d > -TOPE {
                vistos.push((j as u32, d)); // si lo medido queda bastante por delante, tapa: no dice nada de este punto
            }
        }
        Parte { cerca, lejos, malla: vistos, bruto }
    }).collect();
    let suma = |g: fn(&Parte) -> &Celdas| {
        let mut t = Celdas::default();
        r.iter().flat_map(|p| g(p)).for_each(|(k, c)| t.entry(*k).or_default().junta(c));
        t.values().fold([0f64; 3], |a, c| {
            let (e, n) = c.error();
            [a[0] + e * n, a[1] + n, a[2] + c.aciertos as f64]
        })
    };
    let (c, l) = (suma(|p| &p.cerca), suma(|p| &p.lejos));
    let mut m = vec![Celda::default(); mp.len()];
    for &(j, d) in r.iter().flat_map(|p| &p.malla) {
        m[j as usize].junta(&if d < TOPE { Celda { suma: d, aciertos: 1.0, fallos: 0.0 } } else { Celda { suma: 0.0, aciertos: 0.0, fallos: 1.0 } });
    }
    // Media por punto de malla (todos ocupan la misma área), no por observación.
    let vistos: Vec<f64> = m.iter().map(Celda::error).filter(|e| e.1 > 0.0).map(|e| e.0).collect();
    let mm = |s: f64, n: f64| if n > 0.0 { (s / n * 1e3) as f32 } else { TOPE * 1e3 };
    let (falta, sobra) = (mm(c[0] + l[0], c[1] + l[1]), mm(vistos.iter().sum(), vistos.len() as f64));
    let b = r.iter().fold((0.0, 0.0), |a, p| (a.0 + p.bruto.0, a.1 + p.bruto.1));
    NotaLidar {
        error: (falta + sobra) / 2.0, falta, sobra,
        cerca: if c[1] > 0.0 { mm(c[0], c[1]) } else { 0.0 },
        lejos: if l[1] > 0.0 { mm(l[0], l[1]) } else { 0.0 },
        bruto: mm(b.0, b.1),
        cobertura: ((c[2] + l[2]) / (c[1] + l[1]).max(1.0) * 100.0) as f32,
        sin_comprobar: (1.0 - vistos.len() as f64 / mp.len().max(1) as f64) as f32 * 100.0,
    }
}

fn punto(m: &Mapa, i: usize, k: Intrinsics) -> Vec3 {
    k.unproject((i % m.w) as f32 + 0.5, (i / m.w) as f32 + 0.5, m.z[i])
}

/// Distancia con signo (m) de un punto medido al plano de la malla que hay en su píxel o al lado, y la normal en el mundo.
fn compara(i: usize, p: Vec3, m: &Mapa, n: &[Vec3], pose: Mat4, k: Intrinsics) -> Option<(f32, Vec3)> {
    let r = Mat3::from_mat4(pose).transpose();
    let (x, y) = (i % m.w, i / m.w);
    let mut mejor: Option<(f32, Vec3)> = None;
    for v in y.saturating_sub(1)..(y + 2).min(m.h) {
        for u in x.saturating_sub(1)..(x + 2).min(m.w) {
            let j = v * m.w + u;
            if m.cara[j] == u32::MAX {
                continue;
            }
            let q = p - punto(m, j, k);
            let nn = n[m.cara[j] as usize];
            let d = (r * nn).dot(q);
            if q.length() < TOPE * 2.0 && d.abs() < mejor.map_or(TOPE, |x| x.0.abs()) {
                mejor = Some((d, nn));
            }
        }
    }
    mejor
}

/// Un paso de ICP punto a plano con correspondencia por píxel, anclado a la pose de partida.
fn recoloca(pts: &[(usize, Vec3)], m: &Mapa, n: &[Vec3], pose: Mat4, inicio: Mat4, k: Intrinsics) -> Mat4 {
    let r = Mat3::from_mat4(pose).transpose();
    let (mut h, mut g) = ([[0f64; 6]; 6], [0f64; 6]);
    for &(i, p) in pts {
        if m.cara[i] == u32::MAX {
            continue;
        }
        let nn = r * n[m.cara[i] as usize];
        let e = nn.dot(p - punto(m, i, k));
        if e.abs() > 0.05 {
            continue;
        }
        let c = p.cross(nn);
        let j = [c.x, c.y, c.z, nn.x, nn.y, nn.z].map(|x| x as f64);
        let w = 1.0 / (1.0 + (e as f64 / 0.008).powi(2)).powi(2);
        for a in 0..6 {
            g[a] -= w * j[a] * e as f64;
            for b in 0..6 {
                h[a][b] += w * j[a] * j[b];
            }
        }
    }
    // Ancla suave: lo que la escena no fija se queda como estaba.
    let peso = 0.02 * pts.len().max(1) as f64;
    (0..6).for_each(|a| h[a][a] += peso);
    let Some(x) = crate::alinear_fotos::resuelve(h, g) else { return pose };
    let f = |i: usize| Vec3::new(x[i] as f32, x[i + 1] as f32, x[i + 2] as f32);
    let nueva = pose * Mat4::from_rotation_translation(Quat::from_scaled_axis(f(0)), f(3));
    let d = inicio.inverse() * nueva;
    if d.w_axis.truncate().length() > 0.05 || Quat::from_mat4(&d).xyz().length() > 0.026 { pose } else { nueva }
}

#[derive(Clone, Copy, Debug, Default)]
pub struct NotaForma {
    pub area: f32,
    /// % del área con otra capa que mira al mismo lado a entre 1 y 3 cm. Una pared fina de verdad mira a lados opuestos.
    pub dobles: f32,
    /// mm RMS respecto al plano local (radio 2 cm), mediana.
    pub rugosidad: f32,
    /// Metros de borde abierto por m².
    pub bordes: f32,
    /// % del área en trozos sueltos de menos de 20 cm².
    pub motas: f32,
}

/// Puntos repartidos por la malla y sus normales, uno por cada `paso`² de área.
pub fn puntos(malla: &Mesh, paso: f32) -> (Vec<Vec3>, Vec<Vec3>) {
    let p: Vec<Vec3> = malla.positions.iter().map(|p| Vec3::from(*p)).collect();
    let (mut out, mut nor) = (Vec::new(), Vec::new());
    let (mut acum, mut s) = (0.5f32, 0x9E37_79B9u32);
    let mut azar = || {
        s ^= s << 13;
        s ^= s >> 17;
        s ^= s << 5;
        s as f32 / u32::MAX as f32
    };
    for t in malla.indices.chunks_exact(3) {
        let n = normal_cara(&p, t);
        acum += n.length() * 0.5 / (paso * paso);
        while acum >= 1.0 {
            acum -= 1.0;
            let (a, b) = (azar().sqrt(), azar());
            let [i, j, k] = [0, 1, 2].map(|i| p[t[i] as usize]);
            out.push(i * (1.0 - a) + j * (a * (1.0 - b)) + k * (a * b));
            nor.push(n.normalize_or_zero());
        }
    }
    (out, nor)
}

pub fn forma(malla: &Mesh, zona: Zona) -> NotaForma {
    let recorte;
    let malla = if let Some((c, r)) = zona {
        let p = |i: u32| Vec3::from(malla.positions[i as usize]).distance(c) < r;
        let indices = malla.indices.chunks_exact(3).filter(|t| t.iter().all(|&i| p(i))).flatten().copied().collect();
        recorte = Mesh { positions: malla.positions.clone(), indices, ..Default::default() };
        &recorte
    } else {
        malla
    };
    let p: Vec<Vec3> = malla.positions.iter().map(|p| Vec3::from(*p)).collect();
    let areas: Vec<f32> = malla.indices.chunks_exact(3).map(|t| normal_cara(&p, t).length() * 0.5).collect();
    let area: f32 = areas.iter().sum();
    if !(area > 0.0) {
        return NotaForma::default();
    }
    let paso = (area / 300_000.0).sqrt().max(0.005);
    let (q, n) = puntos(malla, paso);
    let rejilla = HashGrid::new(&q, 0.015);
    let lateral = (1.2 * paso).max(0.006);
    let mut r: Vec<(bool, f32)> = (0..q.len()).into_par_iter().step_by(3).map(|i| {
        let (mut doble, mut l) = (false, Vec::new());
        rejilla.for_each_within(&q, q[i], 0.03, |j, d2| {
            let j = j as usize;
            let v = q[j] - q[i];
            let a = v.dot(n[i]);
            let mismo = n[i].dot(n[j]);
            doble |= a.abs() > 0.01 && (d2 - a * a).max(0.0).sqrt() < lateral && mismo > 0.7;
            if d2 < 0.0004 && mismo > 0.5 {
                l.push((v, n[j]));
            }
        });
        let m = l.iter().map(|x| x.1).sum::<Vec3>().normalize_or_zero();
        let c = l.iter().map(|x| x.0).sum::<Vec3>() / l.len().max(1) as f32;
        let rms = (l.iter().map(|x| m.dot(x.0 - c).powi(2)).sum::<f32>() / l.len().max(1) as f32).sqrt();
        (doble, if l.len() >= 6 { rms } else { f32::NAN })
    }).collect();
    let dobles = r.iter().filter(|x| x.0).count() as f32 / r.len().max(1) as f32 * 100.0;
    r.retain(|x| x.1.is_finite());
    r.sort_unstable_by(|a, b| a.1.total_cmp(&b.1));
    let v = vecinas(&malla.indices);
    let mut borde = 0.0;
    for (f, v) in v.iter().enumerate() {
        for e in (0..3).filter(|&e| v[e] == u32::MAX) {
            borde += p[malla.indices[f * 3 + e] as usize].distance(p[malla.indices[f * 3 + (e + 1) % 3] as usize]);
        }
    }
    let (mut vista, mut motas, mut pila) = (vec![false; v.len()], 0.0, Vec::new());
    for f in 0..v.len() {
        if vista[f] {
            continue;
        }
        vista[f] = true;
        pila.push(f);
        let mut s = 0.0;
        while let Some(f) = pila.pop() {
            s += areas[f];
            for &g in v[f].iter().filter(|&&g| g != u32::MAX) {
                if !std::mem::replace(&mut vista[g as usize], true) {
                    pila.push(g as usize);
                }
            }
        }
        if s < 0.002 {
            motas += s;
        }
    }
    NotaForma { area, dobles, rugosidad: r.get(r.len() / 2).map_or(0.0, |x| x.1 * 1e3), bordes: borde / area, motas: motas / area * 100.0 }
}

/// Parecido (0–1) de una foto apartada con la malla con textura: correlación media por cuadros de 16×16 con algo de dibujo.
/// Un cuadro sin malla vale 0. No depende de la exposición. `None` si la foto es lisa.
pub fn foto(m: &MallaTexturizada, img: &Imagen, cam_to_world: Mat4, k: Intrinsics) -> Option<f32> {
    let mapa = dibuja(&m.posiciones, &m.indices, cam_to_world, k, img.w, img.h);
    let gris = |c: [f32; 3]| 0.3 * c[0] + 0.59 * c[1] + 0.11 * c[2];
    let inv = cam_to_world.inverse();
    let ve = |i: usize| -> Option<f32> {
        let f = mapa.cara[i];
        if f == u32::MAX {
            return None;
        }
        let t = [0, 1, 2].map(|j| m.indices[f as usize * 3 + j] as usize);
        let q = t.map(|t| inv.transform_point3(m.posiciones[t].into()));
        let p = punto(&mapa, i, k);
        let n = (q[1] - q[0]).cross(q[2] - q[0]);
        let b1 = (p - q[0]).cross(q[2] - q[0]).dot(n) / n.length_squared();
        let b2 = (q[1] - q[0]).cross(p - q[0]).dot(n) / n.length_squared();
        let uv = Vec2::from(m.uv[t[0]]) * (1.0 - b1 - b2) + Vec2::from(m.uv[t[1]]) * b1 + Vec2::from(m.uv[t[2]]) * b2;
        let (x, y) = ((uv.x * m.ancho as f32 - 0.5).clamp(0.0, m.ancho as f32 - 1.001), (uv.y * m.alto as f32 - 0.5).clamp(0.0, m.alto as f32 - 1.001));
        let (a, b) = (x.fract(), y.fract());
        let g = |dx: usize, dy: usize| {
            let o = ((y as usize + dy) * m.ancho + x as usize + dx) * 3;
            gris([m.atlas[o] as f32, m.atlas[o + 1] as f32, m.atlas[o + 2] as f32])
        };
        Some((g(0, 0) * (1.0 - a) + g(1, 0) * a) * (1.0 - b) + (g(0, 1) * (1.0 - a) + g(1, 1) * a) * b)
    };
    const L: usize = 16;
    let (mut s, mut n) = (0.0, 0);
    for by in 0..img.h / L {
        for bx in 0..img.w / L {
            let px = |j: usize| (by * L + j / L) * img.w + bx * L + j % L;
            let r: Vec<f32> = (0..L * L).map(|j| px(j) * 3).map(|o| gris([img.rgb[o] as f32, img.rgb[o + 1] as f32, img.rgb[o + 2] as f32])).collect();
            let mr = r.iter().sum::<f32>() / r.len() as f32;
            let vr = r.iter().map(|x| (x - mr).powi(2)).sum::<f32>();
            if vr < 36.0 * r.len() as f32 {
                continue; // desviación < 6 niveles
            }
            n += 1;
            let q: Vec<Option<f32>> = (0..L * L).map(|j| ve(px(j))).collect();
            let hay: Vec<f32> = q.iter().flatten().copied().collect();
            if hay.len() < L * L * 9 / 10 {
                continue;
            }
            let mq = hay.iter().sum::<f32>() / hay.len() as f32;
            let vq = hay.iter().map(|x| (x - mq).powi(2)).sum::<f32>();
            let c: f32 = r.iter().zip(&q).filter_map(|(r, q)| Some((r - mr) * ((*q)? - mq))).sum();
            s += (c / (vr * vq).sqrt().max(1e-3)).max(0.0);
        }
    }
    (n >= 20).then(|| s / n as f32)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Cuadrado de 40 cm en z = `z`, mirando a −z, sin el trozo x > `hasta`.
    fn plano(z: f32, hasta: f32) -> Mesh {
        let mut m = Mesh::default();
        for j in 0..=40 {
            for i in 0..=40 {
                m.positions.push([i as f32 * 0.01 - 0.2, j as f32 * 0.01 - 0.2, z]);
            }
        }
        for j in 0..40u32 {
            for i in 0..40u32 {
                let a = j * 41 + i;
                if m.positions[a as usize][0] < hasta {
                    m.indices.extend([a, a + 41, a + 1, a + 1, a + 41, a + 42]);
                }
            }
        }
        m
    }

    fn junta(a: &Mesh, b: &Mesh) -> Mesh {
        let mut m = a.clone();
        let n = m.positions.len() as u32;
        m.positions.extend(&b.positions);
        m.indices.extend(b.indices.iter().map(|i| i + n));
        m
    }

    #[test]
    fn borrar_no_gana_y_las_capas_se_ven() {
        let (w, h, k) = (128, 96, Intrinsics { fx: 170.0, fy: 170.0, cx: 64.0, cy: 48.0 });
        let (d, c) = (vec![0.5f32; w * h], vec![2u8; w * h]);
        let f = [Apartado { depth: &d, conf: &c, w, h, k, cam_to_world: Mat4::IDENTITY }];
        let buena = lidar(&plano(0.5, 1.0), &f, None);
        let recortada = lidar(&plano(0.5, 0.0), &f, None);
        assert!(buena.error < 0.1 && buena.cobertura > 99.0, "{buena:?}");
        assert!(recortada.falta > 10.0 && recortada.sobra < 0.1 && recortada.cobertura < 60.0, "{recortada:?}");
        // 4 mm de desplazamiento: se ve sin recolocar y casi desaparece al recolocar.
        let movida = lidar(&plano(0.504, 1.0), &f, None);
        assert!(movida.bruto > 3.5 && movida.error < 1.0, "{movida:?}");

        // Un velo 5 cm por delante: no falta nada detrás de él, pero sobra.
        let velo = lidar(&junta(&plano(0.5, 1.0), &plano(0.45, -0.1)), &f, None);
        assert!(velo.sobra > 5.0, "{velo:?}");

        let doble = forma(&junta(&plano(0.5, 1.0), &plano(0.515, 1.0)), None);
        assert!(doble.dobles > 90.0 && forma(&plano(0.5, 1.0), None).dobles == 0.0, "{doble:?}");
        // Las dos caras de una tabla no son una capa doble.
        let mut reves = plano(0.515, 1.0);
        reves.indices.chunks_exact_mut(3).for_each(|t| t.swap(0, 1));
        assert_eq!(forma(&junta(&plano(0.5, 1.0), &reves), None).dobles, 0.0);
    }

    #[test]
    fn saltarse_trozos_no_cambia_el_dibujo() {
        let m = junta(&plano(0.5, 1.0), &plano(0.3, -0.1));
        let e = trocea(&m.positions, &m.indices);
        let k = Intrinsics { fx: 170.0, fy: 170.0, cx: 60.0, cy: 50.0 };
        for i in 0..12 {
            let c = Mat4::from_rotation_translation(Quat::from_rotation_y(i as f32 * 0.25 - 1.0), Vec3::new(0.05 * i as f32 - 0.3, 0.1, 0.1));
            let (a, b) = (dibuja(&m.positions, &m.indices, c, k, 128, 96), dibuja_trozos(&m.positions, &m.indices, Some(&e), c, k, 128, 96));
            assert!(a.cara == b.cara && a.z == b.z);
        }
    }

    #[test]
    fn centro_al_rodear() {
        let c = Vec3::new(1.0, 0.2, -2.0);
        let l: Vec<Mat4> = (0..12).map(|i| {
            let o = c + Vec3::new((i as f32 * 0.5).cos(), 0.4, (i as f32 * 0.5).sin());
            let z = (c - o).normalize();
            let x = z.cross(Vec3::Y).normalize();
            Mat4::from_cols(x.extend(0.0), z.cross(x).extend(0.0), z.extend(0.0), o.extend(1.0))
        }).collect();
        let (p, r) = centro_de_atencion(&l).unwrap();
        assert!(p.distance(c) < 1e-3 && (r - 0.54).abs() < 0.01, "{p} {r}");
        assert!(centro_de_atencion(&vec![l[0]; 5]).is_none());
    }
}
