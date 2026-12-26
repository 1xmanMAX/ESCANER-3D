//! Forma y color a la vez, contra las fotos: un volumen disperso de distancia con signo y color que se dibuja por trazado de rayos
//! diferenciable y se corrige hasta que lo dibujado se parece a cada foto.
//!
//! Parte de una malla aproximada (LiDAR, o la que salga de solo fotos). A diferencia de pegar fotos a una malla fija o de comparar
//! parches entre fotos, aquí cuentan también las siluetas y lo liso, y la superficie puede crecer donde no había medida.
//!
//! Ideas, sin código ajeno: peso de cada muestra a partir de la distancia (NeuS, Wang et al. 2021), vóxeles sin red neuronal (Voxurf,
//! Wu et al. 2022; SVRecon, 2025). Todo son bucles simples sobre bloques de 8³: se puede llevar a Metal tal cual.

use crate::camera::Intrinsics;
use crate::mesh::Mesh;
use crate::spatial::HashGrid;
use glam::{IVec3, Mat4, Vec3};
use rayon::prelude::*;
use std::sync::atomic::{AtomicU32, Ordering::Relaxed};

const B: usize = 8;
const B3: usize = B * B * B;
/// Valores por vértice: distancia, rojo, verde, azul y brillo según la dirección (3).
const C: usize = 7;
const NADA: u32 = u32::MAX;

pub struct Vista {
    pub w: usize,
    pub h: usize,
    pub k: Intrinsics,
    pub cam_to_world: Mat4,
    /// RGB 0–1.
    pub rgb: Vec<f32>,
    /// Lo que se ve detrás de la zona (RGB 0–1; NaN en rojo = no se sabe).
    pub fondo: Vec<f32>,
}

impl Vista {
    /// Mitad de tamaño.
    pub fn mitad(&self) -> Vista {
        let (w, h) = (self.w / 2, self.h / 2);
        let r = |d: &[f32]| {
            let mut o = Vec::with_capacity(w * h * 3);
            for y in 0..h {
                for x in 0..w {
                    for c in 0..3 {
                        let g = |i: usize, j: usize| d[((2 * y + j) * self.w + 2 * x + i) * 3 + c];
                        o.push(0.25 * (g(0, 0) + g(1, 0) + g(0, 1) + g(1, 1)));
                    }
                }
            }
            o
        };
        Vista { w, h, k: self.k.scaled(0.5, 0.5), cam_to_world: self.cam_to_world, rgb: r(&self.rgb), fondo: r(&self.fondo) }
    }
}

/// Pone en cada vista lo que hay detrás de la zona: la malla de fuera, con su color por vértice.
pub fn pon_fondo(malla: &Mesh, vistas: &mut [Vista], lo: Vec3, hi: Vec3) {
    let p = |i: u32| Vec3::from(malla.positions[i as usize]);
    let fuera: Vec<u32> = malla.indices.par_chunks_exact(3).filter(|t| {
        let c = (p(t[0]) + p(t[1]) + p(t[2])) / 3.0;
        c.cmplt(lo).any() || c.cmpgt(hi).any()
    }).flatten_iter().copied().collect();
    if malla.colors.len() != malla.positions.len() { return }
    vistas.par_iter_mut().for_each(|v| {
        let m = crate::notas::dibuja(&malla.positions, &fuera, v.cam_to_world, v.k, v.w, v.h);
        for (i, f) in m.cara.iter().enumerate() {
            let c = if *f == u32::MAX { [f32::NAN; 3] } else {
                let t = &fuera[*f as usize * 3..][..3];
                std::array::from_fn(|k| t.iter().map(|&j| malla.colors[j as usize][k] as f32).sum::<f32>() / 765.0)
            };
            v.fondo[i * 3..i * 3 + 3].copy_from_slice(&c);
        }
    });
}

#[derive(Clone, Copy, Debug)]
pub struct Nivel {
    pub voxel: f32,
    /// Tamaño del píxel sobre el objeto (m), al menos: primero fotos borrosas, para llegar desde lejos.
    pub pixel: f32,
    pub pasos: usize,
    /// Anchura de la superficie (m) al empezar y al acabar.
    pub beta: (f32, f32),
    /// Cuánto puede moverse la distancia en un paso, en vóxeles.
    pub lr: (f32, f32),
    /// Tirón hacia la media de los vecinos en cada paso. En vóxeles gruesos, poco: se come lo que mide un vóxel de grosor.
    pub suave: f32,
}

#[derive(Clone, Debug)]
pub struct Parametros {
    pub niveles: Vec<Nivel>,
    /// Que la distancia sea una distancia.
    pub eikonal: f32,
    /// Con una partida buena: tirón hacia ella en cada paso, desvío máximo (m), y suavizar el desvío en vez de la superficie, que así no
    /// encoge cantos ni piezas finas. Donde las fotos no dicen nada, se queda la partida.
    pub apego: f32,
    pub limite: f32,
    pub sobre_partida: bool,
    /// Suelo de la normalización del paso, en veces la derivada típica: donde las fotos dicen poco, manda la suavidad.
    pub piso: f32,
    /// Rayos por paso.
    pub rayos: usize,
}

impl Default for Parametros {
    fn default() -> Self {
        Self {
            niveles: vec![
                Nivel { voxel: 0.006, pixel: 0.0027, pasos: 100, beta: (0.0042, 0.0018), lr: (0.08, 0.02), suave: 0.04 },
                Nivel { voxel: 0.003, pixel: 0.00135, pasos: 100, beta: (0.0021, 0.0009), lr: (0.08, 0.02), suave: 0.1 },
            ],
            eikonal: 0.1,
            apego: 0.0,
            limite: f32::INFINITY,
            sobre_partida: false,
            piso: 1.0,
            rayos: 120_000,
        }
    }
}

/// Superficie de partida, a puntos.
pub struct Puntos {
    pub p: Vec<Vec3>,
    pub n: Vec<Vec3>,
    pub c: Vec<Vec3>,
    /// Separación entre puntos (m).
    pub paso: f32,
    /// Fotos pequeñas con la malla de partida dibujada encima: su color en `fondo` y su profundidad.
    ve: Vec<(Vista, crate::notas::Mapa)>,
}

impl Puntos {
    pub fn de_malla(m: &Mesh, vistas: &[Vista], paso: f32, lo: Vec3, hi: Vec3) -> Self {
        let dentro = |p: Vec3| p.cmpge(lo - 0.02).all() && p.cmple(hi + 0.02).all();
        let mut recorte = Mesh { positions: m.positions.clone(), ..Default::default() };
        recorte.indices = m.indices.chunks_exact(3).filter(|t| t.iter().any(|&i| dentro(m.positions[i as usize].into()))).flatten().copied().collect();
        let (p, n) = crate::notas::puntos(&recorte, paso);
        let c = if m.colors.len() == m.positions.len() {
            let vp: Vec<Vec3> = m.positions.iter().map(|p| Vec3::from(*p)).collect();
            let g = HashGrid::new(&vp, 0.01);
            p.par_iter().map(|q| g.nearest_within(&vp, *q, 0.03).map_or(Vec3::splat(0.5), |x| Vec3::from(m.colors[x.0 as usize].map(|c| c as f32 / 255.0)))).collect()
        } else {
            vec![Vec3::splat(0.5); p.len()]
        };
        // Fotos pequeñas, con lo que se ve de la malla: profundidad y color.
        let ve = vistas.par_iter().map(|x| {
            let mut o = x.mitad();
            while o.w > 600 { o = o.mitad() }
            let d = crate::notas::dibuja(&m.positions, &m.indices, o.cam_to_world, o.k, o.w, o.h);
            for (i, f) in d.cara.iter().enumerate() {
                let c: [f32; 3] = if *f == u32::MAX || m.colors.is_empty() { [f32::NAN; 3] } else {
                    std::array::from_fn(|k| m.indices[*f as usize * 3..][..3].iter().map(|&j| m.colors[j as usize][k] as f32).sum::<f32>() / 765.0)
                };
                o.fondo[i * 3..i * 3 + 3].copy_from_slice(&c);
            }
            (o, d)
        }).collect();
        Self { p, n, c, paso, ve }
    }

    /// Varias cámaras ven a través de `p`, y con holgura: ahí hay aire.
    fn aire(&self, p: Vec3) -> bool {
        self.ve.iter().filter(|(o, d)| {
            let q = o.cam_to_world.transpose().transform_vector3(p - o.cam_to_world.w_axis.truncate());
            if q.z < 0.05 { return false }
            let (x, y) = (o.k.fx * q.x / q.z + o.k.cx, o.k.fy * q.y / q.z + o.k.cy);
            x >= 0.0 && y >= 0.0 && x < o.w as f32 && y < o.h as f32 && {
                let z = d.z[y as usize * o.w + x as usize];
                z.is_finite() && z > q.z + 0.03
            }
        }).nth(1).is_some()
    }

    /// Prolonga los cantos de cada cara por su plano, paso a paso, mientras las fotos vean ahí lo mismo unas que otras y algo
    /// distinto de lo que habría detrás. Devuelve cuántos puntos ha puesto.
    pub fn prolonga(&mut self, lo: Vec3, hi: Vec3, paso: f32, vueltas: usize) -> usize {
        let ve = |p: Vec3, n: Vec3| -> Option<Vec3> {
            let (mut c, mut tapa) = (Vec::new(), Vec::new());
            for (o, d) in &self.ve {
                let q = o.cam_to_world.inverse().transform_point3(p);
                let ojo = (o.cam_to_world.w_axis.truncate() - p).normalize();
                if q.z < 0.05 || ojo.dot(n).abs() < 0.3 { continue }
                let (x, y) = (o.k.fx * q.x / q.z + o.k.cx, o.k.fy * q.y / q.z + o.k.cy);
                if x < 1.0 || y < 1.0 || x >= o.w as f32 - 1.0 || y >= o.h as f32 - 1.0 { continue }
                let i = y as usize * o.w + x as usize;
                // Solo las que miran por la cara de delante; las de detrás pueden ver otro color.
                if ojo.dot(n) < 0.0 || d.z[i] < q.z + 0.008 { continue }
                let foto = Vec3::from_slice(&o.rgb[i * 3..]);
                c.push(foto);
                if !o.fondo[i * 3].is_nan() { tapa.push((foto - Vec3::from_slice(&o.fondo[i * 3..])).length()) }
            }
            if c.len() < 4 { return None }
            let mediana = |mut l: Vec<f32>| { l.sort_by(f32::total_cmp); l[l.len() / 2] };
            let med = Vec3::from_array([0, 1, 2].map(|k| mediana(c.iter().map(|x| x[k]).collect())));
            let lejos = mediana(c.iter().map(|x| (*x - med).length()).collect());
            let detras = if tapa.len() < 3 { 0.0 } else { mediana(tapa) };
            (detras > 0.1 && lejos < 0.5 * detras).then_some(med)
        };
        let dentro = |p: Vec3| p.cmpge(lo).all() && p.cmple(hi).all();
        let g = HashGrid::new(&self.p, 0.01);
        // Cantos de una cara: los puntos de alrededor que miran al mismo lado quedan todos hacia una parte. Valen abiertos o cerrados.
        const R: f32 = 0.04;
        let mut frente: Vec<(Vec3, Vec3)> = (0..self.p.len()).into_par_iter().filter(|i| i % 3 == 0 && dentro(self.p[*i])).filter_map(|i| {
            let (b, mut n) = (self.p[i], self.n[i]);
            let (mut c, mut e) = (Vec3::ZERO, 0.0);
            for _ in 0..4 {
                let (mut s, mut m, mut k, mut d2) = (Vec3::ZERO, Vec3::ZERO, 0.0, 0.0);
                g.for_each_within(&self.p, b, R, |j, _| {
                    let (q, x) = (self.p[j as usize], self.n[j as usize]);
                    if x.dot(n) > 0.6 && (q - b).dot(n).abs() < 0.012 { s += q; m += x; k += 1.0; d2 += (q - c).dot(n).powi(2) }
                });
                if k < 60.0 { return None }
                (c, n, e) = (s / k, m.normalize(), (d2 / k).sqrt());
            }
            let q = b - n * (b - c).dot(n);
            ((q - c).length() > 0.25 * R && e < 0.003).then_some((q, n))
        }).collect();
        // Una sola capa por cara: cada sitio se apunta con el lado al que mira.
        let clave = |p: Vec3, n: Vec3| {
            let e = n.abs().max_position();
            ((p / paso).round().as_ivec3(), (e * 2 + (n[e] < 0.0) as usize) as u8)
        };
        let mut llenas: rustc_hash::FxHashSet<(IVec3, u8)> = self.p.iter().zip(&self.n).map(|(p, n)| clave(*p, *n)).collect();
        let antes = self.p.len();
        if std::env::var("DEPURA").is_ok() { eprintln!("cantos {}", frente.len()) }
        for _ in 0..vueltas {
            let mut nuevos: Vec<(Vec3, Vec3)> = Vec::new();
            for (p, n) in &frente {
                let u = n.any_orthonormal_vector();
                let w = n.cross(u);
                for k in 0..8 {
                    let a = k as f32 * std::f32::consts::FRAC_PI_4;
                    let q = *p + (u * a.cos() + w * a.sin()) * paso * 1.1;
                    if dentro(q) && (-3..=3).all(|e| !llenas.contains(&clave(q + *n * (e as f32 * paso), *n))) {
                        llenas.insert(clave(q, *n));
                        nuevos.push((q, *n))
                    }
                }
            }
            let vale: Vec<_> = nuevos.par_iter().filter_map(|(p, n)| ve(*p, *n).map(|c| (*p, *n, c))).collect();
            if vale.is_empty() { break }
            frente = vale.iter().map(|x| (x.0, x.1)).collect();
            // Con grosor: si no hay cara de atrás cerca, se pone una a 8 mm; sin ella, todo lo de detrás contaría como interior.
            let atras: Vec<_> = vale.iter().filter(|(p, n, _)| (0..=5).all(|e| !llenas.contains(&clave(*p - *n * (e as f32 * paso), -*n)))).map(|(p, n, c)| (*p - *n * 0.008, -*n, *c)).collect();
            atras.iter().for_each(|x| { llenas.insert(clave(x.0, x.1)); });
            let vale: Vec<_> = vale.into_iter().chain(atras).collect();
            // Tan tupido como el resto.
            let k = (paso / self.paso).ceil() as i32;
            for (p, n, c) in vale {
                let u = n.any_orthonormal_vector();
                let w = n.cross(u);
                for i in 0..k { for j in 0..k {
                    let f = |i: i32| ((i as f32 + 0.5) / k as f32 - 0.5) * paso * 1.2;
                    self.p.push(p + u * f(i) + w * f(j)); self.n.push(n); self.c.push(c);
                } }
            }
        }
        self.p.len() - antes
    }
}

/// Rejilla dispersa: solo hay datos cerca de la superficie.
pub struct Volumen {
    pub voxel: f32,
    origen: Vec3,
    /// Bloques por eje.
    n: IVec3,
    /// Bloque → hueco en `datos`, o `NADA`.
    indice: Vec<u32>,
    /// De los bloques sin datos: true = dentro de un objeto.
    dentro: Vec<bool>,
    coords: Vec<IVec3>,
    /// Por hueco: el propio y los 7 vecinos hacia +x, +y, +z (bit 0, 1 y 2).
    vecinos: Vec<[u32; 8]>,
    datos: Vec<f32>,
    /// Distancia máxima que se guarda.
    tope: f32,
}

struct Punto {
    i: [usize; 8],
    w: [f32; 8],
}

impl Volumen {
    fn bloque(&self, b: IVec3) -> Option<usize> {
        (b.cmpge(IVec3::ZERO).all() && b.cmplt(self.n).all()).then(|| (b.x + self.n.x * (b.y + self.n.y * b.z)) as usize)
    }

    fn vacio(voxel: f32, lo: Vec3, hi: Vec3) -> Self {
        let lado = voxel * B as f32;
        let n = ((hi - lo) / lado).ceil().as_ivec3().max(IVec3::ONE);
        let t = (n.x * n.y * n.z) as usize;
        Self { voxel, origen: lo, n, indice: vec![NADA; t], dentro: vec![false; t], coords: Vec::new(), vecinos: Vec::new(), datos: Vec::new(), tope: 4.0 * voxel }
    }

    /// Crea los bloques marcados y rellena cada vértice con `f(posición)`.
    fn crea(&mut self, marcados: Vec<IVec3>, f: impl Fn(Vec3) -> [f32; C] + Sync) {
        self.indice.fill(NADA);
        for (i, b) in marcados.iter().enumerate() {
            let k = self.bloque(*b).unwrap();
            self.indice[k] = i as u32;
        }
        self.coords = marcados;
        self.vecinos = self.coords.iter().map(|b| {
            std::array::from_fn(|k| self.bloque(*b + IVec3::new(k as i32 & 1, k as i32 >> 1 & 1, k as i32 >> 2)).map_or(NADA, |i| self.indice[i]))
        }).collect();
        let (o, h) = (self.origen, self.voxel);
        self.datos = vec![0.0; self.coords.len() * B3 * C];
        let coords = &self.coords;
        self.datos.par_chunks_mut(B3 * C).enumerate().for_each(|(s, d)| {
            let base = coords[s] * B as i32;
            for i in 0..B3 {
                let v = base + IVec3::new((i % B) as i32, (i / B % B) as i32, (i / B / B) as i32);
                d[i * C..(i + 1) * C].copy_from_slice(&f(o + v.as_vec3() * h));
            }
        });
    }

    /// Los 8 vértices que rodean `p` y sus pesos. `Err(true)` = dentro de un objeto, sin datos.
    #[inline]
    fn celda(&self, p: Vec3) -> Result<Punto, bool> {
        let q = (p - self.origen) / self.voxel;
        let v = q.floor().as_ivec3();
        let b = v >> 3;
        let Some(k) = self.bloque(b) else { return Err(false) };
        let s = self.indice[k];
        if s == NADA {
            return Err(self.dentro[k]);
        }
        let l = v & 7;
        let f = q - q.floor();
        let mut o = Punto { i: [usize::MAX; 8], w: [0.0; 8] };
        for c in 0..8usize {
            let (dx, dy, dz) = (c & 1, c >> 1 & 1, c >> 2);
            let (x, y, z) = (l.x as usize + dx, l.y as usize + dy, l.z as usize + dz);
            let s = self.vecinos[s as usize][(x >> 3) | (y >> 3) << 1 | (z >> 3) << 2];
            if s != NADA {
                o.i[c] = (s as usize * B3 + (x & 7) + B * ((y & 7) + B * (z & 7))) * C;
            }
            o.w[c] = (if dx == 1 { f.x } else { 1.0 - f.x }) * (if dy == 1 { f.y } else { 1.0 - f.y }) * (if dz == 1 { f.z } else { 1.0 - f.z });
        }
        Ok(o)
    }

    #[inline]
    fn valor(&self, p: &Punto) -> [f32; C] {
        let mut o = [0.0; C];
        for c in 0..8 {
            if p.i[c] == usize::MAX {
                o[0] += p.w[c] * self.tope;
                (1..4).for_each(|k| o[k] += p.w[c] * 0.5);
            } else {
                let d = &self.datos[p.i[c]..p.i[c] + C];
                (0..C).for_each(|k| o[k] += p.w[c] * d[k]);
            }
        }
        o
    }

    /// De puntos con normal y color: distancia al más cercano, con el signo de su normal.
    pub fn de_puntos(s: &Puntos, voxel: f32, lo: Vec3, hi: Vec3) -> Self {
        let mut o = Self::vacio(voxel, lo, hi);
        let (p, n, color, paso) = (&s.p, &s.n, &s.c, s.paso);
        let tope = o.tope;
        let g = HashGrid::new(p, (2.0 * voxel).max(paso * 2.0));
        let cerca = |x: Vec3| -> [f32; C] {
            // Normal media de lo cercano: el signo de un solo punto falla en los cantos.
            let mut r = paso * 1.5;
            while r < tope * 8.0 {
                if let Some((i, d2)) = g.nearest_within(p, x, r) {
                    let i = i as usize;
                    let (mut s, mut peso) = (0.0, 0.0);
                    g.for_each_within(p, x, d2.sqrt() + paso * 1.5, |j, e2| {
                        let w = (-(e2 - d2) / (paso * paso)).exp();
                        s += w * n[j as usize].dot(x - p[j as usize]);
                        peso += w;
                    });
                    let d = d2.sqrt();
                    let plano = (s / peso).abs().min(d);
                    // Más allá del borde de una malla abierta no hay superficie que prolongar: aire.
                    if d > 2.0 * paso && plano < 0.35 * d {
                        return [d.min(tope), 0.5, 0.5, 0.5, 0.0, 0.0, 0.0];
                    }
                    let c = color[i];
                    return [if s >= 0.0 { plano.max(d - paso) } else { -plano.max(d - paso) }.clamp(-tope, tope), c.x, c.y, c.z, 0.0, 0.0, 0.0];
                }
                r *= 2.0;
            }
            [tope, 0.5, 0.5, 0.5, 0.0, 0.0, 0.0]
        };
        let lee = |x: Vec3| -> [f32; C] {
            let mut v = cerca(x);
            if v[0] < -1.5 * voxel && s.aire(x) { v[0] = tope }
            v
        };
        let lado = voxel * B as f32;
        let mut marca = vec![false; o.indice.len()];
        let alcance = tope;
        for q in p {
            let (a, b) = (((*q - alcance - lo) / lado).floor().as_ivec3(), ((*q + alcance - lo) / lado).floor().as_ivec3());
            for z in a.z..=b.z { for y in a.y..=b.y { for x in a.x..=b.x {
                if let Some(k) = o.bloque(IVec3::new(x, y, z)) { marca[k] = true }
            } } }
        }
        let l = (0..marca.len()).filter(|&k| marca[k]).map(|k| o.coord(k)).collect();
        o.crea(l, lee);
        o.interior();
        let fuera: Vec<usize> = (0..o.dentro.len()).into_par_iter().filter(|&k| o.dentro[k] && s.aire(o.origen + (o.coord(k).as_vec3() + 0.5) * lado)).collect();
        fuera.into_iter().for_each(|k| o.dentro[k] = false);
        o
    }

    fn coord(&self, k: usize) -> IVec3 {
        let k = k as i32;
        IVec3::new(k % self.n.x, k / self.n.x % self.n.y, k / self.n.x / self.n.y)
    }

    /// Lee en cualquier sitio; fuera de los datos, el aire o el interior.
    fn lee(&self, p: Vec3) -> [f32; C] {
        match self.celda(p) {
            Ok(c) => self.valor(&c),
            Err(d) => [if d { -self.tope } else { self.tope }, 0.5, 0.5, 0.5, 0.0, 0.0, 0.0],
        }
    }

    /// Bloques nuevos alrededor de la superficie actual, a otra resolución si se pide.
    fn rehace(&self, voxel: f32, holgura: f32) -> Volumen {
        let hi = self.origen + self.n.as_vec3() * self.voxel * B as f32;
        let mut o = Self::vacio(voxel, self.origen, hi);
        let lado = voxel * B as f32;
        let sup: Vec<Vec3> = self.cruces();
        let mut marca = vec![false; o.indice.len()];
        let alcance = o.tope.max(holgura);
        for q in &sup {
            let (a, b) = (((*q - alcance - o.origen) / lado).floor().as_ivec3(), ((*q + alcance - o.origen) / lado).floor().as_ivec3());
            for z in a.z..=b.z { for y in a.y..=b.y { for x in a.x..=b.x {
                if let Some(k) = o.bloque(IVec3::new(x, y, z)) { marca[k] = true }
            } } }
        }
        let l = (0..marca.len()).filter(|&k| marca[k]).map(|k| o.coord(k)).collect();
        let tope = o.tope;
        o.crea(l, |p| { let mut v = self.lee(p); v[0] = v[0].clamp(-tope, tope); v });
        o.interior();
        o
    }

    /// Decide qué bloques sin datos son interior: lo que diga la cara de los bloques con datos que tocan, y de ahí a los demás.
    fn interior(&mut self) {
        let mut voto = vec![0f32; self.indice.len()];
        for (s, b) in self.coords.iter().enumerate() {
            for eje in 0..3 {
                for lado in [-1, 1] {
                    let Some(k) = self.bloque(*b + IVec3::AXES[eje] * lado) else { continue };
                    if self.indice[k] != NADA { continue }
                    for u in 0..B { for w in 0..B {
                        let mut c = [0; 3];
                        c[eje] = if lado < 0 { 0 } else { B - 1 };
                        c[(eje + 1) % 3] = u;
                        c[(eje + 2) % 3] = w;
                        voto[k] += self.datos[(s * B3 + c[0] + B * (c[1] + B * c[2])) * C];
                    } }
                }
            }
        }
        let mut cola: std::collections::VecDeque<usize> = (0..voto.len()).filter(|&k| voto[k] != 0.0).collect();
        while let Some(k) = cola.pop_front() {
            for eje in 0..3 {
                for lado in [-1, 1] {
                    if let Some(j) = self.bloque(self.coord(k) + IVec3::AXES[eje] * lado) {
                        if self.indice[j] == NADA && voto[j] == 0.0 { voto[j] = voto[k].signum(); cola.push_back(j) }
                    }
                }
            }
        }
        self.dentro = voto.iter().map(|v| *v < 0.0).collect();
    }

    /// Distancias de otro volumen en los vértices de este.
    fn muestrea(&self, de: &Volumen) -> Vec<f32> {
        let mut o = vec![0.0; self.coords.len() * B3];
        o.par_chunks_mut(B3).enumerate().for_each(|(s, d)| {
            let base = self.coords[s] * B as i32;
            for (i, d) in d.iter_mut().enumerate() {
                let v = base + IVec3::new((i % B) as i32, (i / B % B) as i32, (i / B / B) as i32);
                *d = de.lee(self.origen + (v.as_vec3() + 1e-3) * self.voxel)[0].clamp(-self.tope, self.tope);
            }
        });
        o
    }

    /// Centros de las celdas por las que pasa la superficie.
    fn cruces(&self) -> Vec<Vec3> {
        (0..self.coords.len()).into_par_iter().flat_map_iter(|s| {
            let base = (self.coords[s] * B as i32).as_vec3();
            (0..B3).filter_map(move |i| {
                let p = self.origen + (base + Vec3::new((i % B) as f32, (i / B % B) as f32, (i / B / B) as f32) + 0.5) * self.voxel;
                let c = self.celda(p).ok()?;
                let (mut a, mut b) = (false, false);
                for j in c.i { let v = if j == usize::MAX { self.tope } else { self.datos[j] }; a |= v < 0.0; b |= v >= 0.0; }
                (a && b).then_some(p)
            })
        }).collect()
    }

    /// Superficie en distancia cero (Surface Nets), con el color del volumen.
    pub fn malla(&self) -> Mesh {
        let mut m = Mesh::default();
        let mut ids: rustc_hash::FxHashMap<IVec3, u32> = Default::default();
        let v = |g: IVec3| -> f32 {
            let b = g >> 3;
            let Some(k) = self.bloque(b) else { return self.tope };
            if self.indice[k] == NADA { return if self.dentro[k] { -self.tope } else { self.tope } }
            let l = g & 7;
            self.datos[(self.indice[k] as usize * B3 + (l.x + 8 * (l.y + 8 * l.z)) as usize) * C]
        };
        for s in 0..self.coords.len() {
            for i in 0..B3 {
                let g = self.coords[s] * B as i32 + IVec3::new((i % B) as i32, (i / B % B) as i32, (i / B / B) as i32);
                let e: [f32; 8] = std::array::from_fn(|c| v(g + IVec3::new(c as i32 & 1, c as i32 >> 1 & 1, c as i32 >> 2)));
                if e.iter().all(|x| *x < 0.0) || e.iter().all(|x| *x >= 0.0) { continue }
                let (mut p, mut n) = (Vec3::ZERO, 0.0);
                for a in 0..8usize {
                    for eje in 0..3 {
                        let b = a | 1 << eje;
                        if a != b && (e[a] < 0.0) != (e[b] < 0.0) {
                            let t = e[a] / (e[a] - e[b]);
                            let f = |c: usize| Vec3::new((c & 1) as f32, (c >> 1 & 1) as f32, (c >> 2) as f32);
                            p += f(a) + (f(b) - f(a)) * t;
                            n += 1.0;
                        }
                    }
                }
                let q = self.origen + (g.as_vec3() + p / n) * self.voxel;
                let c = self.lee(q);
                ids.insert(g, m.positions.len() as u32);
                m.positions.push(q.to_array());
                m.colors.push([1, 2, 3].map(|k| (c[k].clamp(0.0, 1.0) * 255.0) as u8));
            }
        }
        let celdas: Vec<IVec3> = ids.keys().copied().collect();
        for g in celdas {
            let a = v(g);
            for eje in 0..3 {
                let d = IVec3::AXES[eje];
                let (u, w) = (IVec3::AXES[(eje + 1) % 3], IVec3::AXES[(eje + 2) % 3]);
                if (a < 0.0) == (v(g + d) < 0.0) { continue }
                if let (Some(&p0), Some(&p1), Some(&p2), Some(&p3)) = (ids.get(&g), ids.get(&(g - u)), ids.get(&(g - u - w)), ids.get(&(g - w))) {
                    if a < 0.0 { m.indices.extend([p0, p1, p2, p0, p2, p3]) } else { m.indices.extend([p0, p2, p1, p0, p3, p2]) }
                }
            }
        }
        // Motas que ninguna foto llegó a borrar.
        m.recompute_normals();
        crate::edit::remove_loose_parts(&m, 0.0, 400).0
    }

    /// Dibuja un rayo. `muestras` se reutiliza. Devuelve (color, transparencia que queda).
    #[inline]
    fn rayo(&self, o: Vec3, d: Vec3, beta: f32, muestras: &mut Vec<Muestra>, t_max: f32) -> f32 {
        muestras.clear();
        let hi = self.origen + self.n.as_vec3() * self.voxel * B as f32;
        let inv = d.recip();
        let (a, b) = ((self.origen - o) * inv, (hi - o) * inv);
        let (mut t, fin) = (a.min(b).max_element().max(0.05), a.max(b).min_element().min(t_max));
        let (paso, lado) = (self.voxel * 0.8, self.voxel * B as f32);
        t += paso * 0.5;
        let mut previo: Option<(f32, [f32; C], Punto)> = None;
        let mut transp = 1.0f32;
        while t < fin && transp > 0.003 {
            let p = o + d * t;
            match self.celda(p) {
                Err(dentro) => {
                    previo = None;
                    if dentro && !muestras.is_empty() {
                        // Ha cruzado superficie y sigue transparente dentro de un objeto: no se sabe qué hay.
                        return -1.0;
                    }
                    // Saltar al final del bloque.
                    let q = ((p - self.origen) / lado).floor() * lado + self.origen;
                    let s = (Vec3::select(d.cmpgt(Vec3::ZERO), q + lado, q) - p) * inv;
                    t += s.min_element().max(0.0) + paso * 0.25;
                }
                Ok(c) => {
                    let v = self.valor(&c);
                    let f = 1.0 / (1.0 + (-v[0] / beta).exp());
                    // Aparecer dentro de algo sin haber cruzado su superficie es cruzarla: así las fotos pueden borrarlo.
                    if previo.is_none() && muestras.is_empty() && f < 0.5 { previo = Some((1.0, v, Punto { i: [usize::MAX; 8], w: c.w })) }
                    if let Some((f0, v0, c0)) = previo.take() {
                        let alfa = ((f0 - f) / (f0 + 1e-5)).clamp(0.0, 1.0);
                        if alfa > 1e-4 {
                            let col = Vec3::new(v0[1] + v[1], v0[2] + v[2], v0[3] + v[3]) * 0.5 + 0.5 * (Vec3::new(v0[4] + v[4], v0[5] + v[5], v0[6] + v[6]).dot(d));
                            muestras.push(Muestra { a: c0, b: Punto { i: c.i, w: c.w }, fa: f0, fb: f, alfa, transp, col });
                            transp *= 1.0 - alfa;
                        }
                    }
                    previo = Some((f, v, c));
                    t += paso;
                }
            }
        }
        transp
    }

    /// Imagen desde una cámara (RGB 0–1) y transparencia.
    pub fn dibuja(&self, v: &Vista, beta: f32) -> Vec<f32> {
        let ojo = v.cam_to_world.w_axis.truncate();
        (0..v.w * v.h).into_par_iter().map_init(Vec::new, |m, i| {
            let d = v.cam_to_world.transform_vector3(v.k.unproject((i % v.w) as f32 + 0.5, (i / v.w) as f32 + 0.5, 1.0)).normalize();
            let t = self.rayo(ojo, d, beta, m, f32::MAX).max(0.0);
            let c = m.iter().map(|s| s.col * s.alfa * s.transp).sum::<Vec3>();
            let f = Vec3::new(v.fondo[i * 3], v.fondo[i * 3 + 1], v.fondo[i * 3 + 2]);
            (c + if f.x.is_nan() { Vec3::splat(0.5) } else { f } * t).to_array()
        }).collect::<Vec<_>>().concat()
    }
}

struct Muestra {
    a: Punto,
    b: Punto,
    fa: f32,
    fb: f32,
    alfa: f32,
    transp: f32,
    col: Vec3,
}

/// Suma atómica de un f32: varios rayos tocan el mismo vértice a la vez.
#[inline]
fn suma(a: &AtomicU32, x: f32) {
    let mut v = a.load(Relaxed);
    while let Err(n) = a.compare_exchange_weak(v, (f32::from_bits(v) + x).to_bits(), Relaxed, Relaxed) { v = n }
}

fn ceros(n: usize) -> Vec<AtomicU32> {
    (0..n).into_par_iter().map(|_| AtomicU32::new(0)).collect()
}

/// Lo aprendido de cada valor: media y energía de su derivada (Adam).
struct Adam {
    m: Vec<f32>,
    v: Vec<f32>,
}

/// Optimiza el volumen contra las fotos. `sigue(avance, error medio)`.
pub fn optimiza(inicio: &Puntos, vistas: &[Vista], lo: Vec3, hi: Vec3, par: &Parametros, sigue: &mut dyn FnMut(f32, f32) -> bool) -> Option<Volumen> {
    let mut vol: Option<Volumen> = None;
    let total: usize = par.niveles.iter().map(|n| n.pasos).sum();
    let mut hechos = 0;
    let mut ganancia = vec![Vec3::ONE; vistas.len()];
    let mut azar = 0x9E37_79B9u32;
    for nivel in &par.niveles {
        let mut v = match &vol {
            None => Volumen::de_puntos(inicio, nivel.voxel, lo, hi),
            Some(v) => v.rehace(nivel.voxel, 0.0),
        };
        // La partida en los mismos vértices, para no alejarse de ella.
        let con_partida = par.apego > 0.0 || par.sobre_partida || par.limite.is_finite();
        let partida = con_partida.then(|| Volumen::de_puntos(inicio, nivel.voxel, lo, hi));
        let mut d0 = partida.as_ref().map(|p| v.muestrea(p));
        // Fotos a la resolución del vóxel: más fina no aporta y más gruesa pierde.
        let distancia = vistas.iter().map(|x| x.cam_to_world.w_axis.truncate().distance((lo + hi) * 0.5)).sum::<f32>() / vistas.len() as f32;
        let reducidas: Vec<Vista> = vistas.par_iter().map(|x| {
            let mut o = Vista { w: x.w, h: x.h, k: x.k, cam_to_world: x.cam_to_world, rgb: x.rgb.clone(), fondo: x.fondo.clone() };
            while distancia / o.k.fx < nivel.pixel * 0.7 { o = o.mitad() }
            o
        }).collect();
        let pixeles: usize = reducidas.iter().map(|v| v.w * v.h).sum();
        let salto = (pixeles as f32 / par.rayos as f32).sqrt().ceil().max(1.0) as usize;
        let mut ad = Adam { m: vec![0.0; v.datos.len()], v: vec![0.0; v.datos.len()] };
        let mut der = ceros(v.datos.len());
        let mut local = 0i32;
        for paso in 0..nivel.pasos {
            if paso > 0 && paso % 40 == 0 && paso + 20 < nivel.pasos {
                v = v.rehace(nivel.voxel, 0.0);
                ad = Adam { m: vec![0.0; v.datos.len()], v: vec![0.0; v.datos.len()] };
                der = ceros(v.datos.len());
                d0 = partida.as_ref().map(|p| v.muestrea(p));
                local = 0;
            }
            local += 1;
            let x = paso as f32 / nivel.pasos as f32;
            let x_ = x;
            let beta = nivel.beta.0 * (nivel.beta.1 / nivel.beta.0).powf(x);
            let lr = nivel.lr.0 * (nivel.lr.1 / nivel.lr.0).powf(x) * nivel.voxel;
            azar ^= azar << 13; azar ^= azar >> 17; azar ^= azar << 5;
            let (dx, dy) = (azar as usize % salto, (azar >> 12) as usize % salto);
            // Filas de rayos repartidas entre hilos, cada uno con su suma de derivadas.
            let filas: Vec<(usize, usize)> = reducidas.iter().enumerate().flat_map(|(i, r)| (dy..r.h).step_by(salto).map(move |y| (i, y))).collect();
            let hilos = rayon::current_num_threads();
            struct Suma { e: f64, n: f64, gan: Vec<(Vec3, Vec3)> }
            let (v_, der_) = (&v, &der);
            let sumas: Vec<Suma> = (0..hilos * 4).into_par_iter().map(|h| {
                let mut s = Suma { e: 0.0, n: 0.0, gan: vec![(Vec3::ZERO, Vec3::ZERO); reducidas.len()] };
                let mut m = Vec::with_capacity(64);
                for &(i, y) in filas.iter().skip(h).step_by(hilos * 4) {
                    let r = &reducidas[i];
                    let ojo = r.cam_to_world.w_axis.truncate();
                    for x in (dx..r.w).step_by(salto) {
                        let j = (y * r.w + x) * 3;
                        let fondo = Vec3::new(r.fondo[j], r.fondo[j + 1], r.fondo[j + 2]);
                        let d = r.cam_to_world.transform_vector3(r.k.unproject(x as f32 + 0.5, y as f32 + 0.5, 1.0)).normalize();
                        let t = v_.rayo(ojo, d, beta, &mut m, f32::MAX);
                        if m.is_empty() || t < 0.0 || (fondo.x.is_nan() && t > 0.05) { continue }
                        let fondo = if fondo.x.is_nan() { Vec3::splat(0.5) } else { fondo };
                        let foto = Vec3::new(r.rgb[j], r.rgb[j + 1], r.rgb[j + 2]);
                        let c = m.iter().map(|s| s.col * s.alfa * s.transp).sum::<Vec3>() + fondo * t;
                        let g = ganancia[i];
                        let dif = c * g - foto;
                        s.gan[i].0 += c * foto;
                        s.gan[i].1 += c * c;
                        // Error absoluto suavizado cerca de cero.
                        let e = (dif.length_squared() + 1e-4).sqrt();
                        s.e += e as f64;
                        s.n += 1.0;
                        let dc = dif / e * g;
                        let mut detras = fondo;
                        for q in m.iter().rev() {
                            let da = q.transp * dc.dot(q.col - detras);
                            detras = q.col * q.alfa + detras * (1.0 - q.alfa);
                            let color = dc * (q.transp * q.alfa * 0.5);
                            let gris = color.element_sum() * d;
                            // alfa = (fa − fb) / fa, con f = sigmoide(distancia / β).
                            let fa = q.fa + 1e-5;
                            let sa = da * (q.fb / (fa * fa)) * q.fa * (1.0 - q.fa) / beta;
                            let sb = -da / fa * q.fb * (1.0 - q.fb) / beta;
                            for (p, ds) in [(&q.a, sa), (&q.b, sb)] {
                                for c in 0..8 {
                                    if p.i[c] == usize::MAX { continue }
                                    let o = &der_[p.i[c]..p.i[c] + C];
                                    let w = p.w[c];
                                    suma(&o[0], w * ds);
                                    (0..3).for_each(|k| { suma(&o[1 + k], w * color[k]); suma(&o[4 + k], w * gris[k]) });
                                }
                            }
                        }
                    }
                }
                s
            }).collect();
            let (e, n) = sumas.iter().fold((0.0, 0.0), |a, s| (a.0 + s.e, a.1 + s.n));
            for i in 0..ganancia.len() {
                let (a, b) = sumas.iter().fold((Vec3::ZERO, Vec3::ZERO), |x, s| (x.0 + s.gan[i].0, x.1 + s.gan[i].1));
                if b.min_element() > 1.0 { ganancia[i] = ganancia[i].lerp((a / b).clamp(Vec3::splat(0.6), Vec3::splat(1.7)), 0.1) }
            }
            let media = ganancia.iter().sum::<Vec3>() / ganancia.len() as f32;
            ganancia.iter_mut().for_each(|g| *g /= media);

            // Derivada típica de la distancia, entre los vértices que ven los rayos.
            let (e2, tocados) = (0..v.datos.len() / C / 64).into_par_iter().map(|b| {
                (0..64).fold((0f64, 0f64), |a, j| {
                    let g = f32::from_bits(der[(b * 64 + j) * C].load(Relaxed));
                    if g != 0.0 { (a.0 + (g * g) as f64, a.1 + 1.0) } else { a }
                })
            }).reduce(|| (0.0, 0.0), |a, b| (a.0 + b.0, a.1 + b.1));
            let piso = par.piso * (e2 / tocados.max(1.0)).sqrt() as f32;

            // Suavidad y longitud del gradiente, sobre una copia de las distancias.
            let mut antes = Vec::with_capacity(v.datos.len());
            v.datos.par_iter().copied().collect_into_vec(&mut antes);
            let (corr1, corr2) = (1.0 - 0.9f32.powi(local), 1.0 - 0.99f32.powi(local));
            let (vec, tope, voxel) = (&v.vecinos, v.tope, v.voxel);
            let menos: Vec<[u32; 3]> = v.coords.iter().map(|b| [0, 1, 2].map(|e| v.bloque(*b - IVec3::AXES[e]).map_or(NADA, |k| v.indice[k]))).collect();
            v.datos.par_chunks_mut(B3 * C).zip(ad.m.par_chunks_mut(B3 * C)).zip(ad.v.par_chunks_mut(B3 * C)).enumerate().for_each(|(s, ((d, am), av))| {
                let lee = |x: i32, y: i32, z: i32| -> Option<usize> {
                    let (mut b, mut p) = (s as u32, [x, y, z]);
                    for e in 0..3 {
                        if p[e] < 0 { b = menos[b as usize][e]; p[e] += 8 } else if p[e] > 7 { b = vec[b as usize][1 << e]; p[e] -= 8 }
                        if b == NADA { return None }
                    }
                    Some((b as usize * B3 + (p[0] + 8 * (p[1] + 8 * p[2])) as usize) * C)
                };
                for i in 0..B3 {
                    let (x, y, z) = ((i % B) as i32, (i / B % B) as i32, (i / B / B) as i32);
                    let o = s * B3 * C + i * C;
                    let mut g = [0f32; C];
                    (0..C).for_each(|k| g[k] = f32::from_bits(der[o + k].swap(0, Relaxed)));
                    let a = antes[o];
                    let l = [lee(x - 1, y, z), lee(x + 1, y, z), lee(x, y - 1, z), lee(x, y + 1, z), lee(x, y, z - 1), lee(x, y, z + 1)];
                    let tocado = g[0] != 0.0;
                    if tocado {
                        for k in 0..C {
                            let (m, w) = (&mut am[i * C + k], &mut av[i * C + k]);
                            *m = 0.9 * *m + 0.1 * g[k];
                            *w = 0.99 * *w + 0.01 * g[k] * g[k];
                            let p = (*m / corr1) / ((*w / corr2).sqrt() + if k == 0 { piso + 1e-9 } else { 1e-6 });
                            let r = match k { 0 => lr, 1..=3 => 0.02 - 0.016 * x_, _ => 0.004 - 0.003 * x_ };
                            d[i * C + k] -= r * p;
                        }
                    }
                    if !tocado {
                        // Lo que aún no ve nadie toma el color de al lado, para cuando la superficie llegue ahí.
                        let n = l.iter().flatten().count().max(1) as f32;
                        for k in 1..C { d[i * C + k] = 0.5 * antes[o + k] + 0.5 * l.iter().flatten().map(|j| antes[j + k]).sum::<f32>() / n }
                    }
                    if let [Some(x0), Some(x1), Some(y0), Some(y1), Some(z0), Some(z1)] = l {
                        let [x0, x1, y0, y1, z0, z1] = [x0, x1, y0, y1, z0, z1].map(|j| antes[j]);
                        let mut lap = (x0 + x1 + y0 + y1 + z0 + z1) / 6.0 - a;
                        if let (true, Some(d0)) = (par.sobre_partida, &d0) {
                            lap -= l.iter().flatten().map(|j| d0[j / C]).sum::<f32>() / 6.0 - d0[o / C];
                        }
                        d[i * C] += nivel.suave * lap;
                        // Hacia |gradiente| = 1: aleja o acerca al cero según sobre o falte pendiente.
                        let gr = Vec3::new(x1 - x0, y1 - y0, z1 - z0).length() / (2.0 * voxel);
                        d[i * C] += par.eikonal * a * (1.0 - gr).clamp(-1.0, 1.0);
                    }
                    if let Some(d0) = &d0 {
                        let q = d0[o / C];
                        d[i * C] = (d[i * C] + par.apego * (q - d[i * C])).clamp(q - par.limite, q + par.limite);
                    }
                    d[i * C] = d[i * C].clamp(-tope, tope);
                }
            });
            hechos += 1;
            if !sigue(hechos as f32 / total as f32, (e / n.max(1.0)) as f32) { return None }
        }
        vol = Some(v.rehace(nivel.voxel, 0.0));
    }
    vol
}

#[cfg(test)]
mod tests {
    use super::*;

    fn esfera(c: Vec3, r: f32, color: impl Fn(Vec3) -> Vec3) -> Puntos {
        let n = 12000;
        let d: Vec<Vec3> = (0..n).map(|i| {
            let (y, a) = (1.0 - 2.0 * (i as f32 + 0.5) / n as f32, i as f32 * 2.399_963);
            let q = (1.0 - y * y).sqrt();
            Vec3::new(q * a.cos(), y, q * a.sin())
        }).collect();
        Puntos { p: d.iter().map(|x| c + *x * r).collect(), n: d.clone(), c: d.iter().map(|x| color(*x)).collect(), paso: r * 0.035, ve: vec![] }
    }

    /// Fotos de una esfera a manchas; se parte de otra más pequeña y movida, y las fotos la llevan a su sitio.
    #[test]
    fn las_fotos_corrigen_la_forma() {
        let (lo, hi) = (Vec3::splat(-0.1), Vec3::splat(0.1));
        let manchas = |d: Vec3| Vec3::new(0.5 + 0.4 * (9.0 * d.x).sin(), 0.5 + 0.4 * (8.0 * d.y + 1.0).sin(), 0.5 + 0.4 * (7.0 * d.z).cos());
        let k = Intrinsics { fx: 150.0, fy: 150.0, cx: 48.0, cy: 48.0 };
        let vistas: Vec<Vista> = (0..14).map(|i| {
            let (a, e) = (i as f32 * 0.9, [-0.5f32, 0.1, 0.7][i % 3]);
            let ojo = Vec3::new(a.cos() * e.cos(), e.sin(), a.sin() * e.cos()) * 0.4;
            let z = -ojo.normalize();
            let x = z.cross(Vec3::Y).normalize();
            let pose = Mat4::from_cols(x.extend(0.0), z.cross(x).extend(0.0), z.extend(0.0), ojo.extend(1.0));
            let mut rgb = vec![0.2; 96 * 96 * 3];
            for j in 0..96 * 96 {
                let d = pose.transform_vector3(k.unproject((j % 96) as f32 + 0.5, (j / 96) as f32 + 0.5, 1.0)).normalize();
                let b = ojo.dot(d);
                let q = b * b - ojo.length_squared() + 0.06 * 0.06;
                if q > 0.0 { rgb[j * 3..j * 3 + 3].copy_from_slice(&manchas((ojo + d * (-b - q.sqrt())) / 0.06).to_array()) }
            }
            Vista { w: 96, h: 96, k, cam_to_world: pose, rgb, fondo: vec![0.2; 96 * 96 * 3] }
        }).collect();
        let error = |m: &Mesh| m.positions.iter().map(|p| (Vec3::from(*p).length() - 0.06).abs()).sum::<f32>() / m.positions.len() as f32;
        let ini = esfera(Vec3::new(0.006, 0.0, -0.003), 0.055, |_| Vec3::splat(0.5));
        let antes = error(&Volumen::de_puntos(&ini, 0.005, lo, hi).malla());
        let par = Parametros {
            niveles: vec![Nivel { voxel: 0.005, pixel: 0.0025, pasos: 80, beta: (0.004, 0.0015), lr: (0.1, 0.03), suave: 0.05 }],
            rayos: 40_000,
            ..Default::default()
        };
        let v = optimiza(&ini, &vistas, lo, hi, &par, &mut |_, _| true).unwrap();
        let despues = error(&v.malla());
        assert!(antes > 0.004 && despues < 0.001, "{antes} → {despues}");
        assert!(optimiza(&ini, &vistas, lo, hi, &par, &mut |_, _| false).is_none(), "se puede cancelar");
    }
}
