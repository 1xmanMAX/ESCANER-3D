//! Une lo que una red multivista (Depth Anything 3, ml/da3) da por ventanas de pocas fotos: en un iPhone no caben todas a la vez.
//!
//! Dentro de una ventana la escala es coherente al 0,1 %, pero de una a otra baila un 0,5 %, que a un metro son 5 mm. Aquí se resuelven
//! todas juntas: lo que ve una foto tiene que caer donde lo ven las demás, y la mediana del LiDAR, si hay, ancla los metros. Después,
//! cada foto se queda con el consenso de las ventanas en las que sale. Lo que falta (error suave de cada foto) es cosa de `ajuste_conjunto`.

use crate::acabado::{Nivel, Vista};
use crate::ajuste_conjunto as ajuste;
use crate::camera::{ColorImage, Intrinsics};
use crate::colmap::Photo;
use crate::mesh::Mesh;
use crate::tsdf::{DepthFrame, FusionOptions, TsdfParams, TsdfVolume};
use glam::{DMat3, DQuat, DVec3, Mat4, Vec2, Vec3};
use rayon::prelude::*;
use std::ffi::{CStr, CString, c_char, c_void};

/// Puntos por foto y ventana con los que se comparan las escalas.
const PUNTOS: usize = 300;
/// Peso del LiDAR frente al acuerdo entre fotos.
const PESO_LIDAR: f64 = 0.3;
/// Distancia (m) desde la que se corrigen las ondas largas de la red con la guía. En habitaciones reales baja el error de 19,7 a 12,6 mm; en un
/// objeto real de cerca lo sube de 1,26 a 1,54 (medidas de la sesión de entrenamiento con el LiDAR de cada foto).
const ONDAS_DESDE: f32 = 1.2;
/// Más lejos que esto (m) ni se compara ni se entrega.
const LEJOS: f32 = 4.0;

/// Una foto en una ventana. La profundidad, en metros con la escala de su ventana. En 16 bits (0,12 mm): se guardan todas mientras la red
/// ocupa la memoria.
struct Salida {
    foto: usize,
    prof: Vec<u16>,
    conf: Vec<u16>,
}

const PASO_PROF: f32 = 8.0 / 65535.0;
const PASO_CONF: f32 = 1.0 / 4096.0;

impl Salida {
    fn nueva(foto: usize, prof: &[f32], conf: &[f32], s: f32) -> Self {
        let prof = prof.iter().map(|d| (d * s / PASO_PROF).round() as u16).collect();
        Self { foto, prof, conf: conf.iter().map(|c| (c.max(1.0).ln() / PASO_CONF).round() as u16).collect() }
    }

    /// 0 = nada. Lo de más de 8 m se queda en 8: no se usa.
    fn prof(&self, i: usize) -> f32 {
        self.prof[i] as f32 * PASO_PROF
    }

    fn conf(&self, i: usize) -> f32 {
        (self.conf[i] as f32 * PASO_CONF).exp()
    }
}

pub struct Multivista {
    k: Vec<Intrinsics>,
    w: usize,
    h: usize,
    poses: Vec<Mat4>,
    /// Cuartos de vuelta, en sentido horario, para que cada foto quede derecha.
    pub giros: Vec<u8>,
    pub ventanas: Vec<Vec<usize>>,
    vistas: Vec<Vec<Salida>>,
    /// Profundidad del LiDAR de cada foto, solo lo fiable, llevada al tamaño de la red. Vacía = sin LiDAR.
    lidar: Vec<Vec<f32>>,
    /// Logaritmo de lo que hay que multiplicar cada ventana.
    escala: Vec<f64>,
    corte: f32,
}

fn cuantil(mut v: Vec<f32>, q: f32) -> f32 {
    if v.is_empty() {
        return 0.0;
    }
    let i = ((v.len() - 1) as f32 * q) as usize;
    *v.select_nth_unstable_by(i, f32::total_cmp).1
}

/// Cuartos de vuelta en sentido horario que hay que darle a cada foto para que lo de arriba (+y en el mundo) quede arriba. Tumbada, la red se
/// equivoca más del doble. Con la cámara mirando al suelo no hay arriba: ahí manda lo que piden las demás.
pub fn giros(poses: &[Mat4]) -> Vec<u8> {
    // Cuánto «arriba» apunta al borde de arriba tras g vueltas: una vuelta lleva (x, y) a (−y, x).
    let nota: Vec<[f32; 4]> = poses.iter().map(|p| {
        let u = p.transpose().transform_vector3(Vec3::Y);
        [-u.y, -u.x, u.y, u.x]
    }).collect();
    let suma = |g: usize| nota.iter().map(|n| n[g]).sum::<f32>();
    let manda = (0..4).max_by(|&a, &b| suma(a).total_cmp(&suma(b)).then(b.cmp(&a))).unwrap_or(0);
    let mut g: Vec<usize> = nota.iter().map(|n| {
        let mejor = (0..4).max_by(|&a, &b| n[a].total_cmp(&n[b])).unwrap();
        if n[mejor] - n[manda] > 0.5 { mejor } else { manda }
    }).collect();
    // Con menos de cuatro no hay ventana que valga: van con el resto.
    let cuantas: [usize; 4] = std::array::from_fn(|k| g.iter().filter(|x| **x == k).count());
    g.iter_mut().filter(|k| cuantas[**k] < 4).for_each(|k| *k = manda);
    g.into_iter().map(|g| g as u8).collect()
}

/// Grupos de `n` fotos vecinas que cubren todas: cada foto sale al menos una vez entre las `n / 2` más cercanas al centro de un grupo.
pub fn ventanas(poses: &[Mat4], n: usize) -> Vec<Vec<usize>> {
    let c: Vec<Vec3> = poses.iter().map(|m| m.w_axis.truncate()).collect();
    if c.is_empty() || n == 0 {
        return Vec::new();
    }
    let medio = c.iter().sum::<Vec3>() / c.len() as f32;
    let fondo = cuantil(c.iter().map(|p| p.distance(medio)).collect(), 0.5).max(1e-3);
    let orden: Vec<Vec<usize>> = (0..c.len()).map(|i| {
        let d = |j: usize| c[i].distance(c[j]) / fondo + 1.0 - poses[i].z_axis.truncate().dot(poses[j].z_axis.truncate());
        let mut o: Vec<usize> = (0..c.len()).collect();
        o.sort_by(|&a, &b| (a != i).cmp(&(b != i)).then(d(a).total_cmp(&d(b))));
        // El modelo pide `n` justas: si no hay tantas, se repiten.
        (0..n).map(|q| o[q % o.len()]).collect()
    }).collect();
    let nucleo = (n / 2).max(1);
    let (mut falta, mut out) = (vec![true; c.len()], Vec::new());
    while falta.contains(&true) {
        let nuevas = |i: usize| (0..c.len()).filter(|j| falta[*j] && orden[i][..nucleo].contains(j)).count();
        let i = (0..c.len()).rev().max_by_key(|&i| nuevas(i)).unwrap();
        orden[i][..nucleo].iter().for_each(|&j| falta[j] = false);
        out.push(orden[i].clone());
    }
    out
}

impl Multivista {
    /// `k`: cámara de cada foto en píxeles de la imagen que entra en la red (`w`×`h`). `poses`: cámara→mundo, OpenCV.
    pub fn new(k: Vec<Intrinsics>, w: usize, h: usize, poses: Vec<Mat4>, n: usize) -> Self {
        let giros = giros(&poses);
        // Todas las de una ventana, con el mismo giro.
        let ventanas: Vec<Vec<usize>> = (0..4).flat_map(|g| {
            let suyas: Vec<usize> = (0..poses.len()).filter(|&i| giros[i] == g).collect();
            let p: Vec<Mat4> = suyas.iter().map(|&i| poses[i]).collect();
            ventanas(&p, n).into_iter().map(move |v| v.into_iter().map(|i| suyas[i]).collect()).collect::<Vec<Vec<usize>>>()
        }).collect();
        let vistas = ventanas.iter().map(|_| Vec::new()).collect();
        Self { k, w, h, lidar: vec![Vec::new(); poses.len()], poses, giros, escala: vec![0.0; ventanas.len()], vistas, ventanas, corte: 0.0 }
    }

    /// Lo que la red pide de cada foto de la ventana: posición, cuaternión (xyzw) y campo de visión alto y ancho. La primera foto es el origen y la
    /// distancia mediana, 1. De las fotos ya derechas.
    pub fn entrada(&self, v: usize) -> Vec<[f32; 9]> {
        // Girar la foto es girar la cámara alrededor de su eje: tras una vuelta, x' = −y, y' = x.
        let g = self.giro(v);
        let vuelta = glam::DMat4::from_rotation_z(-std::f64::consts::FRAC_PI_2 * g as f64);
        let inv = (self.poses[self.ventanas[v][0]].as_dmat4() * vuelta).inverse();
        let m: Vec<_> = self.ventanas[v].iter().map(|&i| inv * self.poses[i].as_dmat4() * vuelta).collect();
        let mut d: Vec<f64> = m.iter().map(|m| m.w_axis.truncate().length()).collect();
        d.sort_by(f64::total_cmp);
        let s = d[(d.len() - 1) / 2].max(0.1);
        m.iter().zip(&self.ventanas[v]).map(|(m, &i)| {
            let mut fov = [2.0 * (self.h as f32 * 0.5 / self.k[i].fy).atan(), 2.0 * (self.w as f32 * 0.5 / self.k[i].fx).atan()];
            if g % 2 == 1 {
                fov.swap(0, 1);
            }
            let q = DQuat::from_mat3(&DMat3::from_mat4(*m)).normalize();
            let (q, t) = (if q.w < 0.0 { -q } else { q }, m.w_axis.truncate() / s);
            [t.x as f32, t.y as f32, t.z as f32, q.x as f32, q.y as f32, q.z as f32, q.w as f32, fov[0], fov[1]]
        }).collect()
    }

    /// Cuartos de vuelta de las fotos de la ventana. Con 1 y 3, lo que entra y sale de la red es `h` de ancho y `w` de alto.
    pub fn giro(&self, v: usize) -> u32 {
        self.giros[self.ventanas[v][0]] as u32
    }

    /// Dónde está en la foto derecha el píxel `i` de la foto del sensor.
    fn derecho(&self, i: usize, g: u32) -> usize {
        let (x, y, w, h) = (i % self.w, i / self.w, self.w, self.h);
        match g {
            0 => i,
            1 => x * h + (h - 1 - y),
            2 => (h - 1 - y) * w + (w - 1 - x),
            _ => (w - 1 - x) * h + y,
        }
    }

    /// Resultado de la red en una ventana, con las fotos derechas: profundidad y confianza (fotos × alto × ancho) y las cámaras que ha entendido, 9 números por foto.
    pub fn agrega(&mut self, v: usize, prof: &[f32], conf: &[f32], camaras: &[f32]) -> bool {
        let (n, p) = (self.ventanas[v].len(), self.w * self.h);
        if prof.len() != n * p || conf.len() != n * p || camaras.len() != n * 9 {
            return false;
        }
        // Metros por unidad de la red: el recorrido de las cámaras según ARKit entre el que ve la red (Umeyama).
        let a: Vec<DVec3> = camaras.chunks_exact(9).map(|c| DVec3::new(c[0] as f64, c[1] as f64, c[2] as f64)).collect();
        let b: Vec<DVec3> = self.ventanas[v].iter().map(|&i| self.poses[i].w_axis.truncate().as_dvec3()).collect();
        let (ma, mb) = (a.iter().sum::<DVec3>() / n as f64, b.iter().sum::<DVec3>() / n as f64);
        let mut m = DMat3::ZERO;
        a.iter().zip(&b).for_each(|(a, b)| m += DMat3::from_cols((*a - ma) * (b.x - mb.x), (*a - ma) * (b.y - mb.y), (*a - ma) * (b.z - mb.z)));
        let var: f64 = a.iter().map(|a| (*a - ma).length_squared()).sum();
        // Los valores singulares de M son las raíces de los autovalores de MᵀM.
        let sv = autovalores(m.transpose() * m).map(|l| l.max(0.0).sqrt());
        let s = (sv[0] + sv[1] + if m.determinant() < 0.0 { -sv[2] } else { sv[2] }) / var.max(1e-12);
        if !s.is_finite() || s <= 0.0 {
            return false;
        }
        self.vistas[v] = (0..n).map(|q| {
            // Desde aquí todo va como sale del sensor.
            let gira = |d: &[f32]| -> Vec<f32> { (0..p).map(|i| d[q * p + self.derecho(i, self.giro(v))]).collect() };
            Salida::nueva(self.ventanas[v][q], &gira(prof), &gira(conf), s as f32)
        }).collect();
        true
    }

    /// LiDAR de una foto, con el mismo encuadre. `conf`: solo cuenta lo de confianza 2.
    pub fn lidar(&mut self, foto: usize, prof: &[f32], conf: &[u8], w: usize, h: usize) {
        self.lidar[foto] = (0..self.w * self.h).map(|i| {
            let j = (i / self.w * 2 + 1) * h / (2 * self.h) * w + (i % self.w * 2 + 1) * w / (2 * self.w);
            if conf.get(j).is_none_or(|c| *c >= 2) { prof[j] } else { 0.0 }
        }).collect();
    }

    /// Lo mismo con lo que se ve de una malla del escaneo, cuando no se guardó el LiDAR de cada foto.
    fn ancla(&mut self, foto: usize, malla: &Mesh, vista: &Vista) {
        let (w, h, z) = Nivel::nuevo(vista, malla, self.w).guia();
        let z: Vec<f32> = z.into_iter().map(|z| if z.is_finite() { z } else { 0.0 }).collect();
        self.lidar(foto, &z, &[], w, h);
    }

    /// ¿Se mira a más de `ONDAS_DESDE`? Mediana, entre fotos, de la distancia de la guía en el centro. Se decide para todas a la vez.
    fn lejos(&self) -> bool {
        let centro = |g: &Vec<f32>| {
            let z: Vec<f32> = (self.h / 4..self.h * 3 / 4).step_by(4).flat_map(|y| (self.w / 4..self.w * 3 / 4).step_by(4).map(move |x| y * self.w + x)).filter_map(|i| g.get(i).copied().filter(|z| *z > 0.0)).collect();
            (z.len() > 100).then(|| cuantil(z, 0.5))
        };
        let d: Vec<f32> = self.lidar.iter().filter_map(centro).collect();
        !d.is_empty() && cuantil(d, 0.5) > ONDAS_DESDE
    }

    /// Corrige el error suave de la red con la guía: la red clava la forma cercana y se equivoca en lo ancho, y el escaneo al revés. Multiplica por
    /// guía/red promediado en unos 6 cm de foto a cada 100 (σ = 16 px del LiDAR), solo donde hay guía y lejos de los cantos.
    fn ondas(&self, foto: usize, prof: &mut [f32]) {
        const Q: usize = 4;
        const SIGMA: f32 = 16.0 / 256.0;
        let (guia, (w, h)) = (&self.lidar[foto], (self.w / Q, self.h / Q));
        if guia.is_empty() {
            return;
        }
        let liso = |d: &[f32], x: usize, y: usize| {
            let i = y * self.w + x;
            let mut v = [i, i - Q, i + Q, i - Q * self.w, i + Q * self.w].into_iter().map(|j| d[j]);
            let c = v.next().unwrap();
            c > 0.0 && v.all(|z| z > 0.0 && (z / c - 1.0).abs() < 0.03 * Q as f32)
        };
        let razon: Vec<f32> = (0..w * h).map(|i| {
            let (x, y) = (i % w * Q + Q / 2, i / w * Q + Q / 2);
            let dentro = x >= Q && y >= Q && x + Q < self.w && y + Q < self.h;
            if dentro && liso(guia, x, y) && liso(prof, x, y) { guia[y * self.w + x] / prof[y * self.w + x] } else { 0.0 }
        }).collect();
        let buenas: Vec<f32> = razon.iter().copied().filter(|r| *r > 0.0).collect();
        if buenas.len() < w * h / 100 {
            return;
        }
        let g0 = cuantil(buenas, 0.5);
        let mut m: Vec<Vec2> = razon.iter().map(|r| if (r / g0 - 1.0).abs() < 0.15 { Vec2::new(*r, 1.0) } else { Vec2::ZERO }).collect();
        let s = SIGMA * w as f32;
        let radio = (4.0 * s) as i32;
        let peso: Vec<f32> = (-radio..=radio).map(|k| (-0.5 * (k as f32 / s).powi(2)).exp()).collect();
        let total: f32 = peso.iter().sum();
        for (dx, dy) in [(1, 0), (0, 1)] {
            m = (0..w * h).into_par_iter().map(|i| {
                let (x, y) = ((i % w) as i32, (i / w) as i32);
                (-radio..=radio).zip(&peso).filter_map(|(k, p)| {
                    let (a, b) = (x + k * dx, y + k * dy);
                    (a >= 0 && b >= 0 && a < w as i32 && b < h as i32).then(|| m[b as usize * w + a as usize] * *p)
                }).sum::<Vec2>() / total
            }).collect();
        }
        // Lejos de la guía, la mediana de la foto.
        let f: Vec<f32> = m.iter().map(|v| (v.x + 0.02 * g0) / (v.y + 0.02)).collect();
        prof.par_iter_mut().enumerate().filter(|x| *x.1 > 0.0).for_each(|(i, d)| {
            let p = (Vec2::new((i % self.w) as f32, (i / self.w) as f32) + 0.5) / Q as f32 - 0.5;
            let p = p.clamp(Vec2::ZERO, Vec2::new(w as f32 - 1.001, h as f32 - 1.001));
            let (x, y, t) = (p.x as usize, p.y as usize, p.fract());
            let j = y * w + x;
            *d *= (f[j] * (1.0 - t.x) + f[j + 1] * t.x) * (1.0 - t.y) + (f[j + w] * (1.0 - t.x) + f[j + w + 1] * t.x) * t.y;
        });
    }

    fn rayo(&self, foto: usize, i: usize) -> Vec3 {
        let k = &self.k[foto];
        Vec3::new(((i % self.w) as f32 + 0.5 - k.cx) / k.fx, ((i / self.w) as f32 + 0.5 - k.cy) / k.fy, 1.0)
    }

    /// Resuelve las escalas de todas las ventanas. Devuelve el desacuerdo mediano entre fotos, antes y después (relativo a la distancia).
    pub fn resuelve(&mut self) -> (f32, f32) {
        let nv = self.vistas.len();
        let muestra = |q: f32| cuantil(self.vistas.iter().flatten().flat_map(|v| (0..v.conf.len()).step_by(37).map(|i| v.conf(i))).collect(), q);
        let firme = muestra(0.3);
        self.corte = muestra(0.1);
        // (ventana, foto, profundidad, rayo en el mundo)
        let puntos: Vec<(usize, usize, Vec<(f32, Vec3)>)> = self.vistas.iter().enumerate().flat_map(|(a, vs)| vs.iter().map(move |v| (a, v))).map(|(a, v)| {
            let bien: Vec<usize> = (0..v.prof.len()).filter(|&i| v.conf(i) >= firme && v.prof[i] > 0 && v.prof(i) < 3.0).collect();
            // Saltos con la razón áurea: repartidos y siempre los mismos.
            let p = (0..PUNTOS.min(bien.len())).map(|n| {
                let i = bien[((n as f64 * 0.618_033_988_749_895).fract() * bien.len() as f64) as usize];
                (v.prof(i), self.poses[v.foto].transform_vector3(self.rayo(v.foto, i)))
            }).collect();
            (a, v.foto, p)
        }).collect();
        let vista: Vec<Mat4> = self.poses.iter().map(|p| p.inverse()).collect();
        // Residuo log(lo que ve la otra) − log(donde cae el punto) y su derivada respecto a la escala de `a`; respecto a la de `b` es 1.
        let compara = |x: &[f64], suma: &mut dyn FnMut(usize, usize, f64, f64), (a, i, p): &(usize, usize, Vec<(f32, Vec3)>)| {
            let (sa, o) = (x[*a].exp() as f32, self.poses[*i].w_axis.truncate());
            for (b, vs) in self.vistas.iter().enumerate() {
                for (q, v) in vs.iter().enumerate() {
                    // La misma foto en otra ventana, sí; las demás, la mitad: sobran datos.
                    if (b == *a && v.foto == *i) || (v.foto != *i && b != *a && q % 2 == 1) {
                        continue;
                    }
                    let (m, sb, k) = (vista[v.foto], x[b], &self.k[v.foto]);
                    for (z, r) in p {
                        let c = m.transform_point3(o + *r * (*z * sa));
                        if c.z < 0.1 {
                            continue;
                        }
                        let (u, t) = (c.x / c.z * k.fx + k.cx, c.y / c.z * k.fy + k.cy);
                        if u < 1.0 || t < 1.0 || u >= self.w as f32 - 1.0 || t >= self.h as f32 - 1.0 {
                            continue;
                        }
                        let j = t as usize * self.w + u as usize;
                        if v.prof[j] > 0 && v.conf(j) >= firme {
                            let e = (v.prof(j) as f64).ln() + sb - (c.z as f64).ln();
                            suma(*a, b, -(m.transform_vector3(*r).z * *z * sa / c.z) as f64, e);
                        }
                    }
                }
            }
        };
        let desacuerdo = |x: &[f64]| {
            let e: Vec<f32> = puntos.par_iter().flat_map_iter(|p| {
                let mut e = Vec::new();
                compara(x, &mut |_, _, _, r| if r.abs() < 0.03 { e.push(r.abs() as f32) }, p);
                e
            }).collect();
            cuantil(e, 0.5)
        };
        let mut x = vec![0f64; nv];
        let antes = desacuerdo(&x);
        let ancla: Vec<Option<f64>> = self.vistas.iter().map(|vs| {
            let r: Vec<f32> = vs.iter().flat_map(|v| {
                self.lidar[v.foto].iter().enumerate().filter(|(i, l)| **l > 0.0 && **l < 3.0 && v.prof[*i] > 0 && v.conf(*i) >= firme).map(|(i, l)| (l / v.prof(i)).ln()).collect::<Vec<_>>()
            }).collect();
            (r.len() > 1000).then(|| cuantil(r, 0.5) as f64)
        }).collect();
        for it in 0..12 {
            let lim = (0.05 / (1 + it) as f64).max(0.012);
            let nada = || (vec![0f64; nv * nv], vec![0f64; nv]);
            let (mut m, mut y) = puntos.par_iter().fold(nada, |(mut m, mut y), p| {
                compara(&x, &mut |a, b, ja, e| {
                    if e.abs() >= lim {
                        return;
                    }
                    let w = (1.0 - (e / lim).powi(2)).powi(2);
                    if a == b {
                        let j = ja + 1.0;
                        m[a * nv + a] += w * j * j;
                        y[a] -= w * j * e;
                    } else {
                        m[a * nv + a] += w * ja * ja;
                        m[b * nv + b] += w;
                        m[a * nv + b] += w * ja;
                        m[b * nv + a] += w * ja;
                        y[a] -= w * ja * e;
                        y[b] -= w * e;
                    }
                }, p);
                (m, y)
            }).reduce(nada, |(mut m, mut y), (n, z)| {
                m.iter_mut().zip(n).for_each(|(a, b)| *a += b);
                y.iter_mut().zip(z).for_each(|(a, b)| *a += b);
                (m, y)
            });
            let traza = (0..nv).map(|i| m[i * nv + i]).sum::<f64>().max(1e-9) / nv as f64;
            for i in 0..nv {
                // Sin LiDAR, un tirón mínimo hacia la escala que ya traía, por si una ventana no se cruza con ninguna.
                let (w, meta) = ancla[i].map_or((1e-4, 0.0), |a| (PESO_LIDAR, a));
                m[i * nv + i] += w * traza;
                y[i] += w * traza * (meta - x[i]);
            }
            let Some(dx) = cholesky(m, y) else { break };
            x.iter_mut().zip(&dx).for_each(|(x, d)| *x += d);
            if dx.iter().all(|d| d.abs() < 1e-5) {
                break;
            }
        }
        let despues = desacuerdo(&x);
        self.escala = x;
        (antes, despues)
    }

    /// Profundidad de una foto en metros, a `w`×`h`; 0 donde no es de fiar.
    pub fn profundidad(&self, foto: usize) -> Vec<f32> {
        let vs: Vec<(&Salida, f32)> = self.vistas.iter().zip(&self.escala).flat_map(|(v, s)| v.iter().map(move |v| (v, s.exp() as f32))).filter(|(v, _)| v.foto == foto).collect();
        let mut out: Vec<f32> = (0..self.w * self.h).into_par_iter().map(|i| {
            let mut z: Vec<f32> = vs.iter().map(|(v, s)| v.prof(i) * s).collect();
            if vs.is_empty() || vs.iter().all(|(v, _)| v.conf(i) < self.corte) {
                return 0.0;
            }
            let mediana = |z: &mut Vec<f32>| {
                z.sort_by(f32::total_cmp);
                (z[(z.len() - 1) / 2] + z[z.len() / 2]) * 0.5
            };
            let med = mediana(&mut z);
            let mut lejos: Vec<f32> = z.iter().map(|z| (z - med).abs()).collect();
            if med <= 0.0 || med >= LEJOS || z.len() > 2 && mediana(&mut lejos) >= 0.01 * med {
                return 0.0;
            }
            let (a, b) = vs.iter().fold((0.0, 0.0), |(a, b), (v, s)| {
                let z = v.prof(i) * s;
                let w = (-0.5 * ((z / med - 1.0) / 0.006).powi(2)).exp() * v.conf(i) + 1e-6;
                (a + w * z, b + w)
            });
            a / b
        }).collect();
        // Los cantos: ahí la red pasa de una cosa a la de detrás poco a poco, y saldrían velos.
        let salto: Vec<bool> = (0..out.len()).into_par_iter().map(|i| {
            let (x, y) = (i % self.w, i / self.w);
            let (mut lo, mut hi) = (f32::MAX, 0f32);
            for b in y.saturating_sub(1)..(y + 2).min(self.h) {
                for a in x.saturating_sub(1)..(x + 2).min(self.w) {
                    let d = out[b * self.w + a];
                    if d > 0.0 {
                        (lo, hi) = (lo.min(d), hi.max(d));
                    }
                }
            }
            hi - lo > 0.03 * out[i].max(0.1) && hi > 0.0
        }).collect();
        out.iter_mut().zip(salto).filter(|x| x.1).for_each(|x| *x.0 = 0.0);
        out
    }
}

/// Autovalores de una matriz simétrica, de mayor a menor (fórmula trigonométrica).
fn autovalores(m: DMat3) -> [f64; 3] {
    let q = (m.x_axis.x + m.y_axis.y + m.z_axis.z) / 3.0;
    let b = m - DMat3::from_diagonal(DVec3::splat(q));
    let p = ((b.x_axis.length_squared() + b.y_axis.length_squared() + b.z_axis.length_squared()) / 6.0).sqrt();
    if p < 1e-300 {
        return [q; 3];
    }
    let f = ((b * (1.0 / p)).determinant() * 0.5).clamp(-1.0, 1.0).acos() / 3.0;
    let (a, c) = (q + 2.0 * p * f.cos(), q + 2.0 * p * (f + 2.0 * std::f64::consts::PI / 3.0).cos());
    [a, 3.0 * q - a - c, c]
}

/// Resuelve `m`·x = `y` con `m` simétrica y definida positiva.
fn cholesky(mut m: Vec<f64>, mut y: Vec<f64>) -> Option<Vec<f64>> {
    let n = y.len();
    for i in 0..n {
        for j in 0..=i {
            let s = m[i * n + j] - (0..j).map(|k| m[i * n + k] * m[j * n + k]).sum::<f64>();
            m[i * n + j] = if i == j { if s > 0.0 { s.sqrt() } else { return None } } else { s / m[j * n + j] };
        }
        y[i] = (y[i] - (0..i).map(|k| m[i * n + k] * y[k]).sum::<f64>()) / m[i * n + i];
    }
    for i in (0..n).rev() {
        y[i] = (y[i] - (i + 1..n).map(|k| m[k * n + i] * y[k]).sum::<f64>()) / m[i * n + i];
    }
    Some(y)
}

/// Tamaño al que trabaja la red.
pub const RED: (usize, usize) = (504, 378);
/// Fotos como mucho.
const MAX_FOTOS: usize = 60;

pub struct Opciones {
    pub voxel: f32,
    /// Fotos por ventana: las del modelo VistasN.
    pub ventana: usize,
    /// Dejar que el ajuste conjunto mueva también las poses. Con guía ya vienen alineadas, y la textura y el afinado cuentan con ellas.
    pub mueve_poses: bool,
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct Informe {
    pub fotos: u32,
    pub ventanas: u32,
    /// Fotos con guía para poner los metros (0 = los ponen las poses).
    pub con_guia: u32,
    /// Desacuerdo mediano entre fotos, relativo a la distancia, antes y después de igualar las escalas.
    pub desacuerdo_antes: f32,
    pub desacuerdo_despues: f32,
    /// 1 = el ajuste conjunto ha mejorado el resultado; 0 = no mejoraba y no se ha usado.
    pub ajustado: u32,
}

/// Lo que se le pide a la red en cada ventana: índices de las fotos, cuartos de vuelta en sentido horario que darles, poses, y dónde dejar profundidad, confianza y cámaras. false = ha fallado.
pub type Ejecuta<'a> = dyn FnMut(&[usize], u32, &[[f32; 9]], &mut [f32], &mut [f32], &mut [f32]) -> bool + 'a;

/// Las fotos que se usan: del tamaño que más se repite (la app guarda a veces un fotograma de vídeo) y repartidas si sobran.
pub fn elige_fotos(mut f: Vec<Photo>) -> Vec<Photo> {
    let tam: Vec<(u32, u32)> = f.iter().map(|p| (p.width, p.height)).collect();
    if let Some(&manda) = tam.iter().rev().max_by_key(|t| tam.iter().filter(|o| o == t).count()) {
        f.retain(|p| (p.width, p.height) == manda);
    }
    let (n, mut i) = (f.len(), 0);
    if n > MAX_FOTOS {
        f.retain(|_| {
            i += 1;
            (i - 1) * MAX_FOTOS / n != i * MAX_FOTOS / n
        });
    }
    f
}

/// Toda la cadena: ventanas → red → escalas → consenso → ajuste conjunto → fusión → limpieza. `Ok(None)` = cancelado.
pub fn reconstruye(dataset: &std::path::Path, fotos: &[Photo], guia: Option<&Mesh>, o: &Opciones, red: &mut Ejecuta, sigue: &mut dyn FnMut(f32) -> bool) -> Result<Option<(Mesh, Informe)>, String> {
    let ((w, h), n) = (RED, fotos.len());
    if n < 4 || o.ventana < 2 {
        return Err("hacen falta al menos 4 fotos del mismo tamaño".into());
    }
    let forma = fotos[0].width as f32 / fotos[0].height as f32;
    if !(1.2..1.5).contains(&forma) {
        return Err("las fotos tienen que ser apaisadas, de 4:3".into());
    }
    let k: Vec<Intrinsics> = fotos.iter().map(|p| p.intrinsics.scaled(w as f32 / p.width as f32, h as f32 / p.height as f32)).collect();
    let mut m = Multivista::new(k.clone(), w, h, fotos.iter().map(|p| p.cam_to_world).collect(), o.ventana);
    let nv = m.ventanas.len();
    let (t, mut inf) = (o.ventana * w * h, Informe { fotos: n as u32, ventanas: nv as u32, ..Default::default() });
    {
        let (mut prof, mut conf) = (vec![0f32; t], vec![0f32; t]);
        for v in 0..nv {
            if !sigue(0.85 * v as f32 / nv as f32) {
                return Ok(None);
            }
            let mut camaras = vec![0f32; o.ventana * 9];
            if !red(&m.ventanas[v], m.giro(v), &m.entrada(v), &mut prof, &mut conf, &mut camaras) {
                return Err(format!("la red ha fallado en la ventana {} de {nv}", v + 1));
            }
            if !prof.iter().chain(&conf).chain(&camaras).all(|x| x.is_finite()) || !m.agrega(v, &prof, &conf, &camaras) {
                return Err(format!("la red ha dado un resultado sin sentido en la ventana {} de {nv}", v + 1));
            }
        }
    }
    if !sigue(0.85) {
        return Ok(None);
    }
    let vistas: Vec<Vista> = fotos.par_iter().map(|p| crate::acabado::lee_vista(dataset, p, 1008)).collect::<Result<_, _>>()?;
    if let Some(g) = guia {
        (0..n).for_each(|i| m.ancla(i, g, &vistas[i]));
        inf.con_guia = m.lidar.iter().filter(|l| l.iter().filter(|z| **z > 0.0).count() > 1000).count() as u32;
    }
    (inf.desacuerdo_antes, inf.desacuerdo_despues) = m.resuelve();
    let mut prof: Vec<Vec<f32>> = (0..n).map(|i| m.profundidad(i)).collect();
    if m.lejos() {
        prof.iter_mut().enumerate().for_each(|(i, z)| m.ondas(i, z));
    }
    m.vistas.clear();
    if !sigue(0.88) {
        return Ok(None);
    }
    let mut a = ajuste::Ajuste::nuevo(if o.mueve_poses { Default::default() } else { ajuste::Parametros { sigma_t: 1e-5, sigma_r: 1e-5, ..Default::default() } });
    for ((v, p), z) in vistas.iter().zip(fotos).zip(&prof) {
        let q = p.cam_to_world.as_dmat4();
        let r = DMat3::from_quat(DQuat::from_mat3(&DMat3::from_mat4(q)).normalize());
        a.agrega(ajuste::Foto::nueva(z, w, h, &[], &v.gris, v.w, v.h, v.k, ajuste::Rigida { r, t: q.w_axis.truncate() }));
    }
    drop(vistas);
    let mut va = true;
    let r = a.resuelve(&mut |x| {
        va = sigue(0.88 + 0.06 * x);
        va
    });
    if !va {
        return Ok(None);
    }
    inf.ajustado = r.aplicado;
    let mut vol = TsdfVolume::new(TsdfParams { voxel_size: o.voxel, truncation: (4.0 * o.voxel).max(0.015), min_depth: 0.1, max_depth: LEJOS, ..Default::default() });
    vol.options = FusionOptions::object();
    for (i, (p, z)) in fotos.iter().zip(&mut prof).enumerate() {
        a.corrige(i, z, w, h, w);
        let pose = a.pose(i).map_or(p.cam_to_world, |q| glam::DMat4::from_mat3_translation(q.r, q.t).as_mat4());
        let c = crate::textura::lee_jpeg(&dataset.join("images").join(&p.name))?;
        let bgra: Vec<u8> = (0..w * h).flat_map(|j| {
            let q = ((j / w * 2 + 1) * c.h / (2 * h) * c.w + (j % w * 2 + 1) * c.w / (2 * w)) * 3;
            [c.rgb[q + 2], c.rgb[q + 1], c.rgb[q], 255]
        }).collect();
        vol.integrate(&DepthFrame { depth: z, width: w, height: h, stride: w, confidence: None, min_confidence: 0, intrinsics: k[i], cam_to_world: pose,
            color: Some(ColorImage::Bgra8 { data: &bgra, stride: w * 4, width: w, height: h }) });
        if !sigue(0.94 + 0.05 * (i + 1) as f32 / n as f32) {
            return Ok(None);
        }
    }
    let (mut malla, _) = crate::edit::remove_loose_parts(&crate::surface_nets::extract_mesh(&vol, 0.5), 0.0, 150);
    if malla.indices.is_empty() {
        return Err("la red no ha encontrado ninguna superficie".into());
    }
    malla.taubin_smooth(3, 0.5, -0.53);
    Ok(Some((malla, inf)))
}

// ───────────────────────────── Para Swift (include/multivista.h) ─────────────────────────────

/// 0 = ha fallado.
pub type EscMvRed = Option<unsafe extern "C" fn(*const *const c_char, *const u32, u32, u32, *const f32, *mut f32, *mut f32, *mut f32, *mut c_void) -> u8>;

/// # Safety
/// Punteros como dice `multivista.h`.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_multivista(
    dataset: *const c_char, guia: *const crate::ffi::EscMesh, voxel: f32, ventana: u32, red: EscMvRed,
    progreso: crate::textura_ffi::EscTexturaProgreso, usuario: *mut c_void, salida: *mut *mut crate::ffi::EscMesh, informe: *mut Informe, error: *mut c_char, cabe: usize,
) -> i32 {
    let falla = |t: &str| {
        if !error.is_null() && cabe > 0 {
            // Sin partir un carácter UTF-8.
            let n = (0..=t.len().min(cabe - 1)).rev().find(|n| t.is_char_boundary(*n)).unwrap_or(0);
            unsafe {
                std::ptr::copy_nonoverlapping(t.as_ptr(), error.cast(), n);
                *error.add(n) = 0;
            }
        }
        -1
    };
    if salida.is_null() {
        return falla("faltan datos");
    }
    unsafe { *salida = std::ptr::null_mut() };
    let (false, Some(red)) = (dataset.is_null(), red) else { return falla("faltan datos") };
    let Ok(dir) = unsafe { CStr::from_ptr(dataset) }.to_str() else { return falla("ruta no válida") };
    let dir = std::path::Path::new(dir);
    let fotos = match crate::colmap::read_photos(dir) {
        Ok(f) => elige_fotos(f),
        Err(e) => return falla(&e),
    };
    let Ok(rutas) = fotos.iter().map(|p| CString::new(dir.join("images").join(&p.name).to_string_lossy().as_bytes())).collect::<Result<Vec<_>, _>>() else { return falla("ruta no válida") };
    let guia = if guia.is_null() { None } else { unsafe { crate::planos::leer(guia) } };
    let o = Opciones { voxel: if voxel > 0.0 { voxel } else { 0.003 }, ventana: if ventana > 0 { ventana as usize } else { 8 }, mueve_poses: guia.is_none() };
    let mut pide = |g: &[usize], giro: u32, poses: &[[f32; 9]], prof: &mut [f32], conf: &mut [f32], cam: &mut [f32]| {
        let nombres: Vec<*const c_char> = g.iter().map(|&i| rutas[i].as_ptr()).collect();
        let ids: Vec<u32> = g.iter().map(|&i| i as u32).collect();
        unsafe { red(nombres.as_ptr(), ids.as_ptr(), g.len() as u32, giro, poses.as_flattened().as_ptr(), prof.as_mut_ptr(), conf.as_mut_ptr(), cam.as_mut_ptr(), usuario) != 0 }
    };
    let mut sigue = |a: f32| progreso.is_none_or(|f| unsafe { f(a, usuario) } != 0);
    match reconstruye(dir, &fotos, guia.as_ref(), &o, &mut pide, &mut sigue) {
        Ok(Some((m, i))) => {
            if let Some(o) = unsafe { informe.as_mut() } {
                *o = i;
            }
            unsafe { *salida = crate::planos::entregar(&m) };
            0
        }
        Ok(None) => 1,
        Err(e) => falla(&e),
    }
}

/// NULL si los argumentos no valen.
///
/// # Safety
/// `poses` con 16 float por foto.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_mv_new(k: Intrinsics, w: u32, h: u32, poses: *const f32, fotos: u32, ventana: u32) -> *mut Multivista {
    if poses.is_null() || fotos < 2 || ventana < 2 || w < 14 || h < 14 || !(k.fx > 0.0 && k.fy > 0.0) {
        return std::ptr::null_mut();
    }
    let p: Vec<Mat4> = unsafe { std::slice::from_raw_parts(poses, fotos as usize * 16) }.chunks_exact(16).map(Mat4::from_cols_slice).collect();
    if p.iter().any(|m| !m.is_finite()) {
        return std::ptr::null_mut();
    }
    Box::into_raw(Box::new(Multivista::new(vec![k; p.len()], w as usize, h as usize, p, ventana as usize)))
}

/// # Safety
/// `m` de `esc_mv_new`, o NULL.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_mv_free(m: *mut Multivista) {
    if !m.is_null() {
        drop(unsafe { Box::from_raw(m) });
    }
}

/// # Safety
/// `m` válido o NULL.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_mv_window_count(m: *const Multivista) -> u32 {
    unsafe { m.as_ref() }.map_or(0, |m| m.ventanas.len() as u32)
}

/// Fotos de una ventana, los cuartos de vuelta que hay que darles y sus poses para la red. 0 = bien, -1 = argumentos malos.
///
/// # Safety
/// `fotos` con sitio para una ventana y `poses` para 9 float por foto; todos pueden ser NULL.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_mv_window(m: *const Multivista, v: u32, fotos: *mut u32, giro: *mut u32, poses: *mut f32) -> i32 {
    let Some(m) = (unsafe { m.as_ref() }).filter(|m| (v as usize) < m.ventanas.len()) else { return -1 };
    let n = m.ventanas[v as usize].len();
    if !fotos.is_null() {
        unsafe { std::slice::from_raw_parts_mut(fotos, n) }.iter_mut().zip(&m.ventanas[v as usize]).for_each(|(a, b)| *a = *b as u32);
    }
    if let Some(g) = unsafe { giro.as_mut() } {
        *g = m.giro(v as usize);
    }
    if !poses.is_null() {
        unsafe { std::slice::from_raw_parts_mut(poses, n * 9) }.copy_from_slice(m.entrada(v as usize).as_flattened());
    }
    0
}

/// Copia el resultado de la red en una ventana. 0 = bien, -1 = argumentos malos o sin escala.
///
/// # Safety
/// `prof` y `conf` con ventana×h×w float y `camaras` con ventana×9.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_mv_add(m: *mut Multivista, v: u32, prof: *const f32, conf: *const f32, camaras: *const f32) -> i32 {
    let Some(m) = (unsafe { m.as_mut() }).filter(|m| (v as usize) < m.ventanas.len()) else { return -1 };
    if prof.is_null() || conf.is_null() || camaras.is_null() {
        return -1;
    }
    let n = m.ventanas[v as usize].len();
    let de = |p: *const f32, t: usize| unsafe { std::slice::from_raw_parts(p, t) };
    let t = n * m.w * m.h;
    if m.agrega(v as usize, de(prof, t), de(conf, t), de(camaras, n * 9)) { 0 } else { -1 }
}

/// LiDAR de una foto (metros, 0 = nada; `conf` 0–2 o NULL), sin huecos entre filas. 0 = bien, -1 = argumentos malos.
///
/// # Safety
/// `prof` y `conf` con w×h elementos.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_mv_lidar(m: *mut Multivista, foto: u32, prof: *const f32, conf: *const u8, w: u32, h: u32) -> i32 {
    let Some(m) = (unsafe { m.as_mut() }).filter(|m| (foto as usize) < m.poses.len()) else { return -1 };
    let (w, h) = (w as usize, h as usize);
    if prof.is_null() || w == 0 || h == 0 {
        return -1;
    }
    let c = if conf.is_null() { &[][..] } else { unsafe { std::slice::from_raw_parts(conf, w * h) } };
    m.lidar(foto as usize, unsafe { std::slice::from_raw_parts(prof, w * h) }, c, w, h);
    0
}

/// Pone de acuerdo las escalas. `desacuerdo` (2 float, o NULL): mediana entre fotos antes y después, relativa a la distancia. 0 = bien.
///
/// # Safety
/// `m` válido; `desacuerdo` NULL o con sitio para 2.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_mv_solve(m: *mut Multivista, desacuerdo: *mut f32) -> i32 {
    let Some(m) = (unsafe { m.as_mut() }).filter(|m| m.vistas.iter().any(|v| !v.is_empty())) else { return -1 };
    let (a, b) = m.resuelve();
    if !desacuerdo.is_null() {
        unsafe { std::slice::from_raw_parts_mut(desacuerdo, 2) }.copy_from_slice(&[a, b]);
    }
    0
}

/// Profundidad final de una foto (w×h de la red, metros, 0 = no fiable). 0 = bien.
///
/// # Safety
/// `prof` con sitio para w×h float.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_mv_depth(m: *const Multivista, foto: u32, prof: *mut f32) -> i32 {
    let Some(m) = (unsafe { m.as_ref() }).filter(|m| (foto as usize) < m.poses.len()) else { return -1 };
    if prof.is_null() {
        return -1;
    }
    unsafe { std::slice::from_raw_parts_mut(prof, m.w * m.h) }.copy_from_slice(&m.profundidad(foto as usize));
    0
}

#[cfg(test)]
mod tests {
    use super::*;

    const K: Intrinsics = Intrinsics { fx: 95.0, fy: 95.0, cx: 63.0, cy: 49.0 };

    /// Fotos alrededor de una esfera de 20 cm sobre el suelo, con profundidad exacta.
    fn escena(n: usize) -> (Vec<Mat4>, Vec<Vec<f32>>) {
        let poses: Vec<Mat4> = (0..n).map(|i| {
            let a = i as f32 / n as f32 * std::f32::consts::TAU;
            let eye = Vec3::new(a.sin(), 0.7, a.cos());
            let z = (Vec3::Y * 0.1 - eye).normalize();
            let x = z.cross(Vec3::Y).normalize();
            Mat4::from_cols(x.extend(0.0), z.cross(x).extend(0.0), z.extend(0.0), eye.extend(1.0))
        }).collect();
        let prof = poses.iter().map(|p| (0..126 * 98).map(|i| {
            let r = Vec3::new(((i % 126) as f32 + 0.5 - K.cx) / K.fx, ((i / 126) as f32 + 0.5 - K.cy) / K.fy, 1.0);
            let (d, o) = (p.transform_vector3(r), p.w_axis.truncate());
            let suelo = if d.y < 0.0 { -o.y / d.y } else { 9.0 };
            let q = o - Vec3::Y * 0.2;
            let (a, b, c) = (d.length_squared(), q.dot(d), q.length_squared() - 0.04);
            let t = b * b - a * c;
            if t > 0.0 { suelo.min((-b - t.sqrt()) / a) } else { suelo }
        }).collect()).collect();
        (poses, prof)
    }

    /// Cada ventana con su escala; la red devuelve las cámaras en su propio marco.
    fn llena(m: &mut Multivista, prof: &[Vec<f32>], mal: impl Fn(usize) -> f32) {
        for v in 0..m.ventanas.len() {
            let cam: Vec<f32> = m.entrada(v).into_iter().flatten().collect();
            let esc = m.ventanas[v].iter().map(|&i| m.poses[i].w_axis.truncate()).collect::<Vec<_>>();
            let s = esc[0].distance(esc[1]) / Vec3::new(cam[9], cam[10], cam[11]).length();
            let d: Vec<f32> = m.ventanas[v].iter().flat_map(|&i| prof[i].iter().map(|d| d / s * mal(v)).collect::<Vec<_>>()).collect();
            assert!(m.agrega(v, &d, &vec![2.0; d.len()], &cam));
        }
    }

    fn error(m: &Multivista, prof: &[Vec<f32>]) -> f32 {
        cuantil((0..prof.len()).flat_map(|i| m.profundidad(i).into_iter().zip(&prof[i]).filter(|x| x.0 > 0.0).map(|(a, b)| (a / b - 1.0).abs()).collect::<Vec<_>>()).collect(), 0.9)
    }

    #[test]
    fn las_ventanas_cubren_todas_las_fotos() {
        let (p, _) = escena(24);
        let v = ventanas(&p, 8);
        assert!(v.iter().all(|v| v.len() == 8) && (0..24).all(|i| v.iter().any(|v| v[..4].contains(&i))));
        assert_eq!(ventanas(&p[..3], 8)[0].len(), 8); // faltan fotos: se repiten
    }

    #[test]
    fn escalas_distintas_por_ventana_se_ponen_de_acuerdo() {
        let (p, prof) = escena(24);
        for con_lidar in [true, false] {
            let mut m = Multivista::new(vec![K; 24], 126, 98, p.clone(), 8);
            llena(&mut m, &prof, |v| 1.0 + 0.01 * ((v * 7 % 5) as f32 - 2.0));
            if con_lidar {
                (0..24).for_each(|i| m.lidar(i, &prof[i], &[], 126, 98));
            }
            assert!(error(&m, &prof) > 0.006);
            let (a, b) = m.resuelve();
            // Sin LiDAR los metros salen solo de las poses, y a esta resolución (un píxel son 1 cm) no dan para más.
            assert!(b < 0.5 * a && error(&m, &prof) < if con_lidar { 0.002 } else { 0.005 }, "lidar {con_lidar}: {a} → {b}, error {}", error(&m, &prof));
        }
    }

    #[test]
    fn las_fotos_tumbadas_se_enderezan() {
        let (p, prof) = escena(24);
        // El aparato girado: la cámara gira sobre su eje y la foto sale tumbada.
        for (vueltas, giro) in [(0, 0), (1, 1), (2, 2), (3, 3)] {
            let q: Vec<Mat4> = p.iter().map(|p| *p * Mat4::from_rotation_z(std::f32::consts::FRAC_PI_2 * vueltas as f32)).collect();
            assert!(giros(&q).iter().all(|g| *g == giro), "{vueltas}: {:?}", giros(&q));
        }
        // Una mirando al suelo va con las demás.
        let mut q = p.clone();
        q[5] = Mat4::from_cols(Vec3::Z.extend(0.0), Vec3::X.extend(0.0), Vec3::NEG_Y.extend(0.0).lerp(Vec3::X.extend(0.0), 0.1).normalize(), Vec3::Y.extend(1.0));
        assert_eq!(giros(&q)[5], 0);
        // Ida y vuelta del píxel, y la entrada de la red igual que si la foto se hubiera hecho derecha.
        let tumbada: Vec<Mat4> = p.iter().map(|p| *p * Mat4::from_rotation_z(std::f32::consts::FRAC_PI_2)).collect();
        let k = Intrinsics { fx: K.fy, fy: K.fx, cx: K.cy, cy: 126.0 - K.cx };
        let (a, mut b) = (Multivista::new(vec![K; 24], 126, 98, p.clone(), 8), Multivista::new(vec![k; 24], 98, 126, tumbada, 8));
        assert_eq!(a.ventanas, b.ventanas);
        for (x, y) in a.entrada(0).iter().flatten().zip(b.entrada(0).iter().flatten()) {
            assert!((x - y).abs() < 1e-5, "{x} {y}");
        }
        // La red contesta con la foto derecha; el resultado sale como lo ve el sensor.
        llena(&mut b, &prof, |_| 1.0);
        b.resuelve();
        let d = b.profundidad(3);
        let e: Vec<f32> = (0..d.len()).filter(|&i| d[i] > 0.0).map(|i| {
            let r = b.poses[3].transform_vector3(b.rayo(3, i));
            let (o, z) = (b.poses[3].w_axis.truncate(), d[i]);
            let q = o + r * z;
            ((q - Vec3::Y * 0.2).length() - 0.2).abs().min(q.y.abs())
        }).collect();
        assert!(cuantil(e, 0.9) < 0.01);
    }

    #[test]
    fn la_guia_corrige_lo_suave_y_no_borra_el_detalle() {
        let (p, prof) = escena(4);
        let mut m = Multivista::new(vec![K; 4], 126, 98, p, 4);
        m.lidar(0, &prof[0], &[], 126, 98);
        let mal = |x: f32| 1.0 + 0.02 * (x / 126.0 * 3.0).sin();
        let mut d: Vec<f32> = prof[0].iter().enumerate().map(|(i, z)| if *z < 4.0 { z * mal((i % 126) as f32) * if i / 126 % 6 < 3 { 1.002 } else { 0.998 } } else { 0.0 }).collect();
        let error = |d: &[f32]| cuantil(d.iter().zip(&prof[0]).filter(|x| *x.0 > 0.0).map(|(a, b)| (a / b - 1.0).abs()).collect(), 0.5);
        let antes = error(&d);
        assert!(!m.lejos());
        m.ondas(0, &mut d);
        // Queda el dibujo fino de ±0,2 %.
        assert!(antes > 0.01 && error(&d) < 0.004 && error(&d) > 0.001, "{antes} → {}", error(&d));
    }

    #[test]
    fn elige_el_tamano_mas_repetido_y_reparte() {
        let foto = |i: u32| Photo { name: format!("{i}"), width: if i % 10 == 3 { 1920 } else { 4032 }, height: if i % 10 == 3 { 1440 } else { 3024 }, intrinsics: K, cam_to_world: Mat4::IDENTITY };
        let f = elige_fotos((0..100).map(foto).collect());
        assert!(f.len() == MAX_FOTOS && f.iter().all(|p| p.width == 4032));
        assert!(f[59].name.parse::<u32>().unwrap() > 95);
    }

    #[test]
    fn autovalores_y_cholesky() {
        let e = autovalores(DMat3::from_cols(DVec3::new(2.0, 1.0, 0.0), DVec3::new(1.0, 2.0, 0.0), DVec3::new(0.0, 0.0, 5.0)));
        assert!((e[0] - 5.0).abs() < 1e-9 && (e[1] - 3.0).abs() < 1e-9 && (e[2] - 1.0).abs() < 1e-9);
        let x = cholesky(vec![4.0, 1.0, 1.0, 3.0], vec![1.0, 2.0]).unwrap();
        assert!((x[0] - 1.0 / 11.0).abs() < 1e-12 && (x[1] - 7.0 / 11.0).abs() < 1e-12);
    }
}
