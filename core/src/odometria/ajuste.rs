//! Ajuste final: todas las fotos clave y las distancias de los puntos a la vez, con el giroscopio, la gravedad y lo que midió el LiDAR.
//!
//! Antes se vuelven a buscar los puntos de cada foto en todas las que ahora caen cerca: al completar una vuelta, los del principio aparecen en las últimas fotos y
//! la cierran, sin tener que reconocer el sitio (la deriva hasta ahí es de pocos centímetros). Ajuste de haces con la distancia desde la foto de alta como única
//! incógnita de cada punto (Civera et al., 2008), que se elimina antes de resolver las poses (Schur).

use super::{Clave, Cuerpo, Lente, Obs, Odometria, Tapa};
use crate::tsdf::{DepthFrame, TsdfVolume};
use glam::{Mat3, Mat4, Quat, Vec2, Vec3};
use rayon::prelude::*;

pub(crate) type V6 = [f64; 6];

/// Lo que dos claves que miran la misma superficie se dicen: matriz y lado derecho de sus doce incógnitas.
struct Pareja {
    i: usize,
    j: usize,
    h: [[f64; 12]; 12],
    b: [f64; 12],
    coste: f64,
}

struct Fila {
    /// Clave que mira y su derivada; clave de alta y la suya; de la distancia; residuo y peso.
    k: usize,
    jk: V6,
    a: usize,
    ja: V6,
    /// De las lentes: f, k1 y k2 de cada una.
    jl: V6,
    jz: f64,
    r: f64,
    w: f64,
}

impl Odometria {
    fn cuerpo(c: &Clave) -> Cuerpo {
        Cuerpo { r: c.r, p: c.p, v: c.v }
    }

    /// Punto en el mundo según su clave de alta, su derivada con la distancia y el ojo.
    fn coloca(&self, i: usize) -> (Vec3, Vec3, Vec3, Mat3) {
        let p = &self.puntos[i];
        let c = &self.claves[p.clave];
        let v = c.vistas.iter().find(|v| v.cam == p.cam).unwrap();
        let (giro, dt) = v.hora(p.q.y);
        let m = self.camara_de(Self::cuerpo(c), p.cam, giro, dt).inverse();
        let dir = m.transform_vector3(self.lente[p.cam].rayo(&p.foto.k, p.q.x, p.q.y)).normalize();
        let ojo = m.w_axis.truncate();
        (ojo + dir * p.z, dir, ojo, Mat3::from_mat4(m))
    }

    pub(super) fn recoloca(&mut self) {
        let n: Vec<_> = (0..self.puntos.len()).into_par_iter().map(|i| self.coloca(i)).collect();
        for (p, (q, _, ojo, ejes)) in self.puntos.iter_mut().zip(n) {
            p.n = ejes * (p.ejes.transpose() * p.n);
            (p.p, p.ojo, p.ejes) = (q, ojo, ejes);
        }
    }

    /// Último ajuste, con todo: corrige todas las poses dadas. Texto con lo hecho.
    pub fn termina(&mut self) -> String {
        if let Some(h) = self.fondo.take() { self.recibe(h.join().ok()) }
        if self.claves.len() < 3 { return "sin fotos clave".into() }
        let mut c = self.copia();
        // Si ya se ha ido ajustando por el camino, falta poco.
        let dicho = c.afina_todo(if self.version > 0 { 2 } else { 3 });
        self.adopta(c);
        dicho
    }

    /// Las claves y los puntos, para ajustarlos aparte. Las imágenes no se copian: se comparten.
    fn copia(&self) -> Self {
        let mut c = Self::nueva(self.lleva[1], self.a);
        (c.claves, c.puntos, c.lente) = (self.claves.clone(), self.puntos.clone(), self.lente);
        c
    }

    /// Lanza un ajuste en segundo plano.
    pub(super) fn ajusta_aparte(&mut self) {
        let mut c = self.copia();
        self.fondo = Some(std::thread::spawn(move || {
            c.afina_todo(2);
            // El modelo del LiDAR, rehecho con las poses nuevas.
            for i in 0..c.claves.len() { c.funde(i) }
            c
        }));
    }

    /// Funde en el modelo la profundidad guardada de una clave.
    fn funde(&mut self, i: usize) {
        let c = &self.claves[i];
        let z: Vec<f32> = c.z.iter().map(|z| *z as f32 * 1e-3).collect();
        let m = Mat4::from_rotation_translation(c.r, c.p);
        self.vol.integrate(&DepthFrame { depth: &z, width: c.zw, height: z.len() / c.zw, stride: c.zw, confidence: None, min_confidence: 0, intrinsics: c.k, cam_to_world: m, color: None });
    }

    pub(super) fn recibe(&mut self, c: Option<Self>) {
        let Some(mut c) = c else { return };
        let vol = std::mem::replace(&mut c.vol, TsdfVolume::new(self.vol.params));
        let n = c.claves.len();
        self.adopta(c);
        self.vol = vol;
        for i in n..self.claves.len() { self.funde(i) }
    }

    pub(super) fn afina_todo(&mut self, rondas: usize) -> String {
        self.recoloca();
        let mut dicho = format!("{} claves, {} puntos", self.claves.len(), self.puntos.len());
        for ronda in 0..rondas {
            let c = self.ajusta(8);
            dicho += &format!(" | {} medidas, error {:.2} → {:.2}", c.0, c.1, c.2);
            if ronda + 1 < rondas && self.a.parches { dicho += &format!(", {} reencuentros", self.reencuentra(if self.a.aparte == 0 && self.poses.is_empty() { 1 } else { 6 })) }
        }
        dicho + &format!(" | lentes {:.4?}", self.lente.map(|l| [l.f, l.k1, l.k2]))
    }

    /// Toma lo ajustado en una copia y lleva con ello todo lo que ha venido después.
    fn adopta(&mut self, c: Self) {
        let n = c.claves.len();
        let mueve: Vec<Mat4> = c.claves.iter().zip(&self.claves).map(|(b, a)| Mat4::from_rotation_translation(b.r, b.p) * Mat4::from_rotation_translation(a.r, a.p).inverse()).collect();
        let Some(ultima) = mueve.last().copied() else { return };
        let (_, giro, _) = ultima.to_scale_rotation_translation();
        let lleva = |r: &mut Quat, p: &mut Vec3, v: &mut Vec3| {
            *r = (giro * *r).normalize();
            *p = ultima.transform_point3(*p);
            *v = giro * *v;
        };
        // Entre dos claves, la corrección pasa poco a poco de una a otra.
        let mut j = 0;
        for i in 0..self.poses.len() {
            while j + 1 < n && self.claves[j + 1].i <= i { j += 1 }
            let k = (j + 1).min(n - 1);
            let (a, b) = (self.claves[j].i, self.claves[k].i);
            let f = if b > a && i > a { ((i - a) as f32 / (b - a) as f32).min(1.0) } else { 0.0 };
            let m = self.poses[i].m;
            let (x, y) = (mueve[j] * m, mueve[k] * m);
            let r = Quat::from_mat4(&x).slerp(Quat::from_mat4(&y), f).normalize();
            self.poses[i].m = Mat4::from_rotation_translation(r, x.w_axis.truncate().lerp(y.w_axis.truncate(), f));
        }
        for (a, b) in self.claves.iter_mut().zip(c.claves) { (a.r, a.p, a.v, a.obs) = (b.r, b.p, b.v, b.obs) }
        for a in &mut self.claves[n..] { lleva(&mut a.r, &mut a.p, &mut a.v) }
        for (a, b) in self.puntos.iter_mut().zip(c.puntos) { a.z = b.z }
        self.lente = c.lente;
        self.recoloca();
        lleva(&mut self.r, &mut self.p, &mut self.v);
        self.version += 1;
    }

    /// Parejas de claves que miran lo mismo, ya sumadas: guardar cada punto eran cientos de MB en una captura larga. Se vuelven a emparejar en cada vuelta: el coste baila un poco.
    fn caras(&self) -> Vec<Pareja> {
        let (s, vale) = self.a.caras;
        if vale <= 0.0 { return vec![] }
        let n = self.claves.len();
        let frente: Vec<(Vec3, Vec3)> = self.claves.iter().map(|c| {
            // Lo que mira: el centro de su nube.
            let m = c.nube.iter().map(|q| q.0).sum::<Vec3>() / c.nube.len().max(1) as f32;
            (c.p + c.r * m, c.r * Vec3::Z)
        }).collect();
        (0..n).into_par_iter().flat_map_iter(|i| {
            let ci = &self.claves[i];
            // Las que ven lo mismo, repartidas en el tiempo: hasta 8, sin las inmediatas.
            let mut c: Vec<usize> = (0..n).filter(|j| i.abs_diff(*j) >= 4 && frente[i].0.distance(frente[*j].0) < 1.0 && frente[i].1.dot(frente[*j].1) > 0.6).collect();
            let paso = c.len().div_ceil(8).max(1);
            c = c.into_iter().skip(i % paso).step_by(paso).collect();
            c.into_iter().filter_map(move |j| {
                let cj = &self.claves[j];
                let (rot, t) = (cj.r.inverse() * ci.r, cj.r.inverse() * (ci.p - cj.p));
                let k = cj.k;
                let mut o = Pareja { i, j, h: [[0.0; 12]; 12], b: [0.0; 12], coste: 0.0 };
                let mut n = 0;
                for (q, m) in &ci.nube {
                    let (x, nx) = (rot * *q + t, rot * *m);
                    let Some((u, v)) = k.project(x) else { continue };
                    let (u, v) = (u.floor(), v.floor());
                    let (w, h) = (cj.zw, cj.z.len() / cj.zw);
                    if u < 2.0 || v < 2.0 || u as usize + 2 >= w || v as usize + 2 >= h { continue }
                    let e = v as usize * w + u as usize;
                    let en = |i: usize| k.unproject((i % w) as f32 + 0.5, (i / w) as f32 + 0.5, cj.z[i] as f32 * 1e-3);
                    let z = [e, e - 2, e + 2, e - 2 * w, e + 2 * w].map(|i| cj.z[i]);
                    let (lo, hi) = (*z.iter().min().unwrap(), *z.iter().max().unwrap());
                    if lo < 200 || (hi - lo) as f32 > 0.08 * lo as f32 { continue }
                    let g = (en(e + 2) - en(e - 2)).cross(en(e + 2 * w) - en(e - 2 * w)).normalize_or_zero();
                    let g = if g.dot(en(e)) > 0.0 { -g } else { g };
                    let d = g.dot(x - en(e));
                    if g.dot(nx) < 0.8 || d.abs() > 0.15 { continue }
                    let gw = cj.r * g;
                    let xw = ci.r * *q;
                    let (a, b) = (xw.cross(gw), -(xw + ci.p - cj.p).cross(gw));
                    let peso = 1.0 / (1.0 + (d / 0.04).powi(2)).powi(2);
                    let f = [a.x, a.y, a.z, gw.x, gw.y, gw.z, b.x, b.y, b.z, -gw.x, -gw.y, -gw.z].map(f64::from);
                    let (d, w) = (d as f64, peso as f64);
                    for u in 0..12 {
                        for v in 0..12 { o.h[u][v] += w * f[u] * f[v] }
                        o.b[u] -= w * f[u] * d;
                    }
                    o.coste += w * d * d;
                    n += 1;
                }
                if n < 60 { return None }
                let k = (vale / n as f32 / (s * s)) as f64;
                o.h.iter_mut().flatten().chain(&mut o.b).for_each(|x| *x *= k);
                o.coste *= k;
                Some(o)
            }).collect::<Vec<_>>()
        }).collect()
    }

    /// Juez entre trayectorias: px que se apartan los puntos con las claves en `poses` (principal, OpenCV → mundo) y la mejor distancia para cada punto.
    /// Medianas con las dos fotos a menos de 2 s, a más de 10 s, y cuántas hay de cada una. Cada punto se mide contra su foto de alta.
    pub fn juzga(&mut self, poses: &dyn Fn(f64) -> Option<Mat4>) -> [(f32, usize); 2] {
        let guarda: Vec<_> = self.claves.iter().map(|c| (c.r, c.p, c.v)).collect();
        let mut hay = vec![false; self.claves.len()];
        for (c, h) in self.claves.iter_mut().zip(&mut hay) {
            let t = self.poses[c.i].t;
            if let (Some(m), Some(a), Some(b)) = (poses(t), poses(t - 0.03), poses(t + 0.03)) {
                (c.r, c.p, c.v) = (Quat::from_mat4(&m), m.w_axis.truncate(), (b.w_axis - a.w_axis).truncate() / 0.06);
                *h = true;
            }
        }
        let mut e: [Vec<f32>; 2] = [vec![], vec![]];
        for (k, c) in self.claves.iter().enumerate().filter(|(k, _)| hay[*k]) {
            for o in &c.obs {
                let p = &self.puntos[o.i];
                if !hay[p.clave] || p.clave == k { continue }
                let (_, dir, ojo, _) = self.coloca(o.i);
                let m = self.camara_de(Self::cuerpo(c), p.cam, o.giro, o.dt);
                let kk = c.vistas.iter().find(|v| v.cam == p.cam).unwrap().pir.k;
                // La distancia que más le convenga, hasta tres errores del LiDAR.
                let mejor = (-30..=30).filter_map(|i| {
                    let q = m.transform_point3(ojo + dir * (p.z0 + i as f32 * 0.1 * p.s_z0));
                    self.lente[p.cam].ve(&kk, q).map(|(x, y)| (Vec2::new(x, y) - o.uv).length())
                }).fold(f32::MAX, f32::min);
                let dt = (self.poses[c.i].t - self.poses[self.claves[p.clave].i].t).abs();
                if dt < 2.0 { e[0].push(mejor) } else if dt > 10.0 { e[1].push(mejor) }
            }
        }
        self.claves.iter_mut().zip(guarda).for_each(|(c, g)| (c.r, c.p, c.v) = g);
        e.map(|mut v| { v.sort_by(f32::total_cmp); (v.get(v.len() / 2).copied().unwrap_or(f32::NAN), v.len()) })
    }

    /// Busca en cada clave los puntos que no se le buscaron en su momento.
    pub(super) fn reencuentra(&mut self, lejos: usize) -> usize {
        self.reencuentra_desde(lejos, 0)
    }

    /// Lo mismo, solo entre las claves nuevas (de `desde` en adelante) y todas las demás.
    pub(super) fn reencuentra_desde(&mut self, lejos: usize, desde: usize) -> usize {
        let yo = &*self;
        let nuevas: Vec<Vec<Obs>> = yo.claves.par_iter().enumerate().map(|(j, c)| {
            let mut ya = vec![false; yo.puntos.len()];
            c.obs.iter().for_each(|o| ya[o.i] = true);
            let vale = |i: usize, p: &super::Punto| p.clave != j && !ya[i] && p.clave.abs_diff(j) >= lejos && (j >= desde || p.clave >= desde);
            let t = Tapa { z: std::borrow::Cow::Borrowed(&c.z), w: c.zw, k: c.k };
            yo.busca(&c.vistas, Self::cuerpo(c), &t, &vale, 120)
        }).collect();
        let n = nuevas.iter().map(Vec::len).sum();
        self.claves.iter_mut().zip(nuevas).for_each(|(c, o)| c.obs.extend(o));
        n
    }

    /// (medidas, error medio antes y después, en desviaciones típicas)
    pub(super) fn ajusta(&mut self, vueltas: usize) -> (usize, f64, f64) {
        let n = self.claves.len();
        let mut por_punto: Vec<Vec<(usize, Obs)>> = vec![vec![]; self.puntos.len()];
        for (k, c) in self.claves.iter().enumerate() {
            for o in &c.obs {
                if self.puntos[o.i].clave != k { por_punto[o.i].push((k, *o)) }
            }
        }
        let usados: Vec<usize> = (0..por_punto.len()).filter(|i| !por_punto[*i].is_empty()).collect();
        let medidas = usados.iter().map(|i| por_punto[*i].len()).sum();
        let ini: Vec<(Quat, Vec3)> = self.claves.iter().map(|c| (c.r, c.p)).collect();
        let (mut lambda, mut antes, mut primero, mut corte_antes) = (1e-4, f64::MAX, 0.0, 0.0);
        let mut guarda: Option<(Vec<(Quat, Vec3)>, Vec<f32>, [Lente; 2])> = None;
        for vuelta in 0..=vueltas {
            let yo = &*self;
            let corte = if vuelta < 3 { 6.0 } else { 3.0 };
            let lentes: [[Lente; 3]; 2] = yo.lente.map(|l| [Lente { f: l.f + 1e-3, ..l }, Lente { k1: l.k1 + 1e-3, ..l }, Lente { k2: l.k2 + 1e-3, ..l }]);
            let trozos: Vec<(usize, Vec<Fila>, f64)> = usados.par_iter().map(|&i| {
                let p = &yo.puntos[i];
                let (x, dir, _, _) = yo.coloca(i);
                let mut coste = 0.0;
                let mut f = vec![];
                // El rayo del alta con cada parámetro de la lente un poco movido.
                let rayos: [Vec3; 3] = {
                    let c = &yo.claves[p.clave];
                    let v = c.vistas.iter().find(|v| v.cam == p.cam).unwrap();
                    let (giro, dt) = v.hora(p.q.y);
                    let m = yo.camara_de(Self::cuerpo(c), p.cam, giro, dt).inverse();
                    std::array::from_fn(|u| m.transform_vector3(lentes[p.cam][u].rayo(&p.foto.k, p.q.x, p.q.y)).normalize())
                };
                for (k, o) in &por_punto[i] {
                    let c = &yo.claves[*k];
                    let v = c.vistas.iter().find(|v| v.cam == p.cam).unwrap();
                    let l = yo.lleva[p.cam].unwrap();
                    let rc = c.r * o.giro;
                    let y = x - (c.p + c.v * o.dt);
                    let q = l.transform_point3(rc.inverse() * y);
                    let Some((ve, du, dv)) = yo.lente[p.cam].ve_y_como(&v.pir.k, q) else { continue };
                    let e = (ve - o.uv) / yo.a.s_px;
                    let c2 = (e.length_squared() / (corte * corte)) as f64;
                    coste += (corte * corte) as f64 * c2 / (1.0 + c2);
                    let w = 1.0 / (1.0 + c2).powi(2);
                    let m = (Mat3::from_mat4(l) * Mat3::from_quat(rc.inverse())).transpose();
                    let s = yo.a.s_px;
                    // La lente cambia dónde se ve y también hacia dónde salió el rayo del alta.
                    let lente: [(Vec2, Vec3); 3] = std::array::from_fn(|u| {
                        const H: f32 = 1e-3;
                        let mas = lentes[p.cam][u];
                        let d = (mas.ve(&v.pir.k, q).map_or(ve, |x| Vec2::new(x.0, x.1)) - ve) / (H * s);
                        (d, (rayos[u] - dir) * (p.z / H))
                    });
                    for (eje, (g, r)) in [(du / s, e.x), (dv / s, e.y)].into_iter().enumerate() {
                        let d = m * g;
                        let (jw, ja) = (d.cross(x - c.p), (x - yo.claves[p.clave].p).cross(d));
                        let mut jl = [0.0; 6];
                        for u in 0..3 { jl[3 * p.cam + u] = (lente[u].0[eje] + d.dot(lente[u].1)) as f64 }
                        f.push(Fila { jl, k: *k, jk: [jw.x, jw.y, jw.z, -d.x, -d.y, -d.z].map(f64::from), a: p.clave, ja: [ja.x, ja.y, ja.z, d.x, d.y, d.z].map(f64::from), jz: d.dot(dir) as f64, r: r as f64, w });
                    }
                }
                coste += ((p.z - p.z0) / p.s_z0).powi(2) as f64;
                (i, f, coste)
            }).collect();
            let mut b_lente = [0f64; 6];
            let mut coste: f64 = trozos.iter().map(|t| t.2).sum();
            // El último bloque son las lentes.
            let nn = 6 * (n + 1);
            let mut h = Bloques::nuevos(n + 1);
            for (u, l) in yo.lente.iter().flat_map(|l| [l.f, l.k1, l.k2]).enumerate() {
                let w = 1.0 / (yo.a.s_lente[u % 3] as f64).powi(2);
                h.en(n, n)[u][u] += w;
                b_lente[u] = -w * l as f64;
                coste += w * (l as f64).powi(2);
            }
            let mut b = vec![0f64; nn];
            b[6 * n..].copy_from_slice(&b_lente);
            let bloque = |h: &mut Bloques, i: usize, j: usize, x: &V6, y: &V6, w: f64| h.suma(i, j, x, y, w);
            // Fijo entre claves: giro, avance (flojo) y gravedad.
            for k in 0..n {
                let c = &yo.claves[k];
                let arriba = c.r * c.g.normalize_or(Vec3::Y);
                for (eje, r) in [(Vec3::X, arriba.x), (Vec3::Z, arriba.z)] {
                    let d = arriba.cross(eje);
                    let (j, w) = ([d.x, d.y, d.z, 0.0, 0.0, 0.0].map(f64::from), 1.0 / (yo.a.s_gravedad as f64).powi(2));
                    bloque(&mut h, k, k, &j, &j, w);
                    (0..6).for_each(|u| b[6 * k + u] -= w * j[u] * r as f64);
                    coste += w * (r as f64).powi(2);
                }
                if k == 0 {
                    for u in 0..6 { h.en(0, 0)[u][u] += 1e10 }
                    continue;
                }
                let a = &yo.claves[k - 1];
                let e = (a.r * c.giro).inverse() * c.r;
                let e = c.r * (if e.w < 0.0 { -e } else { e }).to_scaled_axis();
                // De fuera (`externa`), siempre el de origen: si se partiera del último resultado, tras muchos ajustes seguidos nada lo ataría.
                let d0 = a.r * self.pasos.get(k).map(|p| p.0).unwrap_or_else(|| ini[k - 1].0.inverse() * (ini[k].1 - ini[k - 1].1));
                let ep = c.p - a.p - d0;
                let (wr, wp) = (1.0 / (c.s_giro as f64 + 1e-4).powi(2), 1.0 / ((yo.a.s_paso.0 + yo.pasos.get(k).map_or(0.0, |p| p.1) + yo.a.s_paso.1 * d0.length()) as f64).powi(2));
                for u in 0..3 {
                    let mut j = [0.0; 6];
                    j[u] = 1.0;
                    let mut t = [0.0; 6];
                    t[u + 3] = 1.0;
                    for (j, r, w) in [(j, e[u] as f64, wr), (t, ep[u] as f64, wp)] {
                        let m = j.map(|x| -x);
                        bloque(&mut h, k, k, &j, &j, w);
                        bloque(&mut h, k - 1, k - 1, &m, &m, w);
                        bloque(&mut h, k, k - 1, &j, &m, w);
                        bloque(&mut h, k - 1, k, &m, &j, w);
                        for q in 0..6 {
                            b[6 * k + q] -= w * j[q] * r;
                            b[6 * (k - 1) + q] -= w * m[q] * r;
                        }
                        coste += w * r * r;
                    }
                }
            }
            // Superficie del LiDAR de una clave contra la de otra: punto a plano.
            for c in yo.caras() {
                coste += c.coste;
                for u in 0..6 {
                    for v in 0..6 {
                        h.en(c.i, c.i)[u][v] += c.h[u][v];
                        h.en(c.j, c.j)[u][v] += c.h[u + 6][v + 6];
                        h.en(c.i, c.j)[u][v] += c.h[u][v + 6];
                        h.en(c.j, c.i)[u][v] += c.h[u + 6][v];
                    }
                    b[6 * c.i + u] += c.b[u];
                    b[6 * c.j + u] += c.b[u + 6];
                }
            }
            if vuelta == 0 { primero = coste }
            if corte != corte_antes {
                // El corte de atípicos ha cambiado: los costes no se comparan.
                (antes, corte_antes) = (f64::MAX, corte);
            }
            if coste > 1.002 * antes {
                // Peor: se deshace y se prueba con pasos más cortos.
                if let Some((p, z, l)) = guarda.take() {
                    self.lente = l;
                    self.claves.iter_mut().zip(p).for_each(|(c, p)| (c.r, c.p) = p);
                    self.puntos.iter_mut().zip(z).for_each(|(p, z)| p.z = z);
                }
                lambda *= 100.0;
                if lambda > 1e3 { break }
                continue;
            }
            // Ya no baja: lo que queda es ruido.
            let quieto = vuelta > 4 && antes < f64::MAX && antes - coste < 1e-3 * coste;
            antes = coste;
            lambda = (lambda * 0.1f64).max(1e-6);
            if vuelta == vueltas || quieto { break }
            // Se elimina la distancia de cada punto.
            let mut atras = Vec::with_capacity(trozos.len());
            for (i, f, _) in &trozos {
                let p = &yo.puntos[*i];
                let wz = 1.0 / (p.s_z0 as f64).powi(2);
                let mut hz = wz;
                let mut bz = -wz * (p.z - p.z0) as f64;
                let mut e: Vec<(usize, V6)> = Vec::with_capacity(f.len() / 2 + 1);
                let mut mete = |k: usize, j: &V6, w: f64| {
                    let x = match e.iter().position(|x| x.0 == k) { Some(x) => x, None => { e.push((k, [0.0; 6])); e.len() - 1 } };
                    (0..6).for_each(|u| e[x].1[u] += w * j[u]);
                };
                for l in f {
                    hz += l.w * l.jz * l.jz;
                    bz -= l.w * l.jz * l.r;
                    mete(l.k, &l.jk, l.w * l.jz);
                    mete(l.a, &l.ja, l.w * l.jz);
                    mete(n, &l.jl, l.w * l.jz);
                    let t = [(l.k, &l.jk), (l.a, &l.ja), (n, &l.jl)];
                    for (i, x) in t {
                        for (j, y) in t { bloque(&mut h, i, j, x, y, l.w) }
                    }
                    for u in 0..6 {
                        b[6 * l.k + u] -= l.w * l.jk[u] * l.r;
                        b[6 * l.a + u] -= l.w * l.ja[u] * l.r;
                        b[6 * n + u] -= l.w * l.jl[u] * l.r;
                    }
                }
                for (i, x) in &e {
                    for (j, y) in &e { bloque(&mut h, *i, *j, x, y, -1.0 / hz) }
                    (0..6).for_each(|u| b[6 * i + u] -= x[u] * bz / hz);
                }
                atras.push((*i, hz, bz, e));
            }
            for k in 0..=n { (0..6).for_each(|u| h.en(k, k)[u][u] *= 1.0 + lambda) }
            let x = h.resuelve(&b);
            let z: Vec<(usize, f32)> = atras.iter().map(|(i, hz, bz, e)| {
                let s: f64 = e.iter().map(|(k, y)| (0..6).map(|u| y[u] * x[6 * k + u]).sum::<f64>()).sum();
                (*i, ((bz - s) / hz) as f32)
            }).collect();
            guarda = Some((self.claves.iter().map(|c| (c.r, c.p)).collect(), self.puntos.iter().map(|p| p.z).collect(), self.lente));
            for (l, x) in self.lente.iter_mut().zip(x[6 * n..].chunks_exact(3)) {
                l.f += x[0] as f32;
                l.k1 += x[1] as f32;
                l.k2 += x[2] as f32;
            }
            for (c, x) in self.claves.iter_mut().zip(x.chunks_exact(6)) {
                c.r = (Quat::from_scaled_axis(Vec3::new(x[0] as f32, x[1] as f32, x[2] as f32)) * c.r).normalize();
                c.p += Vec3::new(x[3] as f32, x[4] as f32, x[5] as f32);
            }
            for (i, d) in z {
                let p = &mut self.puntos[i];
                p.z = (p.z + d).clamp(0.5 * p.z, 1.5 * p.z);
            }
        }
        self.recoloca();
        let m = 2.0 * medidas as f64;
        (medidas, (primero / m).sqrt(), (antes / m).sqrt())
    }
}

/// Matriz simétrica de bloques de 6×6 en la que solo se guardan los que hay: dos claves que no comparten puntos no se tocan.
pub(crate) struct Bloques {
    n: usize,
    sitio: Vec<u32>,
    b: Vec<[[f64; 6]; 6]>,
}

impl Bloques {
    pub(crate) fn nuevos(n: usize) -> Self {
        Self { n, sitio: vec![u32::MAX; n * n], b: vec![] }
    }
    pub(crate) fn en(&mut self, i: usize, j: usize) -> &mut [[f64; 6]; 6] {
        let s = &mut self.sitio[i * self.n + j];
        if *s == u32::MAX {
            *s = self.b.len() as u32;
            self.b.push([[0.0; 6]; 6]);
        }
        &mut self.b[*s as usize]
    }
    #[inline]
    pub(crate) fn suma(&mut self, i: usize, j: usize, x: &V6, y: &V6, w: f64) {
        for (f, x) in self.en(i, j).iter_mut().zip(x) {
            let k = w * x;
            for (o, y) in f.iter_mut().zip(y) { *o += k * y }
        }
    }
    /// Gradiente conjugado con los bloques de la diagonal como precondicionador.
    pub(crate) fn resuelve(&self, b: &[f64]) -> Vec<f64> {
        let filas: Vec<Vec<(usize, &[[f64; 6]; 6])>> = (0..self.n).map(|i| {
            (0..self.n).filter_map(|j| self.b.get(self.sitio[i * self.n + j] as usize).map(|b| (j, b))).collect()
        }).collect();
        let inv: Vec<[[f64; 6]; 6]> = (0..self.n).map(|k| self.b.get(self.sitio[k * (self.n + 1)] as usize).map_or([[0.0; 6]; 6], inversa6)).collect();
        let pre = |r: &[f64]| -> Vec<f64> { r.chunks_exact(6).zip(&inv).flat_map(|(r, m)| m.map(|f| f.iter().zip(r).map(|(a, b)| a * b).sum::<f64>())).collect() };
        let dot = |a: &[f64], b: &[f64]| a.iter().zip(b).map(|(a, b)| a * b).sum::<f64>();
        let (mut x, mut r) = (vec![0.0; b.len()], b.to_vec());
        let mut z = pre(&r);
        let mut p = z.clone();
        let mut rz = dot(&r, &z);
        let fin = 1e-9 * rz;
        for _ in 0..400 {
            if !(rz > fin) { break }
            let mut q = vec![0.0; b.len()];
            q.par_chunks_exact_mut(6).zip(&filas).with_min_len(16).for_each(|(q, f)| {
                for (j, m) in f {
                    let p = &p[6 * j..6 * j + 6];
                    for u in 0..6 { q[u] += m[u].iter().zip(p).map(|(a, b)| a * b).sum::<f64>() }
                }
            });
            let a = rz / dot(&p, &q);
            for i in 0..b.len() {
                x[i] += a * p[i];
                r[i] -= a * q[i];
            }
            z = pre(&r);
            let nuevo = dot(&r, &z);
            let be = nuevo / rz;
            rz = nuevo;
            for i in 0..b.len() { p[i] = z[i] + be * p[i] }
        }
        x
    }
}

fn inversa6(a: &[[f64; 6]; 6]) -> [[f64; 6]; 6] {
    let mut o = [[0.0; 6]; 6];
    for k in 0..6 {
        let mut e = [0.0; 6];
        e[k] = 1.0;
        let c = super::resuelve6(*a, e).unwrap_or_else(|| { let mut c = [0.0; 6]; c[k] = 1.0 / a[k][k].max(1e-9); c });
        (0..6).for_each(|i| o[i][k] = c[i]);
    }
    o
}
