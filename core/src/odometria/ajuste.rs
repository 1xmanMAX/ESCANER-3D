//! Ajuste final: todas las fotos clave y las distancias de los puntos a la vez, con el giroscopio, la gravedad y lo que midió el LiDAR.
//!
//! Antes se vuelven a buscar los puntos de cada foto en todas las que ahora caen cerca: al completar una vuelta, los del principio aparecen en las últimas fotos y
//! la cierran, sin tener que reconocer el sitio (la deriva hasta ahí es de pocos centímetros). Ajuste de haces con la distancia desde la foto de alta como única
//! incógnita de cada punto (Civera et al., 2008), que se elimina antes de resolver las poses (Schur).

use super::{Clave, Cuerpo, Obs, Odometria, Tapa};
use glam::{Mat3, Mat4, Quat, Vec2, Vec3};
use rayon::prelude::*;

type V6 = [f64; 6];

struct Fila {
    /// Clave que mira y su derivada; clave de alta y la suya; de la distancia; residuo y peso.
    k: usize,
    jk: V6,
    a: usize,
    ja: V6,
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
        let dir = m.transform_vector3(p.foto.k.unproject(p.q.x, p.q.y, 1.0)).normalize();
        let ojo = m.w_axis.truncate();
        (ojo + dir * p.z, dir, ojo, Mat3::from_mat4(m))
    }

    fn recoloca(&mut self) {
        let n: Vec<_> = (0..self.puntos.len()).into_par_iter().map(|i| self.coloca(i)).collect();
        for (p, (q, _, ojo, ejes)) in self.puntos.iter_mut().zip(n) {
            p.n = ejes * (p.ejes.transpose() * p.n);
            (p.p, p.ojo, p.ejes) = (q, ojo, ejes);
        }
    }

    /// Corrige todas las poses dadas. Texto con lo hecho.
    pub fn termina(&mut self) -> String {
        if self.claves.len() < 3 { return "sin fotos clave".into() }
        let antes: Vec<Mat4> = self.claves.iter().map(|c| Mat4::from_rotation_translation(c.r, c.p)).collect();
        self.recoloca();
        let mut dicho = format!("{} claves, {} puntos", self.claves.len(), self.puntos.len());
        for ronda in 0..3 {
            let t = std::time::Instant::now();
            let c = self.ajusta(if ronda == 0 { 6 } else { 8 });
            eprintln!("ajusta {:?} {:?}", t.elapsed(), c);
            let t = std::time::Instant::now();
            dicho += &format!(" | {} medidas, error {:.2} → {:.2}", c.0, c.1, c.2);
            if ronda < 2 {
                let n = self.reencuentra();
                eprintln!("reencuentra {:?} {n}", t.elapsed());
                dicho += &format!(", {n} reencuentros");
            }
        }
        let ahora: Vec<Mat4> = self.claves.iter().map(|c| Mat4::from_rotation_translation(c.r, c.p)).collect();
        let mueve: Vec<Mat4> = ahora.iter().zip(&antes).map(|(b, a)| *b * a.inverse()).collect();
        // Entre dos claves, la corrección pasa poco a poco de una a otra.
        let mut j = 0;
        for i in 0..self.poses.len() {
            while j + 1 < self.claves.len() && self.claves[j + 1].i <= i { j += 1 }
            let k = (j + 1).min(self.claves.len() - 1);
            let (a, b) = (self.claves[j].i, self.claves[k].i);
            let f = if b > a && i > a { ((i - a) as f32 / (b - a) as f32).min(1.0) } else { 0.0 };
            let m = self.poses[i].m;
            let (x, y) = (mueve[j] * m, mueve[k] * m);
            let r = Quat::from_mat4(&x).slerp(Quat::from_mat4(&y), f).normalize();
            self.poses[i].m = Mat4::from_rotation_translation(r, x.w_axis.truncate().lerp(y.w_axis.truncate(), f));
        }
        self.version += 1;
        dicho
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
                    kk.project(q).map(|(x, y)| (Vec2::new(x, y) - o.uv).length())
                }).fold(f32::MAX, f32::min);
                let dt = (self.poses[c.i].t - self.poses[self.claves[p.clave].i].t).abs();
                if dt < 2.0 { e[0].push(mejor) } else if dt > 10.0 { e[1].push(mejor) }
            }
        }
        self.claves.iter_mut().zip(guarda).for_each(|(c, g)| (c.r, c.p, c.v) = g);
        e.map(|mut v| { v.sort_by(f32::total_cmp); (v.get(v.len() / 2).copied().unwrap_or(f32::NAN), v.len()) })
    }

    /// Busca en cada clave los puntos que no se le buscaron en su momento.
    fn reencuentra(&mut self) -> usize {
        let yo = &*self;
        let nuevas: Vec<Vec<Obs>> = yo.claves.par_iter().enumerate().map(|(j, c)| {
            let mut ya = vec![false; yo.puntos.len()];
            c.obs.iter().for_each(|o| ya[o.i] = true);
            let vale = |i: usize, p: &super::Punto| p.clave != j && !ya[i] && p.clave.abs_diff(j) > 5;
            let t = Tapa { z: std::borrow::Cow::Borrowed(&c.z), w: c.zw, k: c.k };
            yo.busca(&c.vistas, Self::cuerpo(c), &t, &vale, 120)
        }).collect();
        let n = nuevas.iter().map(Vec::len).sum();
        self.claves.iter_mut().zip(nuevas).for_each(|(c, o)| c.obs.extend(o));
        n
    }

    /// (medidas, error medio antes y después, en desviaciones típicas)
    fn ajusta(&mut self, vueltas: usize) -> (usize, f64, f64) {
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
        let (mut lambda, mut antes, mut primero) = (1e-4, f64::MAX, 0.0);
        let mut guarda: Option<(Vec<(Quat, Vec3)>, Vec<f32>)> = None;
        for vuelta in 0..=vueltas {
            let yo = &*self;
            let corte = if vuelta < 3 { 6.0 } else { 3.0 };
            let trozos: Vec<(usize, Vec<Fila>, f64)> = usados.par_iter().map(|&i| {
                let p = &yo.puntos[i];
                let (x, dir, _, _) = yo.coloca(i);
                let mut coste = 0.0;
                let mut f = vec![];
                for (k, o) in &por_punto[i] {
                    let c = &yo.claves[*k];
                    let v = c.vistas.iter().find(|v| v.cam == p.cam).unwrap();
                    let l = yo.lleva[p.cam].unwrap();
                    let rc = c.r * o.giro;
                    let y = x - (c.p + c.v * o.dt);
                    let q = l.transform_point3(rc.inverse() * y);
                    if q.z < 0.05 { continue }
                    let kk = &v.pir.k;
                    let e = (Vec2::new(kk.fx * q.x / q.z + kk.cx, kk.fy * q.y / q.z + kk.cy) - o.uv) / yo.a.s_px;
                    let c2 = (e.length_squared() / (corte * corte)) as f64;
                    coste += (corte * corte) as f64 * c2 / (1.0 + c2);
                    let w = 1.0 / (1.0 + c2).powi(2);
                    let m = (Mat3::from_mat4(l) * Mat3::from_quat(rc.inverse())).transpose();
                    let s = yo.a.s_px;
                    for (g, r) in [(Vec3::new(kk.fx / q.z, 0.0, -kk.fx * q.x / (q.z * q.z)) / s, e.x), (Vec3::new(0.0, kk.fy / q.z, -kk.fy * q.y / (q.z * q.z)) / s, e.y)] {
                        let d = m * g;
                        let (jw, ja) = (d.cross(x - c.p), (x - yo.claves[p.clave].p).cross(d));
                        f.push(Fila { k: *k, jk: [jw.x, jw.y, jw.z, -d.x, -d.y, -d.z].map(f64::from), a: p.clave, ja: [ja.x, ja.y, ja.z, d.x, d.y, d.z].map(f64::from), jz: d.dot(dir) as f64, r: r as f64, w });
                    }
                }
                coste += ((p.z - p.z0) / p.s_z0).powi(2) as f64;
                (i, f, coste)
            }).collect();
            let mut coste: f64 = trozos.iter().map(|t| t.2).sum();
            let nn = 6 * n;
            let mut h = vec![0f64; nn * nn];
            let mut b = vec![0f64; nn];
            let bloque = |h: &mut [f64], i: usize, j: usize, x: &V6, y: &V6, w: f64| {
                for u in 0..6 { for v in 0..6 { h[(6 * i + u) * nn + 6 * j + v] += w * x[u] * y[v] } }
            };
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
                    for u in 0..6 { h[u * nn + u] += 1e10 }
                    continue;
                }
                let a = &yo.claves[k - 1];
                let e = (a.r * c.giro).inverse() * c.r;
                let e = c.r * (if e.w < 0.0 { -e } else { e }).to_scaled_axis();
                let d0 = a.r * (ini[k - 1].0.inverse() * (ini[k].1 - ini[k - 1].1));
                let ep = c.p - a.p - d0;
                let (wr, wp) = (1.0 / (c.s_giro as f64 + 1e-4).powi(2), 1.0 / (0.02 + 0.1 * d0.length() as f64).powi(2));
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
            if vuelta == 0 { primero = coste }
            if coste > antes {
                // Peor: se deshace y se prueba con pasos más cortos.
                if let Some((p, z)) = guarda.take() {
                    self.claves.iter_mut().zip(p).for_each(|(c, p)| (c.r, c.p) = p);
                    self.puntos.iter_mut().zip(z).for_each(|(p, z)| p.z = z);
                }
                lambda *= 100.0;
                antes = f64::MAX;
                if lambda > 1.0 { break }
                continue;
            }
            // El corte de atípicos cambia en la tercera: no se comparan entre sí.
            antes = if vuelta == 2 { f64::MAX } else { coste };
            if vuelta == vueltas { break }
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
                    bloque(&mut h, l.k, l.k, &l.jk, &l.jk, l.w);
                    bloque(&mut h, l.a, l.a, &l.ja, &l.ja, l.w);
                    bloque(&mut h, l.k, l.a, &l.jk, &l.ja, l.w);
                    bloque(&mut h, l.a, l.k, &l.ja, &l.jk, l.w);
                    for u in 0..6 {
                        b[6 * l.k + u] -= l.w * l.jk[u] * l.r;
                        b[6 * l.a + u] -= l.w * l.ja[u] * l.r;
                    }
                }
                for (i, x) in &e {
                    for (j, y) in &e { bloque(&mut h, *i, *j, x, y, -1.0 / hz) }
                    (0..6).for_each(|u| b[6 * i + u] -= x[u] * bz / hz);
                }
                atras.push((*i, hz, bz, e));
            }
            for u in 0..nn { h[u * nn + u] *= 1.0 + lambda }
            let x = gradiente(&h, &b);
            let z: Vec<(usize, f32)> = atras.iter().map(|(i, hz, bz, e)| {
                let s: f64 = e.iter().map(|(k, y)| (0..6).map(|u| y[u] * x[6 * k + u]).sum::<f64>()).sum();
                (*i, ((bz - s) / hz) as f32)
            }).collect();
            guarda = Some((self.claves.iter().map(|c| (c.r, c.p)).collect(), self.puntos.iter().map(|p| p.z).collect()));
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
        (medidas, (primero / m).sqrt(), (if antes < f64::MAX { antes } else { primero } / m).sqrt())
    }
}

/// Gradiente conjugado con los bloques de la diagonal como precondicionador.
fn gradiente(h: &[f64], b: &[f64]) -> Vec<f64> {
    let n = b.len();
    let inv: Vec<[[f64; 6]; 6]> = (0..n / 6).map(|k| inversa6(&std::array::from_fn(|i| std::array::from_fn(|j| h[(6 * k + i) * n + 6 * k + j])))).collect();
    let pre = |r: &[f64]| -> Vec<f64> { r.chunks_exact(6).zip(&inv).flat_map(|(r, m)| m.map(|f| f.iter().zip(r).map(|(a, b)| a * b).sum::<f64>())).collect() };
    let dot = |a: &[f64], b: &[f64]| a.iter().zip(b).map(|(a, b)| a * b).sum::<f64>();
    let (mut x, mut r) = (vec![0.0; n], b.to_vec());
    let mut z = pre(&r);
    let mut p = z.clone();
    let mut rz = dot(&r, &z);
    let fin = 1e-12 * rz;
    for _ in 0..600 {
        if !(rz > fin) { break }
        let q: Vec<f64> = h.par_chunks_exact(n).with_min_len(32).map(|f| dot(f, &p)).collect();
        let a = rz / dot(&p, &q);
        for i in 0..n {
            x[i] += a * p[i];
            r[i] -= a * q[i];
        }
        z = pre(&r);
        let nuevo = dot(&r, &z);
        let be = nuevo / rz;
        rz = nuevo;
        for i in 0..n { p[i] = z[i] + be * p[i] }
    }
    x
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
