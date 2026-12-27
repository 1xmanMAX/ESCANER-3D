//! Posición de la cámara sin ARKit: giroscopio, profundidad del LiDAR y puntos de las dos cámaras traseras, todo en un mismo sistema por fotograma.
//!
//! Cada fuente pone lo que sabe: el giroscopio, el giro; el LiDAR, la distancia a las superficies ya vistas (como `pose_refine`); los puntos de imagen con
//! profundidad conocida, lo que ante una pared lisa o a lo largo de un pasillo el LiDAR no puede ver. Los puntos se buscan siempre con el parche de la foto en
//! que se dieron de alta, no con el de la anterior, así que mientras algo siga a la vista no hay deriva. La ultra gran angular conserva a la vista lo que el LiDAR
//! midió hace un momento. Ideas de SVO (Forster et al., ICRA 2014), KinectFusion (Newcombe et al., ISMAR 2011) y DVO (Kerl et al., IROS 2013); código propio.

pub(crate) mod ajuste;
pub mod captura;
pub mod escaneo;
pub(crate) mod externa;
mod ffi;
pub mod grabacion;
mod imagen;
#[cfg(test)]
mod pruebas;

use crate::camera::Intrinsics;
use crate::pose_refine::facing_surface;
use crate::tsdf::{weigh, DepthFrame, NearBlock, TsdfParams, TsdfVolume};
use glam::{Mat2, Mat3, Mat4, Quat, Vec2, Vec3};
pub use imagen::Lente;
use imagen::{encaja, Piramide};
use rayon::prelude::*;
use std::collections::VecDeque;
use std::sync::Arc;

/// Una muestra de CMDeviceMotion, en los ejes del teléfono. Giro en rad/s; gravedad y aceleración en g.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Muestra {
    pub t: f64,
    pub giro: Vec3,
    pub gravedad: Vec3,
    pub aceleracion: Vec3,
}

/// De los ejes del teléfono (x derecha, y arriba, z hacia la cara) a los de la cámara trasera sin girar la imagen (x derecha, y abajo, z delante). Comprobado
/// con el giroscopio y la trayectoria de un iPad: menos de 0,03° de diferencia.
fn a_camara(v: Vec3) -> Vec3 {
    Vec3::new(-v.y, -v.x, -v.z)
}

#[derive(Clone)]
pub struct Foto {
    pub t: f64,
    pub w: usize,
    pub h: usize,
    pub k: Intrinsics,
    pub gris: Vec<u8>,
}

/// Profundidad en metros (0 = nada), en los ejes de la principal.
#[derive(Clone)]
pub struct Fotograma {
    pub t: f64,
    pub w: usize,
    pub h: usize,
    pub k: Intrinsics,
    pub z: Vec<f32>,
    pub confianza: Option<Vec<u8>>,
    pub principal: Option<Foto>,
    pub ultra: Option<Foto>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Estado {
    Arrancando = 0,
    Bien = 1,
    Dudosa = 2,
    Perdida = 3,
}

#[derive(Clone, Copy, Debug)]
pub struct Pose {
    pub t: f64,
    /// Principal (ejes OpenCV) → mundo (y arriba).
    pub m: Mat4,
    pub estado: Estado,
    pub apoyo: f32,
}

#[derive(Clone, Copy, Debug)]
pub struct Ajustes {
    pub voxel: f32,
    /// Puntos de imagen por cámara y fotograma.
    pub puntos: usize,
    /// Puntos del LiDAR por fotograma, y a cuántos independientes equivalen (sus errores van juntos).
    pub lidar: usize,
    pub lidar_vale: f32,
    /// Error típico: de un punto en la imagen (px), del LiDAR contra el modelo (m), del avance previsto entre fotogramas (m) y de la gravedad (rad).
    pub s_px: f32,
    pub s_lidar: f32,
    pub s_avance: f32,
    pub s_gravedad: f32,
    /// Del giroscopio: fijo (rad) y por radián girado.
    pub s_giro: (f32, f32),
    /// Lo que tarda el sensor en leer la foto entera (s).
    pub lectura: f32,
    /// Retraso de las fotos respecto a su hora (s).
    pub retraso: f64,
    /// Corregir la distancia de cada punto con lo que se mueve al verlo desde otros sitios.
    pub afina: bool,
    /// Una foto clave cada tanto (m) y cada tanto giro (rad).
    pub clave: (f32, f32),
    /// En el ajuste final: error (m) de una superficie del LiDAR frente a la de otra foto, y a cuántas medidas independientes equivale cada pareja. 0 = no se usan.
    pub caras: (f32, f32),
    /// En el ajuste final, volver a buscar parches entre rondas.
    pub parches: bool,
    /// En el ajuste final, lo que puede fallar el avance ya dado entre dos claves: fijo (m) y por metro.
    pub s_paso: (f32, f32),
    /// Lo que puede apartarse la lente de los intrínsecos: focal, k1 y k2.
    pub s_lente: [f32; 3],
    /// Ajuste en segundo plano cada tantas claves (0 = solo al terminar). `espera`: el resultado llega siempre en la clave siguiente, para que medir sea repetible.
    pub aparte: usize,
    pub espera: bool,
}

/// Foto clave: la que da de alta puntos y entra en el ajuste final.
#[derive(Clone)]
struct Clave {
    /// Índice en `poses`.
    i: usize,
    r: Quat,
    p: Vec3,
    v: Vec3,
    /// Gravedad medida, en los ejes de la cámara.
    g: Vec3,
    /// Giro desde la clave anterior según el giroscopio, y su error (rad).
    giro: Quat,
    s_giro: f32,
    vistas: Vec<Vista>,
    /// Profundidad a la mitad, en mm, para saber qué tapa a qué.
    z: Vec<u16>,
    zw: usize,
    k: Intrinsics,
    obs: Vec<Obs>,
    /// Superficie del LiDAR en los ejes del cuerpo: punto y normal.
    nube: Vec<(Vec3, Vec3)>,
}

/// Dónde está el cuerpo y hacia dónde va.
#[derive(Clone, Copy)]
struct Cuerpo {
    r: Quat,
    p: Vec3,
    v: Vec3,
}

impl Default for Ajustes {
    fn default() -> Self {
        Self { voxel: 0.02, puntos: 120, lidar: 1500, lidar_vale: 60.0, s_px: 1.2, s_lidar: 0.01, s_avance: 0.004, s_gravedad: 0.05, s_giro: (0.0003, 0.003), lectura: 0.0, retraso: 0.0, afina: true, clave: (0.15, 0.15), caras: (0.015, 20.0), parches: true, s_paso: (0.02, 0.1), s_lente: [0.01, 0.05, 0.03], aparte: 40, espera: false }
    }
}

#[derive(Clone)]
struct Punto {
    p: Vec3,
    n: Vec3,
    /// Cámara (0 principal, 1 ultra), foto en la que se dio de alta, sitio en ella y pose de esa cámara.
    cam: usize,
    clave: usize,
    foto: Arc<Piramide>,
    q: Vec2,
    ojo: Vec3,
    /// Ejes de esa cámara en el mundo, por columnas.
    ejes: Mat3,
    z: f32,
    s_z: f32,
    /// Distancia del LiDAR en el alta, y su error.
    z0: f32,
    s_z0: f32,
    bien: u32,
    mal: u32,
    viva: bool,
}

#[derive(Clone)]
struct Vista {
    pir: Arc<Piramide>,
    cam: usize,
    /// Giro y avance del cuerpo desde la hora del fotograma hasta la de esta foto.
    giro: Quat,
    dt: f32,
    /// Velocidad de giro (rad/s) y lo que tarda en leerse un píxel de alto (s): cada fila se hizo a su hora.
    w: Vec3,
    fila: f32,
    alto: f32,
}

impl Vista {
    fn hora(&self, y: f32) -> (Quat, f32) {
        let d = (y - 0.5 * self.alto) * self.fila;
        (self.giro * Quat::from_scaled_axis(self.w * d), self.dt + d)
    }
}

#[derive(Clone, Copy)]
struct Obs {
    i: usize,
    v: usize,
    uv: Vec2,
    s: f32,
    /// Giro y tiempo del cuerpo a la hora de su fila.
    giro: Quat,
    dt: f32,
}

#[derive(Clone, Copy, Debug, Default)]
pub struct Informe {
    pub vistos: usize,
    pub buenos: usize,
    pub solape: f32,
    pub puntos: usize,
}

pub struct Odometria {
    pub a: Ajustes,
    lleva: [Option<Mat4>; 2],
    /// De la principal y de la ultra. Las calibra el ajuste final.
    pub lente: [Lente; 2],
    imu: VecDeque<Muestra>,
    r: Quat,
    p: Vec3,
    v: Vec3,
    t: f64,
    vol: TsdfVolume,
    puntos: Vec<Punto>,
    claves: Vec<Clave>,
    /// Avance desde la clave anterior según otro (ARKit), en los ejes de esa. Vacío: el que hubiera al empezar cada ajuste. Y lo que puede fallar de más
    /// (m), si en medio hubo un salto.
    pasos: Vec<(Vec3, f32)>,
    /// Giro desde la última clave.
    desde: (Quat, f32),
    pub poses: Vec<Pose>,
    pub version: u32,
    pub informe: Informe,
    /// La profundidad de toda la captura, para la malla final.
    rollo: captura::Rollo,
    n: u32,
    /// Segundos seguidos sin apoyo.
    perdida: f32,
    fondo: Option<std::thread::JoinHandle<Self>>,
}

const G: f32 = 9.81;

impl Odometria {
    /// `ultra`: de los ejes de la principal a los de la ultra gran angular, en metros.
    pub fn nueva(ultra: Option<Mat4>, a: Ajustes) -> Self {
        let mut vol = TsdfVolume::new(TsdfParams { voxel_size: a.voxel, truncation: 4.0 * a.voxel, min_depth: 0.15, max_depth: 5.0, max_weight: 200.0 });
        // El modelo tiene que valer desde el primer fotograma que ve algo: `pose_refine` no mira vóxeles con menos de medio punto de peso, y a 2 m uno da 0,2.
        vol.options.confidence_weight = [0.3, 1.0, 10.0];
        Self {
            a, vol, lleva: [Some(Mat4::IDENTITY), ultra], lente: [Lente::default(); 2], imu: VecDeque::new(), r: Quat::IDENTITY, p: Vec3::ZERO, v: Vec3::ZERO, t: f64::NAN,
            puntos: vec![], claves: vec![], pasos: vec![], desde: (Quat::IDENTITY, 0.0), poses: vec![], version: 0, informe: Informe::default(), rollo: Default::default(), n: 0, perdida: 0.0, fondo: None,
        }
    }

    pub fn imu(&mut self, m: Muestra) {
        if self.imu.back().is_some_and(|u| m.t <= u.t) || !(m.giro + m.gravedad + m.aceleracion).is_finite() {
            return;
        }
        self.imu.push_back(m);
        while self.imu.len() > 400 {
            self.imu.pop_front();
        }
    }

    /// Muestra del IMU a esa hora, en los ejes de la cámara. Pasada la última, la última.
    fn imu_en(&self, t: f64) -> Option<(Vec3, Vec3, Vec3)> {
        let i = self.imu.partition_point(|m| m.t <= t);
        let (a, b) = (self.imu.get(i.saturating_sub(1))?, self.imu.get(i).or(self.imu.back())?);
        let f = if b.t > a.t { ((t - a.t) / (b.t - a.t)).clamp(0.0, 1.0) as f32 } else { 0.0 };
        Some((a_camara(a.giro.lerp(b.giro, f)), a_camara(a.gravedad.lerp(b.gravedad, f)), a_camara(a.aceleracion.lerp(b.aceleracion, f))))
    }

    /// Giro del cuerpo de `a` a `b` (puede ir hacia atrás), según el giroscopio.
    fn gira(&self, a: f64, b: f64) -> Quat {
        let n = (((b - a).abs() / 0.005).ceil() as usize).clamp(1, 200);
        let h = (b - a) / n as f64;
        (0..n).fold(Quat::IDENTITY, |q, i| {
            let w = self.imu_en(a + (i as f64 + 0.5) * h).map_or(Vec3::ZERO, |m| m.0);
            (q * Quat::from_scaled_axis(w * h as f32)).normalize()
        })
    }

    pub fn fotograma(&mut self, f: &Fotograma) -> Pose {
        let nada = Pose { t: f.t, m: Mat4::IDENTITY, estado: Estado::Arrancando, apoyo: 0.0 };
        let Some((_, g, _)) = self.imu_en(f.t) else { return nada };
        let primera = self.poses.is_empty();
        if primera && !f.z.iter().any(|z| *z > 0.0) {
            return nada;
        }
        let dt = if primera { 0.0 } else { (f.t - self.t) as f32 };
        if !primera && dt <= 0.0 {
            return *self.poses.last().unwrap();
        }
        let mut avance = Vec3::ZERO;
        let mut giro = 0.0;
        if primera {
            // Y hacia arriba; de frente, −Z, como ARKit.
            let nivel = Quat::from_rotation_arc(g.normalize_or(Vec3::Y), Vec3::NEG_Y);
            let d = nivel * Vec3::Z;
            let d = if d.x.hypot(d.z) > 0.2 { d } else { nivel * Vec3::NEG_Y };
            self.r = Quat::from_rotation_y(std::f32::consts::PI - d.x.atan2(d.z)) * nivel;
        } else {
            let q = self.gira(self.t, f.t);
            giro = 2.0 * q.w.abs().min(1.0).acos();
            self.desde = (self.desde.0 * q, self.desde.1.hypot(self.a.s_giro.0 + self.a.s_giro.1 * giro));
            // Apple da la aceleración con el signo cambiado, como la gravedad que marca en reposo: comprobado con la trayectoria (correlación −0,9).
            let ac = self.r * self.imu_en(0.5 * (self.t + f.t)).map_or(Vec3::ZERO, |m| -m.2 * G);
            avance = self.v * dt + 0.5 * ac * dt * dt;
            self.v += ac * dt;
            self.r = (self.r * q).normalize();
        }
        let previa = (self.r, self.p + avance);
        self.p = previa.1;

        let vistas: Vec<Vista> = [&f.principal, &f.ultra].into_iter().enumerate().filter_map(|(cam, foto)| {
            let foto = foto.as_ref()?;
            self.lleva[cam]?;
            let t = foto.t + self.a.retraso;
            Some(Vista { pir: Arc::new(Piramide::nueva(&foto.gris, foto.w, foto.h, foto.w, foto.k)), cam, giro: self.gira(f.t, t), dt: (t - f.t) as f32, w: self.imu_en(t).map_or(Vec3::ZERO, |m| m.0), fila: self.a.lectura / foto.h as f32, alto: foto.h as f32 })
        }).collect();
        let prof = DepthFrame { depth: &f.z, width: f.w, height: f.h, stride: f.w, confidence: f.confianza.as_deref().map(|c| (c, f.w)), min_confidence: 0, intrinsics: f.k, cam_to_world: Mat4::IDENTITY, color: None };
        let mut estado = Estado::Bien;
        let mut apoyo = 1.0;
        let mut hoy = vec![];
        if !primera {
            let obs = self.busca(&vistas, Cuerpo { r: self.r, p: self.p, v: self.v }, &Tapa::de(f), &|_, _| true, self.a.puntos);
            let bien = self.resuelve(&vistas, &obs, &prof, previa, giro, g, dt);
            let i = self.informe;
            apoyo = (i.buenos as f32 / 40.0 + (i.solape - 0.2).max(0.0)).min(1.0);
            estado = if !bien { Estado::Perdida } else if i.buenos < 15 && i.solape < 0.5 || i.buenos < 6 { Estado::Dudosa } else { Estado::Bien };
            if bien {
                self.perdida = 0.0;
                let v = (self.p - (previa.1 - avance)) / dt.max(1e-3);
                self.v = self.v.lerp(v, 0.6);
                self.apunta(&vistas, &obs);
                hoy = obs;
            } else {
                // Un momento, con el giroscopio y el acelerómetro; después, solo girar.
                self.perdida += dt;
                (self.r, self.p) = previa;
                self.v *= 0.9;
                if self.perdida > 1.0 {
                    self.p -= avance;
                    self.v = Vec3::ZERO;
                }
            }
        }
        self.t = f.t;
        self.n += 1;
        {
            if self.n % 3 == 1 && estado != Estado::Perdida {
                let m = Mat4::from_rotation_translation(self.r, self.p);
                self.vol.integrate(&DepthFrame { cam_to_world: m, ..prof });
            }
            let ya = self.claves.last().map_or(f32::MAX, |c| {
                let lejos = c.p.distance(self.p) / self.a.clave.0 + c.r.angle_between(self.r) / self.a.clave.1;
                // Perdida, cuanto antes: lo nuevo que se vea es lo único a lo que agarrarse.
                if estado == Estado::Perdida { 2.0 } else if self.informe.buenos < 40 { lejos * 4.0 } else { lejos }
            });
            if ya > 1.0 {
                if self.fondo.as_ref().is_some_and(|h| self.a.espera || h.is_finished()) {
                    let c = self.fondo.take().unwrap().join().ok();
                    self.recibe(c);
                }
                let clave = self.claves.len();
                self.alta(&vistas, f, clave);
                let t = Tapa::de(f);
                self.claves.push(Clave { i: self.poses.len(), r: self.r, p: self.p, v: self.v, g, giro: self.desde.0, s_giro: self.desde.1, vistas, z: t.z.into_owned(), zw: t.w, k: t.k, obs: hoy, nube: nube(f) });
                self.desde = (Quat::IDENTITY, 0.0);
                if self.a.aparte > 0 && clave % self.a.aparte == self.a.aparte - 1 && self.fondo.is_none() { self.ajusta_aparte() }
                self.adelgaza();
            }
        }
        self.informe.puntos = self.puntos.len();
        let pose = Pose { t: f.t, m: Mat4::from_rotation_translation(self.r, self.p), estado, apoyo };
        if estado != Estado::Perdida { self.rollo.guarda(self.poses.len(), f) }
        self.poses.push(pose);
        pose
    }

    /// En una captura larga las imágenes no caben: pasadas `IMAGENES` claves, se sueltan las de las más juntas. Lo ya medido con ellas se queda.
    fn adelgaza(&mut self) {
        const IMAGENES: usize = 160;
        let con: Vec<usize> = (0..self.claves.len()).filter(|i| self.claves[*i].vistas.iter().any(|v| !v.pir.n.is_empty())).collect();
        if con.len() <= IMAGENES { return }
        let cerca = |a: usize, b: usize| {
            let (a, b) = (&self.claves[a], &self.claves[b]);
            a.p.distance(b.p) + 0.5 * a.r.angle_between(b.r)
        };
        let Some(j) = (1..con.len() - 40).min_by(|a, b| cerca(con[a - 1], con[a + 1]).total_cmp(&cerca(con[b - 1], con[b + 1]))) else { return };
        let c = con[j];
        for v in &mut self.claves[c].vistas { v.pir = Arc::new(Piramide { k: v.pir.k, n: vec![] }) }
        for p in self.puntos.iter_mut().filter(|p| p.clave == c) {
            p.viva = false;
            if let Some(v) = self.claves[c].vistas.iter().find(|v| v.cam == p.cam) { p.foto = v.pir.clone() }
        }
    }

    /// Mundo → cámara `cam`, con el cuerpo ya girado y movido hasta la hora de la foto.
    fn camara(&self, cam: usize, giro: Quat, dt: f32) -> Mat4 {
        self.camara_de(Cuerpo { r: self.r, p: self.p, v: self.v }, cam, giro, dt)
    }

    fn camara_de(&self, c: Cuerpo, cam: usize, giro: Quat, dt: f32) -> Mat4 {
        self.lleva[cam].unwrap_or(Mat4::IDENTITY) * Mat4::from_rotation_translation(c.r * giro, c.p + c.v * dt).inverse()
    }

    /// Los puntos conocidos, de los que valen, que se ven en estas fotos con el cuerpo en `cuerpo`. Hasta `n` por foto.
    fn busca(&self, vistas: &[Vista], cuerpo: Cuerpo, tapa: &Tapa, vale: &(dyn Fn(usize, &Punto) -> bool + Sync), n: usize) -> Vec<Obs> {
        let mut out = vec![];
        for (iv, v) in vistas.iter().enumerate().filter(|v| !v.1.pir.n.is_empty()) {
            let m = self.camara_de(cuerpo, v.cam, v.giro, v.dt);
            let ojo = m.inverse().w_axis.truncate();
            let alto = v.pir.n[0].h as f32;
            let a_prof = self.lleva[v.cam].unwrap().inverse();
            let mut cand: Vec<(usize, Vec2, f32)> = self.puntos.iter().enumerate().filter_map(|(i, p)| {
                if p.cam != v.cam || !p.viva || !vale(i, p) { return None }
                let c = m.transform_point3(p.p);
                let (x, y) = self.lente[v.cam].ve(&v.pir.k, c).filter(|_| c.z > 0.1)?;
                let uv = Vec2::new(x, y);
                if !v.pir.dentro(uv, 10.0) { return None }
                let (a, b) = ((p.ojo - p.p).normalize(), (ojo - p.p).normalize());
                let (e, cos) = (p.z / c.z, a.dot(b));
                if cos < 0.6 || !(0.4..2.5).contains(&e) || p.n.dot(b) < 0.15 { return None }
                // Tapado por algo que el LiDAR ve ahora.
                let d = a_prof.transform_point3(c);
                if let Some(z) = tapa.en(d) && z > 0.1 && z < d.z * 0.93 - 0.03 { return None }
                Some((i, uv, cos * (p.bien as f32 + 1.0) / (p.bien + p.mal + 1) as f32 * (1.0 + 0.2 * (p.bien.min(10) as f32))))
            }).collect();
            // Repartidos: los mejores de cada celda, por turnos.
            cand.sort_by(|a, b| b.2.total_cmp(&a.2));
            let cw = v.pir.n[0].w as f32 / 8.0;
            let mut lleno = [0usize; 64];
            let mut orden: Vec<(usize, usize)> = cand.iter().enumerate().map(|(j, c)| {
                let k = ((c.1.x / cw) as usize).min(7) + 8 * ((c.1.y / alto * 8.0) as usize).min(7);
                lleno[k] += 1;
                (lleno[k], j)
            }).collect();
            orden.sort_unstable();
            out.par_extend(orden.into_par_iter().take(n * 5 / 4).filter_map(|(_, j)| {
                let i = cand[j].0;
                let p = &self.puntos[i];
                let (giro, dt) = v.hora(cand[j].1.y);
                let m = self.camara_de(cuerpo, v.cam, giro, dt);
                let ve = |q: Vec3| self.lente[v.cam].ve(&v.pir.k, m.transform_point3(q)).map(|(x, y)| Vec2::new(x, y));
                let uv = ve(p.p)?;
                // Un píxel de la foto de alta, sobre el plano del punto, en esta.
                let paso = 4.0 * p.ejes.z_axis.dot(p.p - p.ojo) / p.foto.k.fx;
                let (ex, ey) = (p.ejes.x_axis, p.ejes.y_axis);
                let rayo = |d: Vec3| {
                    let dir = (p.p + d * paso - p.ojo).normalize();
                    let t = p.n.dot(p.p - p.ojo) / p.n.dot(dir);
                    (t.is_finite() && t > 0.0).then_some(p.ojo + dir * t)
                };
                let a = Mat2::from_cols((ve(rayo(ex)?)? - uv) / 4.0, (ve(rayo(ey)?)? - uv) / 4.0);
                let (hay, _) = encaja(&p.foto, p.q, &v.pir, uv, a)?;
                // Lo que puede fallar la distancia del punto, visto desde aquí.
                let z = m.transform_point3(p.p).z.max(0.1);
                let lado = (p.ojo - ojo).cross((p.p - p.ojo).normalize()).length();
                let s = (self.a.s_px.powi(2) + (v.pir.k.fx * p.s_z * lado / (p.z * z)).powi(2)).sqrt();
                Some(Obs { i, v: iv, uv: hay, s, giro, dt })
            }));
        }
        out
    }

    /// Ajusta `r` y `p`. Falso si no hay con qué.
    fn resuelve(&mut self, vistas: &[Vista], obs: &[Obs], prof: &DepthFrame, previa: (Quat, Vec3), giro: f32, g: Vec3, dt: f32) -> bool {
        let (vs, tr) = (self.vol.params.voxel_size, self.vol.params.truncation);
        let px = weigh(prof, 0.0, (0.15, 4.5), &self.vol.options);
        let paso = ((prof.width * prof.height) as f32 / self.a.lidar as f32).sqrt().max(1.0) as usize;
        let nube: Vec<(Vec3, f32)> = (paso / 2..prof.height).step_by(paso).flat_map(|v| (paso / 2..prof.width).step_by(paso).map(move |u| (u, v))).filter_map(|(u, v)| {
            let q = px[v * prof.width + u];
            (q.weight > 0.0).then(|| (prof.intrinsics.unproject(u as f32 + 0.5, v as f32 + 0.5, q.depth), q.weight / (1.0 + q.depth)))
        }).collect();
        let s_giro = self.a.s_giro.0 + self.a.s_giro.1 * giro;
        let s_av = self.a.s_avance * (dt / 0.05).max(0.5);
        let mut buenos = 0;
        let mut solape = 0.0;
        for it in 0..10 {
            let mut h = [[0f64; 6]; 6];
            let mut b = [0f64; 6];
            let mut suma = |j: [f32; 6], r: f32, w: f32| {
                for x in 0..6 {
                    for y in 0..6 { h[x][y] += (w * j[x] * j[y]) as f64 }
                    b[x] -= (w * j[x] * r) as f64;
                }
            };
            // Puntos de imagen.
            let corte = if it < 3 { 6.0 } else { 2.5 };
            buenos = 0;
            for o in obs {
                let v = &vistas[o.v];
                let l = self.lleva[v.cam].unwrap();
                let rc = self.r * o.giro;
                let x = self.puntos[o.i].p - (self.p + self.v * o.dt);
                let c = l.transform_point3(rc.inverse() * x);
                let Some((ve, du, dv)) = self.lente[v.cam].ve_y_como(&v.pir.k, c) else { continue };
                let e = (ve - o.uv) / o.s;
                let q = e.length() / corte;
                if q < 1.0 { buenos += 1 }
                let w = 1.0 / (1.0 + q * q).powi(2);
                let m = Mat3::from_mat4(l) * Mat3::from_quat(rc.inverse());
                for (fila, r) in [(du / o.s, e.x), (dv / o.s, e.y)] {
                    let d = m.transpose() * fila; // derivada respecto a x, en el mundo
                    // x se convierte en x − ω×x − δp.
                    let jw = d.cross(x);
                    suma([jw.x, jw.y, jw.z, -d.x, -d.y, -d.z], r, w);
                }
            }
            // LiDAR contra el modelo.
            let (rot, ojo) = (Mat3::from_quat(self.r), self.p);
            let medidas: Vec<([f32; 6], f32, f32)> = nube.par_chunks(200).flat_map_iter(|c| {
                let mut near = NearBlock::new(&self.vol);
                c.iter().filter_map(move |(q, w)| {
                    let x = rot * *q;
                    let (d, n) = facing_surface(&mut near, x + ojo, -x.normalize_or_zero(), vs, tr)?;
                    let j = x.cross(n);
                    Some(([j.x, j.y, j.z, n.x, n.y, n.z], d, *w))
                }).collect::<Vec<_>>()
            }).collect();
            solape = medidas.len() as f32 / nube.len().max(1) as f32;
            if medidas.len() > 100 {
                let vale = self.a.lidar_vale * solape / medidas.iter().map(|m| m.2).sum::<f32>();
                let nucleo = if it < 3 { 0.05 } else { 0.02 };
                for (j, d, w) in &medidas {
                    let w = w * vale / self.a.s_lidar.powi(2) / (1.0 + (d / nucleo).powi(2)).powi(2);
                    suma(*j, *d, w);
                }
            }
            // Lo previsto: giro, avance y gravedad.
            let dw = (self.r * previa.0.inverse()).to_scaled_axis();
            let dp = self.p - previa.1;
            let arriba = self.r * g.normalize_or(Vec3::Y);
            // `arriba` tendría que ser −Y: ω×arriba.
            for k in 0..3 {
                let mut j = [0.0; 6];
                j[k] = 1.0;
                suma(j, dw[k], 1.0 / s_giro.powi(2));
                let mut j = [0.0; 6];
                j[k + 3] = 1.0;
                suma(j, dp[k], 1.0 / s_av.powi(2));
            }
            for (eje, r) in [(Vec3::X, arriba.x), (Vec3::Z, arriba.z)] {
                let d = arriba.cross(eje);
                suma([d.x, d.y, d.z, 0.0, 0.0, 0.0], r, 1.0 / self.a.s_gravedad.powi(2));
            }
            let Some(x) = resuelve6(h, b) else { return false };
            let (w, d) = (Vec3::new(x[0] as f32, x[1] as f32, x[2] as f32), Vec3::new(x[3] as f32, x[4] as f32, x[5] as f32));
            self.r = (Quat::from_scaled_axis(w) * self.r).normalize();
            self.p += d;
            if it >= 4 && w.length() < 2e-5 && d.length() < 2e-5 { break }
        }
        self.informe = Informe { vistos: obs.len(), buenos, solape, puntos: 0 };
        (buenos >= 6 || solape > 0.3) && self.p.distance(previa.1) < 0.3
    }

    /// Lleva la cuenta de cada punto y afina su distancia.
    fn apunta(&mut self, vistas: &[Vista], obs: &[Obs]) {
        for o in obs {
            let v = &vistas[o.v];
            let m = self.camara(v.cam, o.giro, o.dt);
            let (k, l) = (v.pir.k, self.lente[v.cam]);
            let p = &mut self.puntos[o.i];
            let Some((x, y)) = l.ve(&k, m.transform_point3(p.p)) else { continue };
            let e = o.uv - Vec2::new(x, y);
            if e.length() > 3.0 * o.s {
                p.mal += 1;
                continue;
            }
            p.bien += 1;
            if !self.a.afina { continue }
            let dir = (p.p - p.ojo) / p.z;
            let Some((x2, y2)) = l.ve(&k, m.transform_point3(p.p + dir * 0.01)) else { continue };
            let j = (Vec2::new(x2, y2) - Vec2::new(x, y)) / 0.01; // px por metro
            let jj = j.length_squared();
            // Un solo grado de libertad; el error de la pose cuenta como 1 px más.
            let s2 = self.a.s_px.powi(2) + 1.0;
            let gana = p.s_z.powi(2) * jj / (p.s_z.powi(2) * jj + s2);
            let d = (gana * j.dot(e) / jj.max(1e-6)).clamp(-0.05 * p.z, 0.05 * p.z);
            p.z += d;
            p.p += dir * d;
            p.s_z = (p.s_z.powi(2) * (1.0 - gana)).sqrt().max(0.002);
        }
        self.puntos.iter_mut().for_each(|p| p.viva &= !(p.mal > 3 && p.mal > p.bien));
    }

    /// Puntos nuevos donde faltan, con la distancia del LiDAR.
    fn alta(&mut self, vistas: &[Vista], f: &Fotograma, clave: usize) {
        for v in vistas {
            let m = self.camara(v.cam, v.giro, v.dt);
            let (w, h) = (v.pir.n[0].w, v.pir.n[0].h);
            const C: usize = 32;
            let cols = w.div_ceil(C);
            let mut hay = vec![false; cols * h.div_ceil(C)];
            for p in self.puntos.iter().filter(|p| p.viva && p.cam == v.cam) {
                if let Some((x, y)) = self.lente[v.cam].ve(&v.pir.k, m.transform_point3(p.p)) && x >= 0.0 && y >= 0.0 && x < w as f32 && y < h as f32 {
                    // Lo dado de alta desde muy otro sitio ya no se reconoce.
                    let e = p.z / m.transform_point3(p.p).z.max(0.05);
                    if (0.6..1.7).contains(&e) { hay[y as usize / C * cols + x as usize / C] = true }
                }
            }
            // Distancia vista desde esta cámara: el mapa del LiDAR llevado a una rejilla gruesa, lo más cercano gana.
            let e = 4usize;
            let (rw, rh) = (w / e, h / e);
            let mut rej: Vec<(f32, u32)> = vec![(0.0, 0); rw * rh];
            // Cuerpo a la hora del LiDAR → cámara a la suya.
            let cam = m * Mat4::from_rotation_translation(self.r, self.p);
            for y in 2..f.h - 2 {
                for x in 2..f.w - 2 {
                    let i = y * f.w + x;
                    let z = f.z[i];
                    if !(0.15..5.0).contains(&z) || f.confianza.as_ref().is_some_and(|c| c[i] < 1) { continue }
                    let q = cam.transform_point3(f.k.unproject(x as f32 + 0.5, y as f32 + 0.5, z));
                    let Some((u, t)) = self.lente[v.cam].ve(&v.pir.k, q) else { continue };
                    if u < 0.0 || t < 0.0 { continue }
                    let (u, t) = (u as usize / e, t as usize / e);
                    if u < rw && t < rh {
                        let r = &mut rej[t * rw + u];
                        if r.0 == 0.0 || q.z < r.0 { *r = (q.z, i as u32) }
                    }
                }
            }
            let punto = |i: usize| f.k.unproject((i % f.w) as f32 + 0.5, (i / f.w) as f32 + 0.5, f.z[i]);
            let nuevo = |q: Vec2| -> Option<Punto> {
                let r = rej[(q.y as usize / e).min(rh - 1) * rw + (q.x as usize / e).min(rw - 1)];
                if r.0 == 0.0 { return None }
                let i = r.1 as usize;
                // Ni bordes ni agujeros: ahí la distancia no es la del punto.
                let (mut lo, mut hi) = (f32::MAX, 0f32);
                for dy in 0..5 { for dx in 0..5 {
                    let z = f.z[i + dx + dy * f.w - 2 - 2 * f.w];
                    (lo, hi) = (lo.min(z), hi.max(z));
                } }
                if lo <= 0.1 || hi - lo > 0.08 * lo { return None }
                let n = cam.transform_vector3((punto(i + 2) - punto(i - 2)).cross(punto(i + 2 * f.w) - punto(i - 2 * f.w))).normalize_or_zero();
                let d = self.lente[v.cam].rayo(&v.pir.k, q.x, q.y);
                let n = if n.dot(d) > 0.0 { -n } else { n };
                if -n.dot(d.normalize()) < 0.25 { return None }
                // Donde el rayo del píxel corta el plano de lo medido.
                let c = cam.transform_point3(punto(i));
                let z = n.dot(c) / n.dot(d);
                if !(0.15..5.0).contains(&z) || (z / c.z - 1.0).abs() > 0.05 { return None }
                let (giro, dt) = v.hora(q.y);
                let a_mundo = self.camara(v.cam, giro, dt).inverse();
                let p = a_mundo.transform_point3(d * z);
                let ojo = a_mundo.w_axis.truncate();
                Some(Punto { p, n: a_mundo.transform_vector3(n), cam: v.cam, clave, foto: v.pir.clone(), q, ojo, ejes: Mat3::from_mat4(a_mundo), z: p.distance(ojo), s_z: 0.01 + 0.005 * z * z, z0: p.distance(ojo), s_z0: 0.01 + 0.005 * z * z, bien: 0, mal: 0, viva: true })
            };
            let libre = |q: Vec2| v.pir.dentro(q, 24.0) && !hay[q.y as usize / C * cols + q.x as usize / C] && rej[(q.y as usize / e).min(rh - 1) * rw + (q.x as usize / e).min(rw - 1)].0 > 0.0;
            let mut n: Vec<Punto> = v.pir.esquinas(C, &libre).into_iter().filter_map(nuevo).collect();
            self.puntos.append(&mut n);
        }
    }
}

/// Unos 300 puntos del LiDAR con su normal, lejos de bordes.
fn nube(f: &Fotograma) -> Vec<(Vec3, Vec3)> {
    let paso = ((f.w * f.h) as f32 / 400.0).sqrt() as usize;
    let p = |i: usize| f.k.unproject((i % f.w) as f32 + 0.5, (i / f.w) as f32 + 0.5, f.z[i]);
    (paso / 2 + 4..f.h.saturating_sub(5)).step_by(paso).flat_map(|y| (paso / 2 + 4..f.w.saturating_sub(5)).step_by(paso).map(move |x| y * f.w + x)).filter_map(|i| {
        let v = [i, i - 3, i + 3, i - 3 * f.w, i + 3 * f.w].map(|i| f.z[i]);
        let (lo, hi) = v.iter().fold((f32::MAX, 0f32), |(a, b), z| (a.min(*z), b.max(*z)));
        if lo < 0.2 || hi > 4.0 || hi - lo > 0.08 * lo { return None }
        let n = (p(i + 3) - p(i - 3)).cross(p(i + 3 * f.w) - p(i - 3 * f.w)).normalize_or_zero();
        let q = p(i);
        let n = if n.dot(q) > 0.0 { -n } else { n };
        (n.dot(q) < -0.25 * q.length()).then_some((q, n))
    }).collect()
}

/// Profundidad de una foto a la mitad de tamaño, en mm.
struct Tapa<'a> {
    z: std::borrow::Cow<'a, [u16]>,
    w: usize,
    k: Intrinsics,
}

impl Tapa<'_> {
    fn de(f: &Fotograma) -> Tapa<'static> {
        let (w, h) = (f.w / 2, f.h / 2);
        let z = (0..w * h).map(|i| (f.z[(i / w * 2 + 1) * f.w + i % w * 2 + 1] * 1000.0) as u16).collect();
        Tapa { z: std::borrow::Cow::Owned(z), w, k: f.k.scaled(w as f32 / f.w as f32, h as f32 / f.h as f32) }
    }
    /// Lo medido hacia ese punto (ejes de la principal).
    fn en(&self, p: Vec3) -> Option<f32> {
        let (u, v) = self.k.project(p)?;
        if u < 0.0 || v < 0.0 || u as usize >= self.w { return None }
        self.z.get(v as usize * self.w + u as usize).map(|z| *z as f32 * 1e-3)
    }
}

pub(crate) fn resuelve6(mut a: [[f64; 6]; 6], mut b: [f64; 6]) -> Option<[f64; 6]> {
    for i in 0..6 {
        let p = a[i][i];
        if !(p > 1e-9) { return None }
        for j in i + 1..6 {
            let f = a[j][i] / p;
            for k in i..6 { a[j][k] -= f * a[i][k] }
            b[j] -= f * b[i];
        }
    }
    for i in (0..6).rev() {
        b[i] = (b[i] - (i + 1..6).map(|k| a[i][k] * b[k]).sum::<f64>()) / a[i][i];
    }
    b.iter().all(|x| x.is_finite()).then_some(b)
}
