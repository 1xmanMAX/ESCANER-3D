//! Corrige un escaneo ya hecho con ARKit: su deriva deja paredes dobles. Con las fotos clave y la profundidad guardada con cada una, el mismo ajuste que la
//! odometría, partiendo de las poses de ARKit; después se vuelve a fundir la profundidad con las corregidas.

use super::{nube, Ajustes, Clave, Fotograma, Odometria, Piramide, Tapa, Vista};
use crate::camera::Intrinsics;
use crate::mesh::Mesh;
use crate::textura_ffi::EscTexturaProgreso;
use crate::tsdf::{DepthFrame, FusionOptions, TsdfParams, TsdfVolume};
use glam::{Mat4, Quat, Vec3};
use rayon::prelude::*;
use std::path::Path;
use std::sync::Arc;

/// Lado mayor al que se miran las fotos.
const LADO: usize = 960;
/// Fotos clave que entran en el ajuste.
const FOTOS: usize = 240;

/// Lado mayor al que se buscan los puntos comunes. Al doble, las cámaras no salen mejor.
const LADO_SIFT: usize = 1000;

/// Puntos SIFT de la foto, en píxeles de una vista de `w` de ancho.
fn busca_sift(j: &crate::textura::Imagen, w: usize) -> crate::colocar::sift::Puntos {
    let v = crate::acabado::vista_de(j, Intrinsics { fx: 1.0, fy: 1.0, cx: 0.0, cy: 0.0 }, Mat4::IDENTITY, LADO_SIFT);
    let mut p = crate::colocar::sift::puntos(&v.gris, v.w, v.h, 5000);
    let e = w as f32 / v.w as f32;
    p.p.iter_mut().for_each(|q| (q.x, q.y, q.escala) = (q.x * e, q.y * e, q.escala * e));
    p
}

/// Cuánto ha de apartarse de 1 la escala deducida para aplicarla en una habitación.
const RUIDO: f32 = 0.02;
/// Diagonal (m) desde la que lo escaneado es una habitación. Medido: cinco objetos sobre su mesa, de 0,6 a 1,6; seis escaneos de habitaciones, de 3,6 a 8,7.
const HABITACION: f32 = 2.5;

/// Fotos que se abren a la vez. Cada una ocupa entera hasta 36 MB (12 Mpx) mientras se reduce.
const LOTE: usize = 4;

/// Lo que se guarda de una foto, ya reducida.
struct Leida {
    v: crate::acabado::Vista,
    pir: Piramide,
    color: crate::textura::Imagen,
    sift: crate::colocar::sift::Puntos,
}

impl Leida {
    fn nueva(j: &crate::textura::Imagen, k: Intrinsics, (w, h): (u32, u32), m: Mat4, pistas: bool) -> Self {
        let v = crate::acabado::vista_de(j, k.scaled(j.w as f32 / w.max(1) as f32, j.h as f32 / h.max(1) as f32), m, LADO);
        Self { pir: Piramide::nueva(&v.gris, v.w, v.h, v.w, v.k), color: menuda(j), sift: if pistas { busca_sift(j, v.w) } else { Default::default() }, v }
    }
}

/// La foto a 360 px como mucho: para el color de los vértices sobra.
fn menuda(j: &crate::textura::Imagen) -> crate::textura::Imagen {
    let p = j.w.max(j.h).div_ceil(360).max(1);
    let (w, h) = (j.w / p, j.h / p);
    let rgb = (0..w * h).flat_map(|i| {
        let (x, y) = (i % w * p, i / w * p);
        std::array::from_fn::<u8, 3, _>(|c| {
            let s: u32 = (0..p * p).map(|q| j.rgb[((y + q / p) * j.w + x + q % p) * 3 + c] as u32).sum();
            (s / (p * p) as u32) as u8
        })
    }).collect();
    crate::textura::Imagen { w, h, rgb }
}

/// Un mapa del LiDAR tal como llegó, con la pose que le dio ARKit.
pub(super) struct Toma {
    t: f64,
    m: Mat4,
    /// En cuartos de milímetro (0 = nada): son miles de mapas. Y por cuánto hay que multiplicarlos.
    z: Vec<u16>,
    e: f32,
    pub(super) c: Vec<u8>,
    w: usize,
    h: usize,
    k: Intrinsics,
}

impl Toma {
    pub(super) fn con(&self, c: Vec<u8>) -> Self {
        Self { t: self.t, m: self.m, z: self.z.clone(), e: self.e, c, w: self.w, h: self.h, k: self.k }
    }
    pub(super) fn nueva(t: f64, m: Mat4, z: &[f32], c: Vec<u8>, (w, h): (usize, usize), k: Intrinsics) -> Self {
        let z = z.iter().map(|z| if z.is_finite() && *z > 0.0 { (z * 4000.0).round().min(65535.0) as u16 } else { 0 }).collect();
        Self { t, m, z, e: 1.0, c, w, h, k }
    }
    /// Metros en el píxel `i`.
    pub(super) fn en(&self, i: usize) -> f32 {
        self.z[i] as f32 * 2.5e-4 * self.e
    }
    pub(super) fn w(&self) -> usize { self.w }
    pub(super) fn h(&self) -> usize { self.h }
    pub(super) fn k(&self) -> Intrinsics { self.k }
    pub(super) fn metros(&self) -> Vec<f32> {
        (0..self.z.len()).map(|i| self.en(i)).collect()
    }
    pub(super) fn funde(&self, v: &mut TsdfVolume, m: Mat4) {
        let z = self.metros();
        v.integrate(&DepthFrame { depth: &z, width: self.w, height: self.h, stride: self.w, confidence: Some((&self.c, self.w)), min_confidence: 0, intrinsics: self.k, cam_to_world: m, color: None });
    }
}

pub struct Escaneo {
    odo: Odometria,
    /// Las de las fotos clave, en su orden.
    prof: Vec<Toma>,
    /// Las demás del escaneo. Vacío: solo se funden las de las fotos.
    resto: Vec<Toma>,
    /// Color de cada foto clave, reducido: lado, alto y RGB. Se mira con la cámara de su vista.
    color: Vec<crate::textura::Imagen>,
    /// Puntos SIFT de cada foto clave, en píxeles de su vista.
    sift: Vec<crate::colocar::sift::Puntos>,
    /// Afinar con puntos SIFT comunes entre todas las fotos. En un objeto rodeado, el error de las cámaras baja de 0,5–1,1 a 0,4–1,0 mm; en una habitación no gana nada.
    /// Apagado en `esc_rehace`: la malla y la densa quedan igual (docs/coordinacion/precision.md, 27 dic).
    pub pistas: bool,
    /// Error de un punto SIFT (px de la vista).
    pub s_pista: f32,
    /// Con las pistas hay medidas de sobra para calibrar la lente: focal, k1 y k2.
    pub s_lente: [f32; 3],
    /// Quitar lo que otras tomas del mismo momento no ven.
    pub contrasta: bool,
    /// Puntos comunes en el último ajuste.
    comunes: usize,
    /// Por cuánto hay que multiplicar la profundidad: el LiDAR del iPhone mide de más, de 0 a unos 5 % según la escena (con verdad exacta, 3,4 % en un puente
    /// de LEGO y 0 en un coche), y ese error por sí solo separa la misma pared vista de cerca y de lejos.
    pub escala: f32,
    /// Tamaño según ARKit entre tamaño según el LiDAR.
    pub factor: f32,
    /// El tamaño, el del LiDAR. En los cuatro objetos de MobileBrick donde se ha podido medir contra la pieza falla un 0,0–0,3 %, y el de las poses un 0,6–2,6; pero solo con la
    /// lente del ajuste. Quien siga usando la focal de ARKit no gana nada, y por eso `esc_rehace` no lo pone.
    pub metro_lidar: bool,
    pub nombres: Vec<String>,
}

impl Escaneo {
    /// ARKit da la focal de cada foto: la lente se mueve poco.
    pub fn ajustes() -> Ajustes {
        Ajustes { aparte: 0, puntos: 200, s_giro: (0.002, 0.01), s_lente: [0.002, 0.01, 0.01], caras: (0.005, 60.0), s_paso: (0.003, 0.01), ..Default::default() }
    }

    /// `pistas`: buscar los puntos comunes entre todas las fotos (`Self::pistas`).
    ///
    /// La carpeta de un escaneo: con la grabación del sensor (`datos-*.escrec`), todo; si no, las fotos clave de dataset/ con su `.lidar`.
    pub fn lee(carpeta: &Path, a: Ajustes, pistas: bool) -> Result<Self, String> {
        let mut e = Self { odo: Odometria::nueva(None, a), prof: vec![], resto: vec![], sift: vec![], pistas, s_pista: 0.5, s_lente: [0.002, 0.01, 0.01], color: vec![], comunes: 0, contrasta: true, escala: 1.0, factor: 1.0, metro_lidar: false, nombres: vec![] };
        let partes: Vec<_> = (1..100).map(|i| carpeta.join(format!("datos-{i}.escrec"))).take_while(|p| p.exists()).collect();
        if partes.is_empty() { e.de_fotos(&carpeta.join("dataset"))? } else { e.de_grabacion(&partes)? }
        if e.prof.len() < 4 { return Err("hacen falta al menos 4 fotos con su profundidad".into()) }
        Ok(e)
    }

    /// images/, sparse/0/ y lidar/<foto>.lidar (f32 en metros y un byte de confianza por píxel, 256×192 o 192×256).
    fn de_fotos(&mut self, dataset: &Path) -> Result<(), String> {
        let fotos = crate::colmap::read_photos(dataset)?;
        // Se abren por lotes, a la vez; se dan de alta una a una y en su orden, que es lo que cuenta para el resultado.
        let pistas = self.pistas;
        for (n, lote) in fotos.chunks(LOTE).enumerate() {
            let leidas: Vec<Result<Option<(Vec<u8>, Leida)>, String>> = lote.par_iter().map(|f| {
                let Ok(b) = std::fs::read(dataset.join("lidar").join(format!("{}.lidar", f.name))) else { return Ok(None) };
                if b.len() != 256 * 192 * 5 { return Ok(None) }
                let j = crate::textura::lee_jpeg(&dataset.join("images").join(&f.name))?;
                Ok(Some((b, Leida::nueva(&j, f.intrinsics, (f.width, f.height), f.cam_to_world, pistas))))
            }).collect();
            for (i, (f, l)) in lote.iter().zip(leidas).enumerate() {
                let Some((b, l)) = l? else { continue };
                let (w, h) = if f.width >= f.height { (256, 192) } else { (192, 256) };
                let z: Vec<f32> = b[..256 * 192 * 4].chunks_exact(4).map(|x| f32::from_le_bytes([x[0], x[1], x[2], x[3]])).collect();
                let k = f.intrinsics.scaled(w as f32 / f.width as f32, h as f32 / f.height as f32);
                self.pon(Toma::nueva((n * LOTE + i) as f64, f.cam_to_world, &z, b[256 * 192 * 4..].to_vec(), (w, h), k), l, 0.0);
                self.nombres.push(f.name.clone());
            }
        }
        Ok(())
    }

    fn de_grabacion(&mut self, partes: &[std::path::PathBuf]) -> Result<(), String> {
        let g = crate::grabacion::Grabacion::abre_partes(partes)?;
        // Si la app dice qué fundió, eso; si no, todo.
        let alguno = g.lidar.iter().any(|l| l.fundido);
        let mut tomas: Vec<Option<Toma>> = g.lidar.into_iter().map(|l| (l.fundido || !alguno).then(|| Toma::nueva(l.t, l.cam_to_world, &l.depth, l.conf, (l.w, l.h), l.k))).collect();
        // Con más, ni la memoria de un teléfono ni el tiempo: repartidas. La profundidad de las que se saltan se funde igual.
        let n = g.fotos.len();
        let fotos: Vec<_> = g.fotos.iter().enumerate().filter(|(i, _)| n <= FOTOS || i * FOTOS / n != (i + 1) * FOTOS / n).map(|f| f.1).collect();
        let pistas = self.pistas;
        for lote in fotos.chunks(LOTE) {
            // Por lotes, como en `de_fotos`.
            let leidas: Vec<Option<Leida>> = lote.par_iter().map(|f| Some(Leida::nueva(&crate::textura::lee_jpeg_bytes(f.jpeg.clone()).ok()?, f.k, (f.w as u32, f.h as u32), f.cam_to_world, pistas))).collect();
            for (f, l) in lote.iter().zip(leidas) {
                // La profundidad más cercana en el tiempo que no sea ya de otra foto. Sin foto que se pueda abrir, no se gasta.
                let Some((i, d)) = tomas.iter().enumerate().filter_map(|(i, t)| Some((i, (t.as_ref()?.t - f.t).abs()))).min_by(|a, b| a.1.total_cmp(&b.1)) else { break };
                let Some(l) = l.filter(|_| d <= 0.25) else { continue };
                let t = tomas[i].take().unwrap();
                let dt = f.t - t.t;
                self.pon(t, l, dt);
            }
        }
        self.resto = tomas.into_iter().flatten().collect();
        Ok(())
    }

    /// Da de alta una foto (con su propia pose de ARKit, `dt` segundos después de su profundidad).
    fn pon(&mut self, toma: Toma, l: Leida, dt: f64) {
        let Leida { v, pir, color, sift } = l;
        let o = &mut self.odo;
        let (r, p) = (Quat::from_mat4(&toma.m).normalize(), toma.m.w_axis.truncate());
        // Para medir, solo lo que el LiDAR da por bueno.
        let firme: Vec<f32> = toma.c.iter().enumerate().map(|(i, c)| if *c >= 2 { toma.en(i) } else { 0.0 }).collect();
        let f = Fotograma { t: toma.t, w: toma.w, h: toma.h, k: toma.k, z: firme, confianza: None, principal: None, ultra: None };
        // Lo que la cámara se movió entre una cosa y otra. El avance va como velocidad; con `dt` 0, no hay.
        let dt = if dt.abs() < 1e-3 { 0.0 } else { dt as f32 };
        let giro = r.inverse() * Quat::from_mat4(&v.cam_a_mundo).normalize();
        let vel = if dt == 0.0 { Vec3::ZERO } else { (v.cam_a_mundo.w_axis.truncate() - p) / dt };
        let vista = Vista { pir: Arc::new(pir), cam: 0, giro, dt, w: Vec3::ZERO, fila: 0.0, alto: v.h as f32 };
        (o.r, o.p, o.v) = (r, p, vel);
        let n = o.claves.len();
        o.alta(std::slice::from_ref(&vista), &f, n);
        let giro = o.claves.last().map_or(r, |c| c.r).inverse() * r;
        let t = Tapa::de(&f);
        let s_giro = o.a.s_giro.0 + o.a.s_giro.1 * giro.angle_between(Quat::IDENTITY);
        o.claves.push(Clave { i: n, r, p, v: vel, g: r.inverse() * Vec3::NEG_Y, giro, s_giro, vistas: vec![vista], z: t.z.into_owned(), zw: t.w, k: t.k, obs: vec![], nube: nube(&f) });
        self.prof.push(toma);
        self.color.push(color);
        self.sift.push(sift);
    }

    /// Las de ARKit, en las fotos clave.
    pub fn antes(&self) -> Vec<Mat4> {
        self.prof.iter().map(|t| t.m).collect()
    }

    /// Texto con lo hecho.
    pub fn corrige(&mut self) -> String {
        self.odo.recoloca();
        // Primero, con parches: rápido y a unos milímetros. Después, ya bien apuntadas, puntos comunes a todas las fotos.
        let mut n = self.odo.reencuentra(1);
        let mut dicho = self.odo.afina_todo(if self.pistas { 2 } else { 3 });
        if self.pistas {
            for radio in [12.0, 5.0] {
                let m = self.une_pistas(radio);
                if m < 30 * self.prof.len() { break }
                n = m;
                self.odo.a.parches = false;
                self.odo.a.s_px = self.s_pista;
                self.odo.a.s_lente = self.s_lente;
                dicho += &format!(" | pistas: {m} miradas de {} puntos | {}", self.odo.puntos.len(), self.odo.afina_todo(1));
            }
        }
        // El ajuste deja las poses del tamaño de la profundidad. El metro es el de ARKit, que mide con el acelerómetro: se le devuelve, y se encoge la
        // profundidad. Con `metro_lidar`, se dejan del tamaño del LiDAR.
        let c = |p: &[Vec3]| p.iter().sum::<Vec3>() / p.len() as f32;
        let (a, b): (Vec<Vec3>, Vec<Vec3>) = self.odo.claves.iter().zip(&self.prof).map(|(c, t)| (c.p, t.m.w_axis.truncate())).unzip();
        let (ca, cb) = (c(&a), c(&b));
        let gira = self.gira();
        let (sab, saa) = a.iter().zip(&b).fold((0.0, 0.0), |(x, y), (a, b)| (x + (gira * (*a - ca)).dot(*b - cb), y + (*a - ca).length_squared()));
        // Con la cámara casi quieta, o con pocas fotos o pocos puntos comunes, no se sabe: se queda en 1, y el tamaño, en el del LiDAR.
        self.comunes = n.max(self.odo.claves.iter().map(|c| c.obs.len()).sum());
        if saa / a.len() as f32 > 0.05 * 0.05 && a.len() >= 8 && self.comunes >= 60 * a.len() { self.factor = (sab / saa).clamp(0.92, 1.03) }
        // En una habitación, menos de un 2 % no se distingue del ruido: todo se queda del tamaño del LiDAR. En un objeto, sí se nota.
        let ruido = (self.factor - 1.0).abs() < RUIDO && self.tamano() > HABITACION;
        if !self.metro_lidar && !ruido { self.escala = self.factor }
        self.encoge(self.escala);
        format!("{n} puntos comunes | {dicho} | profundidad × {:.3} (ARKit / LiDAR {:.3})", self.escala, self.factor)
    }

    /// Tamaño de lo escaneado (m): la diagonal, sin el 5 % de puntos de cada extremo.
    fn tamano(&self) -> f32 {
        let p: Vec<Vec3> = self.prof.iter().zip(&self.odo.claves).flat_map(|(t, c)| c.nube.iter().map(|(p, _)| t.m.transform_point3(*p))).collect();
        if p.is_empty() { return 0.0 }
        let lado = |e: usize| {
            let mut v: Vec<f32> = p.iter().map(|p| p[e]).collect();
            v.sort_unstable_by(f32::total_cmp);
            v[(v.len() - 1) * 95 / 100] - v[(v.len() - 1) * 5 / 100]
        };
        Vec3::new(lado(0), lado(1), lado(2)).length()
    }

    /// Las corregidas, en el marco del escaneo: en conjunto no se mueve ni gira, solo unas fotos respecto a otras.
    pub fn poses(&self) -> Vec<Mat4> {
        let p: Vec<(Quat, Vec3)> = self.odo.claves.iter().map(|c| (c.r, c.p)).collect();
        let n = p.len() as f32;
        let gira = self.gira();
        let (a, b) = p.iter().zip(&self.prof).fold((Vec3::ZERO, Vec3::ZERO), |(a, b), ((_, p), t)| (a + *p / n, b + t.m.w_axis.truncate() / n));
        p.iter().map(|(r, p)| Mat4::from_rotation_translation((gira * *r).normalize(), gira * (*p - a) * self.escala + b)).collect()
    }

    /// Los puntos comunes del ajuste, en el mismo marco que `poses`.
    pub fn puntos(&self) -> Vec<Vec3> {
        let n = self.prof.len() as f32;
        let gira = self.gira();
        let (a, b) = self.odo.claves.iter().zip(&self.prof).fold((Vec3::ZERO, Vec3::ZERO), |(a, b), (c, t)| (a + c.p / n, b + t.m.w_axis.truncate() / n));
        self.odo.puntos.iter().map(|p| gira * (p.p - a) * self.escala + b).collect()
    }

    /// Giro medio de las corregidas a las de ARKit.
    fn gira(&self) -> Quat {
        let q = self.odo.claves.iter().zip(&self.prof).map(|(c, t)| Quat::from_mat4(&t.m) * c.r.inverse()).fold(glam::Vec4::ZERO, |s, q| s + if q.w < 0.0 { -glam::Vec4::from(q) } else { q.into() });
        Quat::from_vec4(q.normalize())
    }

    /// Puntos SIFT de la clave `a` y sus parejas en la `b`: con las poses y la distancia del LiDAR se sabe dónde ha de caer cada uno, y solo se compara con los que hay a menos
    /// de `radio` píxeles. Los dos tienen que elegirse.
    fn parejas(&self, a: usize, b: usize, radio: f32) -> Vec<(u32, u32)> {
        let (sa, sb) = (&self.sift[a], &self.sift[b]);
        if sa.p.len() < 8 || sb.p.len() < 8 { return vec![] }
        let largo = sa.d.len() / sa.p.len();
        let ve = |i: usize| {
            let c = &self.odo.claves[i];
            (self.odo.camara_de(super::Cuerpo { r: c.r, p: c.p, v: c.v }, 0, c.vistas[0].giro, c.vistas[0].dt), c.vistas[0].pir.k, Tapa { z: std::borrow::Cow::Borrowed(&c.z), w: c.zw, k: c.k })
        };
        // El largo de cada descriptor, para no depender de con qué escala se guardan.
        let norma = |p: &crate::colocar::sift::Puntos| -> Vec<f32> { p.d.chunks_exact(largo).map(|d| d.iter().map(|a| (*a as i32 * *a as i32) as f32).sum::<f32>().sqrt().max(1.0)).collect() };
        let (la, lb) = (norma(sa), norma(sb));
        let va_a = |x: usize, y: usize| -> Vec<Option<u32>> {
            let (px, py) = (&self.sift[x], &self.sift[y]);
            let ((mx, kx, tx), (my, ky, _)) = (ve(x), ve(y));
            let m = my * mx.inverse();
            let (nx, ny) = if x == a { (&la, &lb) } else { (&lb, &la) };
            let celda = radio.max(8.0);
            let mut rej = rustc_hash::FxHashMap::<(i32, i32), Vec<u32>>::default();
            for (j, q) in py.p.iter().enumerate() { rej.entry(((q.x / celda) as i32, (q.y / celda) as i32)).or_default().push(j as u32) }
            px.p.iter().enumerate().map(|(i, q)| {
                let rayo = self.odo.lente[0].rayo(&kx, q.x, q.y);
                let z = tx.en(rayo).filter(|z| *z > 0.1)?;
                let c = m.transform_point3(rayo * z);
                let (u, v) = self.odo.lente[0].ve(&ky, c)?;
                let escala = q.escala * z / c.z.max(0.05);
                let d = &px.d[i * largo..][..largo];
                let (mut uno, mut dos) = ((0f32, 0u32), 0f32);
                for cy in ((v - radio) / celda).floor() as i32..=((v + radio) / celda).floor() as i32 {
                    for cx in ((u - radio) / celda).floor() as i32..=((u + radio) / celda).floor() as i32 {
                        for &j in rej.get(&(cx, cy)).map_or(&[][..], |v| v) {
                            let w = py.p[j as usize];
                            if (w.x - u).hypot(w.y - v) > radio || !(0.5..2.0).contains(&(w.escala / escala)) { continue }
                            let s: i32 = d.iter().zip(&py.d[j as usize * largo..][..largo]).map(|(a, b)| *a as i32 * *b as i32).sum();
                            let s = s as f32 / (nx[i] * ny[j as usize]);
                            if s > uno.0 { (dos, uno) = (uno.0, (s, j)) } else if s > dos { dos = s }
                        }
                    }
                }
                let ang = |s: f32| s.min(1.0).acos();
                (ang(uno.0) < 0.7 && ang(uno.0) < 0.85 * ang(dos)).then_some(uno.1)
            }).collect()
        };
        let (ab, ba) = (va_a(a, b), va_a(b, a));
        // Donde una de las dos no tiene distancia, basta con la otra.
        let mut o: Vec<(u32, u32)> = ab.iter().enumerate().filter_map(|(i, j)| j.filter(|j| ba[*j as usize].is_none_or(|k| k == i as u32)).map(|j| (i as u32, j))).collect();
        o.extend(ba.iter().enumerate().filter_map(|(j, i)| i.filter(|i| ab[*i as usize].is_none()).map(|i| (i, j as u32))));
        o
    }

    /// Puntos comunes entre todas las fotos que miran lo mismo; cada uno, una sola incógnita vista desde muchas. Sustituye a los que hubiera. Cuántas miradas ha añadido.
    fn une_pistas(&mut self, radio: f32) -> usize {
        let n = self.prof.len();
        if self.sift.len() != n { return 0 }
        self.odo.puntos.clear();
        self.odo.claves.iter_mut().for_each(|c| c.obs.clear());
        // Qué parte de lo que ve una cae dentro de la otra.
        let mira = |a: usize, b: usize| {
            let (ca, cb) = (&self.odo.claves[a], &self.odo.claves[b]);
            let m = Mat4::from_rotation_translation(cb.r, cb.p).inverse() * Mat4::from_rotation_translation(ca.r, ca.p);
            let (k, w, h) = (cb.vistas[0].pir.k, cb.vistas[0].pir.n[0].w as f32, cb.vistas[0].pir.n[0].h as f32);
            ca.nube.iter().filter(|(p, _)| k.project(m.transform_point3(*p)).is_some_and(|(u, v)| u > 0.0 && v > 0.0 && u < w && v < h)).count() as f32 / ca.nube.len().max(1) as f32
        };
        let cuales: Vec<(usize, usize)> = (0..n).into_par_iter().flat_map_iter(|a| (a + 1..n).filter(move |b| mira(a, *b).max(mira(*b, a)) > 0.2).map(move |b| (a, b))).collect();
        let ks: Vec<Intrinsics> = self.odo.claves.iter().map(|c| c.vistas[0].pir.k).collect();
        let k = |i: usize| ks[i];
        struct Par { a: usize, b: usize, m: Vec<(u32, u32)> }
        let pares: Vec<Par> = cuales.par_iter().map(|&(a, b)| Par { a, b, m: self.parejas(a, b, radio) }).filter(|p| p.m.len() >= 8).collect();
        // Cadenas de parejas: un punto del espacio, una sola vez por foto.
        let mut ini = vec![0usize];
        for p in &self.sift { ini.push(ini.last().unwrap() + p.p.len()) }
        let mut padre: Vec<u32> = (0..*ini.last().unwrap() as u32).collect();
        fn raiz(p: &mut [u32], mut i: u32) -> u32 {
            while p[i as usize] != i {
                p[i as usize] = p[p[i as usize] as usize];
                i = p[i as usize];
            }
            i
        }
        let mut grupo: Vec<Vec<(u32, u32)>> = (0..n).flat_map(|f| (0..self.sift[f].p.len()).map(move |i| vec![(f as u32, i as u32)])).collect();
        let mut orden: Vec<&Par> = pares.iter().collect();
        orden.sort_by_key(|p| std::cmp::Reverse(p.m.len()));
        for p in orden {
            for &(i, j) in &p.m {
                let (a, b) = (raiz(&mut padre, (ini[p.a] + i as usize) as u32), raiz(&mut padre, (ini[p.b] + j as usize) as u32));
                if a == b || grupo[a as usize].iter().any(|x| grupo[b as usize].iter().any(|y| x.0 == y.0)) { continue }
                let (g, c) = if grupo[a as usize].len() >= grupo[b as usize].len() { (a, b) } else { (b, a) };
                let q = std::mem::take(&mut grupo[c as usize]);
                grupo[g as usize].extend(q);
                padre[c as usize] = g;
            }
        }
        let mut miradas = 0;
        for g in grupo.into_iter().filter(|g| g.len() > 1) {
            let px = |(f, i): (u32, u32)| { let q = self.sift[f as usize].p[i as usize]; glam::Vec2::new(q.x, q.y) };
            // Rayos de todas las fotos; el alta, en la que lo ve más de cerca.
            let r: Vec<(Vec3, Vec3)> = g.iter().map(|o| {
                let (c, u) = (&self.odo.claves[o.0 as usize], px(*o));
                let m = self.odo.camara_de(super::Cuerpo { r: c.r, p: c.p, v: c.v }, 0, c.vistas[0].giro, c.vistas[0].dt).inverse();
                (m.w_axis.truncate(), m.transform_vector3(self.odo.lente[0].rayo(&k(o.0 as usize), u.x, u.y)).normalize())
            }).collect();
            let (mut a, mut b) = (glam::DMat3::ZERO, glam::DVec3::ZERO);
            for (o, d) in &r {
                let d = d.as_dvec3();
                let p = glam::DMat3::IDENTITY - glam::DMat3::from_cols(d * d.x, d * d.y, d * d.z);
                a += p;
                b += p * o.as_dvec3();
            }
            let abre = r.iter().flat_map(|x| r.iter().map(move |y| x.1.dot(y.1))).fold(1.0f32, f32::min);
            if a.determinant() < 1e-12 { continue }
            let x = (a.inverse() * b).as_vec3();
            let Some((j, z)) = r.iter().enumerate().map(|(j, (o, d))| (j, (x - *o).dot(*d))).min_by(|a, b| a.1.total_cmp(&b.1)) else { continue };
            let (o, u) = (g[j], px(g[j]));
            let f = o.0 as usize;
            let c = &self.odo.claves[f];
            // La distancia del LiDAR en ese píxel, si es de fiar: a lo largo del rayo.
            let t = Tapa { z: std::borrow::Cow::Borrowed(&c.z), w: c.zw, k: c.k };
            let q = self.odo.lente[0].rayo(&k(f), u.x, u.y);
            let lidar = t.en(q).filter(|z| *z > 0.1).map(|z| z * q.length());
            let (z0, s) = match lidar { Some(l) => (l, 0.02 + 0.01 * l * l), None if abre < 0.9994 && z > 0.1 && z < 8.0 => (z, 0.5 * z), None => continue };
            if lidar.is_none() && !(0.1..8.0).contains(&z) { continue }
            let m = self.odo.camara_de(super::Cuerpo { r: c.r, p: c.p, v: c.v }, 0, c.vistas[0].giro, c.vistas[0].dt).inverse();
            let i = self.odo.puntos.len();
            self.odo.puntos.push(super::Punto {
                p: m.w_axis.truncate() + r[j].1 * z0, n: -r[j].1, cam: 0, clave: f, foto: c.vistas[0].pir.clone(), q: u, ojo: m.w_axis.truncate(), ejes: glam::Mat3::from_mat4(m), z: z0, s_z: s, z0, s_z0: s,
                // Sin parche: solo cuentan sus miradas de aquí.
                bien: 0, mal: 0, viva: false,
            });
            for o in g.iter().filter(|x| **x != o) {
                let (uv, v) = (px(*o), &self.odo.claves[o.0 as usize].vistas[0]);
                let (giro, dt) = (v.giro, v.dt);
                self.odo.claves[o.0 as usize].obs.push(super::Obs { i, v: 0, uv, s: 1.0, giro, dt });
                miradas += 1;
            }
        }
        miradas
    }

    /// Una pose cualquiera del escaneo, a la hora `t`, con la corrección de las dos claves entre las que cae.
    fn corregida(&self, m: Mat4, t: f64, poses: &[Mat4]) -> Mat4 {
        let j = self.prof.partition_point(|p| p.t <= t).clamp(1, poses.len() - 1);
        let (a, b) = (&self.prof[j - 1], &self.prof[j]);
        let f = if b.t > a.t { ((t - a.t) / (b.t - a.t)).clamp(0.0, 1.0) as f32 } else { 0.0 };
        let (x, y) = (poses[j - 1] * a.m.inverse() * m, poses[j] * b.m.inverse() * m);
        Mat4::from_rotation_translation(Quat::from_mat4(&x).slerp(Quat::from_mat4(&y), f).normalize(), x.w_axis.truncate().lerp(y.w_axis.truncate(), f))
    }

    /// `poses`: las de las fotos clave. La malla, sin color.
    pub fn funde(&self, poses: &[Mat4], voxel: f32, objeto: bool) -> Mesh {
        Self::malla(&self.volumen(poses, voxel, objeto))
    }

    pub(super) fn malla(v: &TsdfVolume) -> Mesh {
        crate::edit::remove_loose_parts(&crate::surface_nets::extract_mesh(v, 1.0), 0.0, 200).0
    }

    fn volumen(&self, poses: &[Mat4], voxel: f32, objeto: bool) -> TsdfVolume {
        let mut v = TsdfVolume::new(TsdfParams { voxel_size: voxel, truncation: 4.0 * voxel, min_depth: 0.15, max_depth: 4.0, max_weight: 128.0 });
        v.options = if objeto { FusionOptions::object() } else { FusionOptions::default() };
        let mut todo: Vec<(&Toma, Mat4)> = self.prof.iter().zip(poses.iter().copied()).chain(self.resto.iter().map(|t| (t, self.corregida(t.m, t.t, poses)))).collect();
        todo.sort_by(|a, b| a.0.t.total_cmp(&b.0.t));
        // Con pocos mapas por segundo (solo las fotos clave) no hay con qué contrastar.
        let seguidas = self.contrasta && !self.resto.is_empty();
        for (i, (t, m)) in todo.iter().enumerate() {
            if !seguidas {
                t.funde(&mut v, *m);
                continue;
            }
            let otras: Vec<(&Toma, Mat4)> = [-4i32, -2, -1, 1, 2, 4].iter().filter_map(|d| todo.get(usize::try_from(i as i32 + d).ok()?).copied()).filter(|o| (o.0.t - t.t).abs() < 2.0).collect();
            t.con(super::captura::contrasta(t, m, &otras, false)).funde(&mut v, *m);
        }
        v
    }

    /// Pinta cada vértice con las tres fotos que lo ven más de frente y de cerca; el que no ve ninguna toma el de sus vecinos pintados, y si no hay, gris.
    fn pinta(&self, m: &mut Mesh, poses: &[Mat4]) {
        m.recompute_normals();
        let cam: Vec<(Mat4, Mat4)> = poses.iter().zip(&self.odo.claves).zip(&self.prof).map(|((p, c), t)| {
            // De la profundidad a su foto: lo que midió ARKit entre las dos.
            let v = &c.vistas[0];
            let foto = *p * Mat4::from_rotation_translation(v.giro, Quat::from_mat4(&t.m).inverse() * (c.v * v.dt));
            (foto.inverse(), p.inverse())
        }).collect();
        let mut color: Vec<Option<Vec3>> = m.positions.par_iter().zip(&m.normals).map(|(p, n)| {
            let (p, n) = (Vec3::from(*p), Vec3::from(*n));
            let mut mejor: Vec<(f32, Vec3)> = vec![];
            for (i, (foto, prof)) in cam.iter().enumerate() {
                let t = &self.prof[i];
                let x = prof.transform_point3(p);
                let frente = -(prof.transform_vector3(n)).dot(x.normalize_or_zero());
                if x.z < 0.1 || frente < 0.15 { continue }
                // Tapado por otra cosa.
                let Some((u, v)) = t.k.project(x) else { continue };
                if u >= 0.0 && v >= 0.0 && (u as usize) < t.w && (v as usize) < t.h {
                    let z = t.en(v as usize * t.w + u as usize);
                    if z > 0.0 && z < x.z - 0.03 - 0.02 * x.z { continue }
                }
                let j = &self.color[i];
                let pir = &self.odo.claves[i].vistas[0];
                let e = j.w as f32 / (pir.pir.n[0].w as f32);
                let Some((u, v)) = pir.pir.k.scaled(e, e).project(foto.transform_point3(p)) else { continue };
                if u < 1.0 || v < 1.0 || u as usize + 1 >= j.w || v as usize + 1 >= j.h { continue }
                let q = (v as usize * j.w + u as usize) * 3;
                mejor.push((frente / x.z, Vec3::new(j.rgb[q] as f32, j.rgb[q + 1] as f32, j.rgb[q + 2] as f32)));
            }
            mejor.sort_by(|a, b| b.0.total_cmp(&a.0));
            mejor.truncate(3);
            let w: f32 = mejor.iter().map(|m| m.0).sum();
            (w > 0.0).then(|| mejor.iter().map(|m| m.1 * m.0).sum::<Vec3>() / w)
        }).collect();
        for _ in 0..12 {
            let mut suma: Vec<(Vec3, f32)> = vec![(Vec3::ZERO, 0.0); color.len()];
            for t in m.indices.chunks_exact(3) {
                for (a, b) in [(0, 1), (1, 2), (2, 0), (1, 0), (2, 1), (0, 2)] {
                    if let (None, Some(c)) = (color[t[a] as usize], color[t[b] as usize]) {
                        let s = &mut suma[t[a] as usize];
                        *s = (s.0 + c, s.1 + 1.0);
                    }
                }
            }
            for (c, s) in color.iter_mut().zip(suma) { if s.1 > 0.0 { *c = Some(s.0 / s.1) } }
        }
        m.colors = color.into_iter().map(|c| c.map_or([180; 3], |c| c.to_array().map(|x| x.round() as u8))).collect();
    }

    /// Multiplica toda la profundidad.
    fn encoge(&mut self, e: f32) {
        self.prof.iter_mut().chain(&mut self.resto).for_each(|t| t.e *= e);
        self.odo.claves.iter_mut().for_each(|c| c.nube.iter_mut().for_each(|p| p.0 *= e));
    }

    /// Cuánto casan entre sí las fotos clave con esas poses.
    pub fn casa(&self, poses: &[Mat4]) -> (f32, f32) {
        casa(&self.prof.iter().collect::<Vec<_>>(), &self.odo.claves.iter().map(|c| &c.nube[..]).collect::<Vec<_>>(), poses)
    }
}

/// Cuánto casa la profundidad de unas tomas con la de otras con esas poses: distancia punto a plano (m), mediana y percentil 90 por pareja y punto. No usa el ajuste.
pub(super) fn casa(tomas: &[&Toma], nubes: &[&[(Vec3, Vec3)]], poses: &[Mat4]) -> (f32, f32) {
    let n = poses.len();
    let mut d: Vec<f32> = (0..n).into_par_iter().flat_map_iter(|i| {
        let nube = nubes[i];
        (0..n).filter(move |j| i.abs_diff(*j) > 2).flat_map(move |j| {
            let t = tomas[j];
            let Toma { w, h, k, .. } = t;
            let m = poses[j].inverse() * poses[i];
            nube.iter().filter_map(move |(p, ng)| {
                let x = m.transform_point3(*p);
                let (u, v) = k.project(x)?;
                if u < 3.0 || v < 3.0 || u >= *w as f32 - 3.0 || v >= *h as f32 - 3.0 { return None }
                let e = v as usize * w + u as usize;
                let en = |i: usize| k.unproject((i % w) as f32 + 0.5, (i / w) as f32 + 0.5, t.en(i));
                let g = (en(e + 2) - en(e - 2)).cross(en(e + 2 * w) - en(e - 2 * w)).normalize_or_zero();
                let g = if g.dot(x) > 0.0 { -g } else { g };
                let d = g.dot(x - en(e)).abs();
                (t.en(e) > 0.1 && g.dot(m.transform_vector3(*ng)) > 0.8 && d < 0.2).then_some(d)
            })
        }).collect::<Vec<_>>()
    }).collect();
    if d.is_empty() { return (f32::NAN, f32::NAN) }
    d.sort_by(f32::total_cmp);
    (d[d.len() / 2], d[d.len() * 9 / 10])
}

/// Las de ARKit, antes de corregirlas.
pub const DE_ARKIT: &str = "sparse/0/images_arkit.txt";

/// El volumen fundido, con el formato de tsdf.bin.
pub const VOLUMEN: &str = "tsdf_rehecho.bin";

#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct EscRehaceInforme {
    pub fotos: u32,
    pub fotogramas: u32,
    pub escala: f32,
    pub casa_antes: f32,
    pub casa_despues: f32,
    pub dobles_antes: f32,
    pub dobles_despues: f32,
    pub movidas_mm: f32,
    pub movida_mas_mm: f32,
    pub giro_grados: f32,
    pub giro_mas_grados: f32,
}

/// ¿Es mejor la nueva? Menos superficie doble, o la misma y las fotos casando bastante mejor; y sin perder superficie. Cada una: (cuánto casa, capas).
///
/// Un objeto pequeño que ya casa a 3 mm no se toca, salvo que el LiDAR mida de más: ahí mover las fotos quita tanto como da (medido con cinco objetos de forma
/// conocida: rehacerlos solo ayudó a los dos con la escala mal).
fn mejora(antes: (f32, crate::capas::Capas), despues: (f32, crate::capas::Capas), escala: f32) -> bool {
    let (a, d) = (antes.1, despues.1);
    // Dos paredes que pasan a ser una quitan superficie sin perder nada.
    let sencilla = |c: crate::capas::Capas| c.area * (1.0 - 0.5 * c.dobles);
    let menos = d.dobles < a.dobles - 0.01;
    let hacia_falta = antes.0 > 0.004 || (escala - 1.0).abs() > 0.01;
    let igual = hacia_falta && d.dobles < a.dobles + 0.005 && despues.0 < 0.8 * antes.0;
    (menos || igual) && despues.0 < 1.2 * antes.0 && sencilla(d) > 0.85 * sencilla(a) && d.rugosidad < 1.3 * a.rugosidad + 5e-4
}

/// Pasa la corrección a las fotos del dataset: cada una, con la de la clave más cercana. Deja las de ARKit en images_arkit.txt.
fn corrige_fotos(dataset: &Path, e: &Escaneo, poses: &[Mat4]) -> Result<(), String> {
    let lista = dataset.join("sparse/0/images.txt");
    if !lista.exists() { return Ok(()) }
    // Si ya se corrigió una vez, se parte siempre de las de ARKit.
    if !dataset.join(DE_ARKIT).exists() { std::fs::copy(&lista, dataset.join(DE_ARKIT)).map_err(|e| format!("images_arkit.txt: {e}"))?; }
    let texto = std::fs::read_to_string(dataset.join(DE_ARKIT)).map_err(|e| e.to_string())?;
    let fotos = crate::colmap::read_photos_from(dataset, &texto)?;
    let nuevas: Vec<Mat4> = fotos.iter().map(|f| {
        let lejos = |t: &Toma| (t.m.w_axis - f.cam_to_world.w_axis).length() + 0.3 * Quat::from_mat4(&t.m).angle_between(Quat::from_mat4(&f.cam_to_world));
        let i = (0..poses.len()).min_by(|a, b| lejos(&e.prof[*a]).total_cmp(&lejos(&e.prof[*b]))).unwrap();
        poses[i] * e.prof[i].m.inverse() * f.cam_to_world
    }).collect();
    crate::colmap::escribe_poses(dataset, "sparse/0/images.txt", &fotos.into_iter().map(|f| f.name).collect::<Vec<_>>(), &nuevas)
}

/// # Safety
/// Como dice `odometria.h`.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_rehace(
    carpeta: *const std::ffi::c_char, voxel: f32, objeto: u8, progreso: EscTexturaProgreso, usuario: *mut std::ffi::c_void,
    malla: *mut *mut crate::ffi::EscMesh, informe: *mut EscRehaceInforme, error: *mut std::ffi::c_char, cabe: usize,
) -> i32 {
    let falla = |t: &str| {
        if !error.is_null() && cabe > 0 {
            let n = t.len().min(cabe - 1);
            unsafe { std::ptr::copy_nonoverlapping(t.as_ptr(), error.cast(), n); *error.add(n) = 0 }
        }
        -1
    };
    if carpeta.is_null() || malla.is_null() { return falla("faltan datos") }
    unsafe { *malla = std::ptr::null_mut() };
    let Ok(dir) = unsafe { std::ffi::CStr::from_ptr(carpeta) }.to_str().map(Path::new) else { return falla("ruta no válida") };
    let sigue = |x: f32| progreso.is_none_or(|f| unsafe { f(x, usuario) } != 0);
    if !sigue(0.0) { return 1 }
    let mut e = match Escaneo::lee(dir, Escaneo::ajustes(), false) { Ok(e) => e, Err(t) => return falla(&t) };
    if !sigue(0.3) { return 1 }
    let voxel = if voxel > 0.0 { voxel.clamp(0.002, 0.05) } else { 0.005 };
    let antes = e.antes();
    let a = (e.casa(&antes), crate::capas::mide(&e.funde(&antes, voxel, objeto != 0)));
    if !sigue(0.5) { return 1 }
    e.corrige();
    let poses = e.poses();
    if !sigue(0.7) { return 1 }
    let vol = e.volumen(&poses, voxel, objeto != 0);
    let mut m = Escaneo::malla(&vol);
    let d = (e.casa(&poses), crate::capas::mide(&m));
    let mm: Vec<f32> = antes.iter().zip(&poses).map(|(a, b)| 1000.0 * a.w_axis.truncate().distance(b.w_axis.truncate())).collect();
    let g: Vec<f32> = antes.iter().zip(&poses).map(|(a, b)| Quat::from_mat4(a).normalize().angle_between(Quat::from_mat4(b).normalize()).to_degrees()).collect();
    let (media, mas) = (|v: &[f32]| v.iter().sum::<f32>() / v.len() as f32, |v: &[f32]| v.iter().copied().fold(0.0, f32::max));
    if !informe.is_null() {
        unsafe {
            *informe = EscRehaceInforme {
                fotos: antes.len() as u32, fotogramas: (e.prof.len() + e.resto.len()) as u32, escala: e.escala, casa_antes: a.0.0, casa_despues: d.0.0,
                dobles_antes: a.1.dobles, dobles_despues: d.1.dobles, movidas_mm: media(&mm), movida_mas_mm: mas(&mm), giro_grados: media(&g), giro_mas_grados: mas(&g),
            }
        }
    }
    if m.indices.is_empty() || !mejora((a.0.0, a.1), (d.0.0, d.1), e.escala) { return 2 }
    if !sigue(0.95) { return 1 }
    if let Err(t) = corrige_fotos(&dir.join("dataset"), &e, &poses) { return falla(&t) }
    // Para seguir añadiendo datos desde aquí. Si no se puede, la malla vale igual.
    let _ = std::fs::remove_file(dir.join(VOLUMEN));
    let _ = vol.save(&dir.join(VOLUMEN));
    e.pinta(&mut m, &poses);
    unsafe { *malla = crate::planos::entregar(&m) };
    0
}
