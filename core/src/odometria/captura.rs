//! De una captura sin ARKit a una malla: se guarda la profundidad según llega y, al terminar, se funde con las poses ya ajustadas.

use super::escaneo::{casa, EscRehaceInforme, Escaneo, Toma};
use super::{nube, Fotograma, Odometria};
use crate::camera::Intrinsics;
use crate::mesh::Mesh;
use crate::textura_ffi::EscTexturaProgreso;
use crate::tsdf::{FusionOptions, TsdfParams, TsdfVolume};
use glam::{Mat4, Vec3};

/// Mapas de profundidad comprimidos sin pérdida (al cuarto de milímetro): unos 60 kB cada uno.
pub struct Rollo {
    mapas: Vec<Guardado>,
    bytes: usize,
    /// Segundos entre uno y otro. Se dobla cada vez que se llena.
    cada: f64,
    tope: usize,
}

struct Guardado {
    /// Índice en `poses`.
    i: usize,
    t: f64,
    w: usize,
    h: usize,
    k: Intrinsics,
    z: Vec<u8>,
}

impl Default for Rollo {
    fn default() -> Self {
        Self { mapas: vec![], bytes: 0, cada: 0.19, tope: 120 << 20 }
    }
}

impl Rollo {
    pub(super) fn guarda(&mut self, i: usize, f: &Fotograma) {
        if self.mapas.last().is_some_and(|m| f.t - m.t < self.cada) || !f.z.iter().any(|z| *z > 0.0) { return }
        let z = aprieta(&f.z, f.confianza.as_deref(), f.w);
        self.bytes += z.len();
        self.mapas.push(Guardado { i, t: f.t, w: f.w, h: f.h, k: f.k, z });
        if self.bytes > self.tope {
            // Lleno: uno de cada dos, y desde ahora a la mitad de ritmo. Se pierde densidad, no recorrido.
            let mut par = false;
            self.mapas.retain(|_| { par = !par; par });
            self.bytes = self.mapas.iter().map(|m| m.z.len()).sum();
            self.cada *= 2.0;
        }
    }
}

/// Diferencias con el píxel de la izquierda, octetos bajos y altos aparte, y deflate. Lo de confianza baja se tira.
pub(crate) fn aprieta(z: &[f32], c: Option<&[u8]>, w: usize) -> Vec<u8> {
    let q: Vec<u16> = z.iter().enumerate().map(|(i, z)| if *z > 0.0 && c.is_none_or(|c| c[i] >= 1) { (z * 4000.0).round().min(65535.0) as u16 } else { 0 }).collect();
    let d: Vec<u16> = (0..q.len()).map(|i| if i % w == 0 { q[i] } else { q[i].wrapping_sub(q[i - 1]) }).map(|d| (d << 1) ^ (((d as i16) >> 15) as u16)).collect();
    miniz_oxide::deflate::compress_to_vec(&d.iter().map(|d| *d as u8).chain(d.iter().map(|d| (d >> 8) as u8)).collect::<Vec<_>>(), 2)
}

/// AVFoundation no da el mapa de confianza que sí da ARKit: se deduce. 0 = no vale: bordes entre lo cercano y lo lejano (ahí el LiDAR inventa puntos a medio camino),
/// superficies vistas casi de canto y alrededor de los agujeros; 1 = lejos, a más de 3,5 m; 2 = bien.
fn confianza(z: &[f32], w: usize, h: usize, k: &Intrinsics) -> Vec<u8> {
    use rayon::prelude::*;
    let p = |i: usize| k.unproject((i % w) as f32 + 0.5, (i / w) as f32 + 0.5, z[i]);
    (0..w * h).into_par_iter().map(|i| {
        let (x, y) = (i % w, i / w);
        if x < 2 || y < 2 || x + 2 >= w || y + 2 >= h || z[i] <= 0.0 { return 0 }
        let n = (p(i + 2) - p(i - 2)).cross(p(i + 2 * w) - p(i - 2 * w)).normalize_or_zero();
        let q = p(i);
        // Una superficie inclinada también cambia de distancia: se mira cuánto se aparta del plano, no el salto.
        let suelto = [i - 2, i + 2, i - 2 * w, i + 2 * w, i - 2 * w - 2, i + 2 * w + 2].into_iter().any(|j| z[j] <= 0.0 || n.dot(p(j) - q).abs() > 0.012 + 0.006 * z[i]);
        if suelto || n.dot(q).abs() < 0.17 * q.length() { 0 } else if z[i] > 3.5 { 1 } else { 2 }
    }).collect()
}

/// Se queda con lo que otras tomas de menos de un segundo antes o después también ven ahí. Un reflejo, un cristal o un punto a medio camino entre dos cosas cambian de sitio
/// al moverse; una pared, no. `exige`: además, desconfiar de lo que varias miran y no confirman (para cuando el sensor no dice de qué se fía).
pub(super) fn contrasta(t: &Toma, m: &Mat4, otras: &[(&Toma, Mat4)], exige: bool) -> Vec<u8> {
    use rayon::prelude::*;
    let (w, k) = (t.w(), t.k());
    let van: Vec<(&Toma, Mat4)> = otras.iter().map(|o| (o.0, o.1.inverse() * *m)).collect();
    t.c.par_iter().enumerate().map(|(i, c)| {
        if *c == 0 { return 0 }
        let z = t.en(i);
        let p = k.unproject((i % w) as f32 + 0.5, (i / w) as f32 + 0.5, z);
        let (mut si, mut no, mut miran) = (0, 0, 0);
        for (o, a) in &van {
            let q = a.transform_point3(p);
            let Some((u, v)) = o.k().project(q) else { continue };
            if u < 0.0 || v < 0.0 || u as usize >= o.w() || v as usize >= o.h() { continue }
            let d = o.en(v as usize * o.w() + u as usize);
            if d <= 0.0 { continue }
            miran += 1;
            let e = 0.012 + 0.012 * q.z;
            // Que haya otra cosa delante no dice nada; ver a través, sí.
            if (d - q.z).abs() < e { si += 1 } else if d > q.z { no += 1 }
        }
        // Que nadie más lo haya visto no es prueba en contra: se queda como estaba.
        if no >= 2 && no >= si { 0 } else if no > si || (exige && miran >= 3 && si < 2) { 1.min(*c) } else { *c }
    }).collect()
}

pub(crate) fn suelta(b: &[u8], w: usize, h: usize) -> Option<Vec<f32>> {
    let b = miniz_oxide::inflate::decompress_to_vec_with_limit(b, 2 * w * h).ok()?;
    if b.len() != 2 * w * h { return None }
    let mut a = 0u16;
    Some((0..w * h).map(|i| {
        let d = b[i] as u16 | (b[w * h + i] as u16) << 8;
        let d = (d >> 1) ^ (d & 1).wrapping_neg();
        a = if i % w == 0 { d } else { a.wrapping_add(d) };
        a as f32 * 2.5e-4
    }).collect())
}

impl Odometria {
    fn toma(&self, g: &Guardado) -> Option<Toma> {
        let z = suelta(&g.z, g.w, g.h)?;
        let c = confianza(&z, g.w, g.h, &g.k);
        Some(Toma::nueva(g.t, self.poses[g.i].m, &z, c, (g.w, g.h), g.k))
    }

    /// Añade un mapa con una pose ya sabida, sin seguimiento. Para repetir solo la malla.
    pub fn pon_mapa(&mut self, f: &Fotograma, m: Mat4) {
        self.rollo.guarda(self.poses.len(), f);
        self.poses.push(super::Pose { t: f.t, m, estado: super::Estado::Bien, apoyo: 1.0 });
    }

    /// Mapas guardados y lo que ocupan.
    pub fn rollo(&self) -> (usize, usize) {
        (self.rollo.mapas.len(), self.rollo.bytes)
    }

    /// La malla de toda la captura con las poses de ahora, y cuánto casan entre sí 60 mapas repartidos (m). `None` si se cancela o no hay nada.
    pub fn funde_todo(&self, voxel: f32, objeto: bool, sigue: &dyn Fn(f32) -> bool) -> Option<(Mesh, f32)> {
        let mut v = TsdfVolume::new(TsdfParams { voxel_size: voxel, truncation: 4.0 * voxel, min_depth: 0.15, max_depth: 4.0, max_weight: 128.0 });
        v.options = if objeto { FusionOptions::object() } else { FusionOptions::default() };
        let n = self.rollo.mapas.len();
        let mut muestra = vec![];
        // Ventana de mapas alrededor del que toca, para contrastarlo con ellos.
        const LADOS: usize = 4;
        let mut cerca: std::collections::VecDeque<Option<(Toma, Mat4)>> = (0..LADOS).map(|_| None).collect();
        let abre = |j: usize| self.rollo.mapas.get(j).and_then(|g| Some((self.toma(g)?, self.poses[g.i].m)));
        (0..=LADOS).for_each(|j| cerca.push_back(abre(j)));
        for (j, g) in self.rollo.mapas.iter().enumerate() {
            if j % 8 == 0 && !sigue(j as f32 / n as f32) { return None }
            if j > 0 {
                cerca.pop_front();
                cerca.push_back(abre(j + LADOS));
            }
            let Some((t, m)) = &cerca[LADOS] else { continue };
            let c = contrasta(t, m, &[0, 2, 3, 5, 6, 8].iter().filter_map(|i| cerca[*i].as_ref().map(|x| (&x.0, x.1))).collect::<Vec<_>>(), true);
            let t = t.con(c);
            t.funde(&mut v, self.poses[g.i].m);
            if j % n.div_ceil(60) == 0 { muestra.push((t, self.poses[g.i].m)) }
        }
        let nubes: Vec<Vec<(Vec3, Vec3)>> = muestra.iter().map(|(t, _)| {
            nube(&Fotograma { t: 0.0, w: t.w(), h: t.h(), k: t.k(), z: t.metros(), confianza: None, principal: None, ultra: None })
        }).collect();
        let c = casa(&muestra.iter().map(|m| &m.0).collect::<Vec<_>>(), &nubes.iter().map(|n| &n[..]).collect::<Vec<_>>(), &muestra.iter().map(|m| m.1).collect::<Vec<Mat4>>());
        let m = Escaneo::malla(&v);
        (!m.indices.is_empty()).then_some((m, c.0))
    }

    /// Lo escaneado hasta ahora, basto (vóxel del seguimiento, 2 cm), con las correcciones ya hechas.
    pub fn vista(&self) -> Mesh {
        // Con un par de miradas: lo visto una sola vez de lejos es sobre todo ruido.
        crate::surface_nets::extract_mesh(&self.vol, 6.0)
    }

    /// Antes de la malla final: ni las fotos ni el modelo del seguimiento hacen falta ya. Después no se puede seguir la captura.
    /// Devuelve el vóxel más fino que cabe: 5 mm para 25 m², 1 cm para 100.
    fn despeja(&mut self) -> f32 {
        let m = self.vista();
        let area: f32 = m.indices.chunks_exact(3).map(|t| {
            let [a, b, c] = [0, 1, 2].map(|i| Vec3::from(m.positions[t[i] as usize]));
            (b - a).cross(c - a).length() * 0.5
        }).sum();
        for v in self.claves.iter_mut().flat_map(|c| &mut c.vistas) { v.pir = std::sync::Arc::new(super::Piramide { k: v.pir.k, n: vec![] }) }
        self.puntos.clear();
        self.claves.iter_mut().for_each(|c| c.obs.clear());
        self.vol = TsdfVolume::new(self.vol.params);
        area.sqrt() * 1e-3
    }
}

/// # Safety
/// Como dice `odometria.h`.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_odo_malla(o: *const super::ffi::EscOdometria) -> *mut crate::ffi::EscMesh {
    let Some(o) = (unsafe { o.as_ref() }) else { return std::ptr::null_mut() };
    let mut m = o.o.vista();
    if m.indices.is_empty() { return std::ptr::null_mut() }
    m.colors.resize(m.positions.len(), [180; 3]);
    crate::planos::entregar(&m)
}

/// # Safety
/// Como dice `odometria.h`.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_odo_funde(
    o: *mut super::ffi::EscOdometria, voxel: f32, objeto: u8, progreso: EscTexturaProgreso, usuario: *mut std::ffi::c_void,
    malla: *mut *mut crate::ffi::EscMesh, informe: *mut EscRehaceInforme, error: *mut std::ffi::c_char, cabe: usize,
) -> i32 {
    let falla = |t: &str| {
        if !error.is_null() && cabe > 0 {
            let n = t.len().min(cabe - 1);
            unsafe { std::ptr::copy_nonoverlapping(t.as_ptr(), error.cast(), n); *error.add(n) = 0 }
        }
        -1
    };
    let Some(o) = (unsafe { o.as_mut() }) else { return falla("faltan datos") };
    if malla.is_null() { return falla("faltan datos") }
    unsafe { *malla = std::ptr::null_mut() };
    let sigue = |x: f32| progreso.is_none_or(|f| unsafe { f(x, usuario) } != 0);
    if o.o.rollo.mapas.len() < 4 { return falla("no hay bastante profundidad guardada") }
    if !sigue(0.0) { return 1 }
    let antes: Vec<Mat4> = o.o.poses.iter().map(|p| p.m).collect();
    o.o.termina();
    let voxel = if voxel > 0.0 { voxel.clamp(0.002, 0.05) } else { 0.007 }.max(o.o.despeja());
    let Some((mut m, c)) = o.o.funde_todo(voxel, objeto != 0, &|x| sigue(0.4 + 0.5 * x)) else { return if sigue(0.9) { falla("no ha salido ninguna superficie") } else { 1 } };
    if !informe.is_null() {
        let mm: Vec<f32> = antes.iter().zip(&o.o.poses).map(|(a, b)| 1000.0 * a.w_axis.distance(b.m.w_axis)).collect();
        let i = EscRehaceInforme {
            fotos: o.o.claves.len() as u32, fotogramas: o.o.rollo.mapas.len() as u32, escala: 1.0, casa_despues: c, dobles_despues: crate::capas::mide(&m).dobles,
            movidas_mm: mm.iter().sum::<f32>() / mm.len() as f32, movida_mas_mm: mm.iter().copied().fold(0.0, f32::max), ..Default::default()
        };
        unsafe { *informe = i }
    }
    m.colors.resize(m.positions.len(), [180; 3]);
    unsafe { *malla = crate::planos::entregar(&m) };
    0
}

#[cfg(test)]
mod tests {
    use super::*;

    fn foto(t: f64) -> Fotograma {
        let z = (0..320 * 240).map(|i| if i % 97 == 0 { 0.0 } else { 1.5 + 0.3 * ((i % 320) as f32 * 0.02).sin() + 0.002 * ((i * 7919) as f32).sin() }).collect();
        Fotograma { t, w: 320, h: 240, k: Intrinsics { fx: 200.0, fy: 200.0, cx: 160.0, cy: 120.0 }, z, confianza: None, principal: None, ultra: None }
    }

    #[test]
    fn la_profundidad_se_guarda_sin_perder_nada() {
        let f = foto(0.0);
        let b = aprieta(&f.z, None, f.w);
        assert!(b.len() < 320 * 240, "{} bytes", b.len());
        assert!(suelta(&b, 320, 240).unwrap().iter().zip(&f.z).all(|(a, b)| (a - b).abs() < 1.3e-4));
        assert!(suelta(&b[..b.len() / 2], 320, 240).is_none());
    }

    #[test]
    fn una_captura_larga_no_pasa_del_tope_y_conserva_todo_el_recorrido() {
        let mut r = Rollo { tope: 4 << 20, ..Default::default() };
        for i in 0..1500 { r.guarda(i, &foto(i as f64 * 0.2)) }
        assert!(r.bytes <= r.tope && r.mapas.len() > 30);
        let (a, b) = (r.mapas[0].t, r.mapas.last().unwrap().t);
        assert!(a == 0.0 && b > 299.0 - 2.0 * r.cada, "de {a} a {b}");
        assert!(r.mapas.windows(2).all(|m| m[1].t - m[0].t < 2.5 * r.cada), "hay un hueco");
    }

    #[test]
    fn se_quita_lo_que_las_demas_ven_a_traves_y_no_lo_que_nadie_ha_visto() {
        // Pared a 2 m mirada desde tres sitios. En la primera toma hay además una mancha a 1,2 m que las otras no ven.
        let k = Intrinsics { fx: 80.0, fy: 80.0, cx: 40.0, cy: 30.0 };
        let mancha = |i: usize| (30..40).contains(&(i % 80)) && (20..30).contains(&(i / 80));
        let toma = |con: bool| Toma::nueva(0.0, Mat4::IDENTITY, &(0..80 * 60).map(|i| if con && mancha(i) { 1.2 } else { 2.0 }).collect::<Vec<_>>(), vec![2; 80 * 60], (80, 60), k);
        let (t, o) = (toma(true), toma(false));
        let a = |x: f32| Mat4::from_translation(Vec3::X * x);
        let c = contrasta(&t, &Mat4::IDENTITY, &[(&o, a(-0.1)), (&o, a(0.1)), (&o, a(0.05))], true);
        assert!((0..80 * 60).filter(|i| mancha(*i)).all(|i| c[i] == 0));
        assert!((0..80 * 60).filter(|i| !mancha(*i) && (8..72).contains(&(i % 80))).all(|i| c[i] == 2));
        // Las demás miran a otro lado: no hay prueba en contra.
        let c = contrasta(&t, &Mat4::IDENTITY, &[(&o, a(50.0)), (&o, a(-50.0)), (&o, a(80.0))], true);
        assert!(c.iter().all(|c| *c == 2));
    }
}
