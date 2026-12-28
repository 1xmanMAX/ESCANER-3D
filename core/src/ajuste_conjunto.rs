//! Ajuste conjunto de las fotos clave: corrige a la vez la pose de cada foto y un error suave de su profundidad.
//!
//! La idea (un ajuste denso con la profundidad anclada en cada foto) viene del estudio de DMap, docs/analisis/09_dmap.md;
//! el código es propio. En lugar de una profundidad libre por píxel y emparejamientos de una red, aquí hay LiDAR métrico:
//! cada foto tiene una rejilla gruesa de correcciones `c` y su profundidad pasa a ser `D(u)·exp(c(u))`.
//!
//! Residuos entre fotos que se solapan, por cada muestra de la foto `i` llevada a la foto `j`:
//! - geométrico: distancia punto-plano entre el punto de `i` y la superficie que ve `j`;
//! - fotométrico: diferencia de brillo, sin su media local y dividido por su contraste (no nota la exposición).
//!
//! Medida de referencia: la escala la fijan el LiDAR (`c` tiende a 0, más donde hay confianza) y las posiciones de ARKit;
//! el sitio y el giro globales, solo la tendencia de cada pose a la de ARKit. Ninguna foto queda clavada.
//!
//! Cada paso es de Levenberg-Marquardt. Las correcciones de profundidad se eliminan con un complemento de Schur (un bloque
//! por foto). El término geométrico une además las rejillas de dos fotos, y esa unión se recupera con gradiente conjugado:
//! el sistema de Schur hace de precondicionador.

use crate::camera::Intrinsics;
use glam::{DMat3, DQuat, DVec3, Vec3};
use rayon::prelude::*;

/// Cámara → mundo (OpenCV).
#[derive(Clone, Copy, Debug)]
pub struct Rigida {
    pub r: DMat3,
    pub t: DVec3,
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct Parametros {
    /// Nodos de la rejilla de profundidad a lo ancho y a lo alto.
    pub nodos_x: u32,
    pub nodos_y: u32,
    /// Fotos vecinas de cada foto.
    pub vecinas: u32,
    /// Separación de las muestras, en píxeles del mapa de profundidad de trabajo.
    pub paso: u32,
    /// Error creíble de ARKit: metros y radianes.
    pub sigma_t: f32,
    pub sigma_r: f32,
    /// Error suave creíble del LiDAR, relativo a la distancia, y cuánto puede cambiar de un nodo al siguiente.
    pub sigma_prof: f32,
    pub sigma_suave: f32,
    /// Peso de cada tipo de residuo. 0 = no usarlo.
    pub peso_geo: f32,
    pub peso_foto: f32,
    /// 0 = corregir solo las poses.
    pub corrige_prof: u32,
}

impl Default for Parametros {
    fn default() -> Self {
        Self {
            nodos_x: 13,
            nodos_y: 10,
            vecinas: 8,
            paso: 5,
            sigma_t: 0.005,
            sigma_r: 0.005,
            sigma_prof: 0.01,
            sigma_suave: 0.006,
            peso_geo: 1.0,
            peso_foto: 20.0,
            corrige_prof: 1,
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct Informe {
    /// 1 = se ha corregido; 0 = no mejoraba en las muestras de control y todo queda como estaba.
    pub aplicado: u32,
    pub parejas: u32,
    pub iteraciones: u32,
    /// Acuerdo entre fotos en las muestras de control (no usadas para ajustar): 0 = ninguno, 1 = perfecto.
    pub control_antes: f32,
    pub control_despues: f32,
    /// Desacuerdo geométrico mediano de esas muestras (m).
    pub geo_antes: f32,
    pub geo_despues: f32,
    /// Corrección media de las poses (m) y de la profundidad (relativa).
    pub mueve_pose: f32,
    pub mueve_prof: f32,
}

struct Imagen {
    w: usize,
    h: usize,
    d: Vec<f32>,
}

pub struct Foto {
    w: usize,
    h: usize,
    /// Logaritmo de la profundidad (NaN donde no hay).
    logd: Vec<f32>,
    /// Vacío = toda fiable.
    fiable: Vec<f32>,
    k: Intrinsics,
    /// Brillo normalizado, del tamaño mayor al menor, y sus intrínsecos.
    piramide: Vec<(Imagen, Intrinsics)>,
    inicio: Rigida,
}

/// Ancho del mapa de profundidad de trabajo y de la foto del nivel 0.
const ANCHO_PROF: usize = 256;
const ANCHO_FOTO: usize = 512;
const NIVELES: usize = 3;
/// Salto relativo entre píxeles vecinos a partir del cual hay un canto.
const CANTO: f32 = 0.03;

impl Foto {
    /// `prof` (m, 0 = nada) y `gris` (0–255) comparten encuadre; `k` está en píxeles de `gris`. `conf` 0–2, vacío = toda fiable.
    #[allow(clippy::too_many_arguments)]
    pub fn nueva(prof: &[f32], pw: usize, ph: usize, conf: &[u8], gris: &[u8], gw: usize, gh: usize, k: Intrinsics, inicio: Rigida) -> Foto {
        // Profundidad de trabajo: el píxel central de cada bloque, sin mezclar superficies.
        let f = pw.div_ceil(ANCHO_PROF).max(1);
        let (w, h) = (pw / f, ph / f);
        let (mut logd, mut fiable) = (vec![f32::NAN; w * h], vec![0.0; if conf.is_empty() { 0 } else { w * h }]);
        for y in 0..h {
            for x in 0..w {
                let i = (y * f + f / 2) * pw + x * f + f / 2;
                let d = prof[i];
                if d.is_finite() && d > 0.05 {
                    logd[y * w + x] = d.ln();
                    if !conf.is_empty() {
                        fiable[y * w + x] = match conf.get(i) {
                            None | Some(2..) => 1.0,
                            Some(1) => 0.3,
                            Some(0) => 0.05,
                        };
                    }
                }
            }
        }
        let kd = k.scaled(w as f32 / gw as f32, h as f32 / gh as f32);
        // El centro del píxel elegido cae medio píxel original más allá si el bloque es par.
        let d = if f.is_multiple_of(2) { 0.5 / f as f32 } else { 0.0 };
        let kd = Intrinsics { cx: kd.cx - d, cy: kd.cy - d, ..kd };

        let f = gw.div_ceil(ANCHO_FOTO).max(1);
        let mut base = Imagen { w: gw / f, h: gh / f, d: vec![0.0; (gw / f) * (gh / f)] };
        for y in 0..base.h {
            for x in 0..base.w {
                let mut s = 0u32;
                for j in 0..f {
                    s += gris[(y * f + j) * gw + x * f..][..f].iter().map(|v| *v as u32).sum::<u32>();
                }
                base.d[y * base.w + x] = (s as f32 / (f * f) as f32 + 6.0).ln();
            }
        }
        let mut ki = k.scaled(1.0 / f as f32, 1.0 / f as f32);
        let mut piramide = Vec::new();
        for _ in 0..NIVELES {
            let menor = mitad(&base);
            piramide.push((normaliza(&base), ki));
            base = menor;
            ki = ki.scaled(0.5, 0.5);
        }
        Foto { w, h, logd, fiable, k: kd, piramide, inicio }
    }
}

fn mitad(a: &Imagen) -> Imagen {
    let (w, h) = (a.w / 2, a.h / 2);
    let mut d = Vec::with_capacity(w * h);
    for y in 0..h {
        let (p, q) = (&a.d[2 * y * a.w..], &a.d[(2 * y + 1) * a.w..]);
        d.extend((0..w).map(|x| 0.25 * (p[2 * x] + p[2 * x + 1] + q[2 * x] + q[2 * x + 1])));
    }
    Imagen { w, h, d }
}

/// Media en una ventana de (2r+1)², con los bordes repetidos.
fn media(a: &Imagen, r: usize) -> Imagen {
    let paso = |d: &[f32], n: usize, m: usize| {
        // Filtra a lo largo de `n` y devuelve la imagen girada.
        let mut o = vec![0.0; n * m];
        for y in 0..m {
            let f = &d[y * n..(y + 1) * n];
            let g = |i: isize| f[i.clamp(0, n as isize - 1) as usize];
            let mut s: f32 = (-(r as isize)..=r as isize).map(g).sum();
            for x in 0..n {
                o[x * m + y] = s / (2 * r + 1) as f32;
                s += g((x + r + 1) as isize) - g(x as isize - r as isize);
            }
        }
        o
    };
    Imagen { w: a.w, h: a.h, d: paso(&paso(&a.d, a.w, a.h), a.h, a.w) }
}

/// Resta la media local y divide por el contraste local, con un suelo para no amplificar el ruido.
fn normaliza(a: &Imagen) -> Imagen {
    const R: usize = 5;
    const SUELO: f32 = 0.025;
    let m = media(a, R);
    let dif: Vec<f32> = a.d.iter().zip(&m.d).map(|(x, y)| x - y).collect();
    let v = media(&Imagen { w: a.w, h: a.h, d: dif.iter().map(|x| x * x).collect() }, R);
    Imagen { w: a.w, h: a.h, d: dif.iter().zip(&v.d).map(|(x, v)| x / (v + SUELO * SUELO).sqrt()).collect() }
}

/// Lectura bilineal con su derivada; centros de píxel en 0,5. `None` si toca el borde.
#[inline]
fn lee(a: &Imagen, u: f32, v: f32) -> Option<(f32, f32, f32)> {
    let (x, y) = (u - 0.5, v - 0.5);
    if !(x >= 2.0 && y >= 2.0 && x < a.w as f32 - 3.0 && y < a.h as f32 - 3.0) {
        return None;
    }
    let (i, j) = (x as usize, y as usize);
    let (fx, fy) = (x - i as f32, y - j as f32);
    let k = j * a.w + i;
    let (p, q, r, s) = (a.d[k], a.d[k + 1], a.d[k + a.w], a.d[k + a.w + 1]);
    let (alto, bajo) = (p + (q - p) * fx, r + (s - r) * fx);
    Some((alto + (bajo - alto) * fy, (q - p) * (1.0 - fy) + (s - r) * fy, bajo - alto))
}

impl Foto {
    /// Logaritmo de la profundidad y su derivada por píxel. `None` en huecos y cantos.
    #[inline]
    fn lee_prof(&self, u: f32, v: f32) -> Option<(f32, f32, f32)> {
        let (x, y) = (u - 0.5, v - 0.5);
        if !(x >= 0.0 && y >= 0.0 && x < self.w as f32 - 1.0 && y < self.h as f32 - 1.0) {
            return None;
        }
        let (i, j) = (x as usize, y as usize);
        let (fx, fy) = (x - i as f32, y - j as f32);
        let k = j * self.w + i;
        let (p, q, r, s) = (self.logd[k], self.logd[k + 1], self.logd[k + self.w], self.logd[k + self.w + 1]);
        let (lo, hi) = (p.min(q).min(r).min(s), p.max(q).max(r).max(s));
        if !(p + q + r + s).is_finite() || hi - lo > CANTO {
            return None;
        }
        let (alto, bajo) = (p + (q - p) * fx, r + (s - r) * fx);
        Some((alto + (bajo - alto) * fy, (q - p) * (1.0 - fy) + (s - r) * fy, bajo - alto))
    }
}

/// Sitio en la rejilla: nodo de arriba a la izquierda y pesos de los cuatro.
#[derive(Clone, Copy)]
struct Celda {
    nodo: [u32; 4],
    b: [f32; 4],
}

#[derive(Clone, Copy)]
struct Rejilla {
    nx: usize,
    ny: usize,
}

impl Rejilla {
    fn nodos(&self) -> usize {
        self.nx * self.ny
    }
    /// (a, b) en 0–1 de la foto.
    #[inline]
    fn celda(&self, a: f32, b: f32) -> Celda {
        let (x, y) = (a.clamp(0.0, 1.0) * (self.nx - 1) as f32, b.clamp(0.0, 1.0) * (self.ny - 1) as f32);
        let (i, j) = ((x as usize).min(self.nx - 2), (y as usize).min(self.ny - 2));
        let (fx, fy) = (x - i as f32, y - j as f32);
        let n = (j * self.nx + i) as u32;
        let nx = self.nx as u32;
        Celda { nodo: [n, n + 1, n + nx, n + nx + 1], b: [(1.0 - fx) * (1.0 - fy), fx * (1.0 - fy), (1.0 - fx) * fy, fx * fy] }
    }
}

impl Celda {
    #[inline]
    fn valor(&self, c: &[f32]) -> f32 {
        (0..4).map(|k| self.b[k] * c[self.nodo[k] as usize]).sum()
    }
}

struct Muestra {
    rayo: Vec3,
    logd: f32,
    normal: Vec3,
    fiable: f32,
    celda: Celda,
    /// Brillo normalizado de la propia foto en cada nivel (NaN = fuera).
    brillo: [f32; NIVELES],
    control: bool,
}

/// Normal (cámara) y seno rasante de una superficie con profundidad logarítmica de derivada (gx, gy) por unidad de rayo.
#[inline]
fn normal(rayo: Vec3, gx: f32, gy: f32) -> Vec3 {
    // P = D·rayo: la normal es (−gx, −gy, 1 + x·gx + y·gy), y su producto con el rayo vale 1.
    Vec3::new(-gx, -gy, 1.0 + rayo.x * gx + rayo.y * gy)
}

fn muestrea(f: &Foto, rejilla: Rejilla, paso: usize) -> Vec<Muestra> {
    let g = &f.piramide[0];
    let brillo = |rayo: Vec3, n: usize| {
        let (im, k) = &f.piramide[n];
        lee(im, k.fx * rayo.x + k.cx, k.fy * rayo.y + k.cy)
    };
    let mut out = Vec::new();
    for cy in 0..(f.h - 2) / paso {
        for cx in 0..(f.w - 2) / paso {
            // De cada bloque, el píxel con más gradiente: es el que más dice en la foto.
            let mut mejor: Option<(f32, usize, usize)> = None;
            for y in 1 + cy * paso..1 + (cy + 1) * paso {
                for x in 1 + cx * paso..1 + (cx + 1) * paso {
                    let i = y * f.w + x;
                    let c = f.logd[i];
                    let vecinos = [f.logd[i - 1], f.logd[i + 1], f.logd[i - f.w], f.logd[i + f.w]];
                    if !c.is_finite() || !vecinos.iter().all(|v| (v - c).abs() < CANTO) {
                        continue;
                    }
                    let r = f.k.unproject(x as f32 + 0.5, y as f32 + 0.5, 1.0);
                    let s = lee(&g.0, g.1.fx * r.x + g.1.cx, g.1.fy * r.y + g.1.cy).map_or(0.0, |(_, a, b)| a * a + b * b);
                    if mejor.is_none_or(|m| s > m.0) {
                        mejor = Some((s, x, y));
                    }
                }
            }
            let Some((_, x, y)) = mejor else { continue };
            let i = y * f.w + x;
            let rayo = f.k.unproject(x as f32 + 0.5, y as f32 + 0.5, 1.0);
            let (gx, gy) = (0.5 * (f.logd[i + 1] - f.logd[i - 1]) * f.k.fx, 0.5 * (f.logd[i + f.w] - f.logd[i - f.w]) * f.k.fy);
            let n = normal(rayo, gx, gy).normalize();
            out.push(Muestra {
                rayo,
                logd: f.logd[i],
                normal: n,
                fiable: f.fiable.get(i).copied().unwrap_or(1.0),
                celda: rejilla.celda((x as f32 + 0.5) / f.w as f32, (y as f32 + 0.5) / f.h as f32),
                brillo: std::array::from_fn(|l| brillo(rayo, l).map_or(f32::NAN, |b| b.0)),
                control: (cx * 7 + cy * 3) % 5 == 0,
            });
        }
    }
    out
}

#[derive(Clone)]
struct Estado {
    pose: Vec<Rigida>,
    c: Vec<Vec<f32>>,
}

/// Lo que cambia de una etapa a la siguiente: nivel de la foto, escala de Cauchy y tope, en veces el ruido esperado.
struct Etapa {
    nivel: usize,
    escala: f32,
    tope: f32,
    vueltas: usize,
    con_prof: bool,
}

/// Cauchy con tope: coste y peso de un residuo al cuadrado.
#[inline]
fn robusto(r2: f32, a: f32, tope: f32) -> (f32, f32) {
    let (a2, t2) = (a * a, tope * tope);
    if r2 < t2 { (a2 * (1.0 + r2 / a2).ln(), 1.0 / (1.0 + r2 / a2)) } else { (a2 * (1.0 + t2 / a2).ln(), 0.0) }
}

/// Ruido esperado del desacuerdo geométrico (m) y del brillo normalizado.
#[inline]
fn ruido_geo(z: f32) -> f32 {
    0.001 + 0.0025 * z
}
const RUIDO_FOTO: f32 = 0.4;

/// Residuo ya dividido por su ruido, con su peso y sus derivadas.
struct Fila {
    r: f32,
    w: f32,
    /// Giro y traslación de i y de j (perturbación en el mundo), y corrección de profundidad en i y en j.
    p: [f32; 12],
    ci: f32,
    cj: f32,
}

struct Relativa {
    r: glam::Mat3,
    t: Vec3,
    ri: glam::Mat3,
    rj: glam::Mat3,
}

/// Las dos filas de una muestra y su coste. `derivadas` = false: solo el coste.
#[inline]
#[allow(clippy::too_many_arguments)]
fn residuos(m: &Muestra, ci: &[f32], fj: &Foto, cj: &[f32], rel: &Relativa, g: Rejilla, p: &Parametros, e: &Etapa, peso: f32, derivadas: bool, filas: &mut [Option<(Fila, Celda)>; 2]) -> (f32, Option<f32>) {
    let techo_g = p.peso_geo * peso * robusto(f32::MAX, e.escala, e.tope).0;
    let techo_f = p.peso_foto * peso * robusto(f32::MAX, 1.5, 4.0).0;
    // Una muestra que se sale o queda tapada cuesta el tope, para que no salga a cuenta perderlas.
    let nada = (techo_g + techo_f, None);
    *filas = [None, None];
    let d = (m.logd + m.celda.valor(ci)).exp();
    let pi = m.rayo * d;
    let x = rel.r * pi + rel.t;
    if x.z < 0.05 {
        return nada;
    }
    let iz = 1.0 / x.z;
    let (xn, yn) = (x.x * iz, x.y * iz);
    let (u, v) = (fj.k.fx * xn + fj.k.cx, fj.k.fy * yn + fj.k.cy);
    let Some((l, lu, lv)) = fj.lee_prof(u, v) else { return nada };
    let (gx, gy) = (lu * fj.k.fx, lv * fj.k.fy);
    let nj = normal(Vec3::new(xn, yn, 1.0), gx, gy);
    let s = 1.0 / nj.length();
    // De refilón, o la cara de atrás de una pieza fina: no es la misma superficie.
    if s < 0.2 || (rel.r * m.normal).dot(nj) * s < 0.4 {
        return nada;
    }
    let celda = g.celda(u / fj.w as f32, v / fj.h as f32);
    let hueco = x.z.ln() - l - celda.valor(cj);
    let metros = hueco * x.z * s;
    let a = s * x.z / ruido_geo(x.z);
    let r = hueco * a;
    let (cg, wg) = robusto(r * r, e.escala, e.tope);
    if wg == 0.0 {
        return (techo_g + techo_f, Some(metros.abs()));
    }
    // Derivada respecto al punto en j, llevada a los parámetros.
    let q = x; // punto en ejes de la cámara j
    let fila = |r: f32, w: f32, gj: Vec3, dcj: f32| {
        let gw = rel.rj * gj;
        let (pw, qw) = (rel.ri * pi, rel.rj * q);
        let (a, b) = (pw.cross(gw), -qw.cross(gw));
        Fila { r, w, p: [a.x, a.y, a.z, gw.x, gw.y, gw.z, b.x, b.y, b.z, -gw.x, -gw.y, -gw.z], ci: gw.dot(pw), cj: dcj }
    };
    if derivadas && p.peso_geo > 0.0 {
        let gj = Vec3::new(-gx * iz, -gy * iz, iz + (gx * xn + gy * yn) * iz) * a;
        filas[0] = Some((fila(r, p.peso_geo * peso * wg * m.fiable.max(0.1), gj, -a), celda));
    }
    let mut coste = p.peso_geo * peso * cg * m.fiable.max(0.1) + techo_g * (1.0 - m.fiable.max(0.1));
    // Fotométrico, solo si las dos miran la superficie desde un ángulo parecido.
    let mira = (rel.r * m.rayo).normalize().dot(x.normalize());
    let (im, k) = &fj.piramide[e.nivel];
    let propio = m.brillo[e.nivel];
    let cerca = ((mira - 0.6) / 0.3).clamp(0.0, 1.0);
    match lee(im, k.fx * xn + k.cx, k.fy * yn + k.cy) {
        Some((b, bx, by)) if propio.is_finite() && p.peso_foto > 0.0 && cerca > 0.0 => {
            let r = (b - propio) / RUIDO_FOTO;
            let (cf, wf) = robusto(r * r, 1.5, 4.0);
            coste += p.peso_foto * peso * cf * cerca + techo_f * (1.0 - cerca);
            if derivadas && wf > 0.0 {
                let (gx, gy) = (bx * k.fx / RUIDO_FOTO, by * k.fy / RUIDO_FOTO);
                let gj = Vec3::new(gx, gy, -(gx * xn + gy * yn)) * iz;
                filas[1] = Some((fila(r, p.peso_foto * peso * wf * cerca, gj, 0.0), celda));
            }
        }
        _ => coste += techo_f,
    }
    (coste, Some(metros.abs()))
}

/// Lo que aporta una pareja (i < j) al sistema.
struct Bloque {
    pp: [f64; 144],
    gp: [f64; 12],
    /// Poses (12) × nodos de i y de j.
    pi: Vec<f32>,
    pj: Vec<f32>,
    /// Nodos de i × nodos de j.
    ij: Vec<f32>,
    /// Diagonales de los nodos: [exacta, para el precondicionador] y lado derecho.
    ii: Vec<f32>,
    jj: Vec<f32>,
    /// Parte geométrica de `ii` y `jj`: se dobla en el precondicionador, que no ve la unión entre fotos.
    dii: Vec<f32>,
    djj: Vec<f32>,
    gi: Vec<f32>,
    gj: Vec<f32>,
    coste: f64,
}

pub struct Ajuste {
    pub par: Parametros,
    fotos: Vec<Foto>,
    estado: Option<Estado>,
}

impl Ajuste {
    pub fn nuevo(mut par: Parametros) -> Ajuste {
        par.nodos_x = par.nodos_x.clamp(2, 24);
        par.nodos_y = par.nodos_y.clamp(2, 24);
        par.paso = par.paso.clamp(2, 32);
        par.vecinas = par.vecinas.clamp(1, 32);
        Ajuste { par, fotos: Vec::new(), estado: None }
    }

    pub fn agrega(&mut self, f: Foto) -> usize {
        self.estado = None;
        self.fotos.push(f);
        self.fotos.len() - 1
    }

    fn rejilla(&self) -> Rejilla {
        Rejilla { nx: self.par.nodos_x as usize, ny: self.par.nodos_y as usize }
    }

    /// Pose corregida (la de entrada si aún no se ha resuelto).
    pub fn pose(&self, i: usize) -> Option<Rigida> {
        let f = self.fotos.get(i)?;
        Some(self.estado.as_ref().map_or(f.inicio, |e| e.pose[i]))
    }

    /// Corrige un mapa de profundidad de la foto `i`, a cualquier resolución con el mismo encuadre.
    pub fn corrige(&self, i: usize, prof: &mut [f32], w: usize, h: usize, paso: usize) {
        let Some(c) = self.estado.as_ref().and_then(|e| e.c.get(i)) else { return };
        let g = self.rejilla();
        prof.par_chunks_mut(paso).take(h).enumerate().for_each(|(y, fila)| {
            for (x, d) in fila[..w].iter_mut().enumerate() {
                *d *= g.celda((x as f32 + 0.5) / w as f32, (y as f32 + 0.5) / h as f32).valor(c).exp();
            }
        });
    }

    /// Ajusta todas las fotos. `sigue` recibe el avance (0–1); si devuelve false, todo queda como estaba.
    pub fn resuelve(&mut self, sigue: &mut dyn FnMut(f32) -> bool) -> Informe {
        self.estado = None;
        let (n, g, p) = (self.fotos.len(), self.rejilla(), self.par);
        let inicio = Estado { pose: self.fotos.iter().map(|f| f.inicio).collect(), c: vec![vec![0.0; g.nodos()]; n] };
        let parejas = elige_parejas(&self.fotos, p.vecinas as usize);
        let mut inf = Informe { parejas: parejas.len() as u32, ..Default::default() };
        if parejas.is_empty() {
            return inf;
        }
        let muestras: Vec<Vec<Muestra>> = self.fotos.par_iter().map(|f| muestrea(f, g, p.paso as usize)).collect();
        let mut grado = vec![0f32; n];
        for &(i, j) in &parejas {
            grado[i] += 1.0;
            grado[j] += 1.0;
        }
        let sis = Problema { fotos: &self.fotos, muestras: &muestras, parejas: &parejas, grado: &grado, g, p: &p };
        let hondo = p.corrige_prof != 0;
        let etapas = [
            Etapa { nivel: 2, escala: 3.0, tope: 15.0, vueltas: 8, con_prof: false },
            Etapa { nivel: 1, escala: 2.0, tope: 8.0, vueltas: 6, con_prof: hondo },
            Etapa { nivel: 0, escala: 1.5, tope: 6.0, vueltas: 8, con_prof: hondo },
        ];
        let total: usize = etapas.iter().map(|e| e.vueltas).sum();
        let mut x = inicio.clone();
        let mut hechas = 0;
        for e in &etapas {
            let mut lambda = 1e-4f64;
            let mut s = sis.monta(&x, e);
            for v in 0..e.vueltas {
                inf.iteraciones += 1;
                if !sigue((hechas + v) as f32 / total as f32) {
                    return inf;
                }
                let Some(dx) = sis.paso(&s, lambda, e.con_prof) else {
                    lambda *= 10.0;
                    continue;
                };
                let nuevo = sis.mueve(&x, &dx);
                let t = sis.monta(&nuevo, e);
                let baja = (s.coste - t.coste) / s.coste;
                if baja > 0.0 {
                    (x, s) = (nuevo, t);
                    lambda = (lambda * 0.2).max(1e-7);
                    if baja < 1e-4 {
                        break;
                    }
                } else {
                    lambda *= 20.0;
                    if lambda > 1e3 {
                        break;
                    }
                }
            }
            hechas += e.vueltas;
        }
        // Control: muestras que no han participado, medidas en la etapa más fina.
        let fin = &etapas[2];
        (inf.control_antes, inf.geo_antes) = sis.control(&inicio, fin);
        (inf.control_despues, inf.geo_despues) = sis.control(&x, fin);
        inf.mueve_pose = x.pose.iter().zip(&inicio.pose).map(|(a, b)| (a.t - b.t).length() as f32).sum::<f32>() / n as f32;
        inf.mueve_prof = x.c.iter().flatten().map(|c| c.abs()).sum::<f32>() / (n * g.nodos()) as f32;
        let creible = x.pose.iter().zip(&inicio.pose).all(|(a, b)| (a.t - b.t).length() < 0.05 && giro(a.r * b.r.transpose()).length() < 0.05)
            && x.c.iter().flatten().all(|c| c.abs() < 0.05);
        if creible && inf.control_despues > 1.01 * inf.control_antes {
            inf.aplicado = 1;
            self.estado = Some(x);
        }
        sigue(1.0);
        inf
    }
}

/// Vector de giro de una rotación.
fn giro(r: DMat3) -> DVec3 {
    DQuat::from_mat3(&r).to_scaled_axis()
}

fn relativa(a: &Rigida, b: &Rigida) -> Relativa {
    let t = b.r.transpose();
    Relativa { r: (t * a.r).as_mat3(), t: (t * (a.t - b.t)).as_vec3(), ri: a.r.as_mat3(), rj: b.r.as_mat3() }
}

/// Separación mínima entre las vecinas de una foto: unos 6° al rodear un objeto (se suman el desplazamiento y el giro).
const SEPARACION: f64 = 0.2;

/// Parejas (i < j) que se ven entre sí: la mitad de las vecinas por solape, la otra mitad las más separadas de entre las que
/// solapan bastante (dan paralaje y cierran la vuelta), y los puentes que hagan falta para que todo quede unido.
fn elige_parejas(fotos: &[Foto], vecinas: usize) -> Vec<(usize, usize)> {
    let n = fotos.len();
    let (cx, cy) = (16, 12);
    let ve: Vec<Vec<f32>> = (0..n)
        .into_par_iter()
        .map(|i| {
            let f = &fotos[i];
            let pts: Vec<Vec3> = (0..cx * cy)
                .filter_map(|k| {
                    let (x, y) = ((2 * (k % cx) + 1) * f.w / (2 * cx), (2 * (k / cx) + 1) * f.h / (2 * cy));
                    let d = f.logd[y * f.w + x];
                    d.is_finite().then(|| f.k.unproject(x as f32 + 0.5, y as f32 + 0.5, d.exp()))
                })
                .collect();
            (0..n)
                .map(|j| {
                    if i == j || pts.is_empty() {
                        return 0.0;
                    }
                    let (g, rel) = (&fotos[j], relativa(&f.inicio, &fotos[j].inicio));
                    let ok = pts
                        .iter()
                        .filter(|p| {
                            let q = rel.r * **p + rel.t;
                            g.k.project(q).and_then(|(u, v)| {
                                let (x, y) = (u.floor(), v.floor());
                                (x >= 0.0 && y >= 0.0 && x < g.w as f32 && y < g.h as f32).then(|| g.logd[y as usize * g.w + x as usize])
                            }).is_some_and(|l| (l - q.z.ln()).abs() < 0.05)
                        })
                        .count();
                    ok as f32 / pts.len() as f32
                })
                .collect()
        })
        .collect();
    let solape = |i: usize, j: usize| ve[i][j].min(ve[j][i]);
    let mut si = std::collections::BTreeSet::new();
    let par = |i: usize, j: usize| (i.min(j), i.max(j));
    // Separación entre dos puntos de vista: lo que se ha movido la cámara, en distancias a la escena, más lo que ha girado.
    let fondo: Vec<f64> = fotos
        .iter()
        .map(|f| {
            let mut z: Vec<f32> = f.logd.iter().step_by(37).copied().filter(|z| z.is_finite()).collect();
            z.sort_unstable_by(f32::total_cmp);
            z.get(z.len() / 2).map_or(1.0, |z| z.exp() as f64)
        })
        .collect();
    let separa = |i: usize, j: usize| {
        let (a, b) = (&fotos[i].inicio, &fotos[j].inicio);
        (a.t - b.t).length() / fondo[i].min(fondo[j]) + a.r.z_axis.dot(b.r.z_axis).clamp(-1.0, 1.0).acos()
    };
    for i in 0..n {
        let mut o: Vec<usize> = (0..n).filter(|&j| solape(i, j) > 0.1).collect();
        o.sort_by(|&a, &b| solape(i, b).total_cmp(&solape(i, a)));
        // De una en una y separadas entre sí y de la propia foto. Con cientos de fotos, las que más solapan son casi la misma: solo se
        // unirían entre ellas y la deriva quedaría sin corregir. Si no hay bastantes, se completa con las que haya.
        let elige = |o: &[usize], si: &mut Vec<usize>, hasta: usize| {
            for minima in [SEPARACION, 0.0] {
                for &j in o {
                    if si.len() >= hasta {
                        return;
                    }
                    if !si.contains(&j) && (minima == 0.0 || (separa(i, j) >= minima && si.iter().all(|&k| separa(j, k) >= minima))) {
                        si.push(j);
                    }
                }
            }
        };
        let mut mias = Vec::new();
        elige(&o, &mut mias, vecinas.div_ceil(2));
        let mut lejos: Vec<usize> = o.iter().copied().filter(|j| !mias.contains(j) && solape(i, *j) > 0.3).collect();
        lejos.sort_by(|&a, &b| {
            let d = |j: usize| (fotos[j].inicio.t - fotos[i].inicio.t).length_squared();
            d(b).total_cmp(&d(a))
        });
        elige(&lejos, &mut mias, vecinas);
        si.extend(mias.into_iter().map(|j| par(i, j)));
    }
    // Puentes: el árbol de mayor solape entre los grupos sueltos.
    let mut grupo: Vec<usize> = (0..n).collect();
    fn raiz(g: &mut [usize], mut a: usize) -> usize {
        while g[a] != a {
            g[a] = g[g[a]];
            a = g[a];
        }
        a
    }
    for &(i, j) in &si {
        let (a, b) = (raiz(&mut grupo, i), raiz(&mut grupo, j));
        grupo[a] = b;
    }
    let mut resto: Vec<(usize, usize)> = (0..n).flat_map(|i| (i + 1..n).map(move |j| (i, j))).filter(|&(i, j)| solape(i, j) > 0.03).collect();
    resto.sort_by(|a, b| solape(b.0, b.1).total_cmp(&solape(a.0, a.1)));
    for (i, j) in resto {
        let (a, b) = (raiz(&mut grupo, i), raiz(&mut grupo, j));
        if a != b {
            grupo[a] = b;
            si.insert((i, j));
        }
    }
    si.into_iter().collect()
}

struct Problema<'a> {
    fotos: &'a [Foto],
    muestras: &'a [Vec<Muestra>],
    parejas: &'a [(usize, usize)],
    grado: &'a [f32],
    g: Rejilla,
    p: &'a Parametros,
}

struct Sistema {
    bloques: Vec<Bloque>,
    /// Tendencias (diagonal de las poses y matriz de los nodos de cada foto) y sus lados derechos.
    gp: Vec<f64>,
    dd: Vec<Vec<f32>>,
    /// Parte geométrica de lo que las parejas suman a `dd`.
    doble: Vec<Vec<f32>>,
    gd: Vec<Vec<f32>>,
    coste: f64,
}

/// Incógnitas: seis por pose (giro, traslación) y los nodos de cada foto.
#[derive(Clone)]
struct Vector {
    p: Vec<f64>,
    c: Vec<Vec<f32>>,
}

impl Vector {
    fn punto(&self, o: &Vector) -> f64 {
        let c: f64 = self.c.iter().zip(&o.c).map(|(a, b)| a.iter().zip(b).map(|(x, y)| (x * y) as f64).sum::<f64>()).sum();
        self.p.iter().zip(&o.p).map(|(a, b)| a * b).sum::<f64>() + c
    }
    fn suma(&mut self, k: f64, o: &Vector) {
        self.p.iter_mut().zip(&o.p).for_each(|(a, b)| *a += k * b);
        for (a, b) in self.c.iter_mut().zip(&o.c) {
            a.iter_mut().zip(b).for_each(|(a, b)| *a += k as f32 * b);
        }
    }
}

#[inline]
fn eje(a: f32, x: &[f32], y: &mut [f32]) {
    x.iter().zip(y).for_each(|(x, y)| *y += a * x);
}
#[inline]
fn prod(x: &[f32], y: &[f32]) -> f32 {
    let mut s = [0f32; 8];
    let (a, b) = (x.chunks_exact(8), y.chunks_exact(8));
    let resto: f32 = a.remainder().iter().zip(b.remainder()).map(|(x, y)| x * y).sum();
    for (x, y) in a.zip(b) {
        (0..8).for_each(|k| s[k] += x[k] * y[k]);
    }
    s.iter().sum::<f32>() + resto
}

impl Problema<'_> {
    /// Peso de cada muestra de `i`: que una foto con muchas vecinas no cuente más.
    fn peso(&self, i: usize) -> f32 {
        1.0 / self.grado[i].max(1.0)
    }

    fn bloque(&self, x: &Estado, e: &Etapa, (i, j): (usize, usize)) -> Bloque {
        let m = self.g.nodos();
        let z = || vec![0f32; if e.con_prof { m * m } else { 0 }];
        let mut b = Bloque {
            pp: [0.0; 144],
            gp: [0.0; 12],
            pi: vec![0.0; 12 * m],
            pj: vec![0.0; 12 * m],
            ij: z(),
            ii: z(),
            jj: z(),
            dii: z(),
            djj: z(),
            gi: vec![0.0; m],
            gj: vec![0.0; m],
            coste: 0.0,
        };
        let mut filas = [None, None];
        for (de, a, vuelta) in [(i, j, false), (j, i, true)] {
            let (rel, peso) = (relativa(&x.pose[de], &x.pose[a]), self.peso(de));
            let mut pp = [0f32; 144];
            let mut gp = [0f32; 12];
            for s in self.muestras[de].iter().filter(|s| !s.control) {
                b.coste += residuos(s, &x.c[de], &self.fotos[a], &x.c[a], &rel, self.g, self.p, e, peso, true, &mut filas).0 as f64;
                for (k, (f, ca)) in filas.iter().enumerate().filter_map(|(k, f)| f.as_ref().map(|f| (k, f))) {
                    for r in 0..12 {
                        let w = f.w * f.p[r];
                        gp[r] -= w * f.r;
                        for c in r..12 {
                            pp[r * 12 + c] += w * f.p[c];
                        }
                    }
                    if !e.con_prof {
                        continue;
                    }
                    let (pd, pa, gd, ga, dd, da, d2, a2) = if vuelta {
                        (&mut b.pj, &mut b.pi, &mut b.gj, &mut b.gi, &mut b.jj, &mut b.ii, &mut b.djj, &mut b.dii)
                    } else {
                        (&mut b.pi, &mut b.pj, &mut b.gi, &mut b.gj, &mut b.ii, &mut b.jj, &mut b.dii, &mut b.djj)
                    };
                    let geo = k == 0;
                    for q in 0..4 {
                        let (nd, na) = (s.celda.nodo[q] as usize, ca.nodo[q] as usize);
                        let (jd, ja) = (f.ci * s.celda.b[q] * f.w, f.cj * ca.b[q] * f.w);
                        gd[nd] -= jd * f.r;
                        for r in 0..12 {
                            pd[r * m + nd] += jd * f.p[r];
                        }
                        for t in 0..4 {
                            let v = jd * f.ci * s.celda.b[t];
                            dd[nd * m + s.celda.nodo[t] as usize] += v;
                            if geo {
                                d2[nd * m + s.celda.nodo[t] as usize] += v;
                                let v = ja * f.cj * ca.b[t];
                                da[na * m + ca.nodo[t] as usize] += v;
                                a2[na * m + ca.nodo[t] as usize] += v;
                                let v = jd * f.cj * ca.b[t];
                                let (fila, col) = if vuelta { (ca.nodo[t] as usize, nd) } else { (nd, ca.nodo[t] as usize) };
                                b.ij[fila * m + col] += v;
                            }
                        }
                        if geo {
                            ga[na] -= ja * f.r;
                            for r in 0..12 {
                                pa[r * m + na] += ja * f.p[r];
                            }
                        }
                    }
                }
            }
            // En la vuelta, la pose de salida es la de j: se cambian los dos grupos de seis.
            let t = |r: usize| if vuelta { (r + 6) % 12 } else { r };
            for r in 0..12 {
                b.gp[t(r)] += gp[r] as f64;
                for c in r..12 {
                    let (r2, c2) = (t(r).min(t(c)), t(r).max(t(c)));
                    b.pp[r2 * 12 + c2] += pp[r * 12 + c] as f64;
                }
            }
            if vuelta {
                continue;
            }
            // `pi` y `pj` se rellenan en el orden (de, a): antes de la vuelta se giran, y otra vez al final.
            gira(&mut b.pi, m);
            gira(&mut b.pj, m);
        }
        gira(&mut b.pi, m);
        gira(&mut b.pj, m);
        for r in 0..12 {
            for c in 0..r {
                b.pp[r * 12 + c] = b.pp[c * 12 + r];
            }
        }
        b
    }

    fn monta(&self, x: &Estado, e: &Etapa) -> Sistema {
        let (n, m) = (self.fotos.len(), self.g.nodos());
        let mut coste = 0f64;
        // Tendencia a la pose de ARKit.
        let (wr, wt) = (1.0 / (self.p.sigma_r as f64).powi(2), 1.0 / (self.p.sigma_t as f64).powi(2));
        let mut gp = vec![0.0; 6 * n];
        for i in 0..n {
            let (a, b) = (&x.pose[i], &self.fotos[i].inicio);
            let (dr, dt) = (giro(a.r * b.r.transpose()), a.t - b.t);
            coste += wr * dr.length_squared() + wt * dt.length_squared();
            for k in 0..3 {
                gp[6 * i + k] = -wr * dr[k];
                gp[6 * i + 3 + k] = -wt * dt[k];
            }
        }
        // Tendencia de cada nodo a 0 (el LiDAR manda) y a parecerse a sus vecinos.
        let (w0, ws) = (1.0 / self.p.sigma_prof.powi(2), 1.0 / self.p.sigma_suave.powi(2));
        let (mut dd, mut gd) = (Vec::with_capacity(n), Vec::with_capacity(n));
        for i in 0..n {
            let (mut d, mut g) = (vec![0f32; m * m], vec![0f32; m]);
            let mut fia = vec![(0f32, 0f32); m];
            for s in &self.muestras[i] {
                for q in 0..4 {
                    let f = &mut fia[s.celda.nodo[q] as usize];
                    *f = (f.0 + s.celda.b[q] * s.fiable, f.1 + s.celda.b[q]);
                }
            }
            let c = &x.c[i];
            for a in 0..m {
                let w = w0 * if fia[a].1 > 0.0 { (fia[a].0 / fia[a].1).max(0.05) } else { 1.0 };
                d[a * m + a] += w;
                g[a] -= w * c[a];
                coste += (w * c[a] * c[a]) as f64;
                let derecha = (a % self.g.nx + 1 < self.g.nx).then_some(a + 1);
                for b in [derecha, Some(a + self.g.nx).filter(|b| *b < m)].into_iter().flatten() {
                    let r = c[a] - c[b];
                    d[a * m + a] += ws;
                    d[b * m + b] += ws;
                    d[a * m + b] -= ws;
                    d[b * m + a] -= ws;
                    g[a] -= ws * r;
                    g[b] += ws * r;
                    coste += (ws * r * r) as f64;
                }
            }
            dd.push(d);
            gd.push(g);
        }
        // Las cuatro matrices de nodos de una pareja (270 kB) solo hacen falta sumadas por foto: se suman por tandas y se sueltan.
        let mut doble = vec![vec![0f32; if e.con_prof { m * m } else { 0 }]; n];
        let mut bloques: Vec<Bloque> = Vec::with_capacity(self.parejas.len());
        let mut de_parejas = 0f64;
        for tanda in self.parejas.chunks(16 * rayon::current_num_threads()) {
            let mut nuevos: Vec<Bloque> = tanda.par_iter().map(|&q| self.bloque(x, e, q)).collect();
            for (b, &(i, j)) in nuevos.iter_mut().zip(tanda) {
                de_parejas += b.coste;
                for k in 0..6 {
                    gp[6 * i + k] += b.gp[k];
                    gp[6 * j + k] += b.gp[6 + k];
                }
                eje(1.0, &b.gi, &mut gd[i]);
                eje(1.0, &b.gj, &mut gd[j]);
                for (q, a, a2) in [(i, std::mem::take(&mut b.ii), std::mem::take(&mut b.dii)), (j, std::mem::take(&mut b.jj), std::mem::take(&mut b.djj))] {
                    eje(1.0, &a, &mut dd[q]);
                    eje(1.0, &a2, &mut doble[q]);
                }
            }
            bloques.append(&mut nuevos);
        }
        let coste = de_parejas + coste;
        Sistema { bloques, gp, dd, doble, gd, coste }
    }

    /// Resuelve (H + λ·diag H) dx = g.
    fn paso(&self, s: &Sistema, lambda: f64, con_prof: bool) -> Option<Vector> {
        let (n, m) = (self.fotos.len(), self.g.nodos());
        let np = 6 * n;
        let mut pp = vec![0f64; np * np];
        let (wr, wt) = (1.0 / (self.p.sigma_r as f64).powi(2), 1.0 / (self.p.sigma_t as f64).powi(2));
        for i in 0..np {
            pp[i * np + i] = if i % 6 < 3 { wr } else { wt };
        }
        for (b, &(i, j)) in s.bloques.iter().zip(self.parejas) {
            let id = |k: usize| if k < 6 { 6 * i + k } else { 6 * j + k - 6 };
            for r in 0..12 {
                for c in 0..12 {
                    pp[id(r) * np + id(c)] += b.pp[r * 12 + c];
                }
            }
        }
        for i in 0..np {
            pp[i * np + i] *= 1.0 + lambda;
        }
        let g = Vector { p: s.gp.clone(), c: s.gd.clone() };
        if !con_prof {
            let l = cholesky(pp, np)?;
            return Some(Vector { p: sustituye(&l, np, g.p), c: vec![vec![0.0; m]; n] });
        }
        // Por foto: su bloque de nodos (exacto y el del precondicionador, factorizado) y su unión con las poses.
        let mut toca: Vec<Vec<(usize, bool)>> = vec![Vec::new(); n];
        for (k, &(i, j)) in self.parejas.iter().enumerate() {
            toca[i].push((k, true));
            toca[j].push((k, false));
        }
        struct PorFoto {
            d: Vec<f32>,
            l: Vec<f32>,
            poses: Vec<usize>,
            /// 6·poses × nodos, y lo mismo por la inversa del bloque.
            b: Vec<f32>,
            y: Vec<f32>,
            schur: Vec<f64>,
        }
        let por: Vec<Option<PorFoto>> = (0..n)
            .into_par_iter()
            .map(|i| {
                let mut d = s.dd[i].clone();
                let mut doble = s.doble[i].clone();
                let poses: Vec<usize> = std::iter::once(i).chain(toca[i].iter().map(|&(k, a)| if a { self.parejas[k].1 } else { self.parejas[k].0 })).collect();
                let mut b = vec![0f32; 6 * poses.len() * m];
                for (q, &(k, primero)) in toca[i].iter().enumerate() {
                    let bl = &s.bloques[k];
                    let p = if primero { &bl.pi } else { &bl.pj };
                    let (propia, otra) = if primero { (0, 6) } else { (6, 0) };
                    eje(1.0, &p[propia * m..(propia + 6) * m], &mut b[..6 * m]);
                    eje(1.0, &p[otra * m..(otra + 6) * m], &mut b[6 * (q + 1) * m..6 * (q + 2) * m]);
                }
                for a in 0..m {
                    d[a * m + a] *= 1.0 + lambda as f32;
                }
                eje(1.0, &d, &mut doble);
                let l = cholesky32(doble, m)?;
                let mut y = b.clone();
                y.par_chunks_mut(m).for_each(|f| sustituye32(&l, m, f));
                let nb = 6 * poses.len();
                let mut schur = vec![0f64; nb * nb];
                for r in 0..nb {
                    for c in r..nb {
                        let v = prod(&b[r * m..(r + 1) * m], &y[c * m..(c + 1) * m]) as f64;
                        schur[r * nb + c] = v;
                        schur[c * nb + r] = v;
                    }
                }
                Some(PorFoto { d, l, poses, b, y, schur })
            })
            .collect();
        let por: Vec<PorFoto> = por.into_iter().collect::<Option<_>>()?;
        let mut sc = pp.clone();
        for f in &por {
            let nb = 6 * f.poses.len();
            let id = |k: usize| 6 * f.poses[k / 6] + k % 6;
            for r in 0..nb {
                for c in 0..nb {
                    sc[id(r) * np + id(c)] -= f.schur[r * nb + c];
                }
            }
        }
        let l = cholesky(sc, np)?;
        // Matriz de cada foto (poses × nodos) por sus nodos.
        let filas = |de: &(dyn Fn(&PorFoto) -> &Vec<f32> + Sync), v: &Vector| -> Vec<Vec<f32>> {
            por.par_iter().zip(&v.c).map(|(f, c)| de(f).chunks_exact(m).map(|y| prod(y, c)).collect()).collect()
        };
        // Precondicionador: el sistema reducido a las poses y, con ellas, los nodos de cada foto.
        let pre = |v: &Vector| -> Vector {
            let mut p = v.p.clone();
            for (f, t) in por.iter().zip(filas(&|f| &f.y, v)) {
                t.iter().enumerate().for_each(|(r, t)| p[6 * f.poses[r / 6] + r % 6] -= *t as f64);
            }
            let p = sustituye(&l, np, p);
            let c = por
                .par_iter()
                .zip(&v.c)
                .map(|(f, c)| {
                    let mut c = c.clone();
                    sustituye32(&f.l, m, &mut c);
                    for (r, y) in f.y.chunks_exact(m).enumerate() {
                        eje(-p[6 * f.poses[r / 6] + r % 6] as f32, y, &mut c);
                    }
                    c
                })
                .collect();
            Vector { p, c }
        };
        let por_h = |v: &Vector| -> Vector {
            let mut p: Vec<f64> = pp.par_chunks(np).map(|f| f.iter().zip(&v.p).map(|(a, b)| a * b).sum()).collect();
            for (f, t) in por.iter().zip(filas(&|f| &f.b, v)) {
                t.iter().enumerate().for_each(|(r, t)| p[6 * f.poses[r / 6] + r % 6] += *t as f64);
            }
            let c = (0..n)
                .into_par_iter()
                .map(|i| {
                    let f = &por[i];
                    let mut o: Vec<f32> = f.d.chunks_exact(m).map(|d| prod(d, &v.c[i])).collect();
                    for (r, b) in f.b.chunks_exact(m).enumerate() {
                        eje(v.p[6 * f.poses[r / 6] + r % 6] as f32, b, &mut o);
                    }
                    for &(k, primero) in &toca[i] {
                        let ij = &s.bloques[k].ij;
                        if primero {
                            let otro = &v.c[self.parejas[k].1];
                            o.iter_mut().zip(ij.chunks_exact(m)).for_each(|(o, f)| *o += prod(f, otro));
                        } else {
                            let otro = &v.c[self.parejas[k].0];
                            ij.chunks_exact(m).zip(otro).for_each(|(f, a)| eje(*a, f, &mut o));
                        }
                    }
                    o
                })
                .collect();
            Vector { p, c }
        };
        let mut x = pre(&g);
        let mut r = g.clone();
        r.suma(-1.0, &por_h(&x));
        let mut z = pre(&r);
        let mut d = z.clone();
        let mut rz = r.punto(&z);
        let fin = 1e-4 * g.punto(&x).abs();
        for _ in 0..20 {
            if !(rz > fin) {
                break;
            }
            let h = por_h(&d);
            let dh = d.punto(&h);
            if !(dh > 0.0) {
                break;
            }
            let a = rz / dh;
            x.suma(a, &d);
            r.suma(-a, &h);
            z = pre(&r);
            let nuevo = r.punto(&z);
            let b = nuevo / rz;
            rz = nuevo;
            let mut t = z.clone();
            t.suma(b, &d);
            d = t;
        }
        x.p.iter().all(|v| v.is_finite()).then_some(x)
    }

    fn mueve(&self, x: &Estado, dx: &Vector) -> Estado {
        let pose = x
            .pose
            .iter()
            .enumerate()
            .map(|(i, a)| {
                let v = &dx.p[6 * i..6 * i + 6];
                let r = DMat3::from_quat(DQuat::from_scaled_axis(DVec3::new(v[0], v[1], v[2])) * DQuat::from_mat3(&a.r));
                Rigida { r, t: a.t + DVec3::new(v[3], v[4], v[5]) }
            })
            .collect();
        let c = x.c.iter().zip(&dx.c).map(|(a, d)| a.iter().zip(d).map(|(a, d)| a + d).collect()).collect();
        Estado { pose, c }
    }

    /// Acuerdo (1 − coste / tope) y desacuerdo mediano (m) de las muestras de control.
    fn control(&self, x: &Estado, e: &Etapa) -> (f32, f32) {
        let r: Vec<(f64, usize, Vec<f32>)> = self
            .parejas
            .par_iter()
            .map(|&(i, j)| {
                let (mut s, mut k, mut g, mut filas) = (0.0, 0, Vec::new(), [None, None]);
                for (de, a) in [(i, j), (j, i)] {
                    let rel = relativa(&x.pose[de], &x.pose[a]);
                    for m in self.muestras[de].iter().filter(|m| m.control) {
                        let (c, h) = residuos(m, &x.c[de], &self.fotos[a], &x.c[a], &rel, self.g, self.p, e, 1.0, false, &mut filas);
                        s += c as f64;
                        k += 1;
                        g.extend(h.filter(|h| *h < 0.03));
                    }
                }
                (s, k, g)
            })
            .collect();
        let k: usize = r.iter().map(|r| r.1).sum();
        let s: f64 = r.iter().map(|r| r.0).sum();
        let mut g: Vec<f32> = r.into_iter().flat_map(|r| r.2).collect();
        if g.is_empty() {
            return (0.0, 0.0);
        }
        let mitad = g.len() / 2;
        let tope = self.p.peso_geo * robusto(f32::MAX, e.escala, e.tope).0 + self.p.peso_foto * robusto(f32::MAX, 1.5, 4.0).0;
        (1.0 - (s / k as f64) as f32 / tope.max(1e-6), *g.select_nth_unstable_by(mitad, f32::total_cmp).1)
    }
}

/// Cambia las seis primeras filas por las seis últimas.
fn gira(b: &mut [f32], m: usize) {
    let (a, c) = b.split_at_mut(6 * m);
    a.swap_with_slice(c);
}

fn prod64(x: &[f64], y: &[f64]) -> f64 {
    let mut s = [0f64; 8];
    let (a, b) = (x.chunks_exact(8), y.chunks_exact(8));
    let resto: f64 = a.remainder().iter().zip(b.remainder()).map(|(x, y)| x * y).sum();
    for (x, y) in a.zip(b) {
        (0..8).for_each(|k| s[k] += x[k] * y[k]);
    }
    s.iter().sum::<f64>() + resto
}

/// Cholesky (triangular inferior, por filas), por bloques y en paralelo: con 300 fotos son 1.800 incógnitas en cada vuelta.
/// `None` si no es definida positiva.
fn cholesky(mut a: Vec<f64>, n: usize) -> Option<Vec<f64>> {
    const B: usize = 48;
    for k in (0..n).step_by(B) {
        let fin = (k + B).min(n);
        let (arriba, abajo) = a.split_at_mut(fin * n);
        let bloque = &mut arriba[k * n..];
        for i in k..fin {
            let (antes, fila) = bloque.split_at_mut((i - k) * n);
            for j in k..i {
                let fj = &antes[(j - k) * n..];
                fila[j] = (fila[j] - prod64(&fila[k..j], &fj[k..j])) / fj[j];
            }
            let d = fila[i] - prod64(&fila[k..i], &fila[k..i]);
            if !(d > 0.0) {
                return None;
            }
            fila[i] = d.sqrt();
        }
        let m = fin - k;
        let mut panel = vec![0f64; (n - fin) * m];
        panel.par_chunks_mut(m).zip(abajo.par_chunks_mut(n)).for_each(|(p, fila)| {
            for j in k..fin {
                let fj = &bloque[(j - k) * n..];
                fila[j] = (fila[j] - prod64(&fila[k..j], &fj[k..j])) / fj[j];
            }
            p.copy_from_slice(&fila[k..fin]);
        });
        abajo.par_chunks_mut(n).enumerate().with_min_len(4).for_each(|(i, fila)| {
            let pi = &panel[i * m..(i + 1) * m];
            for (v, pj) in fila[fin..=fin + i].iter_mut().zip(panel.chunks_exact(m)) {
                *v -= prod64(pi, pj);
            }
        });
    }
    Some(a)
}

fn sustituye(l: &[f64], n: usize, mut b: Vec<f64>) -> Vec<f64> {
    for i in 0..n {
        let s: f64 = l[i * n..i * n + i].iter().zip(&b).map(|(x, y)| x * y).sum();
        b[i] = (b[i] - s) / l[i * n + i];
    }
    for i in (0..n).rev() {
        b[i] /= l[i * n + i];
        let v = b[i];
        b[..i].iter_mut().zip(&l[i * n..i * n + i]).for_each(|(b, l)| *b -= v * l);
    }
    b
}

fn cholesky32(mut a: Vec<f32>, n: usize) -> Option<Vec<f32>> {
    for i in 0..n {
        let (antes, fila) = a.split_at_mut(i * n);
        for j in 0..i {
            let fj = &antes[j * n..j * n + j + 1];
            fila[j] = (fila[j] - prod(&fila[..j], &fj[..j])) / fj[j];
        }
        let d = fila[i] - prod(&fila[..i], &fila[..i]);
        if !(d > 0.0) {
            return None;
        }
        fila[i] = d.sqrt();
    }
    Some(a)
}

fn sustituye32(l: &[f32], n: usize, b: &mut [f32]) {
    for i in 0..n {
        b[i] = (b[i] - prod(&l[i * n..i * n + i], &b[..i])) / l[i * n + i];
    }
    for i in (0..n).rev() {
        b[i] /= l[i * n + i];
        let v = b[i];
        eje(-v, &l[i * n..i * n + i], &mut b[..i]);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const W: usize = 256;
    const H: usize = 192;
    const K: Intrinsics = Intrinsics { fx: 380.0, fy: 380.0, cx: 256.0, cy: 192.0 };

    /// Superficie ondulada z = 0,03·sen(6x)·cos(5y) + 0,6 vista por una cámara, con dibujo fijo a ella.
    fn dibujo(p: DVec3) -> f64 {
        let (x, y) = (p.x * 90.0, p.y * 90.0);
        128.0 + 45.0 * (x.sin() * (0.7 * y).cos()) + 40.0 * ((0.33 * x + 1.0).cos() * (0.41 * y + 0.4 * x).sin()) + 25.0 * (2.1 * x + 1.7 * y).sin()
    }
    fn corta(pose: &Rigida, rayo: DVec3) -> (f64, DVec3) {
        let (o, d) = (pose.t, pose.r * rayo);
        let mut t = 0.6;
        for _ in 0..30 {
            let p = o + d * t;
            t -= (p.z - (0.6 + 0.03 * (6.0 * p.x).sin() * (5.0 * p.y).cos())) / d.z;
        }
        (t, o + d * t)
    }
    fn mira(i: usize) -> Rigida {
        let a = i as f64 * 1.05;
        let t = DVec3::new(0.2 * a.cos(), 0.16 * a.sin(), 0.02 * (2.0 * a).sin());
        let z = (DVec3::new(0.0, 0.0, 0.6) - t).normalize();
        let x = DVec3::Y.cross(z).normalize();
        Rigida { r: DMat3::from_cols(x, z.cross(x), z), t }
    }
    /// `sesgo`: error relativo suave de la profundidad, distinto en cada foto.
    fn captura(par: Parametros, n: usize, deriva: f64, sesgo: f64, ganancia: bool) -> (Ajuste, Vec<Rigida>) {
        let mut a = Ajuste::nuevo(par);
        let verdad: Vec<Rigida> = (0..n).map(mira).collect();
        for (i, p) in verdad.iter().enumerate() {
            let ray = |u: f64, v: f64| DVec3::new((u - K.cx as f64) / K.fx as f64, (v - K.cy as f64) / K.fy as f64, 1.0);
            let prof: Vec<f32> = (0..W * H)
                .map(|k| {
                    let (u, v) = ((k % W) as f64 + 0.5, (k / W) as f64 + 0.5);
                    let e = sesgo * (u / 45.0 + i as f64).sin() * (v / 50.0 + 2.0 * i as f64).cos();
                    (corta(p, ray(2.0 * u, 2.0 * v)).0 * (1.0 + e)) as f32
                })
                .collect();
            let g = if ganancia { 0.7 + 0.1 * (i % 5) as f64 } else { 1.0 };
            let gris: Vec<u8> = (0..4 * W * H).map(|k| (g * dibujo(corta(p, ray((k % (2 * W)) as f64 + 0.5, (k / (2 * W)) as f64 + 0.5)).1)) as u8).collect();
            let f = i as f64;
            let mal = Rigida {
                r: DMat3::from_quat(DQuat::from_scaled_axis(DVec3::new((3.0 * f).sin(), (5.0 * f).cos(), (7.0 * f).sin()) * deriva * 0.6)) * p.r,
                t: p.t + DVec3::new((2.0 * f).sin(), (4.0 * f).cos(), (6.0 * f).sin()) * deriva,
            };
            a.agrega(Foto::nueva(&prof, W, H, &[], &gris, 2 * W, 2 * H, K, mal));
        }
        (a, verdad)
    }
    /// Error medio del punto al que mira cada foto, relativo a la primera.
    fn error(a: &Ajuste, v: &[Rigida]) -> f64 {
        let rel = |x: Rigida, y: Rigida| (x.r.transpose() * y.r, x.r.transpose() * (y.t - x.t));
        let p = DVec3::new(0.0, 0.0, 0.6);
        (1..v.len()).map(|i| {
            let ((r, t), (s, u)) = (rel(a.pose(0).unwrap(), a.pose(i).unwrap()), rel(v[0], v[i]));
            (r * p + t - s * p - u).length()
        }).sum::<f64>() / (v.len() - 1) as f64
    }

    #[test]
    fn corrige_poses_y_profundidad_a_la_vez() {
        let (mut a, v) = captura(Parametros::default(), 6, 0.002, 0.006, true);
        let antes = error(&a, &v);
        let prof = |a: &Ajuste| {
            let mut s = 0.0;
            for i in 0..6 {
                let mut d = vec![1.0f32; W * H];
                a.corrige(i, &mut d, W, H, W);
                for (k, d) in d.iter().enumerate() {
                    let (u, w) = ((k % W) as f64 + 0.5, (k / W) as f64 + 0.5);
                    let e = 0.006 * (u / 45.0 + i as f64).sin() * (w / 50.0 + 2.0 * i as f64).cos();
                    s += ((*d as f64) * (1.0 + e) - 1.0).abs();
                }
            }
            s / (6 * W * H) as f64
        };
        let prof_antes = prof(&a);
        let inf = a.resuelve(&mut |_| true);
        assert_eq!(inf.aplicado, 1, "{inf:?}");
        assert!(error(&a, &v) < 0.35 * antes, "pose {antes} -> {} {inf:?}", error(&a, &v));
        assert!(prof(&a) < 0.6 * prof_antes, "prof {prof_antes} -> {} {inf:?}", prof(&a));
        assert!(inf.geo_despues < inf.geo_antes);
    }

    #[test]
    fn solo_poses_no_toca_la_profundidad() {
        let (mut a, v) = captura(Parametros { corrige_prof: 0, ..Default::default() }, 5, 0.002, 0.0, false);
        let antes = error(&a, &v);
        assert_eq!(a.resuelve(&mut |_| true).aplicado, 1);
        assert!(error(&a, &v) < 0.3 * antes, "{antes} -> {}", error(&a, &v));
        let mut d = vec![0.7f32; 64 * 48];
        a.corrige(2, &mut d, 64, 48, 64);
        assert!(d.iter().all(|x| *x == 0.7));
    }

    #[test]
    fn sin_error_o_cancelado_no_cambia_nada() {
        let (mut a, v) = captura(Parametros::default(), 4, 0.0, 0.0, false);
        a.resuelve(&mut |_| true);
        assert!(error(&a, &v) < 3e-4, "{}", error(&a, &v));
        let (mut a, v) = captura(Parametros::default(), 4, 0.002, 0.0, false);
        let antes = error(&a, &v);
        assert_eq!(a.resuelve(&mut |f| f < 0.3).aplicado, 0);
        assert_eq!(error(&a, &v), antes);
        // Una foto sola, o fotos sin nada en común: ni falla ni corrige.
        let (mut a, _) = captura(Parametros::default(), 1, 0.0, 0.0, false);
        assert_eq!(a.resuelve(&mut |_| true).aplicado, 0);
        assert_eq!(Ajuste::nuevo(Parametros::default()).resuelve(&mut |_| true).aplicado, 0);
    }

    /// Las derivadas de cada fila coinciden con mover un poco las poses y las rejillas.
    #[test]
    fn derivadas_correctas() {
        let (a, _) = captura(Parametros::default(), 2, 0.0002, 0.001, false);
        let (g, p) = (a.rejilla(), a.par);
        let m = muestrea(&a.fotos[0], g, 5);
        let e = Etapa { nivel: 0, escala: 3.0, tope: 1e3, vueltas: 1, con_prof: true };
        let x = Estado { pose: a.fotos.iter().map(|f| f.inicio).collect(), c: vec![vec![0.0; g.nodos()]; 2] };
        let n = g.nodos();
        for mueve in 0..3 {
            let mut dx = Vector { p: vec![0.0; 12], c: vec![vec![0.0; n]; 2] };
            match mueve {
                0 => dx.p.iter_mut().enumerate().for_each(|(i, v)| *v = 1e-4 * (1.7 * i as f64 + 0.4).sin()),
                k => dx.c[k - 1].iter_mut().enumerate().for_each(|(i, v)| *v = 2e-4 * (0.8 * i as f32).sin()),
            }
            let sis = Problema { fotos: &a.fotos, muestras: &[], parejas: &[], grado: &[], g, p: &p };
            let y = sis.mueve(&x, &dx);
            let filas = |x: &Estado, s: &Muestra| {
                let mut f = [None, None];
                residuos(s, &x.c[0], &a.fotos[1], &x.c[1], &relativa(&x.pose[0], &x.pose[1]), g, &p, &e, 1.0, true, &mut f);
                f
            };
            let (mut mal, mut todo, mut k) = ([0f32; 2], [1e-9f32; 2], 0);
            for s in &m {
                let (f, h) = (filas(&x, s), filas(&y, s));
                for q in 0..2 {
                    if let (Some((f, c)), Some((h, _))) = (&f[q], &h[q]) {
                        let pred: f32 = (0..12).map(|i| f.p[i] * dx.p[i] as f32).sum::<f32>() + f.ci * s.celda.valor(&dx.c[0]) + f.cj * c.valor(&dx.c[1]);
                        mal[q] += (h.r - f.r - pred).abs();
                        todo[q] += (h.r - f.r).abs();
                        k += 1;
                    }
                }
            }
            assert!(k > 1000, "{k}");
            // La segunda rejilla no entra en el brillo.
            assert!(mal[0] < 0.12 * todo[0] && (mueve == 2 || mal[1] < 0.12 * todo[1]), "{mueve}: {mal:?} de {todo:?}");
        }
    }

    /// Cada vista repetida cuatro veces con deriva distinta: las vecinas no pueden ser solo las copias.
    #[test]
    fn vecinas_separadas() {
        let (mut a, verdad) = captura(Parametros::default(), 10, 0.0, 0.0, false);
        let unas = std::mem::take(&mut a.fotos);
        for f in unas {
            for k in 0..4 {
                let inicio = Rigida { t: f.inicio.t + DVec3::splat(k as f64 * 0.001), ..f.inicio };
                a.agrega(Foto { w: f.w, h: f.h, logd: f.logd.clone(), fiable: f.fiable.clone(), k: f.k, piramide: Vec::new(), inicio });
            }
        }
        let pares = elige_parejas(&a.fotos, 8);
        assert_eq!(verdad.len(), 10);
        for i in 0..40 {
            let otras = pares.iter().filter(|(a, b)| (*a == i || *b == i) && a / 4 != b / 4).count();
            assert!(otras >= 4, "la foto {i} solo se une a {otras} de otros sitios");
        }
    }

    #[test]
    fn cholesky_resuelve() {
        let n = 9;
        let b: Vec<f64> = (0..n * n).map(|i| ((i * 37 % 11) as f64) / 11.0).collect();
        let a: Vec<f64> = (0..n * n).map(|k| (0..n).map(|q| b[k / n * n + q] * b[k % n * n + q]).sum::<f64>() + if k / n == k % n { 1.0 } else { 0.0 }).collect();
        let x: Vec<f64> = (0..n).map(|i| i as f64 - 3.0).collect();
        let y: Vec<f64> = (0..n).map(|i| (0..n).map(|j| a[i * n + j] * x[j]).sum()).collect();
        let z = sustituye(&cholesky(a.clone(), n).unwrap(), n, y.clone());
        assert!(z.iter().zip(&x).all(|(a, b)| (a - b).abs() < 1e-9));
        let mut w: Vec<f32> = y.iter().map(|v| *v as f32).collect();
        sustituye32(&cholesky32(a.iter().map(|v| *v as f32).collect(), n).unwrap(), n, &mut w);
        assert!(w.iter().zip(&x).all(|(a, b)| (*a as f64 - b).abs() < 1e-2));
        assert!(cholesky(vec![1.0, 2.0, 2.0, 1.0], 2).is_none());
        // Más de un bloque.
        let n = 131;
        let a: Vec<f64> = (0..n * n).map(|k: usize| 1.0 / (1.0 + (k / n).abs_diff(k % n) as f64) + if k / n == k % n { 3.0 } else { 0.0 }).collect();
        let x: Vec<f64> = (0..n).map(|i| (i as f64 * 0.7).sin()).collect();
        let y: Vec<f64> = (0..n).map(|i| (0..n).map(|j| a[i * n + j] * x[j]).sum()).collect();
        let z = sustituye(&cholesky(a, n).unwrap(), n, y);
        assert!(z.iter().zip(&x).all(|(a, b)| (a - b).abs() < 1e-9));
    }
}
