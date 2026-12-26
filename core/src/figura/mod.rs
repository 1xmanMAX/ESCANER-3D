//! La figura de una «foto 3D»: separar a la persona del suelo y los muebles con las máscaras de las fotos, y quedarse con una sola postura.
//!
//! Recorte. Cada máscara es una silueta: lo que es de la persona cae dentro en todas las fotos en las que nada lo tapa. Para cada vértice se mide a
//! cuántos metros queda del contorno en cada foto, se toma un valor bajo pero no el peor (se mueve un poco, y alguna máscara falla) y se cortan los
//! triángulos justo donde ese valor cruza cero. Por eso el borde sale continuo y no a dientes.
//!
//! Postura. Durante los 6–10 s del arco la persona respira y se balancea. Fundir todas las tomas por igual la engorda y le borra las manos: aquí se
//! guardan y se funden al final, y pesan más las hechas cerca de la foto central.

pub mod anade;

use crate::camera::{ColorImage, Intrinsics};
use crate::mesh::Mesh;
use crate::tsdf::{DepthFrame, FusionOptions, TsdfParams, TsdfVolume};
use glam::{Mat4, Vec2, Vec3};
use rayon::prelude::*;
use rustc_hash::FxHashMap;

#[derive(Clone, Copy, Debug)]
pub struct Opciones {
    /// Cuánto puede salirse de la silueta (m): lo que se mueve la persona y lo que recorta de más la máscara en pelo y dedos.
    pub holgura: f32,
    /// Parte de las fotos que pueden dejar fuera un punto sin que cuente.
    pub fallos: f32,
    /// Suelo que se deja alrededor de los pies (m). 0 = nada.
    pub pies: f32,
}

impl Default for Opciones {
    fn default() -> Self {
        Self { holgura: 0.012, fallos: 0.2, pies: 0.12 }
    }
}

/// Máscara de una foto (≠ 0 = figura), con la cámara en sus píxeles.
pub struct Silueta {
    pub w: usize,
    pub h: usize,
    pub k: Intrinsics,
    pub cam_a_mundo: Mat4,
    /// Píxeles hasta el contorno: positivo dentro.
    dist: Vec<f32>,
}

/// Distancia² al píxel marcado más cercano (Felzenszwalb y Huttenlocher, 2012), por filas y columnas.
fn distancia2(si: &[bool], w: usize, h: usize) -> Vec<f32> {
    const INF: f32 = 1e12;
    let fila = |f: &[f32]| -> Vec<f32> {
        let n = f.len();
        let (mut v, mut z, mut k) = (vec![0usize; n], vec![0f32; n + 1], 0);
        (z[0], z[1]) = (-INF, INF);
        for q in 1..n {
            loop {
                let p = v[k];
                let s = ((f[q] + (q * q) as f32) - (f[p] + (p * p) as f32)) / (2 * (q - p)) as f32;
                if s <= z[k] && k > 0 {
                    k -= 1;
                    continue;
                }
                k += 1;
                (v[k], z[k], z[k + 1]) = (q, s, INF);
                break;
            }
        }
        k = 0;
        (0..n).map(|q| {
            while z[k + 1] < q as f32 {
                k += 1;
            }
            (q as f32 - v[k] as f32).powi(2) + f[v[k]]
        }).collect()
    };
    let a: Vec<f32> = si.par_chunks(w).flat_map_iter(|f| fila(&f.iter().map(|b| if *b { 0.0 } else { INF }).collect::<Vec<_>>())).collect();
    let c: Vec<Vec<f32>> = (0..w).into_par_iter().map(|x| fila(&(0..h).map(|y| a[y * w + x]).collect::<Vec<_>>())).collect();
    (0..w * h).map(|i| c[i % w][i / w]).collect()
}

impl Silueta {
    /// `None` si la máscara está vacía o es la foto entera.
    pub fn nueva(mascara: &[u8], w: usize, h: usize, k: Intrinsics, cam_a_mundo: Mat4) -> Option<Self> {
        // A unos 500 píxeles basta: el contorno se interpola.
        let p = (w.max(h) / 500).max(1);
        let (w2, h2) = (w / p, h / p);
        let m: Vec<bool> = (0..w2 * h2).map(|i| mascara[(i / w2 * p + p / 2) * w + i % w2 * p + p / 2] > 127).collect();
        let n = m.iter().filter(|b| **b).count();
        if n < 50 || n * 100 > m.len() * 98 {
            return None;
        }
        let (fuera, dentro) = (distancia2(&m, w2, h2), distancia2(&m.iter().map(|b| !b).collect::<Vec<_>>(), w2, h2));
        let dist = fuera.iter().zip(&dentro).map(|(f, d)| if *f > 0.0 { 0.5 - f.sqrt() } else { d.sqrt() - 0.5 }).collect();
        Some(Self { w: w2, h: h2, k: k.scaled(1.0 / p as f32, 1.0 / p as f32), cam_a_mundo, dist })
    }

    fn lee(&self, x: f32, y: f32) -> f32 {
        let (x, y) = ((x - 0.5).clamp(0.0, self.w as f32 - 1.001), (y - 0.5).clamp(0.0, self.h as f32 - 1.001));
        let (i, a, b) = (y as usize * self.w + x as usize, x.fract(), y.fract());
        (self.dist[i] * (1.0 - a) + self.dist[i + 1] * a) * (1.0 - b) + (self.dist[i + self.w] * (1.0 - a) + self.dist[i + self.w + 1] * a) * b
    }
}

/// Lo que pesan las máscaras más alejadas de la foto central, que pesa 1.
const PESO_LEJOS: f32 = 0.25;

/// La foto más centrada: la que manda en la postura.
fn central(s: &[Silueta]) -> usize {
    let c = |i: usize| s[i].cam_a_mundo.w_axis.truncate();
    let medio = (0..s.len()).map(c).sum::<Vec3>() / s.len() as f32;
    (0..s.len()).min_by(|&a, &b| c(a).distance(medio).total_cmp(&c(b).distance(medio))).unwrap_or(0)
}

/// Metros dentro (+) o fuera (−) de la figura, por vértice.
fn dentro(m: &Mesh, s: &[Silueta], o: &Opciones) -> Vec<f32> {
    let pos: Vec<Vec3> = m.positions.iter().map(|p| Vec3::from(*p)).collect();
    let tol = 0.03;
    let centro = central(s) as f32;
    // (metros, peso, lo ve). NaN = la foto no sabe.
    let votos: Vec<Vec<(f32, f32, bool)>> = s.iter().enumerate().map(|(n, una)| {
        // Las máscaras de lejos (en el recorrido) son de otra postura.
        let peso = PESO_LEJOS + (1.0 - PESO_LEJOS) * (-0.5 * ((n as f32 - centro) / (0.2 * s.len() as f32)).powi(2)).exp();
        let s = una;
        let w2c = s.cam_a_mundo.inverse();
        let cam: Vec<Vec3> = pos.par_iter().map(|p| w2c.transform_point3(*p)).collect();
        let e = 0.5;
        let (dw, dh) = ((s.w as f32 * e) as usize, (s.h as f32 * e) as usize);
        let z = crate::recorte::rasterize(m, &cam, s.k.scaled(e, e), dw, dh);
        cam.par_iter().map(|c| {
            let nada = (f32::NAN, 0.0, false);
            let Some((x, y)) = s.k.project(*c).filter(|(x, y)| c.z > 0.05 && *x >= 0.0 && *y >= 0.0 && *x < s.w as f32 && *y < s.h as f32) else { return nada };
            let d = s.lee(x, y) * c.z / s.k.fx;
            let ve = z[((y * e) as usize).min(dh - 1) * dw + ((x * e) as usize).min(dw - 1)] > c.z - tol;
            // Fuera de la silueta pero tapado por otra cosa (una pierna detrás de una silla): esta foto no sabe.
            if d < 0.0 && !ve { nada } else { (d, peso, ve) }
        }).collect()
    }).collect();
    (0..pos.len()).into_par_iter().map(|i| {
        // Dentro de la silueta pero tapado puede ser la espalda de la persona o la mesa que hay detrás: solo cuenta si nadie lo ve.
        let visto = votos.iter().any(|v| v[i].2);
        let mut v: Vec<(f32, f32)> = votos.iter().map(|v| v[i]).filter(|v| v.0.is_finite() && (v.2 || !visto)).map(|v| (v.0, v.1)).collect();
        if v.is_empty() {
            return -1.0;
        }
        v.sort_by(|a, b| a.0.total_cmp(&b.0));
        let tope = v.iter().map(|v| v.1).sum::<f32>() * o.fallos;
        let mut suma = 0.0;
        v.iter().find(|v| { suma += v.1; suma > tope }).unwrap_or(&v[0]).0 + o.holgura
    }).collect()
}

/// La malla sin la figura, ni lo que la rodea a menos de `margen` metros.
pub fn sin_figura(m: &Mesh, s: &[Silueta], margen: f32) -> Mesh {
    if s.is_empty() || m.indices.is_empty() {
        return m.clone();
    }
    let campo: Vec<f32> = suaviza(m, dentro(m, s, &Opciones { holgura: margen, ..Default::default() }), 3).into_iter().map(|d| -d).collect();
    corta(m, &campo)
}

/// Corta la malla donde `campo` (por vértice) cruza cero y se queda con lo positivo.
pub fn corta(m: &Mesh, campo: &[f32]) -> Mesh {
    let mut out = Mesh::default();
    let (mut de, mut cruce): (Vec<u32>, FxHashMap<(u32, u32), u32>) = (vec![u32::MAX; m.positions.len()], Default::default());
    let color = m.colors.len() == m.positions.len();
    let mut pon = |out: &mut Mesh, i: u32| {
        let i = i as usize;
        if de[i] == u32::MAX {
            de[i] = out.positions.len() as u32;
            out.positions.push(m.positions[i]);
            out.colors.push(if color { m.colors[i] } else { [180; 3] });
        }
        de[i]
    };
    let mut parte = |out: &mut Mesh, a: u32, b: u32| {
        *cruce.entry((a.min(b), a.max(b))).or_insert_with(|| {
            let (a, b) = (a.min(b) as usize, a.max(b) as usize);
            // Sin pegarse a los vértices: saldrían triángulos sin superficie.
            let t = (campo[a] / (campo[a] - campo[b])).clamp(0.02, 0.98);
            out.positions.push(Vec3::from(m.positions[a]).lerp(m.positions[b].into(), t).to_array());
            out.colors.push(if color { std::array::from_fn(|k| (m.colors[a][k] as f32 * (1.0 - t) + m.colors[b][k] as f32 * t) as u8) } else { [180; 3] });
            out.positions.len() as u32 - 1
        })
    };
    for t in m.indices.chunks_exact(3) {
        let si = [0, 1, 2].map(|k| campo[t[k] as usize] > 0.0);
        match si.iter().filter(|b| **b).count() {
            3 => { let q = [0, 1, 2].map(|k| pon(&mut out, t[k])); out.indices.extend(q) }
            1 => {
                let k = si.iter().position(|b| *b).unwrap();
                let (a, b, c) = (t[k], t[(k + 1) % 3], t[(k + 2) % 3]);
                let q = [pon(&mut out, a), parte(&mut out, a, b), parte(&mut out, a, c)];
                out.indices.extend(q);
            }
            2 => {
                let k = si.iter().position(|b| !*b).unwrap();
                let (a, b, c) = (t[k], t[(k + 1) % 3], t[(k + 2) % 3]);
                let (ab, b, c, ac) = (parte(&mut out, a, b), pon(&mut out, b), pon(&mut out, c), parte(&mut out, a, c));
                out.indices.extend([ab, b, c, ab, c, ac]);
            }
            _ => {}
        }
    }
    out.recompute_normals();
    out
}

/// Suaviza un campo por la malla: media con los vecinos, `n` veces.
fn suaviza(m: &Mesh, mut v: Vec<f32>, n: usize) -> Vec<f32> {
    let mut vec: Vec<Vec<u32>> = vec![Vec::new(); v.len()];
    m.indices.chunks_exact(3).for_each(|t| (0..3).for_each(|k| vec[t[k] as usize].extend([t[(k + 1) % 3], t[(k + 2) % 3]])));
    for _ in 0..n {
        v = v.par_iter().zip(&vec).map(|(x, q)| if q.is_empty() { *x } else { 0.5 * x + 0.5 * q.iter().map(|j| v[*j as usize]).sum::<f32>() / q.len() as f32 }).collect();
    }
    v
}

/// ¿Alguna máscara deja claramente fuera este punto? Entonces el hueco es de verdad: entre el brazo y el cuerpo.
fn fondo_visto(p: Vec3, s: &[Silueta]) -> bool {
    let fuera = s.iter().filter(|s| {
        let c = s.cam_a_mundo.inverse().transform_point3(p);
        c.z > 0.05 && s.k.project(c).is_some_and(|(x, y)| x >= 0.0 && y >= 0.0 && x < s.w as f32 && y < s.h as f32 && s.lee(x, y) * c.z / s.k.fx < -0.01)
    }).count();
    fuera * 5 > s.len()
}

/// Alisa la orilla de la malla: la del LiDAR acaba a dientes, de vóxel en vóxel. Cada vértice del borde va hacia la media de sus dos vecinos de borde y
/// luego un poco de vuelta (Taubin), para que no encoja; los de dentro cercanos lo siguen y no se pliega.
fn alisa_borde(m: &mut Mesh, vueltas: usize) {
    let mut cuenta: FxHashMap<(u32, u32), i32> = Default::default();
    for t in m.indices.chunks_exact(3) {
        for k in 0..3 {
            let (a, b) = (t[k], t[(k + 1) % 3]);
            *cuenta.entry((a.min(b), a.max(b))).or_default() += 1;
        }
    }
    let n = m.positions.len();
    let (mut orilla, mut vec): (Vec<Vec<u32>>, Vec<Vec<u32>>) = (vec![vec![]; n], vec![vec![]; n]);
    let mut aristas: Vec<_> = cuenta.into_iter().collect();
    aristas.sort_unstable();
    for ((a, b), c) in aristas {
        for (a, b) in [(a, b), (b, a)] {
            vec[a as usize].push(b);
            if c == 1 { orilla[a as usize].push(b) }
        }
    }
    let mut pos: Vec<Vec3> = m.positions.iter().map(|p| Vec3::from(*p)).collect();
    let antes = pos.clone();
    for v in 0..2 * vueltas {
        let f = if v % 2 == 0 { 0.5 } else { -0.45 };
        pos = pos.par_iter().zip(&orilla).map(|(p, o)| if o.len() == 2 { *p + f * ((pos[o[0] as usize] + pos[o[1] as usize]) * 0.5 - *p) } else { *p }).collect();
    }
    // Lo que se ha movido el borde se reparte hacia dentro, unas pocas aristas.
    let mut mov: Vec<Vec3> = pos.iter().zip(&antes).map(|(a, b)| *a - *b).collect();
    for _ in 0..6 {
        mov = (0..n).into_par_iter().map(|i| if !orilla[i].is_empty() || vec[i].is_empty() { mov[i] } else { 0.9 * vec[i].iter().map(|j| mov[*j as usize]).sum::<Vec3>() / vec[i].len() as f32 }).collect();
    }
    m.positions = antes.iter().zip(&mov).map(|(a, b)| (*a + *b).to_array()).collect();
    m.recompute_normals();
}

/// Huecos de la figura que se tapan (m): donde el LiDAR falla en pelo, ropa oscura o de canto.
const HUECO: f32 = 0.05;

/// La figura sola. `None` si no queda casi nada: mejor lo de antes que nada.
pub fn recorta(m: &Mesh, s: &[Silueta], o: &Opciones) -> Option<Mesh> {
    if s.len() < 3 || m.indices.is_empty() {
        return None;
    }
    let campo = suaviza(m, dentro(m, s, o), 3);
    let solo = crate::edit::remove_loose_parts(&corta(m, &campo), 0.05, 100).0;
    if solo.indices.len() < 300 {
        return None;
    }
    let remata = |mut m: Mesh| {
        crate::huecos::cierra(&mut m, HUECO, &|p, _| fondo_visto(p, s));
        alisa_borde(&mut m, 12);
        Some(m)
    };
    if o.pies <= 0.0 {
        return remata(solo);
    }
    // El suelo: lo que mira hacia arriba a la altura de lo más bajo de la figura.
    let mut y: Vec<f32> = solo.positions.iter().map(|p| p[1]).collect();
    let n = y.len() / 200;
    let bajo = *y.select_nth_unstable_by(n, f32::total_cmp).1;
    let suelo: Vec<bool> = m.positions.iter().zip(&m.normals).map(|(p, n)| (p[1] - bajo).abs() < 0.05 && n[1] > 0.8).collect();
    let mut huella: FxHashMap<(i32, i32), Vec<Vec2>> = Default::default();
    let celda = |p: Vec2| ((p.x / o.pies).floor() as i32, (p.y / o.pies).floor() as i32);
    for p in solo.positions.iter().filter(|p| p[1] < bajo + 0.06) {
        let q = Vec2::new(p[0], p[2]);
        huella.entry(celda(q)).or_default().push(q);
    }
    let campo: Vec<f32> = (0..campo.len()).into_par_iter().map(|i| {
        if !suelo[i] {
            return campo[i];
        }
        let q = Vec2::new(m.positions[i][0], m.positions[i][2]);
        let (a, b) = celda(q);
        let d = (0..9).filter_map(|k| huella.get(&(a + k % 3 - 1, b + k / 3 - 1))).flatten().map(|p| p.distance(q)).fold(f32::MAX, f32::min);
        campo[i].max(o.pies - d.min(1.0))
    }).collect();
    remata(crate::edit::remove_loose_parts(&corta(m, &suaviza(m, campo, 2)), 0.05, 100).0)
}

/// Caja de la figura en metros, con sitio para los brazos y piernas que el LiDAR no vio.
pub fn caja(m: &Mesh, s: &[Silueta]) -> Option<(Vec3, Vec3)> {
    let f = recorta(m, s, &Opciones { pies: 0.0, ..Default::default() })?;
    let (lo, hi) = f.positions.iter().fold((Vec3::MAX, Vec3::MIN), |(l, h), p| (l.min(Vec3::from(*p)), h.max(Vec3::from(*p))));
    Some((lo - Vec3::new(0.15, 0.03, 0.15), hi + Vec3::new(0.15, 0.10, 0.15)))
}

/// Cuánta silueta puede dejar de llenar la figura nueva antes de quedarse con la vieja.
const PIERDE: f32 = 0.02;

/// Parte de la silueta que tapa la figura, de media en las fotos (0–1).
fn llena(f: &Mesh, s: &[Silueta]) -> f32 {
    let v: Vec<f32> = s.iter().step_by((s.len() / 12).max(1)).map(|s| {
        let w2c = s.cam_a_mundo.inverse();
        let cam: Vec<Vec3> = f.positions.iter().map(|p| w2c.transform_point3(Vec3::from(*p))).collect();
        let e = 0.5;
        let (w, h) = ((s.w as f32 * e) as usize, (s.h as f32 * e) as usize);
        let z = crate::recorte::rasterize(f, &cam, s.k.scaled(e, e), w, h);
        let (a, b) = (0..w * h).filter(|i| s.lee(((i % w) as f32 + 0.5) / e, ((i / w) as f32 + 0.5) / e) > 0.0).fold((0, 0), |(a, b), i| (a + z[i].is_finite() as usize, b + 1));
        a as f32 / b.max(1) as f32
    }).collect();
    v.iter().sum::<f32>() / v.len().max(1) as f32
}

/// Capas dobles que se admiten de más sobre las que ya tenía la figura (0–1): entera y completada. Medido con el maniquí de persona.py, la figura
/// entera gana 3 puntos si está quieta (pliegues y cantos) y 14 si se mueve.
const CAPAS_MAS: (f32, f32) = (0.07, 0.02);

/// Qué se hace con la figura que dan las fotos.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Modo {
    /// Cambiarla entera: algo quieto.
    Entera,
    /// Poner solo lo que falta y dejar intacto lo que ya hay: una persona, que se mueve.
    Falta,
}

/// La malla del escaneo con la figura completada por `nueva`, sin mover nada de lo que había. `Err` = por qué no.
pub fn completa(m: &Mesh, nueva: &Mesh, s: &[Silueta]) -> Result<Mesh, String> {
    let o = Opciones { pies: 0.0, ..Default::default() };
    let f = recorta(nueva, s, &o).ok_or("la figura de las fotos sale casi vacía")?;
    let r = anade::completa(m, &f, s).ok_or("las fotos no añaden nada a la figura")?;
    if let (Some(antes), Some(ahora)) = (recorta(m, s, &o), recorta(&r, s, &o)) {
        let (a, b) = (anade::capas(&antes), anade::capas(&ahora));
        if b > a + CAPAS_MAS.1 {
            return Err(format!("la figura sale con dos capas ({:.1} % frente a {:.1} %)", 100.0 * b, 100.0 * a));
        }
    }
    Ok(r)
}

/// La malla del escaneo con la figura cambiada por la de `nueva`. `Err` si la nueva sale casi vacía, tapa menos silueta que la de antes o
/// tiene capas dobles.
/// `nueva` puede traer también suelo y muebles: se recorta igual.
pub fn cambia(m: &Mesh, nueva: &Mesh, s: &[Silueta]) -> Result<Mesh, String> {
    let o = Opciones { pies: 0.0, ..Default::default() };
    let f = recorta(nueva, s, &o).ok_or("la figura de las fotos sale casi vacía")?;
    // Salvaguarda: si llena menos silueta que la de antes, es que las fotos no concuerdan (se ha movido demasiado, todo liso, poca luz).
    if let Some(antes) = recorta(m, s, &o) {
        if llena(&f, s) < llena(&antes, s) - PIERDE {
            return Err("las fotos no concuerdan: la figura sale con más huecos que la del LiDAR".into());
        }
        let (a, b) = (anade::capas(&antes), anade::capas(&f));
        if b > a + CAPAS_MAS.0 {
            return Err(format!("se ha movido: la figura sale con dos capas ({:.1} % frente a {:.1} %)", 100.0 * b, 100.0 * a));
        }
    }
    // De la malla del escaneo, todo lo que no es la figura.
    let fuera: Vec<f32> = suaviza(m, dentro(m, s, &o), 3).into_iter().map(|d| -d).collect();
    let mut r = corta(m, &fuera);
    let n = r.positions.len() as u32;
    r.positions.extend(&f.positions);
    r.colors.extend(&f.colors);
    r.indices.extend(f.indices.iter().map(|i| i + n));
    r.recompute_normals();
    Ok(r)
}

/// Foto en color ya reducida.
pub struct Color {
    pub w: usize,
    pub h: usize,
    pub rgb: Vec<u8>,
    pub k: Intrinsics,
    pub cam_a_mundo: Mat4,
}

/// Color de cada vértice: media de las tres fotos que lo ven mejor (de frente, de cerca y con la postura de la central).
pub fn colorea(m: &mut Mesh, fotos: &[Color]) {
    let pos: Vec<Vec3> = m.positions.iter().map(|p| Vec3::from(*p)).collect();
    let mut mejor: Vec<[(f32, [f32; 3]); 3]> = vec![[(0.0, [180.0; 3]); 3]; pos.len()];
    for (n, f) in fotos.iter().enumerate() {
        let cerca = (-0.5 * ((n as f32 - 0.5 * fotos.len() as f32) / (0.3 * fotos.len() as f32)).powi(2)).exp();
        let (w2c, ojo) = (f.cam_a_mundo.inverse(), f.cam_a_mundo.w_axis.truncate());
        let cam: Vec<Vec3> = pos.par_iter().map(|p| w2c.transform_point3(*p)).collect();
        let e = 0.5;
        let (dw, dh) = ((f.w as f32 * e) as usize, (f.h as f32 * e) as usize);
        let z = crate::recorte::rasterize(m, &cam, f.k.scaled(e, e), dw, dh);
        mejor.par_iter_mut().enumerate().for_each(|(i, b)| {
            let Some((x, y)) = f.k.project(cam[i]).filter(|(x, y)| cam[i].z > 0.05 && *x >= 1.0 && *y >= 1.0 && *x < f.w as f32 - 1.0 && *y < f.h as f32 - 1.0) else { return };
            if z[((y * e) as usize).min(dh - 1) * dw + ((x * e) as usize).min(dw - 1)] < cam[i].z - 0.012 {
                return;
            }
            let d = ojo - pos[i];
            let nota = (Vec3::from(m.normals[i]).dot(d) / d.length()).max(0.02) * cerca / d.length_squared();
            let peor = (0..3).min_by(|&a, &c| b[a].0.total_cmp(&b[c].0)).unwrap();
            if nota > b[peor].0 {
                let j = (y as usize * f.w + x as usize) * 3;
                b[peor] = (nota, std::array::from_fn(|k| f.rgb[j + k] as f32));
            }
        });
    }
    m.colors = mejor.into_iter().map(|b| {
        let t: f32 = b.iter().map(|b| b.0).sum();
        if t > 0.0 { std::array::from_fn(|k| (b.iter().map(|b| b.0 * b.1[k]).sum::<f32>() / t) as u8) } else { [180; 3] }
    }).collect();
}

/// Rehace la figura con fotogrametría y devuelve la malla del escaneo con ella puesta. `Ok(None)` = cancelado.
#[cfg(feature = "densa")]
pub fn afina(dataset: &std::path::Path, m: &Mesh, modo: Modo, sigue: &dyn Fn(f32) -> bool) -> Result<Option<Mesh>, String> {
    use crate::densa;
    let s = lee_siluetas(dataset, &dataset.join("masks"))?;
    let Some(c) = caja(m, &s) else { return Err("no se distingue la figura con las máscaras".into()) };
    let a = densa::Ajustes { caja: Some(c), ..Default::default() };
    let quienes = crate::colmap::read_photos(dataset)?;
    let mut fotos = densa::lee_fotos(dataset, a.lado)?;
    if fotos.len() < 6 || fotos.len() > 60 || fotos.iter().any(|f| (f.w, f.h) != (fotos[0].w, fotos[0].h)) {
        return Err("hacen falta entre 6 y 60 fotos del mismo tamaño".into());
    }
    let gpu = densa::gpu::Gpu::nueva()?;
    let Some(d) = densa::reconstruye(&gpu, &mut fotos, Some(m), &[], &a, &|x| sigue(0.9 * x)) else { return Ok(None) };
    drop(gpu);
    if d.indices.is_empty() {
        return Err("las fotos no coinciden en ninguna superficie".into());
    }
    termina(m, &d, modo, &s, &quienes, &fotos.iter().map(|f| f.cam_a_mundo).collect::<Vec<_>>(), dataset, &|x| sigue(0.9 + 0.1 * x))
}

/// Después de la fotogrametría: aligera, colorea con las fotos (`poses`: las que ha dejado ella) y cambia la figura.
#[allow(clippy::too_many_arguments)]
pub fn termina(m: &Mesh, densa: &Mesh, modo: Modo, s: &[Silueta], quienes: &[crate::colmap::Photo], poses: &[Mat4], dataset: &std::path::Path, sigue: &dyn Fn(f32) -> bool) -> Result<Option<Mesh>, String> {
    let mut d = densa.clone();
    d.recompute_normals();
    let mut r = match modo {
        // Se aligera después de cortar: con triángulos grandes la costura no encajaría.
        Modo::Falta => completa(m, &d, s)?,
        Modo::Entera => {
            let mut d = crate::simplificar::simplificar(&d, crate::simplificar::ParamsLigera { error_max: 0.0005, color_max: -1.0, ..Default::default() });
            d.recompute_normals();
            d
        }
    };
    if !sigue(0.3) {
        return Ok(None);
    }
    let color: Vec<Color> = quienes.par_iter().zip(poses).map(|(q, pose)| {
        let i = crate::textura::lee_jpeg(&dataset.join("images").join(&q.name))?;
        let p = (i.w.max(i.h) / 1000).max(1);
        let (w, h) = (i.w / p, i.h / p);
        let rgb = (0..w * h * 3).map(|j| {
            let (x, y) = (j / 3 % w * p, j / 3 / w * p);
            ((0..p * p).map(|t| i.rgb[((y + t / p) * i.w + x + t % p) * 3 + j % 3] as u32).sum::<u32>() / (p * p) as u32) as u8
        }).collect();
        Ok(Color { w, h, rgb, k: q.intrinsics.scaled(w as f32 / q.width as f32, h as f32 / q.height as f32), cam_a_mundo: *pose })
    }).collect::<Result<_, String>>()?;
    colorea(&mut r, &color);
    if !sigue(0.7) {
        return Ok(None);
    }
    if modo == Modo::Falta {
        // Lo que había conserva también su color.
        let n = m.colors.len().min(m.positions.len());
        r.colors[..n].copy_from_slice(&m.colors[..n]);
        return Ok(Some(r));
    }
    cambia(m, &r, s).map(Some)
}

/// Las tomas de un arco, para fundirlas al terminar con una postura.
#[derive(Default)]
pub struct Tomas {
    tomas: Vec<Toma>,
}

struct Toma {
    prof: Vec<f32>,
    conf: Vec<u8>,
    w: usize,
    h: usize,
    k: Intrinsics,
    pose: Mat4,
    seg: f64,
    color: Option<(Vec<u8>, usize, usize)>,
}

impl Tomas {
    /// Copia una toma. `bgra`: color ya reducido, con el mismo encuadre.
    #[allow(clippy::too_many_arguments)]
    pub fn agrega(&mut self, prof: Vec<f32>, conf: Vec<u8>, w: usize, h: usize, k: Intrinsics, pose: Mat4, seg: f64, color: Option<(Vec<u8>, usize, usize)>) {
        self.tomas.push(Toma { prof, conf, w, h, k, pose, seg, color });
    }

    pub fn cuantas(&self) -> usize {
        self.tomas.len()
    }

    /// Funde con más peso cerca del segundo `centro`: campana de `sigma` segundos sobre un `fondo` (0–1) para lo que solo se vio lejos de él.
    ///
    /// Que haya superficie lo deciden todas las tomas por igual, con el mismo mínimo que un escaneo; dónde cae, las cercanas. Con un solo volumen, el
    /// mínimo quitaría superficie buena vista de lejos o dejaría pasar puntos vistos una vez.
    pub fn funde(&self, centro: f64, sigma: f64, fondo: f32, voxel: f32, banda: f32) -> Mesh {
        let nuevo = || TsdfVolume::new(TsdfParams { voxel_size: voxel, truncation: banda.max(3.0 * voxel), min_depth: 0.2, max_depth: 5.0, max_weight: 250.0, ..Default::default() });
        let (mut vol, mut hay, base) = (nuevo(), nuevo(), FusionOptions::default());
        let pesos: Vec<f32> = self.tomas.iter().map(|t| (fondo + (1.0 - fondo) * (-0.5 * ((t.seg - centro) / sigma).powi(2)).exp() as f32).max(1e-3)).collect();
        // Los pesos se guardan en pasos enteros y con un tope de 255: que entre todas las tomas se queden cerca sin pasarlo.
        let escala = 220.0 / pesos.iter().sum::<f32>().max(1e-3);
        for (t, p) in self.tomas.iter().zip(pesos) {
            for (v, p) in [(&mut vol, escala * p), (&mut hay, 1.0)] {
                v.options = FusionOptions { confidence_weight: base.confidence_weight.map(|c| c * p), ..base };
                v.integrate(&DepthFrame { depth: &t.prof, width: t.w, height: t.h, stride: t.w, confidence: (!t.conf.is_empty()).then_some((&t.conf[..], t.w)), min_confidence: 0, intrinsics: t.k, cam_to_world: t.pose,
                    color: t.color.as_ref().map(|(d, w, h)| ColorImage::Bgra8 { data: d, stride: w * 4, width: *w, height: *h }) });
            }
        }
        for b in 0..vol.blocks.len() {
            let otro = hay.index.get(&vol.coords[b]).map(|i| &hay.blocks[*i as usize]);
            for i in 0..crate::tsdf::BLOCK_VOXELS {
                if otro.is_none_or(|o| o.weight(i) < PESO_MIN) {
                    vol.blocks[b].weight[i] = 0;
                }
            }
        }
        let mut m = crate::edit::remove_loose_parts(&crate::surface_nets::extract_mesh(&vol, 0.0), 0.0, 150).0;
        m.taubin_smooth(3, 0.5, -0.53);
        m
    }
}

/// Peso mínimo para dar superficie, contando todas las tomas por igual: el de un escaneo.
const PESO_MIN: f32 = 0.2;

/// Lee las máscaras de `dataset/masks` (o la carpeta que se diga) de las fotos del dataset.
pub fn lee_siluetas(dataset: &std::path::Path, masks: &std::path::Path) -> Result<Vec<Silueta>, String> {
    let fotos = crate::colmap::read_photos(dataset)?;
    Ok(fotos.par_iter().filter_map(|f| {
        let (m, w, h) = crate::recorte::read_mask(&masks.join(std::path::Path::new(&f.name).with_extension("png")))?;
        Silueta::nueva(&m, w, h, f.intrinsics.scaled(w as f32 / f.width as f32, h as f32 / f.height as f32), f.cam_to_world)
    }).collect())
}

// ───────────────────────────── Para Swift (include/figura.h) ─────────────────────────────

use std::ffi::{CStr, c_char};

/// # Safety
/// Punteros como dice `figura.h`.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_figura_recorta(dataset: *const c_char, malla: *const crate::ffi::EscMesh, holgura: f32, pies: f32) -> *mut crate::ffi::EscMesh {
    let nada = std::ptr::null_mut();
    if dataset.is_null() || malla.is_null() {
        return nada;
    }
    let (Ok(d), Some(mut m)) = (unsafe { CStr::from_ptr(dataset) }.to_str(), unsafe { crate::planos::leer(malla) }) else { return nada };
    m.recompute_normals();
    let d = std::path::Path::new(d);
    let mut o = Opciones::default();
    if holgura > 0.0 {
        o.holgura = holgura;
    }
    if pies >= 0.0 {
        o.pies = pies;
    }
    let Ok(s) = lee_siluetas(d, &d.join("masks")) else { return nada };
    recorta(&m, &s, &o).map_or(nada, |m| crate::planos::entregar(&m))
}

/// # Safety
/// Punteros como dice `figura.h`.
#[cfg(feature = "densa")]
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_figura_afina(
    dataset: *const c_char, malla: *const crate::ffi::EscMesh, modo: i32, progreso: crate::textura_ffi::EscTexturaProgreso, usuario: *mut std::ffi::c_void,
    salida: *mut *mut crate::ffi::EscMesh, error: *mut c_char, cabe: usize,
) -> i32 {
    let falla = |t: &str| {
        if !error.is_null() && cabe > 0 {
            let n = (0..=t.len().min(cabe - 1)).rev().find(|n| t.is_char_boundary(*n)).unwrap_or(0);
            unsafe {
                std::ptr::copy_nonoverlapping(t.as_ptr(), error.cast(), n);
                *error.add(n) = 0;
            }
        }
        -1
    };
    if dataset.is_null() || malla.is_null() || salida.is_null() {
        return falla("faltan datos");
    }
    unsafe { *salida = std::ptr::null_mut() };
    let (Ok(d), Some(mut m)) = (unsafe { CStr::from_ptr(dataset) }.to_str(), unsafe { crate::planos::leer(malla) }) else { return falla("faltan datos") };
    m.recompute_normals();
    let sigue = |x: f32| progreso.is_none_or(|f| unsafe { f(x, usuario) } != 0);
    match afina(std::path::Path::new(d), &m, if modo == 0 { Modo::Entera } else { Modo::Falta }, &sigue) {
        Ok(Some(m)) => {
            unsafe { *salida = crate::planos::entregar(&m) };
            0
        }
        Ok(None) => 1,
        Err(e) => falla(&e),
    }
}

#[unsafe(no_mangle)]
pub extern "C" fn esc_tomas_new() -> *mut Tomas {
    Box::into_raw(Box::default())
}

/// # Safety
/// `t` de `esc_tomas_new`, o NULL.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_tomas_free(t: *mut Tomas) {
    if !t.is_null() {
        drop(unsafe { Box::from_raw(t) });
    }
}

/// # Safety
/// `f` como en `esc_scanner_integrate`.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_tomas_add(t: *mut Tomas, f: *const crate::ffi::EscDepthFrame, segundo: f64) -> i32 {
    let (Some(t), false) = (unsafe { t.as_mut() }, f.is_null()) else { return -1 };
    let Some(d) = (unsafe { crate::ffi::depth_frame(&*f) }) else { return -1 };
    let junta = |w: usize, h: usize, s: usize| (0..h).flat_map(move |y| y * s..y * s + w);
    let prof = junta(d.width, d.height, d.stride).map(|i| d.depth[i]).collect();
    let conf = d.confidence.map_or(Vec::new(), |(c, s)| junta(d.width, d.height, s).map(|i| c[i]).collect());
    // Color a la mitad de la profundidad por dos: 512×384 como mucho.
    let color = d.color.as_ref().map(|c| {
        let (w, h) = (d.width * 2, d.height * 2);
        let px = (0..w * h).flat_map(|i| {
            let q = c.sample_normalized((i % w) as f32 / w as f32 + 0.5 / w as f32, (i / w) as f32 / h as f32 + 0.5 / h as f32).unwrap_or([128.0; 3]);
            [q[2] as u8, q[1] as u8, q[0] as u8, 255]
        }).collect();
        (px, w, h)
    });
    t.agrega(prof, conf, d.width, d.height, d.intrinsics, d.cam_to_world, segundo, color);
    t.cuantas() as i32
}

/// # Safety
/// `t` válido.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_tomas_funde(t: *const Tomas, centro: f64, sigma: f64, fondo: f32, voxel: f32, banda: f32) -> *mut crate::ffi::EscMesh {
    let Some(t) = (unsafe { t.as_ref() }).filter(|t| t.cuantas() > 0) else { return std::ptr::null_mut() };
    let o = |v: f32, d: f32| if v > 0.0 { v } else { d };
    let m = t.funde(centro, if sigma > 0.0 { sigma } else { 1.0 }, if fondo >= 0.0 { fondo } else { 0.05 }, o(voxel, 0.006), o(banda, 0.03));
    if m.indices.is_empty() { std::ptr::null_mut() } else { crate::planos::entregar(&m) }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn distancia_exacta() {
        let (w, h) = (23, 17);
        let si: Vec<bool> = (0..w * h).map(|i| (i % w == 4 && i / w == 5) || (i % w == 18 && i / w == 12)).collect();
        for (i, d) in distancia2(&si, w, h).into_iter().enumerate() {
            let q = |x: i32, y: i32| ((i % w) as i32 - x).pow(2) + ((i / w) as i32 - y).pow(2);
            assert_eq!(d as i32, q(4, 5).min(q(18, 12)));
        }
    }

    /// Poste de 20 cm de radio y 1,2 m de alto sobre un suelo, con una caja pegada; todo en una malla unida.
    fn escena() -> (Mesh, Vec<Silueta>) {
        let mut vol = TsdfVolume::new(TsdfParams { voxel_size: 0.01, truncation: 0.04, ..Default::default() });
        let k = Intrinsics { fx: 200.0, fy: 200.0, cx: 128.0, cy: 96.0 };
        let mut s = Vec::new();
        for i in 0..15 {
            let a = (i as f32 / 14.0 - 0.5) * 1.6;
            let eye = Vec3::new(2.2 * a.sin(), 1.0, 2.2 * a.cos());
            let z = (Vec3::Y * 0.5 - eye).normalize();
            let x = z.cross(Vec3::Y).normalize();
            let pose = Mat4::from_cols(x.extend(0.0), z.cross(x).extend(0.0), z.extend(0.0), eye.extend(1.0));
            let (mut d, mut m) = (vec![0f32; 256 * 192], vec![0u8; 256 * 192]);
            for j in 0..256 * 192 {
                let r = pose.transform_vector3(Vec3::new(((j % 256) as f32 + 0.5 - k.cx) / k.fx, ((j / 256) as f32 + 0.5 - k.cy) / k.fy, 1.0));
                let mut t = if r.y < 0.0 { -eye.y / r.y } else { 9.0 };
                // Caja de 40 cm pegada por la derecha.
                let (lo, hi) = ((Vec3::new(0.2, 0.0, -0.2) - eye) / r, (Vec3::new(0.6, 0.4, 0.2) - eye) / r);
                let (n, f) = (lo.min(hi).max_element(), lo.max(hi).min_element());
                if n < f { t = t.min(n) }
                let (a, b, c) = (r.x * r.x + r.z * r.z, eye.x * r.x + eye.z * r.z, eye.x * eye.x + eye.z * eye.z - 0.04);
                let q = b * b - a * c;
                if q > 0.0 {
                    let u = (-b - q.sqrt()) / a;
                    if u < t && (0.0..1.2).contains(&(eye.y + r.y * u)) { (t, m[j]) = (u, 255) }
                }
                d[j] = if t < 5.0 { t } else { 0.0 };
            }
            vol.integrate(&DepthFrame { depth: &d, width: 256, height: 192, stride: 256, confidence: None, min_confidence: 0, intrinsics: k, cam_to_world: pose, color: None });
            s.push(Silueta::nueva(&m, 256, 192, k, pose).unwrap());
        }
        (crate::surface_nets::extract_mesh(&vol, 0.5), s)
    }

    #[test]
    fn separa_del_suelo_y_de_lo_pegado() {
        let (m, s) = escena();
        let f = recorta(&m, &s, &Opciones { pies: 0.0, ..Default::default() }).unwrap();
        let radio = |p: &[f32; 3]| p[0].hypot(p[2]);
        // Nada de la caja ni del suelo, salvo la holgura; y el poste, de arriba abajo.
        assert!(f.positions.iter().all(|p| radio(p) < 0.25), "{}", f.positions.iter().map(radio).fold(0.0, f32::max));
        assert!(f.positions.iter().any(|p| p[1] > 1.15) && f.positions.iter().any(|p| p[1] < 0.05));
        // Con pies, un ruedo de suelo de 12 cm y no más.
        let g = recorta(&m, &s, &Opciones::default()).unwrap();
        let r = g.positions.iter().filter(|p| p[1] < 0.02).map(radio).fold(0.0, f32::max);
        assert!((0.27..0.40).contains(&r), "{r}");
        assert!(recorta(&m, &s[..2], &Opciones::default()).is_none());
    }

    #[test]
    fn cambia_la_figura_y_deja_lo_demas() {
        let (m, s) = escena();
        let c = caja(&m, &s).unwrap();
        assert!(c.0.x < -0.3 && c.1.x > 0.3 && c.1.y > 1.2 && c.1.x < 0.45, "{c:?}");
        // La nueva: la misma, 1 cm más gruesa y en rojo.
        let mut n = m.clone();
        for (p, c) in n.positions.iter_mut().zip(&mut n.colors) {
            let r = p[0].hypot(p[2]);
            if r < 0.24 && p[1] > 0.05 { (p[0], p[2]) = (p[0] * 1.05, p[2] * 1.05) }
            *c = [255, 0, 0];
        }
        n.recompute_normals();
        let f = cambia(&m, &n, &s).unwrap();
        let rojo = |i: usize| f.colors[i] == [255, 0, 0];
        // Rojo solo el poste; el suelo y la caja, los de antes, y ni rastro del poste viejo.
        assert!((0..f.positions.len()).all(|i| { let p = f.positions[i]; let r = p[0].hypot(p[2]); if rojo(i) { r < 0.27 } else { r > 0.2 || p[1] < 0.03 } }));
        // Con media figura de menos, se queda la de antes.
        let media: Vec<f32> = n.positions.iter().map(|p| 0.6 - p[1]).collect();
        assert!(cambia(&m, &corta(&n, &media), &s).is_err());
        assert!((0..f.positions.len()).filter(|&i| rojo(i)).count() > 1000 && (0..f.positions.len()).filter(|&i| !rojo(i)).count() > 1000);
    }

    /// La función entera, con GPU: un poste con dibujo sobre un suelo, y un escaneo al que le falta una franja del poste. «densa» en el nombre: es lo que
    /// ejecuta metal.yml.
    #[cfg(feature = "densa")]
    #[test]
    fn densa_rehace_la_figura_y_tapa_lo_que_falta() {
        if let Err(e) = crate::densa::gpu::Gpu::nueva() {
            eprintln!("prueba sin hacer: {e}");
            return;
        }
        let (w, h) = (480usize, 360usize);
        let k = Intrinsics { fx: 390.0, fy: 390.0, cx: 240.0, cy: 180.0 };
        let dibujo = |u: f32, v: f32| {
            let f = |e: f32, a: f32| (u * e + a).sin() * (v * e * 1.3 + 2.0 * a).cos();
            (128.0 + 45.0 * f(25.0, 0.3) + 35.0 * f(70.0, 1.1) + 20.0 * f(160.0, 2.0)) as u8
        };
        // Distancia, si es el poste (10 cm de radio, 60 de alto) y tono.
        let mira = |o: Vec3, r: Vec3| {
            let suelo = -o.y / r.y;
            let (a, b, c) = (r.x * r.x + r.z * r.z, o.x * r.x + o.z * r.z, o.x * o.x + o.z * o.z - 0.01);
            let q = b * b - a * c;
            if q > 0.0 {
                let t = (-b - q.sqrt()) / a;
                let p = o + r * t;
                if t > 0.0 && (0.0..0.6).contains(&p.y) { return (t, true, dibujo(0.1 * p.x.atan2(p.z), p.y)) }
            }
            if suelo > 0.0 { let p = o + r * suelo; (suelo, false, dibujo(p.x, p.z)) } else { (9.0, false, 90) }
        };
        let dir = std::env::temp_dir().join(format!("escaner_figura_{}", std::process::id()));
        for d in ["images", "masks", "sparse/0"] { std::fs::create_dir_all(dir.join(d)).unwrap(); }
        std::fs::write(dir.join("sparse/0/cameras.txt"), format!("1 PINHOLE {w} {h} {} {} {} {}\n", k.fx, k.fy, k.cx, k.cy)).unwrap();
        let mut vol = TsdfVolume::new(TsdfParams { voxel_size: 0.008, truncation: 0.03, ..Default::default() });
        let mut lista = String::new();
        for i in 0..10 {
            let a = (i as f32 / 9.0 - 0.5) * 1.2;
            let ojo = Vec3::new(0.9 * a.sin(), 0.5 + 0.03 * (i % 2) as f32, 0.9 * a.cos());
            let z = (Vec3::Y * 0.28 - ojo).normalize();
            let x = z.cross(Vec3::Y).normalize();
            let pose = Mat4::from_cols(x.extend(0.0), z.cross(x).extend(0.0), z.extend(0.0), ojo.extend(1.0));
            let v: Vec<(f32, bool, u8)> = (0..w * h).into_par_iter().map(|j| mira(ojo, pose.transform_vector3(Vec3::new(((j % w) as f32 + 0.5 - k.cx) / k.fx, ((j / w) as f32 + 0.5 - k.cy) / k.fy, 1.0)))).collect();
            let rgb: Vec<u8> = v.iter().flat_map(|v| [v.2; 3]).collect();
            jpeg_encoder::Encoder::new_file(dir.join(format!("images/{i:05}.jpg")), 96).unwrap().encode(&rgb, w as u16, h as u16, jpeg_encoder::ColorType::Rgb).unwrap();
            let mut e = png::Encoder::new(std::fs::File::create(dir.join(format!("masks/{i:05}.png"))).unwrap(), w as u32, h as u32);
            e.set_color(png::ColorType::Grayscale);
            e.write_header().unwrap().write_image_data(&v.iter().map(|v| v.1 as u8 * 255).collect::<Vec<_>>()).unwrap();
            let c = pose.inverse();
            let (q, t) = (glam::Quat::from_mat4(&c), c.w_axis);
            lista += &format!("{} {} {} {} {} {} {} {} 1 {i:05}.jpg\n\n", i + 1, q.w, q.x, q.y, q.z, t.x, t.y, t.z);
            let d: Vec<f32> = v.iter().map(|v| if v.0 < 4.0 { v.0 } else { 0.0 }).collect();
            vol.integrate(&DepthFrame { depth: &d, width: w, height: h, stride: w, confidence: None, min_confidence: 0, intrinsics: k, cam_to_world: pose, color: None });
        }
        std::fs::write(dir.join("sparse/0/images.txt"), lista).unwrap();
        // Al escaneo le falta el poste entre 25 y 40 cm de altura.
        let mut m = crate::surface_nets::extract_mesh(&vol, 0.5);
        let p = m.positions.clone();
        let falta = |i: u32| { let p = p[i as usize]; p[0].hypot(p[2]) < 0.15 && (0.25..0.40).contains(&p[1]) };
        m.indices = m.indices.chunks_exact(3).filter(|t| !t.iter().any(|&i| falta(i))).flatten().copied().collect();
        m.recompute_normals();
        let r = afina(&dir, &m, Modo::Entera, &|_| true);
        let falta = afina(&dir, &m, Modo::Falta, &|_| true);
        let cancelada = afina(&dir, &m, Modo::Falta, &|_| false);
        std::fs::remove_dir_all(&dir).unwrap();
        let r = r.unwrap().unwrap();
        // Solo lo que falta: tapa la franja sin tocar nada de lo que había.
        let f = falta.unwrap().unwrap();
        assert!(f.positions[..m.positions.len()] == m.positions[..] && f.indices[..m.indices.len()] == m.indices[..]);
        assert!(f.positions[m.positions.len()..].iter().filter(|p| p[0].hypot(p[2]) < 0.12 && (0.27..0.38).contains(&p[1])).count() > 20);
        // En la franja, por delante: superficie en su sitio y con el tono de las fotos.
        let nuevos: Vec<f32> = r.positions.iter().filter(|p| p[0].hypot(p[2]) < 0.15 && p[2] > 0.0 && (0.27..0.38).contains(&p[1])).map(|p| (p[0].hypot(p[2]) - 0.1).abs()).collect();
        assert!(nuevos.len() > 100, "{}", nuevos.len());
        assert!(nuevos.iter().sum::<f32>() / (nuevos.len() as f32) < 0.003, "{}", nuevos.iter().sum::<f32>() / nuevos.len() as f32);
        assert!(r.positions.iter().any(|p| p[0].hypot(p[2]) > 0.4) && matches!(cancelada, Ok(None)));
    }

    #[test]
    fn la_orilla_queda_lisa_sin_encoger() {
        // Disco de radio 1 recortado de una rejilla: el borde sale en escalera.
        let n = 41u32;
        let mut m = Mesh::default();
        for i in 0..n * n { m.positions.push([(i % n) as f32 * 0.06 - 1.2, (i / n) as f32 * 0.06 - 1.2, 0.0]); }
        for i in (0..n * (n - 1)).filter(|i| i % n != n - 1) {
            for t in [[i, i + 1, i + n], [i + 1, i + n + 1, i + n]] {
                if t.iter().all(|j| { let p = m.positions[*j as usize]; p[0].hypot(p[1]) < 1.0 }) { m.indices.extend(t) }
            }
        }
        m.recompute_normals();
        let area = |m: &Mesh| m.indices.chunks_exact(3).map(|t| { let q = [0, 1, 2].map(|k| Vec3::from(m.positions[t[k] as usize])); (q[1] - q[0]).cross(q[2] - q[0]).z * 0.5 }).sum::<f32>();
        let largo = |m: &Mesh| { let mut s: std::collections::HashSet<(u32, u32)> = Default::default(); for t in m.indices.chunks_exact(3) { for k in 0..3 { let (a, b) = (t[k], t[(k + 1) % 3]); if !s.remove(&(b, a)) { s.insert((a, b)); } } }
            s.iter().map(|(a, b)| Vec3::from(m.positions[*a as usize]).distance(m.positions[*b as usize].into())).sum::<f32>() };
        let (a0, l0) = (area(&m), largo(&m));
        alisa_borde(&mut m, 12);
        assert!((area(&m) / a0 - 1.0).abs() < 0.02 && largo(&m) < 0.93 * l0, "{} {} · {} {}", a0, area(&m), l0, largo(&m));
        // Ningún triángulo del revés.
        assert!(m.indices.chunks_exact(3).all(|t| { let q = [0, 1, 2].map(|k| Vec3::from(m.positions[t[k] as usize])); (q[1] - q[0]).cross(q[2] - q[0]).z > 0.0 }));
    }

    #[test]
    fn el_corte_cae_donde_cruza_cero() {
        let mut m = Mesh { positions: vec![[0.0; 3], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [1.0, 1.0, 0.0]], indices: vec![0, 1, 2, 1, 3, 2], ..Default::default() };
        m.colors = vec![[0; 3]; 4];
        let c: Vec<f32> = m.positions.iter().map(|p| 0.25 - p[0]).collect();
        let r = corta(&m, &c);
        let area: f32 = r.indices.chunks_exact(3).map(|t| { let q = [0, 1, 2].map(|k| Vec3::from(r.positions[t[k] as usize])); (q[1] - q[0]).cross(q[2] - q[0]).z * 0.5 }).sum();
        assert!((area - 0.25).abs() < 1e-5 && r.positions.iter().all(|p| p[0] < 0.2501));
    }

    #[test]
    fn cerca_del_centro_manda() {
        // Una pared que se mueve 2 cm durante el arco: la malla se queda donde estaba en el centro.
        let k = Intrinsics { fx: 100.0, fy: 100.0, cx: 64.0, cy: 48.0 };
        let mut t = Tomas::default();
        for i in 0..21 {
            t.agrega(vec![1.0 + 0.002 * i as f32; 128 * 96], vec![], 128, 96, k, Mat4::IDENTITY, i as f64 * 0.4, None);
        }
        let z = |m: Mesh| m.positions.iter().map(|p| p[2]).sum::<f32>() / m.positions.len() as f32;
        let (a, b) = (z(t.funde(2.0, 0.6, 0.02, 0.01, 0.05)), z(t.funde(2.0, 1e6, 0.02, 0.01, 0.05)));
        assert!((a - 1.01).abs() < 0.003 && (b - 1.02).abs() < 0.003, "{a} {b}");
    }
}
