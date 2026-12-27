//! ¿Tiene una malla paredes dobles o más ruido que otra? Sirve para no cambiar nunca un escaneo por algo peor, sin saber cuál es la forma de verdad.
//!
//! Capa doble: a menos de 3 cm en planta y entre 1,5 y 15 cm por delante o por detrás hay otra superficie que mira al mismo lado. Un objeto real
//! casi nunca lo cumple (el dorso de una tapa mira al revés); dos fusiones que no casan, sí.

use crate::mesh::Mesh;
use glam::{IVec3, Vec3};
use rayon::prelude::*;
use rustc_hash::FxHashMap;

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Capas {
    /// Parte de la superficie con otra capa detrás o delante.
    pub dobles: f32,
    /// Cuánto se aparta la superficie del plano de lo que la rodea a 5 cm (m): mediana.
    pub rugosidad: f32,
    pub area: f32,
}

const ALCANCE: f32 = 0.15;

pub fn mide(m: &Mesh) -> Capas {
    let t: Vec<(Vec3, Vec3, f32)> = m.indices.chunks_exact(3).filter_map(|t| {
        let [a, b, c] = [0, 1, 2].map(|i| Vec3::from(m.positions[t[i] as usize]));
        let n = (b - a).cross(c - a);
        (n.length() > 1e-12).then(|| ((a + b + c) / 3.0, n.normalize(), n.length() / 2.0))
    }).collect();
    let area: f32 = t.iter().map(|t| t.2).sum();
    if t.is_empty() { return Capas::default() }
    // Un punto por cada 2 cm², a intervalos regulares de superficie: no depende de lo finos que sean los triángulos.
    let paso = (area / 600_000.0).max(2e-4);
    let (mut p, mut resto) = (Vec::with_capacity((area / paso) as usize + 1), 0.0);
    for (i, t3) in m.indices.chunks_exact(3).filter(|t| { let [a, b, c] = [0, 1, 2].map(|i| Vec3::from(m.positions[t[i] as usize])); (b - a).cross(c - a).length() > 1e-12 }).enumerate() {
        let [a, b, c] = [0, 1, 2].map(|k| Vec3::from(m.positions[t3[k] as usize]));
        resto += t[i].2;
        let mut k = 0u32;
        while resto >= paso {
            resto -= paso;
            // Repartidos dentro del triángulo (sucesión de baja discrepancia).
            let (mut u, mut v) = ((0.5 + k as f32 * 0.754_877_7).fract(), (0.5 + k as f32 * 0.569_840_3).fract());
            if u + v > 1.0 { (u, v) = (1.0 - u, 1.0 - v) }
            p.push((a + (b - a) * u + (c - a) * v, t[i].1));
            k += 1;
        }
    }
    let celda = |x: Vec3| (x / 0.05).floor().as_ivec3();
    let mut red: FxHashMap<IVec3, Vec<u32>> = FxHashMap::default();
    for (i, q) in p.iter().enumerate() { red.entry(celda(q.0)).or_default().push(i as u32) }
    let cuantos = p.len().min(6000);
    if cuantos < 50 { return Capas { area, ..Default::default() } }
    let r: Vec<(bool, Option<f32>)> = (0..cuantos).into_par_iter().map(|k| {
        let (x, n) = p[k * p.len() / cuantos];
        let c = celda(x);
        let (mut otra, mut cerca) = (0, Vec::new());
        for a in -3..=3 { for b in -3..=3 { for d in -3..=3 {
            let Some(v) = red.get(&(c + IVec3::new(a, b, d))) else { continue };
            for &j in v {
                let (y, m) = p[j as usize];
                let w = y - x;
                let h = w.dot(n);
                if w.length_squared() < 0.0025 { cerca.push(w) }
                if h.abs() > 0.015 && h.abs() < ALCANCE && (w - n * h).length_squared() < 0.0009 && m.dot(n) > 0.8 { otra += 1 }
            }
        } } }
        (otra >= 3, (cerca.len() >= 12).then(|| grosor(&cerca)))
    }).collect();
    let mut e: Vec<f32> = r.iter().filter_map(|r| r.1).collect();
    e.sort_by(f32::total_cmp);
    Capas { dobles: r.iter().filter(|r| r.0).count() as f32 / r.len() as f32, rugosidad: e.get(e.len() / 2).copied().unwrap_or(0.0), area }
}

/// Desviación típica de unos puntos en su dirección más fina.
fn grosor(p: &[Vec3]) -> f32 {
    let n = p.len() as f32;
    let c = p.iter().sum::<Vec3>() / n;
    let mut m = [[0.0f32; 3]; 3];
    for q in p { let d = (*q - c).to_array(); for i in 0..3 { for j in 0..3 { m[i][j] += d[i] * d[j] / n } } }
    // Menor valor propio de una matriz simétrica de 3×3 (fórmula trigonométrica).
    let q = (m[0][0] + m[1][1] + m[2][2]) / 3.0;
    let p2 = (0..3).map(|i| (m[i][i] - q).powi(2)).sum::<f32>() + 2.0 * (m[0][1].powi(2) + m[0][2].powi(2) + m[1][2].powi(2));
    let s = (p2 / 6.0).sqrt();
    if s < 1e-12 { return q.max(0.0).sqrt() }
    let b = glam::Mat3::from_cols_array_2d(&std::array::from_fn(|i| std::array::from_fn(|j| (m[i][j] - if i == j { q } else { 0.0 }) / s)));
    let f = ((b.determinant() / 2.0).clamp(-1.0, 1.0)).acos() / 3.0;
    (q + 2.0 * s * (f + 2.0 * std::f32::consts::PI / 3.0).cos()).max(0.0).sqrt()
}

/// ¿Se puede cambiar `antes` por `ahora`? No, si aparecen paredes dobles, si es claramente más áspera o si se ha perdido superficie.
pub fn vale(antes: &Capas, ahora: &Capas) -> bool {
    ahora.dobles <= antes.dobles + 0.03 && ahora.rugosidad <= antes.rugosidad * 1.6 + 0.0004 && ahora.area >= antes.area * 0.6
}

/// 1 = `ahora` se puede poner en lugar de `antes`; 0 = no: tiene capas dobles, más ruido o le falta superficie. `medidas` (puede ser NULL): dobles y rugosidad
/// (m) de antes, y de ahora.
///
/// # Safety
/// Las mallas son de este núcleo; `medidas` tiene 4 huecos.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_mesh_vale(antes: *const crate::ffi::EscMesh, ahora: *const crate::ffi::EscMesh, medidas: *mut f32) -> u8 {
    if antes.is_null() || ahora.is_null() { return 0 }
    let (Some(a), Some(b)) = (unsafe { (crate::planos::leer(antes), crate::planos::leer(ahora)) }) else { return 0 };
    let (a, b) = (mide(&a), mide(&b));
    if !medidas.is_null() { unsafe { std::slice::from_raw_parts_mut(medidas, 4) }.copy_from_slice(&[a.dobles, a.rugosidad, b.dobles, b.rugosidad]) }
    vale(&a, &b) as u8
}

/// `nueva`, con los colores del vértice de `vieja` más cercano (a menos de unos 12 cm; si no, gris), y qué parte de `vieja` queda cubierta por ella.
pub fn releva(vieja: &Mesh, nueva: &Mesh) -> (Mesh, f32) {
    const CELDA: f32 = 0.06;
    let clave = |p: &[f32; 3]| p.map(|v| (v / CELDA).floor() as i32);
    let indice = |m: &Mesh| {
        let mut h: FxHashMap<[i32; 3], Vec<u32>> = FxHashMap::default();
        m.positions.iter().enumerate().for_each(|(i, p)| h.entry(clave(p)).or_default().push(i as u32));
        h
    };
    let cerca = |h: &FxHashMap<[i32; 3], Vec<u32>>, m: &Mesh, p: &[f32; 3]| {
        let c = clave(p);
        let mut mejor = (f32::MAX, None);
        for d in 0..125 {
            let Some(l) = h.get(&[c[0] + d % 5 - 2, c[1] + d / 5 % 5 - 2, c[2] + d / 25 - 2]) else { continue };
            for &i in l {
                let q = &m.positions[i as usize];
                let e: f32 = (0..3).map(|k| (q[k] - p[k]).powi(2)).sum();
                if e < mejor.0 { mejor = (e, Some(i as usize)) }
            }
        }
        mejor.1.filter(|_| mejor.0 < 0.0144)
    };
    let (hv, hn) = (indice(vieja), indice(nueva));
    let mut sale = nueva.clone();
    sale.colors = nueva.positions.par_iter().map(|p| cerca(&hv, vieja, p).and_then(|i| vieja.colors.get(i).copied()).unwrap_or([150; 3])).collect();
    // Cubierto: por celdas ocupadas, para que cuente igual una zona con muchos vértices que otra aligerada con pocos.
    let celdas: Vec<u32> = hv.values().map(|l| l[0]).collect();
    let si = celdas.par_iter().filter(|&&i| cerca(&hn, nueva, &vieja.positions[i as usize]).is_some()).count();
    (sale, si as f32 / celdas.len().max(1) as f32)
}

/// Malla nueva: `nueva` con los colores de `vieja`. `cubierto` (puede ser NULL): parte de `vieja` que `nueva` también tiene (0 a 1). NULL si alguna está vacía.
///
/// # Safety
/// Las mallas son de este núcleo; `cubierto` se puede escribir o es NULL.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_mesh_releva(vieja: *const crate::ffi::EscMesh, nueva: *const crate::ffi::EscMesh, cubierto: *mut f32) -> *mut crate::ffi::EscMesh {
    if vieja.is_null() || nueva.is_null() { return std::ptr::null_mut() }
    let (a, b) = unsafe { (&(*vieja).mesh, &(*nueva).mesh) };
    if a.positions.is_empty() || b.indices.is_empty() { return std::ptr::null_mut() }
    let (mesh, c) = releva(a, b);
    if !cubierto.is_null() { unsafe { cubierto.write(c) } }
    Box::into_raw(Box::new(crate::ffi::EscMesh { mesh }))
}

#[cfg(test)]
mod pruebas {
    use super::*;

    /// Pared de 1 × 1 m en z, con ruido.
    fn pared(m: &mut Mesh, z: f32, ruido: f32) {
        let (n, b) = (60u32, m.positions.len() as u32);
        for i in 0..=n { for j in 0..=n {
            let r = ((i * 7919 + j * 104_729) % 1000) as f32 / 500.0 - 1.0;
            m.positions.push([i as f32 / n as f32, j as f32 / n as f32, z + ruido * r]);
            m.colors.push([128; 3]);
        } }
        for i in 0..n { for j in 0..n { let q = b + i * (n + 1) + j; m.indices.extend([q, q + n + 1, q + 1, q + 1, q + n + 1, q + n + 2]) } }
    }

    #[test]
    fn releva_pasa_el_color_y_nota_lo_que_falta() {
        let (mut a, mut b) = (Mesh::default(), Mesh::default());
        pared(&mut a, 0.0, 0.0);
        pared(&mut a, 2.0, 0.0);
        a.colors.fill([200, 10, 10]);
        pared(&mut b, 0.05, 0.0);
        let (m, c) = releva(&a, &b);
        assert!(m.colors.iter().all(|c| *c == [200, 10, 10]) && (c - 0.5).abs() < 0.02, "{c}");
        assert!(releva(&a, &a).1 > 0.99);
    }

    #[test]
    fn una_pared_doble_o_ruidosa_no_sustituye_a_una_buena() {
        let hace = |v: &[(f32, f32)]| { let mut m = Mesh::default(); v.iter().for_each(|&(z, r)| pared(&mut m, z, r)); mide(&m) };
        let (buena, doble, aspera, igual) = (hace(&[(0.0, 0.0005)]), hace(&[(0.0, 0.0005), (0.05, 0.0005)]), hace(&[(0.0, 0.006)]), hace(&[(0.001, 0.0006)]));
        assert!(buena.dobles < 0.01 && doble.dobles > 0.9, "{buena:?} {doble:?}");
        assert!((buena.area - 1.0).abs() < 0.05);
        assert!(!vale(&buena, &doble) && !vale(&buena, &aspera) && vale(&buena, &igual), "{aspera:?} {igual:?}");
    }

    /// La tapa de un portátil tiene dos caras a 8 mm, y una caja, a 10 cm: miran al revés, no son capas dobles.
    #[test]
    fn el_dorso_de_un_objeto_no_es_una_capa_doble() {
        let mut m = Mesh::default();
        pared(&mut m, 0.0, 0.0);
        let mut d = Mesh::default();
        pared(&mut d, 0.1, 0.0);
        d.indices.chunks_exact_mut(3).for_each(|t| t.swap(0, 1));
        let n = m.positions.len() as u32;
        m.positions.extend(&d.positions);
        m.colors.extend(&d.colors);
        m.indices.extend(d.indices.iter().map(|i| i + n));
        assert!(mide(&m).dobles < 0.01);
    }
}
