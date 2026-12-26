//! Pone en una malla las caras planas (una pantalla, una tapa) halladas en otra. La fotogrametría no mide un cristal negro o con brillo: lo que saca ahí
//! son ondas y láminas sueltas. En la malla del LiDAR, `elementos` sí encuentra su plano y su contorno; esto quita lo uno y pone lo otro.

use crate::mesh::Mesh;
use glam::Vec3;
use rayon::prelude::*;

/// Rectángulo plano. `x` e `y`, unitarios; `medio`, la mitad de sus lados (m); `n`, hacia fuera.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct CaraPlana {
    pub centro: [f32; 3],
    pub x: [f32; 3],
    pub y: [f32; 3],
    pub medio: [f32; 2],
    pub n: [f32; 3],
    pub clase: u32,
}

/// Láminas sueltas de un cristal: hasta aquí por delante y por detrás.
const ALCANCE: f32 = 0.03;
/// Una cara tumbada (un teclado, una tableta) tiene cosas encima: por delante, solo el ruido.
const ENCIMA: f32 = 0.006;
const PASO: f32 = 0.005;

/// Malla con esas caras puestas en su sitio. Fuera de sus rectángulos no cambia nada.
pub fn pon(malla: &Mesh, caras: &[CaraPlana]) -> Mesh {
    let mut m = malla.clone();
    m.recompute_normals();
    let con_color = m.colors.len() == m.positions.len();
    let quita: Vec<bool> = m.indices.par_chunks_exact(3).map(|t| {
        let v = [t[0], t[1], t[2]].map(|i| Vec3::from(m.positions[i as usize]));
        let nt = (v[1] - v[0]).cross(v[2] - v[0]).normalize_or_zero();
        caras.iter().any(|c| {
            let (n, delante) = (Vec3::from(c.n), if c.n[1] > 0.7 { ENCIMA } else { ALCANCE });
            v.iter().all(|p| {
                let d = *p - Vec3::from(c.centro);
                let z = d.dot(n);
                // El dorso de una tapa fina también queda cerca, pero mira al otro lado: ese se respeta.
                d.dot(Vec3::from(c.x)).abs() < c.medio[0] + 0.002 && d.dot(Vec3::from(c.y)).abs() < c.medio[1] + 0.002 && z < delante && z > -ALCANCE
                    && (z > -0.002 || nt.dot(n) > 0.2)
            })
        })
    }).collect();
    m.indices = m.indices.chunks_exact(3).zip(&quita).filter(|(_, q)| !**q).flat_map(|(t, _)| t.iter().copied()).collect();
    for c in caras {
        let (o, x, y, n) = (Vec3::from(c.centro), Vec3::from(c.x), Vec3::from(c.y), Vec3::from(c.n));
        let (nx, ny) = ((2.0 * c.medio[0] / PASO).ceil() as u32 + 1, (2.0 * c.medio[1] / PASO).ceil() as u32 + 1);
        if nx < 2 || ny < 2 { continue }
        // El color medio de lo que había; las fotos lo pintan después.
        let (mut suma, mut cuenta) = ([0f32; 3], 0f32);
        if con_color {
            for (p, k) in malla.positions.iter().zip(&malla.colors) {
                let d = Vec3::from(*p) - o;
                if d.dot(n).abs() < ALCANCE && d.dot(x).abs() < c.medio[0] && d.dot(y).abs() < c.medio[1] {
                    (0..3).for_each(|i| suma[i] += k[i] as f32);
                    cuenta += 1.0;
                }
            }
        }
        let color = if cuenta > 0.0 { suma.map(|s| (s / cuenta) as u8) } else { [180; 3] };
        let b = m.positions.len() as u32;
        for i in 0..nx * ny {
            let (u, v) = ((i % nx) as f32 / (nx - 1) as f32 * 2.0 - 1.0, (i / nx) as f32 / (ny - 1) as f32 * 2.0 - 1.0);
            m.positions.push((o + x * (u * c.medio[0]) + y * (v * c.medio[1])).to_array());
            if con_color { m.colors.push(color) }
        }
        let derecho = x.cross(y).dot(n) > 0.0;
        for i in (0..nx * ny).filter(|i| i % nx + 1 < nx && i / nx + 1 < ny) {
            let (p, q, r, s) = (b + i, b + i + 1, b + i + nx, b + i + nx + 1);
            m.indices.extend(if derecho { [p, q, r, q, s, r] } else { [p, r, q, q, r, s] });
        }
    }
    m.recompute_normals();
    m
}

/// # Safety
/// `caras` apunta a `n` caras; `malla` es válida.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_caras_poner(malla: *const crate::ffi::EscMesh, caras: *const CaraPlana, n: u32) -> *mut crate::ffi::EscMesh {
    if malla.is_null() || (caras.is_null() && n > 0) {
        return std::ptr::null_mut();
    }
    let Some(m) = (unsafe { crate::planos::leer(malla) }) else { return std::ptr::null_mut() };
    let c = if n == 0 { &[] } else { unsafe { std::slice::from_raw_parts(caras, n as usize) } };
    crate::planos::entregar(&pon(&m, c))
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Rejilla de `w`×`h` m centrada en `c`, con ejes `x` e `y`, movida `f(u, v)` por la normal.
    fn rejilla(m: &mut Mesh, c: Vec3, x: Vec3, y: Vec3, (w, h): (f32, f32), f: impl Fn(f32, f32) -> f32) {
        let (nx, ny, b, n) = ((w / 0.004) as u32, (h / 0.004) as u32, m.positions.len() as u32, x.cross(y));
        for i in 0..nx * ny {
            let (u, v) = ((i % nx) as f32 * 0.004 - w / 2.0, (i / nx) as f32 * 0.004 - h / 2.0);
            m.positions.push((c + x * u + y * v + n * f(u, v)).to_array());
        }
        for i in (0..nx * ny).filter(|i| i % nx + 1 < nx && i / nx + 1 < ny) {
            m.indices.extend([b + i, b + i + 1, b + i + nx, b + i + 1, b + i + nx + 1, b + i + nx]);
        }
    }

    /// Un monitor con ondas de 1 cm, agujereado y con una lámina suelta 2 cm detrás, sobre una mesa; su dorso, a 15 mm.
    #[test]
    fn la_pantalla_queda_plana_y_entera_y_lo_demas_no_se_toca() {
        let (c, x, y) = (Vec3::new(0.0, 0.25, 0.0), Vec3::X, Vec3::Y);
        let mut m = Mesh::default();
        rejilla(&mut m, c, x, y, (0.5, 0.3), |u, v| 0.01 * (u * 40.0).sin() * (v * 50.0).cos());
        m.indices = m.indices.chunks_exact(3).filter(|t| Vec3::from(m.positions[t[0] as usize]).distance(c) > 0.06).flatten().copied().collect();
        rejilla(&mut m, c - Vec3::Z * 0.02, x, y, (0.2, 0.2), |_, _| 0.0);
        let antes = m.positions.len();
        rejilla(&mut m, c - Vec3::Z * 0.015, -x, y, (0.5, 0.3), |_, _| 0.0);
        rejilla(&mut m, Vec3::new(0.0, 0.09, 0.0), x, -Vec3::Z, (0.8, 0.6), |_, _| 0.0);
        let resto = m.positions[antes..].to_vec();
        let cara = CaraPlana { centro: c.into(), x: x.into(), y: y.into(), medio: [0.25, 0.15], n: [0.0, 0.0, 1.0], clase: 72 };
        let r = pon(&m, &[cara]);
        let usados: std::collections::HashSet<u32> = r.indices.iter().copied().collect();
        let vivos: Vec<Vec3> = usados.iter().map(|i| Vec3::from(r.positions[*i as usize])).collect();
        // Delante del dorso, dentro del contorno, solo queda el plano; y lo cubre todo.
        let frente: Vec<&Vec3> = vivos.iter().filter(|p| p.x.abs() < 0.24 && (p.y - 0.25).abs() < 0.14 && (p.z + 0.015).abs() > 1e-4).collect();
        assert!(frente.iter().all(|p| p.z.abs() < 1e-5), "queda algo fuera del plano");
        for i in 0..200 {
            let q = Vec3::new((i % 20) as f32 * 0.024 - 0.23, 0.115 + (i / 20) as f32 * 0.029, 0.0);
            assert!(frente.iter().any(|p| p.distance(q) < 0.006), "hueco en {q}");
        }
        // El dorso y la mesa, enteros.
        let quedan = resto.iter().filter(|p| vivos.iter().any(|v| v.distance(Vec3::from(**p)) < 1e-6)).count();
        assert!(quedan == resto.len(), "se han perdido {} vértices del dorso o de la mesa", resto.len() - quedan);
    }

    /// Un teclado tumbado con un vaso encima: el vaso se queda.
    #[test]
    fn lo_que_hay_encima_de_una_cara_tumbada_se_queda() {
        let mut m = Mesh::default();
        rejilla(&mut m, Vec3::ZERO, Vec3::X, -Vec3::Z, (0.3, 0.2), |u, _| 0.002 * (u * 60.0).sin());
        let n = m.positions.len() as u32;
        rejilla(&mut m, Vec3::Y * 0.02, Vec3::X, -Vec3::Z, (0.06, 0.06), |_, _| 0.0);
        let r = pon(&m, &[CaraPlana { centro: [0.0; 3], x: [1.0, 0.0, 0.0], y: [0.0, 0.0, -1.0], medio: [0.15, 0.1], n: [0.0, 1.0, 0.0], clase: 73 }]);
        assert_eq!(r.indices.iter().filter(|i| **i >= n && (r.positions[**i as usize][1] - 0.02).abs() < 1e-6).count(), m.indices.iter().filter(|i| **i >= n).count());
    }
}
