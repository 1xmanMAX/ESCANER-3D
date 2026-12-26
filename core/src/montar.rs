//! Preparar una malla que viene de fuera (la fotogrametría de Apple) para las herramientas propias: soldar las costuras de la textura, donde
//! los vértices vienen repetidos, y partir las aristas largas para que el acabado con las fotos tenga vértices que mover.

use crate::mesh::Mesh;
use glam::Vec3;
use rustc_hash::FxHashMap;

/// Une los vértices que están en el mismo sitio (a menos de `d`, redondeando) y quita los triángulos que se quedan en nada.
pub fn suelda(m: &Mesh, d: f32) -> Mesh {
    let mut sitio: FxHashMap<[i64; 3], u32> = Default::default();
    let mut out = Mesh::default();
    let de: Vec<u32> = m
        .positions
        .iter()
        .enumerate()
        .map(|(i, p)| {
            *sitio.entry(p.map(|x| (x as f64 / d as f64).round() as i64)).or_insert_with(|| {
                out.positions.push(*p);
                out.colors.push(m.colors.get(i).copied().unwrap_or([200; 3]));
                out.positions.len() as u32 - 1
            })
        })
        .collect();
    for t in m.indices.chunks_exact(3) {
        let t = [de[t[0] as usize], de[t[1] as usize], de[t[2] as usize]];
        if t[0] != t[1] && t[1] != t[2] && t[2] != t[0] {
            out.indices.extend(t);
        }
    }
    out.recompute_normals();
    out
}

/// Parte por la mitad las aristas de más de `arista`, sin abrir grietas, hasta que no quedan o se llega a `max` triángulos.
pub fn parte(mut m: Mesh, arista: f32, max: usize) -> Mesh {
    for _ in 0..12 {
        let largo = |m: &Mesh, a: u32, b: u32| Vec3::from(m.positions[a as usize]).distance_squared(Vec3::from(m.positions[b as usize]));
        // Un vértice nuevo por arista larga, el mismo para los dos triángulos que la comparten.
        let mut medio: FxHashMap<(u32, u32), u32> = Default::default();
        let tris: Vec<[u32; 3]> = m.indices.chunks_exact(3).map(|t| [t[0], t[1], t[2]]).collect();
        for t in &tris {
            for k in 0..3 {
                let (a, b) = (t[k], t[(k + 1) % 3]);
                let c = (a.min(b), a.max(b));
                if largo(&m, a, b) > arista * arista && !medio.contains_key(&c) {
                    let i = m.positions.len() as u32;
                    let (p, q) = (Vec3::from(m.positions[a as usize]), Vec3::from(m.positions[b as usize]));
                    let (x, y) = (m.colors[a as usize], m.colors[b as usize]);
                    m.positions.push(((p + q) * 0.5).to_array());
                    m.colors.push(std::array::from_fn(|k| ((x[k] as u16 + y[k] as u16) / 2) as u8));
                    medio.insert(c, i);
                }
            }
        }
        if medio.is_empty() {
            break;
        }
        m.indices.clear();
        for t in tris {
            let e = [0, 1, 2].map(|k| medio.get(&(t[k].min(t[(k + 1) % 3]), t[k].max(t[(k + 1) % 3]))).copied());
            match e.iter().flatten().count() {
                0 => m.indices.extend(t),
                3 => {
                    let [a, b, c] = e.map(Option::unwrap);
                    m.indices.extend([t[0], a, c, a, t[1], b, c, b, t[2], a, b, c]);
                }
                1 => {
                    let k = e.iter().position(Option::is_some).unwrap();
                    let (x, y, z, n) = (t[k], t[(k + 1) % 3], t[(k + 2) % 3], e[k].unwrap());
                    m.indices.extend([x, n, z, n, y, z]);
                }
                _ => {
                    // `k`: la arista que queda entera.
                    let k = e.iter().position(Option::is_none).unwrap();
                    let (x, y, z) = (t[k], t[(k + 1) % 3], t[(k + 2) % 3]);
                    let (b, c) = (e[(k + 1) % 3].unwrap(), e[(k + 2) % 3].unwrap());
                    m.indices.extend([b, z, c]);
                    // El cuadrilátero x-y-b-c, por su diagonal corta.
                    if largo(&m, x, b) < largo(&m, y, c) { m.indices.extend([x, y, b, x, b, c]) } else { m.indices.extend([x, y, c, y, b, c]) }
                }
            }
        }
        if m.indices.len() / 3 > max {
            break;
        }
    }
    m.recompute_normals();
    m
}

/// # Safety
/// `m` válida o NULL.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_mesh_montar(m: *const crate::ffi::EscMesh, soldar: f32, arista: f32, max_triangulos: u32) -> *mut crate::ffi::EscMesh {
    if m.is_null() {
        return std::ptr::null_mut();
    }
    let Some(mut x) = (unsafe { crate::planos::leer(m) }) else { return std::ptr::null_mut() };
    if soldar > 0.0 {
        x = suelda(&x, soldar);
    }
    if arista > 0.0 {
        x = parte(x, arista, max_triangulos.max(1) as usize);
    }
    if x.indices.is_empty() { std::ptr::null_mut() } else { crate::planos::entregar(&x) }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Cubo de lado 1 con las caras sueltas, como lo deja una textura.
    fn cubo() -> Mesh {
        let mut m = Mesh::default();
        for (n, u) in [(Vec3::X, Vec3::Y), (Vec3::Y, Vec3::Z), (Vec3::Z, Vec3::X), (-Vec3::X, Vec3::Y), (-Vec3::Y, Vec3::Z), (-Vec3::Z, Vec3::X)] {
            let v = n.cross(u);
            let b = m.positions.len() as u32;
            for (a, c) in [(-0.5, -0.5), (0.5, -0.5), (0.5, 0.5), (-0.5, 0.5)] {
                m.positions.push((n * 0.5 + u * a + v * c).to_array());
                m.colors.push([100; 3]);
            }
            m.indices.extend([b, b + 1, b + 2, b, b + 2, b + 3]);
        }
        m
    }

    fn volumen(m: &Mesh) -> f32 {
        let p = |i: u32| Vec3::from(m.positions[i as usize]);
        m.indices.chunks_exact(3).map(|t| p(t[0]).dot(p(t[1]).cross(p(t[2]))) / 6.0).sum()
    }

    fn cerrada(m: &Mesh) -> bool {
        let mut n: FxHashMap<(u32, u32), i32> = Default::default();
        for t in m.indices.chunks_exact(3) {
            (0..3).for_each(|k| *n.entry((t[k], t[(k + 1) % 3])).or_default() += 1);
        }
        n.iter().all(|((a, b), c)| *c == 1 && n.get(&(*b, *a)) == Some(&1))
    }

    #[test]
    fn soldar_cierra_y_partir_no_abre() {
        let m = suelda(&cubo(), 1e-5);
        assert_eq!(m.positions.len(), 8);
        assert!(cerrada(&m) && (volumen(&m) - 1.0).abs() < 1e-5, "{}", volumen(&m));
        for a in [0.8, 0.31, 0.07] {
            let r = parte(m.clone(), a, usize::MAX);
            let peor = r.indices.chunks_exact(3).flat_map(|t| (0..3).map(|k| Vec3::from(r.positions[t[k] as usize]).distance(Vec3::from(r.positions[t[(k + 1) % 3] as usize])))).fold(0.0, f32::max);
            assert!(cerrada(&r) && peor <= a && (volumen(&r) - 1.0).abs() < 1e-4, "{a}: {peor} {}", volumen(&r));
        }
    }
}
