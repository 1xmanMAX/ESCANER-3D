//! Cerrar los huecos pequeños de una malla sin inventar.
//!
//! Solo se tapa un agujero si es pequeño, si lo rodea superficie por todos los lados (el contorno de un trozo suelto también es un borde
//! cerrado) y si nadie ha visto nada a través de él: entonces es una abertura de verdad. El parche sigue la curvatura de lo que lo rodea.

use crate::mesh::Mesh;
use glam::{Vec2, Vec3};
use rayon::prelude::*;
use rustc_hash::FxHashMap;

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Informe {
    /// Bordes cerrados que caben en el tamaño pedido.
    pub pequenos: usize,
    pub cerrados: usize,
    /// Se ve algo a través.
    pub abiertos: usize,
}

/// Bordes cerrados, cada uno en el sentido de los triángulos que lo tocan.
fn bordes(m: &Mesh) -> Vec<Vec<u32>> {
    let mut dir: rustc_hash::FxHashSet<(u32, u32)> = Default::default();
    m.indices.chunks_exact(3).for_each(|t| (0..3).for_each(|k| _ = dir.insert((t[k], t[(k + 1) % 3]))));
    let mut sale: FxHashMap<u32, Vec<u32>> = Default::default();
    // En el orden de la malla, para que salga siempre igual.
    for t in m.indices.chunks_exact(3) {
        for k in 0..3 {
            let (a, b) = (t[k], t[(k + 1) % 3]);
            if !dir.contains(&(b, a)) {
                sale.entry(a).or_default().push(b);
            }
        }
    }
    let mut inicios: Vec<u32> = sale.keys().copied().collect();
    inicios.sort_unstable();
    let mut out = Vec::new();
    for s in inicios {
        while let Some(mut b) = sale.get_mut(&s).and_then(|v| v.pop()) {
            let mut l = vec![s];
            // Donde dos bordes se tocan en un vértice, se separan: en cuanto se repite, eso ya es un borde cerrado.
            while b != s {
                if let Some(k) = l.iter().position(|x| *x == b) {
                    out.push(l.split_off(k));
                }
                l.push(b);
                match sale.get_mut(&b).and_then(|v| v.pop()) {
                    Some(c) => b = c,
                    None => break,
                }
            }
            if b == s && l.len() >= 3 {
                out.push(l);
            }
        }
    }
    out.retain(|l| l.len() >= 3);
    out
}

/// Parche: vértices nuevos y triángulos (índices < borde: el borde; los demás, los nuevos).
struct Parche {
    borde: Vec<u32>,
    nuevos: Vec<Vec3>,
    tri: Vec<[usize; 3]>,
}

/// Tapa los huecos de hasta `lado` metros de punta a punta. `abierto(p, n)`: ¿se ve algo detrás de `p`, mirando por el lado de `n`?
pub fn cierra(m: &mut Mesh, lado: f32, abierto: &(dyn Fn(Vec3, Vec3) -> bool + Sync)) -> Informe {
    let pos: Vec<Vec3> = m.positions.iter().map(|p| Vec3::from(*p)).collect();
    let largo = |l: &[u32]| {
        let c = l.iter().map(|&i| pos[i as usize]).sum::<Vec3>() / l.len() as f32;
        (c, 2.0 * l.iter().map(|&i| pos[i as usize].distance(c)).fold(0.0, f32::max))
    };
    let pequenos: Vec<(Vec<u32>, Vec3, f32)> = bordes(m).into_iter().filter_map(|l| {
        let (c, d) = largo(&l);
        (d < lado && d > 0.0).then_some((l, c, d))
    }).collect();
    if pequenos.is_empty() {
        return Informe::default();
    }
    let mut vecinos: FxHashMap<glam::IVec3, Vec<u32>> = Default::default();
    pos.iter().enumerate().for_each(|(i, p)| vecinos.entry((*p / lado).floor().as_ivec3()).or_default().push(i as u32));
    // None = no es un agujero; Some(None) = abertura de verdad.
    let hechos: Vec<Option<Option<Parche>>> = pequenos.par_iter().map(|(l, c, d)| {
        let p: Vec<Vec3> = l.iter().map(|&i| pos[i as usize]).collect();
        let n = p.len();
        // El parche va al revés que el borde. Si mira hacia el otro lado que lo de alrededor, el borde es el contorno de un trozo.
        let area = -(0..n).map(|k| (p[k] - *c).cross(p[(k + 1) % n] - *c)).sum::<Vec3>();
        let normal = area.normalize_or_zero();
        let fuera = l.iter().map(|&i| Vec3::from(m.normals[i as usize])).sum::<Vec3>().normalize_or_zero();
        if normal.dot(fuera) < 0.5 {
            return None;
        }
        let (u, v) = normal.any_orthonormal_pair();
        let r = 0.5 * d;
        let plano = |q: Vec3| (Vec2::new((q - *c).dot(u), (q - *c).dot(v)) / r, (q - *c).dot(normal));
        // Alrededor: una superficie cuadrática, con la que se sigue la curva.
        let k = (*c / lado).floor().as_ivec3();
        let cerca = (0..27).filter_map(|o| vecinos.get(&(k + glam::IVec3::new(o % 3 - 1, o / 3 % 3 - 1, o / 9 - 1)))).flatten()
            .filter(|&&i| pos[i as usize].distance(*c) < 2.0 * r && Vec3::from(m.normals[i as usize]).dot(normal) > 0.3).map(|&i| plano(pos[i as usize]));
        let q = cuadrica(cerca, r);
        let altura = |x: Vec2| q.map_or(0.0, |q| q[0] + q[1] * x.x + q[2] * x.y + q[3] * x.x * x.x + q[4] * x.x * x.y + q[5] * x.y * x.y);
        let b: Vec<(Vec2, f32)> = p.iter().map(|p| plano(*p)).map(|(x, z)| (x, z - altura(x))).collect();
        // Si el borde se sale mucho de esa superficie, lo de alrededor no dice qué va dentro.
        if b.iter().map(|x| x.1.abs()).sum::<f32>() / n as f32 > 0.25 * r {
            return None;
        }
        // Anillos hacia el centro, con lados como los del borde.
        let paso = (0..n).map(|k| p[k].distance(p[(k + 1) % n])).sum::<f32>() / n as f32;
        let anillos = ((r / paso.max(1e-6)).round() as usize).clamp(1, 12);
        let (centro, resto) = (b.iter().map(|x| x.0).sum::<Vec2>() / n as f32, b.iter().map(|x| x.1).sum::<f32>() / n as f32);
        let mundo = |x: Vec2, z: f32| *c + (u * x.x + v * x.y) * r + normal * (altura(x) + z);
        let mut nuevos = Vec::new();
        for a in 1..anillos {
            let t = a as f32 / anillos as f32;
            nuevos.extend(b.iter().map(|(x, z)| mundo(x.lerp(centro, t), z * (1.0 - t) + resto * t)));
        }
        nuevos.push(mundo(centro, resto));
        let mira: Vec<Vec3> = nuevos.iter().rev().step_by((nuevos.len() / 12).max(1)).copied().collect();
        if 3 * mira.iter().filter(|q| abierto(**q, normal)).count() > mira.len() {
            return Some(None);
        }
        let en = |a: usize, k: usize| if a == anillos { anillos * n } else { a * n + k % n };
        let mut tri = Vec::new();
        for a in 0..anillos {
            for k in 0..n {
                let (i, j, x, y) = (en(a, k), en(a, k + 1), en(a + 1, k), en(a + 1, k + 1));
                tri.push([j, i, x]);
                if x != y {
                    tri.push([j, x, y]);
                }
            }
        }
        Some(Some(Parche { borde: l.clone(), nuevos, tri }))
    }).collect();
    let mut inf = Informe { pequenos: hechos.len(), ..Default::default() };
    let con_color = m.colors.len() == m.positions.len();
    for h in hechos.into_iter().flatten() {
        let Some(p) = h else {
            inf.abiertos += 1;
            continue;
        };
        inf.cerrados += 1;
        let base = m.positions.len() as u32;
        if con_color {
            let s = p.borde.iter().fold([0u32; 3], |s, &i| std::array::from_fn(|k| s[k] + m.colors[i as usize][k] as u32));
            m.colors.extend(p.nuevos.iter().map(|_| s.map(|x| (x / p.borde.len() as u32) as u8)));
        }
        m.positions.extend(p.nuevos.iter().map(|q| q.to_array()));
        m.indices.extend(p.tri.iter().flatten().map(|&i| if i < p.borde.len() { p.borde[i] } else { base + (i - p.borde.len()) as u32 }));
    }
    if inf.cerrados > 0 {
        m.recompute_normals();
    }
    inf
}

/// z ≈ q0 + q1·x + q2·y + q3·x² + q4·xy + q5·y², sin que mande lo que se aparta. None si faltan puntos.
fn cuadrica(puntos: impl Iterator<Item = (Vec2, f32)>, r: f32) -> Option<[f32; 6]> {
    let p: Vec<(Vec2, f32)> = puntos.collect();
    if p.len() < 12 {
        return None;
    }
    let mut q = [0f64; 6];
    for vuelta in 0..3 {
        let mut a = [[0f64; 7]; 6];
        for (x, z) in &p {
            let f = [1.0, x.x as f64, x.y as f64, (x.x * x.x) as f64, (x.x * x.y) as f64, (x.y * x.y) as f64];
            let e = (*z as f64 - f.iter().zip(&q).map(|(a, b)| a * b).sum::<f64>()) / (0.1 * r as f64);
            let w = if vuelta == 0 { 1.0 } else { 1.0 / (1.0 + e * e) };
            for i in 0..6 {
                (0..6).for_each(|j| a[i][j] += w * f[i] * f[j]);
                a[i][6] += w * f[i] * *z as f64;
            }
        }
        let escala = a[0][0];
        (3..6).for_each(|i| a[i][i] += 1e-3 * escala);
        for i in 0..6 {
            if a[i][i].abs() < 1e-9 * escala {
                return None;
            }
            for k in (0..6).filter(|k| *k != i) {
                let t = a[k][i] / a[i][i];
                (i..7).for_each(|j| a[k][j] -= t * a[i][j]);
            }
        }
        q = std::array::from_fn(|i| a[i][6] / a[i][i]);
    }
    Some(q.map(|x| x as f32))
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Trozo de esfera de 6 cm de radio, a 1,5 mm, sin los vértices que diga `quita` (en metros, visto desde arriba).
    fn cupula(quita: impl Fn(f32, f32) -> bool) -> Mesh {
        let n = 41u32;
        let mut m = Mesh::default();
        for i in 0..n * n {
            let (x, y) = ((i % n) as f32 * 0.0015 - 0.03, (i / n) as f32 * 0.0015 - 0.03);
            m.positions.push([x, y, (0.0036 - x * x - y * y).sqrt()]);
            m.colors.push([100, 50, 20]);
        }
        for i in (0..n * (n - 1)).filter(|i| i % n != n - 1) {
            for t in [[i, i + 1, i + n], [i + 1, i + n + 1, i + n]] {
                if !t.iter().any(|&j| quita(m.positions[j as usize][0], m.positions[j as usize][1])) {
                    m.indices.extend(t);
                }
            }
        }
        m.recompute_normals();
        m
    }

    #[test]
    fn cierra_siguiendo_la_curva() {
        let mut m = cupula(|x, y| x.hypot(y - 0.003) < 0.006);
        let antes = m.positions.len();
        let i = cierra(&mut m, 0.02, &|_, _| false);
        assert_eq!(i, Informe { pequenos: 1, cerrados: 1, abiertos: 0 });
        // Plano se quedaría a 0,3 mm de la esfera en el centro.
        for p in &m.positions[antes..] {
            assert!((Vec3::from(*p).length() - 0.06).abs() < 0.00006, "{}", Vec3::from(*p).length());
        }
        assert!(m.normals[antes..].iter().all(|n| n[2] > 0.8));
        assert_eq!((bordes(&m).len(), m.colors.len()), (1, m.positions.len())); // queda solo el contorno
        assert_eq!(cierra(&mut m, 0.02, &|_, _| false).pequenos, 0);
    }

    #[test]
    fn respeta_lo_grande_lo_abierto_y_los_trozos_sueltos() {
        let mut m = cupula(|x, y| x.hypot(y) < 0.012);
        assert_eq!(cierra(&mut m, 0.02, &|_, _| false), Informe::default());
        let mut m = cupula(|x, y| x.hypot(y) < 0.006);
        assert_eq!(cierra(&mut m, 0.02, &|_, _| true), Informe { pequenos: 1, cerrados: 0, abiertos: 1 });
        // Una isla de 1 cm: su contorno es un borde pequeño, pero no un agujero.
        let mut m = cupula(|x, y| x.hypot(y) > 0.005);
        let antes = m.indices.len();
        assert_eq!(cierra(&mut m, 0.02, &|_, _| false).cerrados, 0);
        assert_eq!(m.indices.len(), antes);
    }

    #[test]
    fn dos_agujeros_que_se_tocan() {
        // Faltan dos vértices en diagonal: los dos agujeros comparten el de en medio.
        let mut m = cupula(|x, y| x.hypot(y) < 0.0005 || (x - 0.003).hypot(y - 0.003) < 0.0005);
        let i = cierra(&mut m, 0.02, &|_, _| false);
        assert_eq!((i.cerrados, bordes(&m).len()), (2, 1));
    }
}
