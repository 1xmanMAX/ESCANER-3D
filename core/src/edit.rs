//! Medir y recortar mallas ya escaneadas.

use crate::mesh::Mesh;
use glam::{DVec3, Mat3, Vec3};

/// Caja girada en torno a la vertical.
#[derive(Clone, Copy, Debug)]
pub struct CropBox {
    pub center: Vec3,
    /// Medias medidas en los ejes de la caja.
    pub half: Vec3,
    /// Giro en torno a y (rad).
    pub yaw: f32,
}

impl CropBox {
    /// Planos de las caras como (normal hacia fuera, distancia): dentro si n·p <= d.
    fn planes(&self) -> [(Vec3, f32); 6] {
        let r = Mat3::from_rotation_y(self.yaw);
        std::array::from_fn(|i| {
            let n = r.col(i / 2) * if i % 2 == 0 { 1.0 } else { -1.0 };
            (n, n.dot(self.center) + self.half[i / 2])
        })
    }
}

#[derive(Clone, Copy)]
struct Vertex {
    p: Vec3,
    n: Vec3,
    c: Vec3,
}

/// Parte un polígono convexo por un plano: (lado interior, lado exterior).
fn split(poly: &[Vertex], n: Vec3, d: f32) -> (Vec<Vertex>, Vec<Vertex>) {
    let (mut inside, mut outside) = (Vec::new(), Vec::new());
    for i in 0..poly.len() {
        let (a, b) = (poly[i], poly[(i + 1) % poly.len()]);
        let (da, db) = (n.dot(a.p) - d, n.dot(b.p) - d);
        if da <= 0.0 { inside.push(a) } else { outside.push(a) }
        if (da <= 0.0) != (db <= 0.0) {
            let t = da / (da - db);
            let m = Vertex { p: a.p.lerp(b.p, t), n: a.n.lerp(b.n, t), c: a.c.lerp(b.c, t) };
            inside.push(m);
            outside.push(m);
        }
    }
    (inside, outside)
}

struct Builder {
    out: Mesh,
    /// Vértice original → nuevo.
    kept: Vec<u32>,
    /// Vértices nacidos en un corte, para no duplicarlos entre triángulos vecinos.
    cut: rustc_hash::FxHashMap<[i32; 3], u32>,
}

impl Builder {
    fn cut_vertex(&mut self, v: &Vertex) -> u32 {
        // Rejilla de 1 µm: el mismo corte visto desde dos triángulos da el mismo punto.
        let key = (v.p * 1e6).round().as_ivec3().to_array();
        *self.cut.entry(key).or_insert_with(|| {
            self.out.positions.push(v.p.to_array());
            self.out.normals.push(v.n.normalize_or_zero().to_array());
            self.out.colors.push(v.c.to_array().map(|x| x.round().clamp(0.0, 255.0) as u8));
            self.out.positions.len() as u32 - 1
        })
    }
    fn original(&mut self, m: &Mesh, i: u32) -> u32 {
        let k = &mut self.kept[i as usize];
        if *k == u32::MAX {
            *k = self.out.positions.len() as u32;
            self.out.positions.push(m.positions[i as usize]);
            self.out.normals.push(m.normals[i as usize]);
            self.out.colors.push(m.colors[i as usize]);
        }
        *k
    }
}

/// Recorta con la caja, cortando los triángulos que la cruzan (borde recto, no dentado).
/// `keep_inside` = false quita lo que hay dentro.
pub fn crop(mesh: &Mesh, b: &CropBox, keep_inside: bool) -> Mesh {
    let planes = b.planes();
    let mut w = Builder { out: Mesh::default(), kept: vec![u32::MAX; mesh.positions.len()], cut: Default::default() };
    for t in mesh.indices.chunks_exact(3) {
        let pts = [t[0], t[1], t[2]].map(|i| Vec3::from(mesh.positions[i as usize]));
        let all_in = planes.iter().all(|(n, d)| pts.iter().all(|p| n.dot(*p) <= *d));
        let all_out = planes.iter().any(|(n, d)| pts.iter().all(|p| n.dot(*p) > *d));
        if all_in || all_out {
            if all_in == keep_inside {
                for &i in t {
                    let k = w.original(mesh, i);
                    w.out.indices.push(k);
                }
            }
            continue;
        }
        let mut inside: Vec<Vertex> = t
            .iter()
            .map(|&i| {
                let i = i as usize;
                Vertex { p: mesh.positions[i].into(), n: mesh.normals[i].into(), c: Vec3::from(mesh.colors[i].map(|x| x as f32)) }
            })
            .collect();
        let mut parts = Vec::new();
        for (n, d) in planes {
            let (i, o) = split(&inside, n, d);
            if !keep_inside && o.len() >= 3 {
                parts.push(o);
            }
            inside = i;
            if inside.len() < 3 {
                break;
            }
        }
        if keep_inside && inside.len() >= 3 {
            parts.push(inside);
        }
        for poly in parts {
            let ids: Vec<u32> = poly.iter().map(|v| w.cut_vertex(v)).collect();
            for k in 1..ids.len() - 1 {
                let tri = [ids[0], ids[k], ids[k + 1]];
                if tri[0] != tri[1] && tri[1] != tri[2] && tri[0] != tri[2] {
                    w.out.indices.extend(tri);
                }
            }
        }
    }
    w.out
}

/// Quita los trozos sueltos con menos de `min_fraction` de los triángulos del mayor, o con menos de `min_triangles`.
/// Devuelve cuántos quitó.
pub fn remove_loose_parts(mesh: &Mesh, min_fraction: f32, min_triangles: u32) -> (Mesh, usize) {
    let n = mesh.positions.len();
    let mut parent: Vec<u32> = (0..n as u32).collect();
    fn root(p: &mut [u32], mut i: u32) -> u32 {
        while p[i as usize] != i {
            p[i as usize] = p[p[i as usize] as usize];
            i = p[i as usize];
        }
        i
    }
    // Los vértices de un corte pueden repetir uno original en el mismo sitio: unirlos por posición.
    let mut at = rustc_hash::FxHashMap::default();
    for (i, p) in mesh.positions.iter().enumerate() {
        let key = (Vec3::from(*p) * 1e6).round().as_ivec3().to_array();
        let j = *at.entry(key).or_insert(i as u32);
        let (a, b) = (root(&mut parent, i as u32), root(&mut parent, j));
        parent[a as usize] = b;
    }
    for t in mesh.indices.chunks_exact(3) {
        for k in 1..3 {
            let (a, b) = (root(&mut parent, t[0]), root(&mut parent, t[k]));
            parent[a as usize] = b;
        }
    }
    let mut size = vec![0u32; n];
    for t in mesh.indices.chunks_exact(3) {
        size[root(&mut parent, t[0]) as usize] += 1;
    }
    let limit = size.iter().copied().max().unwrap_or(0) as f32 * min_fraction;
    let limit = limit.max(min_triangles as f32);
    let removed = size.iter().filter(|s| **s > 0 && (**s as f32) < limit).count();
    let mut w = Builder { out: Mesh::default(), kept: vec![u32::MAX; n], cut: Default::default() };
    for t in mesh.indices.chunks_exact(3) {
        if size[root(&mut parent, t[0]) as usize] as f32 >= limit {
            for &i in t {
                let k = w.original(mesh, i);
                w.out.indices.push(k);
            }
        }
    }
    (w.out, removed)
}

#[derive(Clone, Copy, Debug, Default)]
pub struct Volume {
    /// m³ entre la superficie y el plano horizontal `base`, por encima y por debajo.
    pub above: f64,
    pub below: f64,
    /// Área de la superficie (m²) y de su proyección en planta (m²).
    pub surface: f64,
    pub footprint: f64,
}

/// Volumen de un montón, un hueco o un objeto apoyado: entre la malla y el plano y = `base`.
///
/// Cada triángulo aporta la columna que tiene debajo, con signo según mire hacia arriba o hacia abajo, así
/// que los salientes se descuentan bien. Hace falta que la malla llegue hasta la base por todo el borde.
pub fn volume(mesh: &Mesh, base: f32) -> Volume {
    let mut v = Volume::default();
    for t in mesh.indices.chunks_exact(3) {
        let p = [t[0], t[1], t[2]].map(|i| Vec3::from(mesh.positions[i as usize]).as_dvec3() - DVec3::Y * base as f64);
        v.surface += (p[1] - p[0]).cross(p[2] - p[0]).length() / 2.0;
        let column = |q: [DVec3; 3]| {
            let area = (q[1] - q[0]).cross(q[2] - q[0]).y / 2.0;
            (area, area * (q[0].y + q[1].y + q[2].y) / 3.0)
        };
        v.footprint += column(p).0;
        // Los triángulos que cruzan la base se parten en ella.
        let up = p.iter().filter(|q| q.y > 0.0).count();
        if up == 3 {
            v.above += column(p).1;
        } else if up == 0 {
            v.below -= column(p).1;
        } else {
            let lone = (0..3).find(|&i| (p[i].y > 0.0) == (up == 1)).unwrap();
            let (a, b, c) = (p[lone], p[(lone + 1) % 3], p[(lone + 2) % 3]);
            let cross = |q: DVec3| a + (q - a) * (a.y / (a.y - q.y));
            let (ab, ac) = (cross(b), cross(c));
            let tip = column([a, ab, ac]).1;
            let rest = column([ab, b, c]).1 + column([ab, c, ac]).1;
            if up == 1 {
                v.above += tip;
                v.below -= rest;
            } else {
                v.above += rest;
                v.below -= tip;
            }
        }
    }
    // Un hueco (aire bajo la base) y un sólido que la atraviesa dan signos contrarios; interesa cuánto es.
    v.below = v.below.abs();
    v.footprint = v.footprint.abs();
    v
}

/// Área (m²) y perímetro (m) de un polígono marcado con puntos, aunque no sea del todo plano.
pub fn polygon(points: &[DVec3]) -> (f64, f64) {
    let n = points.len();
    let perimeter = (0..n).map(|i| points[i].distance(points[(i + 1) % n])).sum();
    let area = (1..n.max(2) - 1).map(|i| (points[i] - points[0]).cross(points[i + 1] - points[0])).sum::<DVec3>().length() / 2.0;
    (area, perimeter)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Cubo cerrado [0,s]³ + desplazamiento, con `k`×`k` cuadros por cara.
    fn cube(s: f32, at: Vec3, k: usize) -> Mesh {
        let mut m = Mesh::default();
        for (o, u, v) in [
            (Vec3::ZERO, Vec3::Y, Vec3::X), (Vec3::Z, Vec3::X, Vec3::Y), (Vec3::ZERO, Vec3::X, Vec3::Z),
            (Vec3::Y, Vec3::Z, Vec3::X), (Vec3::ZERO, Vec3::Z, Vec3::Y), (Vec3::X, Vec3::Y, Vec3::Z),
        ] {
            let first = m.positions.len() as u32;
            for i in 0..=k {
                for j in 0..=k {
                    m.positions.push(((o + u * (i as f32 / k as f32) + v * (j as f32 / k as f32)) * s + at).to_array());
                    m.normals.push(u.cross(v).to_array());
                    m.colors.push([200, 100, 50]);
                }
            }
            let w = k as u32 + 1;
            for i in 0..k as u32 {
                for j in 0..k as u32 {
                    let a = first + i * w + j;
                    m.indices.extend([a, a + w, a + w + 1, a, a + w + 1, a + 1]);
                }
            }
        }
        m
    }

    #[test]
    fn volume_of_box_with_and_without_base() {
        let m = cube(2.0, Vec3::new(5.0, 1.0, -3.0), 4);
        let v = volume(&m, 1.0);
        assert!((v.above - 8.0).abs() < 1e-4 && v.below.abs() < 1e-4 && (v.surface - 24.0).abs() < 1e-3, "{v:?}");
        // Base a media altura: mitad arriba y mitad abajo.
        let v = volume(&m, 2.0);
        assert!((v.above - 4.0).abs() < 1e-4 && (v.below - 4.0).abs() < 1e-4, "{v:?}");
        // Sin la cara de abajo, como un objeto apoyado: el mismo volumen, y su planta.
        let open = Mesh {
            indices: m.indices.chunks_exact(3).filter(|t| t.iter().any(|&i| m.positions[i as usize][1] > 1.001)).flatten().copied().collect(),
            ..m.clone()
        };
        let v = volume(&open, 1.0);
        assert!((v.above - 8.0).abs() < 1e-4 && (v.footprint - 4.0).abs() < 1e-4, "{v:?}");
    }

    #[test]
    fn crop_cuts_straight_and_complements() {
        let m = cube(1.0, Vec3::ZERO, 7);
        let b = CropBox { center: Vec3::new(0.3, 0.5, 0.5), half: Vec3::new(0.31, 0.42, 5.0), yaw: 0.4 };
        let (inside, outside) = (crop(&m, &b, true), crop(&m, &b, false));
        let area = |m: &Mesh| volume(m, 0.0).surface;
        assert!((area(&inside) + area(&outside) - area(&m)).abs() < 1e-4, "{} {}", area(&inside), area(&outside));
        for (n, d) in b.planes() {
            assert!(inside.positions.iter().all(|p| n.dot(Vec3::from(*p)) <= d + 1e-5));
        }
        assert!(inside.colors.iter().all(|c| *c == [200, 100, 50]));
        assert_eq!(inside.positions.len(), inside.normals.len());
        assert!(crop(&m, &CropBox { center: Vec3::splat(9.0), ..b }, true).indices.is_empty());
    }

    #[test]
    fn loose_parts_are_removed() {
        let (mut m, small) = (cube(1.0, Vec3::ZERO, 8), cube(0.05, Vec3::splat(3.0), 1));
        let base = m.positions.len() as u32;
        m.positions.extend(&small.positions);
        m.normals.extend(&small.normals);
        m.colors.extend(&small.colors);
        m.indices.extend(small.indices.iter().map(|i| i + base));
        let (clean, removed) = remove_loose_parts(&m, 0.1, 0);
        assert_eq!(remove_loose_parts(&m, 0.0, 100).1, 1);
        assert_eq!(remove_loose_parts(&m, 0.0, 12).1, 0);
        assert_eq!(removed, 1);
        assert_eq!(clean.indices.len(), 8 * 8 * 6 * 6);
    }

    #[test]
    fn polygon_area() {
        let p = [DVec3::ZERO, DVec3::new(4.0, 0.0, 0.0), DVec3::new(4.0, 3.0, 0.0), DVec3::new(0.0, 3.0, 0.0)];
        assert_eq!(polygon(&p), (12.0, 14.0));
        assert_eq!(polygon(&p[..2]).0, 0.0);
    }
}
