//! Rejilla hash para búsquedas de vecinos (kNN / radio) sobre nubes de puntos.

use glam::{IVec3, Vec3};
use rustc_hash::FxHashMap;

pub struct HashGrid {
    cell: f32,
    inv_cell: f32,
    cells: FxHashMap<IVec3, Vec<u32>>,
}

impl HashGrid {
    pub fn new(points: &[Vec3], cell: f32) -> Self {
        let inv_cell = 1.0 / cell;
        let mut cells: FxHashMap<IVec3, Vec<u32>> = FxHashMap::default();
        for (i, p) in points.iter().enumerate() {
            cells.entry(Self::key(*p, inv_cell)).or_default().push(i as u32);
        }
        Self { cell, inv_cell, cells }
    }

    /// Tamaño de celda recomendado para ~`target` puntos por celda.
    pub fn auto_cell(points: &[Vec3], target: f32) -> f32 {
        if points.is_empty() {
            return 1.0;
        }
        let (mut lo, mut hi) = (Vec3::splat(f32::MAX), Vec3::splat(f32::MIN));
        for p in points {
            lo = lo.min(*p);
            hi = hi.max(*p);
        }
        let ext = (hi - lo).max(Vec3::splat(1e-6));
        // Asume una superficie (2D) dentro de la caja: área ≈ suma de caras / 2.
        let area = ext.x * ext.y + ext.y * ext.z + ext.x * ext.z;
        ((area * target / points.len() as f32).sqrt()).max(1e-5)
    }

    #[inline]
    fn key(p: Vec3, inv: f32) -> IVec3 {
        (p * inv).floor().as_ivec3()
    }

    /// Vecino más cercano dentro de `radius` (búsqueda acotada: no recorre anillos lejanos).
    pub fn nearest_within(&self, points: &[Vec3], q: Vec3, radius: f32) -> Option<(u32, f32)> {
        let c = Self::key(q, self.inv_cell);
        let r = (radius * self.inv_cell).ceil() as i32;
        let r2 = radius * radius;
        let mut best: Option<(u32, f32)> = None;
        for dz in -r..=r {
            for dy in -r..=r {
                for dx in -r..=r {
                    if let Some(ids) = self.cells.get(&(c + IVec3::new(dx, dy, dz))) {
                        for &i in ids {
                            let d2 = points[i as usize].distance_squared(q);
                            if d2 <= r2 && best.is_none_or(|b| d2 < b.1) {
                                best = Some((i, d2));
                            }
                        }
                    }
                }
            }
        }
        best
    }

    /// Recorre los puntos a distancia <= `radius` de `q`: f(índice, distancia²).
    pub fn for_each_within(&self, points: &[Vec3], q: Vec3, radius: f32, mut f: impl FnMut(u32, f32)) {
        let c = Self::key(q, self.inv_cell);
        let r = (radius * self.inv_cell).ceil() as i32;
        for dz in -r..=r {
            for dy in -r..=r {
                for dx in -r..=r {
                    for &i in self.cells.get(&(c + IVec3::new(dx, dy, dz))).into_iter().flatten() {
                        let d2 = points[i as usize].distance_squared(q);
                        if d2 <= radius * radius {
                            f(i, d2);
                        }
                    }
                }
            }
        }
    }

    /// k vecinos más cercanos de `q` (excluye índice `skip` si se da). Devuelve (índice, distancia²) ordenados.
    pub fn knn(&self, points: &[Vec3], q: Vec3, k: usize, skip: Option<u32>, out: &mut Vec<(u32, f32)>) {
        out.clear();
        let c = Self::key(q, self.inv_cell);
        let mut ring = 0i32;
        loop {
            for dz in -ring..=ring {
                for dy in -ring..=ring {
                    for dx in -ring..=ring {
                        if dx.abs().max(dy.abs()).max(dz.abs()) != ring {
                            continue; // solo la "corteza" del anillo actual
                        }
                        if let Some(ids) = self.cells.get(&(c + IVec3::new(dx, dy, dz))) {
                            for &i in ids {
                                if Some(i) == skip {
                                    continue;
                                }
                                out.push((i, points[i as usize].distance_squared(q)));
                            }
                        }
                    }
                }
            }
            // Todo punto fuera del anillo `ring` está a distancia >= ring * cell.
            let safe = ring as f32 * self.cell;
            if out.len() >= k {
                out.select_nth_unstable_by(k - 1, |a, b| a.1.total_cmp(&b.1));
                if out[k - 1].1 <= safe * safe {
                    out.truncate(k);
                    out.sort_unstable_by(|a, b| a.1.total_cmp(&b.1));
                    return;
                }
            }
            ring += 1;
            if ring > 64 {
                out.sort_unstable_by(|a, b| a.1.total_cmp(&b.1));
                out.truncate(k);
                return;
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn knn_matches_brute_force() {
        let mut s = 12345u32;
        let mut rnd = || {
            s ^= s << 13;
            s ^= s >> 17;
            s ^= s << 5;
            (s as f32 / u32::MAX as f32) * 2.0 - 1.0
        };
        let pts: Vec<Vec3> = (0..2000).map(|_| Vec3::new(rnd(), rnd(), rnd())).collect();
        let grid = HashGrid::new(&pts, 0.1);
        let mut out = Vec::new();
        for qi in [0usize, 7, 999] {
            grid.knn(&pts, pts[qi], 8, Some(qi as u32), &mut out);
            let mut brute: Vec<(u32, f32)> = pts
                .iter()
                .enumerate()
                .filter(|(i, _)| *i != qi)
                .map(|(i, p)| (i as u32, p.distance_squared(pts[qi])))
                .collect();
            brute.sort_by(|a, b| a.1.total_cmp(&b.1));
            for j in 0..8 {
                assert!((out[j].1 - brute[j].1).abs() < 1e-9);
            }
        }
    }
}
