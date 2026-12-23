//! Nube de puntos: filtrado, normales y exportación (PLY estándar e inicialización 3DGS).

use crate::linalg::symmetric_eigen3;
use crate::mesh::Mesh;
use crate::spatial::HashGrid;
use glam::{IVec3, Mat3, Vec3};
use rayon::prelude::*;
use rustc_hash::FxHashMap;
use std::fs::File;
use std::io::{self, BufWriter, Write};
use std::path::Path;

#[derive(Default, Clone)]
pub struct PointCloud {
    pub positions: Vec<Vec3>,
    pub normals: Vec<Vec3>,
    pub colors: Vec<[u8; 3]>,
}

impl PointCloud {
    pub fn len(&self) -> usize {
        self.positions.len()
    }
    pub fn is_empty(&self) -> bool {
        self.positions.is_empty()
    }

    pub fn from_mesh(m: &Mesh) -> Self {
        Self {
            positions: m.positions.iter().map(|p| Vec3::from(*p)).collect(),
            normals: m.normals.iter().map(|p| Vec3::from(*p)).collect(),
            colors: m.colors.clone(),
        }
    }

    fn select(&self, keep: &[usize]) -> Self {
        Self {
            positions: keep.iter().map(|&i| self.positions[i]).collect(),
            normals: if self.normals.len() == self.len() { keep.iter().map(|&i| self.normals[i]).collect() } else { Vec::new() },
            colors: if self.colors.len() == self.len() { keep.iter().map(|&i| self.colors[i]).collect() } else { Vec::new() },
        }
    }

    /// Submuestreo por vóxel: un punto (centroide, color y normal promediados) por celda.
    pub fn voxel_downsample(&self, voxel: f32) -> Self {
        let inv = 1.0 / voxel;
        let has_n = self.normals.len() == self.len();
        let has_c = self.colors.len() == self.len();
        let mut acc: FxHashMap<IVec3, (Vec3, Vec3, [u32; 3], u32)> = FxHashMap::default();
        for i in 0..self.len() {
            let p = self.positions[i];
            let e = acc.entry((p * inv).floor().as_ivec3()).or_insert((Vec3::ZERO, Vec3::ZERO, [0; 3], 0));
            e.0 += p;
            if has_n {
                e.1 += self.normals[i];
            }
            if has_c {
                for k in 0..3 {
                    e.2[k] += self.colors[i][k] as u32;
                }
            }
            e.3 += 1;
        }
        let mut out = Self::default();
        for (_, (p, n, c, cnt)) in acc {
            let f = cnt as f32;
            out.positions.push(p / f);
            if has_n {
                out.normals.push(n.normalize_or_zero());
            }
            if has_c {
                out.colors.push([(c[0] / cnt) as u8, (c[1] / cnt) as u8, (c[2] / cnt) as u8]);
            }
        }
        out
    }

    /// Distancia media a los k vecinos de cada punto (paralelo).
    pub fn mean_knn_distances(&self, k: usize) -> Vec<f32> {
        let cell = HashGrid::auto_cell(&self.positions, k as f32);
        let grid = HashGrid::new(&self.positions, cell);
        (0..self.len())
            .into_par_iter()
            .map_init(Vec::new, |buf, i| {
                grid.knn(&self.positions, self.positions[i], k, Some(i as u32), buf);
                if buf.is_empty() {
                    return f32::MAX;
                }
                buf.iter().map(|(_, d2)| d2.sqrt()).sum::<f32>() / buf.len() as f32
            })
            .collect()
    }

    /// Filtro estadístico de atípicos (como Open3D/PCL): elimina puntos cuya distancia media
    /// a sus k vecinos supera media + `std_ratio`·σ.
    pub fn remove_statistical_outliers(&self, k: usize, std_ratio: f32) -> Self {
        if self.len() <= k {
            return self.clone();
        }
        let d = self.mean_knn_distances(k);
        let n = d.len() as f64;
        let mean = d.iter().map(|&x| x as f64).sum::<f64>() / n;
        let var = d.iter().map(|&x| (x as f64 - mean).powi(2)).sum::<f64>() / n;
        let thr = (mean + std_ratio as f64 * var.sqrt()) as f32;
        let keep: Vec<usize> = (0..self.len()).filter(|&i| d[i] <= thr).collect();
        self.select(&keep)
    }

    /// Normales por PCA de los k vecinos. Si ya había normales se usan para orientar
    /// las nuevas; si no, se orientan hacia `viewpoint`.
    pub fn estimate_normals(&mut self, k: usize, viewpoint: Vec3) {
        let cell = HashGrid::auto_cell(&self.positions, k as f32);
        let grid = HashGrid::new(&self.positions, cell);
        let old = std::mem::take(&mut self.normals);
        let pts = &self.positions;
        self.normals = (0..pts.len())
            .into_par_iter()
            .map_init(Vec::new, |buf, i| {
                grid.knn(pts, pts[i], k, None, buf);
                if buf.len() < 3 {
                    return old.get(i).copied().unwrap_or(Vec3::Z);
                }
                let c = buf.iter().map(|(j, _)| pts[*j as usize]).sum::<Vec3>() / buf.len() as f32;
                let mut cov = Mat3::ZERO;
                for (j, _) in buf.iter() {
                    let d = pts[*j as usize] - c;
                    cov += Mat3::from_cols(d * d.x, d * d.y, d * d.z);
                }
                let (_, vecs) = symmetric_eigen3(cov);
                let mut n = vecs.col(0).normalize_or_zero();
                let reference = old.get(i).copied().unwrap_or(viewpoint - pts[i]);
                if n.dot(reference) < 0.0 {
                    n = -n;
                }
                n
            })
            .collect();
    }

    pub fn write_ply(&self, path: impl AsRef<Path>) -> io::Result<()> {
        let has_n = self.normals.len() == self.len();
        let has_c = self.colors.len() == self.len();
        let mut w = BufWriter::new(File::create(path)?);
        write!(w, "ply\nformat binary_little_endian 1.0\ncomment ESCANER-3D\nelement vertex {}\n", self.len())?;
        write!(w, "property float x\nproperty float y\nproperty float z\n")?;
        if has_n {
            write!(w, "property float nx\nproperty float ny\nproperty float nz\n")?;
        }
        if has_c {
            write!(w, "property uchar red\nproperty uchar green\nproperty uchar blue\n")?;
        }
        write!(w, "end_header\n")?;
        for i in 0..self.len() {
            for v in self.positions[i].to_array() {
                w.write_all(&v.to_le_bytes())?;
            }
            if has_n {
                for v in self.normals[i].to_array() {
                    w.write_all(&v.to_le_bytes())?;
                }
            }
            if has_c {
                w.write_all(&self.colors[i])?;
            }
        }
        w.flush()
    }

    /// Exporta la nube como Gaussianas iniciales en el formato PLY del 3D Gaussian Splatting
    /// original (Kerbl et al. 2023), legible por Brush, gsplat, SuperSplat, etc.
    /// Escala inicial = distancia media a 3 vecinos (como en la implementación de referencia),
    /// aplanada a lo largo de la normal si existe (prior de superficie, idea de 2DGS/PGSR).
    pub fn write_gaussian_init_ply(&self, path: impl AsRef<Path>, initial_opacity: f32) -> io::Result<()> {
        const SH_C0: f32 = 0.282_094_8;
        let dists = self.mean_knn_distances(3);
        let has_n = self.normals.len() == self.len();
        let has_c = self.colors.len() == self.len();
        let op = initial_opacity.clamp(1e-4, 1.0 - 1e-4);
        let logit = (op / (1.0 - op)).ln();
        let mut w = BufWriter::new(File::create(path)?);
        write!(w, "ply\nformat binary_little_endian 1.0\nelement vertex {}\n", self.len())?;
        for p in ["x", "y", "z", "nx", "ny", "nz", "f_dc_0", "f_dc_1", "f_dc_2", "opacity",
                  "scale_0", "scale_1", "scale_2", "rot_0", "rot_1", "rot_2", "rot_3"] {
            writeln!(w, "property float {p}")?;
        }
        write!(w, "end_header\n")?;
        for i in 0..self.len() {
            let n = if has_n { self.normals[i] } else { Vec3::ZERO };
            let c = if has_c { self.colors[i] } else { [128; 3] };
            let s = dists[i].clamp(1e-4, 0.1).ln();
            // Gaussiana con eje z local alineado a la normal: z aplanado.
            let (rot, scales) = if n.length_squared() > 0.5 {
                let q = glam::Quat::from_rotation_arc(Vec3::Z, n.normalize());
                ([q.w, q.x, q.y, q.z], [s, s, s + (0.1f32).ln()])
            } else {
                ([1.0, 0.0, 0.0, 0.0], [s, s, s])
            };
            let mut rec: Vec<f32> = Vec::with_capacity(17);
            rec.extend(self.positions[i].to_array());
            rec.extend(n.to_array());
            rec.extend(c.iter().map(|&v| (v as f32 / 255.0 - 0.5) / SH_C0));
            rec.push(logit);
            rec.extend(scales);
            rec.extend(rot);
            for v in rec {
                w.write_all(&v.to_le_bytes())?;
            }
        }
        w.flush()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn plane_with_noise() -> PointCloud {
        let mut pc = PointCloud::default();
        for y in 0..50 {
            for x in 0..50 {
                pc.positions.push(Vec3::new(x as f32 * 0.01, y as f32 * 0.01, 0.0));
            }
        }
        pc.positions.push(Vec3::new(0.25, 0.25, 1.0)); // atípico
        pc
    }

    #[test]
    fn outliers_removed_and_normals_on_plane() {
        let mut pc = plane_with_noise().remove_statistical_outliers(8, 2.0);
        assert_eq!(pc.len(), 2500);
        pc.estimate_normals(10, Vec3::new(0.0, 0.0, 5.0));
        for n in &pc.normals {
            assert!(n.dot(Vec3::Z) > 0.99);
        }
    }

    #[test]
    fn downsample_reduces() {
        let pc = plane_with_noise().voxel_downsample(0.05);
        assert!(pc.len() < 200 && pc.len() > 50);
    }
}
