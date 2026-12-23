//! Malla triangular con color por vértice: suavizado, normales y exportación.

use glam::Vec3;
use rayon::prelude::*;
use std::fs::File;
use std::io::{self, BufWriter, Write};
use std::path::Path;

#[derive(Default, Clone)]
pub struct Mesh {
    pub positions: Vec<[f32; 3]>,
    pub normals: Vec<[f32; 3]>,
    pub colors: Vec<[u8; 3]>,
    pub indices: Vec<u32>,
}

impl Mesh {
    pub fn vertex_count(&self) -> usize {
        self.positions.len()
    }
    pub fn triangle_count(&self) -> usize {
        self.indices.len() / 3
    }

    /// Normales por vértice ponderadas por área.
    pub fn recompute_normals(&mut self) {
        let mut n = vec![Vec3::ZERO; self.positions.len()];
        for t in self.indices.chunks_exact(3) {
            let (a, b, c) = (t[0] as usize, t[1] as usize, t[2] as usize);
            let pa = Vec3::from(self.positions[a]);
            let fnrm = (Vec3::from(self.positions[b]) - pa).cross(Vec3::from(self.positions[c]) - pa);
            n[a] += fnrm;
            n[b] += fnrm;
            n[c] += fnrm;
        }
        self.normals = n.into_iter().map(|v| v.normalize_or_zero().to_array()).collect();
    }

    fn adjacency(&self) -> Vec<Vec<u32>> {
        let mut adj: Vec<Vec<u32>> = vec![Vec::new(); self.positions.len()];
        for t in self.indices.chunks_exact(3) {
            for k in 0..3 {
                let (a, b) = (t[k], t[(k + 1) % 3]);
                adj[a as usize].push(b);
                adj[b as usize].push(a);
            }
        }
        adj.par_iter_mut().for_each(|v| {
            v.sort_unstable();
            v.dedup();
        });
        adj
    }

    /// Suavizado de Taubin (λ/μ): elimina ruido de alta frecuencia sin encoger la malla.
    pub fn taubin_smooth(&mut self, iterations: usize, lambda: f32, mu: f32) {
        if iterations == 0 || self.positions.is_empty() {
            return;
        }
        let adj = self.adjacency();
        let mut pos: Vec<Vec3> = self.positions.iter().map(|p| Vec3::from(*p)).collect();
        for _ in 0..iterations {
            for factor in [lambda, mu] {
                let next: Vec<Vec3> = pos
                    .par_iter()
                    .enumerate()
                    .map(|(i, p)| {
                        let nb = &adj[i];
                        if nb.is_empty() {
                            return *p;
                        }
                        let avg = nb.iter().map(|&j| pos[j as usize]).sum::<Vec3>() / nb.len() as f32;
                        *p + (avg - *p) * factor
                    })
                    .collect();
                pos = next;
            }
        }
        self.positions = pos.into_iter().map(|p| p.to_array()).collect();
        self.recompute_normals();
    }

    /// PLY binario little-endian con normales y color por vértice.
    pub fn write_ply(&self, path: impl AsRef<Path>) -> io::Result<()> {
        let mut w = BufWriter::new(File::create(path)?);
        write!(
            w,
            "ply\nformat binary_little_endian 1.0\ncomment ESCANER-3D\nelement vertex {}\n\
             property float x\nproperty float y\nproperty float z\n\
             property float nx\nproperty float ny\nproperty float nz\n\
             property uchar red\nproperty uchar green\nproperty uchar blue\n\
             element face {}\nproperty list uchar uint vertex_indices\nend_header\n",
            self.vertex_count(),
            self.triangle_count()
        )?;
        for i in 0..self.vertex_count() {
            for v in self.positions[i] {
                w.write_all(&v.to_le_bytes())?;
            }
            let n = self.normals.get(i).copied().unwrap_or([0.0; 3]);
            for v in n {
                w.write_all(&v.to_le_bytes())?;
            }
            w.write_all(&self.colors.get(i).copied().unwrap_or([200; 3]))?;
        }
        for t in self.indices.chunks_exact(3) {
            w.write_all(&[3u8])?;
            for &i in t {
                w.write_all(&i.to_le_bytes())?;
            }
        }
        w.flush()
    }

    /// OBJ con color por vértice (extensión `v x y z r g b`, compatible con Blender/MeshLab).
    pub fn write_obj(&self, path: impl AsRef<Path>) -> io::Result<()> {
        let mut w = BufWriter::new(File::create(path)?);
        writeln!(w, "# ESCANER-3D")?;
        for i in 0..self.vertex_count() {
            let p = self.positions[i];
            let c = self.colors.get(i).copied().unwrap_or([200; 3]);
            writeln!(
                w,
                "v {} {} {} {:.4} {:.4} {:.4}",
                p[0],
                p[1],
                p[2],
                c[0] as f32 / 255.0,
                c[1] as f32 / 255.0,
                c[2] as f32 / 255.0
            )?;
        }
        for n in &self.normals {
            writeln!(w, "vn {} {} {}", n[0], n[1], n[2])?;
        }
        let has_n = self.normals.len() == self.positions.len();
        for t in self.indices.chunks_exact(3) {
            let (a, b, c) = (t[0] + 1, t[1] + 1, t[2] + 1);
            if has_n {
                writeln!(w, "f {a}//{a} {b}//{b} {c}//{c}")?;
            } else {
                writeln!(w, "f {a} {b} {c}")?;
            }
        }
        w.flush()
    }
}
