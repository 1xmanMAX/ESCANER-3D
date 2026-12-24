//! Lectura/escritura genérica de PLY binarios y utilidades sobre Gaussian Splats (formato 3DGS).
//!
//! El lector conserva todas las propiedades tal cual (incluidos los coeficientes SH de orden
//! superior), así filtrar o podar no pierde información al reescribir el archivo.

use crate::pointcloud::PointCloud;
use crate::spatial::HashGrid;
use glam::{Quat, Vec3};
use rayon::prelude::*;
use std::fs;
use std::io::{self, Write};
use std::path::Path;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PlyType {
    I8,
    U8,
    I16,
    U16,
    I32,
    U32,
    F32,
    F64,
}

impl PlyType {
    fn parse(s: &str) -> Option<Self> {
        Some(match s {
            "char" | "int8" => Self::I8,
            "uchar" | "uint8" => Self::U8,
            "short" | "int16" => Self::I16,
            "ushort" | "uint16" => Self::U16,
            "int" | "int32" => Self::I32,
            "uint" | "uint32" => Self::U32,
            "float" | "float32" => Self::F32,
            "double" | "float64" => Self::F64,
            _ => return None,
        })
    }
    fn size(self) -> usize {
        match self {
            Self::I8 | Self::U8 => 1,
            Self::I16 | Self::U16 => 2,
            Self::I32 | Self::U32 | Self::F32 => 4,
            Self::F64 => 8,
        }
    }
    fn name(self) -> &'static str {
        match self {
            Self::I8 => "char",
            Self::U8 => "uchar",
            Self::I16 => "short",
            Self::U16 => "ushort",
            Self::I32 => "int",
            Self::U32 => "uint",
            Self::F32 => "float",
            Self::F64 => "double",
        }
    }
    #[inline]
    fn read(self, b: &[u8]) -> f32 {
        match self {
            Self::I8 => b[0] as i8 as f32,
            Self::U8 => b[0] as f32,
            Self::I16 => i16::from_le_bytes([b[0], b[1]]) as f32,
            Self::U16 => u16::from_le_bytes([b[0], b[1]]) as f32,
            Self::I32 => i32::from_le_bytes(b[..4].try_into().unwrap()) as f32,
            Self::U32 => u32::from_le_bytes(b[..4].try_into().unwrap()) as f32,
            Self::F32 => f32::from_le_bytes(b[..4].try_into().unwrap()),
            Self::F64 => f64::from_le_bytes(b[..8].try_into().unwrap()) as f32,
        }
    }
}

/// Elemento `vertex` de un PLY binario little-endian (las caras, si las hay, se ignoran).
#[derive(Clone)]
pub struct PlyVertices {
    pub properties: Vec<(String, PlyType)>,
    offsets: Vec<usize>,
    pub stride: usize,
    pub count: usize,
    pub data: Vec<u8>,
}

fn invalid(msg: impl Into<String>) -> io::Error {
    io::Error::new(io::ErrorKind::InvalidData, msg.into())
}

impl PlyVertices {
    pub fn read(path: impl AsRef<Path>) -> io::Result<Self> {
        Self::parse(&fs::read(path)?)
    }

    pub fn parse(bytes: &[u8]) -> io::Result<Self> {
        let end = bytes
            .windows(11)
            .position(|w| w == b"end_header\n")
            .ok_or_else(|| invalid("PLY sin end_header"))?;
        let header = std::str::from_utf8(&bytes[..end]).map_err(|_| invalid("cabecera PLY no UTF-8"))?;
        let body = &bytes[end + 11..];

        let mut lines = header.lines();
        if lines.next().map(str::trim) != Some("ply") {
            return Err(invalid("no es un PLY"));
        }
        let mut properties = Vec::new();
        let mut count = 0usize;
        let mut in_vertex = false;
        let mut seen_vertex = false;
        for line in lines {
            let t: Vec<&str> = line.split_whitespace().collect();
            match t.as_slice() {
                ["format", f, ..] if *f != "binary_little_endian" => {
                    return Err(invalid(format!("formato PLY no soportado: {f}")));
                }
                ["element", name, n] => {
                    if seen_vertex && *name != "vertex" {
                        in_vertex = false;
                        // Los elementos posteriores al vértice no afectan a su lectura.
                        continue;
                    }
                    if *name != "vertex" {
                        return Err(invalid("el elemento vertex debe ir primero"));
                    }
                    in_vertex = true;
                    seen_vertex = true;
                    count = n.parse().map_err(|_| invalid("número de vértices inválido"))?;
                }
                ["property", "list", ..] if in_vertex => return Err(invalid("listas en vertex no soportadas")),
                ["property", ty, name] if in_vertex => {
                    let ty = PlyType::parse(ty).ok_or_else(|| invalid(format!("tipo PLY desconocido: {ty}")))?;
                    properties.push((name.to_string(), ty));
                }
                _ => {}
            }
        }
        let mut offsets = Vec::with_capacity(properties.len());
        let mut stride = 0;
        for (_, ty) in &properties {
            offsets.push(stride);
            stride += ty.size();
        }
        let need = stride * count;
        if body.len() < need {
            return Err(invalid("PLY truncado"));
        }
        Ok(Self { properties, offsets, stride, count, data: body[..need].to_vec() })
    }

    pub fn index_of(&self, name: &str) -> Option<usize> {
        self.properties.iter().position(|(n, _)| n == name)
    }

    #[inline]
    pub fn get(&self, row: usize, prop: usize) -> f32 {
        let o = row * self.stride + self.offsets[prop];
        self.properties[prop].1.read(&self.data[o..])
    }

    /// Cambia una propiedad `float` (las de otro tipo no se tocan).
    pub fn set_f32(&mut self, row: usize, prop: usize, value: f32) {
        if matches!(self.properties[prop].1, PlyType::F32) {
            let o = row * self.stride + self.offsets[prop];
            self.data[o..o + 4].copy_from_slice(&value.to_le_bytes());
        }
    }

    /// Columna completa de una propiedad como f32.
    pub fn column(&self, name: &str) -> Option<Vec<f32>> {
        let p = self.index_of(name)?;
        Some((0..self.count).map(|i| self.get(i, p)).collect())
    }

    pub fn positions(&self) -> io::Result<Vec<Vec3>> {
        let (Some(x), Some(y), Some(z)) = (self.index_of("x"), self.index_of("y"), self.index_of("z")) else {
            return Err(invalid("PLY sin x/y/z"));
        };
        Ok((0..self.count).map(|i| Vec3::new(self.get(i, x), self.get(i, y), self.get(i, z))).collect())
    }

    /// Conserva solo las filas indicadas (en orden).
    pub fn select(&self, keep: &[usize]) -> Self {
        let mut data = Vec::with_capacity(keep.len() * self.stride);
        for &i in keep {
            data.extend_from_slice(&self.data[i * self.stride..(i + 1) * self.stride]);
        }
        Self { properties: self.properties.clone(), offsets: self.offsets.clone(), stride: self.stride, count: keep.len(), data }
    }

    pub fn write(&self, path: impl AsRef<Path>) -> io::Result<()> {
        let mut w = io::BufWriter::new(fs::File::create(path)?);
        write!(w, "ply\nformat binary_little_endian 1.0\ncomment ESCANER-3D\nelement vertex {}\n", self.count)?;
        for (n, t) in &self.properties {
            writeln!(w, "property {} {n}", t.name())?;
        }
        w.write_all(b"end_header\n")?;
        w.write_all(&self.data)?;
        w.flush()
    }

    pub fn to_point_cloud(&self) -> io::Result<PointCloud> {
        let positions = self.positions()?;
        let mut pc = PointCloud { positions, ..Default::default() };
        if let (Some(nx), Some(ny), Some(nz)) = (self.index_of("nx"), self.index_of("ny"), self.index_of("nz")) {
            pc.normals = (0..self.count).map(|i| Vec3::new(self.get(i, nx), self.get(i, ny), self.get(i, nz))).collect();
        }
        if let (Some(r), Some(g), Some(b)) = (self.index_of("red"), self.index_of("green"), self.index_of("blue")) {
            pc.colors = (0..self.count).map(|i| [self.get(i, r) as u8, self.get(i, g) as u8, self.get(i, b) as u8]).collect();
        }
        Ok(pc)
    }
}

#[inline]
pub fn sigmoid(x: f32) -> f32 {
    1.0 / (1.0 + (-x).exp())
}

/// Opciones de poda de "floaters" guiada por la geometría LiDAR.
#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct PruneOptions {
    /// Distancia máxima (m) del centro de la gaussiana a la superficie LiDAR más cercana.
    pub max_distance: f32,
    /// Opacidad mínima (tras sigmoide) para conservar una gaussiana.
    pub min_opacity: f32,
    /// Margen (m) de la caja envolvente del LiDAR. Fuera de ella no hay medida:
    /// si `crop_outside` = 0 se conserva (fondo lejano), si = 1 se elimina.
    pub bounds_margin: f32,
    pub crop_outside: u8,
    /// Tamaño máximo (m) del eje mayor; elimina gaussianas gigantes difusas.
    pub max_scale: f32,
}

impl Default for PruneOptions {
    fn default() -> Self {
        Self { max_distance: 0.03, min_opacity: 0.02, bounds_margin: 0.1, crop_outside: 0, max_scale: 0.5 }
    }
}

#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
#[repr(C)]
pub struct PruneStats {
    pub total: u64,
    pub kept: u64,
    pub removed_far: u64,
    pub removed_transparent: u64,
    pub removed_outside: u64,
    pub removed_huge: u64,
}

/// Índices de gaussianas a conservar. `surface` = puntos de la malla/nube LiDAR.
pub fn prune_with_surface(splats: &PlyVertices, surface: &[Vec3], o: PruneOptions) -> io::Result<(Vec<usize>, PruneStats)> {
    let pos = splats.positions()?;
    let opacity = splats.index_of("opacity");
    let scales = [splats.index_of("scale_0"), splats.index_of("scale_1"), splats.index_of("scale_2")];
    let (mut lo, mut hi) = (Vec3::splat(f32::MAX), Vec3::splat(f32::MIN));
    for p in surface {
        lo = lo.min(*p);
        hi = hi.max(*p);
    }
    lo -= Vec3::splat(o.bounds_margin);
    hi += Vec3::splat(o.bounds_margin);
    let cell = o.max_distance.max(1e-4);
    let grid = HashGrid::new(surface, cell);

    // 0 = conservar, 1 lejos, 2 transparente, 3 fuera, 4 enorme
    let verdict: Vec<u8> = (0..splats.count)
        .into_par_iter()
        .map(|i| {
            if let Some(op) = opacity {
                if sigmoid(splats.get(i, op)) < o.min_opacity {
                    return 2;
                }
            }
            if let [Some(a), Some(b), Some(c)] = scales {
                let m = splats.get(i, a).max(splats.get(i, b)).max(splats.get(i, c)).exp();
                if m > o.max_scale {
                    return 4;
                }
            }
            let p = pos[i];
            let inside = p.cmpge(lo).all() && p.cmple(hi).all();
            if !inside {
                return if o.crop_outside != 0 { 3 } else { 0 };
            }
            if surface.is_empty() || grid.nearest_within(surface, p, o.max_distance).is_none() {
                return 1;
            }
            0
        })
        .collect();

    let mut st = PruneStats { total: splats.count as u64, ..Default::default() };
    let mut keep = Vec::with_capacity(splats.count);
    for (i, v) in verdict.iter().enumerate() {
        match v {
            0 => keep.push(i),
            1 => st.removed_far += 1,
            2 => st.removed_transparent += 1,
            3 => st.removed_outside += 1,
            _ => st.removed_huge += 1,
        }
    }
    st.kept = keep.len() as u64;
    Ok((keep, st))
}

/// Gaussianas preparadas para el visor en GPU: centro, color RGBA (SH de orden 0 + opacidad)
/// y covarianza 3D (6 floats: xx xy xz yy yz zz).
#[derive(Default)]
pub struct RenderSplats {
    pub positions: Vec<[f32; 3]>,
    pub colors: Vec<[f32; 4]>,
    pub covariances: Vec<[f32; 6]>,
}

impl RenderSplats {
    pub fn from_ply(p: &PlyVertices) -> io::Result<Self> {
        const SH_C0: f32 = 0.282_094_8;
        let pos = p.positions()?;
        let idx = |n: &str| p.index_of(n).ok_or_else(|| invalid(format!("PLY de splats sin '{n}'")));
        let (dc0, dc1, dc2, op) = (idx("f_dc_0")?, idx("f_dc_1")?, idx("f_dc_2")?, idx("opacity")?);
        let (s0, s1, s2) = (idx("scale_0")?, idx("scale_1")?, idx("scale_2")?);
        let (r0, r1, r2, r3) = (idx("rot_0")?, idx("rot_1")?, idx("rot_2")?, idx("rot_3")?);
        let rows: Vec<([f32; 4], [f32; 6])> = (0..p.count)
            .into_par_iter()
            .map(|i| {
                let c = [
                    (0.5 + SH_C0 * p.get(i, dc0)).clamp(0.0, 1.0),
                    (0.5 + SH_C0 * p.get(i, dc1)).clamp(0.0, 1.0),
                    (0.5 + SH_C0 * p.get(i, dc2)).clamp(0.0, 1.0),
                    sigmoid(p.get(i, op)),
                ];
                // rot = (w, x, y, z) en el formato 3DGS.
                let q = Quat::from_xyzw(p.get(i, r1), p.get(i, r2), p.get(i, r3), p.get(i, r0)).normalize();
                let r = glam::Mat3::from_quat(q);
                let s = Vec3::new(p.get(i, s0).exp(), p.get(i, s1).exp(), p.get(i, s2).exp());
                let m = r * glam::Mat3::from_diagonal(s);
                let cov = m * m.transpose();
                (c, [cov.x_axis.x, cov.y_axis.x, cov.z_axis.x, cov.y_axis.y, cov.z_axis.y, cov.z_axis.z])
            })
            .collect();
        let (colors, covariances) = rows.into_iter().unzip();
        Ok(Self { positions: pos.into_iter().map(|v| v.to_array()).collect(), colors, covariances })
    }

    /// Orden de dibujado de atrás hacia delante para una cámara en `eye` mirando hacia `forward`.
    /// Radix sort de 16 bits sobre la profundidad cuantizada: O(n), ~ms para 1M de splats.
    pub fn sort_back_to_front(&self, eye: Vec3, forward: Vec3, out: &mut Vec<u32>) {
        let n = self.positions.len();
        let depths: Vec<f32> = self.positions.par_iter().map(|p| (Vec3::from(*p) - eye).dot(forward)).collect();
        let (mut lo, mut hi) = (f32::MAX, f32::MIN);
        for &d in &depths {
            lo = lo.min(d);
            hi = hi.max(d);
        }
        let scale = if hi > lo { 65535.0 / (hi - lo) } else { 0.0 };
        // Clave invertida: los más lejanos primero.
        let keys: Vec<u16> = depths.par_iter().map(|&d| 65535 - ((d - lo) * scale) as u16).collect();
        let mut counts = vec![0u32; 65536];
        for &k in &keys {
            counts[k as usize] += 1;
        }
        let mut sum = 0;
        for c in counts.iter_mut() {
            let v = *c;
            *c = sum;
            sum += v;
        }
        out.clear();
        out.resize(n, 0);
        for (i, &k) in keys.iter().enumerate() {
            let slot = &mut counts[k as usize];
            out[*slot as usize] = i as u32;
            *slot += 1;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::pointcloud::PointCloud;

    #[test]
    fn gaussian_ply_roundtrip_prune_and_sort() {
        // Plano de puntos LiDAR en z=0 y gaussianas: 100 en el plano + 10 flotando a 20 cm.
        let mut surface = Vec::new();
        for y in 0..20 {
            for x in 0..20 {
                surface.push(Vec3::new(x as f32 * 0.01, y as f32 * 0.01, 0.0));
            }
        }
        let mut pc = PointCloud::default();
        for i in 0..100 {
            pc.positions.push(Vec3::new((i % 10) as f32 * 0.02, (i / 10) as f32 * 0.02, 0.002));
        }
        for i in 0..10 {
            pc.positions.push(Vec3::new(i as f32 * 0.01, 0.1, 0.2));
        }
        pc.colors = vec![[255, 0, 0]; pc.len()];
        let dir = std::env::temp_dir().join("escaner_splat_test");
        fs::create_dir_all(&dir).unwrap();
        let path = dir.join("g.ply");
        pc.write_gaussian_init_ply(&path, 0.5).unwrap();

        let ply = PlyVertices::read(&path).unwrap();
        assert_eq!(ply.count, 110);
        assert_eq!(ply.properties.len(), 17);
        let opts = PruneOptions { max_distance: 0.02, bounds_margin: 0.5, ..Default::default() };
        let (keep, st) = prune_with_surface(&ply, &surface, opts).unwrap();
        assert_eq!(st.kept, 100);
        assert_eq!(st.removed_far, 10);
        let pruned = ply.select(&keep);
        pruned.write(dir.join("p.ply")).unwrap();
        let again = PlyVertices::read(dir.join("p.ply")).unwrap();
        assert_eq!(again.count, 100);
        assert_eq!(again.data, pruned.data);

        let rs = RenderSplats::from_ply(&again).unwrap();
        assert!((rs.colors[0][0] - 1.0).abs() < 0.01 && rs.colors[0][1] < 0.01);
        assert!((rs.colors[0][3] - 0.5).abs() < 1e-4);
        let mut order = Vec::new();
        rs.sort_back_to_front(Vec3::new(0.0, 0.0, 5.0), Vec3::NEG_Z, &mut order);
        assert_eq!(order.len(), 100);
        let mut sorted = order.clone();
        sorted.sort();
        assert_eq!(sorted, (0..100).collect::<Vec<u32>>());
    }
}
