//! Fusión volumétrica TSDF dispersa (estilo KinectFusion / Voxel Hashing de Nießner et al.).
//!
//! El espacio se divide en bloques de 8³ vóxeles que solo se reservan cerca de la superficie
//! observada, así la memoria escala con el área escaneada y no con el volumen.
//! La integración de cada frame es paralela por bloque (rayon).

use crate::camera::{ColorImage, Intrinsics};
use glam::{IVec3, Mat4, Vec3};
use rayon::prelude::*;
use rustc_hash::{FxHashMap, FxHashSet};

pub const BLOCK: i32 = 8;
pub const BLOCK_VOXELS: usize = (BLOCK * BLOCK * BLOCK) as usize;

#[derive(Clone)]
pub struct Block {
    /// Distancia truncada normalizada en [-1, 1].
    pub tsdf: [f32; BLOCK_VOXELS],
    pub weight: [f32; BLOCK_VOXELS],
    /// Color RGB acumulado (media ponderada), [0,255].
    pub color: [[f32; 3]; BLOCK_VOXELS],
    /// Peso propio del color: solo cuenta observaciones que aportaron color (si se usara el peso
    /// del TSDF, las observaciones sin color arrastrarían la media hacia el negro).
    pub color_weight: [f32; BLOCK_VOXELS],
}

impl Block {
    fn new() -> Box<Self> {
        Box::new(Self {
            tsdf: [1.0; BLOCK_VOXELS],
            weight: [0.0; BLOCK_VOXELS],
            color: [[0.0; 3]; BLOCK_VOXELS],
            color_weight: [0.0; BLOCK_VOXELS],
        })
    }
}

#[inline]
pub fn local_index(x: i32, y: i32, z: i32) -> usize {
    (x + y * BLOCK + z * BLOCK * BLOCK) as usize
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct TsdfParams {
    /// Lado del vóxel en metros (p. ej. 0.005 = 5 mm).
    pub voxel_size: f32,
    /// Distancia de truncamiento en metros (típico: 3–5 vóxeles).
    pub truncation: f32,
    pub min_depth: f32,
    pub max_depth: f32,
    /// Límite del peso acumulado (permite adaptarse a cambios / reduce deriva).
    pub max_weight: f32,
}

impl Default for TsdfParams {
    fn default() -> Self {
        Self { voxel_size: 0.01, truncation: 0.04, min_depth: 0.1, max_depth: 5.0, max_weight: 64.0 }
    }
}

/// Un frame de profundidad (z en metros, convención OpenCV) con su pose cámara→mundo.
pub struct DepthFrame<'a> {
    pub depth: &'a [f32],
    pub width: usize,
    pub height: usize,
    /// Paso entre filas, en elementos f32.
    pub stride: usize,
    /// Confianza ARKit (0 baja, 1 media, 2 alta) y su paso entre filas en bytes.
    pub confidence: Option<(&'a [u8], usize)>,
    pub min_confidence: u8,
    /// Intrínsecos a la resolución del mapa de profundidad.
    pub intrinsics: Intrinsics,
    pub cam_to_world: Mat4,
    pub color: Option<ColorImage<'a>>,
}

impl DepthFrame<'_> {
    #[inline]
    fn depth_at(&self, u: usize, v: usize) -> Option<(f32, f32)> {
        let d = self.depth[v * self.stride + u];
        if !d.is_finite() || d <= 0.0 {
            return None;
        }
        let w = match self.confidence {
            Some((c, cs)) => {
                let conf = c[v * cs + u];
                if conf < self.min_confidence {
                    return None;
                }
                match conf {
                    0 => 0.25,
                    1 => 0.6,
                    _ => 1.0,
                }
            }
            None => 1.0,
        };
        Some((d, w))
    }
}

pub struct TsdfVolume {
    pub params: TsdfParams,
    pub blocks: Vec<Box<Block>>,
    pub coords: Vec<IVec3>,
    pub index: FxHashMap<IVec3, u32>,
    pub frames_integrated: u64,
}

impl TsdfVolume {
    pub fn new(params: TsdfParams) -> Self {
        Self { params, blocks: Vec::new(), coords: Vec::new(), index: FxHashMap::default(), frames_integrated: 0 }
    }

    pub fn reset(&mut self) {
        self.blocks.clear();
        self.coords.clear();
        self.index.clear();
        self.frames_integrated = 0;
    }

    pub fn block_size_m(&self) -> f32 {
        self.params.voxel_size * BLOCK as f32
    }

    /// Bytes aproximados en uso.
    pub fn memory_bytes(&self) -> usize {
        self.blocks.len() * std::mem::size_of::<Block>()
    }

    fn get_or_alloc(&mut self, b: IVec3) -> usize {
        if let Some(&i) = self.index.get(&b) {
            return i as usize;
        }
        let i = self.blocks.len();
        self.blocks.push(Block::new());
        self.coords.push(b);
        self.index.insert(b, i as u32);
        i
    }

    /// Integra un frame. Devuelve el número de bloques actualizados.
    pub fn integrate(&mut self, f: &DepthFrame) -> usize {
        let p = self.params;
        let inv_block = 1.0 / self.block_size_m();
        let world_to_cam = f.cam_to_world.inverse();

        // 1) Reserva de bloques: recorre cada píxel válido y marca los bloques en la banda ±truncación.
        let rows: Vec<FxHashSet<IVec3>> = (0..f.height)
            .into_par_iter()
            .map(|v| {
                let mut set = FxHashSet::default();
                for u in 0..f.width {
                    let Some((d, _)) = f.depth_at(u, v) else { continue };
                    if d < p.min_depth || d > p.max_depth {
                        continue;
                    }
                    let pc = f.intrinsics.unproject(u as f32 + 0.5, v as f32 + 0.5, d);
                    let steps = ((2.0 * p.truncation) / (self.block_size_m() * 0.5)).ceil().max(1.0) as i32;
                    for s in 0..=steps {
                        let z = d - p.truncation + 2.0 * p.truncation * (s as f32 / steps as f32);
                        if z <= 0.0 {
                            continue;
                        }
                        let pw = f.cam_to_world.transform_point3(pc * (z / d));
                        set.insert((pw * inv_block).floor().as_ivec3());
                    }
                }
                set
            })
            .collect();
        let mut touched: Vec<bool> = Vec::new();
        let mut any = false;
        for set in rows {
            for b in set {
                let i = self.get_or_alloc(b);
                if touched.len() <= i {
                    touched.resize(i + 1, false);
                }
                touched[i] = true;
                any = true;
            }
        }
        if !any {
            return 0;
        }
        touched.resize(self.blocks.len(), false);

        // 2) Actualización paralela por bloque: proyección de cada vóxel al mapa de profundidad.
        let vs = p.voxel_size;
        let coords = &self.coords;
        let updated = self
            .blocks
            .par_iter_mut()
            .enumerate()
            .filter(|(i, _)| touched[*i])
            .map(|(i, blk)| {
                let origin = coords[i] * BLOCK;
                for z in 0..BLOCK {
                    for y in 0..BLOCK {
                        for x in 0..BLOCK {
                            let g = origin + IVec3::new(x, y, z);
                            let pw = (g.as_vec3() + Vec3::splat(0.5)) * vs;
                            let pc = world_to_cam.transform_point3(pw);
                            if pc.z < p.min_depth || pc.z > p.max_depth + p.truncation {
                                continue;
                            }
                            let Some((uf, vf)) = f.intrinsics.project(pc) else { continue };
                            if uf < 0.0 || vf < 0.0 {
                                continue;
                            }
                            let (ui, vi) = (uf as usize, vf as usize);
                            if ui >= f.width || vi >= f.height {
                                continue;
                            }
                            let Some((d, wconf)) = f.depth_at(ui, vi) else { continue };
                            if d < p.min_depth || d > p.max_depth {
                                continue;
                            }
                            let sdf = d - pc.z;
                            if sdf < -p.truncation {
                                continue; // detrás de la superficie, no observado
                            }
                            let t = (sdf / p.truncation).min(1.0);
                            // Peso: confianza del sensor y caída cuadrática con la distancia (ruido LiDAR ∝ d²).
                            let wi = wconf / (1.0 + d * d);
                            let li = local_index(x, y, z);
                            let w0 = blk.weight[li];
                            let wn = w0 + wi;
                            blk.tsdf[li] = (blk.tsdf[li] * w0 + t * wi) / wn;
                            if t.abs() < 1.0 {
                                if let Some(img) = &f.color {
                                    let nu = uf / f.width as f32;
                                    let nv = vf / f.height as f32;
                                    if let Some(rgb) = img.sample_normalized(nu, nv) {
                                        // Más peso al color cerca de la superficie (menos mezcla con el fondo).
                                        let wc = wi * (1.0 - t.abs());
                                        let cw0 = blk.color_weight[li];
                                        let cwn = cw0 + wc;
                                        if cwn > 0.0 {
                                            let c = &mut blk.color[li];
                                            for k in 0..3 {
                                                c[k] = (c[k] * cw0 + rgb[k] * wc) / cwn;
                                            }
                                            blk.color_weight[li] = cwn.min(p.max_weight);
                                        }
                                    }
                                }
                            }
                            blk.weight[li] = wn.min(p.max_weight);
                        }
                    }
                }
                1usize
            })
            .sum();
        self.frames_integrated += 1;
        updated
    }

    /// Valor (tsdf, peso) del vóxel global `g`.
    pub fn voxel(&self, g: IVec3) -> Option<(f32, f32)> {
        let b = g.div_euclid(IVec3::splat(BLOCK));
        let l = g.rem_euclid(IVec3::splat(BLOCK));
        let i = *self.index.get(&b)? as usize;
        let li = local_index(l.x, l.y, l.z);
        Some((self.blocks[i].tsdf[li], self.blocks[i].weight[li]))
    }
}

// ───────────────────────────── Persistencia (secciones en disco) ─────────────────────────────

const MAGIC: &[u8; 8] = b"ESCTSDF1";

impl TsdfVolume {
    /// Guarda el volumen (bloques con peso > 0) en formato binario little-endian.
    /// Cabecera: magic, 5×f32 de parámetros, u64 frames, u32 bloques; luego por bloque
    /// 3×i32 coordenada + tsdf, peso, color (3 canales) y peso de color, cada uno 512×f32.
    pub fn save(&self, path: &std::path::Path) -> std::io::Result<()> {
        use std::io::Write;
        let mut w = std::io::BufWriter::new(std::fs::File::create(path)?);
        let p = &self.params;
        w.write_all(MAGIC)?;
        for v in [p.voxel_size, p.truncation, p.min_depth, p.max_depth, p.max_weight] {
            w.write_all(&v.to_le_bytes())?;
        }
        w.write_all(&self.frames_integrated.to_le_bytes())?;
        let used: Vec<usize> = (0..self.blocks.len()).filter(|&i| self.blocks[i].weight.iter().any(|&x| x > 0.0)).collect();
        w.write_all(&(used.len() as u32).to_le_bytes())?;
        let mut buf = Vec::with_capacity(std::mem::size_of::<Block>() + 12);
        for i in used {
            buf.clear();
            let (b, c) = (&self.blocks[i], self.coords[i]);
            for v in c.to_array() {
                buf.extend_from_slice(&v.to_le_bytes());
            }
            for arr in [&b.tsdf, &b.weight, &b.color_weight] {
                arr.iter().for_each(|v| buf.extend_from_slice(&v.to_le_bytes()));
            }
            b.color.iter().flatten().for_each(|v| buf.extend_from_slice(&v.to_le_bytes()));
            w.write_all(&buf)?;
        }
        w.flush()
    }

    pub fn load(path: &std::path::Path) -> std::io::Result<Self> {
        use std::io::{Error, ErrorKind, Read};
        let mut r = std::io::BufReader::new(std::fs::File::open(path)?);
        let mut magic = [0u8; 8];
        r.read_exact(&mut magic)?;
        if &magic != MAGIC {
            return Err(Error::new(ErrorKind::InvalidData, "no es un TSDF de ESCANER-3D"));
        }
        let mut f4 = [0u8; 4];
        let mut rf = |r: &mut std::io::BufReader<std::fs::File>| -> std::io::Result<f32> {
            r.read_exact(&mut f4)?;
            Ok(f32::from_le_bytes(f4))
        };
        let params = TsdfParams {
            voxel_size: rf(&mut r)?,
            truncation: rf(&mut r)?,
            min_depth: rf(&mut r)?,
            max_depth: rf(&mut r)?,
            max_weight: rf(&mut r)?,
        };
        let mut u8b = [0u8; 8];
        r.read_exact(&mut u8b)?;
        let frames = u64::from_le_bytes(u8b);
        let mut u4 = [0u8; 4];
        r.read_exact(&mut u4)?;
        let n = u32::from_le_bytes(u4) as usize;
        let mut vol = TsdfVolume::new(params);
        vol.frames_integrated = frames;
        let per_block = 12 + 4 * BLOCK_VOXELS * 6;
        let mut buf = vec![0u8; per_block];
        for _ in 0..n {
            r.read_exact(&mut buf)?;
            let f = |k: usize| f32::from_le_bytes(buf[k..k + 4].try_into().unwrap());
            let i = |k: usize| i32::from_le_bytes(buf[k..k + 4].try_into().unwrap());
            let coord = IVec3::new(i(0), i(4), i(8));
            let idx = vol.get_or_alloc(coord);
            let b = &mut vol.blocks[idx];
            let base = 12;
            for v in 0..BLOCK_VOXELS {
                b.tsdf[v] = f(base + 4 * v);
                b.weight[v] = f(base + 4 * (BLOCK_VOXELS + v));
                b.color_weight[v] = f(base + 4 * (2 * BLOCK_VOXELS + v));
                for k in 0..3 {
                    b.color[v][k] = f(base + 4 * (3 * BLOCK_VOXELS + 3 * v + k));
                }
            }
        }
        Ok(vol)
    }
}
