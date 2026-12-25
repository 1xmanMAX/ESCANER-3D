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

/// Bloque compacto: 9 bytes por vóxel (antes 24 con f32), con los campos separados para que la
/// lectura de la distancia no arrastre el color. Los redondeos quedan muy por debajo del ruido del
/// LiDAR: distancia 1/32767 de la truncación (1 µm con 4 cm), color 10 bits por canal.
#[derive(Clone)]
pub struct Block {
    tsdf: [i16; BLOCK_VOXELS],
    /// Peso ×256.
    weight: [u16; BLOCK_VOXELS],
    /// RGB 10:10:10.
    color: [u32; BLOCK_VOXELS],
    /// Peso propio del color ×32: solo cuenta observaciones que aportaron color (con el peso del
    /// TSDF, las que no traen color arrastrarían la media hacia el negro).
    color_weight: [u8; BLOCK_VOXELS],
}

const WEIGHT_SCALE: f32 = 256.0;
const COLOR_WEIGHT_SCALE: f32 = 32.0;
const COLOR_SCALE: f32 = 1023.0 / 255.0;

impl Block {
    fn new() -> Box<Self> {
        Box::new(Self {
            tsdf: [i16::MAX; BLOCK_VOXELS],
            weight: [0; BLOCK_VOXELS],
            color: [0; BLOCK_VOXELS],
            color_weight: [0; BLOCK_VOXELS],
        })
    }
    #[inline]
    pub fn tsdf(&self, i: usize) -> f32 {
        self.tsdf[i] as f32 / 32767.0
    }
    #[inline]
    pub fn weight(&self, i: usize) -> f32 {
        self.weight[i] as f32 / WEIGHT_SCALE
    }
    #[inline]
    pub fn color(&self, i: usize) -> [f32; 3] {
        let c = self.color[i];
        [c & 1023, (c >> 10) & 1023, (c >> 20) & 1023].map(|v| v as f32 / COLOR_SCALE)
    }
    /// Media ponderada de la distancia con una observación nueva.
    #[inline]
    fn fuse(&mut self, i: usize, t: f32, w: f32, max_weight: f32) {
        let w0 = self.weight(i);
        let wn = w0 + w;
        self.tsdf[i] = ((self.tsdf(i) * w0 + t * w) / wn * 32767.0).round() as i16;
        self.weight[i] = (wn.min(max_weight.min(255.0)) * WEIGHT_SCALE).round().max(1.0) as u16;
    }
    #[inline]
    fn fuse_color(&mut self, i: usize, rgb: [f32; 3], w: f32) {
        let w0 = self.color_weight[i] as f32 / COLOR_WEIGHT_SCALE;
        let (old, wn) = (self.color(i), w0 + w);
        if wn <= 0.0 {
            return;
        }
        let c = std::array::from_fn::<u32, 3, _>(|k| {
            (((old[k] * w0 + rgb[k] * w) / wn) * COLOR_SCALE).round().clamp(0.0, 1023.0) as u32
        });
        self.color[i] = c[0] | c[1] << 10 | c[2] << 20;
        self.color_weight[i] = (wn * COLOR_WEIGHT_SCALE).round().clamp(1.0, 255.0) as u8;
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

/// Cuánto se cree cada medida al fundirla. No se guarda con el volumen: es una decisión del programa, no del escaneo.
///
/// Valores elegidos con LiDAR real frente a láser (docs/coordinacion/precision.md, examples/medir_precision.rs).
#[derive(Clone, Copy, Debug)]
pub struct FusionOptions {
    /// Peso de cada nivel de confianza de ARKit (baja, media, alta).
    pub confidence_weight: [f32; 3],
    /// Borrar superficie falsa donde el LiDAR ve a través de ella: cada fotograma repasa uno de cada `carve` bloques ya
    /// reservados que quedan delante de lo medido (0 = nunca: solo se actualiza lo cercano a la medida).
    pub carve: u32,
}

impl FusionOptions {
    /// La fusión original: solo confianza y distancia.
    pub const PLAIN: Self = Self { confidence_weight: [0.25, 0.6, 1.0], carve: 0 };
}

impl Default for FusionOptions {
    fn default() -> Self {
        // La confianza media falla unas 4 veces más que la alta. Bajar además el peso de los cantos y de lo rasante no mejoró
        // nada en los vídeos de comprobación.
        Self { confidence_weight: [0.03, 0.1, 1.0], carve: 8 }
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

pub struct TsdfVolume {
    pub params: TsdfParams,
    pub blocks: Vec<Box<Block>>,
    pub coords: Vec<IVec3>,
    pub index: FxHashMap<IVec3, u32>,
    pub frames_integrated: u64,
    /// Se suma a cada medida al fundirla (m): corrige un LiDAR que lee corto (plane_check). No se guarda.
    pub depth_offset: f32,
    /// Tampoco se guarda.
    pub options: FusionOptions,
}

impl TsdfVolume {
    pub fn new(params: TsdfParams) -> Self {
        Self { params, blocks: Vec::new(), coords: Vec::new(), index: FxHashMap::default(), frames_integrated: 0, depth_offset: 0.0, options: FusionOptions::default() }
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
        let opt = self.options;
        let px = weigh(f, self.depth_offset, (p.min_depth, p.max_depth), &opt);
        let at = |u: usize, v: usize| px[v * f.width + u];
        let inv_block = 1.0 / self.block_size_m();
        let world_to_cam = f.cam_to_world.inverse();

        // 1) Reserva de bloques: recorre cada píxel válido y marca los bloques en la banda ±truncación.
        let rows: Vec<FxHashSet<IVec3>> = (0..f.height)
            .into_par_iter()
            .map(|v| {
                let mut set = FxHashSet::default();
                for u in 0..f.width {
                    let WeighedPixel { depth: d, weight } = at(u, v);
                    if weight <= 0.0 {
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
        // Bloques por delante de la medida: todo el bloque es espacio vacío para esta cámara.
        let mut through = vec![false; if opt.carve > 0 { self.blocks.len() } else { 0 }];
        if opt.carve > 0 {
            let margin = p.truncation + self.block_size_m() * 0.87;
            for i in ((self.frames_integrated % opt.carve as u64) as usize..self.blocks.len()).step_by(opt.carve as usize) {
                if touched[i] {
                    continue;
                }
                let c = world_to_cam.transform_point3((self.coords[i].as_vec3() + 0.5) * self.block_size_m());
                if c.z < p.min_depth || c.z > p.max_depth {
                    continue;
                }
                let Some((u, v)) = f.intrinsics.project(c) else { continue };
                if u >= 0.0 && v >= 0.0 && (u as usize) < f.width && (v as usize) < f.height {
                    let q = at(u as usize, v as usize);
                    through[i] = q.weight > 0.0 && q.depth - c.z > margin;
                }
            }
        }

        // 2) Actualización paralela por bloque: proyección de cada vóxel al mapa de profundidad.
        let vs = p.voxel_size;
        let coords = &self.coords;
        let updated = self
            .blocks
            .par_iter_mut()
            .enumerate()
            .filter(|(i, _)| touched[*i] || through.get(*i) == Some(&true))
            .map(|(i, blk)| {
                let origin = coords[i] * BLOCK;
                let carving = !touched[i];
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
                            let q = at(ui, vi);
                            if q.weight <= 0.0 {
                                continue;
                            }
                            let sdf = q.depth - pc.z;
                            if sdf < -p.truncation {
                                continue; // detrás de la superficie, no observado
                            }
                            let t = (sdf / p.truncation).min(1.0);
                            let mut wi = q.weight;
                            let li = local_index(x, y, z);
                            if carving {
                                if t < 1.0 || blk.weight[li] == 0 {
                                    continue;
                                }
                                wi *= opt.carve as f32;
                            }
                            blk.fuse(li, t, wi, p.max_weight);
                            if t.abs() < 1.0
                                && let Some(img) = &f.color
                                && let Some(rgb) = img.sample_normalized(uf / f.width as f32, vf / f.height as f32)
                            {
                                // Más peso al color cerca de la superficie (menos mezcla con el fondo).
                                blk.fuse_color(li, rgb, wi * (1.0 - t.abs()));
                            }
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
        Some((self.blocks[i].tsdf(li), self.blocks[i].weight(li)))
    }
}

impl TsdfVolume {
    /// Funde `other` en este volumen aplicando `t` (other → este), como `transformLayer` +
    /// `mergeLayer` de voxblox: muestreo trilineal de la distancia y media ponderada por peso.
    /// Solo rellena los bloques de `region` (coordenadas de bloque, máximo excluido).
    pub fn merge_transformed(&mut self, other: &TsdfVolume, t: Mat4, region: (IVec3, IVec3)) {
        let (sb, db) = (other.block_size_m(), self.block_size_m());
        let mut wanted: FxHashSet<IVec3> = FxHashSet::default();
        // Un bloque girado cabe en la esfera de radio √3/2·lado alrededor de su centro.
        let r = Vec3::splat(sb * 0.5 * 3f32.sqrt());
        for c in &other.coords {
            let centre = t.transform_point3((c.as_vec3() + 0.5) * sb);
            let lo = ((centre - r) / db).floor().as_ivec3().max(region.0);
            let hi = ((centre + r) / db).floor().as_ivec3().min(region.1 - 1);
            for z in lo.z..=hi.z {
                for y in lo.y..=hi.y {
                    for x in lo.x..=hi.x {
                        wanted.insert(IVec3::new(x, y, z));
                    }
                }
            }
        }
        let inv = t.inverse();
        let (dv, sv) = (self.params.voxel_size, other.params.voxel_size);
        // La distancia va normalizada por la truncación de cada volumen.
        let rescale = other.params.truncation / self.params.truncation;
        let max_w = self.params.max_weight;
        let sampled: Vec<(IVec3, Vec<(u16, f32, f32, [f32; 3])>)> = wanted
            .into_par_iter()
            .map(|b| {
                let mut out = Vec::new();
                let mut near = NearBlock::new(other);
                for z in 0..BLOCK {
                    for y in 0..BLOCK {
                        for x in 0..BLOCK {
                            let g = b * BLOCK + IVec3::new(x, y, z);
                            let q = inv.transform_point3((g.as_vec3() + 0.5) * dv) / sv - 0.5;
                            let base = q.floor();
                            let f = q - base;
                            let (mut d, mut w, mut seen) = (0.0, 0.0, 0.0);
                            for k in 0..8 {
                                let o = IVec3::new(k & 1, (k >> 1) & 1, k >> 2);
                                let Some((td, tw)) = near.get(base.as_ivec3() + o) else { continue };
                                let c = if o.x == 1 { f.x } else { 1.0 - f.x }
                                    * if o.y == 1 { f.y } else { 1.0 - f.y }
                                    * if o.z == 1 { f.z } else { 1.0 - f.z };
                                d += c * td;
                                w += c * tw;
                                seen += c;
                            }
                            // Tolera vecinos sin observar (borde de la banda), no una mayoría.
                            if seen < 0.5 {
                                continue;
                            }
                            d /= seen;
                            let rgb = near.color((q + 0.5).floor().as_ivec3());
                            out.push((local_index(x, y, z) as u16, (d * rescale).clamp(-1.0, 1.0), w, rgb));
                        }
                    }
                }
                (b, out)
            })
            .collect();
        for (b, voxels) in sampled {
            if voxels.is_empty() {
                continue;
            }
            let i = self.get_or_alloc(b);
            let blk = &mut self.blocks[i];
            for (li, d, w, rgb) in voxels {
                blk.fuse(li as usize, d, w, max_w);
                if rgb[0] >= 0.0 && d.abs() < 1.0 {
                    blk.fuse_color(li as usize, rgb, w.min(4.0) * (1.0 - d.abs()));
                }
            }
        }
    }
}

#[derive(Clone, Copy, Default)]
pub(crate) struct WeighedPixel {
    pub depth: f32,
    /// 0 = no usar.
    pub weight: f32,
}

/// Profundidad utilizable y peso de cada píxel, una vez por fotograma.
pub(crate) fn weigh(f: &DepthFrame, offset: f32, (near, far): (f32, f32), o: &FusionOptions) -> Vec<WeighedPixel> {
    let (w, h) = (f.width, f.height);
    let raw = |u: usize, v: usize| {
        let d = f.depth[v * f.stride + u] + offset;
        if d.is_finite() && d > offset && d >= near && d <= far { d } else { 0.0 }
    };
    let mut out = vec![WeighedPixel::default(); w * h];
    out.par_chunks_mut(w).enumerate().for_each(|(v, row)| {
        for (u, px) in row.iter_mut().enumerate() {
            let d = raw(u, v);
            if d <= 0.0 {
                continue;
            }
            let conf = f.confidence.map_or(2, |(c, cs)| c[v * cs + u]);
            if conf < f.min_confidence {
                continue;
            }
            // El ruido del LiDAR crece con el cuadrado de la distancia.
            let weight = o.confidence_weight[(conf as usize).min(2)] / (1.0 + d * d);
            *px = WeighedPixel { depth: d, weight };
        }
    });
    out
}

/// Lectura de vóxeles que recuerda el último bloque (casi todos los accesos seguidos son al mismo).
pub(crate) struct NearBlock<'a> {
    vol: &'a TsdfVolume,
    coord: IVec3,
    block: Option<&'a Block>,
}

impl<'a> NearBlock<'a> {
    pub(crate) fn new(vol: &'a TsdfVolume) -> Self {
        Self { vol, coord: IVec3::MAX, block: None }
    }
    /// ¿Está reservado el bloque `b`?
    pub(crate) fn has(&mut self, b: IVec3) -> bool {
        if b != self.coord {
            self.coord = b;
            self.block = self.vol.index.get(&b).map(|&i| &*self.vol.blocks[i as usize]);
        }
        self.block.is_some()
    }
    fn locate(&mut self, g: IVec3) -> (Option<&Block>, usize) {
        self.has(g.div_euclid(IVec3::splat(BLOCK)));
        let l = g.rem_euclid(IVec3::splat(BLOCK));
        (self.block, local_index(l.x, l.y, l.z))
    }
    /// (distancia, peso) si el vóxel tiene observaciones.
    pub(crate) fn get(&mut self, g: IVec3) -> Option<(f32, f32)> {
        let (b, i) = self.locate(g);
        b.filter(|b| b.weight[i] > 0).map(|b| (b.tsdf(i), b.weight(i)))
    }
    /// Color, o negativo si no hay.
    fn color(&mut self, g: IVec3) -> [f32; 3] {
        let (b, i) = self.locate(g);
        b.filter(|b| b.color_weight[i] > 0).map_or([-1.0; 3], |b| b.color(i))
    }
}

// ───────────────────────────── Persistencia (secciones en disco) ─────────────────────────────

const MAGIC: &[u8; 8] = b"ESCTSDF2";

impl TsdfVolume {
    /// Guarda el volumen (bloques con peso > 0) en formato binario little-endian.
    /// Cabecera: magic, 5×f32 de parámetros, u64 frames, u32 bloques; luego por bloque
    /// 3×i32 coordenada + distancia i16, peso u16, color u32 y peso de color u8 (512 de cada uno).
    ///
    /// Escribe aparte y renombra: si la app se cierra a medias queda intacto el guardado anterior.
    pub fn save(&self, path: &std::path::Path) -> std::io::Result<()> {
        let tmp = path.with_extension("tmp");
        self.write_to(&tmp)?;
        std::fs::rename(tmp, path)
    }

    fn write_to(&self, path: &std::path::Path) -> std::io::Result<()> {
        use std::io::Write;
        let mut w = std::io::BufWriter::new(std::fs::File::create(path)?);
        let p = &self.params;
        w.write_all(MAGIC)?;
        for v in [p.voxel_size, p.truncation, p.min_depth, p.max_depth, p.max_weight] {
            w.write_all(&v.to_le_bytes())?;
        }
        w.write_all(&self.frames_integrated.to_le_bytes())?;
        let used: Vec<usize> = (0..self.blocks.len()).filter(|&i| self.blocks[i].weight.iter().any(|&x| x > 0)).collect();
        w.write_all(&(used.len() as u32).to_le_bytes())?;
        let mut buf = Vec::with_capacity(std::mem::size_of::<Block>() + 12);
        for i in used {
            buf.clear();
            let (b, c) = (&self.blocks[i], self.coords[i]);
            for v in c.to_array() {
                buf.extend_from_slice(&v.to_le_bytes());
            }
            b.tsdf.iter().for_each(|v| buf.extend_from_slice(&v.to_le_bytes()));
            b.weight.iter().for_each(|v| buf.extend_from_slice(&v.to_le_bytes()));
            b.color.iter().for_each(|v| buf.extend_from_slice(&v.to_le_bytes()));
            buf.extend_from_slice(&b.color_weight);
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
        let per_block = 12 + BLOCK_VOXELS * 9;
        let mut buf = vec![0u8; per_block];
        for _ in 0..n {
            r.read_exact(&mut buf)?;
            let i = |k: usize| i32::from_le_bytes(buf[k..k + 4].try_into().unwrap());
            let coord = IVec3::new(i(0), i(4), i(8));
            let idx = vol.get_or_alloc(coord);
            let b = &mut vol.blocks[idx];
            let u2 = |k: usize| [buf[k], buf[k + 1]];
            const N: usize = BLOCK_VOXELS;
            for v in 0..N {
                b.tsdf[v] = i16::from_le_bytes(u2(12 + 2 * v));
                b.weight[v] = u16::from_le_bytes(u2(12 + 2 * N + 2 * v));
                let c = 12 + 4 * N + 4 * v;
                b.color[v] = u32::from_le_bytes([buf[c], buf[c + 1], buf[c + 2], buf[c + 3]]);
            }
            b.color_weight.copy_from_slice(&buf[12 + 8 * N..]);
        }
        Ok(vol)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::surface_nets::extract_mesh;

    const K: Intrinsics = Intrinsics { fx: 212.0, fy: 212.0, cx: 128.0, cy: 96.0 };

    fn frame<'a>(depth: &'a [f32], conf: Option<&'a [u8]>) -> DepthFrame<'a> {
        DepthFrame { depth, width: 256, height: 192, stride: 256, confidence: conf.map(|c| (c, 256)), min_confidence: 1, intrinsics: K, cam_to_world: Mat4::IDENTITY, color: None }
    }

    #[test]
    fn seeing_through_a_ghost_erases_it() {
        // Un instante con algo falso a 0,7 m y luego la pared de verdad, a 1,5 m.
        let (ghost, wall) = (vec![0.7f32; 256 * 192], vec![1.5f32; 256 * 192]);
        let ghosts = |o: FusionOptions| {
            let mut vol = TsdfVolume::new(TsdfParams::default());
            vol.options = o;
            (0..3).for_each(|_| _ = vol.integrate(&frame(&ghost, None)));
            (0..60).for_each(|_| _ = vol.integrate(&frame(&wall, None)));
            let m = extract_mesh(&vol, 0.5);
            assert!(m.positions.iter().filter(|p| (p[2] - 1.5).abs() < 0.01).count() > 5000);
            // Los bloques cortados por el borde de la imagen no se repasan.
            m.positions.iter().filter(|p| p[2] < 1.0 && p[0].abs() < 0.32 && p[1].abs() < 0.22).count()
        };
        let (before, left) = (ghosts(FusionOptions::PLAIN), ghosts(FusionOptions::default()));
        assert!(before > 2000 && left == 0, "{before} {left}");
    }
}
