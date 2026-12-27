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
    pub(crate) tsdf: [i16; BLOCK_VOXELS],
    /// Peso ×256.
    pub(crate) weight: [u16; BLOCK_VOXELS],
    /// RGB 10:10:10.
    color: [u32; BLOCK_VOXELS],
    /// Peso propio del color ×32: solo cuenta observaciones que aportaron color (con el peso del
    /// TSDF, las que no traen color arrastrarían la media hacia el negro).
    color_weight: [u8; BLOCK_VOXELS],
    /// Desde qué distancia se ha visto mejor cada vóxel de la banda, en pasos de 2 cm (0 = sin dato).
    near: [u8; BLOCK_VOXELS],
    /// Hacia dónde mira la superficie de la que habla cada vóxel de la banda (`face_code`; 0 = sin dato).
    face: [u8; BLOCK_VOXELS],
}

pub(crate) const WEIGHT_SCALE: f32 = 256.0;
const COLOR_WEIGHT_SCALE: f32 = 32.0;
const COLOR_SCALE: f32 = 1023.0 / 255.0;

impl Block {
    fn new() -> Box<Self> {
        Box::new(Self {
            tsdf: [i16::MAX; BLOCK_VOXELS],
            weight: [0; BLOCK_VOXELS],
            color: [0; BLOCK_VOXELS],
            color_weight: [0; BLOCK_VOXELS],
            near: [0; BLOCK_VOXELS],
            face: [0; BLOCK_VOXELS],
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
    /// Desde qué distancia se ha visto mejor el vóxel (m). `None` si no se ha apuntado.
    #[inline]
    pub fn nearest(&self, i: usize) -> Option<f32> {
        (self.near[i] > 0).then(|| self.near[i] as f32 * 0.02)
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
    /// Quitar del LiDAR los «píxeles voladores»: en un borde, su interpolación da profundidades a medio camino entre el
    /// objeto y el fondo. Solo a la resolución del sensor (ancho ≤ 320); la red no los hace así.
    pub drop_flying: bool,
    /// Para objetos: no promediar las dos caras de una pared fina (un balde), que se anulan. Cada vóxel es de una cara; lo visto desde el lado contrario solo
    /// se lo queda si lo ve más de estos vóxeles más afuera (0 = no se miran las caras). Con poco margen, una pared más
    /// fina que un vóxel se agujerea; con mucho, engorda hacia ese lado.
    pub two_sided: f32,
    /// Para objetos: una pasada a menos de `nearer` veces la distancia anterior sustituye a la lejana, y una lejana apenas toca lo
    /// ya visto de cerca (0 = no).
    pub nearer: f32,
    /// Fotogramas que conserva lo lejano al llegar la pasada cercana, y exponente con el que cede una lejana.
    pub nearer_keep: f32,
    pub nearer_power: f32,
    /// En prueba, apagado: donde dos lados opuestos se contradicen (paredes más finas que la banda), guardar además lo que ve cada
    /// uno por separado, y sacar cada cara de la malla de lo suyo (`caras.rs`). Idea de «Directional TSDF» (Splietker y Behnke, 2019).
    pub split_sides: bool,
}

impl FusionOptions {
    /// La fusión original: solo confianza y distancia.
    pub const PLAIN: Self = Self { confidence_weight: [0.25, 0.6, 1.0], carve: 0, drop_flying: false, two_sided: 0.0, nearer: 0.0, nearer_keep: 8.0, nearer_power: 4.0, split_sides: false };
}

impl FusionOptions {
    /// Un objeto rodeado de cerca, con vóxel de 5 mm o menos (examples/balde.rs).
    pub fn object() -> Self {
        Self { two_sided: 2.5, nearer: 0.6, ..Self::default() }
    }
}

impl Default for FusionOptions {
    fn default() -> Self {
        // La confianza media falla unas 4 veces más que la alta. Bajar además el peso de los cantos y de lo rasante no mejoró
        // nada en los vídeos de comprobación.
        Self { confidence_weight: [0.03, 0.1, 1.0], carve: 8, drop_flying: true, two_sided: 0.0, nearer: 0.0, nearer_keep: 8.0, nearer_power: 4.0, split_sides: false }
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
    /// Por bloque, los dos lados de sus paredes finas (`FusionOptions::split_sides`). No se guarda en disco.
    pub(crate) sides: Vec<Option<Box<[Block; 2]>>>,
    /// Sube con cada fusión. `stamps` guarda, por bloque, su valor en el último cambio: así la miniatura rehace solo lo nuevo.
    pub changes: u64,
    pub stamps: Vec<u64>,
    /// Distinto en cada volumen y tras cada `reset`: con otro, lo recordado de antes no vale.
    pub id: u64,
    /// Si no está vacío, solo se funde en estos bloques: para rehacer un trozo (`cierre`).
    pub(crate) solo: FxHashSet<IVec3>,
}

fn new_id() -> u64 {
    static NEXT: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(1);
    NEXT.fetch_add(1, std::sync::atomic::Ordering::Relaxed)
}

impl TsdfVolume {
    pub fn new(params: TsdfParams) -> Self {
        Self { params, blocks: Vec::new(), coords: Vec::new(), index: FxHashMap::default(), frames_integrated: 0, depth_offset: 0.0, options: FusionOptions::default(), sides: Vec::new(), changes: 0, stamps: Vec::new(), id: new_id(), solo: FxHashSet::default() }
    }

    pub fn reset(&mut self) {
        self.blocks.clear();
        self.coords.clear();
        self.index.clear();
        self.stamps.clear();
        self.sides.clear();
        self.id = new_id();
        self.frames_integrated = 0;
    }

    pub fn block_size_m(&self) -> f32 {
        self.params.voxel_size * BLOCK as f32
    }

    /// Bytes aproximados en uso.
    pub fn memory_bytes(&self) -> usize {
        (self.blocks.len() + 2 * self.sides.iter().flatten().count()) * std::mem::size_of::<Block>() + self.sides.len() * 8
    }

    /// Índice del bloque, reservándolo si no estaba.
    #[cfg_attr(not(feature = "densa"), allow(dead_code))]
    pub(crate) fn reserva(&mut self, b: IVec3) -> usize {
        self.get_or_alloc(b)
    }

    fn get_or_alloc(&mut self, b: IVec3) -> usize {
        if let Some(&i) = self.index.get(&b) {
            return i as usize;
        }
        let i = self.blocks.len();
        self.blocks.push(Block::new());
        self.coords.push(b);
        self.stamps.push(self.changes);
        self.sides.push(None);
        self.index.insert(b, i as u32);
        i
    }

    /// Integra un frame. Devuelve el número de bloques actualizados.
    pub fn integrate(&mut self, f: &DepthFrame) -> usize {
        let p = self.params;
        let opt = self.options;
        let px = weigh(f, self.depth_offset, (p.min_depth, p.max_depth), &opt);
        let world_to_cam = f.cam_to_world.inverse();

        // 1) Reserva de bloques: los que caen en la banda ±truncación de algún píxel válido.
        let mut touched = vec![false; self.blocks.len()];
        let bands = self.band_blocks(f, &px);
        for i in bands.iter().flat_map(|b| &b.0) {
            touched[*i as usize] = true;
        }
        for b in bands.into_iter().flat_map(|b| b.1) {
            if !self.solo.is_empty() && !self.solo.contains(&b) {
                continue;
            }
            let i = self.get_or_alloc(b);
            if touched.len() <= i {
                touched.resize(i + 1, false);
            }
            touched[i] = true;
        }
        if !touched.contains(&true) {
            return 0;
        }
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
                    let q = px[v as usize * f.width + u as usize];
                    through[i] = q.weight > 0.0 && q.depth - c.z > margin;
                }
            }
        }

        self.changes += 1;
        for (i, s) in self.stamps.iter_mut().enumerate() {
            if touched[i] || through.get(i) == Some(&true) {
                *s = self.changes;
            }
        }

        // 2) Actualización paralela por bloque: proyección de cada vóxel al mapa de profundidad.
        let update = Update::new(f, &px, world_to_cam, p, &opt);
        // Solo los bloques con trabajo: rayon reparte por igual lo que recibe.
        let mut work: Vec<(&mut Block, &mut Option<Box<[Block; 2]>>, IVec3, bool)> = self
            .blocks
            .iter_mut()
            .zip(&mut self.sides)
            .zip(&self.coords)
            .enumerate()
            .filter_map(|(i, ((blk, sides), &c))| {
                let carving = !touched[i];
                (!carving || through.get(i) == Some(&true)).then_some((&mut **blk, sides, c, carving))
            })
            .collect();
        work.par_iter_mut().with_min_len(8).for_each(|(blk, sides, c, carving)| {
            if *carving { update.block::<true>(blk, sides, *c) } else { update.block::<false>(blk, sides, *c) }
        });
        self.frames_integrated += 1;
        work.len()
    }

    /// Los bloques que tocaría `integrate`.
    pub(crate) fn banda(p: TsdfParams, o: &FusionOptions, f: &DepthFrame) -> FxHashSet<IVec3> {
        let px = weigh(f, 0.0, (p.min_depth, p.max_depth), o);
        Self::new(p).band_blocks(f, &px).into_iter().flat_map(|b| b.1).collect()
    }

    /// Pone el bloque `c` como en `de`; si allí no está, vacío.
    pub(crate) fn cambia(&mut self, c: IVec3, de: &mut Self) {
        let nuevo = de.index.get(&c).map(|i| std::mem::replace(&mut de.blocks[*i as usize], Block::new()));
        if nuevo.is_none() && !self.index.contains_key(&c) { return }
        let i = self.get_or_alloc(c);
        self.blocks[i] = nuevo.unwrap_or_else(Block::new);
        self.sides[i] = None;
        self.stamps[i] = self.changes;
    }

    /// Bloques en la banda ±truncación de los píxeles válidos, por franjas de filas: índices de los ya reservados y coordenadas
    /// de los que faltan, siempre en el mismo orden y con alguna repetición.
    ///
    /// Se miran todos los píxeles: saltarse filas o columnas (nvblox y Open3D miran una de cada 4) deja sin reservar bloques
    /// que la superficie solo roza. Lo caro era el hash por muestra, y casi todas repiten el bloque del píxel anterior.
    fn band_blocks(&self, f: &DepthFrame, px: &[WeighedPixel]) -> Vec<(Vec<u32>, Vec<IVec3>)> {
        let tr = self.params.truncation;
        let inv_block = 1.0 / self.block_size_m();
        let steps = ((2.0 * tr) / (self.block_size_m() * 0.5)).ceil().max(1.0) as i32;
        let offsets: Vec<f32> = (0..=steps).map(|s| -tr + 2.0 * tr * (s as f32 / steps as f32)).collect();
        // En unidades de bloque: posición de la cámara y rayo de cada píxel por metro de z.
        let eye = f.cam_to_world.w_axis.truncate() * inv_block;
        let right = f.cam_to_world.x_axis.truncate() * inv_block / f.intrinsics.fx;
        let down = f.cam_to_world.y_axis.truncate() * inv_block / f.intrinsics.fy;
        let front = f.cam_to_world.z_axis.truncate() * inv_block;
        const ROWS: usize = 16;
        let w = f.width;
        px.par_chunks(w * ROWS)
            .enumerate()
            .map(|(band, rows)| {
                let (mut known, mut new) = (Vec::new(), Vec::new());
                // Bloques vistos hace poco, uno por cada resto de sus coordenadas: la fila de arriba suele repetirlos todos.
                let mut recent = vec![IVec3::MAX; 4096];
                let mut last = vec![IVec3::MAX; offsets.len()];
                // Profundidad de la fila (negativa donde no vale) y bloque de cada píxel.
                let mut d = vec![0f32; w];
                let (mut bx, mut by, mut bz) = (vec![0i32; w], vec![0i32; w], vec![0i32; w]);
                for (r, row) in rows.chunks_exact(w).enumerate() {
                    for (d, q) in d.iter_mut().zip(row) {
                        *d = if q.weight > 0.0 { q.depth } else { -1e9 };
                    }
                    let base = front + down * ((band * ROWS + r) as f32 + 0.5 - f.intrinsics.cy) + right * (0.5 - f.intrinsics.cx);
                    for (&offset, last) in offsets.iter().zip(&mut last) {
                        let axis = |out: &mut [i32], eye: f32, base: f32, right: f32| {
                            for (u, (out, d)) in out.iter_mut().zip(&d).enumerate() {
                                *out = floor_i32(eye + (base + right * u as i32 as f32) * (d + offset));
                            }
                        };
                        axis(&mut bx, eye.x, base.x, right.x);
                        axis(&mut by, eye.y, base.y, right.y);
                        axis(&mut bz, eye.z, base.z, right.z);
                        for (((&x, &y), &z), &d) in bx.iter().zip(&by).zip(&bz).zip(&d) {
                            if ((x ^ last.x) | (y ^ last.y) | (z ^ last.z)) != 0 && d + offset > 0.0 {
                                *last = IVec3::new(x, y, z);
                                let slot = &mut recent[((x & 15) | (y & 15) << 4 | (z & 15) << 8) as usize];
                                if *slot != *last {
                                    *slot = *last;
                                    match self.index.get(last) {
                                        Some(&i) => known.push(i),
                                        None => new.push(*last),
                                    }
                                }
                            }
                        }
                    }
                }
                (known, new)
            })
            .collect()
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
        self.changes += 1;
        for (b, voxels) in sampled {
            if voxels.is_empty() {
                continue;
            }
            let i = self.get_or_alloc(b);
            self.stamps[i] = self.changes;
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

/// Vóxeles que se tratan a la vez: una capa z del bloque. Con bucles simples de 64 el compilador usa NEON / SSE; con filas de 8
/// los desenrolla antes y casi todo queda escalar.
pub(crate) const LANES: usize = (BLOCK * BLOCK) as usize;
type Lanes = [f32; LANES];

/// `x as i32` que el compilador puede vectorizar en todas partes.
#[inline(always)]
fn trunc_i32(x: f32) -> i32 {
    // En ARM el recorte de `as` va en la propia instrucción; en x86 obliga a ir de uno en uno.
    #[cfg(target_arch = "aarch64")]
    return x as i32;
    // SAFETY: tras `max` y `min` siempre es finito y cabe en un i32 (`max` descarta los NaN).
    #[cfg(not(target_arch = "aarch64"))]
    return unsafe { x.max(-2e9).min(2e9).to_int_unchecked() };
}

#[inline(always)]
fn floor_i32(x: f32) -> i32 {
    let t = trunc_i32(x);
    t - (t as f32 > x) as i32
}

/// Redondeo al más cercano con las mitades hacia fuera, como `f32::round`, que sin SSE4.1 es una llamada por valor.
#[inline(always)]
fn round_i32(x: f32) -> i32 {
    trunc_i32(x + 0.499_999_97f32.copysign(x))
}

/// Lo que comparten todos los bloques al fundir un fotograma.
struct Update<'a> {
    px: &'a [WeighedPixel],
    width: u32,
    /// Ancho y alto del mapa de profundidad.
    size: (f32, f32),
    intrinsics: Intrinsics,
    world_to_cam: Mat4,
    /// Lo que hay que sumar a la posición (de cámara) del primer vóxel de una capa para llegar a cada uno de los demás.
    offset: [Lanes; 3],
    voxel: f32,
    truncation: f32,
    near: f32,
    far: f32,
    max_weight: f32,
    carve: f32,
    /// (razón, fotogramas que conserva lo lejano, exponente)
    nearer: (f32, f32, f32),
    /// Margen para cambiar un vóxel de cara, en metros, y cara de cada píxel en el mundo. Vacío = no se miran.
    two_sided: f32,
    split_sides: bool,
    faces: Vec<u8>,
    /// Lado, en píxeles, de cada celda de `faces`, y celdas por fila.
    face_cell: (u32, u32),
    color: Option<ColorImage<'a>>,
    /// Píxel de profundidad → píxel de color.
    color_scale: (f32, f32),
}

impl<'a> Update<'a> {
    fn new(f: &DepthFrame<'a>, px: &'a [WeighedPixel], world_to_cam: Mat4, p: TsdfParams, o: &FusionOptions) -> Self {
        let (cw, ch) = f.color.map_or((0, 0), |c| c.size());
        let step = |i: usize| (world_to_cam.x_axis * (i % 8) as f32 + world_to_cam.y_axis * (i / 8) as f32) * p.voxel_size;
        Self {
            px,
            offset: std::array::from_fn(|k| std::array::from_fn(|i| step(i)[k])),
            width: f.width as u32,
            size: (f.width as f32, f.height as f32),
            intrinsics: f.intrinsics,
            world_to_cam,
            voxel: p.voxel_size,
            truncation: p.truncation,
            near: p.min_depth.max(1.1e-6),
            far: p.max_depth + p.truncation,
            max_weight: p.max_weight.min(255.0),
            carve: o.carve as f32,
            nearer: (o.nearer, o.nearer_keep, o.nearer_power),
            // Con los lados aparte, el volumen normal promedia: así no tiene agujeros y `caras.rs` corrige lo que mezcla.
            two_sided: if o.split_sides { 0.0 } else { o.two_sided * p.voxel_size },
            split_sides: o.split_sides,
            faces: if o.two_sided > 0.0 || o.split_sides { faces(f, px, face_cell(f.width)) } else { Vec::new() },
            face_cell: { let c = face_cell(f.width); (c as u32, f.width.div_ceil(c) as u32) },
            color: f.color,
            color_scale: (cw as f32 / f.width as f32, ch as f32 / f.height as f32),
        }
    }

    /// Funde el fotograma en un bloque, por capas. `CARVE`: solo refuerza el vacío donde ya había algo.
    #[inline(never)]
    fn block<const CARVE: bool>(&self, blk: &mut Block, sides: &mut Option<Box<[Block; 2]>>, coord: IVec3) {
        let first = self.world_to_cam.transform_point3(((coord * BLOCK).as_vec3() + 0.5) * self.voxel);
        let down = self.world_to_cam.z_axis.truncate() * self.voxel;
        let [ox, oy, oz] = &self.offset;
        let Intrinsics { fx, fy, cx, cy } = self.intrinsics;
        let (near, far, (fw, fh), width) = (self.near, self.far, self.size, self.width);
        let (truncation, max_weight, carve) = (self.truncation, self.max_weight, self.carve);
        for z in 0..BLOCK as usize {
            let c = first + down * z as f32;
            let (mut zc, mut u, mut v, mut at) = ([0f32; LANES], [0f32; LANES], [0f32; LANES], [0u32; LANES]);
            for i in 0..LANES {
                zc[i] = c.z + oz[i];
                let inv = 1.0 / zc[i];
                u[i] = fx * (c.x + ox[i]) * inv + cx;
                v[i] = fy * (c.y + oy[i]) * inv + cy;
            }
            for i in 0..LANES {
                let inside = (zc[i] >= near) & (zc[i] <= far) & (u[i] >= 0.0) & (v[i] >= 0.0) & (u[i] < fw) & (v[i] < fh);
                let j = (trunc_i32(v[i]) as u32).wrapping_mul(width).wrapping_add(trunc_i32(u[i]) as u32);
                at[i] = if inside { j } else { u32::MAX };
            }
            let (mut depth, mut w) = ([0f32; LANES], [0f32; LANES]);
            for i in 0..LANES {
                // Fuera de la imagen: peso 0, como un píxel sin medida.
                let q = self.px.get(at[i] as usize).copied().unwrap_or_default();
                (depth[i], w[i]) = (q.depth, q.weight);
            }

            let li = z * LANES;
            if self.split_sides && (sides.is_some() || !CARVE) {
                self.sides_layer::<CARVE>(blk, sides, li, &depth, &zc, &w, &at, (&u, &v));
            }
            let tsdf: &mut [i16; LANES] = (&mut blk.tsdf[li..li + LANES]).try_into().unwrap();
            let weight: &mut [u16; LANES] = (&mut blk.weight[li..li + LANES]).try_into().unwrap();
            // Peso con el que entra cada vóxel; 0 = no se toca.
            let mut t = [0f32; LANES];
            let mut any = 0u32;
            for i in 0..LANES {
                let sdf = depth[i] - zc[i];
                t[i] = (sdf / truncation).min(1.0);
                // Por detrás de la superficie no se ha observado nada.
                let mut seen = (w[i] > 0.0) & (sdf >= -truncation);
                if CARVE {
                    seen &= (t[i] >= 1.0) & (weight[i] != 0);
                    w[i] *= carve;
                }
                w[i] = if seen { w[i] } else { 0.0 };
                any |= seen as u32;
            }
            if any == 0 {
                continue;
            }
            let (ratio, keep, power) = self.nearer;
            if !CARVE && ratio > 0.0 {
                let near: &mut [u8; LANES] = (&mut blk.near[li..li + LANES]).try_into().unwrap();
                for i in 0..LANES {
                    if w[i] <= 0.0 || t[i] >= 1.0 {
                        continue;
                    }
                    let (z, best) = (zc[i], near[i] as f32 * 0.02);
                    let w0 = weight[i] as f32 / WEIGHT_SCALE;
                    if best > 0.0 && z < ratio * best {
                        // Mucho más cerca que nunca: lo anterior cuenta como `keep` fotogramas de estos, no más.
                        weight[i] = (w0.min(keep * w[i]) * WEIGHT_SCALE) as u16;
                    } else if best > 0.0 && z * ratio > best && w0 > 4.0 {
                        w[i] *= (best / z).powf(power);
                    }
                    if best == 0.0 || z < best {
                        near[i] = (z * 50.0).ceil().clamp(1.0, 255.0) as u8;
                    }
                }
            }
            if !CARVE && !self.faces.is_empty() {
                let face: &mut [u8; LANES] = (&mut blk.face[li..li + LANES]).try_into().unwrap();
                for i in 0..LANES {
                    if w[i] <= 0.0 || t[i] >= 1.0 {
                        continue;
                    }
                    let (cell, row) = self.face_cell;
                    let code = self.faces[(at[i] / width / cell * row + at[i] % width / cell) as usize];
                    if code == 0 {
                        continue;
                    }
                    if weight[i] > 0 && face[i] != 0 && face_dot(face[i], code) < -0.2 {
                        if self.two_sided <= 0.0 {
                            // Se promedian, como siempre; la cara apuntada es la primera.
                            continue;
                        }
                        // La otra cara de una pared fina: el sólido es la intersección, manda la distancia mayor.
                        if t[i] * truncation > tsdf[i] as f32 / 32767.0 * truncation + self.two_sided {
                            weight[i] = 0;
                            face[i] = code;
                        } else {
                            w[i] = 0.0;
                        }
                    } else {
                        face[i] = code;
                    }
                }
            }
            // Media ponderada de la distancia. Con máscaras y no con `if`: si no, el compilador deja este bucle sin vectorizar.
            for i in 0..LANES {
                let w0 = weight[i] as f32 / WEIGHT_SCALE;
                let wn = w0 + w[i];
                let mean = round_i32((tsdf[i] as f32 * w0 + t[i] * w[i] * 32767.0) / wn);
                let nw = round_i32(wn.min(max_weight) * WEIGHT_SCALE).max(1);
                let seen = -((w[i] > 0.0) as i32);
                tsdf[i] = ((mean & seen) | (tsdf[i] as i32 & !seen)) as i16;
                weight[i] = ((nw & seen) | (weight[i] as i32 & !seen)) as u16;
            }
            if !CARVE && let Some(img) = &self.color {
                self.colors(blk, li, img, &t, &u, &v, &w);
            }
        }
    }

    /// Una capa de las paredes finas: lo que ve cada lado, a su bloque. Antes de fundir la capa normal, que hasta el primer
    /// desacuerdo es de un solo lado.
    #[allow(clippy::too_many_arguments)]
    fn sides_layer<const CARVE: bool>(&self, blk: &Block, sides: &mut Option<Box<[Block; 2]>>, li: usize, depth: &Lanes, zc: &Lanes, w: &Lanes, at: &[u32; LANES], uv: (&Lanes, &Lanes)) {
        for i in 0..LANES {
            let sdf = depth[i] - zc[i];
            if w[i] <= 0.0 || sdf < -self.truncation {
                continue;
            }
            let (k, t) = (li + i, (sdf / self.truncation).min(1.0));
            let double = sides.as_ref().is_some_and(|s| s[0].weight[k] > 0 && s[1].weight[k] > 0);
            if t >= 1.0 {
                // Espacio vacío: lo es para los dos lados.
                if double {
                    let w = if CARVE { w[i] * self.carve } else { w[i] };
                    sides.as_mut().unwrap().iter_mut().for_each(|s| s.fuse(k, t, w, self.max_weight));
                }
                continue;
            }
            if CARVE || !double && (blk.weight[k] == 0 || blk.face[k] == 0) {
                continue;
            }
            let (cell, row) = self.face_cell;
            let code = self.faces[(at[i] / self.width / cell * row + at[i] % self.width / cell) as usize];
            if code == 0 {
                continue;
            }
            let side = if double {
                let s = sides.as_ref().unwrap();
                (face_dot(s[0].face[k], code) < face_dot(s[1].face[k], code)) as usize
            } else if opposite(face_vec(blk.face[k]), face_vec(code)) {
                let s = sides.get_or_insert_with(|| Box::new([*Block::new(), *Block::new()]));
                let a = &mut s[0];
                (a.tsdf[k], a.weight[k], a.color[k], a.color_weight[k], a.near[k], a.face[k]) = (blk.tsdf[k], blk.weight[k], blk.color[k], blk.color_weight[k], blk.near[k], blk.face[k]);
                s[1].weight[k] = 0;
                1
            } else {
                continue;
            };
            let s = &mut sides.as_mut().unwrap()[side];
            // Lo cercano manda, igual que en el volumen normal.
            let (mut w, (ratio, keep, power)) = (w[i], self.nearer);
            if ratio > 0.0 {
                let (z, best, w0) = (zc[i], s.near[k] as f32 * 0.02, s.weight(k));
                if best > 0.0 && z < ratio * best {
                    s.weight[k] = (w0.min(keep * w) * WEIGHT_SCALE) as u16;
                } else if best > 0.0 && z * ratio > best && w0 > 4.0 {
                    w *= (best / z).powf(power);
                }
                if best == 0.0 || z < best {
                    s.near[k] = (z * 50.0).ceil().clamp(1.0, 255.0) as u8;
                }
            }
            s.face[k] = code;
            s.fuse(k, t, w, self.max_weight);
            if let Some(img) = &self.color
                && let Some(rgb) = img.sample_normalized(uv.0[i] / self.size.0, uv.1[i] / self.size.1)
            {
                s.fuse_color(k, rgb, w * (1.0 - t.abs()));
            }
        }
    }

    /// Color de los vóxeles de una capa que caen dentro de la banda.
    #[allow(clippy::too_many_arguments)]
    fn colors(&self, blk: &mut Block, li: usize, img: &ColorImage, t: &Lanes, u: &Lanes, v: &Lanes, w: &Lanes) {
        // Peso del color de cada vóxel; 0 = sin color. Más cerca de la superficie (menos mezcla con el fondo).
        let mut wi = [0f32; LANES];
        let (mut x, mut y) = ([0u32; LANES], [0u32; LANES]);
        let mut any = 0u32;
        let ((sx, sy), (iw, ih)) = (self.color_scale, img.size());
        let (right, bottom) = (iw as i32 - 1, ih as i32 - 1);
        if right < 0 || bottom < 0 {
            return;
        }
        for i in 0..LANES {
            wi[i] = (w[i] * (1.0 - t[i].abs())).max(0.0);
            let near = -((wi[i] > 0.0) as i32);
            x[i] = (trunc_i32(u[i] * sx).min(right) & near) as u32;
            y[i] = (trunc_i32(v[i] * sy).min(bottom) & near) as u32;
            any |= near as u32;
        }
        if any == 0 {
            return;
        }
        let mut rgb = [[0f32; LANES]; 3];
        img.sample_lanes(&x, &y, &mut rgb);
        let color: &mut [u32; LANES] = (&mut blk.color[li..li + LANES]).try_into().unwrap();
        let color_weight: &mut [u8; LANES] = (&mut blk.color_weight[li..li + LANES]).try_into().unwrap();
        let (mut w0, mut inv, mut mixed) = ([0f32; LANES], [0f32; LANES], [0u32; LANES]);
        for i in 0..LANES {
            w0[i] = color_weight[i] as f32 / COLOR_WEIGHT_SCALE;
            inv[i] = 1.0 / (w0[i] + wi[i]);
        }
        for (c, channel) in rgb.iter().enumerate() {
            let shift = 10 * c as u32;
            for i in 0..LANES {
                let old = (color[i] >> shift & 1023) as i32 as f32;
                let new = (old * w0[i] + channel[i] * COLOR_SCALE * wi[i]) * inv[i];
                mixed[i] |= (round_i32(new).clamp(0, 1023) as u32) << shift;
            }
        }
        for i in 0..LANES {
            let near = -((wi[i] > 0.0) as i32);
            let wn = round_i32((w0[i] + wi[i]) * COLOR_WEIGHT_SCALE).clamp(1, 255);
            color[i] = (mixed[i] & near as u32) | (color[i] & !near as u32);
            color_weight[i] = ((wn & near) | (color_weight[i] as i32 & !near)) as u8;
        }
    }
}

/// Dirección en un byte: cada componente en pasos de 1/2 (0 queda para «sin dato»).
#[inline]
fn face_code(n: Vec3) -> u8 {
    let c = (n * 2.0).round().as_ivec3() + 2;
    (1 + c.x + 5 * c.y + 25 * c.z) as u8
}

#[inline]
fn face_dot(a: u8, b: u8) -> f32 {
    let axis = |c: u8| {
        let c = c as i32 - 1;
        IVec3::new(c % 5 - 2, c / 5 % 5 - 2, c / 25 - 2)
    };
    axis(a).dot(axis(b)) as f32 * 0.25
}

impl Block {
    /// Hacia dónde mira la superficie de la que habla el vóxel; cero si no se sabe.
    pub(crate) fn facing(&self, i: usize) -> Vec3 {
        face_vec(self.face[i])
    }
}

fn face_vec(code: u8) -> Vec3 {
    if code == 0 {
        return Vec3::ZERO;
    }
    let c = code as i32 - 1;
    IVec3::new(c % 5 - 2, c / 5 % 5 - 2, c / 25 - 2).as_vec3().normalize_or_zero()
}

/// Dos caras de una misma pared: a más de 140°. Las dos laderas de una cima, o un suelo y un zócalo, no llegan.
pub(crate) fn opposite(a: Vec3, b: Vec3) -> bool {
    a.dot(b) < -0.77
}

/// Un valor por píxel a la resolución del LiDAR; con la profundidad ampliada de la red, uno por cada 3×3 o así.
fn face_cell(width: usize) -> usize {
    (width / 256).max(1)
}

/// Hacia dónde mira la superficie en cada celda (`face_code`, en el mundo); 0 junto a un salto de profundidad.
fn faces(f: &DepthFrame, px: &[WeighedPixel], cell: usize) -> Vec<u8> {
    let (w, h) = (f.width, f.height);
    // La misma vecindad con la profundidad ampliada de la red: unos dos píxeles del LiDAR.
    let s = (w / 128).max(1);
    let cells = w.div_ceil(cell);
    let mut out = vec![0u8; cells * h.div_ceil(cell)];
    out.par_chunks_mut(cells).enumerate().for_each(|(v, row)| {
        let v = (v * cell + cell / 2).min(h - 1);
        let (v0, v1) = (v.saturating_sub(s), (v + s).min(h - 1));
        for (u, out) in row.iter_mut().enumerate() {
            let u = (u * cell + cell / 2).min(w - 1);
            let d = px[v * w + u].depth;
            if d <= 0.0 {
                continue;
            }
            let (u0, u1) = (u.saturating_sub(s), (u + s).min(w - 1));
            let near = [(u0, v), (u1, v), (u, v0), (u, v1)].map(|(u, v)| (u, v, px[v * w + u].depth));
            if near.iter().any(|(_, _, n)| *n <= 0.0 || (n - d).abs() > 0.1 * d) {
                continue;
            }
            let [l, r, t, b] = near.map(|(u, v, d)| f.intrinsics.unproject(u as f32 + 0.5, v as f32 + 0.5, d));
            // Con y hacia abajo y z hacia delante, este orden mira a la cámara.
            let n = (b - t).cross(r - l).normalize_or_zero();
            *out = face_code(f.cam_to_world.transform_vector3(n));
        }
    });
    out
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
    let mut out = vec![WeighedPixel::default(); w * h];
    // Sin ramas: el compilador trata varios píxeles a la vez.
    let pixel = |d: f32, weight: f32| {
        let d = d + offset;
        let ok = (d > offset) & (d >= near) & (d <= far) & (d < f32::INFINITY) & (weight > 0.0);
        // El ruido del LiDAR crece con el cuadrado de la distancia.
        let weight = weight / (1.0 + d * d);
        WeighedPixel { depth: if ok { d } else { 0.0 }, weight: if ok { weight } else { 0.0 } }
    };
    let [low, medium, high] = o.confidence_weight;
    let min = f.min_confidence;
    out.par_chunks_mut(w).enumerate().with_min_len(8).for_each(|(v, row)| {
        let depth = &f.depth[v * f.stride..][..w];
        if let Some((c, cs)) = f.confidence {
            for ((px, d), c) in row.iter_mut().zip(depth).zip(&c[v * cs..][..w]) {
                let weight = if *c == 0 { low } else if *c == 1 { medium } else { high };
                *px = pixel(*d, if *c >= min { weight } else { 0.0 });
            }
        } else if min <= 2 {
            row.iter_mut().zip(depth).for_each(|(px, d)| *px = pixel(*d, high));
        }
        if o.drop_flying && w <= 320 {
            for (u, px) in row.iter_mut().enumerate() {
                if px.weight > 0.0 && flying(f, u, v) {
                    *px = WeighedPixel::default();
                }
            }
        }
    });
    out
}

/// ¿Está a medio camino entre dos superficies de su entorno de 3×3? Lo de delante no se toca, así que las piezas finas siguen.
/// Medido en pruebas/escaneo_virtual: mejora cuatro de cinco objetos y empata en el quinto.
pub(crate) fn flying(f: &DepthFrame, u: usize, v: usize) -> bool {
    let (mut lo, mut hi) = (f32::MAX, 0.0f32);
    for y in v.saturating_sub(1)..(v + 2).min(f.height) {
        for d in &f.depth[y * f.stride + u.saturating_sub(1)..y * f.stride + (u + 2).min(f.width)] {
            if *d > 0.0 && d.is_finite() {
                (lo, hi) = (lo.min(*d), hi.max(*d));
            }
        }
    }
    let at = (f.depth[v * f.stride + u] - lo) / (hi - lo).max(1e-6);
    hi - lo > 0.05 * lo.max(0.1) && at > 0.25 && at < 0.75
}

/// Lectura de vóxeles que recuerda los últimos bloques: casi todos los accesos seguidos son al mismo, y cerca de una cara
/// van saltando entre dos, cuatro u ocho. También recuerda los que no existen.
pub(crate) struct NearBlock<'a> {
    vol: &'a TsdfVolume,
    coord: IVec3,
    block: Option<&'a Block>,
    /// Un hueco por cada resto de las coordenadas entre `RECENT`.
    recent: Box<[(IVec3, Option<&'a Block>); (RECENT * RECENT * RECENT) as usize]>,
}

const RECENT: i32 = 4;

impl<'a> NearBlock<'a> {
    pub(crate) fn new(vol: &'a TsdfVolume) -> Self {
        Self { vol, coord: IVec3::MAX, block: None, recent: Box::new([(IVec3::MAX, None); (RECENT * RECENT * RECENT) as usize]) }
    }
    /// ¿Está reservado el bloque `b`?
    #[inline]
    pub(crate) fn has(&mut self, b: IVec3) -> bool {
        if b != self.coord {
            let m = RECENT - 1;
            let slot = &mut self.recent[((b.x & m) + (b.y & m) * RECENT + (b.z & m) * RECENT * RECENT) as usize];
            if slot.0 != b {
                *slot = (b, self.vol.index.get(&b).map(|&i| &*self.vol.blocks[i as usize]));
            }
            self.coord = b;
            self.block = slot.1;
        }
        self.block.is_some()
    }
    /// Distancia de los 8 vóxeles con esquina mínima `g` (x va más rápido), si todos pesan al menos `min_weight`.
    #[inline]
    pub(crate) fn cube(&mut self, g: IVec3, min_weight: f32) -> Option<[f32; 8]> {
        let mut out = [0f32; 8];
        let l = g & (BLOCK - 1);
        if l.max_element() < BLOCK - 1 {
            // Dentro de un solo bloque: sin buscar cada vóxel.
            self.has(g >> 3);
            let b = self.block?;
            let base = local_index(l.x, l.y, l.z);
            for (k, out) in out.iter_mut().enumerate() {
                let i = base + (k & 1) + (k >> 1 & 1) * BLOCK as usize + (k >> 2) * (BLOCK * BLOCK) as usize;
                if b.weight[i] == 0 || b.weight(i) < min_weight {
                    return None;
                }
                *out = b.tsdf(i);
            }
            return Some(out);
        }
        for (k, out) in out.iter_mut().enumerate() {
            let k = k as i32;
            let (d, w) = self.get(g + IVec3::new(k & 1, k >> 1 & 1, k >> 2))?;
            if w < min_weight {
                return None;
            }
            *out = d;
        }
        Some(out)
    }
    fn locate(&mut self, g: IVec3) -> (Option<&Block>, usize) {
        self.has(g >> 3);
        let l = g & (BLOCK - 1);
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
/// Sección opcional detrás de los bloques. Una versión que no la conozca lee los bloques y no llega hasta ella.
pub(crate) const FACES_MAGIC: &[u8; 8] = b"ESCCARAS";
/// Bloques que se comprimen juntos en esa sección.
const FACES_CHUNK: usize = 256;

impl TsdfVolume {
    /// Guarda el volumen (bloques con peso > 0) en formato binario little-endian.
    /// Cabecera: magic, 5×f32 de parámetros, u64 frames, u32 bloques; luego por bloque
    /// 3×i32 coordenada + distancia i16, peso u16, color u32 y peso de color u8 (512 de cada uno).
    /// En modo objeto sigue `FACES_MAGIC`, u32 trozos, u32 octetos de cada trozo y los trozos (deflate): `face` y `near` de los
    /// bloques, en el mismo orden. Sin ellos, al seguir escaneando se mezclarían las dos caras de una pared fina.
    ///
    /// Escribe aparte y renombra: si la app se cierra a medias queda intacto el guardado anterior.
    pub fn save(&self, path: &std::path::Path) -> std::io::Result<()> {
        self.save_escalado(path, 1.0)
    }

    /// Como si el mundo midiera `escala` veces más. Las distancias van en partes del truncamiento, así que basta cambiar el vóxel y el truncamiento.
    pub fn save_escalado(&self, path: &std::path::Path, escala: f32) -> std::io::Result<()> {
        let tmp = path.with_extension("tmp");
        self.write_to(&tmp, escala)?;
        std::fs::rename(tmp, path)
    }

    fn write_to(&self, path: &std::path::Path, escala: f32) -> std::io::Result<()> {
        use std::io::Write;
        let mut w = std::io::BufWriter::new(std::fs::File::create(path)?);
        let p = &self.params;
        w.write_all(MAGIC)?;
        for v in [p.voxel_size * escala, p.truncation * escala, p.min_depth, p.max_depth, p.max_weight] {
            w.write_all(&v.to_le_bytes())?;
        }
        w.write_all(&self.frames_integrated.to_le_bytes())?;
        let used: Vec<usize> = (0..self.blocks.len()).filter(|&i| self.blocks[i].weight.iter().any(|&x| x > 0)).collect();
        w.write_all(&(used.len() as u32).to_le_bytes())?;
        let mut buf = Vec::with_capacity(std::mem::size_of::<Block>() + 12);
        for &i in &used {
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
        if used.iter().any(|&i| self.blocks[i].face.iter().chain(&self.blocks[i].near).any(|&x| x > 0)) {
            let chunks: Vec<Vec<u8>> = used
                .par_chunks(FACES_CHUNK)
                .map(|c| {
                    let plain: Vec<u8> = c.iter().flat_map(|&i| self.blocks[i].face).chain(c.iter().flat_map(|&i| self.blocks[i].near)).collect();
                    miniz_oxide::deflate::compress_to_vec(&plain, 1)
                })
                .collect();
            w.write_all(FACES_MAGIC)?;
            w.write_all(&(chunks.len() as u32).to_le_bytes())?;
            for c in &chunks {
                w.write_all(&(c.len() as u32).to_le_bytes())?;
            }
            for c in &chunks {
                w.write_all(c)?;
            }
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
        let mut rest = Vec::new();
        r.read_to_end(&mut rest)?;
        // Si falta o está dañada, el escaneo vale igual: solo no se sabe de qué cara es cada vóxel.
        let _ = vol.read_faces(&rest, n);
        Ok(vol)
    }

    /// `None` si la sección no está o no cuadra con los `n` bloques leídos; entonces no cambia nada.
    fn read_faces(&mut self, bytes: &[u8], n: usize) -> Option<()> {
        let u32_at = |b: &[u8], i: usize| Some(u32::from_le_bytes(b.get(4 * i..4 * i + 4)?.try_into().ok()?) as usize);
        let bytes = bytes.strip_prefix(FACES_MAGIC)?;
        let count = n.div_ceil(FACES_CHUNK);
        if u32_at(bytes, 0)? != count || self.blocks.len() != n {
            return None;
        }
        let mut data = bytes.get(4 + 4 * count..)?;
        let mut chunks = Vec::with_capacity(count);
        for c in 0..count {
            let (chunk, rest) = data.split_at_checked(u32_at(bytes, 1 + c)?)?;
            chunks.push(chunk);
            data = rest;
        }
        let plain: Vec<Vec<u8>> = chunks
            .par_iter()
            .enumerate()
            .map(|(c, z)| {
                let size = 2 * BLOCK_VOXELS * FACES_CHUNK.min(n - c * FACES_CHUNK);
                miniz_oxide::inflate::decompress_to_vec_with_limit(z, size).ok().filter(|p| p.len() == size)
            })
            .collect::<Option<_>>()?;
        for (blocks, p) in self.blocks.chunks_mut(FACES_CHUNK).zip(&plain) {
            let (face, near) = p.split_at(p.len() / 2);
            for (b, (f, z)) in blocks.iter_mut().zip(face.chunks_exact(BLOCK_VOXELS).zip(near.chunks_exact(BLOCK_VOXELS))) {
                b.face.copy_from_slice(f);
                b.near.copy_from_slice(z);
            }
        }
        Some(())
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
    fn flying_pixels_are_dropped_but_thin_parts_stay() {
        // Listón de 2 píxeles a 1 m, fondo a 2 m, y a su derecha un píxel interpolado a 1,5 m.
        let depth: Vec<f32> = (0..256 * 192).map(|i| match i % 256 { 100 | 101 => 1.0, 102 => 1.5, _ => 2.0 }).collect();
        let w = |o| weigh(&frame(&depth, None), 0.0, (0.1, 5.0), &o)[90 * 256 + 99..90 * 256 + 104].iter().map(|p| p.weight > 0.0).collect::<Vec<_>>();
        assert_eq!(w(FusionOptions::default()), [true, true, true, false, true]);
        assert_eq!(w(FusionOptions::PLAIN), [true; 5]);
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

    /// `integrate` escrito vóxel a vóxel, sin trucos: la referencia de la versión rápida. `carve` = 1.
    fn integrate_plainly(vol: &mut TsdfVolume, f: &DepthFrame) {
        let p = vol.params;
        let px = weigh(f, 0.0, (p.min_depth, p.max_depth), &vol.options);
        let (size, w2c) = (vol.block_size_m(), f.cam_to_world.inverse());
        let steps = ((2.0 * p.truncation) / (size * 0.5)).ceil() as i32;
        let mut touched = FxHashSet::default();
        for (i, q) in px.iter().enumerate().filter(|(_, q)| q.weight > 0.0) {
            let pc = f.intrinsics.unproject((i % f.width) as f32 + 0.5, (i / f.width) as f32 + 0.5, q.depth);
            for s in 0..=steps {
                let z = q.depth - p.truncation + 2.0 * p.truncation * (s as f32 / steps as f32);
                let b = (f.cam_to_world.transform_point3(pc * (z / q.depth)) / size).floor().as_ivec3();
                vol.get_or_alloc(b);
                touched.insert(b);
            }
        }
        let pixel = |c: Vec3| {
            let (u, v) = f.intrinsics.project(c)?;
            (u >= 0.0 && v >= 0.0 && u < f.width as f32 && v < f.height as f32).then(|| (u, v, px[v as usize * f.width + u as usize]))
        };
        for (blk, coord) in vol.blocks.iter_mut().zip(&vol.coords) {
            let carving = !touched.contains(coord);
            let c = w2c.transform_point3((coord.as_vec3() + 0.5) * size);
            let empty = c.z >= p.min_depth && c.z <= p.max_depth && pixel(c).is_some_and(|q| q.2.weight > 0.0 && q.2.depth - c.z > p.truncation + size * 0.87);
            if carving && !empty {
                continue;
            }
            for i in 0..BLOCK_VOXELS {
                let l = IVec3::new(i as i32 & 7, i as i32 >> 3 & 7, i as i32 >> 6);
                let c = w2c.transform_point3(((*coord * BLOCK + l).as_vec3() + 0.5) * p.voxel_size);
                if c.z < p.min_depth || c.z > p.max_depth + p.truncation {
                    continue;
                }
                let Some((u, v, q)) = pixel(c) else { continue };
                let t = ((q.depth - c.z) / p.truncation).min(1.0);
                if q.weight <= 0.0 || t < -1.0 || (carving && (t < 1.0 || blk.weight[i] == 0)) {
                    continue;
                }
                blk.fuse(i, t, q.weight, p.max_weight);
                if let Some(rgb) = f.color.filter(|_| t.abs() < 1.0).and_then(|c| c.sample_normalized(u / f.width as f32, v / f.height as f32)) {
                    blk.fuse_color(i, rgb, q.weight * (1.0 - t.abs()));
                }
            }
        }
        vol.frames_integrated += 1;
    }

    #[test]
    fn fast_integration_matches_the_plain_one() {
        const W: usize = 256;
        let luma: Vec<u8> = (0..512 * 384).map(|i| (40 + (i % 512) / 4 + (i / 512) / 5) as u8).collect();
        let cbcr: Vec<u8> = (0..512 * 192).map(|i| if i % 2 == 0 { 110 } else { 150 }).collect();
        let bgra: Vec<u8> = (0..512 * 384).flat_map(|i| [(i % 512 / 3) as u8, 90, (i / 512 / 2) as u8, 255]).collect();
        let new = || {
            let mut v = TsdfVolume::new(TsdfParams::default());
            v.options.carve = 1;
            v
        };
        let (mut fast, mut plain) = (new(), new());
        for n in 0..6 {
            // Una pared ondulada con un bulto que en los últimos fotogramas ya no está, huecos y confianza variable.
            let depth: Vec<f32> = (0..W * 192)
                .map(|i| {
                    let (x, y) = ((i % W) as f32, (i / W) as f32);
                    let wall = 1.6 + 0.08 * (x * 0.05).sin() + 0.002 * y;
                    if i % 131 == 0 { 0.0 } else if n < 3 && (x - 120.0).hypot(y - 90.0) < 30.0 { wall - 0.5 } else { wall }
                })
                .collect();
            let conf: Vec<u8> = (0..W * 192).map(|i| (2 - (i / 37 % 9 == 0) as usize - (i / 53 % 11 == 0) as usize) as u8).collect();
            let mut f = frame(&depth, Some(&conf));
            f.cam_to_world = Mat4::from_rotation_y(0.05 * n as f32) * Mat4::from_translation(Vec3::new(0.03 * n as f32, 0.01, 0.0));
            f.color = Some(if n % 2 == 0 {
                ColorImage::YCbCr420 { y: &luma, y_stride: 512, cbcr: &cbcr, cbcr_stride: 512, width: 512, height: 384 }
            } else {
                ColorImage::Bgra8 { data: &bgra, stride: 2048, width: 512, height: 384 }
            });
            fast.integrate(&f);
            integrate_plainly(&mut plain, &f);
        }
        assert!(fast.blocks.len() > 500);
        assert!(fast.coords.iter().all(|c| plain.index.contains_key(c)) && fast.coords.len() == plain.coords.len());
        let (mut observed, mut border) = (0, 0);
        for (a, c) in fast.blocks.iter().zip(&fast.coords) {
            let b = &plain.blocks[plain.index[c] as usize];
            for i in 0..BLOCK_VOXELS {
                observed += (b.weight[i] > 0) as usize;
                let far = |x: i32, y: i32, most: i32| (x - y).abs() > most;
                let color = (0..3).any(|k| (a.color(i)[k] - b.color(i)[k]).abs() > 1.0);
                // Quien cae justo entre dos píxeles puede leer el de al lado: solo unos pocos.
                border += (far(a.tsdf[i] as i32, b.tsdf[i] as i32, 4) || far(a.weight[i] as i32, b.weight[i] as i32, 4) || far(a.color_weight[i] as i32, b.color_weight[i] as i32, 4) || color) as usize;
            }
        }
        assert!(observed > 100_000 && border * 2000 < observed, "{border} de {observed}");
    }

    /// Tablero de 2 mm visto `n` veces por delante o por detrás.
    fn look_at_board(vol: &mut TsdfVolume, back: bool, n: usize) {
        let depth = vec![0.6f32; 256 * 192];
        let pose = if back { Mat4::from_rotation_translation(glam::Quat::from_rotation_y(std::f32::consts::PI), Vec3::Z * 1.202) } else { Mat4::IDENTITY };
        (0..n).for_each(|_| _ = vol.integrate(&DepthFrame { cam_to_world: pose, ..frame(&depth, None) }));
    }

    #[test]
    fn a_reopened_scan_keeps_both_faces_apart() {
        let path = std::env::temp_dir().join(format!("escaner_caras_{}.bin", std::process::id()));
        let mut vol = TsdfVolume::new(TsdfParams { voxel_size: 0.005, truncation: 0.02, max_weight: 128.0, ..Default::default() });
        vol.options = FusionOptions::object();
        look_at_board(&mut vol, false, 20);
        vol.save(&path).unwrap();
        let bytes = std::fs::read(&path).unwrap();
        let mut back = TsdfVolume::load(&path).unwrap();
        for (a, c) in vol.blocks.iter().zip(&vol.coords) {
            if a.weight.iter().any(|w| *w > 0) {
                let b = &back.blocks[back.index[c] as usize];
                assert!(a.tsdf == b.tsdf && a.weight == b.weight && a.face == b.face && a.near == b.near);
            }
        }
        // Seguir después de reabrir da lo mismo que no haber cerrado.
        back.options = FusionOptions::object();
        look_at_board(&mut vol, true, 60);
        look_at_board(&mut back, true, 60);
        let faces = |v: &TsdfVolume| [-1.0, 1.0].map(|s| {
            let m = extract_mesh(v, 0.5);
            m.positions.iter().zip(&m.normals).filter(|(p, n)| p[0].abs() < 0.2 && p[1].abs() < 0.15 && n[2] * s > 0.7).count()
        });
        assert_eq!(faces(&vol), faces(&back));
        assert!(faces(&back).iter().all(|n| *n > 4000), "{:?}", faces(&back));

        // El mismo fichero comprimido y descomprimido; sin la sección (versiones anteriores); y con ella rota.
        let z = crate::tsdf_compacto::comprimir(&bytes, false).unwrap();
        assert!(crate::tsdf_compacto::descomprimir(&z).unwrap() == bytes);
        let at = bytes.windows(8).position(|w| w == FACES_MAGIC).unwrap();
        for old in [bytes[..at].to_vec(), bytes[..bytes.len() - 9].to_vec()] {
            std::fs::write(&path, &old).unwrap();
            let v = TsdfVolume::load(&path).unwrap();
            assert!(v.blocks.len() == back.blocks.len().min(v.blocks.len()) && v.blocks.iter().all(|b| b.face.iter().all(|f| *f == 0)));
            assert!(!v.blocks.is_empty());
        }
        // En modo espacio el fichero no cambia.
        let mut space = TsdfVolume::new(TsdfParams::default());
        look_at_board(&mut space, false, 5);
        space.save(&path).unwrap();
        assert!(!std::fs::read(&path).unwrap().windows(8).any(|w| w == FACES_MAGIC));
        std::fs::remove_file(&path).unwrap();
    }

    /// Guardar escalado es lo mismo que escalar la malla.
    #[test]
    fn guardar_escalado_escala_la_malla() {
        let mut v = TsdfVolume::new(TsdfParams::default());
        look_at_board(&mut v, false, 5);
        let f = std::env::temp_dir().join(format!("esc-escala-{}.bin", std::process::id()));
        v.save_escalado(&f, 0.97).unwrap();
        let b = TsdfVolume::load(&f).unwrap();
        std::fs::remove_file(&f).ok();
        let (a, b) = (extract_mesh(&v, 0.5), extract_mesh(&b, 0.5));
        assert!(!a.positions.is_empty() && a.positions.len() == b.positions.len());
        for (p, q) in a.positions.iter().zip(&b.positions) { for c in 0..3 { assert!((p[c] * 0.97 - q[c]).abs() < 1e-4); } }
    }
}
