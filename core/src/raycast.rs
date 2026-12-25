//! Proyección del TSDF desde una cámara (trazado de rayos): profundidad y normales limpias, con el
//! ruido del LiDAR ya promediado. Es la guía geométrica del entrenamiento de splats.

use crate::camera::Intrinsics;
use crate::tsdf::{NearBlock, TsdfVolume};
use glam::{IVec3, Mat4, Vec3};
use rayon::prelude::*;

pub struct SurfaceView {
    pub width: usize,
    pub height: usize,
    /// z de cámara (OpenCV) en metros; 0 = sin superficie fiable.
    pub depth: Vec<f32>,
    /// Normal unitaria en el marco de la cámara (xyz por píxel), mirando hacia ella.
    pub normal: Vec<f32>,
}

/// Distancia trilineal (normalizada) si los 8 vóxeles vecinos tienen peso suficiente.
fn sample(near: &mut NearBlock, voxel: f32, p: Vec3, min_weight: f32) -> Option<f32> {
    let q = p / voxel - 0.5;
    let base = q.floor();
    let f = q - base;
    let t = near.cube(base.as_ivec3(), min_weight)?;
    let g = 1.0 - f;
    // Mismo orden de esquinas que `cube`: x más rápido.
    let c = [g.x * g.y * g.z, f.x * g.y * g.z, g.x * f.y * g.z, f.x * f.y * g.z, g.x * g.y * f.z, f.x * g.y * f.z, g.x * f.y * f.z, f.x * f.y * f.z];
    let d = t.iter().zip(c).fold(0.0, |d, (t, c)| d + c * t);
    Some(d)
}

/// Un bit por bloque reservado, en celdas de 4³. Un rayo cruza decenas o cientos de bloques vacíos antes de llegar a la
/// superficie, y buscar cada uno en la tabla hash era casi todo el tiempo.
struct Occupied<'a> {
    vol: &'a TsdfVolume,
    /// Primera celda y número de celdas por eje.
    lo: IVec3,
    size: IVec3,
    /// Vacío si el volumen es demasiado extenso: entonces se pregunta a la tabla hash.
    cells: Vec<u64>,
}

impl<'a> Occupied<'a> {
    fn new(vol: &'a TsdfVolume) -> Self {
        const MAX_CELLS: i64 = 4 << 20; // 32 MB
        let (lo, hi) = vol.coords.iter().fold((IVec3::MAX, IVec3::MIN), |(lo, hi), c| (lo.min(*c), hi.max(*c)));
        if vol.coords.is_empty() {
            return Self { vol, lo: IVec3::ZERO, size: IVec3::ZERO, cells: Vec::new() };
        }
        let (lo, last): (IVec3, IVec3) = (lo >> 2, hi >> 2);
        let size = last.saturating_sub(lo).saturating_add(IVec3::ONE);
        let n = size.to_array().iter().try_fold(1i64, |n, s| n.checked_mul(*s as i64)).unwrap_or(i64::MAX);
        let mut out = Self { vol, lo, size, cells: vec![0; if n <= MAX_CELLS { n as usize } else { 0 }] };
        if !out.cells.is_empty() {
            for c in &vol.coords {
                let (cell, bit) = out.locate(*c).expect("dentro de la caja");
                out.cells[cell] |= bit;
            }
        }
        out
    }
    #[inline]
    fn locate(&self, b: IVec3) -> Option<(usize, u64)> {
        let cell: IVec3 = b >> 2;
        let c = cell.wrapping_sub(self.lo);
        // Negativo como sin signo = enorme: una comparación por eje.
        if c.x as u32 >= self.size.x as u32 || c.y as u32 >= self.size.y as u32 || c.z as u32 >= self.size.z as u32 {
            return None;
        }
        let cell = c.x as usize + self.size.x as usize * (c.y as usize + self.size.y as usize * c.z as usize);
        Some((cell, 1 << ((b.x & 3) | (b.y & 3) << 2 | (b.z & 3) << 4)))
    }
    #[inline]
    fn has(&self, b: IVec3) -> bool {
        if self.cells.is_empty() {
            return self.vol.index.contains_key(&b);
        }
        self.locate(b).is_some_and(|(cell, bit)| self.cells[cell] & bit != 0)
    }
    /// Desde `t`, en un bloque vacío `b`, avanza de cara en cara (con `extra` de más para entrar en el siguiente) hasta un
    /// bloque reservado o hasta `max_t`.
    fn skip(&self, o: Vec3, dir: Vec3, mut b: IVec3, mut t: f32, max_t: f32, extra: f32) -> f32 {
        let size = self.vol.block_size_m();
        let forward = dir.cmpgt(Vec3::ZERO);
        let step = IVec3::select(forward, IVec3::ONE, IVec3::NEG_ONE);
        // El rayo cruza la próxima cara de cada eje a la distancia `origin + per_block · face`. Un eje que no avanza, nunca.
        let still = dir.abs().cmplt(Vec3::splat(1e-9));
        let per_block = Vec3::select(still, Vec3::ZERO, size / dir);
        let origin = Vec3::select(still, Vec3::INFINITY, -o / dir);
        let mut face = b.as_vec3() + Vec3::select(forward, Vec3::ONE, Vec3::ZERO);
        while t < max_t {
            t = t.max((origin + per_block * face).min_element()) + extra;
            // Cerca de una arista puede haber cruzado más de una cara.
            let crossed = (origin + per_block * face).cmple(Vec3::splat(t));
            let advance = IVec3::select(crossed, step, IVec3::ZERO);
            b += advance;
            face += advance.as_vec3();
            if self.has(b) {
                break;
            }
        }
        t
    }
}

fn cast(vol: &TsdfVolume, occupied: &Occupied, near: &mut NearBlock, o: Vec3, dir: Vec3, max_t: f32, min_weight: f32) -> Option<(f32, Vec3)> {
    let vs = vol.params.voxel_size;
    let block_m = vol.block_size_m();
    let mut t = vol.params.min_depth.max(0.05);
    let mut prev: Option<(f32, f32)> = None;
    while t < max_t {
        let mut p = o + dir * t;
        let b = (p / block_m).floor().as_ivec3();
        if !occupied.has(b) {
            t = occupied.skip(o, dir, b, t, max_t, vs * 0.1);
            if t >= max_t {
                return None;
            }
            p = o + dir * t;
            prev = None;
        }
        match sample(near, vs, p, min_weight) {
            Some(d) => {
                if let Some((pt, pd)) = prev {
                    if pd > 0.0 && d <= 0.0 {
                        let hit = pt + (t - pt) * pd / (pd - d);
                        let h = o + dir * hit;
                        let mut g = |a: Vec3| Some(sample(near, vs, h + a * vs, min_weight)? - sample(near, vs, h - a * vs, min_weight)?);
                        let n = Vec3::new(g(Vec3::X)?, g(Vec3::Y)?, g(Vec3::Z)?).try_normalize()?;
                        return (n.dot(dir) < 0.0).then_some((hit, n));
                    }
                    if pd < 0.0 && d > 0.0 {
                        return None; // sale por detrás de una superficie: vista desde el reverso
                    }
                }
                prev = Some((t, d));
                t += (d.abs() * vol.params.truncation * 0.8).max(vs * 0.5);
            }
            None => {
                prev = None;
                t += vs * 0.5;
            }
        }
    }
    None
}

pub fn raycast(vol: &TsdfVolume, k: Intrinsics, cam_to_world: Mat4, width: usize, height: usize, min_weight: f32) -> SurfaceView {
    let w2c = cam_to_world.inverse();
    let o = cam_to_world.w_axis.truncate();
    let max_t = vol.params.max_depth * 1.5 + 1.0;
    let occupied = Occupied::new(vol);
    // Rayo de cada píxel con z = 1.
    let ray = |i: usize| Vec3::new(((i % width) as f32 + 0.5 - k.cx) / k.fx, ((i / width) as f32 + 0.5 - k.cy) / k.fy, 1.0);
    let px: Vec<(f32, Vec3)> = (0..width * height)
        .into_par_iter()
        .map_init(|| NearBlock::new(vol), |near, i| {
            let dc = ray(i);
            let len = dc.length();
            let dw = cam_to_world.transform_vector3(dc / len);
            match cast(vol, &occupied, near, o, dw, max_t, min_weight) {
                Some((t, n)) => (t / len, w2c.transform_vector3(n)),
                None => (0.0, Vec3::ZERO),
            }
        })
        .collect();
    // El TSDF redondea los bordes y no ve bien lo rasante: ahí no debe corregir a las fotos.
    let ok = |i: usize| {
        let (d, n) = px[i];
        if d <= 0.0 || -n.dot(ray(i).normalize()) < 0.2 {
            return false;
        }
        let (x, y) = (i % width, i / width);
        let jump = |j: usize| px[j].0 <= 0.0 || (px[j].0 - d).abs() > (0.05 * d).max(0.02);
        !((x > 0 && jump(i - 1)) || (x + 1 < width && jump(i + 1)) || (y > 0 && jump(i - width)) || (y + 1 < height && jump(i + width)))
    };
    let (mut depth, mut normal) = (vec![0.0; px.len()], vec![0.0; px.len() * 3]);
    depth.par_iter_mut().zip(normal.par_chunks_exact_mut(3)).enumerate().with_min_len(1024).for_each(|(i, (d, n))| {
        if ok(i) {
            *d = px[i].0;
            n.copy_from_slice(&px[i].1.to_array());
        }
    });
    SurfaceView { width, height, depth, normal }
}
