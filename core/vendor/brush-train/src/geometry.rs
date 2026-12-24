//! Añadido de ESCANER-3D: supervisión geométrica del entrenamiento.
//!
//! Se renderizan los mismos splats una segunda vez, a baja resolución, con el color sustituido por
//! (profundidad, normal x, normal y) en el marco de la cámara. El rasterizador de Brush ya es
//! diferenciable, así que el gradiente llega a posición, forma y opacidad sin kernels nuevos.
//!
//! La referencia la da un proveedor externo (la app proyecta el TSDF del LiDAR desde cada cámara).
//! Pérdidas: profundidad log-L1 (DN-Splatter), normales L1 y aplanado (PGSR, en versión relativa).

use crate::quat_vec::quaternion_vec_multiply;
use brush_render::bwd::render_splats;
use brush_render::camera::Camera;
use brush_render::gaussian_splats::{Splats, TextureMode};
use burn::module::{Param, ParamId};
use burn::tensor::{Tensor, TensorData, s};
use glam::{Mat3, UVec2, Vec3};
use std::sync::{Arc, RwLock};

const SH_C0: f32 = 0.282_094_8;

/// Geometría de referencia vista desde una cámara, fila a fila.
pub struct GeometryPrior {
    /// Profundidad z de cámara en metros; 0 = sin dato.
    pub depth: Vec<f32>,
    /// Normal unitaria en el marco de la cámara (xyz por píxel).
    pub normal: Vec<f32>,
}

pub type Provider = Arc<dyn Fn(&Camera, UVec2) -> Option<GeometryPrior> + Send + Sync>;

#[derive(Clone)]
pub struct GeometryConfig {
    pub provider: Provider,
    /// Aplicar cada N pasos (el segundo render cuesta tiempo).
    pub every: u32,
    /// Lado mayor del render geométrico, en píxeles.
    pub max_size: u32,
    pub depth_weight: f32,
    pub normal_weight: f32,
    pub flatten_weight: f32,
}

static CONFIG: RwLock<Option<GeometryConfig>> = RwLock::new(None);

/// Activa (o desactiva con `None`) la guía para los entrenamientos siguientes.
pub fn set_config(config: Option<GeometryConfig>) {
    *CONFIG.write().unwrap() = config;
}

fn fit(size: UVec2, max: u32) -> UVec2 {
    let f = (max as f32 / size.x.max(size.y) as f32).min(1.0);
    UVec2::new(((size.x as f32 * f).round() as u32).max(16), ((size.y as f32 * f).round() as u32).max(16))
}

/// Splats con color = (z / z_max, normal x, normal y) y el z_max usado.
fn geometry_splats(splats: &Splats, camera: &Camera, z_max: f32) -> Splats {
    let device = splats.device();
    let view = camera.world_to_local();
    let r = Mat3::from(view.matrix3);
    let t: Vec3 = view.translation.into();
    // Filas de la rotación mundo → cámara como columnas: v · M = R · v.
    let rot = Tensor::<1>::from_floats(
        [
            r.x_axis.x, r.x_axis.y, r.x_axis.z, r.y_axis.x, r.y_axis.y, r.y_axis.z, r.z_axis.x, r.z_axis.y,
            r.z_axis.z,
        ],
        &device,
    )
    .reshape([3, 3]);
    let trans = Tensor::<1>::from_floats([t.x, t.y, t.z], &device).reshape([1, 3]);
    let pos = splats.means().matmul(rot.clone()) + trans;
    let z = pos.clone().slice(s![.., 2..3]).clamp(0.0, z_max).div_scalar(z_max);

    // Normal = eje más corto de la gaussiana, orientado hacia la cámara.
    let log_scales = splats.log_scales().detach();
    let axis = log_scales.clone().equal(log_scales.min_dim(1).repeat_dim(1, 3)).float();
    let q = splats.rotations();
    let q = q.clone() / q.powi_scalar(2).sum_dim(1).sqrt().clamp_min(1e-8);
    let n = quaternion_vec_multiply(q, axis).matmul(rot);
    let facing = (n.clone() * pos).sum_dim(1).detach();
    let flip = facing.lower_equal_elem(0.0).float().mul_scalar(2.0).sub_scalar(1.0);
    let n = (n * flip).slice(s![.., 0..2]).mul_scalar(0.5).add_scalar(0.5);

    let count = splats.num_splats() as i32;
    let dc = Tensor::cat(vec![z, n], 1).sub_scalar(0.5).div_scalar(SH_C0).reshape([count, 1, 3]);
    let mut out = splats.clone();
    out.sh_coeffs = Param::initialized(ParamId::new(), dc);
    out
}

/// Pérdida geométrica de este paso, o `None` si no toca o no hay referencia.
pub(crate) async fn loss(splats: &Splats, camera: &Camera, img_size: UVec2, step: u32) -> Option<Tensor<1>> {
    let cfg = CONFIG.read().unwrap().clone()?;
    if !step.is_multiple_of(cfg.every.max(1)) {
        return None;
    }
    let size = fit(img_size, cfg.max_size);
    let prior = (cfg.provider)(camera, size)?;
    let (w, h) = (size.x as usize, size.y as usize);
    let z_max = prior.depth.iter().copied().fold(0.0, f32::max) * 1.5;
    let valid = prior.depth.iter().filter(|d| **d > 0.0).count();
    if valid < w * h / 100 || z_max <= 0.0 {
        return None;
    }
    let device = splats.device();
    let mask: Vec<f32> = prior.depth.iter().map(|d| f32::from(*d > 0.0)).collect();
    let mask = Tensor::<3>::from_data(TensorData::new(mask, [h, w, 1]), &device);
    let depth = Tensor::<3>::from_data(TensorData::new(prior.depth, [h, w, 1]), &device);
    let normal = Tensor::<3>::from_data(TensorData::new(prior.normal, [h, w, 3]), &device).slice(s![.., .., 0..2]);

    let img = render_splats(geometry_splats(splats, camera, z_max), camera, size, Vec3::ZERO).await.img;
    let alpha = img.clone().slice(s![.., .., 3..4]);
    // Solo donde la superficie ya es opaca: en lo semitransparente la media no es una superficie.
    let mask = mask * alpha.clone().detach().greater_elem(0.5).float();
    let img = img.slice(s![.., .., 0..3]) / alpha.clamp_min(0.05);
    let z = img.clone().slice(s![.., .., 0..1]).mul_scalar(z_max);
    let n = img.slice(s![.., .., 1..3]).mul_scalar(2.0).sub_scalar(1.0);

    let count = mask.clone().sum().clamp_min(1.0);
    let depth_loss = ((z - depth).abs().add_scalar(1.0).log() * mask.clone()).sum() / count.clone();
    let normal_loss = ((n - normal).abs().sum_dim(2) * mask).sum() / count;
    // Aplanado: grosor relativo al tamaño medio, para que cada splat sea un parche de superficie.
    let log_scales = splats.log_scales();
    let flatten = (log_scales.clone().min_dim(1) - log_scales.mean_dim(1)).exp().mean();
    Some(depth_loss * cfg.depth_weight + normal_loss * cfg.normal_weight + flatten * cfg.flatten_weight)
}

/// Profundidad media (m, 0 donde la escena no es opaca) vista desde una cámara. Sin gradientes.
pub async fn render_depth(splats: &Splats, camera: &Camera, size: UVec2, z_max: f32) -> anyhow::Result<Vec<f32>> {
    let (img, _) = brush_render::gaussian_splats::render_splats(
        geometry_splats(splats, camera, z_max),
        camera,
        size,
        Vec3::ZERO,
        None,
        TextureMode::Float,
    )
    .await;
    let data: Vec<f32> =
        img.into_data_async().await.map_err(|e| anyhow::anyhow!("{e:?}"))?.try_to_vec().map_err(|e| anyhow::anyhow!("{e:?}"))?;
    Ok(data.chunks_exact(4).map(|p| if p[3] > 0.7 { p[0] / p[3] * z_max } else { 0.0 }).collect())
}
