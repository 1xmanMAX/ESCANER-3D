//! Añadido de ESCANER-3D: supervisión geométrica del entrenamiento.
//!
//! La referencia la da un proveedor externo (la app proyecta el TSDF del LiDAR desde cada cámara).
//! Cada gaussiana se compara con la referencia en el píxel donde cae su centro:
//! - a menos de `band` de la superficie visible: se atrae hacia ella y se alinea con su normal;
//! - claramente por delante: está en espacio que el LiDAR vio vacío, pierde opacidad;
//! - por detrás: está tapada, esta vista no dice nada de ella.
//! Y un segundo render, a baja resolución, exige que la superficie visible sea opaca por sí misma.
//!
//! Comparar la profundidad *media* renderizada (DN-Splatter) no sirve mientras las gaussianas son
//! translúcidas: mezcla la cara visible con la trasera y empuja en la dirección equivocada.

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
    /// Distancia (m) a la que una gaussiana cuenta como parte de la superficie visible.
    pub band: f32,
    pub depth_weight: f32,
    pub normal_weight: f32,
    pub free_space_weight: f32,
    pub opaque_weight: f32,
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

/// Posición (N, 3) y normal (N, 3; eje más corto, sin orientar) en el marco de la cámara.
fn camera_space(splats: &Splats, camera: &Camera) -> (Tensor<2>, Tensor<2>) {
    let device = splats.device();
    let view = camera.world_to_local();
    let r = Mat3::from(view.matrix3);
    let t: Vec3 = view.translation.into();
    // Filas de la matriz = columnas de R, para que v · M = R · v.
    let rot = Tensor::<1>::from_floats(r.to_cols_array(), &device).reshape([3, 3]);
    let trans = Tensor::<1>::from_floats([t.x, t.y, t.z], &device).reshape([1, 3]);
    let log_scales = splats.log_scales().detach();
    let axis = log_scales.clone().equal(log_scales.min_dim(1).repeat_dim(1, 3)).float();
    let q = splats.rotations();
    let q = q.clone() / q.powi_scalar(2).sum_dim(1).sqrt().clamp_min(1e-8);
    (splats.means().matmul(rot.clone()) + trans, quaternion_vec_multiply(q, axis).matmul(rot))
}

/// Los mismos splats con un color RGB por gaussiana (N, 3) en [0, 1].
fn recolored(splats: &Splats, rgb: Tensor<2>) -> Splats {
    let count = splats.num_splats() as i32;
    let mut out = splats.clone();
    out.sh_coeffs = Param::initialized(ParamId::new(), rgb.sub_scalar(0.5).div_scalar(SH_C0).reshape([count, 1, 3]));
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
    if prior.depth.iter().filter(|d| **d > 0.0).count() < w * h / 100 {
        return None;
    }
    let device = splats.device();
    let mask: Vec<f32> = prior.depth.iter().map(|d| f32::from(*d > 0.0)).collect();
    let mask = Tensor::<3>::from_data(TensorData::new(mask, [h, w, 1]), &device);
    let depth = Tensor::<1>::from_data(TensorData::new(prior.depth, [h * w]), &device);
    let normal = Tensor::<2>::from_data(TensorData::new(prior.normal, [h * w, 3]), &device);

    // Referencia en el píxel de cada centro (la elección del píxel no lleva gradiente).
    let count = splats.num_splats() as usize;
    let (pos, n) = camera_space(splats, camera);
    let z = pos.clone().slice(s![.., 2..3]).reshape([count as i32]);
    let (f, c) = (camera.focal(size), camera.center(size));
    let p = pos.detach();
    let zd = z.clone().detach().clamp_min(1e-3);
    let axis = |k: i32, f: f32, c: f32| p.clone().slice(s![.., k..k + 1]).reshape([count as i32]).div(zd.clone()).mul_scalar(f).add_scalar(c);
    let (u, v) = (axis(0, f.x, c.x), axis(1, f.y, c.y));
    let inside = |x: &Tensor<1>, max: f32| x.clone().greater_equal_elem(0.0).float() * x.clone().lower_elem(max).float();
    let visible = inside(&u, w as f32) * inside(&v, h as f32) * z.clone().detach().greater_elem(0.05).float();
    let pixel = v.clamp(0.0, h as f32 - 1.0).int().mul_scalar(w as i32) + u.clamp(0.0, w as f32 - 1.0).int();
    let target = depth.select(0, pixel.clone());
    let known = visible * target.clone().greater_elem(0.0).float();
    let gap = z.clone() - target;
    let gap_d = gap.clone().detach();
    let surface = known.clone() * gap_d.clone().abs().lower_elem(cfg.band).float();
    let floating = known * gap_d.lower_elem(-cfg.band).float();

    let near = surface.clone().sum().clamp_min(1.0);
    let depth_loss = (gap.abs() * surface.clone()).sum() / near.clone();
    let align = (n * normal.select(0, pixel)).sum_dim(1).reshape([count as i32]).abs();
    let normal_loss = ((align.neg().add_scalar(1.0)) * surface.clone()).sum() / near.clone();
    let free_loss = (splats.opacities() * floating).sum() / near;
    // Aplanado: grosor relativo al tamaño medio, para que cada splat sea un parche de superficie.
    let log_scales = splats.log_scales();
    let flatten = (log_scales.clone().min_dim(1) - log_scales.mean_dim(1)).exp().mean();

    // Parte de cada píxel que cubren las gaussianas de la superficie visible: debe ser todo.
    let color = surface.reshape([count as i32, 1]).repeat_dim(1, 3);
    let img = render_splats(recolored(splats, color), camera, size, Vec3::ZERO).await.img;
    let cover = img.slice(s![.., .., 0..1]);
    // −log: tira más cuanto más translúcida es la superficie (las fotos solas la dejan en ~0,1 de opacidad,
    // porque la cara trasera y el fondo también sirven para igualar el color).
    let opaque_loss = (cover.clamp(0.02, 1.0).log().neg() * mask.clone()).sum() / mask.sum().clamp_min(1.0);

    Some(
        depth_loss * cfg.depth_weight
            + normal_loss * cfg.normal_weight
            + free_loss * cfg.free_space_weight
            + flatten * cfg.flatten_weight
            + opaque_loss * cfg.opaque_weight,
    )
}

/// Parte de cada píxel (0–1) que tapan las gaussianas con `mask` = 1, con las demás haciendo de pantalla:
/// si se marcan las de la superficie visible, 1 menos esto es la luz que la atraviesa. Sin gradientes.
pub async fn render_cover(splats: &Splats, camera: &Camera, size: UVec2, mask: Vec<f32>) -> anyhow::Result<Vec<f32>> {
    let n = mask.len();
    let color = Tensor::<2>::from_data(TensorData::new(mask, [n, 1]), &splats.device()).repeat_dim(1, 3);
    let (img, _) =
        brush_render::gaussian_splats::render_splats(recolored(splats, color), camera, size, Vec3::ZERO, None, TextureMode::Float).await;
    let data: Vec<f32> =
        img.into_data_async().await.map_err(|e| anyhow::anyhow!("{e:?}"))?.try_to_vec().map_err(|e| anyhow::anyhow!("{e:?}"))?;
    Ok(data.chunks_exact(4).map(|p| p[0]).collect())
}

/// Profundidad de la primera superficie (m, 0 donde no la hay) vista desde una cámara. Sin gradientes.
///
/// La media ponderada normal no sirve: con un 5 % de luz que atraviese la superficie y dé un metro más
/// atrás, se desvía 5 cm. Como aproximación barata a la mediana, se refuerza la opacidad como si cada
/// gaussiana estuviera repetida `SOLID` veces, así la primera capa consistente se lleva casi todo el
/// peso; las casi transparentes se quitan antes para que no hagan de pantalla.
///
/// Cada gaussiana cuenta como el plano que es y no por la profundidad de su centro (que falla si está
/// inclinada). Para el plano n·p = d, el rayo r = (x, y, 1) lo corta en 1/z = (n/d)·r: lineal en el
/// píxel, así que basta mezclar n/d en los tres canales y multiplicar por r al final.
pub async fn render_depth(splats: &Splats, camera: &Camera, size: UVec2, z_max: f32) -> anyhow::Result<Vec<f32>> {
    const SOLID: f32 = 12.0;
    const MIN_OPACITY: f32 = 0.05;
    /// Por debajo de este coseno el plano está de canto: se usa uno de frente a la cámara.
    const MIN_COS: f32 = 0.2;
    const NEAR: f32 = 0.2;
    let (pos, n) = camera_space(splats, camera);
    let dist = pos.clone().powi_scalar(2).sum_dim(1).sqrt().clamp_min(1e-3);
    let d = (n.clone() * pos.clone()).sum_dim(1);
    let tilted = (d.clone().abs() / dist).greater_elem(MIN_COS).float();
    let safe = d.clone() * tilted.clone() + (tilted.clone().neg().add_scalar(1.0));
    let z = pos.slice(s![.., 2..3]).clamp(NEAR, z_max);
    let flat = Tensor::cat(vec![z.zeros_like(), z.zeros_like(), z.recip()], 1);
    let plane = n / safe * tilted.clone() + flat * (tilted.neg().add_scalar(1.0));
    let range = 1.0 / (MIN_COS * NEAR);
    let color = plane.clamp(-range, range).div_scalar(2.0 * range).add_scalar(0.5);
    let mut solid = recolored(&splats.clone().bake_min_scale(), color);
    let o = solid.opacities();
    let keep = o.clone().greater_elem(MIN_OPACITY).float();
    let o = o.neg().add_scalar(1.0).clamp(1e-6, 1.0).powf_scalar(SOLID).neg().add_scalar(1.0) * keep;
    let o = o.clamp(1e-6, 1.0 - 1e-6);
    solid.raw_opacities = Param::initialized(ParamId::new(), (o.clone() / o.neg().add_scalar(1.0)).log());
    let (img, _) =
        brush_render::gaussian_splats::render_splats(solid, camera, size, Vec3::ZERO, None, TextureMode::Float).await;
    let data: Vec<f32> =
        img.into_data_async().await.map_err(|e| anyhow::anyhow!("{e:?}"))?.try_to_vec().map_err(|e| anyhow::anyhow!("{e:?}"))?;
    let (f, c) = (camera.focal(size), camera.center(size));
    let pixel = |(i, p): (usize, &[f32])| {
        if p[3] <= 0.7 {
            return 0.0;
        }
        let q = |k: usize| (p[k] / p[3] - 0.5) * 2.0 * range;
        let (x, y) = ((i as u32 % size.x) as f32 + 0.5, (i as u32 / size.x) as f32 + 0.5);
        let inv = q(0) * (x - c.x) / f.x + q(1) * (y - c.y) / f.y + q(2);
        if inv > 1.0 / z_max { 1.0 / inv } else { 0.0 }
    };
    Ok(data.chunks_exact(4).enumerate().map(pixel).collect())
}
