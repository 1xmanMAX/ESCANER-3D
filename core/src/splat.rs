//! Entrenamiento de Gaussian Splatting en el dispositivo con Brush (Burn + wgpu → Metal).
//!
//! Recibe un dataset COLMAP (poses ARKit, sin SfM) con `init.ply` (gaussianas iniciales
//! sacadas de la nube LiDAR) y devuelve la ruta del PLY 3DGS entrenado.

use brush_process::config::TrainStreamConfig;
use brush_process::message::{ProcessMessage, TrainMessage};
use brush_process::{DataSource, ProcessDevice, burn_init_setup, create_process_with_device};
use crate::splat_ply::PlyVertices;
use std::path::{Path, PathBuf};
use std::sync::OnceLock;
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::Instant;
use tokio_stream::StreamExt;

/// Dispositivo GPU compartido: inicializarlo cuesta, se reutiliza entre entrenamientos.
static DEVICE: OnceLock<ProcessDevice> = OnceLock::new();

#[derive(Clone, Debug)]
pub struct TrainOptions {
    pub total_steps: u32,
    /// Lado mayor máximo de las imágenes (px). Menos = más rápido y menos memoria.
    pub max_resolution: u32,
    pub max_splats: u32,
    /// Grado de armónicos esféricos (0 = color difuso, 3 = reflejos dependientes de la vista).
    pub sh_degree: u32,
    pub refine_every: u32,
    /// Exportar un PLY intermedio cada N pasos (0 = solo al final).
    pub export_every: u32,
    pub export_dir: PathBuf,
    /// TSDF del escaneo LiDAR: guía de profundidad y normales (None = solo fotos).
    pub surface_tsdf: Option<PathBuf>,
}

impl TrainOptions {
    /// Preajustes de calidad pensados para un iPhone Pro (GPU de 6 núcleos, 8–12 GB compartidos).
    pub fn preset(level: u32, export_dir: PathBuf) -> Self {
        let (total_steps, max_resolution, max_splats, sh_degree) = match level {
            0 => (3_000, 960, 300_000, 1),    // vista previa: ~minutos
            1 => (7_000, 1280, 800_000, 2),   // estándar
            2 => (15_000, 1600, 1_500_000, 3), // alta
            _ => (30_000, 1920, 3_000_000, 3), // máxima (como el 3DGS original)
        };
        Self { total_steps, max_resolution, max_splats, sh_degree, refine_every: 200, export_every: 0, export_dir, surface_tsdf: None }
    }
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct SplatProgress {
    /// 0 = iniciando, 1 = dataset cargado, 2 = paso de entrenamiento, 3 = densificación,
    /// 4 = evaluación, 5 = terminado.
    pub stage: u32,
    pub iter: u32,
    pub total: u32,
    pub num_splats: u32,
    pub psnr: f32,
    pub ssim: f32,
    pub elapsed_s: f32,
}

pub(crate) fn device(rt: &tokio::runtime::Runtime) -> ProcessDevice {
    DEVICE.get_or_init(|| rt.block_on(burn_init_setup())).clone()
}

/// Entrena (bloquea el hilo actual). `cancel` y `pause` se comprueban entre mensajes del entrenador: Brush solo avanza cuando
/// se le pide el siguiente, así que en pausa no toca la GPU (iOS la niega en segundo plano).
pub fn train(
    dataset: &Path,
    opts: &TrainOptions,
    cancel: &AtomicBool,
    pause: &AtomicBool,
    mut on_progress: impl FnMut(SplatProgress),
) -> Result<PathBuf, String> {
    if !dataset.is_dir() {
        return Err(format!("El dataset no existe: {}", dataset.display()));
    }
    std::fs::create_dir_all(&opts.export_dir).map_err(|e| e.to_string())?;
    let rt = tokio::runtime::Builder::new_current_thread()
        .enable_all()
        .build()
        .map_err(|e| e.to_string())?;
    let dev = device(&rt);
    let _guide = match &opts.surface_tsdf {
        Some(p) => Some(crate::splat_geometry::enable_guide(p, 0.5).map_err(|e| format!("TSDF: {e}"))?),
        None => None,
    };
    let _seed = thin_seed(dataset, opts.max_splats as usize).map_err(|e| format!("semilla: {e}"))?;
    let o = opts.clone();
    let export_dir = o.export_dir.to_string_lossy().into_owned();

    rt.block_on(async move {
        let mut process = create_process_with_device(
            DataSource::Path(dataset.to_string_lossy().into_owned()),
            dev,
            move |mut c: TrainStreamConfig| async move {
                c.train_config.total_train_iters = o.total_steps;
                c.train_config.max_splats = o.max_splats;
                c.train_config.refine_every = o.refine_every.max(1);
                // Densificar durante la primera mitad, como en 3DGS (15k de 30k).
                c.train_config.growth_stop_iter = o.total_steps / 2;
                if o.surface_tsdf.is_some() {
                    // El filtro 3D de Mip-Splatting resta opacidad a las gaussianas planas. Para ver la escena
                    // compensa (de cerca da ~1,7 dB más); si se busca geometría, estorba.
                    c.train_config.min_scale_factor = 0.0;
                }
                c.model_config.sh_degree = o.sh_degree.min(3);
                c.load_config.max_resolution = o.max_resolution;
                c.process_config.export_path = export_dir;
                c.process_config.export_name = "splat_{iter}.ply".to_owned();
                c.process_config.export_every = if o.export_every == 0 { u32::MAX } else { o.export_every };
                c.process_config.eval_every = u32::MAX;
                Some(c)
            },
        );

        let t0 = Instant::now();
        let mut p = SplatProgress { total: opts.total_steps, ..Default::default() };
        let mut last_report = Instant::now();
        on_progress(p);
        loop {
            while pause.load(Ordering::Relaxed) && !cancel.load(Ordering::Relaxed) {
                std::thread::sleep(std::time::Duration::from_millis(100));
            }
            let Some(msg) = process.stream.next().await else { break };
            if cancel.load(Ordering::Relaxed) {
                return Err("Entrenamiento cancelado".to_owned());
            }
            let msg = msg.map_err(|e| format!("{e:#}"))?;
            p.elapsed_s = t0.elapsed().as_secs_f32();
            let report = match msg {
                ProcessMessage::DoneLoading => {
                    p.stage = 1;
                    true
                }
                ProcessMessage::SplatsUpdated { num_splats, .. } => {
                    p.num_splats = num_splats;
                    false
                }
                ProcessMessage::TrainMessage(TrainMessage::TrainStep { iter, .. }) => {
                    p.stage = 2;
                    p.iter = iter;
                    // Limitar las llamadas a la UI a ~10 por segundo.
                    last_report.elapsed().as_millis() >= 100
                }
                ProcessMessage::TrainMessage(TrainMessage::RefineStep { cur_splat_count, iter }) => {
                    p.stage = 3;
                    p.iter = iter;
                    p.num_splats = cur_splat_count;
                    true
                }
                ProcessMessage::TrainMessage(TrainMessage::EvalResult { iter, avg_psnr, avg_ssim }) => {
                    p.stage = 4;
                    p.iter = iter;
                    p.psnr = avg_psnr;
                    p.ssim = avg_ssim;
                    true
                }
                ProcessMessage::TrainMessage(TrainMessage::DoneTraining) => {
                    p.stage = 5;
                    p.iter = opts.total_steps;
                    true
                }
                ProcessMessage::Warning { error } => {
                    log::warn!("Brush: {error:#}");
                    false
                }
                _ => false,
            };
            if report {
                last_report = Instant::now();
                on_progress(p);
            }
        }
        latest_export(&opts.export_dir).ok_or_else(|| "Brush no exportó ningún PLY".to_owned())
    })
}

/// Semilla recortada mientras dura el entrenamiento; al soltarse devuelve la original a su sitio.
struct SeedGuard {
    full: PathBuf,
    seed: PathBuf,
}

impl Drop for SeedGuard {
    fn drop(&mut self) {
        let _ = std::fs::rename(&self.full, &self.seed);
    }
}

/// Si la semilla pasa de `max_splats`, Brush se queda con 1 de cada 2 (o 3…) sin agrandarlas y la superficie
/// queda con agujeros. Aquí se deja una por vóxel, agrandada para tapar lo mismo, y sitio para densificar.
fn thin_seed(dataset: &Path, max_splats: usize) -> std::io::Result<Option<SeedGuard>> {
    let g = SeedGuard { full: dataset.join("init_completa.ply"), seed: dataset.join("init.ply") };
    if g.full.exists() {
        std::fs::rename(&g.full, &g.seed)?; // un entrenamiento anterior se cortó a medias
    }
    // Sin guarda todavía: no hay nada que devolver.
    let g = std::mem::ManuallyDrop::new(g);
    if !g.seed.exists() {
        return Ok(None);
    }
    let ply = PlyVertices::read(&g.seed)?;
    if ply.count <= max_splats {
        return Ok(None);
    }
    let thin = thin_splats(&ply, max_splats / 2)?;
    std::fs::rename(&g.seed, &g.full)?;
    let g = std::mem::ManuallyDrop::into_inner(g);
    thin.write(&g.seed)?;
    Ok(Some(g))
}

/// Como mucho `target` gaussianas repartidas por igual, con la escala aumentada en la misma proporción.
fn thin_splats(ply: &PlyVertices, target: usize) -> std::io::Result<PlyVertices> {
    let pos = ply.positions()?;
    let scales: Vec<usize> = ["scale_0", "scale_1", "scale_2"].iter().filter_map(|n| ply.index_of(n)).collect();
    let mut size: Vec<f32> = scales.first().map_or(vec![0.01f32.ln()], |s| (0..ply.count).map(|i| ply.get(i, *s)).collect());
    let mid = size.len() / 2;
    let mut voxel = size.select_nth_unstable_by(mid, f32::total_cmp).1.exp().max(1e-4);
    let keep = loop {
        let mut seen = rustc_hash::FxHashSet::default();
        let keep: Vec<usize> = (0..pos.len()).filter(|i| seen.insert((pos[*i] / voxel).floor().as_ivec3())).collect();
        if keep.len() <= target.max(1) {
            break keep;
        }
        voxel *= 1.1;
    };
    let mut out = ply.select(&keep);
    let grow = 0.5 * (ply.count as f32 / keep.len() as f32).ln();
    for s in scales {
        for i in 0..out.count {
            out.set_f32(i, s, out.get(i, s) + grow);
        }
    }
    Ok(out)
}

/// El último `splat_<iter>.ply` (los números van con ceros a la izquierda, el orden léxico sirve).
fn latest_export(dir: &Path) -> Option<PathBuf> {
    let mut v: Vec<PathBuf> = std::fs::read_dir(dir)
        .ok()?
        .filter_map(|e| e.ok().map(|e| e.path()))
        .filter(|p| {
            p.extension().is_some_and(|e| e == "ply")
                && p.file_name().is_some_and(|n| n.to_string_lossy().starts_with("splat_"))
        })
        .collect();
    v.sort();
    v.pop()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn oversized_seed_is_thinned_and_restored() {
        let dir = std::env::temp_dir().join("escaner_semilla");
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        let mut pc = crate::pointcloud::PointCloud::default();
        for i in 0..10_000 {
            pc.positions.push(glam::Vec3::new((i % 100) as f32, (i / 100) as f32, 0.0) * 0.01);
            pc.normals.push(glam::Vec3::Z);
        }
        pc.write_gaussian_init_ply(dir.join("init.ply"), 0.6).unwrap();
        assert!(thin_seed(&dir, 10_000).unwrap().is_none());
        let before = PlyVertices::read(dir.join("init.ply")).unwrap();
        let guard = thin_seed(&dir, 9_000).unwrap().unwrap();
        let thin = PlyVertices::read(dir.join("init.ply")).unwrap();
        assert!(thin.count <= 4_500 && thin.count > 1_000, "{}", thin.count);
        // Área total cubierta: la misma.
        let area = |p: &PlyVertices| p.column("scale_0").unwrap().iter().map(|s| (2.0 * s).exp()).sum::<f32>();
        assert!((area(&thin) / area(&before) - 1.0).abs() < 0.1, "{} {}", area(&thin), area(&before));
        // Cortado a medias (la app se cierra): la siguiente vez parte de la original.
        std::mem::forget(guard);
        drop(thin_seed(&dir, 9_000).unwrap().unwrap());
        assert_eq!(PlyVertices::read(dir.join("init.ply")).unwrap().count, 10_000);
        assert!(!dir.join("init_completa.ply").exists());
    }
}
