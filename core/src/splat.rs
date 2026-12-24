//! Entrenamiento de Gaussian Splatting en el dispositivo con Brush (Burn + wgpu → Metal).
//!
//! Recibe un dataset COLMAP (poses ARKit, sin SfM) con `init.ply` (gaussianas iniciales
//! sacadas de la nube LiDAR) y devuelve la ruta del PLY 3DGS entrenado.

use brush_process::config::TrainStreamConfig;
use brush_process::message::{ProcessMessage, TrainMessage};
use brush_process::{DataSource, ProcessDevice, burn_init_setup, create_process_with_device};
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

/// Entrena (bloquea el hilo actual). `cancel` se comprueba entre mensajes del entrenador.
pub fn train(
    dataset: &Path,
    opts: &TrainOptions,
    cancel: &AtomicBool,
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
        while let Some(msg) = process.stream.next().await {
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
