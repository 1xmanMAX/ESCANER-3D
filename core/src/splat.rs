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
    /// Separación de la semilla en píxeles de entrenamiento, vista desde la foto más cercana: fina en lo cercano y gruesa en
    /// el fondo. 0 = la semilla tal cual. Más densa llega antes a la misma calidad, pero cada paso cuesta más.
    pub seed_pixels: f32,
    /// Con `seed_pixels` = 0, separación fija de la semilla en metros (0 = la semilla tal cual).
    pub seed_cell: f32,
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
        // La separación según la distancia solo está medida en entrenamientos cortos; los largos siguen con 8 mm fijos.
        let (seed_pixels, seed_cell) = if level == 0 { (4.0, 0.0) } else { (0.0, 0.008) };
        Self { total_steps, max_resolution, max_splats, sh_degree, refine_every: 200, export_every: 0, export_dir, seed_pixels, seed_cell, surface_tsdf: None }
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
    let _seed = thin_seed(dataset, opts.max_splats as usize, opts.seed_pixels, opts.seed_cell, opts.max_resolution).map_err(|e| format!("semilla: {e}"))?;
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

/// Aligera la semilla antes de entrenar: una gaussiana cada `pixels` píxeles vista desde la foto más cercana, agrandada para
/// tapar lo mismo. Si aun así pasa de `max_splats`, Brush se quedaría con 1 de cada 2 (o 3…) sin agrandarlas y la superficie
/// quedaría con agujeros: se separan más, hasta la mitad del tope, para dejar sitio a densificar.
fn thin_seed(dataset: &Path, max_splats: usize, pixels: f32, cell: f32, max_resolution: u32) -> std::io::Result<Option<SeedGuard>> {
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
    let photos = if pixels > 0.0 { crate::colmap::read_photos(dataset).unwrap_or_default() } else { Vec::new() };
    if ply.count <= max_splats && photos.is_empty() && cell <= 0.0 {
        return Ok(None);
    }
    let cells = match (photos.is_empty(), cell > 0.0) {
        (false, _) => seed_spacing(&ply.positions()?, &photos, pixels, max_resolution),
        (true, true) => vec![cell; ply.count],
        (true, false) => Vec::new(),
    };
    let thin = thin_splats(&ply, &cells, if ply.count > max_splats { max_splats / 2 } else { ply.count })?;
    if thin.count == ply.count {
        return Ok(None);
    }
    std::fs::rename(&g.seed, &g.full)?;
    let g = std::mem::ManuallyDrop::into_inner(g);
    thin.write(&g.seed)?;
    Ok(Some(g))
}

/// Metros que ocupan `pixels` píxeles de entrenamiento en cada punto, en la foto que lo ve de más cerca (no mira oclusiones).
fn seed_spacing(points: &[glam::Vec3], photos: &[crate::colmap::Photo], pixels: f32, max_resolution: u32) -> Vec<f32> {
    use rayon::prelude::*;
    const NEAR: f32 = 0.1;
    let cams: Vec<_> = photos
        .iter()
        .map(|p| {
            let side = p.width.max(p.height) as f32;
            let focal = p.intrinsics.fx * if max_resolution > 0 { (max_resolution as f32 / side).min(1.0) } else { 1.0 };
            (p.cam_to_world.inverse(), p.intrinsics, p.width as f32, p.height as f32, focal)
        })
        .collect();
    let mut out: Vec<f32> = points
        .par_iter()
        .map(|p| {
            cams.iter().fold(f32::INFINITY, |best, (w2c, k, w, h, focal)| {
                let c = w2c.transform_point3(*p);
                let (u, v) = (c.x / c.z * k.fx + k.cx, c.y / c.z * k.fy + k.cy);
                let seen = c.z > NEAR && u >= 0.0 && v >= 0.0 && u < *w && v < *h;
                if seen { best.min(pixels * c.z / focal) } else { best }
            })
        })
        .collect();
    // Lo que no sale en ninguna foto no se entrena: con la separación más gruesa de lo visto basta.
    let far = out.iter().copied().filter(|s| s.is_finite()).fold(0.0, f32::max).max(0.01);
    out.iter_mut().filter(|s| !s.is_finite()).for_each(|s| *s = far);
    out
}

/// Una gaussiana por celda, agrandada según las que sustituye. `cells`: lado de la celda de cada una (vacío = todas iguales,
/// del tamaño de las gaussianas). Las celdas crecen hasta que quedan `target` como mucho.
fn thin_splats(ply: &PlyVertices, cells: &[f32], target: usize) -> std::io::Result<PlyVertices> {
    let pos = ply.positions()?;
    let scales: Vec<usize> = ["scale_0", "scale_1", "scale_2"].iter().filter_map(|n| ply.index_of(n)).collect();
    let same;
    let cells = if cells.is_empty() {
        let mut size: Vec<f32> = scales.first().map_or(vec![0.01f32.ln()], |s| (0..ply.count).map(|i| ply.get(i, *s)).collect());
        let mid = size.len() / 2;
        same = vec![size.select_nth_unstable_by(mid, f32::total_cmp).1.exp().max(1e-4); pos.len()];
        &same
    } else {
        cells
    };
    let mut grow = 1.0;
    let groups = loop {
        // Tamaños en escalones de √2: dentro de cada escalón la rejilla es común.
        let mut groups: rustc_hash::FxHashMap<(i32, glam::IVec3), (usize, u32)> = Default::default();
        for (i, (p, c)) in pos.iter().zip(cells).enumerate() {
            let level = ((c * grow).max(1e-4).log2() * 2.0).round();
            groups.entry((level as i32, (*p / (level * 0.5).exp2()).floor().as_ivec3())).or_insert((i, 0)).1 += 1;
        }
        if groups.len() <= target.max(1) {
            break groups;
        }
        grow *= 1.1;
    };
    let mut keep: Vec<(usize, u32)> = groups.into_values().collect();
    keep.sort_unstable();
    let mut out = ply.select(&keep.iter().map(|k| k.0).collect::<Vec<_>>());
    for s in scales {
        for (i, (_, n)) in keep.iter().enumerate() {
            out.set_f32(i, s, out.get(i, s) + 0.5 * (*n as f32).ln());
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
        assert!(thin_seed(&dir, 10_000, 4.0, 0.0, 960).unwrap().is_none());
        let before = PlyVertices::read(dir.join("init.ply")).unwrap();
        let guard = thin_seed(&dir, 9_000, 4.0, 0.0, 960).unwrap().unwrap();
        let thin = PlyVertices::read(dir.join("init.ply")).unwrap();
        assert!(thin.count <= 4_500 && thin.count > 1_000, "{}", thin.count);
        // Área total cubierta: la misma.
        let area = |p: &PlyVertices| p.column("scale_0").unwrap().iter().map(|s| (2.0 * s).exp()).sum::<f32>();
        assert!((area(&thin) / area(&before) - 1.0).abs() < 0.1, "{} {}", area(&thin), area(&before));
        // Cortado a medias (la app se cierra): la siguiente vez parte de la original.
        std::mem::forget(guard);
        drop(thin_seed(&dir, 9_000, 4.0, 0.0, 960).unwrap().unwrap());
        assert_eq!(PlyVertices::read(dir.join("init.ply")).unwrap().count, 10_000);
        assert!(!dir.join("init_completa.ply").exists());
    }

    #[test]
    fn seed_is_finer_near_the_camera() {
        let dir = std::env::temp_dir().join("escaner_semilla_distancia");
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(dir.join("sparse/0")).unwrap();
        // Una cámara en el origen mirando a +z: un plano a 0,5 m y otro a 3 m, los dos con un punto cada 4 mm.
        std::fs::write(dir.join("sparse/0/cameras.txt"), "1 PINHOLE 1920 1440 1440 1440 960 720\n").unwrap();
        std::fs::write(dir.join("sparse/0/images.txt"), "1 1 0 0 0 0 0 0 1 a.jpg\n\n").unwrap();
        let mut pc = crate::pointcloud::PointCloud::default();
        for (z, n) in [(0.5, 100), (3.0, 300)] {
            for i in 0..n * n {
                pc.positions.push(glam::Vec3::new((i % n - n / 2) as f32 * 0.004, (i / n - n / 2) as f32 * 0.004, z));
                pc.normals.push(-glam::Vec3::Z);
            }
        }
        pc.write_gaussian_init_ply(dir.join("init.ply"), 0.6).unwrap();
        let guard = thin_seed(&dir, 300_000, 4.0, 0.0, 960).unwrap().unwrap();
        let thin = PlyVertices::read(dir.join("init.ply")).unwrap();
        let near = thin.positions().unwrap().iter().filter(|p| p.z < 1.0).count();
        // Focal de entrenamiento 720: 4 px son 2,8 mm a 0,5 m (se quedan todos) y 16,7 mm a 3 m (uno de cada ~17).
        assert_eq!(near, 10_000);
        let far = thin.count - near;
        assert!((3_500..8_000).contains(&far), "{far}");
        drop(guard);
        assert_eq!(PlyVertices::read(dir.join("init.ply")).unwrap().count, 100_000);
        // Calidades largas: 8 mm en todas partes, uno de cada ~4.
        let guard = thin_seed(&dir, 800_000, 0.0, 0.008, 1280).unwrap().unwrap();
        let n = PlyVertices::read(dir.join("init.ply")).unwrap().count;
        assert!((20_000..33_000).contains(&n), "{n}");
        drop(guard);
    }
}
