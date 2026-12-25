//! Laboratorio: repite escaneos grabados (`datos-N.escrec`) con muchas configuraciones y dice cuál es mejor sin saber la verdad.
//!
//!   cargo run --release --example laboratorio -- ESCANEO [ESCANEO …] [--salida DIR] [--ia DIR] [--fotos N]
//!       [--config "nombre:voxel=0.005,objeto=1,prior=0.01"]…
//!   cargo run --release --example laboratorio -- sintetico DIR          graba escenas inventadas
//!   cargo run --release --example laboratorio -- validar [escena] [deriva mm] [semilla]   compara las notas con el error real
//!
//! Un ESCANEO es su carpeta o sus ficheros `.escrec`; los de una misma carpeta con nombre `datos-N` son partes del mismo.
//! Claves de --config: voxel, objeto, caras (`two_sided`), cerca (`nearer`), refina (0/1), prior, inercia, conf (baja/media/alta),
//! voladores, borrar, alcance, ia, alinear_ia, suaviza. **Lo que escribe sale de la casa del usuario: nunca al repositorio.** Explicación en docs/coordinacion/laboratorio.md.
mod sintetico;

use escaner_core::colmap::Photo;
use escaner_core::depth_prep::{align_to_lidar, reject_unsupported};
use escaner_core::glb::jpeg;
use escaner_core::grabacion::{Grabacion, Lidar, lee_npy};
use escaner_core::mesh::Mesh;
use escaner_core::notas::{self, Apartado, NotaForma, NotaLidar, TOPE, Zona};
use escaner_core::pose_refine::{PoseRefiner, RefineOptions};
use escaner_core::spatial::HashGrid;
use escaner_core::surface_nets::extract_mesh;
use escaner_core::textura::{Imagen, Informe, Opciones, lee_jpeg_bytes, poses_alineadas, texturiza};
use escaner_core::tsdf::{DepthFrame, FusionOptions, TsdfParams, TsdfVolume};
use glam::{Mat4, Quat, Vec3};
use rayon::prelude::*;
use std::path::{Path, PathBuf};
use std::time::Instant;

/// Uno de cada tantos no se funde y sirve para puntuar.
const APARTA: usize = 8;

#[derive(Clone, Debug)]
struct Config {
    nombre: String,
    voxel: f32,
    fusion: FusionOptions,
    /// `None` = fundir con la pose de ARKit.
    pose: Option<RefineOptions>,
    alcance: f32,
    ia: bool,
    alinear_ia: bool,
    suaviza: usize,
}

/// Ajustes de la app para objetos o para espacios (`esc_refiner_integrate`).
fn modo(objeto: bool) -> (FusionOptions, RefineOptions) {
    if objeto { (FusionOptions::object(), RefineOptions::object()) } else { (FusionOptions::default(), RefineOptions::default()) }
}

impl Config {
    fn nueva(nombre: &str, voxel: f32, objeto: bool) -> Self {
        let (fusion, pose) = modo(objeto);
        Self { nombre: nombre.into(), voxel, fusion, pose: Some(pose), alcance: 4.0, ia: false, alinear_ia: true, suaviza: 3 }
    }

    /// `nombre:clave=valor,…` sobre `base`.
    fn lee(s: &str, base: &Config) -> Result<Self, String> {
        let (nombre, claves) = s.split_once(':').unwrap_or((s, s));
        let mut c = Config { nombre: nombre.replace([',', ';'], " "), ..base.clone() };
        for kv in claves.split(',').filter(|x| !x.is_empty()) {
            let (k, v) = kv.split_once('=').ok_or(format!("«{kv}»: se espera clave=valor"))?;
            let n = || v.parse::<f32>().ok().filter(|x| x.is_finite()).ok_or(format!("«{kv}»: número no válido"));
            match k.trim() {
                "voxel" => c.voxel = n()?,
                "objeto" => {
                    let (f, p) = modo(n()? != 0.0);
                    (c.fusion.two_sided, c.fusion.nearer) = (f.two_sided, f.nearer);
                    c.pose = c.pose.map(|_| p); // poner `objeto` antes que `prior` o `inercia`
                }
                "caras" => c.fusion.two_sided = n()?,
                "cerca" => c.fusion.nearer = n()?,
                "refina" => c.pose = (n()? != 0.0).then(|| modo(c.fusion.two_sided > 0.0).1),
                "prior" => c.pose.get_or_insert(modo(c.fusion.two_sided > 0.0).1).prior = n()?,
                "inercia" => c.pose.get_or_insert(modo(c.fusion.two_sided > 0.0).1).inertia = n()?,
                "voladores" => c.fusion.drop_flying = n()? != 0.0,
                "borrar" => c.fusion.carve = n()? as u32,
                "alcance" => c.alcance = n()?,
                "ia" => c.ia = n()? != 0.0,
                "alinear_ia" => c.alinear_ia = n()? != 0.0,
                "suaviza" => c.suaviza = n()? as usize,
                "conf" => {
                    let p: Vec<f32> = v.split('/').filter_map(|x| x.parse().ok()).collect();
                    c.fusion.confidence_weight = p.try_into().map_err(|_| format!("«{kv}»: se espera baja/media/alta"))?;
                }
                _ => return Err(format!("clave desconocida: {k}")),
            }
        }
        if (0.001..=0.05).contains(&c.voxel) && c.alcance > 0.3 { Ok(c) } else { Err(format!("«{s}»: vóxel de 0,001 a 0,05 y alcance de más de 0,3")) }
    }
}

/// La configuración de la app en esa grabación y variaciones de una en una.
fn lista(g: &Grabacion, ia: bool) -> Vec<Config> {
    let voxel = g.inicio.numero("voxel").map_or(0.01, |v| v as f32).clamp(0.001, 0.05);
    // En modo objeto la app no funde más allá de 1,5 m (LiDARScanSession.swift).
    let objeto = g.inicio.si("objeto");
    let mut app = Config { alcance: if objeto { 1.5 } else { 4.0 }, ..Config::nueva("app", voxel, objeto) };
    if g.inicio.texto("modo") == Some("quick") {
        app.pose = None; // el escaneo rápido no corrige la pose
    }
    let con = |s: &str| Config::lee(s, &app).unwrap();
    let mut l = vec![app.clone()];
    l.extend([
        "espacio 10 mm:voxel=0.01,objeto=0", "espacio 5 mm:voxel=0.005,objeto=0", "objeto 5 mm:voxel=0.005,objeto=1", "objeto 3 mm:voxel=0.003,objeto=1",
        "app sin refinar:refina=0", "app prior 0:prior=0", "app prior 0.03:prior=0.03", "app inercia 0:inercia=0", "app inercia 4:inercia=4",
        "app una cara:caras=0", "app sin preferir lo cercano:cerca=0",
        "app con voladores:voladores=0", "app sin borrar:borrar=0", "app conf 0.25/0.6/1:conf=0.25/0.6/1", "app solo conf alta:conf=0/0/1",
        "app alcance 4 m:alcance=4", "app alcance 2 m:alcance=2", "app alcance 1 m:alcance=1",
    ].map(con));
    if ia {
        l.extend(["app + IA:ia=1", "app + IA sin alinear:ia=1,alinear_ia=0", "app + IA sin refinar:ia=1,refina=0"].map(con));
    }
    // Fuera las que en este modo son la propia app.
    let igual = |c: &Config| format!("{:?}", Config { nombre: String::new(), ..c.clone() });
    let de_app = igual(&app);
    l.retain(|c| c.nombre == "app" || igual(c) != de_app);
    l
}

type Ia = Vec<Option<(Vec<f32>, usize, usize)>>;

/// Un .npy por registro `lidar`, en orden: el número del nombre es la posición del registro en el fichero.
fn lee_ia(dir: &Path, g: &Grabacion) -> Result<Ia, String> {
    let mut por_indice = std::collections::HashMap::new();
    for e in std::fs::read_dir(dir).map_err(|e| format!("{}: {e}", dir.display()))?.flatten() {
        let p = e.path();
        if p.extension().is_some_and(|x| x == "npy") {
            let cifras: String = p.file_stem().unwrap_or_default().to_string_lossy().chars().rev().take_while(|c| c.is_ascii_digit()).collect();
            let i: usize = cifras.chars().rev().collect::<String>().parse().map_err(|_| format!("{}: el nombre debe acabar en número", p.display()))?;
            por_indice.insert(i, p);
        }
    }
    let l: Ia = g.lidar.iter().map(|f| por_indice.get(&f.indice).map(|p| lee_npy(p)).transpose()).collect::<Result<_, _>>()?;
    let n = l.iter().flatten().count();
    if n == 0 { return Err(format!("{}: ningún .npy corresponde a la grabación", dir.display())) }
    if n < l.len() { eprintln!("aviso: {} de {} fotogramas no tienen profundidad de la red; en esos se usa el LiDAR", l.len() - n, l.len()) }
    Ok(l)
}

/// Profundidad de la red tratada como en la app (`DepthEnhancer.swift`): fuera lo que el LiDAR no respalda y, si se pide, a su escala.
fn prepara_ia(f: &Lidar, (d, w, h): &(Vec<f32>, usize, usize), alinear: bool) -> (Vec<f32>, Vec<u8>) {
    let mut d: Vec<f32> = d.iter().map(|x| if x.is_finite() && *x > 0.0 { *x } else { 0.0 }).collect();
    reject_unsupported(&mut d, *w, *h, &f.depth, Some(&f.conf), 1, f.w, f.h, 1);
    if alinear {
        align_to_lidar(&mut d, *w, *h, &f.depth, Some(&f.conf), f.w, f.h, 0.0);
    }
    let conf = (0..w * h).map(|i| f.conf[(i / w) * f.h / h * f.w + (i % w) * f.w / w]).collect();
    (d, conf)
}

struct Resultado {
    malla: Mesh,
    /// Mundo de ARKit → mundo del modelo al llegar a cada fotograma.
    correcciones: Vec<Mat4>,
    ms: f32,
}

fn funde(g: &Grabacion, ia: Option<&Ia>, c: &Config, aparta: bool) -> Resultado {
    let mut v = TsdfVolume::new(TsdfParams { voxel_size: c.voxel, truncation: (4.0 * c.voxel).max(0.015), min_depth: 0.15, max_depth: c.alcance, max_weight: 128.0 });
    v.options = c.fusion;
    let mut r = PoseRefiner::default();
    r.options = c.pose.unwrap_or_default();
    let (mut correcciones, mut t) = (Vec::with_capacity(g.lidar.len()), 0.0);
    for (i, f) in g.lidar.iter().enumerate() {
        if aparta && i % APARTA == APARTA / 2 {
            correcciones.push(r.correction);
            continue;
        }
        let red = ia.filter(|_| c.ia).and_then(|l| l[i].as_ref());
        let listo = red.map(|x| prepara_ia(f, x, c.alinear_ia));
        let (depth, conf, w, h) = match (&listo, red) {
            (Some((d, q)), Some((_, w, h))) => (&d[..], &q[..], *w, *h),
            _ => (&f.depth[..], &f.conf[..], f.w, f.h),
        };
        let t0 = Instant::now();
        let mut df = DepthFrame {
            depth, width: w, height: h, stride: w, confidence: Some((conf, w)), min_confidence: 1,
            intrinsics: f.k.scaled(w as f32 / f.w as f32, h as f32 / f.h as f32), cam_to_world: f.cam_to_world, color: None,
        };
        if c.pose.is_some() {
            // Como en la app: se compara el LiDAR aunque se funda la red.
            let l = DepthFrame { depth: &f.depth, width: f.w, height: f.h, stride: f.w, confidence: Some((&f.conf, f.w)), min_confidence: 1, intrinsics: f.k, cam_to_world: f.cam_to_world, color: None };
            df.cam_to_world = r.refine(&v, &l).0;
        }
        v.integrate(&df);
        t += t0.elapsed().as_secs_f32();
        correcciones.push(r.correction);
    }
    let mut malla = extract_mesh(&v, 0.5);
    malla.taubin_smooth(c.suaviza, 0.5, -0.53);
    Resultado { malla, correcciones, ms: t * 1000.0 / g.lidar.len().max(1) as f32 }
}

/// En modo objeto solo se puntúa lo que se rodea: si no, mandan el suelo y las paredes.
fn zona(g: &Grabacion) -> Zona {
    let p: Vec<Mat4> = g.lidar.iter().map(|f| f.cam_to_world).collect();
    g.inicio.si("objeto").then(|| notas::centro_de_atencion(&p)).flatten()
}

fn nota_lidar(g: &Grabacion, r: &Resultado) -> NotaLidar {
    let l: Vec<Apartado> = g.lidar.iter().zip(&r.correcciones).enumerate().filter(|(i, _)| i % APARTA == APARTA / 2)
        .map(|(_, (f, c))| Apartado { depth: &f.depth, conf: &f.conf, w: f.w, h: f.h, k: f.k, cam_to_world: *c * f.cam_to_world }).collect();
    notas::lidar(&r.malla, &l, zona(g))
}

/// Fotos con la corrección que llevara el modelo en su momento.
fn fotos(g: &Grabacion, r: &Resultado) -> Vec<Photo> {
    g.fotos.iter().map(|f| {
        let i = (0..g.lidar.len()).min_by(|&a, &b| (g.lidar[a].t - f.t).abs().total_cmp(&(g.lidar[b].t - f.t).abs()));
        Photo { name: String::new(), width: f.w as u32, height: f.h as u32, intrinsics: f.k, cam_to_world: i.map_or(Mat4::IDENTITY, |i| r.correcciones[i]) * f.cam_to_world }
    }).collect()
}

/// Textura con 7 de cada 8 fotos y parecido con las otras (0–1). Todas se alinean antes: la deriva no es culpa de la malla.
fn nota_fotos(g: &Grabacion, imgs: &[Imagen], r: &Resultado) -> Option<f32> {
    let mut l = fotos(g, r);
    if l.len() < 6 || r.malla.indices.is_empty() {
        return None;
    }
    let lee = |i: usize| Ok(imgs[i].clone());
    let p = poses_alineadas(&r.malla, &l, &lee, &|_| true).ok()?;
    for (f, p) in l.iter_mut().zip(&p) {
        f.cam_to_world = (Mat4::from_translation(p.t) * Mat4::from_mat3(p.r)).inverse();
    }
    let cada = if l.len() < 16 { 4 } else { APARTA };
    let (fuera, dentro): (Vec<usize>, Vec<usize>) = (0..l.len()).partition(|i| i % cada == cada / 2);
    let sel: Vec<Photo> = dentro.iter().map(|&i| l[i].clone()).collect();
    let (m, _) = texturiza(&r.malla, &sel, &|i| lee(dentro[i]), &Opciones { alinear: false, max_lado: 2048, ..Default::default() }, &|_| true).ok()?;
    let n: Vec<f32> = fuera.par_iter().filter_map(|&i| notas::foto(&m, &imgs[i], l[i].cam_to_world, l[i].intrinsics)).collect();
    (!n.is_empty()).then(|| n.iter().sum::<f32>() / n.len() as f32)
}

struct Fila {
    c: Config,
    l: NotaLidar,
    f: NotaForma,
    foto: Option<f32>,
    ms: f32,
    tri: usize,
}

/// mm que cuesta cada 1 % de superficie doble. Una malla con ruido y varias capas siempre tiene algo cerca de lo medido.
/// Ajustado con cuatro escenas inventadas y comprobado con otras ocho (docs/coordinacion/laboratorio.md).
const PESO_DOBLES: f32 = 0.3;

/// Menor es mejor.
fn nota(f: &Fila) -> f32 {
    f.l.error + PESO_DOBLES * f.f.dobles
}

const CABECERA: &str = "grabacion,config,nota,falta_mm,sobra_mm,cerca_mm,lejos_mm,bruto_mm,cobertura_pct,sin_comprobar_pct,dobles_pct,rugosidad_mm,bordes_m_por_m2,motas_pct,area_m2,foto,triangulos,ms_por_fotograma";

fn csv(g: &str, f: &Fila) -> String {
    let (l, m) = (&f.l, &f.f);
    format!("{g},{},{:.3},{:.3},{:.3},{:.3},{:.3},{:.3},{:.2},{:.2},{:.2},{:.3},{:.2},{:.2},{:.3},{},{},{:.1}", f.c.nombre, nota(f), l.falta, l.sobra, l.cerca, l.lejos, l.bruto,
        l.cobertura, l.sin_comprobar, m.dobles, m.rugosidad, m.bordes, m.motas, m.area, f.foto.map_or(String::new(), |x| format!("{x:.4}")), f.tri, f.ms)
}

fn evalua(g: &Grabacion, ia: Option<&Ia>, c: &Config) -> (Fila, Resultado) {
    let t = Instant::now();
    let r = funde(g, ia, c, true);
    let a = t.elapsed();
    let l = nota_lidar(g, &r);
    let b = t.elapsed();
    let f = notas::forma(&r.malla, zona(g));
    if std::env::var_os("TIEMPOS").is_some() { eprintln!("{}: fundir {a:.1?}, lidar {:.1?}, forma {:.1?}, {} triángulos", c.nombre, b - a, t.elapsed() - b, r.malla.triangle_count()) }
    let fila = Fila { c: c.clone(), l, f, foto: None, ms: r.ms, tri: r.malla.triangle_count() };
    (fila, r)
}

fn imagenes(g: &mut Grabacion) -> Vec<Imagen> {
    let l: Vec<Option<Imagen>> = g.fotos.par_iter().map(|f| lee_jpeg_bytes(f.jpeg.clone()).ok()).collect();
    let mut i = 0;
    g.fotos.retain(|_| { i += 1; l[i - 1].is_some() });
    l.into_iter().flatten().collect()
}

fn arg(a: &mut Vec<String>, k: &str) -> Option<String> {
    let i = a.iter().position(|x| x == k)?;
    a.remove(i);
    (i < a.len()).then(|| a.remove(i))
}

fn main() {
    let mut a: Vec<String> = std::env::args().skip(1).collect();
    let r = match a.first().map(String::as_str) {
        Some("sintetico") => sintetico_a(a.get(1).map_or("grabaciones", |x| x)),
        Some("validar") => validar(a.get(1), a.get(2).and_then(|x| x.parse().ok()).unwrap_or(10.0), a.get(3).and_then(|x| x.parse().ok()).unwrap_or(1)),
        _ => laboratorio(&mut a),
    };
    if let Err(e) = r {
        eprintln!("error: {e}");
        std::process::exit(1);
    }
}

/// Junta las partes `datos-N.escrec` de la misma carpeta: (nombre, partes; vacío = abrir tal cual).
fn agrupa(a: &[String]) -> Vec<(String, Vec<PathBuf>)> {
    let mut l: Vec<(String, Vec<PathBuf>)> = Vec::new();
    for x in a {
        let p = Path::new(x);
        let parte = p.extension().is_some_and(|e| e == "escrec") && p.file_stem().is_some_and(|n| n.to_string_lossy().starts_with("datos-"));
        if !parte {
            l.push((x.clone(), Vec::new()));
            continue;
        }
        let carpeta = p.parent().filter(|c| !c.as_os_str().is_empty()).map_or(".".into(), |c| c.display().to_string());
        match l.iter_mut().find(|e| e.0 == carpeta && !e.1.is_empty()) {
            Some(e) => e.1.push(p.into()),
            None => l.push((carpeta, vec![p.into()])),
        }
    }
    l
}

fn laboratorio(a: &mut Vec<String>) -> Result<(), String> {
    let salida = PathBuf::from(arg(a, "--salida").unwrap_or("laboratorio_salida".into()));
    let ia_dir = arg(a, "--ia").map(PathBuf::from);
    let con_fotos: usize = arg(a, "--fotos").map_or(Ok(5), |x| x.parse()).map_err(|_| "--fotos: número no válido")?;
    let mut extra = Vec::new();
    while let Some(c) = arg(a, "--config") {
        extra.push(c);
    }
    if a.is_empty() || a.iter().any(|x| x.starts_with("--")) {
        return Err("uso: laboratorio ESCANEO [ESCANEO …] [--salida DIR] [--ia DIR] [--fotos N] [--config \"nombre:voxel=0.005,…\"]…".into());
    }
    let escaneos = agrupa(a);
    if ia_dir.is_some() && escaneos.len() > 1 {
        return Err("--ia solo vale con una grabación".into());
    }
    let e = |e: std::io::Error| format!("{}: {e}", salida.display());
    std::fs::create_dir_all(&salida).map_err(e)?;
    // El repositorio es público y esto enseña la casa del usuario: que git no lo vea nunca.
    let ignora = salida.join(".gitignore");
    match std::fs::read_to_string(&ignora) {
        Ok(x) if x.lines().any(|l| l.trim() == "*") => {}
        Ok(_) => return Err(format!("{}: ya es una carpeta con su propio .gitignore; elige otra --salida", salida.display())),
        Err(_) => std::fs::write(&ignora, "*\n").map_err(e)?,
    }
    let mut tabla = vec![CABECERA.to_string()];
    let mut puestos: Vec<(String, f32, usize)> = Vec::new();
    for (n, (ruta, partes)) in escaneos.iter().enumerate() {
        let mut g = if partes.is_empty() { Grabacion::abre(ruta)? } else { Grabacion::abre_partes(partes)? };
        let imgs = imagenes(&mut g);
        println!("{ruta}: {} fotogramas LiDAR, {} fotos, vóxel {:?}, objeto {}{}{}", g.lidar.len(), g.fotos.len(), g.inicio.numero("voxel"), g.inicio.si("objeto"),
            if g.cortada { ", final cortado" } else { "" }, if g.estropeados > 0 { format!(", {} registros estropeados", g.estropeados) } else { String::new() });
        if g.lidar.len() < 2 * APARTA {
            eprintln!("  demasiado corta para puntuarla: se salta");
            continue;
        }
        let ia = ia_dir.as_deref().map(|d| lee_ia(d, &g)).transpose()?;
        let mut l = lista(&g, ia.is_some());
        if !extra.is_empty() {
            let base = l[0].clone();
            l = std::iter::once(Ok(base.clone())).chain(extra.iter().map(|s| Config::lee(s, &base))).collect::<Result<_, _>>()?;
        }
        if ia.is_none() && l.iter().any(|c| c.ia) {
            return Err("hay una configuración con ia=1 pero falta --ia".into());
        }
        let mut filas: Vec<Fila> = l.iter().map(|c| evalua(&g, ia.as_ref(), c).0).collect();
        filas.sort_by(|a, b| nota(a).total_cmp(&nota(b)));
        for f in filas.iter_mut().take(con_fotos) {
            f.foto = nota_fotos(&g, &imgs, &funde(&g, ia.as_ref(), &f.c, true));
        }
        let corto = format!("{}_{}", n + 1, Path::new(ruta).file_stem().unwrap_or(std::ffi::OsStr::new("escaneo")).to_string_lossy().replace(',', "_"));
        println!("{:<28} {:>6} {:>6} {:>6} {:>7} {:>7} {:>7} {:>7} {:>6} {:>6}", "config", "nota", "falta", "sobra", "cubre%", "sinver%", "dobles%", "rugoso", "bordes", "foto");
        for f in &filas {
            println!("{:<28} {:>6.2} {:>6.2} {:>6.2} {:>7.1} {:>7.1} {:>7.1} {:>7.2} {:>6.1} {:>6}", f.c.nombre, nota(f), f.l.falta, f.l.sobra, f.l.cobertura, f.l.sin_comprobar,
                f.f.dobles, f.f.rugosidad, f.f.bordes, f.foto.map_or("–".into(), |x| format!("{x:.3}")));
            tabla.push(csv(&corto, f));
        }
        avisos(&filas);
        for (i, f) in filas.iter().enumerate() {
            match puestos.iter_mut().find(|p| p.0 == f.c.nombre) {
                Some(p) => (p.1, p.2) = (p.1 + i as f32 + 1.0, p.2 + 1),
                None => puestos.push((f.c.nombre.clone(), i as f32 + 1.0, 1)),
            }
        }
        std::fs::write(salida.join("tabla.csv"), tabla.join("\n") + "\n").map_err(e)?;
        // La mejor se repite con todos los fotogramas.
        let mejor = funde(&g, ia.as_ref(), &filas[0].c, false);
        let base = salida.join(format!("{corto}_mejor"));
        mejor.malla.write_ply(base.with_extension("ply")).map_err(e)?;
        if g.fotos.is_empty() {
            println!("  sin fotos: no hay GLB");
        } else {
            let (m, _): (_, Informe) = texturiza(&mejor.malla, &fotos(&g, &mejor), &|i| Ok(imgs[i].clone()), &Opciones::default(), &|_| true)?;
            let j = jpeg(&m.atlas, m.ancho, m.alto, 85).map_err(e)?;
            m.escribe(base.with_extension("glb"), &j).map_err(e)?;
        }
        println!("  mejor: {} → {}\n", filas[0].c.nombre, base.display());
    }
    if escaneos.len() > 1 {
        puestos.sort_by(|a, b| (a.1 / a.2 as f32).total_cmp(&(b.1 / b.2 as f32)));
        println!("puesto medio en todas las grabaciones:");
        puestos.iter().take(6).for_each(|p| println!("  {:<28} {:.1} ({} grabaciones)", p.0, p.1 / p.2 as f32, p.2));
    }
    Ok(())
}

/// Lo que la nota sola no cuenta.
fn avisos(f: &[Fila]) {
    let app = f.iter().find(|x| x.c.nombre == "app").unwrap_or(&f[0]);
    let m = &f[0];
    if let Some(s) = f.get(1).filter(|s| nota(s) - nota(m) < 0.03 * nota(m)) {
        println!("  aviso: «{}» queda a menos del 3 %: es un empate", s.c.nombre);
    }
    if m.l.cobertura < app.l.cobertura - 1.0 {
        println!("  aviso: la mejor cubre {:.1} puntos menos que la app: puede estar borrando lo difícil", app.l.cobertura - m.l.cobertura);
    }
    if m.f.dobles > app.f.dobles * 1.3 + 1.0 {
        println!("  aviso: la mejor tiene más superficies dobles que la app ({:.1} frente a {:.1} %)", m.f.dobles, app.f.dobles);
    }
    let mejor_foto = f.iter().filter_map(|x| x.foto.map(|p| (p, x))).max_by(|a, b| a.0.total_cmp(&b.0));
    if let (Some((p, x)), Some(q)) = (mejor_foto, m.foto) {
        if p > q + 0.02 {
            println!("  aviso: las fotos prefieren «{}» ({p:.3} frente a {q:.3})", x.c.nombre);
        }
    }
}

fn sintetico_a(dir: &str) -> Result<(), String> {
    let e = |e: std::io::Error| format!("{dir}: {e}");
    std::fs::create_dir_all(dir).map_err(e)?;
    for s in sintetico::escenas() {
        let r = Path::new(dir).join(format!("{}.escrec", s.nombre));
        sintetico::graba(&s, 240, 10.0, 1.0, 1).0.escribe(&r).map_err(e)?;
        println!("{}", r.display());
    }
    Ok(())
}

/// Error de verdad (mm, con el mismo tope): lo que hay de más y lo que falta, dentro de la zona de interés y tras quitar el
/// desplazamiento de conjunto.
fn error_real(m: &Mesh, s: &sintetico::Escena, v: &sintetico::Verdad, k: escaner_core::camera::Intrinsics, inicio: Mat4) -> (f32, f32) {
    let (mut p, mut n) = notas::puntos(m, 0.005);
    p.iter_mut().for_each(|p| *p = inicio.transform_point3(*p));
    n.iter_mut().for_each(|n| *n = inicio.transform_vector3(*n));
    let (c, radio) = s.interes;
    let dentro = |q: Vec3| q.distance(c) < radio;
    let grad = |q: Vec3| {
        let g = |a: Vec3| (s.sdf)(q + a * 1e-3) - (s.sdf)(q - a * 1e-3);
        Vec3::new(g(Vec3::X), g(Vec3::Y), g(Vec3::Z)).normalize_or_zero()
    };
    for _ in 0..15 {
        let (mut hh, mut b) = ([[0f64; 6]; 6], [0f64; 6]);
        for q in p.iter().step_by(p.len() / 20_000 + 1).filter(|q| dentro(**q)) {
            let d = (s.sdf)(*q);
            if d.abs() > TOPE { continue }
            let g = grad(*q);
            let o = (*q - c).cross(g);
            let j = [o.x, o.y, o.z, g.x, g.y, g.z].map(|x| x as f64);
            let w = 1.0 / (1.0 + (d as f64 / 0.005).powi(2)).powi(2);
            for x in 0..6 { b[x] -= w * j[x] * d as f64; for y in 0..6 { hh[x][y] += w * j[x] * j[y]; } }
        }
        // Descenso por coordenadas: basta para un sistema 6×6 bien condicionado y no necesita más código.
        let mut x = [0f64; 6];
        for _ in 0..200 { for i in 0..6 { let r: f64 = (0..6).filter(|&j| j != i).map(|j| hh[i][j] * x[j]).sum(); x[i] = (b[i] - r) / (hh[i][i] + 1e-3 * hh[3][3].max(1.0)); } }
        let f = |i: usize| Vec3::new(x[i] as f32, x[i + 1] as f32, x[i + 2] as f32);
        let q = Quat::from_scaled_axis(f(0));
        p.iter_mut().for_each(|p| *p = c + q * (*p - c) + f(3));
        n.iter_mut().for_each(|n| *n = q * *n);
    }
    let sobra: Vec<f32> = p.iter().filter(|q| dentro(**q)).map(|q| (s.sdf)(*q).abs().min(TOPE)).collect();
    let r = HashGrid::new(&p, 0.01);
    let falta: Vec<f32> = v.depth.par_iter().zip(&v.poses).step_by(4).flat_map_iter(|(d, pose)| {
        d.iter().enumerate().step_by(23).filter(|x| *x.1 > 0.0).map(|(i, z)| pose.transform_point3(k.unproject((i % 256) as f32 + 0.5, (i / 256) as f32 + 0.5, *z))).collect::<Vec<_>>()
    }).filter(|q| dentro(*q)).map(|q| {
        // Con la normal del mismo lado: la otra cara de una pared fina no vale como acierto.
        let g = grad(q);
        let mut mejor = TOPE;
        r.for_each_within(&p, q, TOPE, |i, d2| {
            let i = i as usize;
            let e = n[i].dot(q - p[i]).abs();
            if n[i].dot(g) > 0.3 && (d2 - e * e).max(0.0).sqrt() < 0.008 { mejor = mejor.min(e) }
        });
        mejor
    }).collect();
    let media = |v: &[f32]| v.iter().sum::<f32>() / v.len().max(1) as f32 * 1e3;
    (media(&sobra), media(&falta))
}

fn spearman(a: &[f32], b: &[f32]) -> f32 {
    let rangos = |v: &[f32]| -> Vec<f32> { v.iter().map(|x| v.iter().filter(|y| *y < x).count() as f32 + (v.iter().filter(|y| *y == x).count() as f32 - 1.0) / 2.0).collect() };
    let (a, b) = (rangos(a), rangos(b));
    let m = (a.len() as f32 - 1.0) / 2.0;
    let s = |x: &[f32], y: &[f32]| x.iter().zip(y).map(|(x, y)| (x - m) * (y - m)).sum::<f32>();
    s(&a, &b) / (s(&a, &a) * s(&b, &b)).sqrt().max(1e-6)
}

fn validar(escena: Option<&String>, deriva: f32, semilla: u64) -> Result<(), String> {
    for s in sintetico::escenas().iter().filter(|s| escena.is_none_or(|e| e == "todas" || e == s.nombre)) {
        let t0 = Instant::now();
        let (mut g, v) = sintetico::graba(s, 200, deriva, 1.0, semilla);
        let imgs = imagenes(&mut g);
        if std::env::var_os("TIEMPOS").is_some() { eprintln!("grabar {:.1?}", t0.elapsed()) }
        println!("zona {:?}, de verdad {:?}", zona(&g), s.interes);
        let caso = format!("{} {deriva} mm s{semilla}", s.nombre);
        let filas: Vec<(Fila, f32, f32)> = lista(&g, false).iter().filter(|c| std::env::var("SOLO").map_or(true, |s| c.nombre.contains(&s))).map(|c| {
            let (mut f, r) = evalua(&g, None, c);
            let t = Instant::now();
            if std::env::var_os("FOTOS").is_some() { f.foto = nota_fotos(&g, &imgs, &r) }
            let a = t.elapsed();
            // Se parte de las poses verdaderas de varios fotogramas y vale la que mejor encaja: el refinado puede haber movido todo.
            let (sobra, falta) = (0..6).map(|i| i * (g.lidar.len() - 1) / 5)
                .map(|i| error_real(&r.malla, s, &v, g.lidar[0].k, v.poses[i] * (r.correcciones[i] * g.lidar[i].cam_to_world).inverse()))
                .min_by(|a, b| (a.0 + a.1).total_cmp(&(b.0 + b.1))).unwrap();
            if std::env::var_os("TIEMPOS").is_some() { eprintln!("  fotos {a:.1?}, verdad {:.1?}", t.elapsed() - a) }
            println!("FILA,{sobra:.3},{falta:.3},{}", csv(&caso, &f));
            (f, sobra, falta)
        }).collect();
        let real: Vec<f32> = filas.iter().map(|x| (x.1 + x.2) / 2.0).collect();
        let de = |f: &dyn Fn(&Fila) -> f32| filas.iter().map(|x| f(&x.0)).collect::<Vec<f32>>();
        let i = (0..filas.len()).min_by(|&a, &b| nota(&filas[a].0).total_cmp(&nota(&filas[b].0))).unwrap();
        println!("{caso}: orden igual al real (1 = perfecto): nota {:.2}, foto {:.2}, dobles {:.2}, rugosidad {:.2} · elige «{}» con {:.2} mm reales; la mejor tiene {:.2} y la app {:.2}",
            spearman(&de(&nota), &real), spearman(&de(&|f| -f.foto.unwrap_or(0.0)), &real), spearman(&de(&|f| f.f.dobles), &real), spearman(&de(&|f| f.f.rugosidad), &real),
            filas[i].0.c.nombre, real[i], real.iter().copied().fold(f32::MAX, f32::min), real[0]);
    }
    Ok(())
}
