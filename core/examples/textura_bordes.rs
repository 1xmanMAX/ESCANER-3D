//! Pone las fotos a una malla como la app y la pinta desde vistas nuevas, para mirar qué pasa en los bordes finos (pruebas/bordes_finos/).
//!   textura_bordes DATASET malla.ply SALIDA vistas.txt [pasos=fotos,borde,plano,ligera] [poses=hora_y_pose.txt] [alinear=1] [lado=8192] [detalle=0.5] [reusa=1] [k=1400,1400,500,400] [tam=1000,800]
//! pasos: lo que se le hace antes a la malla, en ese orden (lightened(textured:) hace los tres). poses: 16 números por columnas, cámara → mundo, por foto; delante puede ir la hora.
mod comun;
use comun::*;
use escaner_core::{camera::Intrinsics, colmap::read_photos, limpieza::repasa_borde, mesh::Mesh, notas, planos, simplificar, bordes, esfera, textura::{self, Opciones, lee_jpeg, texturiza}};
use glam::Mat4;
use std::path::Path;

/// Memoria pedida y no soltada, y su máximo: la del proceso, en Linux, no baja aunque se suelte.
struct Cuenta;
static VIVA: std::sync::atomic::AtomicUsize = std::sync::atomic::AtomicUsize::new(0);
static PICO: std::sync::atomic::AtomicUsize = std::sync::atomic::AtomicUsize::new(0);
unsafe impl std::alloc::GlobalAlloc for Cuenta {
    unsafe fn alloc(&self, l: std::alloc::Layout) -> *mut u8 { mas(l.size()); unsafe { std::alloc::System.alloc(l) } }
    unsafe fn alloc_zeroed(&self, l: std::alloc::Layout) -> *mut u8 { mas(l.size()); unsafe { std::alloc::System.alloc_zeroed(l) } }
    unsafe fn dealloc(&self, p: *mut u8, l: std::alloc::Layout) { VIVA.fetch_sub(l.size(), R); unsafe { std::alloc::System.dealloc(p, l) } }
    unsafe fn realloc(&self, p: *mut u8, l: std::alloc::Layout, n: usize) -> *mut u8 { mas(n); VIVA.fetch_sub(l.size(), R); unsafe { std::alloc::System.realloc(p, l, n) } }
}
const R: std::sync::atomic::Ordering = std::sync::atomic::Ordering::Relaxed;
fn mas(n: usize) { let v = VIVA.fetch_add(n, R) + n; PICO.fetch_max(v, R); }
/// Máximo desde la última vez, en MB.
fn pico() -> usize { PICO.swap(VIVA.load(R), R) >> 20 }
#[global_allocator]
static A: Cuenta = Cuenta;

fn main() {
    let a: Vec<String> = std::env::args().skip(1).collect();
    let da = |k: &str| a[4..].iter().find_map(|x| x.strip_prefix(&format!("{k}=")).map(str::to_string));
    let num = |k: &str, d: f32| da(k).map_or(d, |x| x.parse().unwrap());
    let lista = |k: &str, d: &str| -> Vec<f32> { da(k).unwrap_or(d.into()).split(',').map(|x| x.parse().unwrap()).collect() };
    let matrices = |r: &str| -> Vec<Mat4> { std::fs::read_to_string(r).unwrap().lines().map(|l| { let v: Vec<f32> = l.split_whitespace().map(|x| x.parse().unwrap()).collect(); Mat4::from_cols_slice(&v[v.len() - 16..]) }).collect() };
    let (base, sal) = (Path::new(&a[0]), Path::new(&a[2]));
    std::fs::create_dir_all(sal).unwrap();
    let mut m = Mesh::read_ply(&a[1]).unwrap();
    m.recompute_normals();
    let mut fotos = read_photos(base).unwrap();
    if let Some(p) = da("poses") { let p = matrices(&p); assert_eq!(p.len(), fotos.len()); fotos.iter_mut().zip(p).for_each(|(f, p)| f.cam_to_world = p) }
    // alinear=2: con la lente, como las fotos de dos cámaras y el recorrido.
    let crudas = fotos.clone();
    let rig = (num("alinear", 1.0) == 2.0).then(|| { let t = std::time::Instant::now(); let (r, c) = esfera::alinea(&fotos, &|i| lee_jpeg(&base.join("images").join(&crudas[i].name)), &m, &|_| true).unwrap(); println!("ajuste con lente: {c:.1?} {:?} {:.0} s", r.lentes[0], t.elapsed().as_secs_f32()); r });
    if let Some(r) = &rig { fotos = (0..fotos.len()).map(|i| esfera::colocada(&fotos[i], r, i)).collect() }
    let lee = |i: usize| { let g = lee_jpeg(&base.join("images").join(&crudas[i].name))?; Ok(match &rig { Some(r) => esfera::endereza(&crudas[i], g, r, i).1, None => g }) };
    let alinea = num("alinear", 1.0) == 1.0;
    let mut ya = None;
    for p in da("pasos").unwrap_or_default().split(',') {
        match p {
            "fotos" => {
                let crudas = fotos.clone();
                let t = std::time::Instant::now();
                pico();
                let mut f = fotos.clone();
                if alinea { let p = textura::poses_alineadas(&m, &f, &lee, &|_| true).unwrap(); if num("reusa", 1.0) > 0.0 { ya = Some(std::sync::Arc::new(textura::PosesFotos::nueva(&crudas, &p))) } f.iter_mut().zip(&p).for_each(|(f, p)| f.cam_to_world = mat(p)) }
                let (t1, pa) = (t.elapsed().as_secs_f32(), pico());
                let (q, i) = bordes::afina(&m, &f, &lee, &bordes::Ajustes::default(), &|_| true).unwrap();
                println!("bordes: {} caras miradas, {} puestas, alinear {t1:.0} s y afinar {:.0} s, pico alinear {pa} MB, afinar {} MB", i.caras, i.puestas.len(), t.elapsed().as_secs_f32() - t1, pico());
                i.puestas.iter().for_each(|c| println!("   {:.0}×{:.0} mm en {:.2?}", c.medio[0] * 2000.0, c.medio[1] * 2000.0, c.centro));
                println!("   lados (mm): {:.0?}", i.lados.iter().map(|x| x * 1000.0).collect::<Vec<_>>());
                // Esquinas de lo puesto, para dibujarlas sobre las fotos, con las poses usadas.
                let t: String = i.puestas.iter().zip(&i.vistos).map(|(c, v)| { let e = |a: f32, b: f32| (0..3).map(|k| format!("{}", c.centro[k] + c.x[k] * a * c.medio[0] + c.y[k] * b * c.medio[1])).collect::<Vec<_>>().join(" "); format!("{} {} {} {} {}\n", e(-1., -1.), e(1., -1.), e(1., 1.), e(-1., 1.), v.map(|v| (v as u8).to_string()).join(" ")) }).collect();
                let notas: String = i.notas.iter().map(|n| n.map(|n| format!("{:.3} {:.3} {:.3} {:.5}", n.visto, n.cae, n.cubre, n.aparta)).join(" ") + "\n").collect();
                std::fs::write(sal.join("notas.txt"), notas).unwrap();
                std::fs::write(sal.join("caras.txt"), t).unwrap();
                std::fs::write(sal.join("poses.txt"), f.iter().map(|f| f.cam_to_world.to_cols_array().map(|x| x.to_string()).join(" ") + "\n").collect::<String>()).unwrap();
                m = q;
            }
            "borde" => if let Some(q) = repasa_borde(&m, 0.0) { m = q },
            "plano" => _ = planos::aplanar(&mut m, planos::ParamsPlanos { tolerancia: 0.006, ..Default::default() }),
            "ligera" => m = simplificar::simplificar(&m, simplificar::ParamsLigera { error_max: 0.001, color_max: -1.0, ..Default::default() }),
            _ => {}
        }
        m.recompute_normals();
    }
    if da("pasos").is_some() { m.write_ply(sal.join("malla.ply")).unwrap() }
    let (k, tam) = (lista("k", "1400,1400,500,400"), lista("tam", "1000,800"));
    let (k, w, h) = (Intrinsics { fx: k[0], fy: k[1], cx: k[2], cy: k[3] }, tam[0] as usize, tam[1] as usize);
    let vistas = matrices(&a[3]);
    // Profundidad de la malla: la forma, sin fotos.
    for (i, v) in vistas.iter().enumerate() { std::fs::write(sal.join(format!("z{i}.f32")), notas::dibuja(&m.positions, &m.indices, *v, k, w, h).z.iter().flat_map(|z| z.to_le_bytes()).collect::<Vec<u8>>()).unwrap() }
    if num("solo_forma", 0.0) > 0.0 { return }
    let t = std::time::Instant::now();
    let op = Opciones { alinear: alinea, max_lado: num("lado", 8192.0) as usize, detalle: num("detalle", 0.5), poses: ya, ..Default::default() };
    pico();
    let fases = std::sync::Mutex::new((String::new(), 0));
    let (tex, i) = texturiza(&m, &fotos, &lee, &op, &|x| { let mut f = fases.lock().unwrap(); let k = (x * 20.0) as usize; if k > f.1 { let t = format!(" {}:{}", f.1 * 5, pico()); f.0 += &t; f.1 = k } true }).unwrap();
    println!("pico al poner las fotos, por avance (% : MB):{} fin:{}", fases.lock().unwrap().0, pico());
    println!("{} triángulos, {} de {} fotos, {:.2} mm por texel, alinear movió {:.1} mm y {:.2}°, {:.0} s", m.indices.len() / 3, i.fotos_usadas, i.fotos, i.mm_por_texel, i.correccion_mm, i.correccion_grados, t.elapsed().as_secs_f32());
    for (i, v) in vistas.iter().enumerate() { guarda(&sal.join(format!("m{i}.ppm")), w, h, &vista(&tex, *v, k, w, h)) }
}
