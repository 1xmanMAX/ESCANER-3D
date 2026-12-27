//! Repite un vídeo (`pruebas/cierre_descarga.py`) como lo haría la app y mide la superficie doble mientras se escanea, no solo al final.
//!   cierre <vídeo.sec> <arkit|refina|cierre> [malla=salida.ply] [clave=valor…]
use escaner_core::{cierre::{self, Cierre}, camera::Intrinsics, capas, mesh::Mesh, pose_refine::PoseRefiner, surface_nets::extract_mesh, tsdf::{DepthFrame, TsdfParams, TsdfVolume}};
use glam::{Mat4, Quat, Vec3};
use std::io::Read;

#[derive(Clone)]
pub struct Foto { t: f64, m: Mat4, k: Intrinsics, z: Vec<f32>, c: Vec<u8>, j: Vec<u8> }

struct Lee(std::io::BufReader<std::fs::File>);
impl Lee {
    fn b<const N: usize>(&mut self) -> Option<[u8; N]> { let mut b = [0; N]; self.0.read_exact(&mut b).ok()?; Some(b) }
    fn v(&mut self, n: usize) -> Option<Vec<u8>> { let mut b = vec![0; n]; self.0.read_exact(&mut b).ok()?; Some(b) }
    fn sigue(&mut self) -> Option<Foto> {
        let t = f64::from_le_bytes(self.b()?);
        let f: Vec<f32> = self.v(80)?.chunks_exact(4).map(|b| f32::from_le_bytes([b[0], b[1], b[2], b[3]])).collect();
        let z = self.v(256 * 192 * 2)?.chunks_exact(2).map(|b| u16::from_le_bytes([b[0], b[1]]) as f32 * 1e-3).collect();
        let c = self.v(256 * 192)?;
        let n = u32::from_le_bytes(self.b()?);
        let j = self.v(n as usize)?;
        Some(Foto { t, m: Mat4::from_cols_slice(&f[..16]), k: Intrinsics { fx: f[16], fy: f[17], cx: f[18], cy: f[19] }, z, c, j })
    }
}

/// Lo que se tiene delante: los triángulos que caen en la imagen a menos de 20 cm de lo medido.
fn a_la_vista(m: &Mesh, f: &Foto, pose: Mat4) -> Mesh {
    let inv = pose.inverse();
    let indices = m.indices.chunks_exact(3).filter(|t| {
        let c = t.iter().map(|i| Vec3::from(m.positions[*i as usize])).sum::<Vec3>() / 3.0;
        let c = inv.transform_point3(c);
        let Some((u, v)) = f.k.project(c) else { return false };
        c.z > 0.1 && u >= 0.0 && v >= 0.0 && u < 256.0 && v < 192.0 && { let z = f.z[v as usize * 256 + u as usize]; z > 0.0 && (z - c.z).abs() < 0.2 }
    }).flatten().copied().collect();
    Mesh { indices, positions: m.positions.clone(), ..Default::default() }
}

fn gris(j: &[u8]) -> Vec<u8> {
    use zune_jpeg::{JpegDecoder, zune_core::{bytestream::ZCursor, colorspace::ColorSpace, options::DecoderOptions}};
    JpegDecoder::new_with_options(ZCursor::new(j), DecoderOptions::default().jpeg_set_out_colorspace(ColorSpace::Luma)).decode().unwrap()
}

fn main() {
    let a: Vec<String> = std::env::args().collect();
    let modo = a[2].as_str();
    let mut l = Lee(std::io::BufReader::new(std::fs::File::open(&a[1]).unwrap()));
    assert_eq!(&l.b::<4>().unwrap(), b"SEC1");
    let da = |k: &str| a[3..].iter().find_map(|x| x.strip_prefix(&format!("{k}=")).map(str::to_string));
    if modo == "escrec" {
        // Para `escaneo` (esc_rehace), con 5 mapas por segundo.
        use escaner_core::grabacion::{Foto as F, Grabacion, Lidar};
        let mut g = Grabacion::default();
        while let Some(f) = l.sigue() {
            if !f.j.is_empty() && g.fotos.last().is_none_or(|x| f.t - x.t > 0.45) { g.fotos.push(F { t: f.t, cam_to_world: f.m, k: f.k.scaled(2.5, 2.5), w: 640, h: 480, exposicion: 0.01, jpeg: f.j }) }
            if g.lidar.last().is_none_or(|x| f.t - x.t > 0.19) { g.lidar.push(Lidar { t: f.t, cam_to_world: f.m, k: f.k, w: 256, h: 192, fundido: true, turno: 0.0, depth: f.z, conf: f.c, indice: g.lidar.len() }) }
        }
        g.escribe(&a[3]).unwrap();
        return;
    }
    let num = |k: &str, d: f32| da(k).map_or(d, |x| x.parse().unwrap());
    let voxel = num("voxel", 0.01);
    let mut vol = TsdfVolume::new(TsdfParams { voxel_size: voxel, truncation: (4.0 * voxel).max(0.015), min_depth: 0.15, max_depth: num("lejos", 4.0), max_weight: 128.0 });
    let mut refina = PoseRefiner::default();
    let objeto = num("objeto", 0.0) > 0.0;
    if objeto { vol.options = escaner_core::tsdf::FusionOptions::object(); refina.options = escaner_core::pose_refine::RefineOptions::object() }
    let (mut antes, mut quieto): (Option<(f64, Mat4)>, f64) = (None, 0.0);
    let (mut ms, mut mira, mut vistas, mut filas) = (vec![], 0.0, Vec::<(f64, Mat4, Vec<f32>, Intrinsics)>::new(), vec![]);
    let mut a_cierre = cierre::Ajustes { lento: num("lento", 1.0) as f64, ..Default::default() };
    a_cierre.hilos = num("hilos", 2.0) as usize;
    a_cierre.cierra = num("cierra", 1.0) > 0.0;
    let mut ci = Cierre::nuevo(a_cierre);
    let mut n = 0;
    let mut areas = 0.0;
    let (mut firmes, mut areas_firmes) = (Vec::<(f32, bool)>::new(), 0.0);
    let mut miradas: Vec<(Mat4, Foto)> = vec![];
    let mut a_mal = Mat4::IDENTITY;
    // Un salto de ARKit a mitad: 12 cm y 2°. Y un corte: guardar, cargar y seguir desde allí, como «Añadir más datos».
    let (salta, corta, mut hecho) = (num("salta", 1e9) as f64, num("corta", 1e9) as f64, false);
    // Al ritmo del vídeo, con lento=0: lo que cuesta de verdad.
    let (real, reloj) = (num("real", 0.0) > 0.0, std::time::Instant::now());
    let pico = || std::fs::read_to_string("/proc/self/status").ok().and_then(|s| s.lines().find_map(|l| l.strip_prefix("VmHWM:")?.trim().split(' ').next()?.parse::<f32>().ok())).unwrap_or(0.0) / 1024.0;
    let mut t0 = None;
    while let Some(mut f) = l.sigue() {
        let t0 = *t0.get_or_insert(f.t);
        if num("real", 0.0) == 1.0 { std::thread::sleep(std::time::Duration::from_secs_f64((f.t - t0 - reloj.elapsed().as_secs_f64()).max(0.0))) }
        if f.t - t0 > salta { f.m = Mat4::from_rotation_translation(Quat::from_rotation_y(0.035), Vec3::new(0.12, 0.01, 0.0)) * f.m }
        if f.t - t0 > corta && f.t - t0 < corta + 10.0 { continue }
        if f.t - t0 > corta && !hecho {
            hecho = true;
            if modo == "cierre" && num("guarda", 1.0) > 0.0 {
                let r = std::env::temp_dir().join(format!("cierre-{}.bin", std::process::id()));
                ci.termina(&mut vol, &|_| true);
                ci.escala_todo(&mut vol);
                ci.escribe(&r).unwrap();
                println!("  guardado: {} MB", std::fs::metadata(&r).unwrap().len() >> 20);
                if num("guarda", 1.0) != 2.0 { ci = Cierre::lee(&r, ci.a).unwrap() }
                std::fs::remove_file(&r).unwrap();
            } else if modo == "cierre" { ci.termina(&mut vol, &|_| true); ci = Cierre::nuevo(ci.a) }
            if num("mal", 0.0) > 0.0 { a_mal = Mat4::from_translation(Vec3::new(0.06, 0.0, 0.03)) }
        }
        f.m = a_mal * f.m;
        let largo = num("largo", 1.0);
        if largo != 1.0 { f.z.iter_mut().for_each(|z| *z *= largo) }
        // Como LiDARScanSession.motion: lo tomado con movimiento brusco no se funde.
        let firme = match antes {
            Some((t, m)) if f.t - t < 0.35 => {
                let dt = (f.t - t) as f32;
                let (v, w) = (m.w_axis.distance(f.m.w_axis) / dt, Quat::from_mat4(&m).angle_between(Quat::from_mat4(&f.m)) / dt);
                if v > 3.0 { quieto = f.t + 0.5; refina.reset() }
                f.t >= quieto && (objeto || v < 1.0 && w < 1.5)
            }
            _ => { quieto = f.t + if objeto { 0.0 } else { 0.3 }; objeto }
        };
        antes = Some((f.t, f.m));
        // En la app la foto viene siempre; aquí, en uno de cada tres.
        if modo == "cierre" && ci.cuantas().0 == 0 && f.j.is_empty() && num("fotos", 1.0) > 0.0 { continue }
        if !firme && modo != "cierre" { continue }
        n += 1;
        let t0 = std::time::Instant::now();
        let mut d = DepthFrame { depth: &f.z, width: 256, height: 192, stride: 256, confidence: Some((&f.c, 256)), min_confidence: num("conf", 1.0) as u8, intrinsics: f.k, cam_to_world: f.m, color: None };
        let pose = match modo {
            "cierre" => { let g = (!f.j.is_empty() && num("fotos", 1.0) > 0.0).then(|| gris(&f.j));
                let p = ci.fotograma(&mut vol, &d, g.as_ref().map(|g| cierre::Foto { gris: g, w: 640, h: 480, paso: 640, k: f.k.scaled(2.5, 2.5) }), f.t); if da("ve").is_some() { println!("{:.1} {:?} corr {:.3}", f.t, ci.informe, p.w_axis.distance(f.m.w_axis)) } p }
            "arkit" => f.m,
            "refina" => refina.refine(&vol, &d).0,
            _ => panic!("no conozco {modo}"),
        };
        d.cam_to_world = pose;
        if modo != "cierre" { _ = vol.integrate(&d); }
        ms.push(t0.elapsed().as_secs_f32() * 1e3);
        if f.t >= mira && !real {
            mira = f.t + 5.0;
            // ¿Es una vuelta? La mitad de lo que se ve ya se había visto hace más de 20 s, y nada de los 15 últimos.
            let nube: Vec<Vec3> = (0..192 * 256).step_by(797).filter(|i| f.z[*i] > 0.2).map(|i| f.m.transform_point3(f.k.unproject((i % 256) as f32, (i / 256) as f32, f.z[i]))).collect();
            let visto = |lo: f64, hi: f64| nube.iter().filter(|p| vistas.iter().any(|(t, inv, z, k)| (lo..hi).contains(&(f.t - t)) && {
                let q = inv.transform_point3(**p);
                q.z > 0.1 && k.project(q).is_some_and(|(u, v)| u >= 0.0 && v >= 0.0 && u < 256.0 && v < 192.0 && (z[v as usize * 256 + u as usize] - q.z).abs() < 0.3)
            })).count() as f32 / nube.len().max(1) as f32;
            let (hace, poco) = (visto(20.0, 1e9), visto(5.0, 15.0));
            let m = a_la_vista(&extract_mesh(&vol, num("vista", 0.5)), &f, pose);
            let c = capas::mide(&m);
            if da("compara").is_some() && c.dobles > 0.15 {
                let otra = |v: &TsdfVolume, w: f32| { let c = capas::mide(&a_la_vista(&extract_mesh(v, w), &f, pose)); format!("{:.1} % de {:.1} m²", c.dobles * 100.0, c.area) };
                println!("  {:.0}: directo {:.1} de {:.1} (peso 2: {}) | rehecho entero {} (peso 2: {}) | {:?}", f.t, c.dobles * 100.0, c.area, otra(&vol, 2.0), otra(&ci.funde_todo(&vol, false), 0.5), otra(&ci.funde_todo(&vol, false), 2.0), ci.informe);
            }
            {
                // Solo lo ya visto cerca de un segundo.
                let c = capas::mide(&a_la_vista(&extract_mesh(&vol, 2.0), &f, pose));
                if c.area > 0.3 { firmes.push((c.dobles, hace > 0.5)); areas_firmes += c.area }
            }
            if c.area > 0.3 { areas += c.area; filas.push((f.t, c.dobles, hace, poco)); miradas.push((pose, f.clone())) }
        }
        if !real && vistas.last().is_none_or(|v| f.t - v.0 > 1.0) { vistas.push((f.t, f.m.inverse(), f.z.clone(), f.k)) }
    }
    let mut picos = (pico(), 0.0);
    if modo == "cierre" {
        let t0 = std::time::Instant::now();
        ci.termina(&mut vol, &|_| true);
        let tf = t0.elapsed().as_secs_f32();
        picos.1 = pico();
        // Dónde quedan otras fotos (las del láser): por línea, hora y pose de ARKit; sale la corregida. Sin escalar, como la malla.
        if let Some(r) = da("poses") {
            let t = std::fs::read_to_string(&r).unwrap();
            let l: Vec<String> = t.lines().map(|l| {
                let x: Vec<f64> = l.split_whitespace().map(|x| x.parse().unwrap()).collect();
                let m = Mat4::from_cols_array(&std::array::from_fn(|i| x[1 + i] as f32));
                format!("{} {}", x[0], ci.corregida(m, x[0]).to_cols_array().map(|v| v.to_string()).join(" "))
            }).collect();
            std::fs::write(format!("{r}.sale"), l.join("\n")).unwrap();
        }
        println!("  juicios: {}", ci.juicios.iter().map(|j| format!("{:.0}:{:.1}/{:.1}{}", j.0, j.1, j.2, if j.3 { "" } else { "NO" })).collect::<Vec<_>>().join(" "));
        println!("  recoge, prepara, sitúa, guarda, contrasta, funde (ms): {}", ci.reloj());
        println!("  {:?} claves y mapas, {} MB, {:?}; terminar {tf:.1} s; escala {:.3?}; aparte {:.1?} s", ci.cuantas(), ci.bytes() >> 20, ci.informe, ci.escala_clara(), ci.tardado);
    }
    if modo == "cierre" && da("prueba").is_some() {
        for (q, a) in [("arkit", true), ("corregido", false)] {
            let v = ci.funde_todo(&vol, a);
            let c: Vec<String> = [1.0, 2.0, 4.0].iter().map(|w| { let c = capas::mide(&escaner_core::edit::remove_loose_parts(&extract_mesh(&v, *w), 0.0, 200).0); format!("{:.1} % de {:.0} m²", c.dobles * 100.0, c.area) }).collect();
            println!("   {q}: {}", c.join(" | "));
        }
    }
    let media = |v: Vec<f32>| v.iter().sum::<f32>() / v.len().max(1) as f32 * 100.0;
    // Lo mismo que se miró, en la malla ya terminada: lo que no baja de ahí es de la escena (cajones, libros) o no se sabe corregir.
    let toda = extract_mesh(&vol, num("vista", 0.5));
    let suelo: Vec<f32> = miradas.iter().map(|(p, f)| capas::mide(&a_la_vista(&toda, f, if modo == "cierre" { ci.corregida(f.m, f.t) } else { *p })).dobles).collect();
    if let Some(d) = da("trozo") {
        // El último sitio mirado: malla en los ejes de la cámara.
        let (p, f) = miradas.last().unwrap();
        if modo == "cierre" {
            let q = |v: &TsdfVolume| capas::mide(&a_la_vista(&extract_mesh(v, 0.5), f, ci.corregida(f.m, f.t))).dobles * 100.0;
            println!("  último sitio: volumen {:.1} %, rehecho entero {:.1} %, con ARKit {:.1} %", q(&vol), q(&ci.funde_todo(&vol, false)), capas::mide(&a_la_vista(&extract_mesh(&ci.funde_todo(&vol, true), 0.5), f, f.m)).dobles * 100.0);
        }
        let mut m = a_la_vista(&toda, f, if modo == "cierre" { ci.corregida(f.m, f.t) } else { *p });
        let inv = if modo == "cierre" { ci.corregida(f.m, f.t) } else { *p }.inverse();
        m.positions.iter_mut().for_each(|q| *q = inv.transform_point3(Vec3::from(*q)).to_array());
        (m.normals, m.colors) = (vec![[0.0; 3]; m.positions.len()], vec![[180; 3]; m.positions.len()]);
        m.write_ply(std::path::Path::new(&d)).unwrap();
        std::fs::write(format!("{d}.jpg"), &f.j).unwrap();
    }
    println!("{} {modo} firme, visto ya cerca de un segundo: a la vista {:.1} %, al volver {:.1} %, la peor {:.0} %, mirado {:.1} m²", std::path::Path::new(&a[1]).file_stem().unwrap().to_string_lossy(), media(firmes.iter().map(|f| f.0).collect()),
        media(firmes.iter().filter(|f| f.1).map(|f| f.0).collect()), firmes.iter().map(|f| f.0).fold(0.0, f32::max) * 100.0, areas_firmes / firmes.len().max(1) as f32);
    if da("filas").is_some() { println!("  suelo {}", suelo.iter().zip(&filas).map(|(s, f)| format!("{:.0}:{:.0}/{:.0}", f.0 % 1e4, f.1 * 100.0, s * 100.0)).collect::<Vec<_>>().join(" ")) }
    let m = extract_mesh(&vol, num("peso", 1.0));
    let m = escaner_core::edit::remove_loose_parts(&m, 0.0, 200).0;
    let c = capas::mide(&m);
    if let Some(s) = da("malla") { m.write_ply(std::path::Path::new(&s)).unwrap() }
    let vuelve: Vec<f32> = filas.iter().filter(|f| f.2 > 0.5).map(|f| f.1).collect();
    if da("filas").is_some() { filas.iter().for_each(|f| println!("  {:.0} {:.1} % visto hace {:.2} poco {:.2}", f.0, f.1 * 100.0, f.2, f.3)) }
    if real { println!("  pico {:.0} MB escaneando, {:.0} al terminar; volumen {} MB; el fotograma más lento, {:.0} ms", picos.0, picos.1, vol.memory_bytes() >> 20, ms.iter().copied().fold(0.0, f32::max)) }
    ms.sort_by(f32::total_cmp);
    println!("{} {modo}: mirado {:.1} m² | final {:.1} % de {:.0} m², rugosidad {:.1} mm | a la vista {:.1} % (terminado, {:.1}), al volver {:.1} % ({}), la peor {:.0} % | {n} fotogramas, {:.1} ms ({:.0} el 5 % peor)",
        std::path::Path::new(&a[1]).file_stem().unwrap().to_string_lossy(), areas / filas.len() as f32, c.dobles * 100.0, c.area, c.rugosidad * 1000.0, media(filas.iter().map(|f| f.1).collect()), media(suelo), media(vuelve.clone()), vuelve.len(), filas.iter().map(|f| f.1).fold(0.0, f32::max) * 100.0, ms[ms.len() / 2], ms[ms.len() * 95 / 100]);
}
