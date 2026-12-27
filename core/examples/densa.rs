//! cargo run --release --features densa --example densa -- <dataset> <salida> [lado=1008] [fotos=5,20] [clave=valor …]
//! `mide=1`: además `q_NNN.u8` (quién ha puesto cada píxel contrastado: 1 las fotos, 2 plano liso, 3 guía) y `g_NNN.f32` (la malla final vista desde la foto), para paredes.py.
//! Escribe la malla y, de cada foto, `z_NNN.f32` (profundidad contrastada), `b_NNN.f32` (sin contrastar) y `m_NNN.bin` (Mapa::escribe). `lee=1` repite solo la fusión.
use escaner_core::densa::{Ajustes, Mapa, contrasta_en_caja, corrige_poses, funde_y_dice, gpu::Gpu, lee_fotos, lee_guias, profundidades};
use std::{io::Write, path::Path, time::Instant};

fn main() {
    let v: Vec<String> = std::env::args().skip(1).collect();
    let (mut a, mut cuales, mut guia, mut lee, mut por) = (Ajustes::default(), vec![], None, false, false);
    let (mut mide, mut escala) = (false, 1.0f32);
    let (mut canto, mut zetas, mut cc, mut saca) = (false, false, escaner_core::densa::cantos::Cantos::default(), v[1].clone());
    for x in &v[2..] {
        let (c, n) = x.split_once('=').expect("clave=valor");
        let f = || n.parse::<f32>().unwrap();
        match c {
            "lado" => a.lado = f() as usize,
            "fotos" => cuales = n.split(',').map(|n| n.parse().unwrap()).collect(),
            "vecinas" => a.vecinas = f() as usize,
            "mejores" => a.mejores = f() as usize,
            "v0" => a.vueltas.0 = f() as u32,
            "v1" => a.vueltas.1 = f() as u32,
            "geo" => a.geometricas = f() as usize,
            "pgeo" => a.peso_geo = f(),
            // 0 = la fusión de antes del 27-12 (con piel=0).
            "nuevo" => a.si_mandan = (f() > 0.0).then_some(escaner_core::densa::Fusion::OBJETO),
            "dudoso" => a.dudoso = f(),
            "repite" => a.repite = f() as u8,
            "piel" => a.una_piel = f(),
            "seguir" => a.seguir = f(),
            "escalones" => a.escalones = f(),
            "distancia" => a.por_distancia = f() > 0.0,
            "zonas" => a.por_zonas = f() > 0.0,
            "falta" => a.falta = f(),
            "pprevio" => a.peso_previo = f(),
            "pliso" => a.peso_liso = f(),
            "previo" => a.previo = f(),
            "textura" => a.textura = f(),
            "escala" => escala = f(),
            "juntas" => a.juntas = f() > 0.0,
            "vguia" => a.vecinas_guia = f() > 0.0,
            "tapadas" => a.tapadas = f() > 0.0,
            "largo" => a.largo = f() > 0.0,
            "encaja" => a.encaja_guia = f() > 0.0,
            "menor" => a.menor = f() as usize,
            "lejos" => a.lejos = f(),
            "cmax" => a.coste_max = f(),
            "acuerdo" => a.acuerdo = f() as usize,
            "margen" => a.margen = f(),
            "caja" => { let q: Vec<f32> = n.split(',').map(|n| n.parse().unwrap()).collect(); a.caja = Some((glam::Vec3::from_slice(&q), glam::Vec3::from_slice(&q[3..]))) }
            // También con barras: las comas separan opciones en densa_reales.py.
            "pesos" => a.pesos = std::array::from_fn(|i| n.split([',', '/']).nth(i).unwrap().parse().unwrap()),
            "pmin" => a.peso_min = f(),
            "focal" => a.ajusta_focal = f() > 0.0,
            "poses" => a.ajusta_poses = f() > 0.0,
            "ia" => por = true,
            "lee" => lee = true,
            "guia" => guia = Some(escaner_core::mesh::Mesh::read_ply(n).unwrap()),
            "mandan" => a.mandan = f(), "relleno" => a.rellena = f() > 0.0,
            "banda" => a.banda = f(),
            "voxel" => a.voxel = f(),
            "desvio" => a.desvio = f(),
            "canto" => canto = f() > 0.0,
            "zetas" => zetas = f() > 0.0,
            "cr" => cc.radio = f() as i32,
            "cv" => cc.vueltas = f() as usize,
            "cg" => cc.gris = f(),
            "cs" => cc.salto = f(),
            "cm" => cc.ventaja = f(),
            "saca" => saca = n.to_string(),
            "mide" => mide = f() > 0.0,
            "huecos" => a.huecos = f(),
            _ => panic!("{c}"),
        }
    }
    let (t, sal) = (Instant::now(), Path::new(&v[1]));
    std::fs::create_dir_all(sal).unwrap();
    let mut fotos = lee_fotos(Path::new(&v[0]), a.lado).unwrap();
    // Para probar qué pasa si el LiDAR mide de más: la guía, agrandada desde el centro de las cámaras.
    if let Some(g) = guia.as_mut().filter(|_| escala != 1.0) {
        let c = fotos.iter().map(|f| f.cam_a_mundo.w_axis.truncate()).sum::<glam::Vec3>() / fotos.len() as f32;
        g.positions.iter_mut().for_each(|p| *p = (c + (glam::Vec3::from(*p) - c) * escala).to_array());
    }
    let (mut m, vec): (Vec<Mapa>, Vec<Vec<usize>>) = if lee {
        (0..fotos.len()).map(|i| {
            let v: Vec<f32> = bytemuck::pod_collect_to_vec(&std::fs::read(sal.join(format!("v_{i:03}.f32"))).unwrap());
            (Mapa::lee(&std::fs::read(sal.join(format!("m_{i:03}.bin"))).unwrap()), v.iter().map(|v| *v as usize).collect::<Vec<_>>())
        }).unzip()
    } else {
        let gpu = Gpu::nueva().unwrap();
        println!("{}, {} fotos de {}×{}, {:.1} s en leer", gpu.nombre, fotos.len(), fotos[0].w, fotos[0].h, t.elapsed().as_secs_f32());
        let n = fotos.len();
        profundidades(&gpu, &mut fotos, guia.as_ref(), &if por { lee_guias(Path::new(&v[0]), n).unwrap() } else { vec![] }, &cuales, &a, &|x| { let _ = std::fs::write(sal.join("avance"), format!("{:.1} % a {:.0} s\n", 100.0 * x, t.elapsed().as_secs_f32())); true }).unwrap()
    };
    if lee && let Ok(b) = std::fs::read(sal.join("poses.f32")) {
        // Las poses con las que se midió.
        assert_eq!(b.len(), fotos.len() * 64, "poses.f32 está incompleto: hay que volver a medir");
        let p: Vec<f32> = bytemuck::pod_collect_to_vec(&b);
        fotos.iter_mut().zip(p.chunks_exact(16)).for_each(|(f, p)| f.cam_a_mundo = glam::Mat4::from_cols_slice(p).transpose());
    }
    if lee && a.ajusta_poses {
        println!("{:?}, {:.1} s", corrige_poses(&mut fotos, &m, &vec, &a), t.elapsed().as_secs_f32());
    }
    if !lee {
        // Con `lee` no se tocan: puede haber varios a la vez sobre la misma carpeta, y son las poses con las que se midió.
        let p: Vec<f32> = fotos.iter().flat_map(|f| f.cam_a_mundo.transpose().to_cols_array()).collect();
        std::fs::write(sal.join("poses.f32"), bytemuck::cast_slice(&p)).unwrap();
    }
    println!("medido en {:.1} s; vecinas de la 0: {:?}", t.elapsed().as_secs_f32(), vec[0]);
    if canto {
        let t = Instant::now();
        let n: usize = m.iter_mut().zip(&fotos).map(|(m, f)| escaner_core::densa::cantos::afila(m, &f.gris, &f.k, &a, &cc)).sum();
        println!("cantos: {} píxeles por foto, {:.2} s por foto", n / fotos.len(), t.elapsed().as_secs_f32() / fotos.len() as f32);
    }
    let sal = Path::new(&saca);
    std::fs::create_dir_all(sal).unwrap();
    if cuales.is_empty() {
        let (malla, miden) = funde_y_dice(&fotos, &m, &vec, guia.as_ref(), &a, &|_| true).unwrap();
        malla.write_ply(&sal.join("malla.ply")).unwrap();
        println!("las fotos miden {miden:.2} de la guía");
        println!("fundido en {:.1} s: {} triángulos", t.elapsed().as_secs_f32(), malla.indices.len() / 3);
        if mide {
            for (i, f) in fotos.iter().enumerate() {
                let z = escaner_core::densa::mira_malla(&malla, f, m[i].w, m[i].h);
                std::fs::write(sal.join(format!("g_{i:03}.f32")), bytemuck::cast_slice(&z)).unwrap();
                let q: Vec<u8> = contrasta_en_caja(&fotos, &m, &vec, i, &a).iter().enumerate().map(|(p, z)| if z.1 as usize >= a.acuerdo.min(if m[i].de(p) == 3 { 2 } else { 9 }) { m[i].de(p) } else { 0 }).collect();
                std::fs::write(sal.join(format!("q_{i:03}.u8")), q).unwrap();
            }
        }
    }
    let guarda = |n: String, z: &[f32]| std::fs::File::create(sal.join(n)).unwrap().write_all(bytemuck::cast_slice(z)).unwrap();
    for i in 0..m.len() {
        if cuales.is_empty() || cuales.contains(&i) {
            if lee && !zetas { continue }
            let n = m[i].w * m[i].h;
            guarda(format!("z_{i:03}.f32"), &contrasta_en_caja(&fotos, &m, &vec, i, &a).iter().map(|z| if z.1 as usize >= 2 { z.0 } else { 0.0 }).collect::<Vec<_>>());
            if lee { continue }
            guarda(format!("v_{i:03}.f32"), &vec[i].iter().map(|v| *v as f32).collect::<Vec<_>>());
            guarda(format!("b_{i:03}.f32"), &(0..n).map(|p| m[i].z(p)).collect::<Vec<_>>());
            std::fs::write(sal.join(format!("m_{i:03}.bin")), m[i].escribe()).unwrap();
        }
    }
}
