//! cargo run --release --example limpieza -- <malla.ply> <salida/> [dataset] — aplana y aligera como la app, propone lo que sobra (trozos.ply, en naranja) y
//! lo quita. Con un dataset, pone las fotos a la malla, y mide cuánto tarda y ocupa pasar la edición al .esc3d.
use escaner_core::{limpieza, mesh::Mesh, planos, simplificar, textura};
use std::{path::Path, time::Instant};

fn main() {
    let v: Vec<String> = std::env::args().skip(1).collect();
    let s = Path::new(&v[1]);
    std::fs::create_dir_all(s).unwrap();
    let mut m = Mesh::read_ply(&v[0]).unwrap();
    m.recompute_normals();
    let t = Instant::now();
    if m.indices.len() > 3_000_000 || v.len() > 2 {
        planos::aplanar(&mut m, planos::ParamsPlanos { tolerancia: 0.006, ..Default::default() });
        m = simplificar::simplificar(&m, simplificar::ParamsLigera { error_max: 0.001, color_max: -1.0, ..Default::default() });
        m.recompute_normals();
        m.write_ply(s.join("ligera.ply")).unwrap();
        println!("aplanar y aligerar: {} triángulos en {:.1} s", m.indices.len() / 3, t.elapsed().as_secs_f32());
    }
    let t = Instant::now();
    let (n, q) = limpieza::sobrantes(&m, None);
    println!("{} trozos en {:.1} s", q.len(), t.elapsed().as_secs_f32());
    for (i, q) in q.iter().enumerate().filter(|q| q.0 < 12 || q.1.motivo == limpieza::LEJOS) {
        println!("  {} motivo {} seguro {:.2} área {:.3} m² distancia {:.2} lejos {:.2} centro {:.2?} triángulos {}", i + 1, q.motivo, q.seguro, q.area, q.distancia, q.lejos, q.centro, q.triangulos);
    }
    // Un color por seguridad: rojo desde 0,5; amarillo, dudoso.
    let mut c = Mesh::default();
    for (t, n) in m.indices.chunks_exact(3).zip(&n) {
        let k = c.positions.len() as u32;
        for &i in t {
            c.positions.push(m.positions[i as usize]);
            let g = m.colors.get(i as usize).copied().unwrap_or([150; 3]);
            c.colors.push(if *n == 0 { g } else if q[*n as usize - 1].seguro >= 0.5 { [255, 60, 0] } else { [255, 220, 0] });
        }
        c.indices.extend([k, k + 1, k + 2]);
    }
    c.recompute_normals();
    c.write_ply(s.join("trozos.ply")).unwrap();
    let marcas: Vec<u8> = n.iter().map(|n| (*n > 0 && q[*n as usize - 1].seguro >= 0.5) as u8).collect();
    println!("quita {} de {} triángulos", marcas.iter().filter(|m| **m > 0).count(), marcas.len());
    let queda = limpieza::quita(&m, &marcas);
    queda.write_ply(s.join("queda.ply")).unwrap();
    if let Some(d) = v.get(2) {
        let (e, r) = (s.join("modelo.esc3d"), s.join("recortado.esc3d"));
        if !e.is_file() {
            let t = Instant::now();
            textura::exporta(Path::new(d), &m, &Default::default(), 85, &[&e], &|_| true).unwrap();
            println!("fotos: {:.0} s", t.elapsed().as_secs_f32());
        }
        let mb = |p: &Path| std::fs::metadata(p).unwrap().len() as f32 / 1e6;
        // Además de lo que sobra, media sala: para ver la imagen encogerse.
        let x = { let mut x: Vec<f32> = m.positions.iter().map(|p| p[0]).collect(); x.sort_by(f32::total_cmp); x[x.len() / 2] };
        let media = limpieza::quita(&m, &m.indices.chunks_exact(3).map(|t| (m.positions[t[0] as usize][0] > x) as u8).collect::<Vec<_>>());
        for (nombre, q) in [("todo", &m), ("sin lo que sobra", &queda), ("media sala", &media)] {
            let t = Instant::now();
            let n = limpieza::recorta_esc3d(&e, q, 0.0, &r).unwrap();
            println!("{nombre}: quita {n}; {:.2} → {:.2} MB en {:.1} s", mb(&e), mb(&r), t.elapsed().as_secs_f32());
            if nombre == "media sala" { escaner_core::glb::MallaTexturizada::lee_esc3d(&std::fs::read(&r).unwrap()).map(|(m, j)| m.escribe(s.join("media.glb"), &j).unwrap()).unwrap(); }
        }
    }
}
