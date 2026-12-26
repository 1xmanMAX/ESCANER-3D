//! Recorrido 360 o foto 3D desde un dataset y una malla: `panorama <dataset> <malla.ply> <salida> recorrido|foto3d [ancho] [paso]`.
//! Si la malla no existe, la hace con `dataset/lidar/<foto>.lidar` («Guardar LiDAR para entrenar»).
use escaner_core::{mesh::Mesh, panorama};
use std::path::Path;

fn main() {
    let a: Vec<String> = std::env::args().skip(1).collect();
    if a.len() < 4 {
        return eprintln!("panorama <dataset> <malla.ply> <salida> recorrido|foto3d [ancho] [paso]");
    }
    if !Path::new(&a[1]).exists() {
        funde(Path::new(&a[0])).write_ply(&a[1]).unwrap();
    }
    let m = Mesh::read_ply(&a[1]).expect("malla");
    let ancho = a.get(4).map_or(4096, |x| x.parse().unwrap());
    let t = std::time::Instant::now();
    if a[3] == "foto3d" {
        let d = panorama::foto3d(Path::new(&a[0]), &m, Path::new(&a[2]), ancho, &|_| true).unwrap().unwrap();
        d.write_ply(Path::new(&a[2]).join("delante.ply")).unwrap();
        for (i, x) in [-0.9f32, 0.0, 0.9].iter().enumerate() { vista(Path::new(&a[2]), &d, *x, i) }
        println!("delante: {} triángulos; {}", d.triangle_count(), std::fs::read_to_string(Path::new(&a[2]).join("foto3d.json")).unwrap());
    } else {
        println!("{:?}", panorama::recorrido(Path::new(&a[0]), &m, Path::new(&a[2]), a.get(5).map_or(1.0, |x| x.parse().unwrap()), ancho, &|_| true).unwrap());
    }
    println!("{:.1} s", t.elapsed().as_secs_f32());
}

/// Como la app en un espacio: vóxel de 1 cm y hasta 4 m.
fn funde(d: &Path) -> Mesh {
    use escaner_core::tsdf::{DepthFrame, TsdfParams, TsdfVolume};
    let mut v = TsdfVolume::new(TsdfParams { voxel_size: 0.01, truncation: 0.04, min_depth: 0.15, max_depth: 4.0, ..Default::default() });
    let mut n = 0;
    for f in escaner_core::colmap::read_photos(d).unwrap() {
        let Ok(b) = std::fs::read(d.join("lidar").join(f.name.clone() + ".lidar")) else { continue };
        // De pie o tumbado: el lado mayor es de 256.
        let (w, h) = if f.width > f.height { (256, 192) } else { (192, 256) };
        let z: Vec<f32> = b[..w * h * 4].chunks_exact(4).map(|c| f32::from_le_bytes(c.try_into().unwrap())).collect();
        let k = f.intrinsics.scaled(w as f32 / f.width as f32, h as f32 / f.height as f32);
        v.integrate(&DepthFrame { depth: &z, width: w, height: h, stride: w, confidence: Some((&b[w * h * 4..], w)), min_confidence: 1, intrinsics: k, cam_to_world: f.cam_to_world, color: None });
        n += 1;
    }
    let mut m = escaner_core::surface_nets::extract_mesh(&v, 1.0);
    m.taubin_smooth(3, 0.5, -0.53);
    println!("malla de {n} fotos: {} triángulos", m.triangle_count());
    m
}

/// Lo que enseñaría la app desde un ángulo (−1 a 1): el mural como malla y la figura, sombreada, encima.
fn vista(d: &Path, figura: &Mesh, x: f32, n: usize) {
    use glam::{Mat4, Vec2, Vec3};
    let j = std::fs::read_to_string(d.join("foto3d.json")).unwrap();
    let nums = |k: &str| -> Vec<f32> { let i = j.find(&format!("\"{k}\":")).unwrap() + k.len() + 3; j[i..].trim_start_matches('[').split([',', ']', '}']).map_while(|x| x.trim().parse().ok()).collect() };
    let v3 = |k: &str| Vec3::from_slice(&nums(k)[..3]);
    let (sujeto, ojo, giro, lon, lat, campo) = (v3("sujeto"), v3("ojo"), nums("giro"), nums("lon"), nums("lat"), nums("campo")[0]);
    let zona = panorama::Zona { lon: (lon[0], lon[1]), lat: (lat[0], lat[1]) };
    let (l, b) = panorama::angulos(ojo - sujeto);
    let c = sujeto + Vec3::new((l + 0.9 * x * giro[if x < 0.0 { 0 } else { 1 }]).sin() * b.cos(), b.sin(), -(l + 0.9 * x * giro[if x < 0.0 { 0 } else { 1 }]).cos() * b.cos()) * (ojo - sujeto).length();
    let (w, h) = (600usize, 800usize);
    let f = h as f32 / 2.0 / (campo / 2.0).tan();
    let m = Mat4::look_at_rh(c, sujeto, Vec3::Y);
    let img = escaner_core::textura::lee_jpeg(&d.join("mural.jpg")).unwrap();
    let raw = std::fs::read(d.join("mural.prof")).unwrap();
    let (pw, ph) = (u32::from_le_bytes(raw[..4].try_into().unwrap()) as usize, u32::from_le_bytes(raw[4..8].try_into().unwrap()) as usize);
    let prof: Vec<f32> = raw[8..].chunks_exact(4).map(|c| f32::from_le_bytes(c.try_into().unwrap())).collect();
    let mut o = vec![0u8; w * h * 3];
    let mut z = vec![f32::INFINITY; w * h];
    let mut tri = |p: [Vec3; 3], color: &dyn Fn(Vec3) -> [u8; 3]| {
        let q = p.map(|p| m.transform_point3(p));
        if q.iter().any(|q| q.z > -0.05) { return }
        let s = q.map(|q| Vec2::new(w as f32 / 2.0 + f * q.x / -q.z, h as f32 / 2.0 - f * q.y / -q.z));
        let inv = Vec3::new(-1.0 / q[0].z, -1.0 / q[1].z, -1.0 / q[2].z);
        escaner_core::atlas::rasteriza(s, w, h, 0.01, |x, y, b| {
            let d = 1.0 / b.dot(inv);
            if d < z[y * w + x] { z[y * w + x] = d; o[(y * w + x) * 3..][..3].copy_from_slice(&color(b * inv * d)) }
        });
    };
    let (nx, ny) = (192usize, 192 * ph / pw);
    let en = |i: usize, j: usize| { let (u, v) = (i as f32 / nx as f32, j as f32 / ny as f32); (ojo + zona.direccion(u, v) * prof[((v * ph as f32) as usize).min(ph - 1) * pw + ((u * pw as f32) as usize).min(pw - 1)], Vec2::new(u, v)) };
    for j in 0..ny { for i in 0..nx { for t in [[(i, j), (i, j + 1), (i + 1, j)], [(i + 1, j), (i, j + 1), (i + 1, j + 1)]] {
        let v = t.map(|(i, j)| en(i, j));
        tri(v.map(|v| v.0), &|b| { let u = v[0].1 * b.x + v[1].1 * b.y + v[2].1 * b.z; let k = (((u.y * img.h as f32) as usize).min(img.h - 1) * img.w + ((u.x * img.w as f32) as usize).min(img.w - 1)) * 3; [img.rgb[k], img.rgb[k + 1], img.rgb[k + 2]] });
    } } }
    drop(tri);
    // La figura siempre delante del mural.
    z.fill(f32::INFINITY);
    for t in figura.indices.chunks_exact(3) {
        let p = [0, 1, 2].map(|i| Vec3::from(figura.positions[t[i] as usize]));
        let luz = (p[1] - p[0]).cross(p[2] - p[0]).normalize_or_zero().dot((c - sujeto).normalize()).abs();
        let q = p.map(|p| m.transform_point3(p));
        if q.iter().any(|q| q.z > -0.05) { continue }
        let s = q.map(|q| Vec2::new(w as f32 / 2.0 + f * q.x / -q.z, h as f32 / 2.0 - f * q.y / -q.z));
        let inv = Vec3::new(-1.0 / q[0].z, -1.0 / q[1].z, -1.0 / q[2].z);
        escaner_core::atlas::rasteriza(s, w, h, 0.01, |x, y, b| {
            let d = 1.0 / b.dot(inv);
            if d < z[y * w + x] { z[y * w + x] = d; o[(y * w + x) * 3..][..3].copy_from_slice(&[(90.0 + 150.0 * luz) as u8, (60.0 + 90.0 * luz) as u8, 50]) }
        });
    }
    image::save_buffer(d.join(format!("vista_{n}.png")), &o, w as u32, h as u32, image::ColorType::Rgb8).unwrap();
}
