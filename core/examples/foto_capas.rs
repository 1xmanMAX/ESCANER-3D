//! cargo run --release --example foto_capas -- <dataset> <escaneo.ply|-> <salida/> [lado=1024] [central=-1] [margen=0.15] [fondo=0] [partes=0] [mira=3,5,9] [hoy=<dataset sin esas fotos>]
//! Hace la foto 3D y la pinta como la app: `giro_±N.png` girando alrededor del sujeto, y `foto_N.png` desde cada foto de `mira`, que no se usa al hacerla.
use escaner_core::{foto_capas::*, mesh::Mesh};
use glam::{Mat4, Quat};
use std::path::Path;

fn png(p: &Path, w: usize, h: usize, v: &[[f32; 4]]) {
    let mut e = png::Encoder::new(std::fs::File::create(p).unwrap(), w as u32, h as u32);
    e.set_color(png::ColorType::Rgba);
    e.write_header().unwrap().write_image_data(&v.iter().flat_map(|c| [c[0] as u8, c[1] as u8, c[2] as u8, (c[3] * 255.0) as u8]).collect::<Vec<_>>()).unwrap();
}

fn main() {
    let v: Vec<String> = std::env::args().skip(1).collect();
    let (d, s, mut a, mut mira, mut antes) = (Path::new(&v[0]), Path::new(&v[2]), Ajustes { lado: 1024, ..Default::default() }, vec![], None);
    for x in &v[3..] {
        let (c, n) = x.split_once('=').unwrap();
        match c { "lado" => a.lado = n.parse().unwrap(), "central" => a.central = n.parse().ok(), "partes" => a.partes = n == "1", "fondo" => a.fondo = n.parse().unwrap(), "margen" => a.margen = n.parse().unwrap(), "hoy" => antes = Some(n.to_string()), "mira" => mira = n.split(',').map(|n| n.parse::<usize>().unwrap()).collect(), _ => panic!("{c}") }
    }
    let m = (v[1] != "-").then(|| { let mut m = Mesh::read_ply(&v[1]).unwrap(); m.recompute_normals(); m });
    let t = std::time::Instant::now();
    let f = de_dataset(d, m.as_ref(), &a, &mira, &|_| true).unwrap().unwrap();
    println!("foto {} de {}x{} · {:.1} s · de otras fotos {:.0} % · casan {} · giro {:.1}° · triángulos {:?}", f.central, f.w, f.h, t.elapsed().as_secs_f32(), 100.0 * f.visto, f.casan, f.giro.to_degrees(), f.capas.iter().map(|c| c.ix.len() / 3).collect::<Vec<_>>());
    escribe(&f, s).unwrap();
    empaqueta(s, &s.join("foto.foto3d")).unwrap();
    println!("archivo {:.2} MB", std::fs::metadata(s.join("foto.foto3d")).unwrap().len() as f32 / 1e6);
    for c in &f.capas { png(&s.join(format!("capa_{}.png", c.nombre.split('.').next().unwrap())), c.w, c.h, &c.rgba.chunks_exact(4).map(|c| [c[0] as f32, c[1] as f32, c[2] as f32, c[3] as f32 / 255.0]).collect::<Vec<_>>()) }
    let arriba = f.cam_a_mundo.transform_vector3(-glam::Vec3::Y);
    let gira = |g: i32| Mat4::from_translation(f.sujeto) * Mat4::from_quat(Quat::from_axis_angle(arriba, (g as f32).to_radians())) * Mat4::from_translation(-f.sujeto) * f.cam_a_mundo;
    for g in [-20i32, -10, -5, 0, 5, 10, 20] {
        png(&s.join(format!("giro_{g:+}.png")), f.w, f.h, &pinta(&f, f.k, gira(g), f.w, f.h));
    }
    let fotos = escaner_core::colmap::read_photos(d).unwrap();
    let vistas: Vec<_> = mira.iter().map(|&i| (fotos[i].cam_to_world, fotos[i].intrinsics.scaled(f.w as f32 / fotos[i].width as f32, f.h as f32 / fotos[i].height as f32))).collect();
    mira.iter().zip(&vistas).for_each(|(i, (p, k))| png(&s.join(format!("foto_{i}.png")), f.w, f.h, &pinta(&f, *k, *p, f.w, f.h)));
    if let (Some(h), Some(m)) = (antes, &m) {
        let giros = [-10i32, 0, 10];
        let todas: Vec<_> = vistas.iter().copied().chain(giros.iter().map(|g| (gira(*g), f.k))).collect();
        let nombres = mira.iter().map(|i| format!("foto_{i}")).chain(giros.iter().map(|g| format!("giro_{g:+}")));
        for (n, v) in nombres.zip(hoy(Path::new(&h), m, &s.join("hoy"), &f, &todas)) { png(&s.join(format!("hoy_{n}.png")), f.w, f.h, &v) }
    }
}

/// Lo de antes, `esc_foto3d`: malla recortada delante de un mural. A la malla se le ponen las fotos directamente, la más centrada que ve cada punto: mejor que el
/// atlas de la app. `d` no lleva las fotos con las que se compara.
fn hoy(d: &Path, m: &Mesh, tmp: &Path, de: &Foto, vistas: &[(glam::Mat4, escaner_core::camera::Intrinsics)]) -> Vec<Vec<[f32; 4]>> {
    use glam::Vec3;
    let delante = escaner_core::panorama::foto3d(d, m, tmp, 2048, &|_| true).unwrap().unwrap();
    let j = std::fs::read_to_string(tmp.join("foto3d.json")).unwrap();
    let lee = |c: &str| -> Vec<f32> { let t = &j[j.find(&format!("\"{c}\"")).unwrap()..]; let a = t.find('[').unwrap(); t[a + 1..a + t[a..].find(']').unwrap()].split(',').map(|n| n.trim().parse().unwrap()).collect() };
    let (ojo, lon, lat) = (Vec3::from_slice(&lee("ojo")), lee("lon"), lee("lat"));
    let b = std::fs::read(tmp.join("mural.prof")).unwrap();
    let u = |i: usize| u32::from_le_bytes(b[4 * i..4 * i + 4].try_into().unwrap()) as usize;
    let (pw, ph) = (u(0), u(1));
    let z = |x: usize, y: usize| f32::from_le_bytes(b[8 + 4 * (y * pw + x)..12 + 4 * (y * pw + x)].try_into().unwrap());
    let img = escaner_core::textura::lee_jpeg(&tmp.join("mural.jpg")).unwrap();
    let mut c = Capa { w: img.w, h: img.h, rgba: img.rgb.chunks_exact(3).flat_map(|c| [c[0], c[1], c[2], 255]).collect(), ..Default::default() };
    for y in 0..ph { for x in 0..pw {
        let (u, v) = ((x as f32 + 0.5) / pw as f32, (y as f32 + 0.5) / ph as f32);
        let (o, a) = (lon[0] + (lon[1] - lon[0]) * u, lat[1] + (lat[0] - lat[1]) * v);
        c.pos.push((ojo + Vec3::new(a.cos() * o.sin(), a.sin(), -a.cos() * o.cos()) * z(x, y)).to_array());
        c.uv.push([u, v]);
        if x + 1 < pw && y + 1 < ph { let i = (y * pw + x) as u32; let p = pw as u32; c.ix.extend([i, i + p, i + 1, i + 1, i + p, i + p + 1]) }
    } }
    let mural = Foto { capas: vec![c], ..*de };
    let mut fotos = escaner_core::colmap::read_photos(d).unwrap();
    let o = de.cam_a_mundo.w_axis.truncate();
    fotos.sort_by(|a, b| a.cam_to_world.w_axis.truncate().distance(o).total_cmp(&b.cam_to_world.w_axis.truncate().distance(o)));
    let ve = |k, p: Mat4, w, h| profundidad(&delante, k, p, w, h);
    let tex: Vec<_> = fotos.iter().take(16).map(|f| { let i = escaner_core::textura::lee_jpeg(&d.join("images").join(&f.name)).unwrap(); let k = f.intrinsics.scaled(i.w as f32 / f.width as f32, i.h as f32 / f.height as f32); (ve(k, f.cam_to_world, i.w, i.h), i, k, f.cam_to_world.inverse()) }).collect();
    vistas.iter().map(|(p, k)| {
        let mut o = pinta(&mural, *k, *p, de.w, de.h);
        for (i, z) in ve(*k, *p, de.w, de.h).into_iter().enumerate().filter(|z| z.1 > 0.0) {
            let x = p.transform_point3(k.unproject((i % de.w) as f32 + 0.5, (i / de.w) as f32 + 0.5, z));
            for (zt, im, kt, inv) in &tex {
                let q = inv.transform_point3(x);
                let Some((u, v)) = kt.project(q).filter(|(u, v)| *u >= 0.0 && *v >= 0.0 && *u < im.w as f32 && *v < im.h as f32) else { continue };
                let t = v as usize * im.w + u as usize;
                if zt[t] < q.z - 0.015 { continue }
                o[i] = [im.rgb[3 * t] as f32, im.rgb[3 * t + 1] as f32, im.rgb[3 * t + 2] as f32, 1.0];
                break;
            }
        }
        o
    }).collect()
}
