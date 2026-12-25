//! Aplanar, simplificar y comprimir: lo plano queda plano, lo curvo no se toca y el error no pasa del límite.

use escaner_core::mesh::Mesh;
use escaner_core::planos::{aplanar, ParamsPlanos};
use escaner_core::simplificar::{simplificar, ParamsLigera};
use escaner_core::tsdf_compacto::{comprimir, descomprimir};
use glam::Vec3;

const E: f32 = 0.005;

/// Rejilla de alturas z = f(x, y) con vértices cada 5 mm.
fn rejilla(w: f32, h: f32, f: impl Fn(f32, f32) -> f32, color: impl Fn(f32, f32) -> u8) -> Mesh {
    let (nx, ny) = ((w / E) as usize + 1, (h / E) as usize + 1);
    let mut m = Mesh::default();
    for i in 0..nx {
        for j in 0..ny {
            let (x, y) = (i as f32 * E - w / 2.0, j as f32 * E - h / 2.0);
            m.positions.push([x, y, f(x, y)]);
            m.colors.push([color(x, y); 3]);
        }
    }
    for i in 0..nx as u32 - 1 {
        for j in 0..ny as u32 - 1 {
            let a = i * ny as u32 + j;
            let b = a + ny as u32;
            m.indices.extend([a, b, a + 1, a + 1, b, b + 1]);
        }
    }
    m.recompute_normals();
    m
}

/// Ondulación como la que deja el LiDAR: suave, de ~2 mm de pico.
fn ruido(x: f32, y: f32) -> f32 {
    0.0008 * ((x * 41.0 + 1.0).sin() * (y * 37.0).cos() + (x * 23.0 - y * 61.0).sin() + 0.5 * (x * 97.0 + y * 71.0).sin())
}

fn gris(_: f32, _: f32) -> u8 {
    200
}

#[test]
fn lo_plano_queda_plano() {
    let mut m = rejilla(0.4, 0.3, |x, y| 0.2 * x + ruido(x, y), gris);
    let p = aplanar(&mut m, ParamsPlanos::default());
    assert_eq!(p.len(), 1);
    let peor = m.positions.iter().map(|q| (p[0].normal.dot(Vec3::from(*q)) - p[0].d).abs()).fold(0.0, f32::max);
    assert!(peor < 2e-5, "{peor}");
    // El plano no se tuerce: menos de 0,3° del verdadero.
    let real = Vec3::new(-0.2, 0.0, 1.0).normalize();
    assert!(p[0].normal.dot(real).abs() > 0.3f32.to_radians().cos());
}

#[test]
fn lo_curvo_no_se_toca() {
    for r in [0.1f32, 0.3, 1.0, 3.0] {
        for esfera in [false, true] {
            let lado = (1.2 * r).min(0.6);
            let m = rejilla(lado, lado, |x, y| (r * r - x * x - if esfera { y * y } else { 0.0 }).sqrt() + ruido(x, y), gris);
            let mut n = m.clone();
            let p = aplanar(&mut n, ParamsPlanos { tolerancia: 0.006, ..Default::default() });
            assert!(p.is_empty(), "r = {r}, esfera = {esfera}: {} planos", p.len());
            assert_eq!(m.positions, n.positions);
        }
    }
}

#[test]
fn un_canto_romo_queda_vivo() {
    // Dos planos a 90° (tejado) con el canto redondeado, como lo deja el TSDF.
    let mut m = rejilla(0.3, 0.3, |x, y| -(x * x + 0.004f32.powi(2)).sqrt() + 0.3 * ruido(x, y), gris);
    let antes = m.positions.iter().map(|p| p[2]).fold(f32::MIN, f32::max);
    assert_eq!(aplanar(&mut m, ParamsPlanos::default()).len(), 2);
    let cima: Vec<f32> = m.positions.iter().filter(|p| p[0].abs() < 1e-3).map(|p| p[2]).collect();
    let media = cima.iter().sum::<f32>() / cima.len() as f32;
    assert!(antes < -0.0025 && media > -0.001, "cima {antes} → {media}");
}

#[test]
fn un_escalon_mayor_que_la_tolerancia_se_conserva() {
    let rampa = |v: f32, borde: f32| ((borde - v.abs()) / 0.01 + 0.5).clamp(0.0, 1.0);
    let mut m = rejilla(0.5, 0.4, |x, y| 0.008 * rampa(x, 0.1) * rampa(y, 0.07) + ruido(x, y), gris);
    aplanar(&mut m, ParamsPlanos::default());
    let media = |f: &dyn Fn(f32, f32) -> bool| {
        let z: Vec<f32> = m.positions.iter().filter(|p| f(p[0], p[1])).map(|p| p[2]).collect();
        z.iter().sum::<f32>() / z.len() as f32
    };
    let alto = media(&|x, y| x.abs() < 0.08 && y.abs() < 0.05) - media(&|x, _| x.abs() > 0.13);
    assert!((alto - 0.008).abs() < 0.0012, "{alto}");
}

/// Separación máxima de los vértices de `a` a la superficie de `b` (fuerza bruta: mallas pequeñas).
fn separacion(a: &Mesh, b: &Mesh) -> f32 {
    let v = |i: u32| Vec3::from(b.positions[i as usize]);
    a.positions.iter().map(|p| {
        let p = Vec3::from(*p);
        b.indices.chunks_exact(3).map(|t| {
            let (a, b, c) = (v(t[0]), v(t[1]), v(t[2]));
            let n = (b - a).cross(c - a);
            let n2 = n.length_squared().max(1e-20);
            let dentro = [(a, b), (b, c), (c, a)].iter().all(|(s, e)| (*e - *s).cross(p - *s).dot(n) >= 0.0);
            if dentro {
                (p - a).dot(n).abs() / n2.sqrt()
            } else {
                [(a, b), (b, c), (c, a)].iter().map(|(s, e)| {
                    let d = *e - *s;
                    p.distance(*s + d * ((p - *s).dot(d) / d.length_squared().max(1e-20)).clamp(0.0, 1.0))
                }).fold(f32::MAX, f32::min)
            }
        }).fold(f32::MAX, f32::min)
    }).fold(0.0, f32::max)
}

#[test]
fn simplificar_respeta_el_error_y_el_contorno() {
    let plano = rejilla(0.6, 0.4, |_, _| 0.0, gris);
    let p = simplificar(&plano, ParamsLigera::default());
    assert!(p.triangle_count() <= 12, "pared: {} triángulos de {}", p.triangle_count(), plano.triangle_count());
    assert!(separacion(&plano, &p) <= 0.0026); // en el borde se admite media arista
    let bola = rejilla(0.3, 0.3, |x, y| (0.25f32.powi(2) - x * x - y * y).sqrt(), gris);
    for err in [0.0005, 0.002] {
        let s = simplificar(&bola, ParamsLigera { error_max: err, ..Default::default() });
        // Media arista (aquí ~3,3 mm) en el borde; dentro, el límite pedido.
        let mut dentro = bola.clone();
        dentro.positions.retain(|p| p[0].abs() < 0.12 && p[1].abs() < 0.12);
        assert!(separacion(&dentro, &s) <= err * 1.01, "{}", separacion(&dentro, &s));
        assert!(s.triangle_count() * 5 < bola.triangle_count());
    }
}

/// Un dibujo sobre una pared plana sobrevive si se mira el color, y no cuesta nada si no.
#[test]
fn simplificar_conserva_el_dibujo() {
    let m = rejilla(0.4, 0.4, |_, _| 0.0, |x, y| if x * x + y * y < 0.01 { 40 } else { 220 });
    let con = simplificar(&m, ParamsLigera::default());
    let sin = simplificar(&m, ParamsLigera { color_max: -1.0, ..Default::default() });
    assert!(sin.triangle_count() <= 12 && con.triangle_count() > 40, "{} {}", sin.triangle_count(), con.triangle_count());
    assert!(con.colors.iter().any(|c| c[0] < 80) && con.colors.iter().any(|c| c[0] > 200));
}

/// Una superficie cerrada sigue cerrada, también cuando se trabaja por trozos en paralelo, y se puede pedir un tamaño.
#[test]
fn simplificar_no_abre_agujeros() {
    // Esfera a partir de un cubo subdividido, con vértices compartidos.
    let n = 100;
    let mut m = Mesh::default();
    let mut id = std::collections::HashMap::new();
    for cara in 0..6 {
        let (eje, s) = (cara / 2, if cara % 2 == 0 { 1 } else { -1 });
        let mut v = |i: i32, j: i32| {
            let mut c = [0; 3];
            c[eje] = s * n;
            c[(eje + 1) % 3] = 2 * i - n;
            c[(eje + 2) % 3] = s * (2 * j - n);
            *id.entry(c).or_insert_with(|| {
                m.positions.push((Vec3::new(c[0] as f32, c[1] as f32, c[2] as f32).normalize() * 0.3).to_array());
                m.colors.push([128; 3]);
                m.positions.len() as u32 - 1
            })
        };
        let mut t = Vec::new();
        for i in 0..n {
            for j in 0..n {
                let (a, b, c, d) = (v(i, j), v(i + 1, j), v(i + 1, j + 1), v(i, j + 1));
                t.extend([a, b, c, a, c, d]);
            }
        }
        m.indices.extend(t);
    }
    assert!(m.triangle_count() > 40_000);
    for triangulos in [0, 2000] {
        let s = simplificar(&m, ParamsLigera { error_max: 0.001, triangulos, ..Default::default() });
        let mut aristas = std::collections::HashMap::new();
        for t in s.indices.chunks_exact(3) {
            for k in 0..3 {
                *aristas.entry((t[k], t[(k + 1) % 3])).or_insert(0) += 1;
            }
        }
        assert!(aristas.iter().all(|((a, b), n)| *n == 1 && aristas.get(&(*b, *a)) == Some(&1)), "malla abierta");
        assert!(s.positions.iter().all(|p| (Vec3::from(*p).length() - 0.3).abs() < 0.0015));
        assert!(if triangulos > 0 { (1990..=2000).contains(&s.triangle_count()) } else { s.triangle_count() < 1500 }, "{}", s.triangle_count());
    }
}

#[test]
fn los_cantos_partidos_tienen_normales_de_cara() {
    let m = rejilla(0.3, 0.3, |x, _| -x.abs(), gris);
    let s = simplificar(&m, ParamsLigera { angulo_canto: 40.0, ..Default::default() });
    let c = std::f32::consts::FRAC_1_SQRT_2;
    assert!(s.normals.iter().all(|n| (n[0].abs() - c).abs() < 1e-3 && (n[2] - c).abs() < 1e-3), "{:?}", s.normals);
}

#[test]
fn tsdf_comprimido_ida_y_vuelta() {
    use escaner_core::camera::Intrinsics;
    use escaner_core::tsdf::{DepthFrame, TsdfParams, TsdfVolume};
    let mut vol = TsdfVolume::new(TsdfParams::default());
    let depth: Vec<f32> = (0..256 * 192).map(|i| 1.0 + 0.05 * ((i % 256) as f32 * 0.05).sin()).collect();
    vol.integrate(&DepthFrame {
        depth: &depth, width: 256, height: 192, stride: 256, confidence: None, min_confidence: 0,
        intrinsics: Intrinsics { fx: 212.0, fy: 212.0, cx: 128.0, cy: 96.0 }, cam_to_world: glam::Mat4::IDENTITY, color: None,
    });
    let ruta = std::env::temp_dir().join("escaner_compacto.tsdf");
    vol.save(&ruta).unwrap();
    let b = std::fs::read(&ruta).unwrap();
    let vol = TsdfVolume::load(&ruta).unwrap(); // al guardar se descartan los bloques vacíos
    let z = comprimir(&b, false).unwrap();
    assert!(z.len() * 2 < b.len());
    assert!(descomprimir(&z).unwrap() == b);
    // Con pérdida: más pequeño, y ningún vóxel se mueve más de 1/2048 de la truncación (más el paso entero).
    let zp = comprimir(&b, true).unwrap();
    assert!(zp.len() < z.len());
    std::fs::write(&ruta, descomprimir(&zp).unwrap()).unwrap();
    let v2 = TsdfVolume::load(&ruta).unwrap();
    assert!(v2.coords == vol.coords);
    for (a, b) in vol.blocks.iter().zip(&v2.blocks) {
        for i in 0..512 {
            assert!((a.tsdf(i) - b.tsdf(i)).abs() < 1.1 / 2048.0);
            assert_eq!(a.weight(i) > 0.0, b.weight(i) > 0.0);
        }
    }
    // Un fichero cortado o dañado da error, no un pánico.
    for corte in [0, 8, 20, 41, 60, z.len() - 1] {
        assert!(descomprimir(&z[..corte]).is_err());
    }
    let mut roto = z.clone();
    roto[37..41].copy_from_slice(&u32::MAX.to_le_bytes());
    assert!(descomprimir(&roto).is_err());
    let _ = std::fs::remove_file(ruta);
}

/// Tubo (o cono: un balde) o esfera, con vértices cada `paso` y ruido como el del LiDAR.
fn redondo(r0: f32, r1: f32, alto: f32, paso: f32, esfera: bool, semilla: f32) -> Mesh {
    let (n, k) = ((std::f32::consts::TAU * r0.max(r1) / paso) as usize, (alto / paso) as usize);
    let mut m = Mesh::default();
    let azar = |i: usize| ((i as f32 * 12.9898 + semilla).sin() * 43758.547).fract() - 0.5;
    for j in 0..=k {
        for i in 0..n {
            let (a, t) = (i as f32 / n as f32 * std::f32::consts::TAU, j as f32 / k as f32);
            let lat = (t - 0.5) * 2.4;
            let (r, z) = if esfera { (r0 * lat.cos(), r0 * lat.sin()) } else { (r0 + (r1 - r0) * t, alto * t) };
            let d = Vec3::new(a.cos(), a.sin(), 0.0);
            let e = 1.5 * ruido(a * r0.max(r1) + semilla, z) + 0.0012 * azar(j * n + i);
            let q = if esfera { Vec3::new(d.x * r, d.y * r, z) * (1.0 + e / r0) } else { d * (r + e) + Vec3::Z * z };
            m.positions.push(q.to_array());
            m.colors.push([200; 3]);
        }
    }
    for j in 0..k as u32 {
        for i in 0..n as u32 {
            let (a, b, u) = (j * n as u32 + i, j * n as u32 + (i + 1) % n as u32, n as u32);
            m.indices.extend([a, b, b + u, a, b + u, a + u]);
        }
    }
    m.recompute_normals();
    m
}

/// Un balde salía con caras planas: el ruido tapaba la curva en las posiciones, pero no en las normales.
#[test]
fn baldes_cilindros_y_esferas_siguen_redondos() {
    let mut mal = Vec::new();
    for paso in [0.005, 0.01] {
        for (nombre, r0, r1, alto, esfera) in [
            ("balde", 0.11, 0.15, 0.28, false), ("cilindro 8 cm", 0.08, 0.08, 0.3, false), ("cilindro 15 cm", 0.15, 0.15, 0.4, false),
            ("cilindro 30 cm", 0.3, 0.3, 0.5, false), ("cilindro 1 m", 1.0, 1.0, 0.8, false),
            ("esfera 8 cm", 0.08, 0.08, 0.19, true), ("esfera 30 cm", 0.3, 0.3, 0.72, true), ("esfera 1 m", 1.0, 1.0, 2.4, true),
        ] {
            for tolerancia in [0.0, 0.006] {
                for semilla in [0.0, 1.7, 3.1] {
                    let mut m = redondo(r0, r1, alto, paso, esfera, semilla);
                    let antes = m.positions.clone();
                    aplanar(&mut m, ParamsPlanos { tolerancia, ..Default::default() });
                    let movidos = antes.iter().zip(&m.positions).filter(|(a, b)| a != b).count();
                    if movidos > 0 {
                        mal.push(format!("{nombre} a {} mm, tolerancia {tolerancia}: {} %", paso * 1e3, 100 * movidos / antes.len()));
                    }
                }
            }
        }
    }
    assert!(mal.is_empty(), "{mal:#?}");
}
