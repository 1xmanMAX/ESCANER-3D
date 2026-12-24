//! Une los splats entrenados por secciones en un solo archivo, en el marco del proyecto.
//!
//! Cada gaussiana se gira entera: posición, orientación y también los armónicos esféricos de grado ≥ 1,
//! que dan el color según el ángulo. En los solapes se queda la sección cuyo centro está más cerca, para
//! no pintar dos veces la misma superficie.

use crate::splat_ply::PlyVertices;
use glam::{Mat3, Mat4, Quat, Vec3};
use std::io;
use std::path::PathBuf;

pub struct Piece {
    pub path: PathBuf,
    /// Sección → proyecto.
    pub transform: Mat4,
    /// Caja de la sección en su marco local.
    pub min: Vec3,
    pub max: Vec3,
}

/// Armónicos reales de grado 1 a 3 con el orden y los signos de 3DGS.
fn harmonics(degree: usize, d: Vec3) -> Vec<f64> {
    let (x, y, z) = (d.x as f64, d.y as f64, d.z as f64);
    match degree {
        1 => vec![-0.488_602_5 * y, 0.488_602_5 * z, -0.488_602_5 * x],
        2 => vec![
            1.092_548_4 * x * y, -1.092_548_4 * y * z, 0.315_391_57 * (2.0 * z * z - x * x - y * y),
            -1.092_548_4 * x * z, 0.546_274_2 * (x * x - y * y),
        ],
        _ => vec![
            -0.590_043_6 * y * (3.0 * x * x - y * y), 2.890_611_4 * x * y * z, -0.457_045_8 * y * (4.0 * z * z - x * x - y * y),
            0.373_176_34 * z * (2.0 * z * z - 3.0 * x * x - 3.0 * y * y), -0.457_045_8 * x * (4.0 * z * z - x * x - y * y),
            1.445_305_7 * z * (x * x - y * y), -0.590_043_6 * x * (x * x - 3.0 * y * y),
        ],
    }
}

/// Matriz M con coeficientes_girados = M · coeficientes: se ajusta por mínimos cuadrados para que el color
/// girado visto desde R·d sea el original visto desde d.
fn rotation_band(degree: usize, r: Mat3) -> Vec<Vec<f64>> {
    let n = 2 * degree + 1;
    let dirs: Vec<Vec3> = (0..40)
        .map(|i| {
            let z = 1.0 - (2.0 * i as f32 + 1.0) / 40.0;
            let a = i as f32 * 2.399_963;
            let s = (1.0 - z * z).sqrt();
            Vec3::new(s * a.cos(), s * a.sin(), z)
        })
        .collect();
    // (YᵀY) M = Yᵀ X, con Y en las direcciones giradas y X en las originales.
    let mut a = vec![vec![0.0; 2 * n]; n];
    for d in &dirs {
        let (y, x) = (harmonics(degree, r * *d), harmonics(degree, *d));
        for i in 0..n {
            for j in 0..n {
                a[i][j] += y[i] * y[j];
                a[i][n + j] += y[i] * x[j];
            }
        }
    }
    for c in 0..n {
        let p = (c..n).max_by(|&i, &j| a[i][c].abs().total_cmp(&a[j][c].abs())).unwrap();
        a.swap(c, p);
        let d = a[c][c];
        a[c].iter_mut().for_each(|v| *v /= d);
        for i in 0..n {
            if i != c {
                let f = a[i][c];
                for k in 0..2 * n {
                    a[i][k] -= f * a[c][k];
                }
            }
        }
    }
    a.into_iter().map(|row| row[n..].to_vec()).collect()
}

fn transform_in_place(p: &mut PlyVertices, t: Mat4) -> io::Result<()> {
    let col = |n: &str| p.index_of(n).ok_or_else(|| io::Error::new(io::ErrorKind::InvalidData, format!("falta {n}")));
    let xyz = [col("x")?, col("y")?, col("z")?];
    let rot = [col("rot_0")?, col("rot_1")?, col("rot_2")?, col("rot_3")?];
    let rest: Vec<usize> = (0..45).map_while(|i| p.index_of(&format!("f_rest_{i}"))).collect();
    let per_channel = rest.len() / 3;
    let r = Mat3::from_mat4(t);
    let q = Quat::from_mat3(&r).normalize();
    let bands: Vec<Vec<Vec<f64>>> = (1..=3).filter(|l| (l + 1) * (l + 1) - 1 <= per_channel).map(|l| rotation_band(l, r)).collect();
    for i in 0..p.count {
        let v = t.transform_point3(Vec3::new(p.get(i, xyz[0]), p.get(i, xyz[1]), p.get(i, xyz[2])));
        for k in 0..3 {
            p.set_f32(i, xyz[k], v[k]);
        }
        let o = Quat::from_xyzw(p.get(i, rot[1]), p.get(i, rot[2]), p.get(i, rot[3]), p.get(i, rot[0]));
        let o = (q * o).normalize();
        for (k, v) in [o.w, o.x, o.y, o.z].into_iter().enumerate() {
            p.set_f32(i, rot[k], v);
        }
        for c in 0..3 {
            let mut start = c * per_channel;
            for m in &bands {
                let old: Vec<f64> = (0..m.len()).map(|k| p.get(i, rest[start + k]) as f64).collect();
                for (k, row) in m.iter().enumerate() {
                    p.set_f32(i, rest[start + k], row.iter().zip(&old).map(|(a, b)| a * b).sum::<f64>() as f32);
                }
                start += m.len();
            }
        }
    }
    Ok(())
}

/// Devuelve el nº de gaussianas escritas. Todas las piezas deben tener el mismo grado de armónicos.
pub fn merge(pieces: &[Piece], out: &std::path::Path) -> io::Result<usize> {
    let inside = |p: &Piece, w: Vec3| {
        let l = p.transform.inverse().transform_point3(w);
        l.cmpge(p.min - 0.05).all() && l.cmple(p.max + 0.05).all()
    };
    let centre: Vec<Vec3> = pieces.iter().map(|p| p.transform.transform_point3((p.min + p.max) / 2.0)).collect();
    let mut all: Option<PlyVertices> = None;
    for (i, piece) in pieces.iter().enumerate() {
        let mut ply = PlyVertices::read(&piece.path)?;
        transform_in_place(&mut ply, piece.transform)?;
        let keep: Vec<usize> = ply
            .positions()?
            .iter()
            .enumerate()
            .filter(|(_, w)| {
                let mine = w.distance(centre[i]);
                // Fuera de todas las cajas (fondo visto por las fotos): solo la suya la conserva.
                (0..pieces.len()).all(|j| j == i || !inside(&pieces[j], **w) || mine < w.distance(centre[j]) || (mine == w.distance(centre[j]) && i < j))
            })
            .map(|(k, _)| k)
            .collect();
        let ply = ply.select(&keep);
        match &mut all {
            None => all = Some(ply),
            Some(a) if a.properties == ply.properties => {
                a.data.extend_from_slice(&ply.data);
                a.count += ply.count;
            }
            Some(_) => return Err(io::Error::new(io::ErrorKind::InvalidData, "secciones entrenadas con distinta calidad de color")),
        }
    }
    let all = all.ok_or_else(|| io::Error::new(io::ErrorKind::InvalidInput, "sin secciones"))?;
    all.write(out)?;
    Ok(all.count)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn harmonics_rotate_with_the_splat() {
        let r = Mat3::from_quat(Quat::from_euler(glam::EulerRot::YXZ, 1.1, 0.3, -0.7));
        for degree in 1..=3 {
            let m = rotation_band(degree, r);
            let c: Vec<f64> = (0..m.len()).map(|i| (i as f64 * 1.7).sin()).collect();
            let turned: Vec<f64> = m.iter().map(|row| row.iter().zip(&c).map(|(a, b)| a * b).sum()).collect();
            for d in [Vec3::new(0.3, -0.5, 0.8), Vec3::new(-0.9, 0.1, -0.2)].map(Vec3::normalize) {
                let color = |c: &[f64], d: Vec3| harmonics(degree, d).iter().zip(c).map(|(a, b)| a * b).sum::<f64>();
                assert!((color(&c, d) - color(&turned, r * d)).abs() < 1e-5, "grado {degree}");
            }
        }
    }

    #[test]
    fn merges_overlapping_sections_without_duplicates() {
        // La misma fila de puntos vista por dos secciones; la segunda en un marco girado 90°.
        let dir = std::env::temp_dir().join("escaner_union");
        std::fs::create_dir_all(&dir).unwrap();
        let turn = Mat4::from_rotation_translation(Quat::from_rotation_y(std::f32::consts::FRAC_PI_2), Vec3::new(1.0, 0.0, 2.0));
        let row = |from: i32, to: i32| (from..to).map(|i| Vec3::new(i as f32 * 0.1 + 0.05, 0.0, 0.0)).collect::<Vec<_>>();
        let mut pieces = Vec::new();
        for (name, pts, t) in [("a", row(0, 30), Mat4::IDENTITY), ("b", row(20, 50), turn)] {
            let local: Vec<Vec3> = pts.iter().map(|p| t.inverse().transform_point3(*p)).collect();
            let (lo, hi) = local.iter().fold((Vec3::INFINITY, Vec3::NEG_INFINITY), |(a, b), p| (a.min(*p), b.max(*p)));
            let pc = crate::pointcloud::PointCloud { normals: vec![Vec3::Y; local.len()], colors: vec![[9, 9, 9]; local.len()], positions: local };
            let path = dir.join(format!("{name}.ply"));
            pc.write_gaussian_init_ply(&path, 0.5).unwrap();
            pieces.push(Piece { path, transform: t, min: lo, max: hi });
        }
        let out = dir.join("todo.ply");
        assert_eq!(merge(&pieces, &out).unwrap(), 50);
        let mut x: Vec<i32> = PlyVertices::read(&out).unwrap().positions().unwrap().iter().map(|p| (p.x * 10.0).floor() as i32).collect();
        x.sort();
        assert_eq!(x, (0..50).collect::<Vec<_>>());
    }
}
