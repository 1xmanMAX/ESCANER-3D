//! Lectura del dataset COLMAP que escribe la app (`sparse/0/{cameras,images}.txt`, PINHOLE).

use crate::camera::Intrinsics;
use glam::{Mat4, Quat, Vec3};
use rustc_hash::FxHashMap;
use std::path::Path;

#[derive(Clone, Debug)]
pub struct Photo {
    pub name: String,
    pub width: u32,
    pub height: u32,
    pub intrinsics: Intrinsics,
    /// OpenCV.
    pub cam_to_world: Mat4,
}

pub fn read_photos(dataset: &Path) -> Result<Vec<Photo>, String> {
    let images = std::fs::read_to_string(dataset.join("sparse/0/images.txt")).map_err(|e| format!("images.txt: {e}"))?;
    read_photos_from(dataset, &images)
}

/// Igual, con el contenido de `images.txt` ya leído.
pub fn read_photos_from(dataset: &Path, images: &str) -> Result<Vec<Photo>, String> {
    let nums = |f: &[&str]| -> Option<Vec<f32>> { f.iter().map(|x| x.parse().ok()).collect() };
    let cameras = std::fs::read_to_string(dataset.join("sparse/0/cameras.txt")).map_err(|e| format!("cameras.txt: {e}"))?;
    let mut cams: FxHashMap<&str, Vec<f32>> = FxHashMap::default();
    for l in cameras.lines().filter(|l| !l.starts_with('#')) {
        let f: Vec<&str> = l.split_whitespace().collect();
        if f.len() >= 8 && f[1] == "PINHOLE" {
            cams.insert(f[0], nums(&f[2..8]).ok_or("cameras.txt mal formado")?);
        }
    }
    let mut out = Vec::new();
    for l in images.lines().filter(|l| !l.starts_with('#')) {
        let f: Vec<&str> = l.split_whitespace().collect();
        if f.len() < 10 {
            continue; // línea de puntos 2D (vacía en nuestros datasets)
        }
        let (Some(p), Some(c)) = (nums(&f[1..8]), cams.get(f[8])) else { continue };
        let q = Quat::from_xyzw(p[1], p[2], p[3], p[0]).normalize();
        out.push(Photo {
            name: f[9..].join(" "),
            width: c[0] as u32,
            height: c[1] as u32,
            intrinsics: Intrinsics { fx: c[2], fy: c[3], cx: c[4], cy: c[5] },
            cam_to_world: Mat4::from_rotation_translation(q, Vec3::new(p[4], p[5], p[6])).inverse(),
        });
    }
    if out.is_empty() { Err("el dataset no tiene cámaras PINHOLE".into()) } else { Ok(out) }
}

/// Escribe `nombre` (dentro de `dataset`) como images.txt, con otras poses (principal, OpenCV → mundo) y solo esas fotos.
pub fn escribe_poses(dataset: &Path, nombre: &str, fotos: &[String], poses: &[Mat4]) -> Result<(), String> {
    let texto = std::fs::read_to_string(dataset.join("sparse/0/images.txt")).map_err(|e| format!("images.txt: {e}"))?;
    let mut t = String::from("# Poses corregidas\n");
    for l in texto.lines().filter(|l| !l.starts_with('#')) {
        let c: Vec<&str> = l.split_whitespace().collect();
        if c.len() < 10 { continue }
        let Some(i) = fotos.iter().position(|n| *n == c[9..].join(" ")) else { continue };
        let m = poses[i].inverse();
        let (q, p) = (glam::Quat::from_mat4(&m).normalize(), m.w_axis);
        t += &format!("{} {} {} {} {} {} {} {} {}\n\n", c[0], q.w, q.x, q.y, q.z, p.x, p.y, p.z, c[8..].join(" "));
    }
    let tmp = dataset.join(format!("{nombre}.tmp"));
    std::fs::write(&tmp, t).and_then(|_| std::fs::rename(&tmp, dataset.join(nombre))).map_err(|e| format!("{nombre}: {e}"))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn reads_app_dataset() {
        let dir = std::env::temp_dir().join("escaner_colmap");
        std::fs::create_dir_all(dir.join("sparse/0")).unwrap();
        std::fs::write(dir.join("sparse/0/cameras.txt"), "# c\n1 PINHOLE 1920 1440 1400 1401 960 720\n").unwrap();
        // Giro de 90° en torno a y, y traslación mundo → cámara.
        std::fs::write(dir.join("sparse/0/images.txt"), "# i\n1 0.70710678 0 0.70710678 0 1 2 3 1 00000.jpg\n\n").unwrap();
        let p = read_photos(&dir).unwrap();
        assert_eq!((p.len(), p[0].name.as_str(), p[0].width, p[0].intrinsics.fy), (1, "00000.jpg", 1920, 1401.0));
        // El centro de la cámara es −Rᵀ·t.
        assert!((p[0].cam_to_world.w_axis.truncate() - Vec3::new(3.0, -2.0, -1.0)).length() < 1e-5, "{}", p[0].cam_to_world);
        let _ = std::fs::remove_dir_all(dir);
    }
}
