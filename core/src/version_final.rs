//! ¿Vale ya la versión final de un escaneo (`.esc3d`) para borrar aquello de lo que salió? Se vuelve a leer del disco, como si fuera lo único que queda, y se compara con la
//! malla de trabajo. No mide la precisión (de eso se encarga `simplificar`, con su error máximo): busca un archivo cortado, un trozo que falta o una foto que no abre.

use crate::glb::MallaTexturizada;
use crate::mesh::Mesh;
use glam::{IVec3, Vec3};
use rayon::prelude::*;
use rustc_hash::FxHashSet;
use std::ffi::{CStr, c_char};

/// Lado de la rejilla en la que se busca (m): lo que falte se nota a partir de uno o dos centímetros.
const CELDA: f32 = 0.01;
/// Parte de la malla que tiene que estar.
const CUBRE: f32 = 0.99;

fn celda(p: Vec3) -> IVec3 {
    (p / CELDA).floor().as_ivec3()
}

/// Parte de los vértices de `malla` que tienen cerca la superficie de `modelo`.
pub fn cubre(modelo: &MallaTexturizada, malla: &Mesh) -> f32 {
    let hay = modelo.indices.par_chunks_exact(3).fold(FxHashSet::default, |mut s, t| {
        let [a, b, c] = [0, 1, 2].map(|i| Vec3::from(modelo.posiciones[t[i] as usize]));
        let n = ((b - a).length().max((c - a).length()).max((c - b).length()) / (0.7 * CELDA)).ceil().clamp(1.0, 5000.0) as u32;
        for i in 0..=n {
            for j in 0..=n - i {
                s.insert(celda(a + (b - a) * (i as f32 / n as f32) + (c - a) * (j as f32 / n as f32)));
            }
        }
        s
    }).reduce(FxHashSet::default, |mut a, b| {
        a.extend(b);
        a
    });
    let mut usado = vec![false; malla.positions.len()];
    malla.indices.iter().for_each(|i| usado[*i as usize] = true);
    let v: Vec<Vec3> = malla.positions.iter().zip(&usado).filter(|x| *x.1).map(|x| Vec3::from(*x.0)).collect();
    if v.is_empty() { return 0.0 }
    let paso = (v.len() / 200_000).max(1);
    let (si, n) = v.par_iter().step_by(paso).map(|p| {
        let c = celda(*p);
        ((0..27).any(|k| hay.contains(&(c + IVec3::new(k % 3 - 1, k / 3 % 3 - 1, k / 9 - 1)))) as u32, 1u32)
    }).reduce(|| (0, 0), |a, b| (a.0 + b.0, a.1 + b.1));
    si as f32 / n as f32
}

/// Lee `bytes` de un .esc3d y dice qué parte de `malla` cubre; `None` si el archivo o su foto no valen.
pub fn comprueba(bytes: &[u8], malla: &Mesh) -> Option<f32> {
    let (m, jpg) = MallaTexturizada::lee_esc3d(bytes)?;
    let foto = crate::textura::lee_jpeg_bytes(jpg).ok()?;
    ((foto.w, foto.h) == (m.ancho as usize, m.alto as usize) && m.indices.iter().all(|i| (*i as usize) < m.posiciones.len())).then(|| cubre(&m, malla))
}

/// # Safety
/// Como dice `version_final.h`.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_final_vale(modelo: *const c_char, malla: *const crate::ffi::EscMesh, cubierto: *mut f32) -> i32 {
    if !cubierto.is_null() { unsafe { *cubierto = 0.0 } }
    if modelo.is_null() || malla.is_null() { return -1 }
    let Ok(ruta) = unsafe { CStr::from_ptr(modelo) }.to_str() else { return -1 };
    let (Ok(b), Some(m)) = (std::fs::read(ruta), unsafe { crate::planos::leer(malla) }) else { return -1 };
    let Some(c) = comprueba(&b, &m) else { return 0 };
    if !cubierto.is_null() { unsafe { *cubierto = c } }
    (c >= CUBRE) as i32
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Una pared de 1×0,6 m: la malla de trabajo, a 5 mm; el modelo, dos triángulos por cada tira que quede.
    fn pared(tiras: std::ops::Range<u32>) -> (MallaTexturizada, Mesh) {
        let mut malla = Mesh::default();
        for i in 0..201 * 121u32 {
            malla.positions.push([(i % 201) as f32 * 0.005, (i / 201) as f32 * 0.005, 0.001 * (i as f32).sin()]);
            if i % 201 < 200 && i / 201 < 120 { malla.indices.extend([i, i + 1, i + 201, i + 1, i + 202, i + 201]) }
        }
        let mut m = MallaTexturizada { ancho: 64, alto: 32, ..Default::default() };
        for t in tiras {
            let b = m.posiciones.len() as u32;
            for (x, y) in [(0, 0), (1, 0), (0, 1), (1, 1)] {
                m.posiciones.push([(t + x) as f32 * 0.1, y as f32 * 0.6, 0.0]);
                m.uv.push([x as f32, y as f32]);
            }
            m.indices.extend([b, b + 1, b + 2, b + 1, b + 3, b + 2]);
        }
        (m, malla)
    }

    fn jpg(w: u16, h: u16) -> Vec<u8> {
        let mut j = vec![];
        jpeg_encoder::Encoder::new(&mut j, 80).encode(&vec![120; w as usize * h as usize * 3], w, h, jpeg_encoder::ColorType::Rgb).unwrap();
        j
    }

    #[test]
    fn solo_vale_si_esta_todo() {
        let (m, malla) = pared(0..10);
        assert!(comprueba(&m.esc3d(&jpg(64, 32)), &malla).unwrap() > 0.999);
        // Falta un trozo de 10 cm.
        let (m, malla) = pared(0..9);
        let c = comprueba(&m.esc3d(&jpg(64, 32)), &malla).unwrap();
        assert!((0.88..0.94).contains(&c), "{c}");
    }

    #[test]
    fn un_archivo_cortado_o_sin_foto_no_vale() {
        let (m, malla) = pared(0..10);
        let b = m.esc3d(&jpg(64, 32));
        for n in [0, 8, b.len() / 3, b.len() / 2, b.len() - 40] { assert!(comprueba(&b[..n], &malla).is_none_or(|c| c < CUBRE), "vale cortado en {n} de {}", b.len()) }
        assert!(comprueba(&m.esc3d(b"no es una foto"), &malla).is_none());
        assert!(comprueba(&m.esc3d(&jpg(32, 32)), &malla).is_none());
    }
}
