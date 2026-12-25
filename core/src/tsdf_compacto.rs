//! `tsdf.bin` comprimido. Trabaja sobre el fichero que escribe `TsdfVolume::save`, sin tocar su formato: se comprime al
//! guardar o compartir y se descomprime antes de cargar.
//!
//! El TSDF es casi lineal dentro de cada bloque, así que se guarda la diferencia con lo que predicen los vóxeles vecinos
//! (predictor de Lorenzo) con los octetos altos y bajos separados, y eso pasa por deflate. Con `perdida` se redondea
//! antes lo que está muy por debajo del ruido del LiDAR.

use rayon::prelude::*;
use std::io::{Error, ErrorKind, Result};
use std::path::Path;

const MAGIA: &[u8; 8] = b"ESCTSDFZ";
const MAGIA_TSDF: &[u8; 8] = b"ESCTSDF2";
/// Magia, 5 parámetros, fotogramas y número de bloques, como en `TsdfVolume::save`.
const CABECERA: usize = 40;
const N: usize = 512;
const BLOQUE: usize = 12 + 9 * N;
/// Bloques por trozo: cada uno se comprime aparte, en paralelo.
const TROZO: usize = 256;
/// Canales de cada vóxel: distancia, peso, R, G, B y peso del color.
const CANALES: usize = 6;

fn mal(m: &str) -> Error {
    Error::new(ErrorKind::InvalidData, m.to_owned())
}

fn u16_en(b: &[u8], i: usize) -> u16 {
    u16::from_le_bytes([b[i], b[i + 1]])
}

/// Suma de vecinos ya vistos que predice el vóxel `i`: exacta si el campo es la suma de funciones de dos ejes.
#[inline]
fn prediccion(v: &[u16; N], i: usize) -> u16 {
    let (x, y, z) = (i & 7, i >> 3 & 7, i >> 6);
    let en = |dx: usize, dy: usize, dz: usize| if x < dx || y < dy || z < dz { 0u16 } else { v[i - dx - 8 * dy - 64 * dz] };
    // En las caras del bloque se reduce a la versión de menos ejes.
    match (x > 0, y > 0, z > 0) {
        (false, false, false) => 0,
        (true, false, false) => en(1, 0, 0),
        (false, true, false) => en(0, 1, 0),
        (false, false, true) => en(0, 0, 1),
        _ => en(1, 0, 0).wrapping_add(en(0, 1, 0)).wrapping_add(en(0, 0, 1))
            .wrapping_sub(en(1, 1, 0)).wrapping_sub(en(1, 0, 1)).wrapping_sub(en(0, 1, 1)).wrapping_add(en(1, 1, 1)),
    }
}

#[inline]
fn zigzag(v: u16) -> u16 {
    let s = v as i16;
    ((s << 1) ^ (s >> 15)) as u16
}
#[inline]
fn deszigzag(v: u16) -> u16 {
    (v >> 1) ^ (v & 1).wrapping_neg()
}

/// Bits que se tiran de cada canal, con redondeo. La distancia va de −32767 a 32767 en ± truncación: 5 bits son 1/1024.
fn recorte(perdida: bool) -> [u32; CANALES] {
    if perdida { [5, 4, 3, 3, 3, 2] } else { [0; CANALES] }
}

#[inline]
fn bajar(v: u16, bits: u32, con_signo: bool) -> u16 {
    if bits == 0 {
        return v;
    }
    let medio = 1i32 << (bits - 1);
    if con_signo { ((v as i16 as i32 + medio) >> bits) as i16 as u16 } else { ((v as i32 + medio) >> bits) as u16 }
}

fn canales(b: &[u8]) -> [[u16; N]; CANALES] {
    let mut c = [[0u16; N]; CANALES];
    for i in 0..N {
        c[0][i] = u16_en(b, 12 + 2 * i);
        c[1][i] = u16_en(b, 12 + 2 * N + 2 * i);
        let k = 12 + 4 * N + 4 * i;
        let rgb = u32::from_le_bytes([b[k], b[k + 1], b[k + 2], b[k + 3]]);
        for j in 0..3 {
            c[2 + j][i] = (rgb >> (10 * j) & 1023) as u16;
        }
        c[5][i] = b[12 + 8 * N + i] as u16;
    }
    c
}

fn comprimir_trozo(bloques: &[u8], perdida: bool) -> Vec<u8> {
    let n = bloques.len() / BLOQUE;
    let bits = recorte(perdida);
    // Coordenadas y luego, por canal, todos los octetos altos y todos los bajos.
    let mut plano = vec![0u8; n * (12 + 2 * CANALES * N)];
    let (coord, datos) = plano.split_at_mut(12 * n);
    let mut previa = [0i32; 3];
    for (k, b) in bloques.chunks_exact(BLOQUE).enumerate() {
        for e in 0..3 {
            let v = i32::from_le_bytes([b[4 * e], b[4 * e + 1], b[4 * e + 2], b[4 * e + 3]]);
            let d = v.wrapping_sub(previa[e]);
            previa[e] = v;
            for (o, x) in (((d << 1) ^ (d >> 31)) as u32).to_le_bytes().into_iter().enumerate() {
                coord[(e * 4 + o) * n + k] = x;
            }
        }
        for (c, mut v) in canales(b).into_iter().enumerate() {
            // Los pesos se truncan: redondear hacia arriba metería en la malla vóxeles que no llegan al peso mínimo. Pero
            // uno pequeño no puede quedar en 0, que es «sin observar».
            v.iter_mut().for_each(|x| {
                *x = if c == 1 || c == 5 { (*x >> bits[c]).max((*x > 0) as u16) } else { bajar(*x, bits[c], c == 0) };
            });
            for i in 0..N {
                let r = zigzag(v[i].wrapping_sub(prediccion(&v, i)));
                let base = (2 * c * n + k) * N + i;
                datos[base] = (r >> 8) as u8;
                datos[base + n * N] = r as u8;
            }
        }
    }
    miniz_oxide::deflate::compress_to_vec(&plano, 6)
}

fn descomprimir_trozo(z: &[u8], n: usize, perdida: bool) -> Result<Vec<u8>> {
    let largo = n * (12 + 2 * CANALES * N);
    let plano = miniz_oxide::inflate::decompress_to_vec_with_limit(z, largo).map_err(|_| mal("trozo dañado"))?;
    if plano.len() != largo {
        return Err(mal("trozo incompleto"));
    }
    let (coord, datos) = plano.split_at(12 * n);
    let bits = recorte(perdida);
    let mut out = vec![0u8; n * BLOQUE];
    let mut previa = [0i32; 3];
    for (k, b) in out.chunks_exact_mut(BLOQUE).enumerate() {
        for e in 0..3 {
            let d = u32::from_le_bytes(std::array::from_fn(|o| coord[(e * 4 + o) * n + k]));
            previa[e] = previa[e].wrapping_add((d >> 1) as i32 ^ -((d & 1) as i32));
            b[4 * e..4 * e + 4].copy_from_slice(&previa[e].to_le_bytes());
        }
        let mut rgb = [0u32; N];
        for c in 0..CANALES {
            let mut v = [0u16; N];
            for i in 0..N {
                let base = (2 * c * n + k) * N + i;
                v[i] = deszigzag((datos[base] as u16) << 8 | datos[base + n * N] as u16).wrapping_add(prediccion(&v, i));
            }
            for i in 0..N {
                match c {
                    0 => b[12 + 2 * i..14 + 2 * i].copy_from_slice(&((((v[i] as i16 as i32) << bits[0]).clamp(-32767, 32767)) as i16).to_le_bytes()),
                    1 => b[12 + 2 * N + 2 * i..14 + 2 * N + 2 * i].copy_from_slice(&(((v[i] as u32) << bits[1]).min(u16::MAX as u32) as u16).to_le_bytes()),
                    5 => b[12 + 8 * N + i] = ((v[i] as u32) << bits[5]).min(255) as u8,
                    _ => rgb[i] |= ((v[i] as u32) << bits[c]).min(1023) << (10 * (c - 2)),
                }
            }
        }
        for i in 0..N {
            b[12 + 4 * N + 4 * i..16 + 4 * N + 4 * i].copy_from_slice(&rgb[i].to_le_bytes());
        }
    }
    Ok(out)
}

/// Comprime el contenido de un `tsdf.bin`. Sin `perdida`, `descomprimir` devuelve los mismos octetos.
pub fn comprimir(tsdf: &[u8], perdida: bool) -> Result<Vec<u8>> {
    if tsdf.len() < CABECERA || &tsdf[..8] != MAGIA_TSDF {
        return Err(mal("no es un TSDF de ESCANER-3D"));
    }
    let n = u32::from_le_bytes(tsdf[CABECERA - 4..CABECERA].try_into().unwrap()) as usize;
    // Detrás de los bloques puede ir la sección de caras, que ya está comprimida: se copia tal cual al final.
    let (bloques, cola) = n.checked_mul(BLOQUE).and_then(|l| tsdf[CABECERA..].split_at_checked(l)).ok_or_else(|| mal("fichero incompleto"))?;
    if !cola.is_empty() && !cola.starts_with(crate::tsdf::FACES_MAGIC) {
        return Err(mal("no es un TSDF de ESCANER-3D"));
    }
    let trozos: Vec<Vec<u8>> = bloques.par_chunks(TROZO * BLOQUE).map(|b| comprimir_trozo(b, perdida)).collect();
    let mut out = MAGIA.to_vec();
    out.push(perdida as u8);
    out.extend_from_slice(&tsdf[8..CABECERA]);
    for t in &trozos {
        out.extend_from_slice(&(t.len() as u32).to_le_bytes());
    }
    trozos.iter().for_each(|t| out.extend_from_slice(t));
    out.extend_from_slice(cola);
    Ok(out)
}

pub fn descomprimir(z: &[u8]) -> Result<Vec<u8>> {
    if z.len() < CABECERA + 1 || &z[..8] != MAGIA || z[8] > 1 {
        return Err(mal("no es un TSDF comprimido de ESCANER-3D"));
    }
    let n = u32::from_le_bytes(z[37..41].try_into().unwrap()) as usize;
    let cuantos = n.div_ceil(TROZO);
    let mut resto = &z[41..];
    if resto.len() < cuantos.saturating_mul(4) {
        return Err(mal("fichero incompleto"));
    }
    let (tabla, mut datos) = resto.split_at(4 * cuantos);
    resto = tabla;
    let mut trozos = Vec::with_capacity(cuantos);
    for (i, l) in resto.chunks_exact(4).enumerate() {
        let l = u32::from_le_bytes(l.try_into().unwrap()) as usize;
        if l > datos.len() {
            return Err(mal("fichero incompleto"));
        }
        let (a, b) = datos.split_at(l);
        trozos.push((a, TROZO.min(n - i * TROZO)));
        datos = b;
    }
    let bloques: Vec<Vec<u8>> = trozos.into_par_iter().map(|(t, k)| descomprimir_trozo(t, k, z[8] == 1)).collect::<Result<_>>()?;
    let mut out = MAGIA_TSDF.to_vec();
    out.extend_from_slice(&z[9..41]);
    bloques.iter().for_each(|b| out.extend_from_slice(b));
    // Lo que quede detrás del último trozo es la sección de caras.
    out.extend_from_slice(datos);
    Ok(out)
}

/// Escribe aparte y renombra: si la app se cierra a medias no queda un fichero roto.
fn escribir(ruta: &Path, datos: &[u8]) -> Result<()> {
    let tmp = ruta.with_extension("parcial");
    std::fs::write(&tmp, datos)?;
    std::fs::rename(tmp, ruta)
}

unsafe fn pasar(de: *const std::ffi::c_char, a: *const std::ffi::c_char, f: impl FnOnce(&[u8]) -> Result<Vec<u8>>) -> i64 {
    if de.is_null() || a.is_null() {
        return -1;
    }
    let (Ok(de), Ok(a)) = (unsafe { (std::ffi::CStr::from_ptr(de).to_str(), std::ffi::CStr::from_ptr(a).to_str()) }) else { return -1 };
    std::fs::read(de).and_then(|b| f(&b)).and_then(|z| escribir(Path::new(a), &z).map(|_| z.len() as i64)).unwrap_or(-1)
}

/// Comprime `tsdf.bin`. `perdida` ≠ 0: redondea por debajo del ruido del LiDAR. Devuelve los octetos escritos, o −1.
///
/// # Safety
/// Rutas UTF-8 terminadas en NUL.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_tsdf_comprimir(tsdf: *const std::ffi::c_char, salida: *const std::ffi::c_char, perdida: u8) -> i64 {
    unsafe { pasar(tsdf, salida, |b| comprimir(b, perdida != 0)) }
}

/// Deshace `esc_tsdf_comprimir`; el resultado se abre con `esc_scanner_load`. Devuelve los octetos escritos, o −1.
///
/// # Safety
/// Rutas UTF-8 terminadas en NUL.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_tsdf_descomprimir(comprimido: *const std::ffi::c_char, salida: *const std::ffi::c_char) -> i64 {
    unsafe { pasar(comprimido, salida, descomprimir) }
}
