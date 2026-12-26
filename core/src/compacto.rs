//! Formato propio de los modelos con fotos, `.esc3d`: lo mismo que el USDZ, en una fracción del tamaño. Es para guardar; para compartir se convierte.
//!
//! Posiciones a décimas de milímetro y UV a cuartos de texel, en enteros. Cada vértice nuevo se predice con la regla del paralelogramo (Touma y Gotsman, 1998)
//! a partir del triángulo vecino y solo se guarda la diferencia. Los vértices repetidos en las costuras del atlas apuntan a la posición ya guardada. Todo, con
//! deflate; la imagen, tal cual en JPEG.

use crate::glb::MallaTexturizada;
use rustc_hash::FxHashMap;
use std::ffi::{CStr, c_char};
use std::path::Path;

const MARCA: &[u8; 8] = b"ESC3D1\n\0";
/// Metros por paso.
const PASO: f32 = 1e-4;
/// Pasos por texel.
const SUB: f32 = 4.0;
/// Tope de lo que se acepta al leer: un archivo dañado no debe pedir gigas.
const MAX: usize = 60_000_000;

fn mete(s: &mut Vec<u8>, v: i64) {
    let mut u = ((v << 1) ^ (v >> 63)) as u64;
    while u > 127 {
        s.push(u as u8 | 128);
        u >>= 7;
    }
    s.push(u as u8);
}

struct Lector<'a>(&'a [u8]);
impl Lector<'_> {
    fn saca(&mut self) -> Option<i64> {
        let mut u = 0u64;
        for k in 0..10 {
            let (&b, r) = self.0.split_first()?;
            self.0 = r;
            u |= ((b & 127) as u64) << (7 * k);
            if b < 128 {
                return Some((u >> 1) as i64 ^ -((u & 1) as i64));
            }
        }
        None
    }
}

/// Lo ya visto, igual al escribir que al leer: de ahí sale la predicción.
#[derive(Default)]
struct Visto {
    /// Posición y UV de cada vértice.
    v: Vec<[i64; 5]>,
    /// Arista → vértice de enfrente.
    enfrente: FxHashMap<(u32, u32), u32>,
}
impl Visto {
    /// `t`: el triángulo, con los vértices que ya se conocen (los demás, None).
    fn predice(&self, t: [Option<u32>; 3], k: usize) -> [i64; 5] {
        let v = |i: u32| self.v[i as usize];
        match (t[(k + 1) % 3], t[(k + 2) % 3]) {
            (Some(a), Some(b)) => match self.enfrente.get(&(a.min(b), a.max(b))) {
                Some(&o) => std::array::from_fn(|i| v(a)[i] + v(b)[i] - v(o)[i]),
                None => std::array::from_fn(|i| (v(a)[i] + v(b)[i]).div_euclid(2)),
            },
            (Some(a), None) | (None, Some(a)) => v(a),
            _ => self.v.last().copied().unwrap_or_default(),
        }
    }
    fn cierra(&mut self, t: [u32; 3]) {
        for k in 0..3 {
            let (a, b) = (t[(k + 1) % 3], t[(k + 2) % 3]);
            self.enfrente.insert((a.min(b), a.max(b)), t[k]);
        }
    }
}

impl MallaTexturizada {
    /// `jpg`: el atlas ya comprimido.
    pub fn esc3d(&self, jpg: &[u8]) -> Vec<u8> {
        let lo: [f32; 3] = std::array::from_fn(|k| self.posiciones.iter().map(|p| p[k]).fold(f32::MAX, f32::min));
        let lo = if self.posiciones.is_empty() { [0.0; 3] } else { lo };
        let (w, h) = (self.ancho as f32 * SUB, self.alto as f32 * SUB);
        let entero = |i: u32| -> [i64; 5] {
            let (p, t) = (self.posiciones[i as usize], self.uv[i as usize]);
            let q: [i64; 3] = std::array::from_fn(|k| ((p[k] - lo[k]) / PASO).round() as i64);
            [q[0], q[1], q[2], (t[0] * w).round() as i64, (t[1] * h).round() as i64]
        };
        // Índices, repetidas, x·y·z y u·v: cada cosa con las suyas se comprime mejor.
        let mut s: [Vec<u8>; 4] = Default::default();
        let mut visto = Visto::default();
        let mut nuevo: Vec<u32> = vec![u32::MAX; self.posiciones.len()];
        let mut donde: FxHashMap<[i64; 3], u32> = FxHashMap::default();
        for t in self.indices.chunks_exact(3) {
            let mut c = [None; 3];
            for k in 0..3 {
                let (i, n) = (t[k] as usize, visto.v.len() as u32);
                if nuevo[i] != u32::MAX {
                    mete(&mut s[0], (n - nuevo[i]) as i64);
                    c[k] = Some(nuevo[i]);
                    continue;
                }
                mete(&mut s[0], 0);
                let (q, r) = (entero(t[k]), visto.predice(c, k));
                let id = donde.len() as u32;
                match donde.entry([q[0], q[1], q[2]]) {
                    std::collections::hash_map::Entry::Occupied(e) => mete(&mut s[1], (id - e.get()) as i64),
                    std::collections::hash_map::Entry::Vacant(e) => {
                        e.insert(id);
                        mete(&mut s[1], 0);
                        (0..3).for_each(|k| mete(&mut s[2], q[k] - r[k]));
                    }
                }
                (3..5).for_each(|k| mete(&mut s[3], q[k] - r[k]));
                visto.v.push(q);
                nuevo[i] = n;
                c[k] = Some(n);
            }
            visto.cierra(c.map(Option::unwrap));
        }
        let mut out = MARCA.to_vec();
        for v in [self.indices.len() as u32 / 3, visto.v.len() as u32, self.ancho as u32, self.alto as u32] {
            out.extend(v.to_le_bytes());
        }
        lo.iter().for_each(|v| out.extend(v.to_le_bytes()));
        for b in &s {
            let z = miniz_oxide::deflate::compress_to_vec(b, 8);
            out.extend((b.len() as u32).to_le_bytes());
            out.extend((z.len() as u32).to_le_bytes());
            out.extend(z);
        }
        out.extend((jpg.len() as u32).to_le_bytes());
        out.extend(jpg);
        out
    }

    /// La malla (sin atlas descomprimido) y su JPEG. None si el archivo no vale.
    pub fn lee_esc3d(b: &[u8]) -> Option<(Self, Vec<u8>)> {
        fn trae<'a>(b: &mut &'a [u8], n: usize) -> Option<&'a [u8]> {
            let (a, r) = b.split_at_checked(n)?;
            *b = r;
            Some(a)
        }
        fn num(b: &mut &[u8]) -> Option<u32> {
            Some(u32::from_le_bytes(trae(b, 4)?.try_into().ok()?))
        }
        let mut b = b.strip_prefix(MARCA)?;
        let (nt, nv, ancho, alto) = (num(&mut b)? as usize, num(&mut b)? as usize, num(&mut b)? as usize, num(&mut b)? as usize);
        if nt > MAX || nv > MAX || nv > nt * 3 || ancho == 0 || alto == 0 {
            return None;
        }
        let lo = [f32::from_bits(num(&mut b)?), f32::from_bits(num(&mut b)?), f32::from_bits(num(&mut b)?)];
        let mut s: Vec<Vec<u8>> = Vec::new();
        for _ in 0..4 {
            let (n, z) = (num(&mut b)? as usize, num(&mut b)? as usize);
            if n > nt.max(1) * 90 {
                return None;
            }
            let d = miniz_oxide::inflate::decompress_to_vec_with_limit(trae(&mut b, z)?, n).ok()?;
            (d.len() == n).then_some(())?;
            s.push(d);
        }
        let n = num(&mut b)? as usize;
        let jpg = trae(&mut b, n)?.to_vec();
        let [mut idx, mut rep, mut xyz, mut st] = [0, 1, 2, 3].map(|k| Lector(&s[k]));
        let (mut visto, mut sitios, mut indices) = (Visto::default(), Vec::<[i64; 3]>::new(), Vec::new());
        for _ in 0..nt {
            let mut c = [None; 3];
            for k in 0..3 {
                let n = visto.v.len() as i64;
                let atras = idx.saca()?;
                if atras != 0 {
                    c[k] = Some(u32::try_from(n - atras).ok().filter(|&i| (i as i64) < n)?);
                    continue;
                }
                (n < nv as i64).then_some(())?;
                let r = visto.predice(c, k);
                let atras = rep.saca()?;
                let p = if atras == 0 {
                    let p = [r[0].checked_add(xyz.saca()?)?, r[1].checked_add(xyz.saca()?)?, r[2].checked_add(xyz.saca()?)?];
                    sitios.push(p);
                    p
                } else {
                    *sitios.get(usize::try_from((sitios.len() as i64).checked_sub(atras)?).ok()?)?
                };
                let q = [p[0], p[1], p[2], r[3].checked_add(st.saca()?)?, r[4].checked_add(st.saca()?)?];
                // Un archivo dañado no debe desbordar la predicción siguiente.
                q.iter().all(|v| v.abs() < 1 << 40).then_some(())?;
                visto.v.push(q);
                c[k] = Some(n as u32);
            }
            let t = [c[0]?, c[1]?, c[2]?];
            visto.cierra(t);
            indices.extend(t);
        }
        (visto.v.len() == nv).then_some(())?;
        let (w, h) = (ancho as f32 * SUB, alto as f32 * SUB);
        let posiciones = visto.v.iter().map(|q| [0, 1, 2].map(|k| lo[k] + q[k] as f32 * PASO)).collect();
        let uv = visto.v.iter().map(|q| [q[3] as f32 / w, q[4] as f32 / h]).collect();
        Some((Self { posiciones, uv, indices, ancho, alto, atlas: Vec::new() }, jpg))
    }
}

/// Modelo abierto para pintarlo.
pub struct EscModelo {
    malla: MallaTexturizada,
    jpg: Vec<u8>,
}

fn texto<'a>(p: *const c_char) -> Option<&'a str> {
    if p.is_null() { None } else { unsafe { CStr::from_ptr(p) }.to_str().ok() }
}

fn abre(ruta: *const c_char) -> Option<EscModelo> {
    let (malla, jpg) = MallaTexturizada::lee_esc3d(&std::fs::read(texto(ruta)?).ok()?)?;
    Some(EscModelo { malla, jpg })
}

#[repr(C)]
pub struct EscModeloDatos {
    pub posiciones: *const f32,
    pub uv: *const f32,
    pub indices: *const u32,
    pub vertices: u32,
    pub triangulos: u32,
    pub jpg: *const u8,
    pub jpg_bytes: usize,
}

/// # Safety
/// `ruta`, UTF-8 acabado en cero, o NULL.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_modelo_abre(ruta: *const c_char) -> *mut EscModelo {
    abre(ruta).map_or(std::ptr::null_mut(), |m| Box::into_raw(Box::new(m)))
}

/// # Safety
/// `m` viene de `esc_modelo_abre` y no se vuelve a usar. NULL vale.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_modelo_free(m: *mut EscModelo) {
    if !m.is_null() {
        drop(unsafe { Box::from_raw(m) });
    }
}

/// # Safety
/// `m` viene de `esc_modelo_abre`; `sale` se puede escribir. Los punteros viven hasta `esc_modelo_free`.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_modelo_datos(m: *const EscModelo, sale: *mut EscModeloDatos) {
    let m = unsafe { &*m };
    let d = EscModeloDatos {
        posiciones: m.malla.posiciones.as_ptr().cast(),
        uv: m.malla.uv.as_ptr().cast(),
        indices: m.malla.indices.as_ptr(),
        vertices: m.malla.posiciones.len() as u32,
        triangulos: m.malla.indices.len() as u32 / 3,
        jpg: m.jpg.as_ptr(),
        jpg_bytes: m.jpg.len(),
    };
    unsafe { sale.write(d) };
}

/// De `.esc3d` a `.usdz` o `.glb`, para compartir. 0, o -1.
/// # Safety
/// Rutas UTF-8 acabadas en cero, o NULL.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_modelo_convierte(ruta: *const c_char, salida: *const c_char) -> i32 {
    let hecho = || Some(abre(ruta)?).and_then(|m| m.malla.escribe(Path::new(texto(salida)?), &m.jpg).ok());
    if hecho().is_some() { 0 } else { -1 }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn ondas(n: u32) -> MallaTexturizada {
        let mut m = MallaTexturizada { ancho: 1024, alto: 512, ..Default::default() };
        // Dos trozos del atlas que comparten las posiciones de la costura.
        for trozo in 0..2u32 {
            let base = m.posiciones.len() as u32;
            for j in 0..=n {
                for i in 0..=n {
                    let (x, y) = ((i + trozo * n) as f32 * 0.003 - 1.0, j as f32 * 0.003);
                    m.posiciones.push([x, y, 0.01 * (x * 20.0).sin() * (y * 30.0).cos()]);
                    m.uv.push([(i as f32 / n as f32 + trozo as f32) * 0.49, j as f32 / n as f32 * 0.98]);
                }
            }
            for j in 0..n {
                for i in 0..n {
                    let a = base + j * (n + 1) + i;
                    m.indices.extend([a, a + 1, a + n + 1, a + n + 1, a + 1, a + n + 2]);
                }
            }
        }
        m
    }

    #[test]
    fn ida_y_vuelta() {
        let m = ondas(60);
        let b = m.esc3d(b"foto");
        let (r, jpg) = MallaTexturizada::lee_esc3d(&b).unwrap();
        assert_eq!((jpg.as_slice(), r.indices.len(), r.ancho, r.alto), (&b"foto"[..], m.indices.len(), 1024, 512));
        for (a, b) in m.indices.iter().zip(&r.indices) {
            let (a, b) = (*a as usize, *b as usize);
            assert!((0..3).all(|k| (m.posiciones[a][k] - r.posiciones[b][k]).abs() < 0.6 * PASO));
            assert!((m.uv[a][0] - r.uv[b][0]).abs() * 1024.0 < 0.13 && (m.uv[a][1] - r.uv[b][1]).abs() * 512.0 < 0.13);
        }
        // La costura no se abre: posiciones idénticas, no solo parecidas.
        let distintas: std::collections::HashSet<_> = r.posiciones.iter().map(|p| p.map(f32::to_bits)).collect();
        assert_eq!(distintas.len(), 61 * 121);
        assert!(b.len() * 8 < m.usdz(b"foto").len(), "{} {}", b.len(), m.usdz(b"foto").len());
    }

    #[test]
    fn un_archivo_roto_no_rompe_nada() {
        let b = ondas(12).esc3d(b"foto");
        assert!((0..b.len()).all(|n| MallaTexturizada::lee_esc3d(&b[..n]).is_none()));
        for i in 0..b.len() {
            let mut c = b.clone();
            c[i] ^= 0x5a;
            if let Some((m, _)) = MallaTexturizada::lee_esc3d(&c) {
                assert!(m.indices.iter().all(|&i| (i as usize) < m.posiciones.len()));
            }
        }
        assert!(MallaTexturizada::lee_esc3d(&MallaTexturizada { ancho: 1, alto: 1, ..Default::default() }.esc3d(b"")).is_some());
    }
}
