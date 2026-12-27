//! Compartir en un solo archivo `.html`: se abre con cualquier navegador, sin conexión y sin instalar nada. Dentro van el visor (html/visor.html, WebGL 2, propio) y los
//! datos en nuestros formatos: `.esc3d`, `.foto3d` o un recorrido 360. WebGPU no serviría: los navegadores no lo dan al abrir un archivo del disco.

use crate::mesh::Mesh;
use std::ffi::{CStr, c_char};
use std::path::Path;

const VISOR: &str = include_str!("html/visor.html");

fn base64(b: &[u8]) -> String {
    const A: &[u8; 64] = b"ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    let mut s = Vec::with_capacity(b.len().div_ceil(3) * 4);
    for c in b.chunks(3) {
        let v = (c[0] as u32) << 16 | (*c.get(1).unwrap_or(&0) as u32) << 8 | *c.get(2).unwrap_or(&0) as u32;
        for k in 0..4 { s.push(if k <= c.len() { A[(v >> (18 - 6 * k)) as usize & 63] } else { b'=' }) }
    }
    String::from_utf8(s).unwrap()
}

/// El título lo escribe el usuario: que no pueda meter etiquetas.
fn limpio(t: &str) -> String {
    t.chars().filter(|c| !c.is_control()).take(120).fold(String::new(), |mut s, c| {
        match c { '&' => s.push_str("&amp;"), '<' => s.push_str("&lt;"), '>' => s.push_str("&gt;"), '"' => s.push_str("&quot;"), '\'' => s.push_str("&#39;"), '{' => s.push_str("&#123;"), _ => s.push(c) }
        s
    })
}

fn pagina(tipo: &str, titulo: &str, datos: &[Vec<u8>]) -> String {
    let d: String = datos.iter().enumerate().map(|(i, b)| format!("<script type=\"text/plain\" id=\"d{i}\">{}</script>\n", base64(b))).collect();
    VISOR.replace("{{TITULO}}", &limpio(titulo)).replace("{{TIPO}}", tipo).replace("{{DATOS}}", &d)
}

/// `.esc3d`, `.foto3d` o la carpeta de un recorrido.
pub fn de_archivo(entrada: &Path, titulo: &str) -> Result<String, String> {
    let lee = |p: &Path| std::fs::read(p).map_err(|e| format!("{}: {e}", p.display()));
    if entrada.is_dir() {
        let indice = lee(&entrada.join("recorrido.json"))?;
        let v = String::from_utf8_lossy(&indice);
        // `"archivo":"pano_000"`, en orden.
        let nombres: Vec<&str> = v.split("\"archivo\":\"").skip(1).filter_map(|s| s.split('"').next()).filter(|n| n.chars().all(|c| c.is_ascii_alphanumeric() || c == '_')).collect();
        if nombres.is_empty() { return Err("el recorrido no tiene puntos".into()) }
        // Que se pueda enviar: con muchos puntos, algo más pequeños.
        let ancho = if nombres.len() > 6 { 3072 } else { 4096 };
        let mut datos = vec![indice.clone()];
        for n in nombres {
            let b = lee(&entrada.join(format!("{n}.jpg")))?;
            let i = crate::textura::lee_jpeg_bytes(b.clone())?;
            if i.w <= ancho { datos.push(b); continue }
            let (w, h) = (ancho, i.h * ancho / i.w);
            let mut o = vec![0u8; w * h * 3];
            for y in 0..h {
                let (y0, y1) = (y * i.h / h, ((y + 1) * i.h).div_ceil(h).min(i.h));
                for x in 0..w {
                    let (x0, x1) = (x * i.w / w, ((x + 1) * i.w).div_ceil(w).min(i.w));
                    let mut s = [0u32; 3];
                    for v in y0..y1 { for u in x0..x1 { for k in 0..3 { s[k] += i.rgb[(v * i.w + u) * 3 + k] as u32 } } }
                    for k in 0..3 { o[(y * w + x) * 3 + k] = (s[k] / ((y1 - y0) * (x1 - x0)) as u32) as u8 }
                }
            }
            datos.push(crate::glb::jpeg(&o, w, h, 82).map_err(|e| e.to_string())?);
        }
        return Ok(pagina("recorrido", titulo, &datos));
    }
    let b = lee(entrada)?;
    let tipo = if b.starts_with(b"ESC3D1") { "modelo" } else if b.starts_with(b"FOTO3D1") { "foto" } else { return Err("no es un modelo ni una foto 3D".into()) };
    Ok(pagina(tipo, titulo, &[b]))
}

/// Una malla sin fotos, con sus colores por vértice: u32 vértices y triángulos, f32 esquina ×3 y paso, y con deflate (u32 largo abierto y cerrado) x, y, z de 16 bits,
/// r, g, b e índices de 32.
pub fn de_malla(m: &Mesh, titulo: &str) -> Result<String, String> {
    if m.indices.is_empty() { return Err("la malla está vacía".into()) }
    let (mut lo, mut hi) = ([f32::MAX; 3], [f32::MIN; 3]);
    for p in &m.positions { for k in 0..3 { lo[k] = lo[k].min(p[k]); hi[k] = hi[k].max(p[k]) } }
    let paso = ((0..3).map(|k| hi[k] - lo[k]).fold(0.0, f32::max) / 65535.0).max(1e-9);
    let mut d: Vec<u8> = vec![];
    for k in 0..3 { d.extend(m.positions.iter().flat_map(|p| (((p[k] - lo[k]) / paso).round() as u16).to_le_bytes())) }
    // Sin color, o todo negro porque el escaneo se hizo sin él.
    let gris = m.colors.len() != m.positions.len() || m.colors.iter().all(|c| *c == [0; 3]);
    for k in 0..3 { if gris { d.resize(d.len() + m.positions.len(), 180) } else { d.extend(m.colors.iter().map(|c| c[k])) } }
    d.extend(m.indices.iter().flat_map(|i| i.to_le_bytes()));
    let mut b: Vec<u8> = [m.positions.len() as u32, m.indices.len() as u32 / 3].iter().flat_map(|v| v.to_le_bytes()).collect();
    lo.iter().chain([&paso]).for_each(|v| b.extend(v.to_le_bytes()));
    let z = miniz_oxide::deflate::compress_to_vec(&d, 7);
    b.extend((d.len() as u32).to_le_bytes());
    b.extend((z.len() as u32).to_le_bytes());
    b.extend(z);
    Ok(pagina("malla", titulo, &[b]))
}

fn texto<'a>(p: *const c_char) -> Option<&'a str> {
    if p.is_null() { None } else { unsafe { CStr::from_ptr(p) }.to_str().ok() }
}

/// # Safety
/// Textos UTF-8 acabados en cero (`entrada` y `error` pueden ser NULL); `malla`, de este núcleo o NULL; `error` tiene `cabe` bytes.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_html(entrada: *const c_char, malla: *const crate::ffi::EscMesh, titulo: *const c_char, salida: *const c_char, error: *mut c_char, cabe: usize) -> i32 {
    let hace = || -> Result<(), String> {
        let t = texto(titulo).unwrap_or("Escaneo 3D");
        let h = match (texto(entrada), malla.is_null()) {
            (Some(e), _) => de_archivo(Path::new(e), t)?,
            (None, false) => de_malla(unsafe { &(*malla).mesh }, t)?,
            _ => return Err("no hay nada que compartir".into()),
        };
        std::fs::write(texto(salida).ok_or("falta la ruta")?, h).map_err(|e| e.to_string())
    };
    match hace() {
        Ok(()) => 0,
        Err(e) => {
            if !error.is_null() && cabe > 0 {
                let n = (0..=e.len().min(cabe - 1)).rev().find(|n| e.is_char_boundary(*n)).unwrap_or(0);
                unsafe { std::ptr::copy_nonoverlapping(e.as_ptr(), error.cast(), n); *error.add(n) = 0 }
            }
            -1
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn base64_como_todos() {
        assert_eq!(["", "f", "fo", "foo", "foob"].map(|s| base64(s.as_bytes())), ["", "Zg==", "Zm8=", "Zm9v", "Zm9vYg=="]);
    }

    #[test]
    fn el_titulo_no_puede_meter_codigo() {
        let m = Mesh { positions: vec![[0.0; 3], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]], normals: vec![], colors: vec![], indices: vec![0, 1, 2] };
        let h = de_malla(&m, "<script>alert(1)</script> {{DATOS}}").unwrap();
        assert!(!h.contains("<script>alert") && !h.contains("{{"));
    }
}
