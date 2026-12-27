//! Compartir en un solo archivo `.html`: se abre con cualquier navegador, sin conexión y sin instalar nada. Dentro van el visor (html/visor.html, WebGL 2, propio) y los
//! datos en nuestros formatos: `.esc3d`, `.foto3d`, un recorrido 360 o una escena de gaussianas (escena_html.rs). Es el formato único para compartir: la app lo vuelve a abrir (`desempaca`). WebGPU no serviría: los navegadores no lo dan al abrir un archivo del disco.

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

/// `cartel`: miniatura JPEG que se ve mientras se abre, o donde la página no puede ejecutarse (la vista previa del iPhone).
fn pagina(tipo: &str, titulo: &str, cartel: Option<Vec<u8>>, datos: &[Vec<u8>]) -> String {
    let d: String = datos.iter().enumerate().map(|(i, b)| format!("<script type=\"text/plain\" id=\"d{i}\">{}</script>\n", base64(b))).collect();
    VISOR.replace("{{TITULO}}", &limpio(titulo)).replace("{{TIPO}}", tipo).replace("{{CARTEL}}", &cartel.map_or(String::new(), |c| format!("<img id=\"cartel\" alt=\"\" src=\"data:image/jpeg;base64,{}\">", base64(&c)))).replace("{{DATOS}}", &d)
}

/// `.esc3d`, `.foto3d`, la carpeta de un recorrido o el `.ply` de una escena de gaussianas (el recorrido de las cámaras, al lado: `escena_html::camaras`).
pub fn de_archivo(entrada: &Path, titulo: &str) -> Result<String, String> {
    let lee = |p: &Path| std::fs::read(p).map_err(|e| format!("{}: {e}", p.display()));
    let cartel = entrada.parent().and_then(|p| std::fs::read(p.join("miniatura.jpg")).ok()).filter(|c| c.starts_with(&[0xff, 0xd8]));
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
        return Ok(pagina("recorrido", titulo, cartel, &datos));
    }
    let b = lee(entrada)?;
    if crate::escena_html::es_escena(&b) {
        let ply = crate::splat_ply::PlyVertices::parse(&b).map_err(|e| e.to_string())?;
        drop(b);
        let e = crate::escena_html::lee(&ply, crate::escena_html::camaras(entrada)?, crate::escena_html::TOPE)?;
        return Ok(pagina("escena", titulo, cartel, &[crate::escena_html::empaqueta(&e)]));
    }
    let tipo = if b.starts_with(b"ESC3D1") { "modelo" } else if b.starts_with(b"FOTO3D1") { "foto" } else { return Err("no es un modelo, una foto 3D ni una escena".into()) };
    Ok(pagina(tipo, titulo, cartel, &[b]))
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
    Ok(pagina("malla", titulo, None, &[b]))
}

fn de_base64(s: &[u8]) -> Option<Vec<u8>> {
    let mut o = Vec::with_capacity(s.len() / 4 * 3);
    let (mut v, mut n) = (0u32, 0);
    for &c in s {
        let d = match c { b'A'..=b'Z' => c - b'A', b'a'..=b'z' => c - b'a' + 26, b'0'..=b'9' => c - b'0' + 52, b'+' => 62, b'/' => 63, b'=' => break, b' ' | b'\n' | b'\r' => continue, _ => return None };
        (v, n) = (v << 6 | d as u32, n + 6);
        if n >= 8 { n -= 8; o.push((v >> n) as u8) }
    }
    Some(o)
}

/// Lo contrario: de un `.html` nuestro, a los archivos de un escaneo en `carpeta`. Devuelve qué era y su título. No se fía del archivo: puede venir de cualquiera.
pub fn desempaca(html: &str, carpeta: &Path) -> Result<(String, String), String> {
    let entre = |s: &str, a: &str, b: &str| -> Option<String> { let i = s.find(a)? + a.len(); Some(s[i..i + s[i..].find(b)?].to_string()) };
    let ajeno = || "no es un archivo compartido desde esta app".to_string();
    let tipo = entre(html, "const TIPO=\"", "\"").ok_or_else(ajeno)?;
    let titulo = entre(html, "<title>", "</title>").unwrap_or_default().replace("&lt;", "<").replace("&gt;", ">").replace("&quot;", "\"").replace("&#39;", "'").replace("&#123;", "{").replace("&amp;", "&");
    let dato = |i: usize| entre(html, &format!("<script type=\"text/plain\" id=\"d{i}\">"), "</script>").and_then(|t| de_base64(t.as_bytes()));
    let mal = |e: std::io::Error| e.to_string();
    let uno = dato(0).ok_or_else(ajeno)?;
    std::fs::create_dir_all(carpeta).map_err(mal)?;
    match tipo.as_str() {
        "modelo" => {
            let (m, _) = crate::glb::MallaTexturizada::lee_esc3d(&uno).ok_or("el modelo está dañado")?;
            std::fs::write(carpeta.join("modelo_fotos.esc3d"), &uno).map_err(mal)?;
            // La malla, para medir y recortar.
            let gris = vec![[180; 3]; m.posiciones.len()];
            let mut malla = Mesh { positions: m.posiciones, normals: vec![], colors: gris, indices: m.indices };
            malla.recompute_normals();
            malla.write_ply(carpeta.join("malla.ply")).map_err(mal)?;
        }
        "foto" => {
            if !uno.starts_with(b"FOTO3D1") { return Err("la foto 3D está dañada".into()) }
            std::fs::write(carpeta.join("foto.foto3d"), &uno).map_err(mal)?;
        }
        "malla" => {
            let u = |i: usize| uno.get(i..i + 4).map(|b| u32::from_le_bytes(b.try_into().unwrap()));
            let f = |i: usize| u(i).map(f32::from_bits);
            let lee = || -> Option<Mesh> {
                let (nv, nt, largo, z) = (u(0)? as usize, u(4)? as usize, u(24)? as usize, u(28)? as usize);
                let (lo, paso) = ([f(8)?, f(12)?, f(16)?], f(20)?);
                if nv > 60_000_000 || nt > 60_000_000 || largo != nv * 9 + nt * 12 { return None }
                let d = miniz_oxide::inflate::decompress_to_vec_with_limit(uno.get(32..32 + z)?, largo).ok().filter(|d| d.len() == largo)?;
                let q = |k: usize, i: usize| lo[k] + u16::from_le_bytes([d[(k * nv + i) * 2], d[(k * nv + i) * 2 + 1]]) as f32 * paso;
                let indices: Vec<u32> = d[nv * 9..].chunks_exact(4).map(|b| u32::from_le_bytes(b.try_into().unwrap())).collect();
                if indices.iter().any(|&i| i as usize >= nv) { return None }
                Some(Mesh { positions: (0..nv).map(|i| [q(0, i), q(1, i), q(2, i)]).collect(), normals: vec![], colors: (0..nv).map(|i| [0, 1, 2].map(|k| d[nv * 6 + k * nv + i])).collect(), indices })
            };
            let mut m = lee().ok_or("la malla está dañada")?;
            m.recompute_normals();
            m.write_ply(carpeta.join("malla.ply")).map_err(mal)?;
        }
        "recorrido" => {
            let texto = String::from_utf8(uno).map_err(|_| "el recorrido está dañado")?;
            let nombres: Vec<String> = texto.split("\"archivo\":\"").skip(1).filter_map(|s| s.split('"').next()).map(String::from).collect();
            // Los nombres vienen de fuera: nada de rutas.
            if nombres.is_empty() || nombres.len() > 500 || nombres.iter().any(|n| n.is_empty() || !n.chars().all(|c| c.is_ascii_alphanumeric() || c == '_')) { return Err("el recorrido está dañado".into()) }
            let d = carpeta.join("recorrido");
            std::fs::create_dir_all(&d).map_err(mal)?;
            for (i, n) in nombres.iter().enumerate() {
                let j = dato(i + 1).filter(|j| j.starts_with(&[0xff, 0xd8])).ok_or("faltan fotos en el recorrido")?;
                std::fs::write(d.join(format!("{n}.jpg")), j).map_err(mal)?;
                // Las distancias no viajan: una esfera lisa de 3 m, que se ve igual.
                let mut p: Vec<u8> = [16u32, 8].iter().flat_map(|v| v.to_le_bytes()).collect();
                p.extend(std::iter::repeat_n(3.0f32.to_le_bytes(), 128).flatten());
                std::fs::write(d.join(format!("{n}.prof")), p).map_err(mal)?;
            }
            std::fs::write(d.join("recorrido.json"), texto).map_err(mal)?;
        }
        "escena" => {
            let e = crate::escena_html::desempaqueta(&uno).ok_or("la escena está dañada")?;
            crate::escena_html::escribe(&e, carpeta).map_err(mal)?;
        }
        _ => return Err("lo ha hecho una versión más nueva de la app".into()),
    }
    if let Some(c) = entre(html, "id=\"cartel\" alt=\"\" src=\"data:image/jpeg;base64,", "\"").and_then(|t| de_base64(t.as_bytes())) { let _ = std::fs::write(carpeta.join("miniatura.jpg"), c); }
    if !titulo.is_empty() { let _ = std::fs::write(carpeta.join("nombre.txt"), &titulo); }
    Ok((tipo, titulo))
}

/// # Safety
/// Rutas UTF-8 acabadas en cero; `error` tiene `cabe` bytes o es NULL.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_html_abre(html: *const c_char, carpeta: *const c_char, error: *mut c_char, cabe: usize) -> i32 {
    let hace = || {
        let t = std::fs::read_to_string(texto(html).ok_or("falta la ruta")?).map_err(|e| e.to_string())?;
        desempaca(&t, Path::new(texto(carpeta).ok_or("falta la ruta")?))
    };
    match hace() { Ok(_) => 0, Err(e) => { unsafe { avisa(error, cabe, &e) }; -1 } }
}

unsafe fn avisa(error: *mut c_char, cabe: usize, e: &str) {
    if error.is_null() || cabe == 0 { return }
    let n = (0..=e.len().min(cabe - 1)).rev().find(|n| e.is_char_boundary(*n)).unwrap_or(0);
    unsafe { std::ptr::copy_nonoverlapping(e.as_ptr(), error.cast(), n); *error.add(n) = 0 }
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
            unsafe { avisa(error, cabe, &e) };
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
    fn ida_y_vuelta_y_archivos_ajenos() {
        let d = std::env::temp_dir().join(format!("esc-html-{}", std::process::id()));
        let m = Mesh { positions: vec![[0.0; 3], [1.0, 0.0, 0.0], [0.0, 1.0, 0.5]], normals: vec![], colors: vec![[9, 8, 7]; 3], indices: vec![0, 1, 2] };
        let (tipo, titulo) = desempaca(&de_malla(&m, "Mesa & <silla>").unwrap(), &d).unwrap();
        let r = Mesh::read_ply(d.join("malla.ply").to_str().unwrap()).unwrap();
        assert_eq!((tipo.as_str(), titulo.as_str(), r.indices.len(), r.colors[1]), ("malla", "Mesa & <silla>", 3, [9, 8, 7]));
        assert!((r.positions[2][2] - 0.5).abs() < 1e-4);
        assert!(desempaca("<html>hola</html>", &d).is_err());
        // Un recorrido con una ruta en el nombre no puede escribir fuera.
        let malo = pagina("recorrido", "x", None, &[br#"{"paradas":[{"archivo":"../../fuera"}]}"#.to_vec(), vec![0xff, 0xd8]]);
        assert!(desempaca(&malo, &d).is_err());
        let _ = std::fs::remove_dir_all(d);
    }

    #[test]
    fn una_escena_va_y_vuelve_con_su_recorrido() {
        let d = std::env::temp_dir().join(format!("esc-html-escena-{}", std::process::id()));
        let vuelta = d.join("vuelta");
        std::fs::create_dir_all(&d).unwrap();
        crate::escena_html::escribe(&crate::escena_html::tests::pasillo(), &d).unwrap();
        let ply = d.join("splat.ply");
        let h = de_archivo(&ply, "Pasillo").unwrap();
        assert!(!h.contains("{{"));
        assert_eq!(desempaca(&h, &vuelta).unwrap(), ("escena".to_string(), "Pasillo".to_string()));
        // Lo que se abre se puede volver a compartir, y ya no pierde nada más.
        let otra = de_archivo(&vuelta.join("splat.ply"), "Pasillo").unwrap();
        assert!(otra.len().abs_diff(h.len()) < h.len() / 50);
        // Sin recorrido no hay por dónde pasear: se dice.
        std::fs::remove_file(d.join("camino.txt")).unwrap();
        assert!(de_archivo(&ply, "x").unwrap_err().contains("recorrido"));
        let _ = std::fs::remove_dir_all(d);
    }

    #[test]
    fn el_titulo_no_puede_meter_codigo() {
        let m = Mesh { positions: vec![[0.0; 3], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]], normals: vec![], colors: vec![], indices: vec![0, 1, 2] };
        let h = de_malla(&m, "<script>alert(1)</script> {{DATOS}}").unwrap();
        assert!(!h.contains("<script>alert") && !h.contains("{{"));
    }
}
