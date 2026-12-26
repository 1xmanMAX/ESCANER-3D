//! Exportación compacta de la malla con textura: GLB (glTF 2.0) y USDZ (AR Quick Look en iPhone).
//!
//! El GLB cuantiza posiciones y UV a 16 bits (`KHR_mesh_quantization`) y marca el material como sin
//! iluminar (`KHR_materials_unlit`): las fotos ya llevan la luz. El USDZ es un ZIP sin comprimir con los
//! ficheros alineados a 64 bytes, como pide la especificación de Pixar; no hace falta SceneKit.

use glam::Vec3;
use std::fmt::Write as _;
use std::io;
use std::path::Path;

/// Malla lista para exportar. Un vértice por esquina de trozo; `uv` con origen arriba a la izquierda.
#[derive(Default, Clone)]
pub struct MallaTexturizada {
    pub posiciones: Vec<[f32; 3]>,
    pub uv: Vec<[f32; 2]>,
    pub indices: Vec<u32>,
    pub ancho: usize,
    pub alto: usize,
    /// Atlas RGB8.
    pub atlas: Vec<u8>,
}

/// JPEG básico con crominancia a mitad de resolución. Con tablas de Huffman ajustadas `jpeg-encoder` separa los
/// canales en barridos y algunos lectores (zune-jpeg 0.5.15) devuelven basura; solo ahorraban un 3,5 %.
pub fn jpeg(rgb: &[u8], ancho: usize, alto: usize, calidad: u8) -> io::Result<Vec<u8>> {
    use jpeg_encoder::{ColorType, Encoder, SamplingFactor};
    let mal = |e: String| io::Error::new(io::ErrorKind::InvalidInput, e);
    if ancho > u16::MAX as usize || alto > u16::MAX as usize {
        return Err(mal("atlas demasiado grande".into()));
    }
    let mut out = Vec::new();
    let mut e = Encoder::new(&mut out, calidad);
    e.set_sampling_factor(SamplingFactor::F_2_2);
    e.encode(rgb, ancho as u16, alto as u16, ColorType::Rgb).map_err(|e| mal(e.to_string()))?;
    Ok(out)
}

impl MallaTexturizada {
    pub fn glb(&self, jpg: &[u8]) -> Vec<u8> {
        let (mut lo, mut hi) = (Vec3::MAX, Vec3::MIN);
        for p in &self.posiciones {
            (lo, hi) = (lo.min(Vec3::from(*p)), hi.max(Vec3::from(*p)));
        }
        if self.posiciones.is_empty() {
            (lo, hi) = (Vec3::ZERO, Vec3::ZERO);
        }
        // Misma escala en los tres ejes: 65535 pasos sobre el lado mayor (0,015 mm en un metro).
        let paso = ((hi - lo).max_element() / 65535.0).max(1e-9);
        let mut bin: Vec<u8> = Vec::new();
        let (mut qlo, mut qhi) = ([u16::MAX; 3], [0u16; 3]);
        for p in &self.posiciones {
            let q = ((Vec3::from(*p) - lo) / paso).round().to_array().map(|v| v as u16);
            for k in 0..3 {
                (qlo[k], qhi[k]) = (qlo[k].min(q[k]), qhi[k].max(q[k]));
                bin.extend(q[k].to_le_bytes());
            }
            bin.extend([0, 0]); // glTF exige alinear cada atributo a 4 bytes
        }
        let pos_fin = bin.len();
        for t in &self.uv {
            for v in t {
                bin.extend(((v.clamp(0.0, 1.0) * 65535.0).round() as u16).to_le_bytes());
            }
        }
        let uv_fin = bin.len();
        let cortos = self.posiciones.len() < 65535;
        for &i in &self.indices {
            if cortos {
                bin.extend((i as u16).to_le_bytes());
            } else {
                bin.extend(i.to_le_bytes());
            }
        }
        let idx_fin = bin.len();
        bin.resize(bin.len().next_multiple_of(4), 0);
        let img = bin.len();
        bin.extend(jpg);
        let total = bin.len();
        bin.resize(bin.len().next_multiple_of(4), 0);
        let (n, c) = (self.posiciones.len(), if cortos { 5123 } else { 5125 });
        let mut json = format!(
            r#"{{"asset":{{"version":"2.0","generator":"ESCANER-3D"}},"extensionsUsed":["KHR_mesh_quantization","KHR_materials_unlit"],"extensionsRequired":["KHR_mesh_quantization"],"scene":0,"scenes":[{{"nodes":[0]}}],"nodes":[{{"mesh":0,"translation":{:?},"scale":{:?}}}],"meshes":[{{"primitives":[{{"attributes":{{"POSITION":0,"TEXCOORD_0":1}},"indices":2,"material":0}}]}}],"materials":[{{"pbrMetallicRoughness":{{"baseColorTexture":{{"index":0}},"metallicFactor":0,"roughnessFactor":1}},"extensions":{{"KHR_materials_unlit":{{}}}}}}],"textures":[{{"source":0,"sampler":0}}],"samplers":[{{"magFilter":9729,"minFilter":9987,"wrapS":33071,"wrapT":33071}}],"images":[{{"bufferView":3,"mimeType":"image/jpeg"}}],"accessors":[{{"bufferView":0,"componentType":5123,"count":{n},"type":"VEC3","min":{qlo:?},"max":{qhi:?}}},{{"bufferView":1,"componentType":5123,"normalized":true,"count":{n},"type":"VEC2"}},{{"bufferView":2,"componentType":{c},"count":{},"type":"SCALAR"}}],"bufferViews":[{{"buffer":0,"byteOffset":0,"byteLength":{pos_fin},"byteStride":8,"target":34962}},{{"buffer":0,"byteOffset":{pos_fin},"byteLength":{},"target":34962}},{{"buffer":0,"byteOffset":{uv_fin},"byteLength":{},"target":34963}},{{"buffer":0,"byteOffset":{img},"byteLength":{}}}],"buffers":[{{"byteLength":{}}}]}}"#,
            lo.to_array(), [paso; 3], self.indices.len(), uv_fin - pos_fin, idx_fin - uv_fin, total - img, bin.len()
        );
        while json.len() % 4 != 0 {
            json.push(' ');
        }
        let mut out = Vec::with_capacity(28 + json.len() + bin.len());
        out.extend(b"glTF");
        for v in [2u32, (28 + json.len() + bin.len()) as u32, json.len() as u32] {
            out.extend(v.to_le_bytes());
        }
        out.extend(b"JSON");
        out.extend(json.as_bytes());
        out.extend((bin.len() as u32).to_le_bytes());
        out.extend(b"BIN\0");
        out.extend(bin);
        out
    }

    /// USDZ con la geometría en texto (`.usda`), que AR Quick Look admite.
    pub fn usdz(&self, jpg: &[u8]) -> Vec<u8> {
        let mut s = String::from(
            "#usda 1.0\n(\n    defaultPrim = \"Escaneo\"\n    metersPerUnit = 1\n    upAxis = \"Y\"\n)\n\n\
             def Xform \"Escaneo\" (\n    kind = \"component\"\n)\n{\n    def Mesh \"Malla\" (\n        prepend apiSchemas = [\"MaterialBindingAPI\"]\n    )\n    {\n",
        );
        let (mut lo, mut hi) = (Vec3::MAX, Vec3::MIN);
        for p in &self.posiciones {
            (lo, hi) = (lo.min(Vec3::from(*p)), hi.max(Vec3::from(*p)));
        }
        let lista = |s: &mut String, it: &mut dyn Iterator<Item = String>| {
            for (i, v) in it.enumerate() {
                if i > 0 {
                    s.push(',');
                }
                s.push_str(&v);
            }
        };
        let _ = writeln!(s, "        float3[] extent = [({}, {}, {}), ({}, {}, {})]", lo.x, lo.y, lo.z, hi.x, hi.y, hi.z);
        s.push_str("        int[] faceVertexCounts = [");
        lista(&mut s, &mut (0..self.indices.len() / 3).map(|_| "3".into()));
        s.push_str("]\n        int[] faceVertexIndices = [");
        lista(&mut s, &mut self.indices.iter().map(|i| i.to_string()));
        s.push_str("]\n        point3f[] points = [");
        lista(&mut s, &mut self.posiciones.iter().map(|p| format!("({:.5},{:.5},{:.5})", p[0], p[1], p[2])));
        s.push_str("]\n        texCoord2f[] primvars:st = [");
        lista(&mut s, &mut self.uv.iter().map(|t| format!("({:.6},{:.6})", t[0], 1.0 - t[1])));
        // La foto va en emisión y la difusa en negro: Quick Look no vuelve a iluminar lo ya iluminado.
        s.push_str(
            "] (\n            interpolation = \"vertex\"\n        )\n        uniform token subdivisionScheme = \"none\"\n        rel material:binding = </Escaneo/Material>\n    }\n\n\
             \x20   def Material \"Material\"\n    {\n        token outputs:surface.connect = </Escaneo/Material/Superficie.outputs:surface>\n\n\
             \x20       def Shader \"Superficie\"\n        {\n            uniform token info:id = \"UsdPreviewSurface\"\n            color3f inputs:diffuseColor = (0, 0, 0)\n            color3f inputs:emissiveColor.connect = </Escaneo/Material/Foto.outputs:rgb>\n            float inputs:roughness = 1\n            float inputs:metallic = 0\n            token outputs:surface\n        }\n\n\
             \x20       def Shader \"Foto\"\n        {\n            uniform token info:id = \"UsdUVTexture\"\n            asset inputs:file = @textura.jpg@\n            token inputs:sourceColorSpace = \"sRGB\"\n            token inputs:wrapS = \"clamp\"\n            token inputs:wrapT = \"clamp\"\n            float2 inputs:st.connect = </Escaneo/Material/Uv.outputs:result>\n            float3 outputs:rgb\n        }\n\n\
             \x20       def Shader \"Uv\"\n        {\n            uniform token info:id = \"UsdPrimvarReader_float2\"\n            string inputs:varname = \"st\"\n            float2 outputs:result\n        }\n    }\n}\n",
        );
        zip_alineado(&[("escaneo.usda", s.as_bytes()), ("textura.jpg", jpg)])
    }

    /// Escribe el formato que diga la extensión (`.glb`, `.usdz` o `.esc3d`). Devuelve los bytes escritos.
    pub fn escribe(&self, ruta: impl AsRef<Path>, jpg: &[u8]) -> io::Result<usize> {
        let ruta = ruta.as_ref();
        let b = match ruta.extension().and_then(|e| e.to_str()) {
            Some("glb") => self.glb(jpg),
            Some("usdz") => self.usdz(jpg),
            Some("esc3d") => self.esc3d(jpg),
            _ => return Err(io::Error::new(io::ErrorKind::InvalidInput, "la extensión debe ser .glb, .usdz o .esc3d")),
        };
        std::fs::write(ruta, &b)?;
        Ok(b.len())
    }
}

fn crc32(b: &[u8]) -> u32 {
    let tabla: [u32; 256] = std::array::from_fn(|i| (0..8).fold(i as u32, |c, _| if c & 1 == 1 { 0xEDB8_8320 ^ (c >> 1) } else { c >> 1 }));
    !b.iter().fold(!0u32, |c, &x| tabla[((c ^ x as u32) & 255) as usize] ^ (c >> 8))
}

/// ZIP sin compresión con los datos de cada fichero alineados a 64 bytes.
fn zip_alineado(ficheros: &[(&str, &[u8])]) -> Vec<u8> {
    let (mut out, mut dir) = (Vec::new(), Vec::new());
    for (nombre, datos) in ficheros {
        let ini = out.len();
        // El relleno va en un campo «extra» con su propia cabecera de 4 bytes.
        let base = ini + 30 + nombre.len() + 4;
        let relleno = base.next_multiple_of(64) - base;
        let mut comun = Vec::new();
        for v in [20u16, 0, 0, 0, 0x21] {
            comun.extend(v.to_le_bytes()); // versión, opciones, sin comprimir, hora, fecha (1-1-1980)
        }
        for v in [crc32(datos), datos.len() as u32, datos.len() as u32] {
            comun.extend(v.to_le_bytes());
        }
        comun.extend((nombre.len() as u16).to_le_bytes());
        out.extend(0x0403_4b50u32.to_le_bytes());
        out.extend(&comun);
        out.extend((relleno as u16 + 4).to_le_bytes());
        out.extend(nombre.as_bytes());
        out.extend(0x1986u16.to_le_bytes());
        out.extend((relleno as u16).to_le_bytes());
        out.resize(out.len() + relleno, 0);
        out.extend(*datos);
        dir.extend(0x0201_4b50u32.to_le_bytes());
        dir.extend(20u16.to_le_bytes());
        dir.extend(&comun);
        dir.extend([0u8; 12]); // extra, comentario, disco, atributos
        dir.extend((ini as u32).to_le_bytes());
        dir.extend(nombre.as_bytes());
    }
    let ini = out.len() as u32;
    out.extend(&dir);
    out.extend(0x0605_4b50u32.to_le_bytes());
    out.extend([0u8; 4]);
    for _ in 0..2 {
        out.extend((ficheros.len() as u16).to_le_bytes());
    }
    out.extend((dir.len() as u32).to_le_bytes());
    out.extend(ini.to_le_bytes());
    out.extend([0u8; 2]);
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn crc_y_alineacion() {
        assert_eq!(crc32(b"123456789"), 0xCBF4_3926);
        let m = MallaTexturizada {
            posiciones: vec![[0.0; 3], [1.0, 0.0, 0.0], [0.0, 0.5, 0.0]],
            uv: vec![[0.0, 0.0], [1.0, 0.0], [0.0, 1.0]],
            indices: vec![0, 1, 2],
            ancho: 16,
            alto: 16,
            atlas: vec![128; 768],
        };
        let j = jpeg(&m.atlas, 16, 16, 85).unwrap();
        let z = m.usdz(&j);
        let i = z.windows(9).position(|w| w == b"#usda 1.0").unwrap();
        let k = z.windows(j.len()).position(|w| w == j).unwrap();
        assert_eq!((i % 64, k % 64), (0, 0));
        let g = m.glb(&j);
        assert_eq!(u32::from_le_bytes(g[8..12].try_into().unwrap()) as usize, g.len());
        assert_eq!(g.len() % 4, 0);
    }
}
