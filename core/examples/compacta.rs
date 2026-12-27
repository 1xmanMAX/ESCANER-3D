//! Cuánto ocuparía un `modelo_fotos.usdz` de la app en `.esc3d`: compacta <escaneo.usda> <textura.jpg> <salida.esc3d>. Escribe también su .glb, ya desde el .esc3d.
use escaner_core::glb::MallaTexturizada;
fn lista(t: &str, clave: &str) -> Vec<f32> {
    let i = t.find(clave).expect(clave) + clave.len();
    t[i..i + t[i..].find(']').unwrap()].split([',', '(', ')']).filter_map(|x| x.trim().parse().ok()).collect()
}
fn main() {
    let a: Vec<String> = std::env::args().collect();
    let (t, jpg) = (std::fs::read_to_string(&a[1]).unwrap(), std::fs::read(&a[2]).unwrap());
    // Medidas: cabecera SOF0 del JPEG.
    let i = jpg.windows(2).position(|w| w == [0xff, 0xc0]).unwrap();
    let lado = |k: usize| u16::from_be_bytes([jpg[i + k], jpg[i + k + 1]]) as usize;
    let m = MallaTexturizada {
        posiciones: lista(&t, "point3f[] points = [").chunks_exact(3).map(|p| [p[0], p[1], p[2]]).collect(),
        uv: lista(&t, "primvars:st = [").chunks_exact(2).map(|p| [p[0], 1.0 - p[1]]).collect(),
        indices: { let c = "faceVertexIndices = ["; let i = t.find(c).unwrap() + c.len(); t[i..i + t[i..].find(']').unwrap()].split(',').map(|x| x.parse().unwrap()).collect() },
        ancho: lado(7), alto: lado(5), atlas: Vec::new(),
    };
    let t0 = std::time::Instant::now();
    let n = m.escribe(&a[3], &jpg).unwrap();
    let t1 = std::time::Instant::now();
    let (r, j) = MallaTexturizada::lee_esc3d(&std::fs::read(&a[3]).unwrap()).unwrap();
    println!("{} triángulos · usda {:.1} MB + foto {:.2} MB → esc3d {:.2} MB (geometría {:.2}) · escribir {:.0} ms, leer {:.0} ms", m.indices.len() / 3, t.len() as f32 / 1e6, jpg.len() as f32 / 1e6,
        n as f32 / 1e6, (n - jpg.len()) as f32 / 1e6, (t1 - t0).as_secs_f32() * 1e3, t1.elapsed().as_secs_f32() * 1e3);
    println!("glb {:.1} MB", r.escribe(std::path::Path::new(&a[3]).with_extension("glb"), &j).unwrap() as f32 / 1e6);
}
