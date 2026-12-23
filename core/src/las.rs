//! Escritura LAS 1.2 (formato de punto 2: XYZ + RGB) con coordenadas f64 → enteros con escala y
//! offset, como ODM/PDAL (docs/analisis/06 §2.3): offset entero cercano al mínimo, escala 1 mm por
//! defecto. CRS opcional con GeoKeyDirectory (EPSG horizontal y vertical), que leen PDAL, LAStools,
//! CloudCompare y QGIS.

use std::fs::File;
use std::io::{self, BufWriter, Write};
use std::path::Path;

#[derive(Clone, Copy, Debug)]
pub struct LasOptions {
    /// Resolución de almacenamiento (m). 0.001 por defecto; 0.0001 para objetos pequeños.
    pub scale: f64,
    /// EPSG del CRS proyectado (p. ej. 25830 = ETRS89 / UTM 30N). 0 = sin CRS.
    pub epsg_horizontal: u16,
    /// EPSG del datum vertical (p. ej. 5782 = Alicante). 0 = sin datum vertical.
    pub epsg_vertical: u16,
}

impl Default for LasOptions {
    fn default() -> Self {
        Self { scale: 0.001, epsg_horizontal: 0, epsg_vertical: 0 }
    }
}

const HEADER_SIZE: u16 = 227;
const RECORD_LEN: u16 = 26;

fn geokeys(o: &LasOptions) -> Vec<u16> {
    let mut keys: Vec<[u16; 4]> = Vec::new();
    if o.epsg_horizontal != 0 {
        keys.push([1024, 0, 1, 1]); // GTModelTypeGeoKey = proyectado
        keys.push([1025, 0, 1, 1]); // GTRasterTypeGeoKey = PixelIsArea
        keys.push([3072, 0, 1, o.epsg_horizontal]); // ProjectedCSTypeGeoKey
    }
    if o.epsg_vertical != 0 {
        keys.push([4096, 0, 1, o.epsg_vertical]); // VerticalCSTypeGeoKey
        keys.push([4099, 0, 1, 9001]); // VerticalUnitsGeoKey = metro
    }
    if keys.is_empty() {
        return Vec::new();
    }
    let mut v = vec![1, 1, 0, keys.len() as u16];
    v.extend(keys.into_iter().flatten());
    v
}

fn fixed<const N: usize>(s: &str) -> [u8; N] {
    let mut b = [0u8; N];
    let n = s.len().min(N);
    b[..n].copy_from_slice(&s.as_bytes()[..n]);
    b
}

/// Escribe puntos en coordenadas del CRS (f64) con color sRGB de 8 bits.
pub fn write_las(path: &Path, points: &[[f64; 3]], colors: Option<&[[u8; 3]]>, o: &LasOptions) -> io::Result<()> {
    if points.len() > u32::MAX as usize {
        return Err(io::Error::new(io::ErrorKind::InvalidInput, "demasiados puntos para LAS 1.2"));
    }
    let (mut min, mut max) = ([f64::MAX; 3], [f64::MIN; 3]);
    for p in points {
        for k in 0..3 {
            min[k] = min[k].min(p[k]);
            max[k] = max[k].max(p[k]);
        }
    }
    if points.is_empty() {
        (min, max) = ([0.0; 3], [0.0; 3]);
    }
    let scale = if o.scale > 0.0 { o.scale } else { 0.001 };
    let offset = min.map(|m| m.floor());
    for k in 0..3 {
        if (max[k] - offset[k]) / scale > i32::MAX as f64 {
            return Err(io::Error::new(io::ErrorKind::InvalidInput, "extensión demasiado grande para la escala elegida"));
        }
    }

    let keys = geokeys(o);
    let vlr_len = if keys.is_empty() { 0 } else { 54 + keys.len() * 2 };
    let mut w = BufWriter::new(File::create(path)?);
    // Cabecera pública (227 bytes).
    w.write_all(b"LASF")?;
    w.write_all(&0u16.to_le_bytes())?; // file source id
    w.write_all(&0u16.to_le_bytes())?; // global encoding
    w.write_all(&[0u8; 16])?; // GUID
    w.write_all(&[1, 2])?; // versión 1.2
    w.write_all(&fixed::<32>("ESCANER-3D"))?;
    w.write_all(&fixed::<32>(concat!("escaner_core ", env!("CARGO_PKG_VERSION"))))?;
    w.write_all(&0u16.to_le_bytes())?; // día del año
    w.write_all(&0u16.to_le_bytes())?; // año
    w.write_all(&HEADER_SIZE.to_le_bytes())?;
    w.write_all(&(HEADER_SIZE as u32 + vlr_len as u32).to_le_bytes())?;
    w.write_all(&(!keys.is_empty() as u32).to_le_bytes())?;
    w.write_all(&[2u8])?; // formato de punto 2
    w.write_all(&RECORD_LEN.to_le_bytes())?;
    w.write_all(&(points.len() as u32).to_le_bytes())?;
    w.write_all(&(points.len() as u32).to_le_bytes())?; // retornos: todos "primero"
    w.write_all(&[0u8; 16])?;
    for _ in 0..3 {
        w.write_all(&scale.to_le_bytes())?;
    }
    for v in offset {
        w.write_all(&v.to_le_bytes())?;
    }
    for k in 0..3 {
        w.write_all(&max[k].to_le_bytes())?;
        w.write_all(&min[k].to_le_bytes())?;
    }
    // VLR GeoKeyDirectoryTag.
    if !keys.is_empty() {
        w.write_all(&0u16.to_le_bytes())?;
        w.write_all(&fixed::<16>("LASF_Projection"))?;
        w.write_all(&34735u16.to_le_bytes())?;
        w.write_all(&((keys.len() * 2) as u16).to_le_bytes())?;
        w.write_all(&fixed::<32>("GeoKeyDirectoryTag"))?;
        for k in &keys {
            w.write_all(&k.to_le_bytes())?;
        }
    }
    // Puntos.
    for (i, p) in points.iter().enumerate() {
        for k in 0..3 {
            let q = ((p[k] - offset[k]) / scale).round() as i32;
            w.write_all(&q.to_le_bytes())?;
        }
        w.write_all(&0u16.to_le_bytes())?; // intensidad
        w.write_all(&[0b0000_1001, 0, 0, 0])?; // retorno 1 de 1, clase 0, ángulo, user data
        w.write_all(&0u16.to_le_bytes())?; // point source id
        let c = colors.and_then(|c| c.get(i)).copied().unwrap_or([0; 3]);
        for v in c {
            w.write_all(&(v as u16 * 257).to_le_bytes())?; // 8 → 16 bits
        }
    }
    w.flush()
}

#[cfg(test)]
mod tests {
    use super::*;

    fn f64_at(b: &[u8], o: usize) -> f64 {
        f64::from_le_bytes(b[o..o + 8].try_into().unwrap())
    }

    #[test]
    fn writes_valid_header_and_millimetre_points() {
        let pts = [[447_312.1234, 4_481_906.4567, 652.7891], [447_320.0, 4_481_910.0, 655.0]];
        let path = std::env::temp_dir().join("escaner_test.las");
        write_las(&path, &pts, Some(&[[255, 0, 0], [0, 128, 255]]), &LasOptions { epsg_horizontal: 25830, epsg_vertical: 5782, ..Default::default() }).unwrap();
        let b = std::fs::read(&path).unwrap();
        assert_eq!(&b[0..4], b"LASF");
        let off_pts = u32::from_le_bytes(b[96..100].try_into().unwrap()) as usize;
        assert_eq!(off_pts, 227 + 54 + 2 * (4 + 5 * 4));
        assert_eq!(b.len(), off_pts + 2 * 26);
        assert_eq!(u32::from_le_bytes(b[107..111].try_into().unwrap()), 2);
        let (scale, ox, oy) = (f64_at(&b, 131), f64_at(&b, 155), f64_at(&b, 163));
        assert_eq!((scale, ox, oy), (0.001, 447_312.0, 4_481_906.0));
        let x = i32::from_le_bytes(b[off_pts..off_pts + 4].try_into().unwrap()) as f64 * scale + ox;
        let y = i32::from_le_bytes(b[off_pts + 4..off_pts + 8].try_into().unwrap()) as f64 * scale + oy;
        assert!((x - pts[0][0]).abs() <= 0.0005 && (y - pts[0][1]).abs() <= 0.0005);
        assert_eq!(f64_at(&b, 179), 447_320.0); // max X
        if std::env::var_os("KEEP_LAS").is_none() { let _ = std::fs::remove_file(path); }
    }
}
