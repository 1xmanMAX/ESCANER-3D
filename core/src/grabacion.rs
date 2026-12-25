//! Lee y escribe las grabaciones del sensor (`datos-1.escrec`, `datos-2.escrec`…). Formato en docs/coordinacion/grabaciones.md.
//!
//! Tolera que falte el final (la app se cerró a medias) y salta los registros estropeados. Las poses se devuelven en OpenCV.

use crate::camera::Intrinsics;
use glam::{Mat4, Vec4};
use std::io::{self, Write};
use std::path::{Path, PathBuf};

const MAGIA: &[u8] = b"ESCREC1\n";

/// Lo justo de JSON para las cabeceras: un objeto plano con números, textos, booleanos y listas de números.
#[derive(Clone, Debug, PartialEq)]
pub enum Valor {
    Numero(f64),
    Texto(String),
    Si(bool),
    Lista(Vec<f64>),
    Nulo,
}

struct Lector<'a>(&'a [u8], usize);

impl Lector<'_> {
    fn mira(&mut self) -> Option<u8> {
        while self.0.get(self.1)?.is_ascii_whitespace() {
            self.1 += 1;
        }
        self.0.get(self.1).copied()
    }
    fn come(&mut self, c: u8) -> Option<()> {
        (self.mira()? == c).then(|| self.1 += 1)
    }
    fn texto(&mut self) -> Option<String> {
        self.come(b'"')?;
        let mut out = Vec::new();
        loop {
            let c = *self.0.get(self.1)?;
            self.1 += 1;
            match c {
                b'"' => return String::from_utf8(out).ok(),
                b'\\' => {
                    let e = *self.0.get(self.1)?;
                    self.1 += 1;
                    match e {
                        b'n' => out.push(b'\n'),
                        b't' => out.push(b'\t'),
                        b'r' => out.push(b'\r'),
                        b'b' | b'f' => {}
                        b'u' => {
                            let h = std::str::from_utf8(self.0.get(self.1..self.1 + 4)?).ok()?;
                            self.1 += 4;
                            let c = char::from_u32(u32::from_str_radix(h, 16).ok()?).unwrap_or('\u{fffd}');
                            out.extend(c.encode_utf8(&mut [0; 4]).as_bytes());
                        }
                        _ => out.push(e), // \" \\ \/
                    }
                }
                _ => out.push(c),
            }
        }
    }
    fn numero(&mut self) -> Option<f64> {
        self.mira()?;
        let ini = self.1;
        while self.0.get(self.1).is_some_and(|c| b"+-.eE0123456789".contains(c)) {
            self.1 += 1;
        }
        std::str::from_utf8(&self.0[ini..self.1]).ok()?.parse().ok()
    }
    fn palabra(&mut self, p: &str, v: Valor) -> Option<Valor> {
        self.0[self.1..].starts_with(p.as_bytes()).then(|| {
            self.1 += p.len();
            v
        })
    }
    fn valor(&mut self) -> Option<Valor> {
        match self.mira()? {
            b'"' => self.texto().map(Valor::Texto),
            b't' => self.palabra("true", Valor::Si(true)),
            b'f' => self.palabra("false", Valor::Si(false)),
            b'n' => self.palabra("null", Valor::Nulo),
            b'[' => {
                self.come(b'[')?;
                let mut l = Vec::new();
                while self.mira()? != b']' {
                    l.push(self.numero()?);
                    if self.mira()? == b',' {
                        self.1 += 1;
                    }
                }
                self.1 += 1;
                Some(Valor::Lista(l))
            }
            _ => self.numero().map(Valor::Numero),
        }
    }
}

/// Cabecera de un registro.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Cabecera(pub Vec<(String, Valor)>);

impl Cabecera {
    fn lee(b: &[u8]) -> Option<Self> {
        let mut l = Lector(b, 0);
        let mut out = Vec::new();
        l.come(b'{')?;
        while l.mira()? != b'}' {
            let k = l.texto()?;
            l.come(b':')?;
            out.push((k, l.valor()?));
            if l.mira()? == b',' {
                l.1 += 1;
            }
        }
        Some(Self(out))
    }
    fn valor(&self, k: &str) -> Option<&Valor> {
        self.0.iter().find(|x| x.0 == k).map(|x| &x.1)
    }
    pub fn numero(&self, k: &str) -> Option<f64> {
        match self.valor(k)? {
            Valor::Numero(x) if x.is_finite() => Some(*x),
            _ => None,
        }
    }
    pub fn texto(&self, k: &str) -> Option<&str> {
        if let Valor::Texto(x) = self.valor(k)? { Some(x) } else { None }
    }
    pub fn si(&self, k: &str) -> bool {
        matches!(self.valor(k), Some(Valor::Si(true))) || self.numero(k).is_some_and(|x| x != 0.0)
    }
    fn lista(&self, k: &str, n: usize) -> Option<Vec<f32>> {
        match self.valor(k)? {
            Valor::Lista(l) if l.len() == n && l.iter().all(|x| x.is_finite()) => Some(l.iter().map(|x| *x as f32).collect()),
            _ => None,
        }
    }
    /// (cámara→mundo OpenCV, intrínsecos, ancho, alto)
    fn camara(&self) -> Option<(Mat4, Intrinsics, usize, usize)> {
        let p = Mat4::from_cols_slice(&self.lista("pose", 16)?);
        let k = self.lista("k", 4)?;
        let lado = |c| self.numero(c).filter(|x| (1.0..=20000.0).contains(x)).map(|x| x as usize);
        (p.determinant().abs() > 0.5 && k[0] > 0.0 && k[1] > 0.0).then_some(())?;
        Some((p * giro(), Intrinsics { fx: k[0], fy: k[1], cx: k[2], cy: k[3] }, lado("w")?, lado("h")?))
    }
}

/// ARKit ↔ OpenCV (es su propia inversa).
fn giro() -> Mat4 {
    Mat4::from_diagonal(Vec4::new(1.0, -1.0, -1.0, 1.0))
}

#[derive(Clone)]
pub struct Lidar {
    pub t: f64,
    pub cam_to_world: Mat4,
    pub k: Intrinsics,
    pub w: usize,
    pub h: usize,
    pub fundido: bool,
    pub turno: f32,
    /// Metros; 0 = sin dato.
    pub depth: Vec<f32>,
    /// 0 baja, 1 media, 2 alta.
    pub conf: Vec<u8>,
    /// Posición entre los registros `lidar` del fichero: da nombre a la profundidad calculada fuera.
    pub indice: usize,
}

#[derive(Clone)]
pub struct Foto {
    pub t: f64,
    pub cam_to_world: Mat4,
    pub k: Intrinsics,
    pub w: usize,
    pub h: usize,
    pub exposicion: f32,
    pub jpeg: Vec<u8>,
}

#[derive(Clone, Default)]
pub struct Grabacion {
    pub inicio: Cabecera,
    pub fin: Option<Cabecera>,
    pub lidar: Vec<Lidar>,
    pub fotos: Vec<Foto>,
    /// El último registro está a medias.
    pub cortada: bool,
    /// Registros completos (o partes enteras) que no se han podido entender.
    pub estropeados: usize,
    /// Registros `lidar` que había, también los estropeados.
    pub registros_lidar: usize,
}

impl Grabacion {
    /// Un fichero, o una carpeta con las partes de un escaneo (`datos-1.escrec`, `datos-2.escrec`…).
    pub fn abre(ruta: impl AsRef<Path>) -> Result<Self, String> {
        let r = ruta.as_ref();
        let mal = |e: std::io::Error| format!("{}: {e}", r.display());
        if !r.is_dir() {
            return Self::abre_partes(&[r.to_path_buf()]);
        }
        let l: Vec<PathBuf> = std::fs::read_dir(r).map_err(mal)?.flatten().map(|e| e.path()).filter(|p| p.extension().is_some_and(|x| x == "escrec")).collect();
        if l.is_empty() { Err(format!("{}: no hay ficheros .escrec", r.display())) } else { Self::abre_partes(&l) }
    }

    /// Las partes de un mismo escaneo, en cualquier orden: se ordenan por el número del nombre. Una parte ilegible no impide leer
    /// las demás; cuenta en `estropeados`.
    pub fn abre_partes(rutas: &[PathBuf]) -> Result<Self, String> {
        let mut l = rutas.to_vec();
        l.sort_by_key(|p| (numero_de_parte(p), p.clone()));
        let (mut g, mut fallo, mut leidas) = (Self::default(), String::new(), 0);
        for p in &l {
            match std::fs::read(p).map_err(|e| e.to_string()).and_then(|b| Self::lee(&b)) {
                Ok(q) => {
                    g.une(q);
                    leidas += 1;
                }
                Err(e) => {
                    g.estropeados += 1;
                    fallo = format!("{}: {e}", p.display());
                }
            }
        }
        if leidas == 0 { Err(if fallo.is_empty() { "sin ficheros".into() } else { fallo }) } else { Ok(g) }
    }

    /// Añade la parte siguiente. Los índices de los fotogramas siguen contando de una parte a otra.
    fn une(&mut self, mut o: Self) {
        o.lidar.iter_mut().for_each(|l| l.indice += self.registros_lidar);
        self.registros_lidar += o.registros_lidar;
        if self.inicio.0.is_empty() {
            self.inicio = o.inicio;
        }
        self.fin = o.fin.or(self.fin.take());
        self.lidar.append(&mut o.lidar);
        self.fotos.append(&mut o.fotos);
        self.cortada |= o.cortada;
        self.estropeados += o.estropeados;
    }

    pub fn lee(b: &[u8]) -> Result<Self, String> {
        let mut resto = b.strip_prefix(MAGIA).ok_or("no es una grabación ESCREC1")?;
        let mut g = Self::default();
        while !resto.is_empty() {
            let mut b = resto;
            let mut parte = || -> Option<&[u8]> {
                let n = u32::from_le_bytes(b.get(..4)?.try_into().ok()?) as usize;
                let p = b.get(4..4usize.checked_add(n)?)?;
                b = &b[4 + n..];
                Some(p)
            };
            let (Some(json), Some(datos)) = (parte(), parte()) else {
                g.cortada = true;
                break;
            };
            resto = b;
            let Some(c) = Cabecera::lee(json) else {
                g.estropeados += 1;
                continue;
            };
            match c.texto("tipo") {
                Some("inicio") => g.inicio = c,
                Some("fin") => g.fin = Some(c),
                Some("lidar") => {
                    match lidar(&c, datos, g.registros_lidar) {
                        Some(l) => g.lidar.push(l),
                        None => g.estropeados += 1,
                    }
                    g.registros_lidar += 1;
                }
                Some("foto") => match c.camara() {
                    Some((cam_to_world, k, w, h)) => g.fotos.push(Foto {
                        t: c.numero("t").unwrap_or(0.0), cam_to_world, k, w, h,
                        exposicion: c.numero("exposicion").unwrap_or(0.0) as f32, jpeg: datos.to_vec(),
                    }),
                    None => g.estropeados += 1,
                },
                _ => {} // tipos futuros
            }
        }
        Ok(g)
    }

    /// Sirve para las pruebas y para las grabaciones sintéticas.
    pub fn escribe(&self, ruta: impl AsRef<Path>) -> io::Result<()> {
        let mut o = io::BufWriter::new(std::fs::File::create(ruta)?);
        o.write_all(MAGIA)?;
        let mut pon = |json: String, datos: &[u8]| -> io::Result<()> {
            for p in [json.as_bytes(), datos] {
                o.write_all(&(p.len() as u32).to_le_bytes())?;
                o.write_all(p)?;
            }
            Ok(())
        };
        let mut campos = String::from("{\"tipo\":\"inicio\"");
        for (k, v) in self.inicio.0.iter().filter(|x| x.0 != "tipo") {
            match v {
                Valor::Numero(x) => campos += &format!(",\"{k}\":{x}"),
                Valor::Si(x) => campos += &format!(",\"{k}\":{x}"),
                Valor::Texto(x) => campos += &format!(",\"{k}\":\"{}\"", x.replace('\\', "\\\\").replace('"', "\\\"")),
                _ => {}
            }
        }
        pon(campos + "}", &[])?;
        let camara = |c: &Mat4, k: &Intrinsics, w: usize, h: usize| {
            format!("\"pose\":{:?},\"k\":[{},{},{},{}],\"w\":{w},\"h\":{h}", (*c * giro()).to_cols_array(), k.fx, k.fy, k.cx, k.cy)
        };
        let (mut i, mut j) = (0, 0);
        while i < self.lidar.len() || j < self.fotos.len() {
            if j == self.fotos.len() || (i < self.lidar.len() && self.lidar[i].t <= self.fotos[j].t) {
                let l = &self.lidar[i];
                let mut b: Vec<u8> = l.depth.iter().flat_map(|d| ((d * 1000.0).round().clamp(0.0, 65535.0) as u16).to_le_bytes()).collect();
                b.extend(&l.conf);
                pon(format!("{{\"tipo\":\"lidar\",\"t\":{},{},\"fundido\":{},\"turno\":{}}}", l.t, camara(&l.cam_to_world, &l.k, l.w, l.h), l.fundido, l.turno),
                    &miniz_oxide::deflate::compress_to_vec(&b, 4))?;
                i += 1;
            } else {
                let f = &self.fotos[j];
                pon(format!("{{\"tipo\":\"foto\",\"t\":{},{},\"exposicion\":{}}}", f.t, camara(&f.cam_to_world, &f.k, f.w, f.h), f.exposicion), &f.jpeg)?;
                j += 1;
            }
        }
        pon(format!("{{\"tipo\":\"fin\",\"fotogramas\":{}}}", self.lidar.len()), &[])?;
        o.flush()
    }
}

/// `datos-3.escrec` → 3; sin número, 0.
fn numero_de_parte(p: &Path) -> u32 {
    let n = p.file_stem().unwrap_or_default().to_string_lossy();
    n.rsplit(|c: char| !c.is_ascii_digit()).next().and_then(|x| x.parse().ok()).unwrap_or(0)
}

fn lidar(c: &Cabecera, datos: &[u8], indice: usize) -> Option<Lidar> {
    let (cam_to_world, k, w, h) = c.camara()?;
    let n = w * h;
    let b = miniz_oxide::inflate::decompress_to_vec_with_limit(datos, n * 3).ok().filter(|b| b.len() == n * 3)?;
    Some(Lidar {
        t: c.numero("t")?, cam_to_world, k, w, h, indice,
        fundido: c.si("fundido"),
        turno: c.numero("turno").unwrap_or(0.0) as f32,
        depth: b[..n * 2].chunks_exact(2).map(|v| u16::from_le_bytes([v[0], v[1]]) as f32 / 1000.0).collect(),
        conf: b[n * 2..].to_vec(),
    })
}

/// Profundidad calculada fuera: `.npy` de dos dimensiones (se admiten unos delante), f32 o f64, en metros. (datos, ancho, alto)
pub fn lee_npy(ruta: &Path) -> Result<(Vec<f32>, usize, usize), String> {
    let mal = |m: &str| format!("{}: {m}", ruta.display());
    let b = std::fs::read(ruta).map_err(|e| mal(&e.to_string()))?;
    if b.len() < 12 || &b[..6] != b"\x93NUMPY" {
        return Err(mal("no es un .npy"));
    }
    let (ini, n): (usize, usize) = if b[6] == 1 { (10, u16::from_le_bytes([b[8], b[9]]) as usize) } else { (12, u32::from_le_bytes([b[8], b[9], b[10], b[11]]) as usize) };
    let cab = b.get(ini..ini.saturating_add(n)).and_then(|c| std::str::from_utf8(c).ok()).ok_or_else(|| mal("cabecera cortada"))?;
    let forma = cab.split_once("'shape':").and_then(|x| x.1.split_once('(')).and_then(|x| x.1.split_once(')')).ok_or_else(|| mal("sin forma"))?.0;
    let dims: Vec<usize> = forma.split(',').filter_map(|x| x.trim().parse().ok()).collect();
    if cab.contains("'fortran_order': True") || dims.len() < 2 || dims[..dims.len() - 2].iter().any(|&x| x != 1) {
        return Err(mal("se espera (alto, ancho) por filas"));
    }
    let (h, w) = (dims[dims.len() - 2], dims[dims.len() - 1]);
    let d = &b[ini + n..];
    let v: Vec<f32> = if cab.contains("'<f4'") {
        d.chunks_exact(4).map(|c| f32::from_le_bytes(c.try_into().unwrap())).collect()
    } else if cab.contains("'<f8'") {
        d.chunks_exact(8).map(|c| f64::from_le_bytes(c.try_into().unwrap()) as f32).collect()
    } else {
        return Err(mal("se espera float32 o float64"));
    };
    if Some(v.len()) != w.checked_mul(h) || v.is_empty() { Err(mal("tamaño que no cuadra")) } else { Ok((v, w, h)) }
}

#[cfg(test)]
mod tests {
    use super::*;
    use glam::{Quat, Vec3};

    fn ejemplo() -> Grabacion {
        let k = Intrinsics { fx: 3.0, fy: 3.5, cx: 2.0, cy: 1.0 };
        let p = Mat4::from_rotation_translation(Quat::from_rotation_y(0.4), Vec3::new(1.0, 2.0, 3.0));
        let l = |i: usize| Lidar {
            t: i as f64 * 0.2, cam_to_world: p, k, w: 4, h: 2, fundido: true, turno: 0.25, depth: (0..8).map(|x| (x * (i + 1)) as f32 / 1000.0).collect(),
            conf: vec![0, 1, 2, 2, 2, 1, 0, 2], indice: i,
        };
        Grabacion {
            inicio: Cabecera(vec![("modo".into(), Valor::Texto("a \"b\" \\ ñ".into())), ("voxel".into(), Valor::Numero(0.005)), ("objeto".into(), Valor::Si(true))]),
            lidar: (0..3).map(l).collect(),
            fotos: vec![Foto { t: 0.3, cam_to_world: p, k, w: 8, h: 4, exposicion: 0.01, jpeg: vec![1, 2, 3] }],
            ..Default::default()
        }
    }

    #[test]
    fn ida_y_vuelta_y_cortes() {
        let r = std::env::temp_dir().join(format!("escaner_{}.escrec", std::process::id()));
        let g = ejemplo();
        g.escribe(&r).unwrap();
        let b = std::fs::read(&r).unwrap();
        std::fs::remove_file(&r).unwrap();
        let q = Grabacion::lee(&b).unwrap();
        assert_eq!((q.lidar.len(), q.fotos.len(), q.cortada, q.estropeados), (3, 1, false, 0));
        assert_eq!(q.inicio.texto("modo"), Some("a \"b\" \\ ñ"));
        assert!(q.inicio.si("objeto") && q.fin.is_some());
        assert!(q.lidar[2].cam_to_world.abs_diff_eq(g.lidar[2].cam_to_world, 1e-5) && q.lidar[2].depth == g.lidar[2].depth && q.lidar[2].conf == g.lidar[2].conf);
        // Cortada en cualquier byte: nunca falla y conserva lo completo.
        let mut antes = 0;
        for n in MAGIA.len()..b.len() {
            let q = Grabacion::lee(&b[..n]).unwrap();
            assert!(q.lidar.len() >= antes && q.estropeados == 0);
            antes = q.lidar.len();
        }
        assert_eq!(antes, 3);
        // Longitud absurda y basura.
        let mut mala = b.clone();
        mala[8..12].copy_from_slice(&u32::MAX.to_le_bytes());
        assert!(Grabacion::lee(&mala).unwrap().cortada);
        assert!(Grabacion::lee(b"otra cosa").is_err());
    }

    #[test]
    fn partes_en_orden() {
        let d = std::env::temp_dir().join(format!("escaner_partes_{}", std::process::id()));
        std::fs::create_dir_all(&d).unwrap();
        for n in [10, 2, 1] {
            let mut g = ejemplo();
            g.lidar.iter_mut().for_each(|l| l.t += n as f64 * 10.0);
            g.escribe(d.join(format!("datos-{n}.escrec"))).unwrap();
        }
        // La última, cortada; y una que ni siquiera llegó a tener cabecera.
        let b = std::fs::read(d.join("datos-10.escrec")).unwrap();
        std::fs::write(d.join("datos-10.escrec"), &b[..b.len() * 2 / 3]).unwrap();
        std::fs::write(d.join("datos-11.escrec"), b"ESC").unwrap();
        std::fs::write(d.join("otro.txt"), b"no").unwrap();
        let g = Grabacion::abre(&d).unwrap();
        let l: Vec<PathBuf> = [11, 1, 10, 2].map(|n| d.join(format!("datos-{n}.escrec"))).to_vec();
        let h = Grabacion::abre_partes(&l).unwrap();
        std::fs::remove_dir_all(&d).unwrap();
        assert!(g.lidar.len() > 6 && g.lidar.windows(2).all(|w| w[0].t < w[1].t));
        assert!(g.lidar.iter().enumerate().all(|(i, l)| l.indice == i));
        assert!(g.cortada && g.estropeados == 1 && h.lidar.len() == g.lidar.len());
        assert_eq!(g.inicio.numero("voxel"), Some(0.005));
        assert!(Grabacion::abre(&d).is_err());
    }

    #[test]
    fn json_como_el_de_apple() {
        let c = Cabecera::lee(br#"{ "ios" : "Version 27.1 (Build\/23B5)", "voxel":0.0049999999, "ia":false, "k":[1,-2.5e-3 , 3], "x":null}"#).unwrap();
        assert_eq!(c.texto("ios"), Some("Version 27.1 (Build/23B5)"));
        assert_eq!(c.lista("k", 3).unwrap(), vec![1.0, -0.0025, 3.0]);
        assert!(!c.si("ia"));
        assert!(Cabecera::lee(b"{\"a\":").is_none());
    }
}
