//! Lo que entra en la odometría, en un archivo, para repetirlo en el ordenador. «ODO1», 16 f32 (principal → ultra, por columnas; todo ceros = no hay) y registros:
//! «I» t f64, 9 f32 · «F» t f64, profundidad (w, h u32; k 4 f32; u16 en mm; u8 hay confianza y, si la hay, w×h bytes), principal, ultra
//! (w, h u32; con w > 0: k 4 f32, t f64, bytes u32, JPEG en gris).

use super::{Foto, Fotograma, Muestra};
use crate::camera::Intrinsics;
use glam::{Mat4, Vec3};
use std::io::{Read, Write};

pub enum Registro {
    Imu(Muestra),
    Fotograma(Fotograma),
}

pub struct Grabadora(std::io::BufWriter<std::fs::File>);

fn foto(s: &mut impl Write, f: Option<&Foto>) -> std::io::Result<()> {
    let Some(f) = f else { return s.write_all(&[0; 8]) };
    let mut j = vec![];
    jpeg_encoder::Encoder::new(&mut j, 92).encode(&f.gris, f.w as u16, f.h as u16, jpeg_encoder::ColorType::Luma).map_err(std::io::Error::other)?;
    for x in [f.w as u32, f.h as u32] { s.write_all(&x.to_le_bytes())? }
    for x in [f.k.fx, f.k.fy, f.k.cx, f.k.cy] { s.write_all(&x.to_le_bytes())? }
    s.write_all(&f.t.to_le_bytes())?;
    s.write_all(&(j.len() as u32).to_le_bytes())?;
    s.write_all(&j)
}

impl Grabadora {
    pub fn nueva(ruta: &std::path::Path, ext: Option<Mat4>) -> std::io::Result<Self> {
        let mut s = std::io::BufWriter::new(std::fs::File::create(ruta)?);
        s.write_all(b"ODO1")?;
        for x in ext.unwrap_or(Mat4::ZERO).to_cols_array() { s.write_all(&x.to_le_bytes())? }
        Ok(Self(s))
    }
    pub fn imu(&mut self, m: &Muestra) -> std::io::Result<()> {
        self.0.write_all(b"I")?;
        self.0.write_all(&m.t.to_le_bytes())?;
        for x in [m.giro, m.gravedad, m.aceleracion].iter().flat_map(|v| v.to_array()) { self.0.write_all(&x.to_le_bytes())? }
        Ok(())
    }
    pub fn fotograma(&mut self, f: &Fotograma) -> std::io::Result<()> {
        let s = &mut self.0;
        s.write_all(b"F")?;
        s.write_all(&f.t.to_le_bytes())?;
        for x in [f.w as u32, f.h as u32] { s.write_all(&x.to_le_bytes())? }
        for x in [f.k.fx, f.k.fy, f.k.cx, f.k.cy] { s.write_all(&x.to_le_bytes())? }
        for z in &f.z { s.write_all(&((z * 1000.0).round().clamp(0.0, 65535.0) as u16).to_le_bytes())? }
        s.write_all(&[f.confianza.is_some() as u8])?;
        if let Some(c) = &f.confianza { s.write_all(c)? }
        foto(s, f.principal.as_ref())?;
        foto(s, f.ultra.as_ref())
    }
    pub fn cierra(mut self) -> std::io::Result<()> { self.0.flush() }
}

pub struct Lectora<R: Read>(R);

impl<R: Read> Lectora<R> {
    pub fn nueva(mut r: R) -> Result<(Self, Option<Mat4>), String> {
        let mut c = [0u8; 4];
        r.read_exact(&mut c).map_err(|e| e.to_string())?;
        if &c != b"ODO1" { return Err("no es una grabación de odometría".into()) }
        let mut s = Self(r);
        let mut m = [0f32; 16];
        for x in &mut m { *x = s.f()? }
        let e = Mat4::from_cols_array(&m);
        Ok((s, (e != Mat4::ZERO).then_some(e)))
    }
    fn n<const N: usize>(&mut self) -> Result<[u8; N], String> {
        let mut b = [0; N];
        self.0.read_exact(&mut b).map_err(|e| e.to_string())?;
        Ok(b)
    }
    fn f(&mut self) -> Result<f32, String> { Ok(f32::from_le_bytes(self.n()?)) }
    fn u(&mut self) -> Result<usize, String> { Ok(u32::from_le_bytes(self.n()?) as usize) }
    fn d(&mut self) -> Result<f64, String> { Ok(f64::from_le_bytes(self.n()?)) }
    fn v(&mut self) -> Result<Vec3, String> { Ok(Vec3::new(self.f()?, self.f()?, self.f()?)) }
    fn k(&mut self) -> Result<Intrinsics, String> { Ok(Intrinsics { fx: self.f()?, fy: self.f()?, cx: self.f()?, cy: self.f()? }) }
    fn b(&mut self, n: usize) -> Result<Vec<u8>, String> {
        if n > 1 << 26 { return Err("grabación dañada".into()) }
        let mut b = vec![0; n];
        self.0.read_exact(&mut b).map_err(|e| e.to_string())?;
        Ok(b)
    }
    fn foto(&mut self) -> Result<Option<Foto>, String> {
        use zune_jpeg::{JpegDecoder, zune_core::{bytestream::ZCursor, colorspace::ColorSpace, options::DecoderOptions}};
        let (w, h) = (self.u()?, self.u()?);
        if w == 0 { return Ok(None) }
        let (k, t, n) = (self.k()?, self.d()?, self.u()?);
        let j = self.b(n)?;
        let gris = JpegDecoder::new_with_options(ZCursor::new(&j), DecoderOptions::default().jpeg_set_out_colorspace(ColorSpace::Luma)).decode().map_err(|e| e.to_string())?;
        if w < 16 || h < 16 || gris.len() != w * h { return Err("foto dañada".into()) }
        Ok(Some(Foto { t, w, h, k, gris }))
    }
    /// `None` al acabar.
    pub fn sigue(&mut self) -> Result<Option<Registro>, String> {
        let mut c = [0u8];
        if self.0.read(&mut c).map_err(|e| e.to_string())? == 0 { return Ok(None) }
        let t = self.d()?;
        Ok(Some(match c[0] {
            b'I' => Registro::Imu(Muestra { t, giro: self.v()?, gravedad: self.v()?, aceleracion: self.v()? }),
            b'F' => {
                let (w, h, k) = (self.u()?, self.u()?, self.k()?);
                let z = self.b(w.saturating_mul(h).saturating_mul(2))?.chunks_exact(2).map(|b| u16::from_le_bytes([b[0], b[1]]) as f32 * 1e-3).collect();
                let confianza = if self.n::<1>()?[0] == 1 { Some(self.b(w * h)?) } else { None };
                Registro::Fotograma(Fotograma { t, w, h, k, z, confianza, principal: self.foto()?, ultra: self.foto()? })
            }
            _ => return Err("grabación dañada".into()),
        }))
    }
}
