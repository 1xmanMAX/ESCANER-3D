//! Modelos de cámara e imágenes de color.

use glam::Vec3;

/// Intrínsecos pinhole (en píxeles de la imagen a la que se aplican).
#[repr(C)]
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Intrinsics {
    pub fx: f32,
    pub fy: f32,
    pub cx: f32,
    pub cy: f32,
}

impl Intrinsics {
    /// Reescala los intrínsecos de una resolución a otra (p. ej. imagen RGB 1920x1440 → profundidad 256x192).
    pub fn scaled(&self, sx: f32, sy: f32) -> Self {
        Self { fx: self.fx * sx, fy: self.fy * sy, cx: self.cx * sx, cy: self.cy * sy }
    }

    /// Proyecta un punto en coordenadas de cámara (OpenCV) a píxel. `None` si está detrás.
    #[inline]
    pub fn project(&self, p: Vec3) -> Option<(f32, f32)> {
        if p.z <= 1e-6 {
            return None;
        }
        Some((self.fx * p.x / p.z + self.cx, self.fy * p.y / p.z + self.cy))
    }

    /// Retroproyecta el centro del píxel (u, v) a profundidad z.
    #[inline]
    pub fn unproject(&self, u: f32, v: f32, z: f32) -> Vec3 {
        Vec3::new((u - self.cx) / self.fx * z, (v - self.cy) / self.fy * z, z)
    }
}

/// BT.601 full range, con el croma ya centrado en 0.
#[inline(always)]
fn ycbcr_to_rgb(yy: f32, cb: f32, cr: f32) -> [f32; 3] {
    [
        (yy + 1.402 * cr).clamp(0.0, 255.0),
        (yy - 0.344_136 * cb - 0.714_136 * cr).clamp(0.0, 255.0),
        (yy + 1.772 * cb).clamp(0.0, 255.0),
    ]
}

/// Imagen de color prestada. Su campo de visión debe coincidir con el del mapa de
/// profundidad (como en ARKit: `sceneDepth` está alineado con `capturedImage`).
#[derive(Clone, Copy)]
pub enum ColorImage<'a> {
    /// YCbCr 4:2:0 bi-planar full range (formato nativo de `ARFrame.capturedImage`).
    YCbCr420 {
        y: &'a [u8],
        y_stride: usize,
        cbcr: &'a [u8],
        cbcr_stride: usize,
        width: usize,
        height: usize,
    },
    /// BGRA 8 bits.
    Bgra8 { data: &'a [u8], stride: usize, width: usize, height: usize },
}

impl ColorImage<'_> {
    pub fn size(&self) -> (usize, usize) {
        match *self {
            ColorImage::YCbCr420 { width, height, .. } => (width, height),
            ColorImage::Bgra8 { width, height, .. } => (width, height),
        }
    }

    /// Muestrea en coordenadas normalizadas [0,1)² (vecino más cercano). Devuelve RGB en [0,255].
    #[inline]
    pub fn sample_normalized(&self, nu: f32, nv: f32) -> Option<[f32; 3]> {
        let (w, h) = self.size();
        if !(0.0..1.0).contains(&nu) || !(0.0..1.0).contains(&nv) {
            return None;
        }
        let x = ((nu * w as f32) as usize).min(w - 1);
        let y = ((nv * h as f32) as usize).min(h - 1);
        Some(self.pixel(x, y))
    }

    /// Como `sample_normalized` para muchos píxeles (ya dentro de la imagen) a la vez.
    #[inline(always)]
    pub(crate) fn sample_lanes<const N: usize>(&self, x: &[u32; N], y: &[u32; N], rgb: &mut [[f32; N]; 3]) {
        match *self {
            ColorImage::YCbCr420 { y: luma, y_stride, cbcr, cbcr_stride, .. } => {
                // Tres pasos para que solo la lectura de memoria vaya de uno en uno.
                let (mut at, mut chroma) = ([0u32; N], [0u32; N]);
                for i in 0..N {
                    at[i] = y[i].wrapping_mul(y_stride as u32).wrapping_add(x[i]);
                    chroma[i] = (y[i] / 2).wrapping_mul(cbcr_stride as u32).wrapping_add(x[i] & !1);
                }
                let mut ycc = [0u32; N];
                for i in 0..N {
                    let c = chroma[i] as usize;
                    let [cb, cr] = *cbcr[c..c + 2].as_array().unwrap();
                    ycc[i] = u32::from_le_bytes([luma[at[i] as usize], cb, cr, 0]);
                }
                let [r, g, b] = rgb;
                for i in 0..N {
                    let part = |k: u32| (ycc[i] >> k & 255) as i32 as f32;
                    [r[i], g[i], b[i]] = ycbcr_to_rgb(part(0), part(8) - 128.0, part(16) - 128.0);
                }
            }
            ColorImage::Bgra8 { .. } => {
                for i in 0..N {
                    [rgb[0][i], rgb[1][i], rgb[2][i]] = self.pixel(x[i] as usize, y[i] as usize);
                }
            }
        }
    }

    #[inline]
    fn pixel(&self, x: usize, y: usize) -> [f32; 3] {
        match *self {
            ColorImage::YCbCr420 { y: yp, y_stride, cbcr, cbcr_stride, .. } => {
                let yy = yp[y * y_stride + x] as f32;
                let ci = (y / 2) * cbcr_stride + (x / 2) * 2;
                let cb = cbcr[ci] as f32 - 128.0;
                let cr = cbcr[ci + 1] as f32 - 128.0;
                ycbcr_to_rgb(yy, cb, cr)
            }
            ColorImage::Bgra8 { data, stride, .. } => {
                let i = y * stride + x * 4;
                [data[i + 2] as f32, data[i + 1] as f32, data[i] as f32]
            }
        }
    }
}
