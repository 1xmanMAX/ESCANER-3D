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

    #[inline]
    fn pixel(&self, x: usize, y: usize) -> [f32; 3] {
        match *self {
            ColorImage::YCbCr420 { y: yp, y_stride, cbcr, cbcr_stride, .. } => {
                let yy = yp[y * y_stride + x] as f32;
                let ci = (y / 2) * cbcr_stride + (x / 2) * 2;
                let cb = cbcr[ci] as f32 - 128.0;
                let cr = cbcr[ci + 1] as f32 - 128.0;
                // BT.601 full range.
                [
                    (yy + 1.402 * cr).clamp(0.0, 255.0),
                    (yy - 0.344_136 * cb - 0.714_136 * cr).clamp(0.0, 255.0),
                    (yy + 1.772 * cb).clamp(0.0, 255.0),
                ]
            }
            ColorImage::Bgra8 { data, stride, .. } => {
                let i = y * stride + x * 4;
                [data[i + 2] as f32, data[i + 1] as f32, data[i] as f32]
            }
        }
    }
}
