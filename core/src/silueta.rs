//! Recorte por silueta: lo que varias fotos ven claramente fuera del objeto sobra o está mal puesto.
//!
//! Un punto del objeto cae dentro de su máscara en todas las fotos; si lo tapa el propio objeto, ese píxel también es objeto y no vota en
//! contra. Por eso basta con mirar las máscaras. Una foto sola no manda: su máscara puede estar mal.
//! Apagado: nada de la app lo llama.

use crate::camera::Intrinsics;
use crate::mesh::Mesh;
use glam::{Mat4, Vec3};
use rayon::prelude::*;

/// Una foto con la máscara del objeto (0 = fuera).
pub struct Mascara {
    pub w: usize,
    pub h: usize,
    pub k: Intrinsics,
    pub cam_to_world: Mat4,
    pub m: Vec<u8>,
}

#[derive(Clone, Copy, Debug)]
pub struct Parametros {
    /// Cuánto tiene que salirse para contar (m): por debajo es error de pose y de máscara.
    pub margen: f32,
    /// Fotos que tienen que verlo fuera, y qué parte de las que lo tienen en cuadro.
    pub fotos: usize,
    pub parte: f32,
    /// Lo que se sale más que esto (m) no se cree: es una máscara a la que le falta un trozo, no un borde hinchado.
    pub tope: f32,
    /// Quitar las caras en vez de llevarlas a la silueta.
    pub borrar: bool,
    /// Vueltas de empujar y suavizar.
    pub vueltas: usize,
}

impl Default for Parametros {
    fn default() -> Self {
        Self { margen: 0.0015, fotos: 3, parte: 0.2, tope: f32::INFINITY, borrar: false, vueltas: 8 }
    }
}

#[derive(Clone, Copy, Debug, Default)]
pub struct Informe {
    /// Vértices fuera, y cuánto se han movido de media (m).
    pub fuera: usize,
    pub movido: f32,
}

/// Por píxel, el del objeto más cercano (u32::MAX si no hay ninguno). Dos pasadas propagando el candidato de los vecinos.
fn cercano(m: &Mascara) -> Vec<u32> {
    let (w, h) = (m.w, m.h);
    let mut o: Vec<u32> = m.m.iter().enumerate().map(|(i, v)| if *v > 0 { i as u32 } else { u32::MAX }).collect();
    let d = |i: usize, c: u32| {
        let (x, y) = ((i % w) as i64 - (c as usize % w) as i64, (i / w) as i64 - (c as usize / w) as i64);
        x * x + y * y
    };
    let prueba = |o: &mut Vec<u32>, i: usize, j: usize| {
        if o[j] != u32::MAX && (o[i] == u32::MAX || d(i, o[j]) < d(i, o[i])) { o[i] = o[j] }
    };
    for y in 0..h {
        for x in 0..w {
            let i = y * w + x;
            if x > 0 { prueba(&mut o, i, i - 1) }
            if y > 0 {
                prueba(&mut o, i, i - w);
                if x > 0 { prueba(&mut o, i, i - w - 1) }
                if x + 1 < w { prueba(&mut o, i, i - w + 1) }
            }
        }
        for x in (0..w - 1).rev() { prueba(&mut o, y * w + x, y * w + x + 1) }
    }
    for y in (0..h).rev() {
        for x in (0..w).rev() {
            let i = y * w + x;
            if x + 1 < w { prueba(&mut o, i, i + 1) }
            if y + 1 < h {
                prueba(&mut o, i, i + w);
                if x > 0 { prueba(&mut o, i, i + w - 1) }
                if x + 1 < w { prueba(&mut o, i, i + w + 1) }
            }
        }
        for x in 1..w { prueba(&mut o, y * w + x, y * w + x - 1) }
    }
    o
}

/// Distancia (píxeles, aproximada) al píxel marcado más cercano.
fn distancia(w: usize, h: usize, m: &[bool]) -> Vec<f32> {
    let f = Mascara { w, h, k: Intrinsics { fx: 1.0, fy: 1.0, cx: 0.0, cy: 0.0 }, cam_to_world: Mat4::IDENTITY, m: m.iter().map(|x| *x as u8).collect() };
    cercano(&f).iter().enumerate().map(|(i, c)| if *c == u32::MAX { f32::INFINITY } else {
        let (x, y) = ((i % w) as f32 - (*c as usize % w) as f32, (i / w) as f32 - (*c as usize / w) as f32);
        x.hypot(y)
    }).collect()
}

/// Devuelve al objeto lo que una máscara de red se deja. El borde hinchado de una malla es una franja fina; una rueda negra que la red no
/// ve es un trozo grueso, y un agujero en medio del objeto no es fondo. La máscara solo puede quitar franjas de hasta `franja` (m).
/// `false`: la máscara no se parece al objeto y hay que tirar la foto.
pub fn corrige(malla: &Mesh, foto: &mut Mascara, franja: f32, toca: &(dyn Fn(Vec3) -> bool + Sync)) -> bool {
    let (w, h) = (foto.w, foto.h);
    let mapa = crate::notas::dibuja(&malla.positions, &malla.indices, foto.cam_to_world, foto.k, w, h);
    let (mut suma, mut n) = (0.0f64, 0.0f64);
    let s: Vec<bool> = (0..w * h).map(|i| {
        if mapa.cara[i] == u32::MAX { return false }
        let si = toca(foto.cam_to_world.transform_point3(foto.k.unproject((i % w) as f32 + 0.5, (i / w) as f32 + 0.5, mapa.z[i])));
        if si { suma += mapa.z[i] as f64; n += 1.0 }
        si
    }).collect();
    if n < 100.0 { return false }
    let mm = (suma / n) as f32 / foto.k.fx;
    // Silueta de la malla sin sus agujeros: cerrada 6 mm, y rellena.
    let cierre = 0.006 / mm;
    let ancha: Vec<bool> = distancia(w, h, &s).iter().map(|d| *d <= cierre).collect();
    let mut s: Vec<bool> = distancia(w, h, &ancha.iter().map(|x| !x).collect::<Vec<_>>()).iter().zip(&s).map(|(d, s)| *d > cierre || *s).collect();
    rellena(w, h, &mut s);
    let falta: Vec<bool> = s.iter().zip(&foto.m).map(|(s, m)| *s && *m == 0).collect();
    let nucleo: Vec<bool> = distancia(w, h, &falta.iter().map(|x| !x).collect::<Vec<_>>()).iter().zip(&falta).map(|(d, f)| *f && 2.0 * d * mm > franja).collect();
    let cerca = (0.5 * franja + 0.001) / mm;
    distancia(w, h, &nucleo).iter().enumerate().filter(|(i, d)| falta[*i] && **d < cerca).for_each(|(i, _)| foto.m[i] = 255);
    let mut llena: Vec<bool> = foto.m.iter().map(|m| *m > 0).collect();
    rellena(w, h, &mut llena);
    (0..w * h).filter(|&i| s[i] && llena[i]).for_each(|i| foto.m[i] = 255);
    let (a, b) = (0..w * h).filter(|&i| s[i]).fold((0, 0), |x, i| (x.0 + (foto.m[i] > 0) as usize, x.1 + 1));
    a * 10 >= b * 7
}

/// Rellena lo que no comunica con el borde de la imagen.
fn rellena(w: usize, h: usize, m: &mut [bool]) {
    let mut fuera = vec![false; w * h];
    let mut pila: Vec<usize> = (0..w).flat_map(|x| [x, (h - 1) * w + x]).chain((0..h).flat_map(|y| [y * w, y * w + w - 1])).collect();
    while let Some(i) = pila.pop() {
        if fuera[i] || m[i] { continue }
        fuera[i] = true;
        let (x, y) = (i % w, i / w);
        if x > 0 { pila.push(i - 1) }
        if x + 1 < w { pila.push(i + 1) }
        if y > 0 { pila.push(i - w) }
        if y + 1 < h { pila.push(i + w) }
    }
    m.iter_mut().zip(&fuera).for_each(|(m, f)| *m |= !f);
}

/// Recorta la malla. `toca` dice qué puntos se pueden mover: la mesa también queda fuera de la máscara y no sobra.
pub fn recorta(malla: &Mesh, fotos: &[Mascara], par: &Parametros, toca: &(dyn Fn(Vec3) -> bool + Sync)) -> (Mesh, Informe) {
    let cerca: Vec<Vec<u32>> = fotos.par_iter().map(cercano).collect();
    let inv: Vec<Mat4> = fotos.iter().map(|f| f.cam_to_world.inverse()).collect();
    // Lo que se sale (m) y hacia dónde, en la foto que más; `None` si no se ponen de acuerdo.
    let fuera = |p: Vec3, margen: f32| -> Option<Vec3> {
        let (mut n, mut votos, mut peor) = (0usize, 0usize, (0.0f32, Vec3::ZERO));
        for ((f, c), inv) in fotos.iter().zip(&cerca).zip(&inv) {
            let q = inv.transform_point3(p);
            if q.z < 0.03 { continue }
            let (x, y) = (f.k.fx * q.x / q.z + f.k.cx, f.k.fy * q.y / q.z + f.k.cy);
            if x < 0.0 || y < 0.0 || x >= f.w as f32 || y >= f.h as f32 { continue }
            n += 1;
            let i = y as usize * f.w + x as usize;
            if c[i] == u32::MAX { n -= 1; continue }
            if c[i] as usize == i { continue }
            let (dx, dy) = ((c[i] as usize % f.w) as f32 + 0.5 - x, (c[i] as usize / f.w) as f32 + 0.5 - y);
            let v = Vec3::new(dx * q.z / f.k.fx, dy * q.z / f.k.fy, 0.0);
            let d = v.length();
            if d > margen && d < par.tope {
                votos += 1;
                if d > peor.0 { peor = (d, f.cam_to_world.transform_vector3(v)) }
            }
        }
        (votos >= par.fotos && votos as f32 >= par.parte * n as f32).then_some(peor.1)
    };
    let p0: Vec<Vec3> = malla.positions.iter().map(|p| Vec3::from(*p)).collect();
    let sale: Vec<bool> = p0.par_iter().map(|p| toca(*p) && fuera(*p, par.margen).is_some()).collect();
    let mut inf = Informe { fuera: sale.iter().filter(|x| **x).count(), movido: 0.0 };
    let mut o = malla.clone();
    if inf.fuera == 0 { return (o, inf) }
    if par.borrar {
        o.indices = malla.indices.chunks_exact(3).filter(|t| !t.iter().any(|i| sale[*i as usize])).flatten().copied().collect();
        return (o, inf);
    }
    let mut vec: Vec<Vec<u32>> = vec![Vec::new(); p0.len()];
    for t in malla.indices.chunks_exact(3) { for k in 0..3 { vec[t[k] as usize].extend([t[(k + 1) % 3], t[(k + 2) % 3]]) } }
    // Se mueve lo que sobra; lo que lo rodea solo se suaviza.
    let mut zona = sale.clone();
    for _ in 0..2 {
        let z = zona.clone();
        (0..z.len()).filter(|&i| z[i]).for_each(|i| vec[i].iter().for_each(|j| zona[*j as usize] = true));
    }
    let mut p = p0.clone();
    for v in 0..par.vueltas {
        // Hasta el borde de la máscara, sin el margen: si no, se quedaría siempre un margen fuera.
        let empuja: Vec<Vec3> = (0..p.len()).into_par_iter().map(|i| if sale[i] { let mut q = p[i]; for _ in 0..3 { match fuera(q, 0.0003) { Some(d) => q += d, None => break } } q } else { p[i] }).collect();
        if v + 1 == par.vueltas {
            p = empuja;
            break;
        }
        // Suavizar sin encoger (Taubin): una pasada hacia la media de los vecinos y otra, algo mayor, al revés.
        p = [0.5f32, -0.53].iter().fold(empuja, |q, &l| {
            (0..q.len()).into_par_iter().map(|i| {
                if !zona[i] || vec[i].is_empty() { return q[i] }
                q[i].lerp(vec[i].iter().map(|j| q[*j as usize]).sum::<Vec3>() / vec[i].len() as f32, l)
            }).collect()
        });
    }
    inf.movido = (0..p.len()).filter(|&i| sale[i]).map(|i| p[i].distance(p0[i])).sum::<f32>() / inf.fuera as f32;
    o.positions = p.iter().map(|p| p.to_array()).collect();
    o.recompute_normals();
    (o, inf)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn escena() -> (Mesh, Vec<Mascara>) {
        // Esfera de 5 cm con un bulto de 1 cm hacia +x.
        let (mut m, n) = (Mesh::default(), 48u32);
        for j in 0..=n { for i in 0..2 * n {
            let (a, b) = (j as f32 / n as f32 * std::f32::consts::PI, i as f32 / n as f32 * std::f32::consts::PI);
            let d = Vec3::new(a.sin() * b.cos(), a.cos(), a.sin() * b.sin());
            m.positions.push((d * (0.05 + if d.x > 0.93 { 0.01 } else { 0.0 })).to_array());
        } }
        for j in 0..n { for i in 0..2 * n {
            let (a, b) = (j * 2 * n + i, j * 2 * n + (i + 1) % (2 * n));
            m.indices.extend([a, b, a + 2 * n, b, b + 2 * n, a + 2 * n]);
        } }
        let k = Intrinsics { fx: 400.0, fy: 400.0, cx: 160.0, cy: 120.0 };
        let f = (0..16).map(|i| {
            let (a, e) = (i as f32 * 0.7854, [0.2f32, 0.8][i / 8]);
            let ojo = Vec3::new(a.cos() * e.cos(), e.sin(), a.sin() * e.cos()) * 0.35;
            let z = -ojo.normalize();
            let x = z.cross(Vec3::Y).normalize();
            let c = Mat4::from_cols(x.extend(0.0), z.cross(x).extend(0.0), z.extend(0.0), ojo.extend(1.0));
            let mask = (0..320 * 240).map(|j| {
                let d = c.transform_vector3(k.unproject((j % 320) as f32 + 0.5, (j / 320) as f32 + 0.5, 1.0)).normalize();
                if ojo.cross(d).length() < 0.05 { 255 } else { 0 }
            }).collect();
            Mascara { w: 320, h: 240, k, cam_to_world: c, m: mask }
        }).collect();
        (m, f)
    }

    fn peor(m: &Mesh) -> f32 { m.positions.iter().map(|p| (Vec3::from(*p).length() - 0.05).abs()).fold(0.0, f32::max) }

    #[test]
    fn un_bulto_vuelve_a_la_silueta_y_lo_bueno_no_se_mueve() {
        let (m, f) = escena();
        let (r, i) = recorta(&m, &f, &Parametros::default(), &|_| true);
        assert!(peor(&m) > 0.009 && peor(&r) < 0.0025, "{} → {} {i:?}", peor(&m), peor(&r));
        let quieto = m.positions.iter().zip(&r.positions).filter(|(a, _)| Vec3::from(**a).x < 0.0).all(|(a, b)| a == b);
        assert!(quieto);
    }

    /// A todas las máscaras les falta un trozo grueso, como una rueda negra que la red no ve: no se puede comer el objeto.
    #[test]
    fn un_trozo_que_la_red_no_ve_se_devuelve() {
        let (m, mut f) = escena();
        let si = |_: Vec3| true;
        for f in &mut f {
            let inv = f.cam_to_world.inverse();
            let c = f.k.project(inv.transform_point3(Vec3::new(0.0, 0.03, 0.03))).unwrap();
            let w = f.w;
            f.m.iter_mut().enumerate().filter(|(i, _)| ((i % w) as f32 - c.0).hypot((i / w) as f32 - c.1) < 28.0).for_each(|(_, v)| *v = 0);
        }
        let par = Parametros { tope: 0.012, ..Default::default() };
        let mal = recorta(&m, &f, &par, &si).0;
        assert!(f.iter_mut().all(|f| corrige(&m, f, 0.012, &si)));
        let bien = recorta(&m, &f, &par, &si).0;
        assert!(peor(&mal) > 0.008 && peor(&bien) < 0.003, "{} {}", peor(&mal), peor(&bien));
    }

    #[test]
    fn dos_mascaras_malas_no_se_comen_nada() {
        let (m, mut f) = escena();
        let (bien, _) = recorta(&m, &f, &Parametros::default(), &|_| true);
        // Dos fotos a las que les falta media máscara.
        for f in &mut f[2..4] { let w = f.w; f.m.iter_mut().enumerate().filter(|(i, _)| i % w < 160).for_each(|(_, v)| *v = 0) }
        let (mal, _) = recorta(&m, &f, &Parametros::default(), &|_| true);
        let lejos = bien.positions.iter().zip(&mal.positions).filter(|(a, _)| Vec3::from(**a).x < 0.03).map(|(a, b)| Vec3::from(*a).distance(Vec3::from(*b))).fold(0.0, f32::max);
        assert!(lejos < 0.001, "{lejos}");
    }
}
