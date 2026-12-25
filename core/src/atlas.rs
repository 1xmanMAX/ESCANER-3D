//! Despliegue UV: parte la malla en trozos casi planos, los aplana en proyección ortogonal y los encaja
//! en un atlas. Proyectar sin deformar conserva la escala: un texel mide lo mismo en todo el trozo.
//!
//! Ideas (sin código ajeno): crecimiento de regiones por normales como xatlas (MIT) y encaje por
//! horizonte de Lévy et al. 2002 (LSCM).

use glam::{Vec2, Vec3};
use rustc_hash::FxHashMap;
use std::collections::BinaryHeap;

/// Trozo de malla con su plano de proyección.
#[derive(Clone, Debug)]
pub struct Trozo {
    pub caras: Vec<u32>,
    pub eje_x: Vec3,
    pub eje_y: Vec3,
    /// Esquina mínima en el plano (m).
    pub min: Vec2,
    /// Tamaño en el plano (m).
    pub tam: Vec2,
    /// Texeles por metro.
    pub densidad: f32,
    /// Esquina en el atlas (texeles), ya con margen.
    pub pos: Vec2,
}

impl Trozo {
    /// Punto 3D → texeles del atlas.
    #[inline]
    pub fn texel(&self, p: Vec3) -> Vec2 {
        self.pos + (Vec2::new(self.eje_x.dot(p), self.eje_y.dot(p)) - self.min) * self.densidad
    }
}

pub fn normal_cara(p: &[Vec3], t: &[u32]) -> Vec3 {
    let a = p[t[0] as usize];
    (p[t[1] as usize] - a).cross(p[t[2] as usize] - a) // longitud = 2 × área
}

/// Caras vecinas por arista (`u32::MAX` = borde). En aristas con más de dos caras solo se unen dos.
pub fn vecinas(indices: &[u32]) -> Vec<[u32; 3]> {
    let mut abiertas: FxHashMap<(u32, u32), (u32, u8)> = FxHashMap::default();
    let mut out = vec![[u32::MAX; 3]; indices.len() / 3];
    for (f, t) in indices.chunks_exact(3).enumerate() {
        for k in 0..3 {
            let (a, b) = (t[k], t[(k + 1) % 3]);
            let clave = (a.min(b), a.max(b));
            match abiertas.remove(&clave) {
                Some((g, j)) => {
                    out[f][k] = g;
                    out[g as usize][j as usize] = f as u32;
                }
                None => {
                    abiertas.insert(clave, (f as u32, k as u8));
                }
            }
        }
    }
    out
}

/// Recorre los centros de texel dentro del triángulo: f(x, y, baricéntricas). `holgura` en texeles lo agranda.
pub fn rasteriza(t: [Vec2; 3], ancho: usize, alto: usize, holgura: f32, mut f: impl FnMut(usize, usize, Vec3)) {
    let area = (t[1] - t[0]).perp_dot(t[2] - t[0]);
    if area.abs() < 1e-9 {
        return;
    }
    // Altura de cada baricéntrica por texel: convierte la holgura a baricéntricas.
    let tol = [0, 1, 2].map(|k| holgura * (t[(k + 2) % 3] - t[(k + 1) % 3]).length() / area.abs());
    let lo = (t[0].min(t[1]).min(t[2]) - holgura - 0.5).ceil().max(Vec2::ZERO);
    let hi = (t[0].max(t[1]).max(t[2]) + holgura - 0.5).floor().min(Vec2::new(ancho as f32 - 1.0, alto as f32 - 1.0));
    if hi.x < lo.x || hi.y < lo.y {
        return;
    }
    for y in lo.y as usize..=hi.y as usize {
        for x in lo.x as usize..=hi.x as usize {
            let p = Vec2::new(x as f32 + 0.5, y as f32 + 0.5);
            let b0 = (t[2] - t[1]).perp_dot(p - t[1]) / area;
            let b1 = (t[0] - t[2]).perp_dot(p - t[2]) / area;
            let b = Vec3::new(b0, b1, 1.0 - b0 - b1);
            if b.x >= -tol[0] && b.y >= -tol[1] && b.z >= -tol[2] {
                f(x, y, b);
            }
        }
    }
}

#[derive(PartialEq)]
struct Cola(f32, u32);
impl Eq for Cola {}
impl PartialOrd for Cola {
    fn partial_cmp(&self, o: &Self) -> Option<std::cmp::Ordering> {
        Some(self.cmp(o))
    }
}
impl Ord for Cola {
    fn cmp(&self, o: &Self) -> std::cmp::Ordering {
        self.0.total_cmp(&o.0).then(o.1.cmp(&self.1))
    }
}

/// Divide la malla en trozos desplegables sin solapes. Las caras de área nula quedan fuera.
pub fn trocea(p: &[Vec3], indices: &[u32]) -> Vec<Trozo> {
    let caras: Vec<&[u32]> = indices.chunks_exact(3).collect();
    let n: Vec<Vec3> = caras.iter().map(|t| normal_cara(p, t)).collect();
    let vec = vecinas(indices);
    // Normales suavizadas: la malla del LiDAR tiene ruido y sin esto saldrían miles de trozos.
    let mut s = n.clone();
    for _ in 0..4 {
        s = (0..s.len())
            .map(|f| vec[f].iter().filter(|&&g| g != u32::MAX).fold(s[f], |a, &g| a + s[g as usize] * 0.5))
            .collect();
    }
    s.iter_mut().for_each(|v| *v = v.normalize_or_zero());
    let u: Vec<Vec3> = n.iter().map(|v| v.normalize_or_zero()).collect();

    let plana = |f: usize| vec[f].iter().filter(|&&g| g != u32::MAX).map(|&g| s[f].dot(s[g as usize])).fold(1.0f32, f32::min);
    let mut orden: Vec<(u32, f32, u32)> =
        (0..caras.len()).map(|f| ((plana(f) * 20.0) as u32, n[f].length(), f as u32)).collect();
    orden.sort_by(|a, b| b.0.cmp(&a.0).then(b.1.total_cmp(&a.1)).then(a.2.cmp(&b.2)));

    let mut hecha: Vec<bool> = n.iter().map(|v| v.length() < 1e-14).collect();
    let mut out = Vec::new();
    // Las caras expulsadas por solape vuelven a la lista.
    let mut lista: Vec<u32> = orden.iter().map(|o| o.2).collect();
    while !lista.is_empty() {
        let mut resto = Vec::new();
        for &semilla in &lista {
            if hecha[semilla as usize] {
                continue;
            }
            let mut suma = Vec3::ZERO;
            let mut grupo: Vec<u32> = Vec::new();
            let mut cola = BinaryHeap::from([Cola(1.0, semilla)]);
            while let Some(Cola(_, f)) = cola.pop() {
                let f = f as usize;
                if hecha[f] {
                    continue;
                }
                let eje = suma.normalize_or(u[f]);
                if !grupo.is_empty() && (s[f].dot(eje) < 0.7 || u[f].dot(eje) < 0.35) {
                    continue;
                }
                hecha[f] = true;
                grupo.push(f as u32);
                suma += n[f];
                let eje = suma.normalize_or(u[f]);
                for &g in &vec[f] {
                    if g != u32::MAX && !hecha[g as usize] {
                        cola.push(Cola(s[g as usize].dot(eje), g));
                    }
                }
            }
            let (t, fuera) = aplana(p, &caras, &u, grupo, suma.normalize_or(u[semilla as usize]));
            for f in fuera {
                hecha[f as usize] = false;
                resto.push(f);
            }
            out.push(t);
        }
        lista = resto;
    }
    out
}

/// Proyecta un grupo de caras en su plano, girado para ocupar el menor rectángulo. Devuelve las que solapan.
fn aplana(p: &[Vec3], caras: &[&[u32]], u: &[Vec3], grupo: Vec<u32>, eje: Vec3) -> (Trozo, Vec<u32>) {
    let (x, y) = eje.any_orthonormal_pair();
    // Que (x, y, eje) sea dextrógira: así ningún trozo sale en espejo.
    let y = if x.cross(y).dot(eje) < 0.0 { -y } else { y };
    let pts: Vec<Vec2> = grupo.iter().flat_map(|&f| caras[f as usize]).map(|&i| p[i as usize]).map(|q| Vec2::new(x.dot(q), y.dot(q))).collect();
    let caja = |a: f32| {
        let (c, s) = (a.cos(), a.sin());
        pts.iter().fold((Vec2::MAX, Vec2::MIN), |(lo, hi), q| {
            let r = Vec2::new(c * q.x + s * q.y, -s * q.x + c * q.y);
            (lo.min(r), hi.max(r))
        })
    };
    let (mut mejor, mut ang) = (f32::MAX, 0.0);
    for i in 0..90 {
        let a = (i as f32).to_radians();
        let (lo, hi) = caja(a);
        let d = hi - lo;
        if d.x * d.y < mejor * 0.999 {
            (mejor, ang) = (d.x * d.y, a);
        }
    }
    let (lo, hi) = caja(ang);
    if (hi - lo).x > (hi - lo).y {
        ang += std::f32::consts::FRAC_PI_2; // lado largo en vertical: el horizonte encaja mejor
    }
    let (c, s) = (ang.cos(), ang.sin());
    let (eje_x, eje_y) = (x * c + y * s, y * c - x * s);
    let mut t = Trozo { caras: grupo, eje_x, eje_y, min: Vec2::ZERO, tam: Vec2::ZERO, densidad: 1.0, pos: Vec2::ZERO };
    let marco = |t: &mut Trozo| {
        let (mut lo, mut hi) = (Vec2::MAX, Vec2::MIN);
        for q in t.caras.iter().flat_map(|&f| caras[f as usize]).map(|&i| p[i as usize]) {
            let r = Vec2::new(t.eje_x.dot(q), t.eje_y.dot(q));
            (lo, hi) = (lo.min(r), hi.max(r));
        }
        (t.min, t.tam) = (lo, hi - lo);
    };
    marco(&mut t);
    // Solapes: dos caras no pueden caer en la misma celda.
    let lado = t.tam.max_element();
    let celda = (lado / 700.0).max(5e-4);
    t.densidad = 1.0 / celda;
    let (w, h) = ((t.tam.x / celda) as usize + 1, (t.tam.y / celda) as usize + 1);
    let mut usada = vec![false; w * h];
    let (mut dentro, mut fuera) = (Vec::new(), Vec::new());
    for &f in &t.caras {
        let q = [0, 1, 2].map(|k| t.texel(p[caras[f as usize][k] as usize]));
        let mut mias = Vec::new();
        let mut choca = u[f as usize].dot(eje) < 0.05;
        rasteriza(q, w, h, -1e-3, |x, y, _| {
            choca |= usada[y * w + x];
            mias.push(y * w + x);
        });
        if choca && !dentro.is_empty() {
            fuera.push(f);
        } else {
            mias.into_iter().for_each(|i| usada[i] = true);
            dentro.push(f);
        }
    }
    t.caras = dentro;
    if !fuera.is_empty() {
        marco(&mut t);
    }
    (t, fuera)
}

/// Encaja los trozos (con su `densidad` puesta) en un atlas de lado ≤ `max_lado`. Si no caben, baja la densidad
/// de todos por igual. Devuelve (ancho, alto).
///
/// Una malla con mucho ruido da decenas de miles de trozos de una cara, y solo sus márgenes pueden no caber: por eso los de hasta
/// 4 caras llevan un texel de margen. Si aun así hubiera que bajar la densidad a menos de la octava parte, dobla `max_lado`.
pub fn encaja(p: &[Vec3], indices: &[u32], trozos: &mut [Trozo], max_lado: usize, margen: usize) -> (usize, usize) {
    let (mut max_lado, mut vueltas, mut bajada) = (max_lado, 0, 1.0f32);
    const COL: usize = 4;
    if trozos.is_empty() {
        return (16, 16);
    }
    loop {
        // Perfil inferior y superior de cada trozo por columnas de 4 texeles, con margen.
        let perfiles: Vec<Vec<(i32, i32)>> = trozos
            .iter_mut()
            .map(|t| {
                let m = margen_de(t, margen);
                t.pos = Vec2::splat(m);
                let cols = ((t.tam.x * t.densidad + 2.0 * m) as usize) / COL + 1;
                let mut q = vec![(i32::MAX, i32::MIN); cols];
                for &f in &t.caras {
                    let c = [0, 1, 2].map(|k| t.texel(p[indices[f as usize * 3 + k] as usize]));
                    for k in 0..3 {
                        let (a, b) = if c[k].x < c[(k + 1) % 3].x { (c[k], c[(k + 1) % 3]) } else { (c[(k + 1) % 3], c[k]) };
                        let (i0, i1) = (((a.x - m) as usize) / COL, (((b.x + m) as usize) / COL).min(cols - 1));
                        for (i, e) in q.iter_mut().enumerate().take(i1 + 1).skip(i0) {
                            // Tramo de la arista sobre la columna ampliada con el margen.
                            let y = |x: f32| if b.x - a.x < 1e-6 { a.y } else { a.y + (b.y - a.y) * ((x - a.x) / (b.x - a.x)).clamp(0.0, 1.0) };
                            let (y0, y1) = (y((i * COL) as f32 - m), y(((i + 1) * COL) as f32 + m));
                            let extremos = if b.x - a.x < 1e-6 { (a.y.min(b.y), a.y.max(b.y)) } else { (y0.min(y1), y0.max(y1)) };
                            e.0 = e.0.min((extremos.0 - m).floor() as i32);
                            e.1 = e.1.max((extremos.1 + m).ceil() as i32);
                        }
                    }
                }
                q
            })
            .collect();
        let area: f64 = perfiles.iter().flatten().filter(|e| e.1 > e.0).map(|e| ((e.1 - e.0) as usize * COL) as f64).sum();
        let ancho_min = perfiles.iter().map(|q| q.len() * COL).max().unwrap();
        let ancho = (((area * 1.08).sqrt() as usize).max(ancho_min).min(max_lado) / 16 + 1) * 16;
        let ancho = ancho.min(max_lado / 16 * 16);
        let mut horizonte = vec![0i32; ancho / COL];
        let mut orden: Vec<usize> = (0..trozos.len()).collect();
        orden.sort_by(|&a, &b| (trozos[b].tam.y * trozos[b].densidad).total_cmp(&(trozos[a].tam.y * trozos[a].densidad)));
        let mut cabe = ancho_min <= ancho;
        if cabe {
            for &i in &orden {
                let q = &perfiles[i];
                let (mut mejor, mut px) = (i32::MAX, 0);
                for x in 0..=horizonte.len() - q.len() {
                    let mut y = 0;
                    for (j, e) in q.iter().enumerate() {
                        if e.1 > e.0 {
                            y = y.max(horizonte[x + j] - e.0);
                        }
                        if y >= mejor {
                            break;
                        }
                    }
                    if y < mejor {
                        (mejor, px) = (y, x);
                    }
                }
                for (j, e) in q.iter().enumerate() {
                    if e.1 > e.0 {
                        horizonte[px + j] = mejor + e.1;
                    }
                }
                let m = margen_de(&trozos[i], margen);
                trozos[i].pos = Vec2::new((px * COL) as f32 + m, mejor as f32 + m);
            }
        }
        let alto = (horizonte.iter().copied().max().unwrap() as usize).div_ceil(16) * 16;
        cabe &= alto <= max_lado;
        if cabe {
            return (ancho, alto.max(16));
        }
        let k = (max_lado as f32 / alto.max(1) as f32).sqrt().min(max_lado as f32 / ancho_min as f32).min(1.0) * 0.97;
        vueltas += 1;
        // Si los márgenes pesan más que los trozos, encoger poco a poco no acaba nunca.
        let k = if vueltas > 6 { k * 0.8 } else { k };
        bajada *= k;
        if bajada < 0.125 && max_lado < 16384 {
            (max_lado, vueltas) = (max_lado * 2, 0);
            trozos.iter_mut().for_each(|t| t.densidad *= 0.5 * k / bajada);
            bajada = 0.5;
        } else {
            trozos.iter_mut().for_each(|t| t.densidad *= k);
        }
    }
}

fn margen_de(t: &Trozo, margen: usize) -> f32 {
    if t.caras.len() <= 4 { margen.min(1) as f32 } else { margen as f32 }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Cubo de lado 1 con caras de 8×8 cuadros.
    fn cubo() -> (Vec<Vec3>, Vec<u32>) {
        let (mut p, mut t) = (Vec::new(), Vec::new());
        let mut ids: FxHashMap<[i32; 3], u32> = FxHashMap::default();
        for eje in 0..3 {
            for lado in [0, 8] {
                for i in 0..8 {
                    for j in 0..8 {
                        let mut v = |a: i32, b: i32| {
                            let mut c = [0; 3];
                            (c[eje], c[(eje + 1) % 3], c[(eje + 2) % 3]) = (lado, a, b);
                            *ids.entry(c).or_insert_with(|| {
                                p.push(Vec3::new(c[0] as f32, c[1] as f32, c[2] as f32) / 8.0);
                                p.len() as u32 - 1
                            })
                        };
                        let q = [v(i, j), v(i + 1, j), v(i + 1, j + 1), v(i, j + 1)];
                        t.extend(if lado == 0 { [q[0], q[2], q[1], q[0], q[3], q[2]] } else { [q[0], q[1], q[2], q[0], q[2], q[3]] });
                    }
                }
            }
        }
        (p, t)
    }

    #[test]
    fn cubo_sin_solapes() {
        let (p, t) = cubo();
        let mut tr = trocea(&p, &t);
        assert!((3..=6).contains(&tr.len()), "{} trozos", tr.len());
        assert_eq!(tr.iter().map(|c| c.caras.len()).sum::<usize>(), t.len() / 3);
        tr.iter_mut().for_each(|c| c.densidad = 400.0);
        let (w, h) = encaja(&p, &t, &mut tr, 512, 3);
        assert!(w <= 512 && h <= 512);
        let mut dueno = vec![usize::MAX; w * h];
        for (i, c) in tr.iter().enumerate() {
            for &f in &c.caras {
                let q = [0, 1, 2].map(|k| c.texel(p[t[f as usize * 3 + k] as usize]));
                assert!(q.iter().all(|q| q.x >= 2.0 && q.y >= 2.0 && q.x <= w as f32 - 2.0 && q.y <= h as f32 - 2.0));
                // Con 2 texeles de holgura no se pisan trozos distintos.
                rasteriza(q, w, h, 2.0, |x, y, _| {
                    let d = &mut dueno[y * w + x];
                    assert!(*d == usize::MAX || *d == i, "trozos {} y {i} se pisan", *d);
                    *d = i;
                });
            }
        }
    }

    /// Miles de caras sueltas, como las motas de un escaneo con ruido: tiene que acabar y dejarles sitio.
    #[test]
    fn caras_sueltas() {
        let (mut p, mut t) = (Vec::new(), Vec::new());
        for i in 0..40_000u32 {
            let o = Vec3::new((i % 200) as f32, (i / 200) as f32, (i * 7 % 13) as f32) * 0.01;
            p.extend([o, o + Vec3::X * 0.004, o + Vec3::Y * 0.004]);
            t.extend([3 * i, 3 * i + 1, 3 * i + 2]);
        }
        let mut c = trocea(&p, &t);
        assert_eq!(c.len(), 40_000);
        c.iter_mut().for_each(|c| c.densidad = 2000.0);
        let (w, h) = encaja(&p, &t, &mut c, 512, 3);
        assert!(w <= 2048 && h <= 2048 && c[0].densidad >= 200.0, "{w}×{h}, {}", c[0].densidad);
    }
}
