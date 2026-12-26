//! Poses corregidas solo con las fotos: puntos con dibujo que la primera pasada ya sabe dónde están, seguidos con precisión de décimas de píxel en las
//! vecinas, y ajuste de haces con las poses de partida como ancla. Sirve sin LiDAR, y donde hay LiDAR también.
//!
//! El parche se lleva a la vecina con su plano (Lucas y Kanade 1981, con ganancia y brillo) y las poses se resuelven quitando antes los puntos
//! (complemento de Schur, como en cualquier ajuste de haces).

use super::{Ajustes, Escala, Mapa, acuerdos, pon, rayo};
use crate::acabado::Vista;
use crate::camera::Intrinsics;
use glam::{DMat3, DVec3, Mat3, Mat4, Quat, Vec2, Vec3};
use rayon::prelude::*;

/// Lo que se fía de las poses de partida: posición (m) y giro (rad) por eje, y de una coincidencia (píxeles).
const SIGMA_T: f64 = 0.002;
const SIGMA_R: f64 = 0.0015;
const SIGMA_P: f64 = 0.3;
/// Lo que se fía de la focal que dan los datos (relativo).
const SIGMA_F: f64 = 0.02;
const R: i32 = 6;

#[derive(Clone, Copy, Debug, Default)]
pub struct Informe {
    pub puntos: usize,
    pub vistas: usize,
    /// Mediana del desajuste, en píxeles, antes y después.
    pub antes: f32,
    pub despues: f32,
    /// Lo que se han movido las cámaras, de media (m).
    pub movido: f32,
    /// Factor por el que se ha multiplicado la focal de todas las fotos (1 = la de los datos).
    pub focal: f32,
}

struct Obs {
    punto: u32,
    foto: u32,
    q: Vec2,
}

fn lee(g: &[u8], w: usize, h: usize, q: Vec2) -> Option<f32> {
    let (x, y) = (q.x - 0.5, q.y - 0.5);
    if !(x >= 0.0 && y >= 0.0 && x < (w - 1) as f32 && y < (h - 1) as f32) { return None }
    let (u, v) = (x as usize, y as usize);
    let (a, b, i) = (x - u as f32, y - v as f32, v * w + u);
    Some((g[i] as f32 * (1.0 - a) + g[i + 1] as f32 * a) * (1.0 - b) + (g[i + w] as f32 * (1.0 - a) + g[i + w + 1] as f32 * a) * b)
}

/// Dónde cae en la vecina el centro del parche, corrigiendo `q0` hasta que coincide. `v(d)`: posición prevista del desplazamiento `d`.
fn sigue(e: &Escala, i: usize, j: usize, c: Vec2, v: &dyn Fn(Vec2) -> Option<Vec2>) -> Option<Vec2> {
    let (g0, g1) = (&e.gris[i], &e.gris[j]);
    let mut m: Vec<(f32, Vec2)> = Vec::with_capacity(((2 * R + 1) * (2 * R + 1)) as usize);
    for y in -R..=R {
        for x in -R..=R {
            let d = Vec2::new(x as f32, y as f32);
            m.push((lee(g0, e.w, e.h, c + d)?, v(d)?));
        }
    }
    let n = m.len() as f32;
    let a = m.iter().map(|m| m.0).sum::<f32>() / n;
    let sa = m.iter().map(|m| (m.0 - a).powi(2)).sum::<f32>().sqrt();
    let mut s = Vec2::ZERO;
    let mut ncc = 0.0;
    for _ in 0..12 {
        // Gris y pendiente en la vecina.
        let mut p = Vec::with_capacity(m.len());
        for (_, q) in &m {
            let q = *q + s;
            let f = |x: f32, y: f32| lee(g1, e.w, e.h, q + Vec2::new(x, y));
            p.push((f(0.0, 0.0)?, Vec2::new(f(0.5, 0.0)? - f(-0.5, 0.0)?, f(0.0, 0.5)? - f(0.0, -0.5)?)));
        }
        let b = p.iter().map(|p| p.0).sum::<f32>() / n;
        let sb = p.iter().map(|p| (p.0 - b).powi(2)).sum::<f32>().sqrt();
        if sb < 1e-3 { return None }
        let gan = sa / sb;
        let dm = p.iter().map(|p| p.1).sum::<Vec2>() / n;
        let (mut xx, mut xy, mut yy, mut r, mut prod) = (0.0, 0.0, 0.0, Vec2::ZERO, 0.0);
        for ((t, _), (g, d)) in m.iter().zip(&p) {
            let d = (*d - dm) * gan;
            let e = (t - a) - (g - b) * gan;
            xx += d.x * d.x;
            xy += d.x * d.y;
            yy += d.y * d.y;
            r += d * e;
            prod += (t - a) * (g - b);
        }
        ncc = prod / (sa * sb);
        let det = xx * yy - xy * xy;
        // Hace falta dibujo en las dos direcciones: en un canto recto se desliza.
        let menor = 0.5 * (xx + yy - ((xx - yy).powi(2) + 4.0 * xy * xy).sqrt());
        if menor < n * 1.0 { return None }
        let paso = Vec2::new((r.x * yy - r.y * xy) / det, (r.y * xx - r.x * xy) / det).clamp_length_max(1.0);
        s += paso;
        if s.length() > 8.0 { return None }
        if paso.length() < 0.01 { break }
    }
    (ncc > 0.85).then(|| v(Vec2::ZERO).map(|q| q + s)).flatten()
}

/// Corrige las poses de `fotos`. `mapas` y `vec`: la pasada hecha con las poses actuales, a la escala `es[0]`. `None` si no hay bastantes coincidencias.
pub(super) fn corrige(fotos: &mut [Vista], mapas: &[Mapa], vec: &[Vec<usize>], es: &[Escala], a: &Ajustes) -> Option<Informe> {
    let n = fotos.len();
    if mapas.iter().any(|m| (m.w, m.h) != (es[0].w, es[0].h)) { return None }
    let ini: Vec<Mat4> = fotos.iter().map(|f| f.cam_a_mundo).collect();
    // Los puntos de cada foto: el de más dibujo de cada casilla, entre los que confirman varias vecinas.
    let elegidos: Vec<Vec<(Vec2, f32, Vec3)>> = (0..n).map(|i| {
        let m = &mapas[i];
        let (z, g) = (acuerdos(fotos, mapas, vec, i, a), &es[0].gris[i]);
        const C: usize = 18;
        (0..(m.w / C) * (m.h / C)).into_par_iter().filter_map(|c| {
            let (x0, y0) = (c % (m.w / C) * C, c / (m.w / C) * C);
            let mut mejor = (30.0f32, 0);
            for y in (y0..y0 + C).step_by(2) {
                for x in (x0..x0 + C).step_by(2) {
                    if x < 8 || y < 8 || x + 8 >= m.w || y + 8 >= m.h || (z[y * m.w + x].1 as usize) < a.acuerdo { continue }
                    let f = |x: usize, y: usize| g[y * m.w + x] as f32;
                    let (mut xx, mut xy, mut yy) = (0.0, 0.0, 0.0);
                    for v in y - 3..=y + 3 {
                        for u in x - 3..=x + 3 {
                            let (dx, dy) = ((f(u + 1, v) - f(u - 1, v)) * 0.5, (f(u, v + 1) - f(u, v - 1)) * 0.5);
                            xx += dx * dx; xy += dx * dy; yy += dy * dy;
                        }
                    }
                    let menor = 0.5 * (xx + yy - ((xx - yy).powi(2) + 4.0 * xy * xy).sqrt());
                    if menor > mejor.0 { mejor = (menor, y * m.w + x) }
                }
            }
            let p = mejor.1;
            (p > 0).then(|| (Vec2::new((p % m.w) as f32 + 0.5, (p / m.w) as f32 + 0.5) / Vec2::new(m.w as f32, m.h as f32), z[p].0, m.n(p)))
        }).collect()
    }).collect();
    let mut puntos: Vec<DVec3> = vec![];
    let mut inf = Informe { focal: 1.0, ..Default::default() };
    // Primero a poca resolución, que perdona más; luego, dos veces a más.
    let fina = 1.min(es.len() - 1);
    for (vuelta, ne) in [0, fina, fina].into_iter().enumerate() {
        let e = &es[ne];
        let tam = Vec2::new(e.w as f32, e.h as f32);
        let hallado: Vec<(DVec3, Vec<(u32, Vec2)>)> = (0..n).into_par_iter().flat_map_iter(|i| {
            let (fotos, elegidos, foc) = (&*fotos, &elegidos, inf.focal);
            elegidos[i].iter().filter_map(move |(q, z, nor)| {
                let (q, k) = (*q * tam, &con_focal(&e.k[i], foc));
                let x = rayo(k, q) * *z;
                let mut o = vec![(i as u32, q)];
                for j in &vec[i] {
                    let r = fotos[*j].cam_a_mundo.inverse() * fotos[i].cam_a_mundo;
                    let v = |d: Vec2| {
                        let u = rayo(k, q + d);
                        let c = nor.dot(u);
                        if c > -0.05 { return None }
                        let y = r.transform_point3(u * (nor.dot(x) / c));
                        (y.z > 0.05).then(|| pon(&con_focal(&e.k[*j], foc), y))
                    };
                    if let Some(p) = sigue(e, i, *j, q, &v) { o.push((*j as u32, p)) }
                }
                (o.len() >= 3).then(|| (fotos[i].cam_a_mundo.transform_point3(x).as_dvec3(), o))
            })
        }).collect();
        if hallado.len() < 30 * n.min(20) {
            return None;
        }
        puntos = hallado.iter().map(|h| h.0).collect();
        let obs: Vec<Obs> = hallado.iter().enumerate().flat_map(|(p, h)| h.1.iter().map(move |(j, q)| Obs { punto: p as u32, foto: *j, q: *q })).collect();
        let (x, y) = resuelve(fotos, &ini, &mut puntos, &obs, &e.k, 2.0f64.powi(ne as i32) * 0.5, a.ajusta_focal.then_some(&mut inf.focal))?;
        if vuelta == 0 { inf.antes = x * (es[fina].w as f32 / e.w as f32) }
        (inf.despues, inf.vistas) = (y, obs.len());
    }
    fotos.iter_mut().for_each(|f| f.k = con_focal(&f.k, inf.focal));
    inf.puntos = puntos.len();
    inf.movido = fotos.iter().zip(&ini).map(|(f, i)| f.cam_a_mundo.w_axis.distance(i.w_axis)).sum::<f32>() / n as f32;
    Some(inf)
}

fn con_focal(k: &Intrinsics, f: f32) -> Intrinsics {
    Intrinsics { fx: k.fx * f, fy: k.fy * f, ..*k }
}

/// Ajuste de haces; con `focal`, también un factor común a la de todas las fotos. Devuelve la mediana del error (píxeles) antes y después. `escala` agranda la confianza a poca resolución.
fn resuelve(fotos: &mut [Vista], ini: &[Mat4], puntos: &mut [DVec3], obs: &[Obs], ks: &[Intrinsics], escala: f64, focal: Option<&mut f32>) -> Option<(f32, f32)> {
    let n = fotos.len();
    let descompone = |m: &Mat4| { let i = m.inverse(); (Mat3::from_mat4(i).as_dmat3(), i.w_axis.truncate().as_dvec3()) };
    let base: Vec<(DMat3, DVec3)> = ini.iter().map(descompone).collect();
    let mut cam: Vec<(DMat3, DVec3)> = fotos.iter().map(|f| descompone(&f.cam_a_mundo)).collect();
    let ajusta = focal.is_some();
    let mut foc = focal.as_ref().map_or(1.0, |f| **f as f64);
    let error = |foc: f64, c: &(DMat3, DVec3), x: DVec3, o: &Obs| {
        let y = c.0 * x + c.1;
        let k = &ks[o.foto as usize];
        (y, [foc * k.fx as f64 * y.x / y.z + k.cx as f64 - o.q.x as f64, foc * k.fy as f64 * y.y / y.z + k.cy as f64 - o.q.y as f64])
    };
    let sp = SIGMA_P * escala.max(0.5);
    let coste = |foc: f64, cam: &[(DMat3, DVec3)], pts: &[DVec3]| -> f64 {
        let f: f64 = obs.par_iter().map(|o| { let (_, r) = error(foc, &cam[o.foto as usize], pts[o.punto as usize], o); let e = (r[0] * r[0] + r[1] * r[1]) / (sp * sp); 4.0 * (1.0 + e / 4.0).ln() }).sum();
        f + ((foc - 1.0) / SIGMA_F).powi(2) + cam.iter().zip(&base).map(|(c, b)| { let (w, t) = resta(c, b); w.length_squared() / SIGMA_R.powi(2) + t.length_squared() / SIGMA_T.powi(2) }).sum::<f64>()
    };
    let mediana = |foc: f64, cam: &[(DMat3, DVec3)], pts: &[DVec3]| {
        let mut e: Vec<f32> = obs.iter().map(|o| { let r = error(foc, &cam[o.foto as usize], pts[o.punto as usize], o).1; (r[0] * r[0] + r[1] * r[1]).sqrt() as f32 }).collect();
        let m = e.len() / 2;
        *e.select_nth_unstable_by(m, f32::total_cmp).1
    };
    let antes = mediana(foc, &cam, puntos);
    let (mut lambda, mut ahora) = (1e-3f64, coste(foc, &cam, puntos));
    // Las observaciones van seguidas por punto.
    let mut trozos = vec![];
    let mut a = 0;
    while a < obs.len() {
        let b = a + obs[a..].iter().take_while(|o| o.punto == obs[a].punto).count();
        trozos.push((a, b));
        a = b;
    }
    for _ in 0..25 {
        // Seis por cámara y, al final, la focal.
        let d = 6 * n + 1;
        // Por punto: su bloque, el de cada cámara y el cruzado.
        type Bloque = (DMat3, DVec3, Vec<(usize, [[f64; 6]; 6], [f64; 6], [[f64; 3]; 6], [f64; 6])>, (f64, f64, DVec3));
        let bloques: Vec<Bloque> = trozos.par_iter().map(|(a, b)| {
            let (mut hp, mut gp, mut cs, mut fo) = (DMat3::ZERO, DVec3::ZERO, vec![], (0.0, 0.0, DVec3::ZERO));
            for o in &obs[*a..*b] {
                let c = &cam[o.foto as usize];
                let (y, r) = error(foc, c, puntos[o.punto as usize], o);
                let k = &ks[o.foto as usize];
                let w = 1.0 / (sp * sp) / (1.0 + (r[0] * r[0] + r[1] * r[1]) / (4.0 * sp * sp));
                let (iz, fx, fy) = (1.0 / y.z, foc * k.fx as f64, foc * k.fy as f64);
                let ju = [DVec3::new(fx * iz, 0.0, -fx * y.x * iz * iz), DVec3::new(0.0, fy * iz, -fy * y.y * iz * iz)];
                // Lo que se mueve la proyección con la focal.
                let jf = if ajusta { [k.fx as f64 * y.x * iz, k.fy as f64 * y.y * iz] } else { [0.0; 2] };
                let (mut hc, mut gc, mut hx, mut hf) = ([[0.0; 6]; 6], [0.0; 6], [[0.0; 3]; 6], [0.0; 6]);
                for ((j, r), jf) in ju.iter().zip(r).zip(jf) {
                    // y' = y + ω×y + t
                    let jw = y.cross(*j);
                    let jc = [jw.x, jw.y, jw.z, j.x, j.y, j.z];
                    let jp = c.0.transpose() * *j;
                    for u in 0..6 {
                        for v in 0..6 { hc[u][v] += w * jc[u] * jc[v] }
                        gc[u] += w * jc[u] * r;
                        hf[u] += w * jc[u] * jf;
                        for v in 0..3 { hx[u][v] += w * jc[u] * jp[v] }
                    }
                    hp += DMat3::from_cols(jp * jp.x, jp * jp.y, jp * jp.z) * w;
                    gp += jp * (w * r);
                    fo.0 += w * jf * jf;
                    fo.1 += w * jf * r;
                    fo.2 += jp * (w * jf);
                }
                cs.push((o.foto as usize, hc, gc, hx, hf));
            }
            (hp, gp, cs, fo)
        }).collect();
        let mut avance = false;
        for _ in 0..6 {
            let (mut s, mut g) = (vec![0f64; d * d], vec![0f64; d]);
            for (i, (c, b)) in cam.iter().zip(&base).enumerate() {
                let (w, t) = resta(c, b);
                for (k, (v, sg)) in [w.x, w.y, w.z, t.x, t.y, t.z].into_iter().zip([SIGMA_R, SIGMA_R, SIGMA_R, SIGMA_T, SIGMA_T, SIGMA_T]).enumerate() {
                    s[(6 * i + k) * d + 6 * i + k] += 1.0 / (sg * sg);
                    g[6 * i + k] += v / (sg * sg);
                }
            }
            s[d * d - 1] += 1.0 / SIGMA_F.powi(2);
            g[d - 1] += (foc - 1.0) / SIGMA_F.powi(2);
            let inv: Vec<DMat3> = bloques.iter().map(|b| {
                let mut h = b.0;
                for k in 0..3 { h.col_mut(k)[k] *= 1.0 + lambda; h.col_mut(k)[k] += 1e-6 }
                h.inverse()
            }).collect();
            for ((_, gp, cs, fo), inv) in bloques.iter().zip(&inv) {
                let ef = *inv * fo.2;
                s[d * d - 1] += fo.0 * (1.0 + lambda) - ef.dot(fo.2);
                g[d - 1] += fo.1 - ef.dot(*gp);
                for (i, hc, gc, hx, hf) in cs {
                    for u in 0..6 {
                        for v in 0..6 { s[(6 * i + u) * d + 6 * i + v] += hc[u][v] * if u == v { 1.0 + lambda } else { 1.0 } }
                        let e = *inv * DVec3::from_array(hx[u]);
                        g[6 * i + u] += gc[u] - e.dot(*gp);
                        // Cholesky solo mira la mitad de abajo: la focal va en la última fila.
                        s[(d - 1) * d + 6 * i + u] += hf[u] - e.dot(fo.2);
                        for (j, _, _, hy, _) in cs {
                            for v in 0..6 { s[(6 * i + u) * d + 6 * j + v] -= e.dot(DVec3::from_array(hy[v])) }
                        }
                    }
                }
            }
            let Some(x) = cholesky(&mut s, &g, d) else { lambda *= 10.0; continue };
            let nc: Vec<_> = cam.iter().enumerate().map(|(i, c)| {
                let (w, t) = (-DVec3::new(x[6 * i], x[6 * i + 1], x[6 * i + 2]), -DVec3::new(x[6 * i + 3], x[6 * i + 4], x[6 * i + 5]));
                let r = DMat3::from_quat(glam::DQuat::from_scaled_axis(w));
                (r * c.0, r * c.1 + t)
            }).collect();
            let nf = foc - x[d - 1];
            let mut np = puntos.to_vec();
            for (((a, _), (_, gp, cs, fo)), inv) in trozos.iter().zip(&bloques).zip(&inv) {
                let mut v = *gp - fo.2 * x[d - 1];
                for (i, _, _, hx, _) in cs { for u in 0..6 { v -= DVec3::from_array(hx[u]) * x[6 * i + u] } }
                np[obs[*a].punto as usize] -= *inv * v;
            }
            let c = coste(nf, &nc, &np);
            if c < ahora {
                avance = ahora - c > 1e-5 * ahora;
                (cam, foc, ahora, lambda) = (nc, nf, c, (lambda * 0.2).max(1e-9));
                puntos.copy_from_slice(&np);
                break;
            }
            lambda *= 10.0;
        }
        if !avance { break }
    }
    let despues = mediana(foc, &cam, puntos);
    if let Some(f) = focal { *f = foc as f32 }
    for (f, (r, t)) in fotos.iter_mut().zip(&cam) {
        f.cam_a_mundo = Mat4::from_rotation_translation(Quat::from_mat3(&r.as_mat3()).normalize(), t.as_vec3()).inverse();
    }
    Some((antes, despues))
}

/// Giro y desplazamiento que llevan `b` a `c`, en la cámara.
fn resta(c: &(DMat3, DVec3), b: &(DMat3, DVec3)) -> (DVec3, DVec3) {
    let r = c.0 * b.0.transpose();
    (glam::DQuat::from_mat3(&r).to_scaled_axis(), c.1 - r * b.1)
}

fn cholesky(a: &mut [f64], b: &[f64], n: usize) -> Option<Vec<f64>> {
    for j in 0..n {
        for i in j..n {
            let (fi, fj) = (&a[i * n..i * n + j], &a[j * n..j * n + j]);
            let v = a[i * n + j] - fi.iter().zip(fj).map(|(x, y)| x * y).sum::<f64>();
            if i == j {
                if v <= 0.0 { return None }
                a[j * n + j] = v.sqrt();
            } else {
                a[i * n + j] = v / a[j * n + j];
            }
        }
    }
    let mut x = b.to_vec();
    for i in 0..n {
        let s: f64 = (0..i).map(|k| a[i * n + k] * x[k]).sum();
        x[i] = (x[i] - s) / a[i * n + i];
    }
    for i in (0..n).rev() {
        let s: f64 = (i + 1..n).map(|k| a[k * n + i] * x[k]).sum();
        x[i] = (x[i] - s) / a[i * n + i];
    }
    Some(x)
}
