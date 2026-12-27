//! Coloca fotos sueltas o de un vídeo (sin ARKit ni LiDAR): de dónde se hizo cada una y con qué focal. Todo sale solo de las fotos, así que el tamaño es arbitrario.
//!
//! 1. Puntos SIFT de cada foto y sus parejas en las demás, comprobadas con la geometría de dos fotos (`vistas`).
//! 2. Arranque: con dos fotos bien separadas y, después, una foto más cada vez (tres puntos y RANSAC); o con unas poses aproximadas que da una red.
//! 3. Rondas de triangular, ajustar (`haces`) y quitar lo que no casa.
//!
//! El esquema es el de siempre (Schönberger y Frahm, «Structure-from-Motion Revisited», CVPR 2016); las rondas del final, de Keystone y VGGT-μ. Código propio.

pub mod afina;
pub mod ffi;
pub mod haces;
pub mod sift;
pub mod vistas;

use glam::{DMat3, DVec2, DVec3};
use haces::{Ancla, Lente, Opciones, Pista, ajusta, solo_pose};
use rayon::prelude::*;
use sift::Puntos;
use vistas::{Azar, Pose, cruza, descompone, esencial5, pose3, sampson};

#[derive(Clone)]
pub struct Par { pub a: usize, pub b: usize, pub m: Vec<(u32, u32)>, pub e: DMat3 }

pub struct Resultado { pub lente: Lente, pub poses: Vec<Option<Pose>>, pub pistas: Vec<Pista>, /// Error mediano en píxeles.
    pub error: f64 }

impl Resultado {
    pub fn puestas(&self) -> usize { self.poses.iter().flatten().count() }
}

const MINIMO: usize = 15;

struct Obra<'a> { puntos: &'a [Puntos], pares: &'a [Par], lente: Lente, focal0: f64, /// Un píxel de los de 1.600 de lado, que es para lo que están puestos los umbrales.
    u: f64, distorsion: bool, ancla: Option<Ancla> }

fn px(p: &Puntos, i: u32) -> DVec2 { let q = p.p[i as usize]; DVec2::new(q.x as f64, q.y as f64) }

/// Las parejas de dos fotos que cumplen una misma geometría.
fn comprueba(l: &Lente, u: f64, pa: &Puntos, pb: &Puntos, m: Vec<(u32, u32)>, semilla: u64) -> Option<(Vec<(u32, u32)>, DMat3)> {
    if m.len() < MINIMO { return None; }
    let q: Vec<(DVec2, DVec2)> = m.iter().map(|&(i, j)| (l.normal(px(pa, i)), l.normal(px(pb, j)))).collect(); let tope = (4.0 * u / l.f).powi(2); let mut az = Azar(semilla * 7919 + 12345); let mut mejor = (0, DMat3::ZERO); let mut faltan = 2000usize; let mut v = 0;
    while v < faltan {
        v += 1; let s = az.distintos::<5>(q.len());
        for e in esencial5(&s.map(|i| q[i].0), &s.map(|i| q[i].1)) {
            let n = q.iter().filter(|(a, b)| sampson(&e, *a, *b) < tope).count();
            if n > mejor.0 { mejor = (n, e); let w = (n as f64 / q.len() as f64).powi(5); faltan = faltan.min(((1e-4f64).ln() / (1.0 - w).max(1e-12).ln()).ceil().max(30.0) as usize); }
        }
    }
    if mejor.0 < MINIMO { return None; }
    Some((m.iter().zip(&q).filter(|(_, (a, b))| sampson(&mejor.1, *a, *b) < tope).map(|(m, _)| *m).collect(), mejor.1))
}

/// Qué parejas de fotos merece la pena comparar enteras: con muchas, cada una con las `VECINAS` con las que más tiene en común (ahí entran las vueltas al mismo
/// sitio) y con las `seguidas` que van detrás.
pub fn candidatas(puntos: &[Puntos], seguidas: usize) -> Vec<(usize, usize)> {
    const VECINAS: usize = 12;
    let n = puntos.len(); let todas: Vec<(usize, usize)> = (0..n).flat_map(|i| (i + 1..n).map(move |j| (i, j))).collect(); if n <= VECINAS + 1 { return todas; }
    let c: Vec<usize> = todas.par_iter().map(|&(a, b)| sift::comun(&puntos[a], &puntos[b])).collect(); let mut suyas = vec![Vec::new(); n]; for (&(a, b), &c) in todas.iter().zip(&c) { if c >= 4 { suyas[a].push((c, b)); suyas[b].push((c, a)); } }
    let mut o: Vec<(usize, usize)> = suyas.into_iter().enumerate().flat_map(|(a, mut v)| { v.sort_by(|x, y| y.cmp(x)); v.truncate(VECINAS); v.into_iter().map(move |(_, b)| (a.min(b), a.max(b))) }).collect(); o.extend(todas.iter().filter(|p| p.1 - p.0 <= seguidas)); o.sort_unstable(); o.dedup(); o
}

/// Busca y comprueba parejas entre las fotos dadas.
pub fn empareja(l: &Lente, puntos: &[Puntos], cuales: &[(usize, usize)], sigue: &(dyn Fn(f32) -> bool + Sync)) -> Option<Vec<Par>> {
    let u = 2.0 * l.cx.max(l.cy) / 1600.0; let hechos = std::sync::atomic::AtomicUsize::new(0); let para = std::sync::atomic::AtomicBool::new(false); use std::sync::atomic::Ordering::Relaxed;
    let r: Vec<Par> = cuales.par_iter().with_max_len(1).filter_map(|&(a, b)| {
        if para.load(Relaxed) { return None; }
        let m = sift::parejas(&puntos[a], &puntos[b]); let r = comprueba(l, u, &puntos[a], &puntos[b], m, (a * puntos.len() + b) as u64 + 1);
        if !sigue((hechos.fetch_add(1, Relaxed) + 1) as f32 / cuales.len() as f32) { para.store(true, Relaxed); }
        r.map(|(m, e)| Par { a, b, m, e })
    }).collect();
    (!para.load(Relaxed)).then_some(r)
}

impl Obra<'_> {
    fn opciones(&self, vueltas: usize) -> Opciones { Opciones { focal: true, distorsion: self.distorsion, vueltas, robusto: self.u, focal0: self.focal0, ancla: self.ancla.clone() } }

    /// Une las parejas en pistas: un punto del espacio, un solo punto por foto. Primero las parejas de fotos con más en común.
    fn pistas(&self, vale: &dyn Fn(&Par, (u32, u32)) -> bool) -> Vec<Pista> {
        let mut ini = vec![0usize]; for p in self.puntos { ini.push(ini.last().unwrap() + p.p.len()); }
        let mut padre: Vec<u32> = (0..*ini.last().unwrap() as u32).collect(); let mut fotos: Vec<Vec<(u32, u32)>> = (0..self.puntos.len()).flat_map(|f| (0..self.puntos[f].p.len()).map(move |i| vec![(f as u32, i as u32)])).collect();
        fn raiz(p: &mut [u32], mut i: u32) -> u32 { while p[i as usize] != i { p[i as usize] = p[p[i as usize] as usize]; i = p[i as usize]; } i }
        let mut orden: Vec<&Par> = self.pares.iter().collect(); orden.sort_by_key(|p| std::cmp::Reverse(p.m.len()));
        for p in orden { for &m in &p.m {
            if !vale(p, m) { continue; }
            let (a, b) = (raiz(&mut padre, (ini[p.a] + m.0 as usize) as u32), raiz(&mut padre, (ini[p.b] + m.1 as usize) as u32)); if a == b { continue; }
            if fotos[a as usize].iter().any(|x| fotos[b as usize].iter().any(|y| x.0 == y.0)) { continue; }
            let (g, c) = if fotos[a as usize].len() >= fotos[b as usize].len() { (a, b) } else { (b, a) }; let q = std::mem::take(&mut fotos[c as usize]); fotos[g as usize].extend(q); padre[c as usize] = g;
        } }
        fotos.into_iter().filter(|f| f.len() > 1).map(|f| Pista { x: None, obs: f.into_iter().map(|(f, i)| (f, i, px(&self.puntos[f as usize], i))).collect() }).collect()
    }

    fn cerca(&self, poses: &[Option<Pose>], x: DVec3, o: &(u32, u32, DVec2), tope: f64) -> bool { poses[o.0 as usize].and_then(|c| self.lente.ve(c.lleva(x))).is_some_and(|v| v.distance(o.2) < tope * self.u) }

    /// Sitio de una pista con las fotos ya puestas: el cruce de dos rayos en el que más coinciden, y después el de todos los que coinciden.
    fn triangula(&self, poses: &[Option<Pose>], obs: &[(u32, u32, DVec2)], tope: f64, angulo: f64) -> Option<(DVec3, Vec<(u32, u32, DVec2)>)> {
        let r: Vec<(DVec3, DVec3)> = obs.iter().filter_map(|o| poses[o.0 as usize].map(|c| (c.centro(), c.rayo(self.lente.normal(o.2))))).collect(); let n = r.len(); if n < 2 { return None; }
        let o: Vec<_> = obs.iter().filter(|o| poses[o.0 as usize].is_some()).copied().collect(); let min = angulo.to_radians().cos(); let mut mejor = (0, DVec3::ZERO); let mut probadas = 0;
        'fin: for d in 1..n { for i in 0..n - d {
            let j = i + d; if r[i].1.dot(r[j].1) > min { continue; }
            if let Some(x) = cruza([r[i], r[j]].into_iter()) { let k = o.iter().filter(|o| self.cerca(poses, x, o, tope)).count(); if k > mejor.0 { mejor = (k, x); } }
            probadas += 1; if probadas >= 60 || mejor.0 == n { break 'fin; }
        } }
        if mejor.0 < 2 { return None; }
        let ok: Vec<usize> = (0..n).filter(|&i| self.cerca(poses, mejor.1, &o[i], tope)).collect(); let x = cruza(ok.iter().map(|&i| r[i])).filter(|x| ok.iter().all(|&i| self.cerca(poses, *x, &o[i], tope))).unwrap_or(mejor.1);
        let v: Vec<_> = ok.iter().map(|&i| o[i]).collect(); self.abierto(poses, x, &v, angulo).then_some((x, v))
    }

    fn abierto(&self, poses: &[Option<Pose>], x: DVec3, obs: &[(u32, u32, DVec2)], angulo: f64) -> bool {
        let d: Vec<DVec3> = obs.iter().map(|o| (x - poses[o.0 as usize].unwrap().centro()).normalize()).collect(); let min = angulo.to_radians().cos(); (0..d.len()).any(|i| (0..i).any(|j| d[i].dot(d[j]) < min))
    }

    /// Quita lo que se aparta más de `tope` y los puntos sin apoyo.
    fn filtra(&self, poses: &[Option<Pose>], ps: &mut Vec<Pista>, tope: f64) {
        ps.par_iter_mut().for_each(|p| { let Some(x) = p.x else { return }; p.obs.retain(|o| self.cerca(poses, x, o, tope)); if p.obs.len() < 2 || !self.abierto(poses, x, &p.obs, 1.5) { p.x = None; } });
        ps.retain(|p| p.x.is_some());
    }

    fn situa(&self, poses: &[Option<Pose>], todas: &[Pista], tope: f64) -> Vec<Pista> { todas.par_iter().filter_map(|p| self.triangula(poses, &p.obs, tope, 1.5).map(|(x, obs)| Pista { x: Some(x), obs })).collect() }

    fn error(&self, poses: &[Option<Pose>], ps: &[Pista]) -> f64 {
        let mut e: Vec<f64> = ps.iter().flat_map(|p| p.obs.iter().filter_map(|o| self.lente.ve(poses[o.0 as usize]?.lleva(p.x?)).map(|v| v.distance(o.2)))).collect(); if e.is_empty() { return f64::INFINITY; }
        let m = e.len() / 2; *e.select_nth_unstable_by(m, f64::total_cmp).1
    }

    /// Rondas del final. Con poses de una red, la primera va pareja a pareja y con mucha holgura, para que una equivocada no arrastre a otras.
    fn rondas(&mut self, poses: &mut Vec<Option<Pose>>, topes: &[f64], sueltas: bool) -> Vec<Pista> {
        let mut ps = Vec::new();
        for (v, &tope) in topes.iter().enumerate() {
            let todas = if v == 0 && sueltas { self.pares.iter().flat_map(|p| p.m.iter().map(|&(i, j)| Pista { x: None, obs: vec![(p.a as u32, i, px(&self.puntos[p.a], i)), (p.b as u32, j, px(&self.puntos[p.b], j))] })).collect() }
                else { let (yo, po) = (&*self, &*poses); yo.pistas(&|p, m| { let o = [(p.a as u32, m.0, px(&yo.puntos[p.a], m.0)), (p.b as u32, m.1, px(&yo.puntos[p.b], m.1))]; yo.triangula(po, &o, tope, 0.0).is_some_and(|t| t.1.len() == 2) }) };
            ps = self.situa(poses, &todas, tope);
            for _ in 0..3 { let o = self.opciones(20); ajusta(&mut self.lente, poses, &mut ps, &o); let n: usize = ps.iter().map(|p| p.obs.len()).sum(); self.filtra(poses, &mut ps, tope); let q: usize = ps.iter().map(|p| p.obs.len()).sum(); if (n - q) as f64 <= 0.001 * n as f64 { break; } }
            if self.ancla.is_none() { self.descarta(poses, &mut ps); }
        }
        ps
    }

    /// Una foto con muy pocos puntos no está puesta de verdad.
    fn descarta(&self, poses: &mut [Option<Pose>], ps: &mut Vec<Pista>) {
        let mut n = vec![0; poses.len()]; for p in ps.iter() { for o in &p.obs { n[o.0 as usize] += 1; } }
        for (p, n) in poses.iter_mut().zip(&n) { if *n < MINIMO { *p = None; } }
        ps.iter_mut().for_each(|p| p.obs.retain(|o| poses[o.0 as usize].is_some())); ps.retain(|p| p.obs.len() >= 2);
    }

    /// Dos fotos y su pose relativa, la mediana del ángulo entre rayos y cuántos puntos quedan delante de las dos.
    fn arranque(&self, p: &Par) -> Option<(Pose, f64, usize)> {
        let q: Vec<(DVec2, DVec2)> = p.m.iter().map(|&(i, j)| (self.lente.normal(px(&self.puntos[p.a], i)), self.lente.normal(px(&self.puntos[p.b], j)))).collect();
        descompone(&p.e).into_iter().map(|c| {
            let mut g: Vec<f64> = q.iter().filter_map(|(a, b)| { let (d, e) = (Pose::CERO.rayo(*a), c.rayo(*b)); let x = cruza([(DVec3::ZERO, d), (c.centro(), e)].into_iter())?; (x.z > 0.0 && c.lleva(x).z > 0.0).then(|| d.dot(e).clamp(-1.0, 1.0).acos().to_degrees()) }).collect();
            g.sort_by(f64::total_cmp); (c, g.get(g.len() / 2).copied().unwrap_or(0.0), g.len())
        }).max_by_key(|t| t.2)
    }

    /// Foto a foto desde una pareja.
    fn crece(&mut self, p: &Par, c: Pose, todas: &[Pista], sigue: &(dyn Fn(f32) -> bool + Sync)) -> (Vec<Option<Pose>>, Vec<Pista>) {
        let n = self.puntos.len(); let mut poses = vec![None; n]; poses[p.a] = Some(Pose::CERO); poses[p.b] = Some(c); let mut ps = self.situa(&poses, todas, 4.0); let o = self.opciones(20); let mut op = o; op.focal = false; op.distorsion = false; ajusta(&mut self.lente, &mut poses, &mut ps, &op); self.filtra(&poses, &mut ps, 4.0);
        self.anade(poses, ps, todas, sigue)
    }

    /// Coloca, una a una, las fotos que faltan y ven bastantes puntos conocidos.
    fn anade(&mut self, mut poses: Vec<Option<Pose>>, mut ps: Vec<Pista>, todas: &[Pista], sigue: &(dyn Fn(f32) -> bool + Sync)) -> (Vec<Option<Pose>>, Vec<Pista>) {
        let n = self.puntos.len();
        let mut suyas: Vec<Vec<(u32, u32)>> = vec![Vec::new(); n]; for (k, t) in todas.iter().enumerate() { for o in &t.obs { suyas[o.0 as usize].push((k as u32, o.1)); } }
        let mut de: rustc_hash::FxHashMap<(u32, u32), u32> = Default::default(); for (k, t) in todas.iter().enumerate() { for o in &t.obs { de.insert((o.0, o.1), k as u32); } }
        let mut fallos = vec![0usize; n]; let mut ultimo = poses.iter().flatten().count();
        loop {
            let puestas = poses.iter().flatten().count(); if !sigue(puestas as f32 / n as f32) { break; }
            let mut xs = vec![None; todas.len()]; for t in &ps { for o in &t.obs { if let Some(&k) = de.get(&(o.0, o.1)) { xs[k as usize] = t.x; break; } } }
            // La que más puntos conocidos ve, contando cuánto de la foto ocupan.
            let mut cand: Vec<(usize, usize)> = (0..n).filter(|&i| poses[i].is_none() && fallos[i] < 3).map(|i| {
                let mut c = [false; 64]; let mut k = 0; for &(t, q) in &suyas[i] { if xs[t as usize].is_some() { k += 1; let u = px(&self.puntos[i], q); c[((u.y / (2.0 * self.lente.cy) * 8.0) as usize).min(7) * 8 + ((u.x / (2.0 * self.lente.cx) * 8.0) as usize).min(7)] = true; } }
                (if k >= MINIMO { c.iter().filter(|x| **x).count() * 10000 + k.min(9999) } else { 0 }, i)
            }).filter(|t| t.0 > 0).collect();
            cand.sort_by_key(|t| std::cmp::Reverse(t.0)); let mut puesta = false;
            // Con muchas ya puestas van varias por vuelta, las que ven casi tanto como la mejor: volver a situar todos los puntos es lo que más tarda.
            let tanda = if puestas < 20 { 1 } else { puestas / 10 }; let mut van = 0;
            for &(c, i) in cand.iter().take(3 + tanda) {
                if van == tanda || (van > 0 && c / 10000 * 4 < cand[0].0 / 10000 * 3) { break; }
                let v: Vec<(DVec3, DVec2)> = suyas[i].iter().filter_map(|&(t, q)| xs[t as usize].map(|x| (x, px(&self.puntos[i], q)))).collect();
                if let Some(c) = self.coloca(&v, i as u64 + 1) { poses[i] = Some(c); puesta = true; van += 1; } else { fallos[i] += 1; }
            }
            if !puesta { if cand.is_empty() { break; } else { continue; } }
            ps = self.situa(&poses, todas, 4.0); let puestas = puestas + van;
            if puestas <= 12 || puestas as f64 > 1.12 * ultimo as f64 { let o = self.opciones(if puestas <= 12 { 12 } else { 8 }); ajusta(&mut self.lente, &mut poses, &mut ps, &o); self.filtra(&poses, &mut ps, 4.0); ultimo = puestas; fallos.iter_mut().for_each(|f| *f = (*f).min(2)); }
        }
        (poses, ps)
    }

    /// En una habitación hay cosas repetidas (mesas, sillas, monitores iguales), y una foto puede acabar puesta delante de la que no es, bien casada con ella. Se
    /// delata porque contradice a las que se hicieron justo antes y después, con las que también tiene mucho en común. Devuelve las fotos a quitar y las parejas engañosas.
    /// La idea de buscar contradicciones en el grafo de fotos es de Zach y otros («Disambiguating Visual Relations Using Loop Constraints», CVPR 2010); la regla es propia.
    fn contradicen(&self, poses: &[Option<Pose>], ps: &[Pista]) -> (Vec<usize>, Vec<usize>) {
        const SEGUIDAS: usize = 3; let n = poses.len(); let mut de: rustc_hash::FxHashMap<(u32, u32), u32> = Default::default(); for (k, t) in ps.iter().enumerate() { for o in &t.obs { de.insert((o.0, o.1), k as u32); } }
        // De cada pareja, qué parte de lo que tienen en común acabó siendo el mismo punto: 1 = casa, −1 = se contradice, 0 = no se sabe.
        let v: Vec<i32> = self.pares.par_iter().map(|p| { if poses[p.a].is_none() || poses[p.b].is_none() { return 0; } let k = p.m.iter().filter(|m| de.get(&(p.a as u32, m.0)).is_some_and(|x| de.get(&(p.b as u32, m.1)) == Some(x))).count() as f64 / p.m.len() as f64; if k > 0.3 { 1 } else if k < 0.1 && p.m.len() >= 2 * MINIMO { -1 } else { 0 } }).collect();
        let seguidas = |p: &Par| p.a.abs_diff(p.b) <= SEGUIDAS; let mut fuera = vec![false; n]; let mut malas = Vec::new();
        loop {
            // Tramos: fotos seguidas que casan entre sí.
            let mut t: Vec<usize> = (0..n).collect(); fn raiz(t: &mut [usize], mut i: usize) -> usize { while t[i] != i { t[i] = t[t[i]]; i = t[i]; } i }
            for (p, &v) in self.pares.iter().zip(&v) { if v == 1 && seguidas(p) && !fuera[p.a] && !fuera[p.b] { let (a, b) = (raiz(&mut t, p.a), raiz(&mut t, p.b)); t[a] = b; } }
            let r: Vec<usize> = (0..n).map(|i| raiz(&mut t, i)).collect(); let mut m = vec![(0.0, 0.0, 0usize); n]; for i in 0..n { if poses[i].is_some() && !fuera[i] { m[r[i]].2 += 1; } }
            // Lo que cada tramo tiene a favor y en contra fuera de él. Las seguidas en el tiempo pesan más: es casi seguro que ven lo mismo.
            for (p, &v) in self.pares.iter().zip(&v) { if v != 0 && r[p.a] != r[p.b] && !fuera[p.a] && !fuera[p.b] { let w = p.m.len().min(200) as f64 * if seguidas(p) { 3.0 } else { 1.0 }; for i in [r[p.a], r[p.b]] { if v > 0 { m[i].0 += w } else { m[i].1 += w } } } }
            let mayor = (0..n).max_by_key(|&i| m[i].2).unwrap_or(0); let peor = (0..n).filter(|&i| i != mayor && m[i].2 > 0 && m[i].1 > 0.5 * m[i].0).max_by(|&i, &j| (m[i].1 / (m[i].0 + m[i].1) / m[i].2 as f64).total_cmp(&(m[j].1 / (m[j].0 + m[j].1) / m[j].2 as f64)));
            let Some(k) = peor else { break }; for i in 0..n { if r[i] == k { fuera[i] = true; } }
            for (q, (p, &v)) in self.pares.iter().zip(&v).enumerate() { if v == 1 && (r[p.a] == k) != (r[p.b] == k) && !seguidas(p) { malas.push(q); } }
        }
        // Con filas de mesas idénticas engañan hasta las parejas seguidas, y la foto queda una fila más allá, bien casada con todo. Solo la delata el movimiento: en un vídeo
        // (fotos seguidas que casan) nadie da un salto y vuelve. Se quitan los picos de hasta tres fotos que además contradigan a
        // alguna (al rodear un objeto se salta de altura sin que haya nada mal), con las parejas que los sostenían; quizá las otras la pongan bien.
        let c: Vec<(usize, DVec3)> = (0..n).filter(|&i| !fuera[i]).filter_map(|i| poses[i].map(|p| (i, p.centro()))).collect(); let mut pasos: Vec<f64> = c.windows(2).filter(|w| w[1].0 == w[0].0 + 1).map(|w| w[0].1.distance(w[1].1)).collect();
        let casan = self.pares.iter().zip(&v).filter(|(p, v)| **v == 1 && p.a.abs_diff(p.b) == 1 && !fuera[p.a] && !fuera[p.b]).count();
        if pasos.len() >= 10 && casan * 2 >= pasos.len() {
            pasos.sort_by(f64::total_cmp); let paso = pasos[pasos.len() / 2]; let lejos = |a: &(usize, DVec3), b: &(usize, DVec3)| a.1.distance(b.1) > 2.0 * paso * (b.0 - a.0) as f64; let mut k = 1;
            while k + 1 < c.len() {
                let largo = (1..=3).find(|l| k + l < c.len() && lejos(&c[k - 1], &c[k]) && lejos(&c[k + l - 1], &c[k + l]) && !lejos(&c[k - 1], &c[k + l]) && self.pares.iter().zip(&v).any(|(p, v)| *v < 0 && c[k..k + l].iter().any(|x| x.0 == p.a || x.0 == p.b)));
                if let Some(l) = largo { for x in &c[k..k + l] { fuera[x.0] = true; for (q, (p, &v)) in self.pares.iter().zip(&v).enumerate() { if v == 1 && (p.a == x.0 || p.b == x.0) { malas.push(q); } } } k += l; } k += 1;
            }
        }
        ((0..n).filter(|&i| fuera[i] && poses[i].is_some()).collect(), malas)
    }

    fn coloca(&self, v: &[(DVec3, DVec2)], semilla: u64) -> Option<Pose> {
        if v.len() < MINIMO { return None; }
        let q: Vec<DVec2> = v.iter().map(|t| self.lente.normal(t.1)).collect(); let tope = (8.0 * self.u / self.lente.f).powi(2); let mut az = Azar(semilla * 104729); let mut mejor = (0, Pose::CERO); let (mut k, mut faltan) = (0, 3000usize);
        let bien = |c: &Pose, i: usize| { let y = c.lleva(v[i].0); y.z > 0.0 && (y.truncate() / y.z).distance_squared(q[i]) < tope };
        while k < faltan { k += 1; let s = az.distintos::<3>(v.len()); for c in pose3(&s.map(|i| q[i]), &s.map(|i| v[i].0)) { let n = (0..v.len()).filter(|&i| bien(&c, i)).count(); if n > mejor.0 { mejor = (n, c); let w = (n as f64 / v.len() as f64).powi(3); faltan = faltan.min(((1e-4f64).ln() / (1.0 - w).max(1e-12).ln()).ceil().max(50.0) as usize); } } }
        if mejor.0 < MINIMO || (mejor.0 as f64) < 0.2 * v.len() as f64 { return None; }
        let ok: Vec<(DVec3, DVec2)> = (0..v.len()).filter(|&i| bien(&mejor.1, i)).map(|i| v[i]).collect(); let mut c = mejor.1; solo_pose(&self.lente, &mut c, &ok, self.u); Some(c)
    }
}

/// Quita las fotos que contradicen a sus vecinas y las parejas que las engañaron, e intenta ponerlas otra vez sin ellas. Al final, las que sigan mal se quedan fuera:
/// mejor menos y bien.
fn sin_contradicciones(r: Resultado, puntos: &[Puntos], pares: &[Par], focal0: f64, distorsion: bool, sigue: &(dyn Fn(f32) -> bool + Sync)) -> Resultado {
    let mut r = r; let mut pares = pares.to_vec(); let ver = std::env::var_os("COLOCA_VER").is_some();
    for vuelta in 0..4 {
        let mut o = Obra { puntos, pares: &pares, lente: r.lente, focal0, u: 2.0 * r.lente.cx.max(r.lente.cy) / 1600.0, distorsion, ancla: None }; let (fuera, malas) = o.contradicen(&r.poses, &r.pistas); if ver { eprintln!("vuelta {vuelta}: {} puestas, sobran {fuera:?}, parejas malas {}", r.puestas(), malas.len()); } if fuera.is_empty() || !sigue(1.0) { break; }
        for &i in &fuera { r.poses[i] = None; } let malas: std::collections::HashSet<usize> = malas.into_iter().collect(); let quedan: Vec<Par> = pares.iter().enumerate().filter(|(i, _)| !malas.contains(i)).map(|(_, p)| p.clone()).collect();
        o.pares = &quedan; let ps = o.rondas(&mut r.poses, &[4.0], false); if r.poses.iter().flatten().count() < 3 { r.pistas = ps; break; }
        if vuelta < 3 { let todas = o.pistas(&|_, _| true); let (mut p, _) = o.anade(r.poses.clone(), ps, &todas, sigue); let ps = o.rondas(&mut p, &[4.0, 4.0], false); r.poses = p; r.pistas = ps; } else { r.pistas = ps; }
        r.error = o.error(&r.poses, &r.pistas); r.lente = o.lente; pares = quedan;
    }
    r
}

/// `inicio`: poses aproximadas (de una red), una por foto; con ellas no hace falta arrancar de dos fotos.
pub fn coloca(puntos: &[Puntos], pares: &[Par], lente: Lente, inicio: Option<&[Pose]>, distorsion: bool, sigue: &(dyn Fn(f32) -> bool + Sync)) -> Option<Resultado> {
    let nueva = || Obra { puntos, pares, lente, focal0: lente.f, u: 2.0 * lente.cx.max(lente.cy) / 1600.0, distorsion, ancla: None };
    if let Some(p) = inicio {
        let mut o = nueva(); let mut poses: Vec<Option<Pose>> = p.iter().map(|p| Some(*p)).collect();
        // Con la focal dada, la red falla menos de un grado y un 0,5 % de la distancia a lo que se mira: la mediana de lo que se cruzan sus rayos.
        let mut z: Vec<f64> = pares.iter().flat_map(|q| q.m.iter().step_by(1 + q.m.len() / 50).filter_map(|&(i, j)| { let r = |f: usize, i: u32| (p[f].centro(), p[f].rayo(lente.normal(px(&puntos[f], i)))); let x = cruza([r(q.a, i), r(q.b, j)].into_iter())?; let d = p[q.a].lleva(x).z; (d > 0.0 && d.is_finite()).then_some(d) }).collect::<Vec<_>>()).collect(); if z.is_empty() { return None; }
        z.sort_by(f64::total_cmp); o.ancla = Some(Ancla { poses: p.to_vec(), giro: 0.7f64.to_radians(), centro: 0.005 * z[z.len() / 2] });
 let ps = o.rondas(&mut poses, &[16.0, 8.0, 4.0, 4.0], true); let error = o.error(&poses, &ps);
        return (poses.iter().flatten().count() >= 2).then_some(Resultado { lente: o.lente, poses, pistas: ps, error });
    }
    let o = nueva(); let todas = o.pistas(&|_, _| true); let mut c: Vec<(f64, &Par, Pose)> = pares.par_iter().filter_map(|p| { let (c, g, n) = o.arranque(p)?; (g > 2.0 && n >= 2 * MINIMO).then(|| (n as f64 * g.min(10.0) / 10.0, p, c)) }).collect(); c.sort_by(|a, b| b.0.total_cmp(&a.0));
    let mut mejor: Option<Resultado> = None; let mut usadas: Vec<(usize, usize)> = Vec::new();
    for (_, p, c) in &c {
        if usadas.iter().any(|u| u.0 == p.a || u.1 == p.b || u.0 == p.b || u.1 == p.a) { continue; } // si falla una pareja, sus fotos no son buen arranque
        if usadas.len() >= 5 { break; } usadas.push((p.a, p.b));
        let mut o = nueva(); let (mut poses, _) = o.crece(p, *c, &todas, sigue); if poses.iter().flatten().count() < 3 && puntos.len() > 2 { continue; }
        let ps = o.rondas(&mut poses, &[4.0, 4.0], false); let r = Resultado { lente: o.lente, error: o.error(&poses, &ps), poses, pistas: ps };
        if mejor.as_ref().is_none_or(|m| r.puestas() > m.puestas()) { mejor = Some(r); }
        if mejor.as_ref().unwrap().puestas() as f64 >= 0.9 * puntos.len() as f64 { break; }
    }
    mejor.map(|r| sin_contradicciones(r, puntos, pares, lente.f, distorsion, sigue))
}

/// Repasa los puntos con las propias fotos (`afina`) y vuelve a ajustar. Devuelve qué parte de las observaciones ha encajado.
pub fn repasa(r: &mut Resultado, fotos: &[afina::Gris], focal0: f64, distorsion: bool, vueltas: usize) -> f64 {
    let mut o = Obra { puntos: &[], pares: &[], lente: r.lente, focal0, u: 2.0 * r.lente.cx.max(r.lente.cy) / 1600.0, distorsion, ancla: None }; let mut parte = 0.0;
    for v in 0..vueltas {
        let (bien, todas) = afina::afina(&o.lente, &r.poses, &mut r.pistas, fotos); if v == 0 { parte = bien as f64 / todas.max(1) as f64; }
        let mut op = o.opciones(25); op.robusto = 0.4 * o.u; ajusta(&mut o.lente, &mut r.poses, &mut r.pistas, &op); o.filtra(&r.poses, &mut r.pistas, 1.5); ajusta(&mut o.lente, &mut r.poses, &mut r.pistas, &op);
    }
    r.error = o.error(&r.poses, &r.pistas); r.lente = o.lente; parte
}
