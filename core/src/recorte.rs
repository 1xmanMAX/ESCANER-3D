//! Quedarse solo con el objeto: cada foto vota con su máscara qué vértices de la malla son suyos.
//!
//! Ideas de GAIN-GS (identidad por gaussiana: votar sobre la superficie visible, aceptar solo lo decidido y completar el resto),
//! reimplementadas sin su código, que no permite uso comercial. Diferencias: se vota sobre la malla del LiDAR, que ya dice qué
//! se ve desde cada foto; lo no visto se completa por la malla, no con una red; y las fotos con la máscara equivocada se
//! descartan porque no están de acuerdo con las demás.

use crate::camera::Intrinsics;
use crate::mesh::Mesh;
use crate::spatial::HashGrid;
use crate::tsdf::TsdfVolume;
use glam::{Mat4, Vec3};
use rayon::prelude::*;
use std::cmp::Reverse;
use std::collections::BinaryHeap;

/// Diferencia mínima entre los votos a favor y en contra, en partes del total, para dar un vértice por decidido.
const MARGIN: f32 = 0.3;
/// Una foto que coincide menos que esto con lo que votan las demás (intersección / unión), o que 0,6 veces la mediana, no cuenta.
const MIN_AGREEMENT: f32 = 0.5;

/// Máscara de una foto (≠ 0 = objeto), con la cámara a su resolución.
pub struct View<'a> {
    pub mask: &'a [u8],
    pub width: usize,
    pub height: usize,
    pub intrinsics: Intrinsics,
    pub cam_to_world: Mat4,
    /// Lo que haya delante aunque no esté en la malla (p. ej. si ya se recortó).
    pub volume: Option<&'a TsdfVolume>,
}

/// Voto de una foto: vértice, dentro o fuera, peso, y si cae lejos del contorno de la máscara.
type Votes = Vec<(u32, bool, f32, bool)>;

pub struct Cutter {
    mesh: Mesh,
    pos: Vec<Vec3>,
    adjacency: Vec<Vec<u32>>,
    edge: f32,
    views: Vec<Votes>,
}

pub struct Cut {
    /// Por vértice de la malla completa.
    pub inside: Vec<bool>,
    /// Vértices que decidieron las fotos (el resto se completó).
    pub decided: usize,
    pub photos_used: usize,
    /// Cuánto coinciden de media las fotos usadas con las demás (0–1).
    pub agreement: f32,
}

impl Cutter {
    pub fn new(mesh: Mesh) -> Self {
        let mut adjacency: Vec<Vec<u32>> = vec![Vec::new(); mesh.positions.len()];
        for t in mesh.indices.chunks_exact(3) {
            for k in 0..3 {
                adjacency[t[k] as usize].extend([t[(k + 1) % 3], t[(k + 2) % 3]]);
            }
        }
        adjacency.par_iter_mut().for_each(|a| {
            a.sort_unstable();
            a.dedup();
        });
        let edge = crate::planos::arista_media(&mesh).max(1e-5);
        Self { pos: mesh.positions.iter().map(|p| Vec3::from(*p)).collect(), mesh, adjacency, edge, views: Vec::new() }
    }

    pub fn photos(&self) -> usize {
        self.views.len()
    }

    /// Apunta los votos de una foto; la máscara no se guarda. `false` si no se ve nada de la malla o la máscara está vacía.
    pub fn add(&mut self, v: &View) -> bool {
        if v.width < 16 || v.height < 16 || v.mask.len() < v.width * v.height || !v.mask[..v.width * v.height].iter().any(|m| *m != 0) {
            return false;
        }
        let w2c = v.cam_to_world.inverse();
        let k = v.intrinsics;
        let cam: Vec<Vec3> = self.pos.par_iter().map(|p| w2c.transform_point3(*p)).collect();
        // Profundidad de la malla, a baja resolución.
        let s = (320.0 / v.width as f32).min(1.0);
        let (dw, dh) = ((v.width as f32 * s).ceil() as usize, (v.height as f32 * s).ceil() as usize);
        let depth = rasterize(&self.mesh, &cam, k.scaled(s, s), dw, dh);
        let hidden = v.volume.map(|vol| (crate::raycast::raycast(vol, k.scaled(s, s), v.cam_to_world, dw, dh, 0.5).depth, 3.0 * vol.params.voxel_size));
        // Cerca del contorno la máscara no es de fiar: 0,8 % del ancho.
        let band = (v.width as f32 * 0.008).round().max(1.0) as usize;
        let sure = away_from_border(v.mask, v.width, v.height, band);
        let eye = v.cam_to_world.w_axis.truncate();
        let tol = 2.5 * self.edge;
        let votes: Votes = (0..self.pos.len()).into_par_iter().with_min_len(1024).filter_map(|i| {
            let (x, y) = k.project(cam[i])?;
            if x < 0.0 || y < 0.0 || x >= v.width as f32 || y >= v.height as f32 {
                return None;
            }
            let d = eye - self.pos[i];
            let l = d.length();
            let cos = Vec3::from(self.mesh.normals[i]).dot(d) / l;
            if cos < 0.1 {
                return None;
            }
            // El más cercano de los 4 píxeles: el suelo que asoma junto a la silueta del objeto está casi tapado, y votaría por él.
            let (gx, gy) = ((x * s - 0.5).max(0.0), (y * s - 0.5).max(0.0));
            let (gx, gy) = ((gx as usize).min(dw - 2), (gy as usize).min(dh - 2));
            let z = [0, 1, dw, dw + 1].iter().map(|o| depth[gy * dw + gx + o]).fold(f32::INFINITY, f32::min);
            if cam[i].z > z + tol {
                return None;
            }
            if let Some((d, t)) = &hidden {
                let d = d[((y * s) as usize).min(dh - 1) * dw + ((x * s) as usize).min(dw - 1)];
                if d > 0.0 && cam[i].z > d + tol.max(*t) {
                    return None;
                }
            }
            let px = y as usize * v.width + x as usize;
            // Peso: de frente y de cerca. En la banda del contorno, casi nada, pero algo: un asa es toda contorno.
            Some((i as u32, v.mask[px] != 0, cos / (0.3 + l * l) * if sure[px] { 1.0 } else { 0.1 }, sure[px]))
        }).collect();
        let any = votes.iter().any(|v| v.1);
        if any {
            self.views.push(votes);
        }
        any
    }

    /// Reúne los votos. `tap`: punto del objeto; se queda solo el trozo que lo contiene (`None` = el mayor).
    pub fn solve(&self, tap: Option<Vec3>) -> Option<Cut> {
        let n = self.pos.len();
        if self.views.is_empty() {
            return None;
        }
        // Consenso: se vota, se mide cuánto coincide cada foto con el resultado, y se repite sin las que no.
        let mut trust = vec![1.0f32; self.views.len()];
        let mut sum: Vec<[f32; 2]> = Vec::new();
        let mut score = 0.0;
        for _ in 0..6 {
            sum = vec![[0.0; 2]; n];
            for (v, t) in self.views.iter().zip(&trust).filter(|x| *x.1 > 0.0) {
                for &(i, inside, w, _) in v {
                    sum[i as usize][inside as usize] += w * t;
                }
            }
            let agreement: Vec<f32> = self.views.par_iter().zip(&trust).map(|(v, t)| {
                let (mut both, mut any) = (0.0, 0.0);
                for &(i, inside, w, _) in v {
                    // Sin su propio voto: donde solo mira ella, siempre se daría la razón.
                    let mut s = sum[i as usize];
                    s[inside as usize] -= w * t;
                    let [out, inn] = s;
                    if out + inn < 1e-3 {
                        continue;
                    }
                    let agreed = inn > out;
                    both += w * (inside && agreed) as u32 as f32;
                    any += w * (inside || agreed) as u32 as f32;
                }
                // Una foto que no comparte nada del objeto con las demás no se puede juzgar: cuenta.
                if any > 0.0 { both / any } else { 1.0 }
            }).collect();
            // Con pocas fotos, dos buenas comparten poco (una ve el interior y otra no): lo que cuenta es quedarse atrás.
            let used = |x: &(&f32, &f32)| *x.1 > 0.0;
            score = agreement.iter().zip(&trust).filter(used).map(|x| x.0).sum::<f32>() / trust.iter().filter(|t| **t > 0.0).count().max(1) as f32;
            let mut sorted = agreement.clone();
            sorted.sort_by(f32::total_cmp);
            let limit = MIN_AGREEMENT.min(0.6 * sorted[sorted.len() / 2]);
            let next: Vec<f32> = agreement.into_iter().map(|a| if a < limit { 0.0 } else { a * a }).collect();
            // Si nadie está de acuerdo con nadie no hay consenso: mejor todas que ninguna.
            if next.iter().all(|t| *t == 0.0) || next.iter().zip(&trust).all(|(a, b)| (a - b).abs() < 0.01) {
                break;
            }
            trust = next;
        }

        // Lo decidido. Un voto suelto del contorno no basta: hacen falta tres, o uno de los seguros.
        let mut evidence = vec![0u32; n];
        for (v, _) in self.views.iter().zip(&trust).filter(|x| *x.1 > 0.0) {
            v.iter().for_each(|x| evidence[x.0 as usize] += if x.3 { 3 } else { 1 });
        }
        let mut label: Vec<i8> = sum.iter().zip(&evidence).map(|([out, inn], e)| {
            let t = out + inn;
            if *e < 3 || (inn - out).abs() < MARGIN * t { -1 } else { (inn > out) as i8 }
        }).collect();
        // Un vértice decidido entre vecinos que dicen todos lo contrario es ruido.
        for _ in 0..2 {
            label = (0..n).into_par_iter().map(|i| {
                let l = label[i];
                let (mut same, mut other) = (0, 0);
                for &j in &self.adjacency[i] {
                    let k = label[j as usize];
                    same += (k == l) as i32;
                    other += (k >= 0 && k != l) as i32;
                }
                if l >= 0 && other >= 4 && same <= 1 { 1 - l } else { l }
            }).collect();
        }
        let voted: Vec<bool> = label.iter().map(|l| *l == 1).collect();
        let decided = label.iter().filter(|l| **l >= 0).count();
        self.fill(&mut label, 30.0);
        let mut inside: Vec<bool> = label.into_iter().map(|l| l == 1).collect();
        self.tidy(&mut inside, &voted, tap)?;
        // Las piezas finas (un asa) se pierden cuando la máscara se encoge. Si el recorte sin máscaras coincide casi del todo, el
        // objeto está suelto: lo que ese recorte incluye y algunas fotos también, se queda.
        if let Some(rough) = tap.and_then(|t| self.rough(t)) {
            let count = |f: &dyn Fn(bool, bool) -> bool| inside.iter().zip(&rough.inside).filter(|(a, b)| f(**a, **b)).count();
            if count(&|a, b| a && b) as f32 > 0.85 * count(&|a, b| a || b) as f32 {
                for i in 0..n {
                    let [out, inn] = sum[i];
                    inside[i] |= rough.inside[i] && inn >= 0.25 * (out + inn);
                }
            }
        }
        Some(Cut { inside, decided, photos_used: trust.iter().filter(|t| **t > 0.0).count(), agreement: score })
    }

    /// Lo que no decidió ninguna foto toma la etiqueta del vértice decidido más cercano por la malla. Doblar hacia dentro cuesta
    /// caro: donde un objeto se apoya en otro hay un rincón.
    fn fill(&self, label: &mut [i8], bend: f32) {
        self.fill_by(label, |i, j| self.step(i, j, bend));
    }

    fn fill_by(&self, label: &mut [i8], cost: impl Fn(usize, usize) -> f32) {
        let mut best = vec![f32::MAX; label.len()];
        let mut queue = BinaryHeap::new();
        for i in 0..label.len() {
            if label[i] >= 0 {
                best[i] = 0.0;
                if self.adjacency[i].iter().any(|&j| label[j as usize] < 0) {
                    queue.push(Reverse((0u64, i as u32)));
                }
            }
        }
        while let Some(Reverse((d, i))) = queue.pop() {
            let (i, d) = (i as usize, d as f32 * 1e-6);
            if d > best[i] + 1e-6 {
                continue;
            }
            for &j in &self.adjacency[i] {
                let j = j as usize;
                let c = d + cost(i, j);
                if c < best[j] {
                    best[j] = c;
                    label[j] = label[i];
                    queue.push(Reverse(((c * 1e6) as u64, j as u32)));
                }
            }
        }
    }

    /// Coste de pasar de `i` a `j`: la distancia, y hasta `penalty` veces más si la superficie se dobla hacia dentro.
    fn step(&self, i: usize, j: usize, penalty: f32) -> f32 {
        let d = self.pos[j] - self.pos[i];
        let l = d.length().max(1e-6);
        let bend = (Vec3::from(self.mesh.normals[i]) - Vec3::from(self.mesh.normals[j])).dot(d) / l;
        l * (1.0 + penalty * (bend - 0.1).clamp(0.0, 1.0))
    }

    /// Suelo y paredes: trozos planos y seguidos que llegan a más de 40 cm del toque, con el rincón redondeado que forman.
    fn background(&self, tap: Vec3) -> Vec<bool> {
        let n = self.pos.len();
        let (_, zone) = crate::planos::detectar(&self.mesh, crate::planos::ParamsPlanos { tolerancia: 0.006, ..Default::default() });
        let mut blocked = vec![false; n];
        let mut seen = vec![false; n];
        for s in 0..n {
            if seen[s] || zone[s] == u32::MAX {
                continue;
            }
            // Por trozos: dos caras de cosas distintas pueden caer por casualidad en el mismo plano.
            let mut part = vec![s as u32];
            seen[s] = true;
            let (mut k, mut reach) = (0, 0f32);
            while k < part.len() {
                let i = part[k] as usize;
                reach = reach.max(self.pos[i].distance(tap));
                for &j in &self.adjacency[i] {
                    if !seen[j as usize] && zone[j as usize] == zone[s] {
                        seen[j as usize] = true;
                        part.push(j);
                    }
                }
                k += 1;
            }
            if reach > 0.4 && part.len() as f32 * self.edge * self.edge > 0.05 {
                part.iter().for_each(|&i| blocked[i as usize] = true);
            }
        }
        for _ in 0..2 {
            blocked = (0..n).into_par_iter().map(|i| blocked[i] || self.adjacency[i].iter().any(|&j| blocked[j as usize])).collect();
        }
        blocked
    }

    fn nearest(&self, p: Vec3) -> Option<usize> {
        (0..self.pos.len()).min_by(|&a, &b| self.pos[a].distance_squared(p).total_cmp(&self.pos[b].distance_squared(p)))
    }

    /// Lo que se alcanza desde `seed` por la malla sin pisar lo bloqueado.
    fn flood(&self, seed: usize, blocked: &[bool]) -> Vec<bool> {
        let mut inside = vec![false; self.pos.len()];
        let mut stack = vec![seed];
        inside[seed] = true;
        while let Some(i) = stack.pop() {
            for &j in &self.adjacency[i] {
                let j = j as usize;
                if !inside[j] && !blocked[j] {
                    inside[j] = true;
                    stack.push(j);
                }
            }
        }
        inside
    }

    /// Recorte sin máscaras: todo lo unido al punto tocado menos el suelo y las paredes. No separa objetos que se tocan.
    pub fn rough(&self, tap: Vec3) -> Option<Cut> {
        let (seed, blocked) = (self.nearest(tap)?, self.background(tap));
        if blocked[seed] {
            return None;
        }
        let mut inside = self.flood(seed, &blocked);
        self.tidy(&mut inside, &vec![false; self.pos.len()], Some(tap))?;
        Some(Cut { inside, decided: 0, photos_used: 0, agreement: 0.0 })
    }

    /// Vértices en un rincón, que es donde un objeto toca a otro.
    fn corners(&self, wanted: impl Fn(usize) -> bool + Sync) -> Vec<bool> {
        // Rincón: a 1–2 cm, parte de la superficie se ha girado hacia dentro. Se mira a los vecinos en el espacio y no por la malla,
        // que en una pared más fina que el vóxel está agujereada y une las dos caras. Esa distancia no depende del vóxel.
        let reach = 0.02f32.max(2.2 * self.edge);
        let grid = HashGrid::new(&self.pos, reach);
        let nor: Vec<Vec3> = self.mesh.normals.iter().map(|n| Vec3::from(*n)).collect();
        // En una pared agujereada las normales de los agujeros miran a cualquier sitio: no cuentan.
        let clean: Vec<bool> = (0..nor.len()).into_par_iter().map(|i| {
            self.adjacency[i].iter().fold(nor[i], |s, &j| s + nor[j as usize]).length() > 0.7 * (1 + self.adjacency[i].len()) as f32
        }).collect();
        let mut concave: Vec<bool> = (0..nor.len()).into_par_iter().with_min_len(256).map(|i| {
            if !wanted(i) || !clean[i] {
                return false;
            }
            let (mut inward, mut all) = (0, 0);
            grid.for_each_within(&self.pos, self.pos[i], reach, |j, d2| {
                let (j, l) = (j as usize, d2.sqrt());
                if l > 0.5 * reach {
                    let d = self.pos[j] - self.pos[i];
                    // Del otro lado de la pared no cuenta.
                    let front = clean[j] && nor[j].dot(nor[i]) > -0.3;
                    all += front as u32;
                    inward += (front && (nor[i] - nor[j]).dot(d) > 0.45 * l) as u32;
                }
            });
            inward * 7 > all
        }).collect();
        // Un rincón es una franja: los grupos de menos de 4 cm son ruido. Y lo que queda, algo más ancho, para que no haya puentes.
        let mut seen = vec![false; concave.len()];
        for i in 0..concave.len() {
            if !concave[i] || seen[i] {
                continue;
            }
            let (mut part, mut k) = (vec![i as u32], 0);
            seen[i] = true;
            let (mut lo, mut hi) = (self.pos[i], self.pos[i]);
            while k < part.len() {
                let p = part[k] as usize;
                (lo, hi) = (lo.min(self.pos[p]), hi.max(self.pos[p]));
                for &j in &self.adjacency[p] {
                    if concave[j as usize] && !seen[j as usize] {
                        seen[j as usize] = true;
                        part.push(j);
                    }
                }
                k += 1;
            }
            if lo.distance(hi) < 0.04 {
                part.iter().for_each(|&p| concave[p as usize] = false);
            }
        }
        for _ in 0..2 {
            concave = (0..concave.len()).into_par_iter().map(|i| concave[i] || self.adjacency[i].iter().any(|&j| concave[j as usize])).collect();
        }
        concave
    }

    /// Semilla para pedir las máscaras: un trozo que seguro es del objeto tocado, aunque no sea entero. Crece desde el toque por la
    /// malla hasta la distancia del primer rincón, suelo o pared: pararse solo en ellos no basta, porque por un contacto pequeño
    /// siempre queda algún puente.
    pub fn seed(&self, tap: Vec3, max_radius: f32) -> Option<Cut> {
        let (seed, blocked) = (self.nearest(tap)?, self.background(tap));
        if blocked[seed] {
            return None;
        }
        let corner = self.corners(|i| !blocked[i] && self.pos[i].distance(tap) < max_radius);
        Some(Cut { inside: self.grow(seed, max_radius, |i| blocked[i] || corner[i]), decided: 0, photos_used: 0, agreement: 0.0 })
    }

    /// Lo que queda más cerca de `seed`, por la malla, que el primer vértice que cumple `stop`. Como poco, 3 cm.
    fn grow(&self, seed: usize, max: f32, stop: impl Fn(usize) -> bool) -> Vec<bool> {
        let least = 0.03f32.max(4.0 * self.edge);
        let mut best = vec![f32::MAX; self.pos.len()];
        let mut queue = BinaryHeap::from([Reverse((0u64, seed as u32))]);
        best[seed] = 0.0;
        let mut inside = vec![false; self.pos.len()];
        let mut limit = max;
        while let Some(Reverse((d, i))) = queue.pop() {
            let (i, d) = (i as usize, d as f32 * 1e-6);
            if inside[i] || d > limit {
                continue;
            }
            if stop(i) && d > 2.5 * self.edge {
                limit = limit.min(d.max(least));
                continue;
            }
            inside[i] = true;
            for &j in &self.adjacency[i] {
                let j = j as usize;
                let c = d + self.pos[i].distance(self.pos[j]);
                if c < best[j] {
                    best[j] = c;
                    queue.push(Reverse(((c * 1e6) as u64, j as u32)));
                }
            }
        }
        inside
    }

    /// Reparte lo recortado entre el toque bueno y los toques en «esto no». Primero, lo que seguro es de cada uno; el resto es
    /// del más cercano por la malla, y pisar un rincón equivale a dar un rodeo de metro y medio.
    pub fn exclude(&self, cut: &mut Cut, tap: Vec3, not: &[Vec3]) {
        let corner = self.corners(|i| cut.inside[i]);
        let stop = |i: usize| corner[i] || !cut.inside[i];
        let mut label: Vec<i8> = vec![-1; self.pos.len()];
        for (p, l) in not.iter().map(|p| (*p, 0i8)).chain([(tap, 1)]) {
            if let Some(s) = self.nearest(p) {
                self.grow(s, f32::MAX, stop).iter().zip(&mut label).filter(|x| *x.0).for_each(|x| *x.1 = l);
            }
        }
        self.fill_by(&mut label, |i, j| self.pos[i].distance(self.pos[j]) + if !cut.inside[j] { 1e3 } else if corner[j] { 1.5 } else { 0.0 });
        cut.inside.iter_mut().zip(&label).for_each(|(k, l)| *k &= *l != 0);
    }

    /// Quita islas de un lado y de otro, y deja el objeto tocado.
    fn tidy(&self, inside: &mut [bool], voted: &[bool], tap: Option<Vec3>) -> Option<()> {
        let n = inside.len();
        for side in [false, true] {
            let mut seen = vec![false; n];
            let mut parts: Vec<Vec<u32>> = Vec::new();
            for s in 0..n {
                if seen[s] || inside[s] != side {
                    continue;
                }
                let mut part = vec![s as u32];
                seen[s] = true;
                let mut k = 0;
                while k < part.len() {
                    for &j in &self.adjacency[part[k] as usize] {
                        if !seen[j as usize] && inside[j as usize] == side {
                            seen[j as usize] = true;
                            part.push(j);
                        }
                    }
                    k += 1;
                }
                parts.push(part);
            }
            if !side {
                // Agujero de fondo dentro del objeto: solo si es pequeño y no era ya un trozo suelto.
                for p in parts.iter().filter(|p| p.len() < 60) {
                    if p.iter().any(|&i| self.adjacency[i as usize].iter().any(|&j| inside[j as usize])) {
                        p.iter().for_each(|&i| inside[i as usize] = true);
                    }
                }
                continue;
            }
            let near = |p: &Vec<u32>| tap.map_or(0.0, |t| p.iter().map(|&i| self.pos[i as usize].distance_squared(t)).fold(f32::MAX, f32::min).sqrt());
            let keep = parts.iter().max_by(|a, b| {
                let score = |p: &Vec<u32>| p.len() as f32 / (1.0 + (near(p) / (3.0 * self.edge)).powi(2));
                score(a).total_cmp(&score(b))
            })?.clone();
            // Un trozo del objeto puede estar suelto en la malla (medio asa): se queda si es de buen tamaño y lo han votado las
            // fotos, no si casi todo él se completó por cercanía.
            let real = |p: &Vec<u32>| p.len() >= 20 && p.len() * 50 >= keep.len() && p.iter().filter(|&&i| voted[i as usize]).count() * 10 > p.len() * 7;
            for p in parts.iter().filter(|p| p[0] != keep[0] && !real(p)) {
                p.iter().for_each(|&i| inside[i as usize] = false);
            }
        }
        (inside.iter().filter(|x| **x).count() >= 20).then_some(())
    }

    /// La malla recortada.
    pub fn mesh(&self, cut: &Cut) -> Mesh {
        let mut map = vec![u32::MAX; self.pos.len()];
        let mut out = Mesh::default();
        for t in self.mesh.indices.chunks_exact(3).filter(|t| t.iter().all(|&i| cut.inside[i as usize])) {
            for &i in t {
                let i = i as usize;
                if map[i] == u32::MAX {
                    map[i] = out.positions.len() as u32;
                    out.positions.push(self.mesh.positions[i]);
                    out.normals.push(self.mesh.normals[i]);
                    out.colors.push(self.mesh.colors[i]);
                }
                out.indices.push(map[i]);
            }
        }
        out
    }

    /// Etiqueta de puntos cualesquiera (centros de gaussianas): la del vértice más cercano. Lejos de la malla, fuera.
    pub fn label_points(&self, cut: &Cut, points: &[[f32; 3]], reach: f32) -> Vec<u8> {
        let grid = HashGrid::new(&self.pos, (2.0 * self.edge).max(reach / 3.0));
        points.par_iter().map(|p| {
            let p = Vec3::from(*p);
            (p.is_finite() && grid.nearest_within(&self.pos, p, reach).is_some_and(|(i, _)| cut.inside[i as usize])) as u8
        }).collect()
    }
}

/// Profundidad z de la malla en cada píxel (`INFINITY` = nada delante).
pub(crate) fn rasterize(mesh: &Mesh, cam: &[Vec3], k: Intrinsics, w: usize, h: usize) -> Vec<f32> {
    const ROWS: usize = 24;
    let px: Vec<Option<(f32, f32)>> = cam.par_iter().map(|p| if p.z > 0.05 { k.project(*p) } else { None }).collect();
    let tris: Vec<([(f32, f32); 3], [f32; 3])> = mesh.indices.par_chunks_exact(3).with_min_len(4096).filter_map(|t| {
        let [a, b, c] = [t[0] as usize, t[1] as usize, t[2] as usize];
        let q = [px[a]?, px[b]?, px[c]?];
        let (x0, x1) = (q[0].0.min(q[1].0).min(q[2].0), q[0].0.max(q[1].0).max(q[2].0));
        let (y0, y1) = (q[0].1.min(q[1].1).min(q[2].1), q[0].1.max(q[1].1).max(q[2].1));
        (x1 >= 0.0 && y1 >= 0.0 && x0 < w as f32 && y0 < h as f32).then_some((q, [cam[a].z, cam[b].z, cam[c].z]))
    }).collect();
    let mut out = vec![f32::INFINITY; w * h];
    out.par_chunks_mut(w * ROWS).enumerate().for_each(|(band, rows)| {
        let (top, count) = (band * ROWS, rows.len() / w);
        for (q, z) in &tris {
            let y0 = (q[0].1.min(q[1].1).min(q[2].1) - 0.5).ceil().max(top as f32) as usize;
            let y1 = (q[0].1.max(q[1].1).max(q[2].1) - 0.5).floor().min((top + count) as f32 - 1.0);
            if y1 < y0 as f32 {
                continue;
            }
            let x0 = (q[0].0.min(q[1].0).min(q[2].0) - 0.5).ceil().max(0.0) as usize;
            let x1 = (q[0].0.max(q[1].0).max(q[2].0) - 0.5).floor().min(w as f32 - 1.0);
            let area = (q[1].0 - q[0].0) * (q[2].1 - q[0].1) - (q[2].0 - q[0].0) * (q[1].1 - q[0].1);
            if area.abs() < 1e-9 || x1 < x0 as f32 {
                continue;
            }
            for y in y0..=y1 as usize {
                for x in x0..=x1 as usize {
                    let (fx, fy) = (x as f32 + 0.5, y as f32 + 0.5);
                    let a = ((q[1].0 - fx) * (q[2].1 - fy) - (q[2].0 - fx) * (q[1].1 - fy)) / area;
                    let b = ((q[2].0 - fx) * (q[0].1 - fy) - (q[0].0 - fx) * (q[2].1 - fy)) / area;
                    let c = 1.0 - a - b;
                    if a >= 0.0 && b >= 0.0 && c >= 0.0 {
                        let d = 1.0 / (a / z[0] + b / z[1] + c / z[2]);
                        let o = &mut rows[(y - top) * w + x];
                        *o = o.min(d);
                    }
                }
            }
        }
    });
    out
}

/// Píxeles cuyo entorno de `r` píxeles (cuadrado) es todo del mismo lado de la máscara.
fn away_from_border(mask: &[u8], w: usize, h: usize, r: usize) -> Vec<bool> {
    // Suma acumulada: cuántos píxeles del entorno son del objeto.
    let mut sum = vec![0u32; (w + 1) * (h + 1)];
    for y in 0..h {
        let mut row = 0;
        for x in 0..w {
            row += (mask[y * w + x] != 0) as u32;
            sum[(y + 1) * (w + 1) + x + 1] = sum[y * (w + 1) + x + 1] + row;
        }
    }
    (0..w * h).into_par_iter().with_min_len(w).map(|i| {
        let (x, y) = (i % w, i / w);
        let (x0, x1, y0, y1) = (x.saturating_sub(r), (x + r + 1).min(w), y.saturating_sub(r), (y + r + 1).min(h));
        let at = |x: usize, y: usize| sum[y * (w + 1) + x];
        let n = at(x1, y1) + at(x0, y0) - at(x0, y1) - at(x1, y0);
        n == 0 || n == ((x1 - x0) * (y1 - y0)) as u32
    }).collect()
}

/// Lee una máscara PNG en gris (primer canal, si tiene más).
pub(crate) fn read_mask(path: &std::path::Path) -> Option<(Vec<u8>, usize, usize)> {
    let mut d = png::Decoder::new(std::io::BufReader::new(std::fs::File::open(path).ok()?));
    d.set_transformations(png::Transformations::EXPAND | png::Transformations::STRIP_16);
    let mut r = d.read_info().ok()?;
    let mut buf = vec![0; r.output_buffer_size()?];
    let info = r.next_frame(&mut buf).ok()?;
    let (w, h, c) = (info.width as usize, info.height as usize, info.color_type.samples());
    let line = info.line_size;
    let out = (0..w * h).map(|i| buf[i / w * line + i % w * c]).collect();
    Some((out, w, h))
}

/// Recorta con todas las máscaras de `masks` (mismo nombre que la foto, `.png`). Las que faltan o están vacías no votan.
pub fn cut_with_masks(cutter: &mut Cutter, volume: Option<&TsdfVolume>, tap: Vec3, dataset: &std::path::Path, masks: &std::path::Path, not: &[Vec3]) -> Option<Cut> {
    let photos = crate::colmap::read_photos(dataset).ok()?;
    for p in &photos {
        let name = std::path::Path::new(&p.name);
        let Some((mask, w, h)) = read_mask(&masks.join(name).with_extension("png")) else { continue };
        // Bordes suaves del PNG: a partir de la mitad.
        let mask: Vec<u8> = mask.into_iter().map(|m| (m > 127) as u8).collect();
        let intrinsics = p.intrinsics.scaled(w as f32 / p.width as f32, h as f32 / p.height as f32);
        cutter.add(&View { mask: &mask, width: w, height: h, intrinsics, cam_to_world: p.cam_to_world, volume });
    }
    let mut cut = cutter.solve(Some(tap))?;
    if !not.is_empty() {
        cutter.exclude(&mut cut, tap, not);
    }
    (cut.inside.iter().filter(|x| **x).count() >= 20).then_some(cut)
}

#[cfg(test)]
mod tests {
    use super::*;

    const N: usize = 121;
    fn height(x: f32, z: f32) -> f32 {
        if (-0.1..=0.1).contains(&x) && z.abs() <= 0.08 { 0.15 } else if x > 0.1 && x < 0.25 && z.abs() <= 0.08 { 0.1 } else { 0.0 }
    }
    /// Suelo de 1,2 m con dos cajas pegadas: la nuestra (alta) y otra.
    fn scene() -> (Mesh, Vec<bool>) {
        let mut m = Mesh::default();
        let mut own = Vec::new();
        for i in 0..N * N {
            let (x, z) = ((i % N) as f32 * 0.01 - 0.6, (i / N) as f32 * 0.01 - 0.6);
            m.positions.push([x, height(x, z), z]);
            m.colors.push([200; 3]);
            own.push((-0.105..=0.105).contains(&x) && z.abs() <= 0.085 && height(x, z) > 0.12);
        }
        for j in 0..N as u32 - 1 {
            for i in 0..N as u32 - 1 {
                let a = j * N as u32 + i;
                let b = a + N as u32;
                m.indices.extend([a, b, a + 1, a + 1, b, b + 1]);
            }
        }
        m.recompute_normals();
        (m, own)
    }
    const W: usize = 320;
    const H: usize = 240;
    const K: Intrinsics = Intrinsics { fx: 260.0, fy: 260.0, cx: 160.0, cy: 120.0 };
    fn pose(i: usize) -> Mat4 {
        let a = i as f32 * 0.7;
        let eye = Vec3::new(a.cos() * 0.6, 0.6, a.sin() * 0.6);
        let z = -eye.normalize();
        let x = z.cross(Vec3::Y).normalize();
        Mat4::from_cols(x.extend(0.0), z.cross(x).extend(0.0), z.extend(0.0), eye.extend(1.0))
    }
    /// Máscara exacta: donde el objeto es lo primero que se ve.
    fn mask(m: &Mesh, own: &[bool], pose: Mat4) -> Vec<u8> {
        let w2c = pose.inverse();
        let cam: Vec<Vec3> = m.positions.iter().map(|p| w2c.transform_point3(Vec3::from(*p))).collect();
        let object = Mesh { indices: m.indices.chunks_exact(3).filter(|t| t.iter().any(|&i| own[i as usize])).flatten().copied().collect(), ..m.clone() };
        let (all, mine) = (rasterize(m, &cam, K, W, H), rasterize(&object, &cam, K, W, H));
        all.iter().zip(&mine).map(|(a, b)| (b.is_finite() && *b <= a + 1e-4) as u8).collect()
    }
    fn iou(a: &[bool], b: &[bool]) -> f32 {
        let count = |f: fn(bool, bool) -> bool| a.iter().zip(b).filter(|(a, b)| f(**a, **b)).count() as f32;
        count(|a, b| a && b) / count(|a, b| a || b)
    }

    #[test]
    fn photos_separate_touching_objects_even_if_some_are_wrong() {
        let (m, own) = scene();
        let tap = Vec3::new(0.0, 0.15, 0.0);
        let run = |wrong: &[usize]| {
            let mut c = Cutter::new(m.clone());
            for i in 0..10 {
                let mut k = mask(&m, &own, pose(i));
                if wrong.contains(&i) {
                    k.iter_mut().for_each(|x| *x = 1 - *x);
                }
                assert!(c.add(&View { mask: &k, width: W, height: H, intrinsics: K, cam_to_world: pose(i), volume: None }));
            }
            let cut = c.solve(Some(tap)).unwrap();
            assert_eq!(cut.photos_used, 10 - wrong.len());
            // Los puntos se etiquetan como la malla; lo que flota lejos, fuera.
            let l = c.label_points(&cut, &[[0.0, 0.16, 0.0], [0.2, 0.1, 0.0], [0.0, 0.5, 0.0], [f32::NAN; 3]], 0.03);
            assert_eq!(l, [1, 0, 0, 0]);
            assert!(c.mesh(&cut).triangle_count() > 300);
            iou(&cut.inside, &own)
        };
        // Con un vértice por centímetro, el contorno es la quinta parte del objeto. Las dos cajas juntas darían 0,6.
        assert!(run(&[]) > 0.85, "{}", run(&[]));
        assert!(run(&[3, 7]) > 0.85, "{}", run(&[3, 7]));
    }

    /// Lo que hace la pantalla: máscaras PNG en disco, alguna vacía y alguna sin guardar.
    #[test]
    fn cuts_from_png_masks_on_disk() {
        let (m, own) = scene();
        let dir = std::env::temp_dir().join(format!("escaner_objeto_{}", std::process::id()));
        std::fs::create_dir_all(dir.join("sparse/0")).unwrap();
        std::fs::create_dir_all(dir.join("masks_objeto")).unwrap();
        std::fs::write(dir.join("sparse/0/cameras.txt"), "1 PINHOLE 640 480 520 520 320 240\n").unwrap();
        let mut images = String::new();
        for i in 0..10 {
            let (_, q, t) = pose(i).inverse().to_scale_rotation_translation();
            images += &format!("{} {} {} {} {} {} {} {} 1 {i:05}.jpg\n\n", i + 1, q.w, q.x, q.y, q.z, t.x, t.y, t.z);
            if i == 4 {
                continue;
            }
            let k: Vec<u8> = mask(&m, &own, pose(i)).iter().map(|x| if i == 7 { 0 } else { x * 255 }).collect();
            let mut e = png::Encoder::new(std::fs::File::create(dir.join(format!("masks_objeto/{i:05}.png"))).unwrap(), W as u32, H as u32);
            e.set_color(png::ColorType::Grayscale);
            e.write_header().unwrap().write_image_data(&k).unwrap();
        }
        std::fs::write(dir.join("sparse/0/images.txt"), images).unwrap();
        let c = |s: &std::path::Path| std::ffi::CString::new(s.to_str().unwrap()).unwrap();
        let (ds, ms) = (c(&dir), c(&dir.join("masks_objeto")));
        let scene = crate::planos::entregar(&m);
        let (mut keep, mut used, mut agreement) = (vec![9u8; m.positions.len()], 0u32, 0f32);
        let tap = [0.0f32, 0.15, 0.0];
        unsafe {
            let out = esc_object_cut(scene, std::ptr::null(), tap.as_ptr(), ds.as_ptr(), ms.as_ptr(), std::ptr::null(), 0, keep.as_mut_ptr(), &mut used, &mut agreement);
            assert!(!out.is_null());
            crate::ffi::esc_mesh_free(out);
            let none = std::ffi::CString::new("/no/existe").unwrap();
            assert!(esc_object_cut(scene, std::ptr::null(), tap.as_ptr(), ds.as_ptr(), none.as_ptr(), std::ptr::null(), 0, std::ptr::null_mut(), std::ptr::null_mut(), std::ptr::null_mut()).is_null());
            crate::ffi::esc_mesh_free(scene);
        }
        assert_eq!(used, 8);
        assert!(agreement > 0.6, "{agreement}");
        let keep: Vec<bool> = keep.iter().map(|k| *k == 1).collect();
        assert!(iou(&keep, &own) > 0.85, "{}", iou(&keep, &own));
        let _ = std::fs::remove_dir_all(dir);
    }

    #[test]
    fn nothing_to_cut() {
        let (m, _) = scene();
        let mut c = Cutter::new(m);
        assert!(c.solve(None).is_none());
        assert!(!c.add(&View { mask: &[0; W * H], width: W, height: H, intrinsics: K, cam_to_world: pose(0), volume: None }));
        assert!(!c.add(&View { mask: &[1; 10], width: W, height: H, intrinsics: K, cam_to_world: pose(0), volume: None }));
        // En el suelo no hay objeto; las dos cajas pegadas salen juntas sin máscaras.
        assert!(c.rough(Vec3::new(-0.4, 0.0, 0.4)).is_none());
        let both = c.rough(Vec3::new(0.0, 0.15, 0.0)).unwrap();
        assert!(both.inside.iter().filter(|x| **x).count() > 400);
        // La semilla se queda en la caja tocada, y un toque en «esto no» separa las dos.
        let own = scene().1;
        let seed = c.seed(Vec3::new(0.0, 0.15, 0.0), 1.0).unwrap();
        assert!(seed.inside.iter().zip(&own).all(|(s, o)| !s || *o) && seed.inside.iter().filter(|x| **x).count() > 100);
        assert!(c.seed(Vec3::new(-0.4, 0.0, 0.4), 1.0).is_none());
        let mut only = both;
        c.exclude(&mut only, Vec3::new(0.0, 0.15, 0.0), &[Vec3::new(0.2, 0.1, 0.0)]);
        assert!(iou(&only.inside, &own) > 0.78, "{}", iou(&only.inside, &own));
    }
}

// ───────────────────────────── API C (include/recorte.h) ─────────────────────────────

use crate::ffi::EscMesh;
use std::ffi::{CStr, c_char};

/// Un recorte en marcha.
pub struct EscRecorte {
    cutter: Cutter,
    cut: Option<Cut>,
    photos: Option<(String, Vec<crate::colmap::Photo>)>,
}

impl EscRecorte {
    fn photo(&mut self, dataset: &str, name: &str) -> Option<crate::colmap::Photo> {
        if self.photos.as_ref().is_none_or(|p| p.0 != dataset) {
            self.photos = Some((dataset.to_owned(), crate::colmap::read_photos(std::path::Path::new(dataset)).ok()?));
        }
        self.photos.as_ref()?.1.iter().find(|p| p.name == name).cloned()
    }
}

unsafe fn text<'a>(p: *const c_char) -> Option<&'a str> {
    if p.is_null() { None } else { unsafe { CStr::from_ptr(p) }.to_str().ok() }
}
unsafe fn point(p: *const f32) -> Option<Vec3> {
    (!p.is_null()).then(|| Vec3::from_slice(unsafe { std::slice::from_raw_parts(p, 3) })).filter(|p| p.is_finite())
}

/// `m`: malla completa del escaneo, sin aligerar. NULL si está vacía. Liberar con `esc_recorte_free`.
///
/// # Safety
/// `m` válido.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_recorte_new(m: *const EscMesh) -> *mut EscRecorte {
    let Some(mut mesh) = (unsafe { crate::planos::leer(m) }) else { return std::ptr::null_mut() };
    mesh.recompute_normals();
    Box::into_raw(Box::new(EscRecorte { cutter: Cutter::new(mesh), cut: None, photos: None }))
}

/// # Safety
/// `r` de `esc_recorte_new`, o NULL.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_recorte_free(r: *mut EscRecorte) {
    if !r.is_null() {
        drop(unsafe { Box::from_raw(r) });
    }
}

/// Primer recorte, sin máscaras. NULL si se tocó el suelo o una pared.
///
/// # Safety
/// `r` válido; `tap` con 3 floats.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_recorte_aproximado(r: *const EscRecorte, tap: *const f32) -> *mut EscMesh {
    let (Some(r), Some(tap)) = (unsafe { r.as_ref() }, unsafe { point(tap) }) else { return std::ptr::null_mut() };
    r.cutter.rough(tap).map_or(std::ptr::null_mut(), |c| crate::planos::entregar(&r.cutter.mesh(&c)))
}

/// Vota con la máscara de una foto del dataset (≠ 0 = objeto), de cualquier tamaño con la misma proporción. 1 = cuenta,
/// 0 = máscara vacía o sin nada de la malla a la vista, -1 = argumentos no válidos o foto que no está.
///
/// # Safety
/// Cadenas UTF-8 con NUL; `mask` con `width`×`height` bytes.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_recorte_mascara(r: *mut EscRecorte, dataset: *const c_char, name: *const c_char, mask: *const u8, width: u32, height: u32) -> i32 {
    let (Some(r), Some(dataset), Some(name)) = (unsafe { r.as_mut() }, unsafe { text(dataset) }, unsafe { text(name) }) else { return -1 };
    if mask.is_null() || width == 0 || height == 0 {
        return -1;
    }
    let Some(p) = r.photo(dataset, name) else { return -1 };
    let (w, h) = (width as usize, height as usize);
    let view = View {
        mask: unsafe { std::slice::from_raw_parts(mask, w * h) },
        width: w,
        height: h,
        intrinsics: p.intrinsics.scaled(w as f32 / p.width as f32, h as f32 / p.height as f32),
        cam_to_world: p.cam_to_world,
        volume: None,
    };
    r.cutter.add(&view) as i32
}

#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct EscRecorteInfo {
    pub photos: u32,
    pub photos_used: u32,
    /// Parte de los vértices que decidieron las fotos; el resto se completó.
    pub decided: f32,
}

/// Malla del objeto según las fotos votadas. `tap` e `info` pueden ser NULL. NULL si no sale nada.
///
/// # Safety
/// `r` válido; `tap` con 3 floats.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_recorte_resolver(r: *mut EscRecorte, tap: *const f32, info: *mut EscRecorteInfo) -> *mut EscMesh {
    let Some(r) = (unsafe { r.as_mut() }) else { return std::ptr::null_mut() };
    r.cut = r.cutter.solve(unsafe { point(tap) });
    let Some(cut) = &r.cut else { return std::ptr::null_mut() };
    if let Some(i) = unsafe { info.as_mut() } {
        *i = EscRecorteInfo { photos: r.cutter.photos() as u32, photos_used: cut.photos_used as u32, decided: cut.decided as f32 / cut.inside.len() as f32 };
    }
    crate::planos::entregar(&r.cutter.mesh(cut))
}

/// 1 en `labels` por cada punto del objeto: el vértice de la malla más cercano, a menos de `reach` metros, lo es. Después de
/// `esc_recorte_resolver`. 0, o -1.
///
/// # Safety
/// `points` con 3×`count` floats; `labels` con sitio para `count` bytes.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_recorte_puntos(r: *const EscRecorte, points: *const f32, count: u32, reach: f32, labels: *mut u8) -> i32 {
    let Some((r, cut)) = (unsafe { r.as_ref() }).and_then(|r| Some((r, r.cut.as_ref()?))) else { return -1 };
    if points.is_null() || labels.is_null() || !(reach > 0.0 && reach < 1.0) {
        return -1;
    }
    let l = r.cutter.label_points(cut, unsafe { std::slice::from_raw_parts(points.cast(), count as usize) }, reach);
    unsafe { std::ptr::copy_nonoverlapping(l.as_ptr(), labels, l.len()) };
    0
}

/// Copia de un PLY de gaussianas (o de puntos) solo con las del objeto. Cuántas quedan, o -1.
///
/// # Safety
/// Rutas UTF-8 con NUL.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_recorte_splats(r: *const EscRecorte, input: *const c_char, output: *const c_char, reach: f32) -> i64 {
    let Some((r, cut)) = (unsafe { r.as_ref() }).and_then(|r| Some((r, r.cut.as_ref()?))) else { return -1 };
    let (Some(input), Some(output)) = (unsafe { text(input) }, unsafe { text(output) }) else { return -1 };
    if !(reach > 0.0 && reach < 1.0) {
        return -1;
    }
    let run = || -> std::io::Result<i64> {
        let ply = crate::splat_ply::PlyVertices::read(input)?;
        let points: Vec<[f32; 3]> = ply.positions()?.into_iter().map(|p| p.to_array()).collect();
        let keep: Vec<usize> = r.cutter.label_points(cut, &points, reach).iter().enumerate().filter(|x| *x.1 != 0).map(|x| x.0).collect();
        ply.select(&keep).write(output)?;
        Ok(keep.len() as i64)
    };
    run().unwrap_or(-1)
}

// ───────────────────────────── Lo que usa la pantalla (include/objeto.h) ─────────────────────────────

/// Semilla para pedir las máscaras: trozo que seguro es del objeto tocado. NULL si se toca suelo o pared.
///
/// # Safety
/// `scene` válido; `tap` con 3 floats.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_object_seed(scene: *const EscMesh, tap: *const f32, voxel_size: f32, max_radius: f32) -> *mut EscMesh {
    let (Some(tap), Some(mut mesh)) = (unsafe { point(tap) }, unsafe { crate::planos::leer(scene) }) else { return std::ptr::null_mut() };
    if !(voxel_size > 0.0) || !(max_radius > 0.0) {
        return std::ptr::null_mut();
    }
    mesh.recompute_normals();
    let c = Cutter::new(mesh);
    c.seed(tap, max_radius).map(|s| c.mesh(&s)).filter(|m| !m.indices.is_empty()).map_or(std::ptr::null_mut(), |m| crate::planos::entregar(&m))
}

/// Objeto recortado con las máscaras PNG de `masks_dir`. Ver `include/objeto.h`. NULL si no hay votos suficientes.
///
/// # Safety
/// `scene` válido; `volume` válido o NULL; `tap` con 3 floats; `exclude` con 3×`exclude_count`, o NULL; `keep`, si no es NULL, con
/// un byte por vértice de `scene`; rutas UTF-8 con NUL.
#[unsafe(no_mangle)]
#[allow(clippy::too_many_arguments)]
pub unsafe extern "C" fn esc_object_cut(
    scene: *const EscMesh, volume: *const crate::ffi::EscScanner, tap: *const f32, dataset_dir: *const c_char, masks_dir: *const c_char,
    exclude: *const f32, exclude_count: u32, keep: *mut u8, photos_used: *mut u32, agreement: *mut f32,
) -> *mut EscMesh {
    let (Some(tap), Some(dataset), Some(masks), Some(mut mesh)) =
        (unsafe { point(tap) }, unsafe { text(dataset_dir) }, unsafe { text(masks_dir) }, unsafe { crate::planos::leer(scene) })
    else {
        return std::ptr::null_mut();
    };
    let not: Vec<Vec3> = if exclude.is_null() { Vec::new() } else { (0..exclude_count as usize).filter_map(|i| unsafe { point(exclude.add(3 * i)) }).collect() };
    mesh.recompute_normals();
    let mut c = Cutter::new(mesh);
    let volume = unsafe { volume.as_ref() }.map(|s| &s.volume);
    let Some(cut) = cut_with_masks(&mut c, volume, tap, std::path::Path::new(dataset), std::path::Path::new(masks), &not) else { return std::ptr::null_mut() };
    let out = c.mesh(&cut);
    if out.indices.is_empty() {
        return std::ptr::null_mut();
    }
    if !keep.is_null() {
        let labels: Vec<u8> = cut.inside.iter().map(|k| *k as u8).collect();
        unsafe { std::ptr::copy_nonoverlapping(labels.as_ptr(), keep, labels.len()) };
    }
    if let Some(p) = unsafe { photos_used.as_mut() } {
        *p = cut.photos_used as u32;
    }
    if let Some(a) = unsafe { agreement.as_mut() } {
        *a = cut.agreement;
    }
    crate::planos::entregar(&out)
}
