//! Aplanar lo que es plano: detecta las zonas planas de la malla dentro del ruido del LiDAR, lleva sus vértices al plano
//! ajustado y afila el canto donde se cortan dos planos (el TSDF lo deja romo en uno o dos vóxeles).
//!
//! Crecimiento de regiones sobre la malla (posición y normal) con reajuste del plano. Una esfera o un cilindro también dan
//! zonas que caben en la tolerancia; se reconocen porque la normal gira a ritmo constante de lado a lado, o porque la separación
//! al plano es una curva de segundo grado y la superficie sigue más allá sin doblarse. El error del LiDAR en un plano, en cambio, ondula.

use crate::linalg::symmetric_eigen3;
use crate::mesh::Mesh;
use glam::{DVec3, Mat2, Mat3, Vec2, Vec3};
use rayon::prelude::*;
use std::collections::VecDeque;

const NADA: u32 = u32::MAX;
/// Parte de la separación al plano que explica una forma de segundo grado. Medido: 0,77 o más en esferas y cilindros de 8 cm a
/// 4 m de radio con ruido; 0,56 o menos en planos escaneados.
const MAX_CURVA: f64 = 0.67;
/// Giro de la normal de lado a lado de la zona, en partes del giro admitido. En lo curvo llega a 1–1,9 veces (12–23° con los 12
/// por defecto) aunque el ruido tape la curva; en mesas, pantallas y caras de caja de 10 cm o más, 0,87 como mucho.
const MAX_GIRO: f32 = 0.93;
/// Fracción del contorno en la que la superficie sigue lisa fuera de la zona.
const MAX_CONTORNO_LISO: f32 = 0.35;

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct ParamsPlanos {
    /// Separación máxima al plano, en metros. 0 = automática: 4 mm o 0,6 aristas medias. Un relieve menor que esto se
    /// pierde. Con LiDAR sin fotos conviene 0,006.
    pub tolerancia: f32,
    /// Giro máximo de la normal dentro de una zona, en grados. 0 = 12: más dejaría pasar escalones de 5 mm, que el TSDF convierte en rampas.
    pub angulo: f32,
    /// Lado mínimo de una zona plana, en metros. 0 = 4 cm o 6 aristas.
    pub lado_minimo: f32,
}

#[derive(Clone, Copy, Debug)]
pub struct Plano {
    /// Puntos con `normal · p = d`.
    pub normal: Vec3,
    pub d: f32,
    pub area: f32,
    /// Separación RMS de los vértices antes de aplanar (m).
    pub rms: f32,
}

impl Plano {
    #[inline]
    fn dist(&self, p: Vec3) -> f32 {
        self.normal.dot(p) - self.d
    }
    #[inline]
    fn proyectar(&self, p: Vec3) -> Vec3 {
        p - self.normal * self.dist(p)
    }
}

/// Vecinos de cada vértice, en un solo vector.
struct Vecinos {
    inicio: Vec<u32>,
    lista: Vec<u32>,
}

impl Vecinos {
    fn new(m: &Mesh) -> Self {
        let n = m.positions.len();
        let mut pares: Vec<u64> = Vec::with_capacity(m.indices.len() * 2);
        for t in m.indices.chunks_exact(3) {
            for k in 0..3 {
                let (a, b) = (t[k] as u64, t[(k + 1) % 3] as u64);
                pares.push(a << 32 | b);
                pares.push(b << 32 | a);
            }
        }
        pares.par_sort_unstable();
        pares.dedup();
        let mut inicio = vec![0u32; n + 1];
        for p in &pares {
            inicio[(p >> 32) as usize + 1] += 1;
        }
        for i in 0..n {
            inicio[i + 1] += inicio[i];
        }
        Self { inicio, lista: pares.into_iter().map(|p| p as u32).collect() }
    }
    #[inline]
    fn de(&self, i: usize) -> &[u32] {
        &self.lista[self.inicio[i] as usize..self.inicio[i + 1] as usize]
    }
}

pub(crate) fn arista_media(m: &Mesh) -> f32 {
    let paso = (m.indices.len() / 3 / 20_000).max(1);
    let (mut s, mut n) = (0.0f64, 0u32);
    for t in m.indices.chunks_exact(3).step_by(paso) {
        s += Vec3::from(m.positions[t[0] as usize]).distance(Vec3::from(m.positions[t[1] as usize])) as f64;
        n += 1;
    }
    (s / n.max(1) as f64) as f32
}

/// Momentos para reajustar el plano sin recorrer la zona entera. Relativos a `o` para no perder precisión.
#[derive(Clone, Copy)]
struct Momentos {
    o: Vec3,
    w: f64,
    s: DVec3,
    c: [f64; 6],
}

impl Momentos {
    fn new(o: Vec3) -> Self {
        Self { o, w: 0.0, s: DVec3::ZERO, c: [0.0; 6] }
    }
    fn mas(&mut self, p: Vec3, w: f32) {
        let (q, w) = ((p - self.o).as_dvec3(), w as f64);
        self.w += w;
        self.s += q * w;
        for (c, v) in self.c.iter_mut().zip([q.x * q.x, q.x * q.y, q.x * q.z, q.y * q.y, q.y * q.z, q.z * q.z]) {
            *c += v * w;
        }
    }
    /// Plano (normal del lado de `hacia`), RMS y los dos anchos de la zona como si fuera un rectángulo uniforme.
    fn plano(&self, hacia: Vec3) -> (Plano, f32, f32) {
        let m = self.s / self.w;
        let e = |k: usize, a: f64, b: f64| (self.c[k] / self.w - a * b) as f32;
        let (xx, xy, xz, yy, yz, zz) = (e(0, m.x, m.x), e(1, m.x, m.y), e(2, m.x, m.z), e(3, m.y, m.y), e(4, m.y, m.z), e(5, m.z, m.z));
        let (l, v) = symmetric_eigen3(Mat3::from_cols(Vec3::new(xx, xy, xz), Vec3::new(xy, yy, yz), Vec3::new(xz, yz, zz)));
        let mut n = v.col(0).normalize_or(hacia);
        if n.dot(hacia) < 0.0 {
            n = -n;
        }
        let lado = |x: f32| (12.0 * x.max(0.0)).sqrt();
        (Plano { normal: n, d: n.dot(self.o + m.as_vec3()), area: self.w as f32, rms: l.x.max(0.0).sqrt() }, lado(l.y), lado(l.z))
    }
}

struct Contexto<'a> {
    pos: &'a [Vec3],
    nor: Vec<Vec3>,
    area: Vec<f32>,
    vec: Vecinos,
    arista: f32,
    tol: f32,
    cos: f32,
    /// Grados.
    angulo: f32,
    lado: f32,
}

/// Zonas planas y, por vértice, a cuál pertenece (`u32::MAX` = a ninguna).
pub fn detectar(mesh: &Mesh, p: ParamsPlanos) -> (Vec<Plano>, Vec<u32>) {
    let pos: Vec<Vec3> = mesh.positions.iter().map(|p| Vec3::from(*p)).collect();
    if mesh.indices.is_empty() {
        return (Vec::new(), vec![NADA; pos.len()]);
    }
    let c = contexto(mesh, &pos, p);
    detectar_en(&c)
}

fn contexto<'a>(mesh: &Mesh, pos: &'a [Vec3], p: ParamsPlanos) -> Contexto<'a> {
    let arista = arista_media(mesh).max(1e-6);
    let o = |v: f32, d: f32| if v > 0.0 { v } else { d };
    let vec = Vecinos::new(mesh);
    let mut nor = vec![Vec3::ZERO; pos.len()];
    let mut area = vec![0f32; pos.len()];
    for t in mesh.indices.chunks_exact(3) {
        let [a, b, c] = [t[0] as usize, t[1] as usize, t[2] as usize];
        let n = (pos[b] - pos[a]).cross(pos[c] - pos[a]) * 0.5;
        for i in [a, b, c] {
            nor[i] += n;
            area[i] += n.length() / 3.0;
        }
    }
    nor.par_iter_mut().for_each(|n| *n = n.normalize_or_zero());
    // Normales alisadas en ~1 cm sin mezclar los dos lados de un canto: el ruido fino no debe romper la zona.
    for _ in 0..((0.01 / arista).round() as usize).clamp(1, 5) {
        nor = (0..pos.len()).into_par_iter().map(|i| {
            let n = nor[i];
            vec.de(i).iter().fold(n, |s, &j| {
                let m = nor[j as usize];
                s + m * (n.dot(m) - 0.6).max(0.0)
            }).normalize_or(n)
        }).collect();
    }
    Contexto {
        pos, nor, area, vec, arista,
        tol: o(p.tolerancia, (0.6 * arista).max(0.004)),
        cos: o(p.angulo, 12.0).to_radians().cos(),
        angulo: o(p.angulo, 12.0),
        lado: o(p.lado_minimo, (6.0 * arista).max(0.04)),
    }
}

fn detectar_en(c: &Contexto) -> (Vec<Plano>, Vec<u32>) {
    let n = c.pos.len();
    // Semillas: primero donde la normal menos cambia.
    let curva: Vec<f32> = (0..n).into_par_iter().map(|i| {
        let v = c.vec.de(i);
        if v.len() < 4 { 9.0 } else { v.iter().map(|&j| 1.0 - c.nor[i].dot(c.nor[j as usize])).sum::<f32>() / v.len() as f32 }
    }).collect();
    let mut orden: Vec<u32> = (0..n as u32).filter(|&i| curva[i as usize] < 0.05).collect();
    orden.par_sort_unstable_by(|&a, &b| curva[a as usize].total_cmp(&curva[b as usize]).then(a.cmp(&b)));

    let mut zona = vec![NADA; n];
    let mut visto = Marcas { v: vec![0; n], vuelta: 0 };
    let mut planos: Vec<Plano> = Vec::new();
    let mut momentos: Vec<Momentos> = Vec::new();
    // Primero se tantean todas las zonas y luego se reparten los vértices de la mayor a la menor: así un trozo de la mesa
    // encontrado antes no le quita sitio a la mesa entera. La segunda vuelta recoge lo que quedó libre.
    for _ in 0..2 {
        let mut probado = vec![false; n];
        let mut candidatas: Vec<(f32, usize, Plano)> = Vec::new();
        for &s in &orden {
            let s = s as usize;
            if zona[s] != NADA || probado[s] {
                continue;
            }
            let semilla = Plano { normal: c.nor[s], d: c.nor[s].dot(c.pos[s]), area: 0.0, rms: 0.0 };
            let r = crecer(c, s, semilla, 2, |i| probado[i] || zona[i] != NADA, &mut visto);
            probado[s] = true;
            for &i in &r.dentro {
                probado[i as usize] = true;
            }
            if r.grande(c) {
                candidatas.push((r.plano.area, s, r.plano));
            }
        }
        candidatas.sort_by(|a, b| b.0.total_cmp(&a.0));
        for (_, s, p) in candidatas {
            if zona[s] != NADA {
                continue;
            }
            let r = crecer(c, s, p, 6, |i| zona[i] != NADA, &mut visto);
            if !r.grande(c) {
                continue;
            }
            // Curvo si la normal gira de lado a lado, o si una forma de segundo grado explica la separación y la zona no acaba
            // en cantos. Y una tira estrecha que sigue lisa por casi todos lados es un trozo del redondeo junto a un canto.
            let (r2, liso) = (curvatura(c, &r.dentro, &r.plano), contorno_liso(c, &r.dentro, &visto, &r.plano));
            let (gira, ritmo) = giro(c, &r.dentro, &r.plano);
            // Dos indicios a medias valen por uno claro.
            let curva = r2 > MAX_CURVA || r2 > 0.4 && gira > 0.5 * c.angulo;
            if gira > MAX_GIRO * c.angulo && ritmo > 0.35 || curva && liso > MAX_CONTORNO_LISO || liso > 0.7 && r.lados.0 < 2.5 * c.lado {
                continue;
            }
            for &i in &r.dentro {
                zona[i as usize] = planos.len() as u32;
            }
            planos.push(r.plano);
            momentos.push(r.momentos);
        }
    }
    unir_coplanares(c, planos, momentos, zona)
}

/// Vértices tocados en la última pasada, sin tener que borrar la lista cada vez.
struct Marcas {
    v: Vec<u32>,
    vuelta: u32,
}

struct Zona {
    plano: Plano,
    dentro: Vec<u32>,
    momentos: Momentos,
    lados: (f32, f32),
}

impl Zona {
    fn grande(&self, c: &Contexto) -> bool {
        self.dentro.len() >= 12 && self.lados.0 >= c.lado && self.lados.1 >= c.lado && self.plano.area >= 0.6 * c.lado * c.lado
    }
}

/// Crece desde `s` por los vértices libres que caben en el plano. Sin plano de partida (área 0), la primera pasada lo reajusta
/// sobre la marcha; luego repite con el plano ya bueno mientras la zona siga ganando sitio.
fn crecer(c: &Contexto, s: usize, mut pl: Plano, pasadas: usize, ocupado: impl Fn(usize) -> bool, visto: &mut Marcas) -> Zona {
    let (mut dentro, mut cola) = (Vec::new(), VecDeque::new());
    let (mut mom, mut lados) = (Momentos::new(c.pos[s]), (0.0, 0.0));
    let ajustar = pl.area == 0.0;
    for pasada in 0..pasadas {
        visto.vuelta += 1;
        mom = Momentos::new(c.pos[s]);
        dentro.clear();
        cola.push_back(s as u32);
        visto.v[s] = visto.vuelta;
        let mut proximo = 24;
        while let Some(i) = cola.pop_front() {
            let i = i as usize;
            dentro.push(i as u32);
            mom.mas(c.pos[i], c.area[i]);
            if ajustar && pasada == 0 && dentro.len() == proximo {
                proximo = proximo * 3 / 2;
                pl = mom.plano(pl.normal).0;
            }
            for &j in c.vec.de(i) {
                let j = j as usize;
                if visto.v[j] != visto.vuelta && !ocupado(j) && c.nor[j].dot(pl.normal) > c.cos && pl.dist(c.pos[j]).abs() < c.tol {
                    visto.v[j] = visto.vuelta;
                    cola.push_back(j as u32);
                }
            }
        }
        if dentro.len() < 12 {
            break;
        }
        let r = mom.plano(pl.normal);
        let antes = pl.area;
        pl = r.0;
        lados = (r.1, r.2);
        if pasada > 0 && pl.area < 1.01 * antes {
            break;
        }
    }
    Zona { plano: pl, dentro, momentos: mom, lados }
}

/// Qué parte de la separación al plano explica una forma de segundo grado (0–1). En un trozo de esfera o de cilindro, casi
/// toda; en un plano medido con LiDAR, poca: el error ondula.
fn curvatura(c: &Contexto, dentro: &[u32], pl: &Plano) -> f64 {
    let (u, v) = pl.normal.any_orthonormal_pair();
    let o = c.pos[dentro[0] as usize];
    let escala = pl.area.sqrt().max(1e-6);
    let (mut a, mut b, mut total) = ([[0f64; 6]; 6], [0f64; 6], 0f64);
    for &i in dentro {
        let (q, w) = ((c.pos[i as usize] - o) / escala, c.area[i as usize] as f64);
        let (x, y, z) = (q.dot(u) as f64, q.dot(v) as f64, pl.dist(c.pos[i as usize]) as f64);
        let f = [1.0, x, y, x * x, x * y, y * y];
        for r in 0..6 {
            for k in 0..6 {
                a[r][k] += w * f[r] * f[k];
            }
            b[r] += w * f[r] * z;
        }
        total += w * z * z;
    }
    // Gauss con pivote; lo explicado por el ajuste es b·x.
    let rhs = b;
    for i in 0..6 {
        let p = (i..6).max_by(|&x, &y| a[x][i].abs().total_cmp(&a[y][i].abs())).unwrap();
        a.swap(i, p);
        b.swap(i, p);
        if a[i][i].abs() < 1e-14 {
            return 0.0;
        }
        for r in 0..6 {
            if r != i {
                let k = a[r][i] / a[i][i];
                for j in i..6 {
                    a[r][j] -= k * a[i][j];
                }
                b[r] -= k * b[i];
            }
        }
    }
    let explicado: f64 = (0..6).map(|i| b[i] / a[i][i] * rhs[i]).sum();
    (explicado / total.max(1e-30)).clamp(0.0, 1.0)
}

/// Cuánto gira la normal de un lado a otro de la zona (grados), en la dirección en que más gira, y qué parte de la variación
/// de las normales explica ese giro (0–1). En un trozo de cilindro la normal gira a ritmo constante aunque el ruido tape la
/// curva en las posiciones; en un plano ondula sin ir a ningún lado.
fn giro(c: &Contexto, dentro: &[u32], pl: &Plano) -> (f32, f32) {
    let (u, v) = pl.normal.any_orthonormal_pair();
    let o = c.pos[dentro[0] as usize];
    let dato = |i: u32| {
        let (p, n) = (c.pos[i as usize] - o, c.nor[i as usize]);
        (Vec2::new(p.dot(u), p.dot(v)), Vec2::new(n.dot(u), n.dot(v)), c.area[i as usize])
    };
    let (mut w, mut mx, mut mn) = (0.0, Vec2::ZERO, Vec2::ZERO);
    for &i in dentro {
        let (x, n, a) = dato(i);
        w += a;
        mx += x * a;
        mn += n * a;
    }
    (mx, mn) = (mx / w, mn / w);
    // xx = covarianza de posiciones; nx = de normales con posiciones.
    let (mut xx, mut nx, mut nn) = (Mat2::ZERO, Mat2::ZERO, Mat2::ZERO);
    for &i in dentro {
        let (x, n, a) = dato(i);
        let (x, n) = (x - mx, n - mn);
        let k = a / w;
        xx += Mat2::from_cols(x * x.x, x * x.y) * k;
        nx += Mat2::from_cols(n * x.x, n * x.y) * k;
        nn += Mat2::from_cols(n * n.x, n * n.y) * k;
    }
    if xx.determinant() <= 0.0 {
        return (0.0, 0.0);
    }
    let s = nx * xx.inverse();
    let (a, b, d) = (s.x_axis.x, 0.5 * (s.x_axis.y + s.y_axis.x), s.y_axis.y);
    // Direcciones principales de la curvatura.
    let ang = 0.5 * (2.0 * b).atan2(a - d);
    [Vec2::from_angle(ang), Vec2::from_angle(ang + std::f32::consts::FRAC_PI_2)].map(|e| {
        let (k, var) = (e.dot(Mat2::from_cols(Vec2::new(a, b), Vec2::new(b, d)) * e), e.dot(xx * e));
        ((k.abs() * (12.0 * var).sqrt()).to_degrees(), k * k * var / e.dot(nn * e).max(1e-12))
    }).into_iter().max_by(|x, y| x.0.total_cmp(&y.0)).unwrap()
}

/// Fracción del contorno en la que la superficie sigue fuera de la zona sin doblarse. Se mira unas aristas más allá, porque
/// el canto fundido por el TSDF es una curva pequeña.
fn contorno_liso(c: &Contexto, dentro: &[u32], visto: &Marcas, pl: &Plano) -> f32 {
    let (mut total, mut liso) = (0u32, 0u32);
    let pasos = ((0.012 / c.arista).round() as usize).clamp(3, 6);
    for &i in dentro {
        let i = i as usize;
        let fuera = |k: usize| visto.v[k] != visto.vuelta;
        let Some(&j) = c.vec.de(i).iter().find(|&&j| fuera(j as usize)) else {
            continue;
        };
        total += 1;
        // Camina alejándose del vértice del contorno.
        let (mut j, mut ok) = (j as usize, true);
        for _ in 1..pasos {
            let d = c.pos[j].distance_squared(c.pos[i]);
            let sig = c.vec.de(j).iter().map(|&k| k as usize).filter(|&k| fuera(k)).max_by(|&a, &b| c.pos[a].distance_squared(c.pos[i]).total_cmp(&c.pos[b].distance_squared(c.pos[i])));
            match sig {
                Some(k) if c.pos[k].distance_squared(c.pos[i]) > d => j = k,
                _ => {
                    ok = false; // se acaba la malla: un borde, no una curva
                    break;
                }
            }
        }
        // 45°: más allá se considera otro lado del canto.
        if ok && c.nor[j].dot(pl.normal) > 0.707 {
            liso += 1;
        }
    }
    liso as f32 / total.max(1) as f32
}

/// La mesa partida en trozos por lo que tiene encima vuelve a ser un solo plano.
fn unir_coplanares(c: &Contexto, planos: Vec<Plano>, mut mom: Vec<Momentos>, mut zona: Vec<u32>) -> (Vec<Plano>, Vec<u32>) {
    let mut orden: Vec<usize> = (0..planos.len()).collect();
    orden.sort_by(|&a, &b| planos[b].area.total_cmp(&planos[a].area));
    let mut destino: Vec<u32> = vec![NADA; planos.len()];
    let mut fin: Vec<(Plano, Momentos)> = Vec::new();
    for k in orden {
        let (p, centro) = (planos[k], mom[k].o + (mom[k].s / mom[k].w).as_vec3());
        // El plano grande manda: el centro y el giro del pequeño deben caber en un tercio de la tolerancia.
        let igual = fin.iter().position(|(g, _)| {
            let giro = g.normal.cross(p.normal).length();
            g.normal.dot(p.normal) > 0.99 && g.dist(centro).abs() < c.tol / 3.0 && giro * p.area.sqrt() * 0.5 < c.tol / 3.0
        });
        if let Some(i) = igual {
            // Los momentos llevan distinto origen: se suma el trozo como su centro con su peso.
            fin[i].1.mas(centro, p.area);
            fin[i].0.area += p.area;
            fin[i].0.rms = fin[i].0.rms.max(p.rms);
            destino[k] = i as u32;
        } else {
            destino[k] = fin.len() as u32;
            mom[k].w = mom[k].w.max(1e-12);
            fin.push((p, mom[k]));
        }
    }
    zona.par_iter_mut().for_each(|z| {
        if *z != NADA {
            *z = destino[*z as usize];
        }
    });
    let salida = fin.into_iter().map(|(p, m)| {
        let (q, _, _) = m.plano(p.normal);
        Plano { rms: p.rms, area: p.area, ..q }
    }).collect();
    (salida, zona)
}

/// Punto de corte de dos o tres planos más cercano a `p`.
fn corte(pl: &[&Plano], p: Vec3) -> Option<Vec3> {
    match pl {
        [a, b] => {
            let (u, v) = (a.dist(p), b.dist(p));
            let k = a.normal.dot(b.normal);
            let det = 1.0 - k * k;
            // Menos de 25° entre planos: el corte cae lejos y no es un canto.
            (det > 0.18).then(|| p - a.normal * ((u - k * v) / det) - b.normal * ((v - k * u) / det))
        }
        [a, b, c] => {
            let m = Mat3::from_cols(a.normal, b.normal, c.normal).transpose();
            (m.determinant().abs() > 0.25).then(|| m.inverse() * Vec3::new(a.d, b.d, c.d))
        }
        _ => None,
    }
}

/// Aplana la malla y afila los cantos entre planos. Devuelve los planos encontrados.
pub fn aplanar(mesh: &mut Mesh, params: ParamsPlanos) -> Vec<Plano> {
    let pos: Vec<Vec3> = mesh.positions.iter().map(|p| Vec3::from(*p)).collect();
    if mesh.indices.is_empty() {
        return Vec::new();
    }
    let c = contexto(mesh, &pos, params);
    let (planos, zona) = detectar_en(&c);
    aplicar(mesh, &c, planos, zona, usize::MAX, &[])
}

/// Lleva cada zona a su plano y afila los cantos entre ellas. Desde el plano `ondas`, la superficie puede venir plegada: en vez de
/// renunciar al plano donde un triángulo se da la vuelta, se quita el triángulo, que tapa a otro. `tope`: por plano, a partir de qué
/// distancia un vértice suelto sobresale de verdad y no se recoge (vacío = la tolerancia).
fn aplicar(mesh: &mut Mesh, c: &Contexto, planos: Vec<Plano>, zona: Vec<u32>, ondas: usize, tope: &[f32]) -> Vec<Plano> {
    if planos.is_empty() {
        return planos;
    }
    let pos = c.pos;
    // Planos a menos de 3 aristas de cada vértice (como mucho 3).
    let mut cerca: Vec<[u32; 3]> = zona.par_iter().map(|&z| [z, NADA, NADA]).collect();
    for _ in 0..3 {
        cerca = (0..pos.len()).into_par_iter().map(|i| {
            let mut r = cerca[i];
            for &j in c.vec.de(i) {
                for z in cerca[j as usize] {
                    if z != NADA && !r.contains(&z) && let Some(h) = r.iter_mut().find(|x| **x == NADA) {
                        *h = z;
                    }
                }
            }
            r
        }).collect();
    }
    // Cuánto puede moverse un vértice: la tolerancia, o lo que el TSDF redondea un canto.
    let max_mov = c.tol.max(1.5 * c.arista);
    // (posición nueva, planos en los que queda)
    let mut nuevo: Vec<(Vec3, [u32; 3])> = (0..pos.len()).into_par_iter().map(|i| {
        let (p, z) = (pos[i], zona[i]);
        let mut cand: Vec<u32> = cerca[i].into_iter().filter(|&k| k != NADA && planos[k as usize].dist(p).abs() < max_mov).collect();
        cand.sort_by(|&a, &b| planos[a as usize].dist(p).abs().total_cmp(&planos[b as usize].dist(p).abs()));
        // Si ya está casi en el canto o en la esquina, va a él.
        for n in [3usize, 2] {
            if cand.len() >= n {
                let refs: Vec<&Plano> = cand[..n].iter().map(|&k| &planos[k as usize]).collect();
                if let Some(q) = corte(&refs, p) && q.distance(p) < 0.8 * c.arista {
                    let mut s = [NADA; 3];
                    s[..n].copy_from_slice(&cand[..n]);
                    return (q, s);
                }
            }
        }
        if z != NADA {
            return (planos[z as usize].proyectar(p), [z, NADA, NADA]);
        }
        match cand.first() {
            // Suelto entre dos planos: resto de un canto romo. Junto a uno solo: ruido, salvo que mire a otro lado.
            Some(&k) if cand.len() > 1 || (planos[k as usize].dist(p).abs() < tope.get(k as usize).map_or(c.tol, |t| t.min(c.tol)) && c.nor[i].dot(planos[k as usize].normal) > 0.8) => {
                (planos[k as usize].proyectar(p), [k, NADA, NADA])
            }
            _ => (p, [NADA; 3]),
        }
    }).collect();

    // Aristas que saltan de un plano a otro sin pasar por el canto: el extremo más cercano se lleva a él.
    for i in 0..pos.len() {
        for &j in c.vec.de(i) {
            let j = j as usize;
            let (a, b) = (nuevo[i].1, nuevo[j].1);
            if j < i || a[0] == NADA || b[0] == NADA || a.iter().any(|k| *k != NADA && b.contains(k)) {
                continue;
            }
            let par = [&planos[a[0] as usize], &planos[b[0] as usize]];
            let mov = |k: usize| corte(&par, nuevo[k].0).filter(|q| q.distance(pos[k]) < max_mov).map(|q| (q, q.distance(nuevo[k].0)));
            let (qi, qj) = (mov(i).filter(|_| a[1] == NADA), mov(j).filter(|_| b[1] == NADA));
            let en_i = match (qi, qj) {
                (Some(x), Some(y)) => x.1 <= y.1,
                (Some(_), None) => true,
                (None, Some(_)) => false,
                _ => continue,
            };
            let (k, q) = if en_i { (i, qi) } else { (j, qj) };
            if let Some((q, _)) = q {
                nuevo[k] = (q, [a[0], b[0], NADA]);
            }
        }
    }

    // Deshacer lo que da la vuelta a un triángulo.
    let normal = |t: &[u32], f: &dyn Fn(usize) -> Vec3| {
        let [a, b, c] = [f(t[0] as usize), f(t[1] as usize), f(t[2] as usize)];
        (b - a).cross(c - a)
    };
    let con_ondas = |z: u32| z != NADA && z as usize >= ondas;
    for vuelta in 0..4 {
        let mut mal: Vec<u32> = mesh.indices.par_chunks_exact(3).flat_map_iter(|t| {
            let (v, n) = (normal(t, &|i| pos[i]), normal(t, &|i| nuevo[i].0));
            let gira = v.dot(n) < 0.0 && n.length() > 0.05 * v.length() && !t.iter().all(|&i| con_ondas(nuevo[i as usize].1[0]));
            t.iter().copied().filter(move |_| gira)
        }).collect();
        if mal.is_empty() {
            break;
        }
        mal.sort_unstable();
        mal.dedup();
        for i in mal {
            let i = i as usize;
            let z = zona[i];
            // Primero se renuncia al canto; si no basta, al plano.
            nuevo[i] = if vuelta < 2 && z != NADA { (planos[z as usize].proyectar(pos[i]), [z, NADA, NADA]) } else if z == NADA || vuelta == 3 { (pos[i], [NADA; 3]) } else { nuevo[i] };
        }
    }
    if ondas == usize::MAX {
        let antes: Vec<Vec3> = nuevo.iter().map(|x| x.0).collect();
        suaviza_fronteras(c, &planos, &mut nuevo);
        // Ningún triángulo se da la vuelta por esto.
        let mal: Vec<u32> = mesh.indices.par_chunks_exact(3).filter(|t| normal(t, &|i| antes[i]).dot(normal(t, &|i| nuevo[i].0)) < 0.0).flat_map_iter(|t| t.iter().copied()).collect();
        mal.into_iter().for_each(|i| nuevo[i as usize].0 = antes[i as usize]);
    }
    if ondas < planos.len() {
        mesh.indices = mesh.indices.par_chunks_exact(3).flat_map_iter(|t| {
            let z = nuevo[t[0] as usize].1[0];
            let pliegue = con_ondas(z) && t.iter().all(|&i| nuevo[i as usize].1[0] == z) && normal(t, &|i| nuevo[i].0).dot(planos[z as usize].normal) <= 0.0;
            t.iter().copied().filter(move |_| !pliegue)
        }).collect();
    }
    mesh.positions = nuevo.into_iter().map(|(p, _)| p.to_array()).collect();
    mesh.recompute_normals();
    planos
}

/// En cuánto se reparte un escalón que ha hecho el aplanado (m).
const ALCANCE: f32 = 0.05;
/// Inclinación media de la malla en la frontera desde la que el escalón es de verdad (grados). Medido: con 8 quedan más escalones falsos (2,6 en vez de 2,1 m por m²);
/// sin mirarla, se borra el lado de un panel de pared.
const CANTO: f32 = 10.0;

/// Donde acaba lo aplanado, el vecino se quedaba en su sitio y el plano, hasta una tolerancia más allá: un corte dentado que el escaneo no tenía. Se reparte:
/// lo de fuera acompaña al plano y se va soltando en `ALCANCE` metros, y entre dos planos casi iguales se pasa de uno a otro a lo largo de lo mismo.
/// Donde el escaneo ya tenía ese escalón (un marco, un enchufe, un panel) no se toca.
fn suaviza_fronteras(c: &Contexto, planos: &[Plano], nuevo: &mut [(Vec3, [u32; 3])]) {
    let n = c.pos.len();
    let alcance = ALCANCE.max(5.0 * c.arista);
    let baja = |d: f32| { let x = (1.0 - d / alcance).clamp(0.0, 1.0); x * x * (3.0 - 2.0 * x) };
    let zona: Vec<u32> = nuevo.iter().map(|x| x.1[0]).collect();
    let canto: Vec<bool> = nuevo.iter().map(|x| x.1[1] != NADA).collect();
    let vueltas = (alcance / c.arista * 1.5).ceil() as usize;
    let paralelos = |a: u32, b: u32| planos[a as usize].normal.dot(planos[b as usize].normal) > 0.99;
    // En cada vértice de la frontera, lo que sube la superficie del lado de su plano al otro: antes y después de aplanar. En medias a 2 cm, que el ruido no cuenta.
    let cerca = ((0.02 / c.arista).round() as usize).clamp(2, 5);
    let vecino = |z: u32, j: usize| !canto[j] && zona[j] != z && (zona[j] == NADA || paralelos(z, zona[j]));
    let mut salto: Vec<Vec3> = (0..n).into_par_iter().map(|i| {
        let z = zona[i];
        if z == NADA || canto[i] || !c.vec.de(i).iter().any(|&j| vecino(z, j as usize)) { return Vec3::NAN }
        let (mut v, mut de) = (vec![i as u32], 0);
        for _ in 0..cerca {
            let hasta = v.len();
            for k in de..hasta { for &j in c.vec.de(v[k] as usize) { if !v.contains(&j) { v.push(j) } } }
            de = hasta;
        }
        let d = planos[z as usize].normal;
        let (mut a, mut b, mut na, mut nb) = (Vec2::ZERO, Vec2::ZERO, 0.0, 0.0);
        for j in v {
            let j = j as usize;
            let h = Vec2::new((c.pos[j] - c.pos[i]).dot(d), (nuevo[j].0 - c.pos[i]).dot(d));
            if zona[j] == z { a += h; na += 1.0 } else if vecino(z, j) { b += h; nb += 1.0 }
        }
        // Y cuánto se inclina la malla justo ahí: en un canto de verdad, más que en una ondulación.
        let w = c.vec.de(i);
        let incl = (w.iter().map(|&j| c.nor[j as usize].dot(d).clamp(-1.0, 1.0).acos()).sum::<f32>() + c.nor[i].dot(d).clamp(-1.0, 1.0).acos()) / (w.len() + 1) as f32;
        (b / nb - a / na).extend(incl.to_degrees())
    }).collect();
    for _ in 0..4 {
        salto = (0..n).into_par_iter().map(|i| {
            if salto[i].is_nan() { return salto[i] }
            let (s, k) = c.vec.de(i).iter().map(|&j| j as usize).filter(|&j| zona[j] == zona[i] && !salto[j].is_nan()).fold((salto[i], 1.0), |(s, k), j| (s + salto[j], k + 1.0));
            s / k
        }).collect();
    }
    // Ya estaba en el escaneo, o casi.
    let ya: Vec<bool> = salto.iter().map(|s| s.x.abs() > 0.0015 && s.x * s.y > 0.0 && (s.x.abs() > 0.6 * s.y.abs() || s.z > CANTO && s.x.abs() > 0.25 * s.y.abs())).collect();
    // Entre planos: desde el contacto, hacia dentro de cada uno. Qué otro plano hay cerca y a cuánto.
    let mut otro: Vec<(u32, f32)> = (0..n).into_par_iter().map(|i| {
        let z = zona[i];
        if z == NADA || canto[i] || ya[i] { return (NADA, f32::MAX) }
        c.vec.de(i).iter().map(|&j| j as usize).filter(|&j| zona[j] != NADA && zona[j] != z && !canto[j] && paralelos(z, zona[j]))
            .map(|j| (zona[j], 0.5 * c.pos[i].distance(c.pos[j]))).min_by(|a, b| a.1.total_cmp(&b.1)).unwrap_or((NADA, f32::MAX))
    }).collect();
    for _ in 0..vueltas {
        otro = (0..n).into_par_iter().map(|i| {
            if zona[i] == NADA || canto[i] { return otro[i] }
            c.vec.de(i).iter().map(|&j| j as usize).filter(|&j| zona[j] == zona[i] && otro[j].0 != NADA).map(|j| (otro[j].0, otro[j].1 + c.pos[i].distance(c.pos[j])))
                .filter(|x| x.1 < alcance).chain([otro[i]]).min_by(|a, b| a.1.total_cmp(&b.1)).unwrap()
        }).collect();
    }
    // Hacia fuera: lo que se movió el plano en su orilla, si la superficie sigue sin doblarse.
    let mut va: Vec<(Vec3, f32)> = (0..n).into_par_iter().map(|i| if zona[i] != NADA && !canto[i] { (nuevo[i].0 - c.pos[i], 0.0) } else { (Vec3::ZERO, f32::MAX) }).collect();
    let mut de: Vec<Vec3> = zona.iter().map(|z| if *z == NADA { Vec3::ZERO } else { planos[*z as usize].normal }).collect();
    for _ in 0..vueltas {
        let r: Vec<((Vec3, f32), Vec3)> = (0..n).into_par_iter().map(|i| {
            if zona[i] != NADA { return (va[i], de[i]) }
            let (mut s, mut w, mut d, mut m) = (Vec3::ZERO, 0.0, f32::MAX, Vec3::ZERO);
            for &j in c.vec.de(i) {
                let j = j as usize;
                if va[j].1 >= alcance || ya[j] || c.nor[i].dot(de[j]) < 0.95 { continue }
                let e = va[j].1 + c.pos[i].distance(c.pos[j]);
                let k = 1.0 / (e * e + 1e-8);
                (s, w, m) = (s + va[j].0 * k, w + k, m + de[j] * k);
                d = d.min(e);
            }
            if w > 0.0 { ((s / w, d), m.normalize_or_zero()) } else { (va[i], de[i]) }
        }).collect();
        (va, de) = r.into_iter().unzip();
    }
    nuevo.par_iter_mut().enumerate().for_each(|(i, q)| {
        if zona[i] == NADA {
            if va[i].1 < alcance { q.0 = c.pos[i] + va[i].0 * baja(va[i].1) }
        } else if otro[i].0 != NADA && !canto[i] {
            let o = planos[otro[i].0 as usize].proyectar(c.pos[i]);
            q.0 = q.0.lerp(o, 0.5 * baja(otro[i].1));
        }
    });
}

// ───────────────────────────── Objetos: planos con ondas (pantallas) ─────────────────────────────

/// Separación máxima al plano en las zonas grandes. En un cristal con brillo el LiDAR falla de 5 a 10 mm.
const TOL_ONDAS: f32 = 0.014;
/// Lado menor de una zona con ondas, en metros. Más pequeña, no se distingue de una forma de verdad.
const LADO_ONDAS: f32 = 0.13;
/// Lo que puede explicar de las ondas una forma suave. Medido: 0,83 en el lomo de un pato, 0,69 en una tableta con su faldón.
const MAX_SUAVE: f32 = 0.76;
/// Lo que llena de su rectángulo y lo que ondula como mucho. Medido: pantallas, 0,92–1,00 y 2,5–2,8 mm; costado de un dragón, 0,88 y
/// 4,2 mm; paredes lejanas, 0,82 y 3,7 mm.
const MIN_LLENO: f32 = 0.9;
const MAX_RMS: f32 = 0.0035;
/// Un plano sin ondas más estrecho que esto tiene que ser rectangular: en la pared de un balde salían planitos de 7 cm sin forma.
const LADO_LIBRE: f32 = 0.15;
/// Celdas con las que se promedian las ondas (m).
const CELDA: f32 = 0.025;

/// Superficie promediada en una celda.
struct Celda {
    p: Vec3,
    n: Vec3,
    area: f32,
    vert: Vec<u32>,
}

/// Planos grandes a través de ondas de hasta 1,4 cm, en los vértices que aún no son de ninguno. Se crece por celdas de 2,5 cm, en
/// las que la normal media ya no ondula. Se acepta si no es una curva y llena un rectángulo: es lo que distingue una pantalla,
/// una tapa o un libro de un trozo liso de una figura.
///
/// Los planos pequeños ya encontrados ceden ante uno así: en una pantalla ondulada cada ladera parece un plano. Los grandes no, ni
/// el que por sí solo ya explica la mayor parte de la zona.
fn detectar_ondas(c: &Contexto, mesh: &Mesh, planos: &mut Vec<Plano>, zona: &mut [u32]) -> (Mesh, Vec<bool>) {
    let mut parches = Mesh::default();
    let mut hojas: Vec<(Plano, Hoja, Vec<u32>, u32)> = Vec::new();
    const FIRME: f32 = 0.06;
    let firme: Vec<bool> = {
        let mut area = vec![0f32; planos.len()];
        zona.iter().zip(&c.area).filter(|x| *x.0 != NADA).for_each(|(z, a)| area[*z as usize] += a);
        area.into_iter().map(|a| a > FIRME).collect()
    };
    let mut indice: rustc_hash::FxHashMap<glam::IVec3, Vec<usize>> = rustc_hash::FxHashMap::default();
    let mut celdas: Vec<Celda> = Vec::new();
    for i in (0..c.pos.len()).filter(|&i| (zona[i] == NADA || !firme[zona[i] as usize]) && c.area[i] > 0.0) {
        let k = (c.pos[i] / CELDA).floor().as_ivec3();
        let aqui = indice.entry(k).or_default();
        // Las dos caras de algo fino caen en la misma celda.
        let e = match aqui.iter().copied().find(|&e| celdas[e].n.dot(c.nor[i]) > 0.0) {
            Some(e) => e,
            None => {
                celdas.push(Celda { p: Vec3::ZERO, n: Vec3::ZERO, area: 0.0, vert: Vec::new() });
                aqui.push(celdas.len() - 1);
                celdas.len() - 1
            }
        };
        let q = &mut celdas[e];
        q.p += c.pos[i] * c.area[i];
        q.n += c.nor[i] * c.area[i];
        q.area += c.area[i];
        q.vert.push(i as u32);
    }
    for q in &mut celdas {
        q.p /= q.area;
        q.n = q.n.normalize_or_zero();
    }
    let vecinas: Vec<Vec<usize>> = celdas.par_iter().map(|q| {
        let k = (q.p / CELDA).floor().as_ivec3();
        let mut v = Vec::new();
        // Dos celdas alrededor: una tapa fina llega de la fusión llena de agujeros.
        for o in 0..125 {
            if let Some(l) = indice.get(&(k + glam::IVec3::new(o % 5 - 2, o / 5 % 5 - 2, o / 25 - 2))) {
                v.extend(l.iter().copied().filter(|&e| celdas[e].n.dot(q.n) > 0.3));
            }
        }
        v
    }).collect();
    let crece = |s: usize| {
        // Plano de partida: por las posiciones de lo que hay a menos de 7 cm, porque la normal ondula hasta 30°.
        let (mut disco, mut k, mut visto) = (vec![s], 0, vec![false; celdas.len()]);
        visto[s] = true;
        let mut mom = Momentos::new(celdas[s].p);
        let mut hacia = Vec3::ZERO;
        while k < disco.len() {
            let e = disco[k];
            k += 1;
            mom.mas(celdas[e].p, celdas[e].area);
            hacia += celdas[e].n * celdas[e].area;
            for &j in &vecinas[e] {
                if !visto[j] && celdas[j].p.distance(celdas[s].p) < 0.07 {
                    visto[j] = true;
                    disco.push(j);
                }
            }
        }
        let mut dentro: Vec<usize> = Vec::new();
        if disco.len() < 12 {
            return (Plano { normal: hacia, d: 0.0, area: 0.0, rms: 0.0 }, dentro);
        }
        let mut pl = mom.plano(hacia).0;
        for pasada in 0..8 {
            visto.fill(false);
            let mut mom = Momentos::new(celdas[s].p);
            dentro.clear();
            dentro.push(s);
            visto[s] = true;
            let mut k = 0;
            while k < dentro.len() {
                let e = dentro[k];
                k += 1;
                mom.mas(celdas[e].p, celdas[e].area);
                for &j in &vecinas[e] {
                    // La media de una celda ondula menos que sus vértices.
                    if !visto[j] && celdas[j].n.dot(pl.normal) > 0.7 && pl.dist(celdas[j].p).abs() < 0.7 * TOL_ONDAS {
                        visto[j] = true;
                        dentro.push(j);
                    }
                }
            }
            if dentro.len() < 12 {
                break;
            }
            let antes = pl.area;
            pl = mom.plano(pl.normal).0;
            if pasada > 0 && (pl.area - antes).abs() < 0.005 * antes {
                break;
            }
        }
        (pl, dentro)
    };
    // Candidatos, de mayor a menor. Una celda ya incluida en uno parecido a su alrededor no hace falta probarla.
    let mut candidatos: Vec<(Plano, Vec<usize>)> = Vec::new();
    let mut cubierta = vec![0u8; celdas.len()];
    let mut s = 0;
    while s < celdas.len() {
        // Por tandas, para repartirlas entre los núcleos.
        let mut tanda = Vec::new();
        while s < celdas.len() && tanda.len() < 16 {
            // Una de cada cinco celdas: donde cabe un cuadrado de 10 cm hay de sobra.
            if s % 5 == 0 && cubierta[s] < 2 && vecinas[s].len() >= 12 {
                tanda.push(s);
            }
            s += 1;
        }
        for r in tanda.into_par_iter().map(&crece).collect::<Vec<_>>() {
            let vale = r.0.area > 0.8 * LADO_ONDAS * LADO_ONDAS;
            r.1.iter().for_each(|&e| cubierta[e] = cubierta[e].saturating_add(if vale && celdas[e].n.dot(r.0.normal) > 0.8 { 2 } else { 1 }));
            if vale {
                candidatos.push(r);
            }
        }
    }
    candidatos.sort_by(|a, b| b.0.area.total_cmp(&a.0.area));
    let mut tomado = vec![false; c.pos.len()];
    let mut fallidos: Vec<(Vec3, rustc_hash::FxHashSet<usize>)> = Vec::new();
    for (pl, dentro) in candidatos {
        // Casi igual que otro que no valió: tampoco vale.
        if fallidos.iter().any(|(n, f)| n.dot(pl.normal) > 0.98 && dentro.iter().filter(|e| f.contains(e)).count() * 10 > dentro.len() * 8) {
            continue;
        }
        fallidos.push((pl.normal, dentro.iter().copied().collect()));
        // De celdas a vértices.
        let vert: Vec<u32> = dentro.iter().flat_map(|&e| celdas[e].vert.iter().copied())
            .filter(|&i| !tomado[i as usize] && pl.dist(c.pos[i as usize]).abs() < TOL_ONDAS && c.nor[i as usize].dot(pl.normal) > 0.3).collect();
        if vert.len() < 50 {
            continue;
        }
        // Reajuste sin las colas: el faldón que une una tableta con la mesa inclina el plano.
        let mut pl = pl;
        let mut vert = vert;
        for _ in 0..4 {
            let mut mom = Momentos::new(c.pos[vert[0] as usize]);
            let mut lejos: Vec<f32> = vert.iter().map(|&i| pl.dist(c.pos[i as usize]).abs()).collect();
            let k = lejos.len() * 85 / 100;
            let tope = *lejos.select_nth_unstable_by(k, f32::total_cmp).1;
            vert.iter().filter(|&&i| pl.dist(c.pos[i as usize]).abs() <= tope).for_each(|&i| mom.mas(c.pos[i as usize], c.area[i as usize]));
            pl = mom.plano(pl.normal).0;
        }
        // Y lo que se aparta mucho más que el resto no es de aquí.
        let mut lejos: Vec<f32> = vert.iter().map(|&i| pl.dist(c.pos[i as usize]).abs()).collect();
        let k = lejos.len() / 2;
        let tope = (4.0 * 1.48 * *lejos.select_nth_unstable_by(k, f32::total_cmp).1).max(0.003);
        vert.retain(|&i| pl.dist(c.pos[i as usize]).abs() < tope);
        if vert.len() < 50 {
            continue;
        }
        let hoja = Hoja::new(c, &vert, &pl);
        let (lado, lleno) = hoja.rectangulo();
        let (r2, perfil) = (curvatura(c, &vert, &pl), hoja.perfil(c, &vert, &pl));
        if lado < LADO_ONDAS || lleno < MIN_LLENO || pl.rms > MAX_RMS || hoja.macizo() < 0.45 || r2 > 0.5 || perfil > 0.5 || hoja.suave(c, &vert, &pl) > MAX_SUAVE {
            continue;
        }
        let mut cuenta: rustc_hash::FxHashMap<u32, usize> = rustc_hash::FxHashMap::default();
        vert.iter().filter(|&&i| zona[i as usize] != NADA).for_each(|&i| *cuenta.entry(zona[i as usize]).or_default() += 1);
        if cuenta.values().any(|&n| 10 * n > 6 * vert.len()) {
            continue;
        }
        // En un cristal, también los picos que quedaron fuera por poco: si no, asoman a través del plano.
        if pl.rms > 0.002 {
            vert = (0..c.pos.len() as u32).into_par_iter().filter(|&i| {
                let k = i as usize;
                !tomado[k] && c.area[k] > 0.0 && pl.dist(c.pos[k]).abs() < TOL_ONDAS && c.nor[k].dot(pl.normal) > 0.0 && hoja.contiene(c.pos[k])
            }).collect();
        }
        for &i in &vert {
            zona[i as usize] = planos.len() as u32;
            tomado[i as usize] = true;
        }
        planos.push(pl);
        hojas.push((pl, hoja, vert, planos.len() as u32 - 1));
    }
    // Entre las dos caras de una pantalla fina quedan restos de las ondas que no se ven desde fuera: láminas sueltas y las paredes
    // de los túneles que van de una cara a la otra.
    let mut sobra = vec![false; mesh.indices.len() / 3];
    for k in 0..hojas.len() {
        for l in k + 1..hojas.len() {
            let (x, y) = hojas.split_at_mut(l);
            let ((p, a, _, zp), (q, b, _, zq)) = (&mut x[k], &mut y[0]);
            let grueso = p.d + q.d; // caras opuestas: separación entre ellas
            if p.normal.dot(q.normal) > -0.97 || !(0.0..0.04).contains(&grueso) {
                continue;
            }
            for (t, sobra) in mesh.indices.chunks_exact(3).zip(&mut sobra) {
                let lado = |z: u32| t.iter().any(|&i| zona[i as usize] == z);
                let v = |i: u32| c.pos[i as usize];
                let tunel = lado(*zp) && lado(*zq) && t.iter().all(|&i| a.interior(v(i)) && b.interior(v(i)));
                let lamina = t.iter().any(|&i| !tomado[i as usize] && p.dist(v(i)) < 0.0 && q.dist(v(i)) < 0.0 && a.contiene(v(i)) && b.contiene(v(i)));
                if tunel || lamina {
                    *sobra = true;
                    t.iter().for_each(|&i| {
                        a.vacia(v(i));
                        b.vacia(v(i));
                    });
                }
            }
        }
    }
    // Agujeros en un cristal: ahí el LiDAR falla. En un plano limpio (una reja, un marco) son huecos de verdad.
    for (pl, hoja, vert, _) in hojas.iter().filter(|h| h.0.rms > 0.002 && h.1.macizo() < 0.998) {
        hoja.parche(c, mesh, vert, pl, &mut parches);
    }
    (parches, sobra)
}

/// Plano robusto de unos vértices elegidos por otro (p. ej. los de una pantalla reconocida en las fotos).
#[allow(dead_code)]
pub(crate) struct Ajuste {
    /// `rms`: de los vértices de `dentro`.
    pub plano: Plano,
    /// Los que caen a menos de la tolerancia.
    pub dentro: Vec<u32>,
    /// La forma es curva de verdad, no un plano con ruido: no aplanar.
    pub curvo: bool,
}

/// Uno por grupo de vértices con su tolerancia (m). `None` si no hay al menos 12 vértices que compartan un plano.
#[allow(dead_code)] // lo usa elementos.rs, en otra rama
pub(crate) fn ajustar(mesh: &Mesh, grupos: &[(&[u32], f32)]) -> Vec<Option<Ajuste>> {
    let pos: Vec<Vec3> = mesh.positions.iter().map(|p| Vec3::from(*p)).collect();
    let c = contexto(mesh, &pos, ParamsPlanos::default());
    grupos.par_iter().map(|(vert, tol)| {
        // De la tolerancia triple a la pedida, reajustando con lo que queda dentro. Se parte de la normal media.
        let hacia = vert.iter().map(|&i| c.nor[i as usize] * c.area[i as usize]).sum::<Vec3>().try_normalize()?;
        let mut dentro: Vec<u32> = vert.iter().copied().filter(|&i| c.nor[i as usize].dot(hacia) > 0.3).collect();
        let mut plano = None;
        for k in [3.0f32, 2.0, 1.5, 1.0, 1.0, 1.0] {
            if dentro.len() < 12 {
                return None;
            }
            let mut mom = Momentos::new(pos[dentro[0] as usize]);
            dentro.iter().for_each(|&i| mom.mas(pos[i as usize], c.area[i as usize]));
            let p = mom.plano(hacia).0;
            dentro = vert.iter().copied().filter(|&i| p.dist(pos[i as usize]).abs() < k * tol && c.nor[i as usize].dot(p.normal) > 0.3).collect();
            plano = Some(p);
        }
        let plano = plano.filter(|_| dentro.len() >= 12)?;
        let (gira, ritmo) = giro(&c, &dentro, &plano);
        let curvo = curvatura(&c, &dentro, &plano) > MAX_CURVA || gira > MAX_GIRO * c.angulo && ritmo > 0.35;
        Some(Ajuste { plano, dentro, curvo })
    }).collect()
}

/// La zona vista de frente, en casillas de ~1 cm, con los agujeros de hasta 5 cm cerrados.
struct Hoja {
    u: Vec3,
    v: Vec3,
    paso: f32,
    esquina: glam::IVec2,
    ancho: i32,
    alto: i32,
    llena: Vec<bool>,
    cerrada: Vec<bool>,
}

impl Hoja {
    fn new(c: &Contexto, vert: &[u32], pl: &Plano) -> Self {
        let (u, v) = pl.normal.any_orthonormal_pair();
        let paso = (1.6 * c.arista).max(0.008);
        let q: Vec<glam::IVec2> = vert.iter().map(|&i| (Vec2::new(c.pos[i as usize].dot(u), c.pos[i as usize].dot(v)) / paso).floor().as_ivec2()).collect();
        let r = (0.025 / paso).round() as i32;
        let (lo, hi) = q.iter().fold((glam::IVec2::MAX, glam::IVec2::MIN), |(l, h), p| (l.min(*p), h.max(*p)));
        let (esquina, t) = (lo - r - 1, hi - lo + 2 * r + 3);
        let mut llena = vec![false; (t.x * t.y) as usize];
        q.iter().for_each(|p| llena[((p.y - esquina.y) * t.x + p.x - esquina.x) as usize] = true);
        // Dilatar y encoger, por filas y por columnas.
        let pasa = |m: &[bool], valor: bool| {
            let mut m = m.to_vec();
            for (dx, dy) in [(1, 0), (0, 1)] {
                let antes = m.clone();
                for y in 0..t.y {
                    for x in 0..t.x {
                        let hay = (-r..=r).any(|k| {
                            let (a, b) = (x + k * dx, y + k * dy);
                            a >= 0 && b >= 0 && a < t.x && b < t.y && antes[(b * t.x + a) as usize] == valor
                        });
                        if hay {
                            m[(y * t.x + x) as usize] = valor;
                        }
                    }
                }
            }
            m
        };
        let cerrada = pasa(&pasa(&llena, true), false);
        Self { u, v, paso, esquina, ancho: t.x, alto: t.y, llena, cerrada }
    }

    fn casilla(&self, p: Vec3) -> glam::IVec2 {
        (Vec2::new(p.dot(self.u), p.dot(self.v)) / self.paso).floor().as_ivec2() - self.esquina
    }

    fn contiene(&self, p: Vec3) -> bool {
        let q = self.casilla(p);
        q.x >= 0 && q.y >= 0 && q.x < self.ancho && q.y < self.alto && self.cerrada[(q.y * self.ancho + q.x) as usize]
    }

    /// Dentro de la hoja y a 2 cm de su contorno: el canto del aparato no se toca.
    fn interior(&self, p: Vec3) -> bool {
        let e = 0.02;
        [(e, 0.0), (-e, 0.0), (0.0, e), (0.0, -e)].iter().all(|(x, y)| self.contiene(p + self.u * *x + self.v * *y))
    }

    fn vacia(&mut self, p: Vec3) {
        if self.contiene(p) {
            let q = self.casilla(p);
            self.llena[(q.y * self.ancho + q.x) as usize] = false;
        }
    }

    /// Qué parte de la separación al plano depende solo de una dirección (la que más). Mucho en un cilindro o en el faldón entre
    /// dos caras; poco en unas ondas.
    fn perfil(&self, c: &Contexto, vert: &[u32], pl: &Plano) -> f32 {
        let q: Vec<(Vec2, f32)> = vert.iter().map(|&i| {
            let p = c.pos[i as usize];
            (Vec2::new(p.dot(self.u), p.dot(self.v)), pl.dist(p))
        }).collect();
        let total: f32 = q.iter().map(|x| x.1 * x.1).sum::<f32>().max(1e-12);
        (0..18).map(|k| {
            let e = Vec2::from_angle((k as f32 * 10.0).to_radians());
            let mut bandas: rustc_hash::FxHashMap<i32, (f32, f32)> = rustc_hash::FxHashMap::default();
            for (p, d) in &q {
                let b = bandas.entry((p.dot(e) / 0.012).floor() as i32).or_default();
                *b = (b.0 + d, b.1 + 1.0);
            }
            bandas.values().map(|(d, n)| d * d / n).sum::<f32>() / total
        }).fold(0.0, f32::max)
    }

    /// Qué parte de la separación al plano explica una forma suave (polinomio de grado 4, menos lo que explicaría en puro ruido).
    /// Casi toda en el lomo de una figura; poca en unas ondas de menos de medio lado.
    fn suave(&self, c: &Contexto, vert: &[u32], pl: &Plano) -> f32 {
        const T: usize = 15;
        let centro = Vec2::new(self.ancho as f32, self.alto as f32) * 0.5;
        let escala = 2.0 / self.ancho.max(self.alto) as f32;
        let (mut a, mut b, mut total) = ([[0f64; T]; T], [0f64; T], 0f64);
        for &i in vert {
            let p = c.pos[i as usize];
            let q = ((Vec2::new(p.dot(self.u), p.dot(self.v)) / self.paso - self.esquina.as_vec2()) - centro) * escala;
            let (x, y, z, w) = (q.x as f64, q.y as f64, pl.dist(p) as f64, c.area[i as usize] as f64);
            let mut f = [0f64; T];
            let mut n = 0;
            for g in 0..5 {
                for k in 0..=g {
                    f[n] = x.powi(g - k) * y.powi(k);
                    n += 1;
                }
            }
            for r in 0..T {
                for k in 0..T {
                    a[r][k] += w * f[r] * f[k];
                }
                b[r] += w * f[r] * z;
            }
            total += w * z * z;
        }
        // Gauss con un poco de amortiguación: en una hoja alargada los términos se parecen entre sí.
        let rhs = b;
        for i in 0..T {
            a[i][i] *= 1.0 + 1e-6;
        }
        for i in 0..T {
            if a[i][i].abs() < 1e-18 {
                return 1.0;
            }
            for r in (0..T).filter(|r| *r != i) {
                let k = a[r][i] / a[i][i];
                for j in i..T {
                    a[r][j] -= k * a[i][j];
                }
                b[r] -= k * b[i];
            }
        }
        ((0..T).map(|i| b[i] / a[i][i] * rhs[i]).sum::<f64>() / total.max(1e-30)).clamp(0.0, 1.0) as f32
    }

    /// Qué parte de la hoja cerrada tenía superficie.
    fn macizo(&self) -> f32 {
        self.llena.iter().filter(|x| **x).count() as f32 / self.cerrada.iter().filter(|x| **x).count().max(1) as f32
    }

    /// Lado menor del rectángulo que mejor la encierra (sin contar el 1 % de cada extremo) y qué parte de él llena.
    fn rectangulo(&self) -> (f32, f32) {
        let total = self.cerrada.iter().filter(|x| **x).count();
        let q: Vec<Vec2> = (0..self.cerrada.len()).filter(|&i| self.cerrada[i]).step_by((total / 3000).max(1)).map(|i| Vec2::new((i as i32 % self.ancho) as f32, (i as i32 / self.ancho) as f32)).collect();
        if q.len() < 4 {
            return (0.0, 0.0);
        }
        (0..30).map(|k| {
            let e = Vec2::from_angle((k as f32 * 3.0).to_radians());
            let ancho = |d: Vec2| {
                let mut x: Vec<f32> = q.iter().map(|p| p.dot(d)).collect();
                x.sort_unstable_by(f32::total_cmp);
                x[x.len() - 1 - x.len() / 100] - x[x.len() / 100] + 1.0
            };
            let (a, b) = (ancho(e), ancho(e.perp()));
            (a.min(b) * self.paso, total as f32 / (a * b))
        }).max_by(|a, b| a.1.total_cmp(&b.1)).unwrap()
    }

    /// Superficie que tapa los agujeros, en el plano. Se monta una casilla sobre lo que hay para que no quede rendija.
    fn parche(&self, c: &Contexto, mesh: &Mesh, vert: &[u32], pl: &Plano, out: &mut Mesh) {
        let en = |x: i32, y: i32| (y * self.ancho + x) as usize;
        let falta = |x: i32, y: i32| self.cerrada[en(x, y)] && !self.llena[en(x, y)];
        // Color: el del vértice más cercano de la zona, extendido casilla a casilla.
        let mut color: Vec<Option<[u8; 3]>> = vec![None; self.llena.len()];
        let mut cola = VecDeque::new();
        for &i in vert {
            let p = (Vec2::new(c.pos[i as usize].dot(self.u), c.pos[i as usize].dot(self.v)) / self.paso).floor().as_ivec2() - self.esquina;
            if color[en(p.x, p.y)].is_none() {
                color[en(p.x, p.y)] = Some(mesh.colors[i as usize]);
                cola.push_back((p.x, p.y));
            }
        }
        while let Some((x, y)) = cola.pop_front() {
            for (a, b) in [(x + 1, y), (x - 1, y), (x, y + 1), (x, y - 1)] {
                if a >= 0 && b >= 0 && a < self.ancho && b < self.alto && color[en(a, b)].is_none() {
                    color[en(a, b)] = color[en(x, y)];
                    cola.push_back((a, b));
                }
            }
        }
        let mut id: rustc_hash::FxHashMap<(i32, i32), u32> = rustc_hash::FxHashMap::default();
        for y in 1..self.alto - 1 {
            for x in 1..self.ancho - 1 {
                let cerca = (-1..=1).any(|a| (-1..=1).any(|b| falta(x + a, y + b)));
                if !self.cerrada[en(x, y)] || !cerca {
                    continue;
                }
                let e = [(x, y), (x + 1, y), (x + 1, y + 1), (x, y + 1)].map(|(a, b)| *id.entry((a, b)).or_insert_with(|| {
                    let q = Vec2::new((a + self.esquina.x) as f32, (b + self.esquina.y) as f32) * self.paso;
                    out.positions.push((self.u * q.x + self.v * q.y + pl.normal * pl.d).to_array());
                    out.colors.push(color[en(x, y)].unwrap_or([128; 3]));
                    out.positions.len() as u32 - 1
                }));
                // u × v mira hacia la normal o en contra, según el par.
                let t = if self.u.cross(self.v).dot(pl.normal) > 0.0 { [e[0], e[1], e[2], e[0], e[2], e[3]] } else { [e[0], e[2], e[1], e[0], e[3], e[2]] };
                out.indices.extend(t);
            }
        }
    }
}

/// Como `aplanar`, para objetos sueltos: aguanta las ondas del LiDAR en pantallas y cristales, y deja como está lo que sobresale
/// de un plano más que su propio ruido (un cable sobre la mesa) y lo curvo.
pub fn aplanar_objeto(mesh: &mut Mesh, params: ParamsPlanos) -> Vec<Plano> {
    let pos: Vec<Vec3> = mesh.positions.iter().map(|p| Vec3::from(*p)).collect();
    if mesh.indices.is_empty() {
        return Vec::new();
    }
    let c = contexto(mesh, &pos, params);
    let (mut planos, mut zona) = detectar_en(&c);
    // El ruido de cada plano, por la mediana, para que no lo suba lo que tiene encima.
    let mut lejos: Vec<Vec<f32>> = vec![Vec::new(); planos.len()];
    for (p, z) in pos.iter().zip(&zona).filter(|x| *x.1 != NADA) {
        lejos[*z as usize].push(planos[*z as usize].dist(*p).abs());
    }
    let tope: Vec<f32> = lejos.into_iter().map(|mut l| {
        let m = l.len() / 2;
        if l.is_empty() { 0.0 } else { (3.0 * 1.48 * *l.select_nth_unstable_by(m, f32::total_cmp).1).max(0.0015) }
    }).collect();
    for (p, z) in pos.iter().zip(&mut zona) {
        if *z != NADA && planos[*z as usize].dist(*p).abs() > tope[*z as usize] {
            *z = NADA;
        }
    }
    let mut suyos: Vec<Vec<u32>> = vec![Vec::new(); planos.len()];
    zona.iter().enumerate().filter(|x| *x.1 != NADA).for_each(|(i, z)| suyos[*z as usize].push(i as u32));
    let vale: Vec<bool> = suyos.par_iter().zip(&planos).map(|(v, p)| {
        if v.len() < 12 {
            return false;
        }
        let (lado, lleno) = Hoja::new(&c, v, p).rectangulo();
        lado > LADO_LIBRE || lleno > 0.85
    }).collect();
    zona.iter_mut().filter(|z| **z != NADA && !vale[**z as usize]).for_each(|z| *z = NADA);
    let ondas = planos.len();
    let (parches, sobra) = detectar_ondas(&c, mesh, &mut planos, &mut zona);
    if sobra.contains(&true) {
        mesh.indices = mesh.indices.chunks_exact(3).zip(&sobra).filter(|x| !x.1).flat_map(|x| x.0).copied().collect();
    }
    let planos = aplicar(mesh, &c, planos, zona, ondas, &tope);
    if !parches.indices.is_empty() {
        let base = mesh.positions.len() as u32;
        mesh.positions.extend(parches.positions);
        mesh.colors.extend(parches.colors);
        mesh.indices.extend(parches.indices.iter().map(|i| i + base));
        mesh.recompute_normals();
    }
    planos
}

/// `aplanar_objeto` sobre una copia. Igual que `esc_mesh_aplanar`, para el modo objeto.
///
/// # Safety
/// `m` válido; `planos` NULL o válido.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_mesh_aplanar_objeto(m: *const crate::ffi::EscMesh, params: ParamsPlanos, planos: *mut u32) -> *mut crate::ffi::EscMesh {
    let Some(mut mesh) = (unsafe { leer(m) }) else { return std::ptr::null_mut() };
    let n = aplanar_objeto(&mut mesh, params).len();
    if let Some(p) = unsafe { planos.as_mut() } {
        *p = n as u32;
    }
    entregar(&mesh)
}

/// Copia de la malla con las zonas planas aplanadas y los cantos entre ellas afilados. `planos` (puede ser NULL) recibe
/// cuántas se encontraron. Se libera con `esc_mesh_free`.
///
/// # Safety
/// `m` válido; `planos` NULL o válido.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_mesh_aplanar(m: *const crate::ffi::EscMesh, params: ParamsPlanos, planos: *mut u32) -> *mut crate::ffi::EscMesh {
    let Some(mut mesh) = (unsafe { leer(m) }) else { return std::ptr::null_mut() };
    let n = aplanar(&mut mesh, params).len();
    if let Some(p) = unsafe { planos.as_mut() } {
        *p = n as u32;
    }
    entregar(&mesh)
}

/// # Safety
/// `m` nulo o válido.
pub(crate) unsafe fn leer(m: *const crate::ffi::EscMesh) -> Option<Mesh> {
    use crate::ffi::*;
    let (v, t) = unsafe { (esc_mesh_vertex_count(m) as usize, esc_mesh_triangle_count(m) as usize) };
    if v == 0 || t == 0 {
        return None;
    }
    unsafe {
        Some(Mesh {
            positions: std::slice::from_raw_parts(esc_mesh_positions(m).cast::<[f32; 3]>(), v).to_vec(),
            normals: Vec::new(),
            colors: std::slice::from_raw_parts(esc_mesh_colors(m).cast::<[u8; 3]>(), v).to_vec(),
            indices: std::slice::from_raw_parts(esc_mesh_indices(m), t * 3).to_vec(),
        })
    }
}

pub(crate) fn entregar(m: &Mesh) -> *mut crate::ffi::EscMesh {
    // Sin color, gris: se leen tres bytes por vértice, los haya o no.
    let gris = if m.colors.len() == m.positions.len() { vec![] } else { vec![[180u8; 3]; m.positions.len()] };
    let colores = if gris.is_empty() { &m.colors } else { &gris };
    unsafe { crate::ffi::esc_mesh_new(m.positions.as_ptr().cast(), colores.as_ptr().cast(), m.vertex_count() as u32, m.indices.as_ptr(), m.triangle_count() as u32) }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Rejilla de 32×20 cm a 5 mm con ondas de 8 mm, como un cristal con brillo; `radio`: curvada además.
    fn pantalla(radio: Option<f32>) -> Mesh {
        let (nx, ny) = (65u32, 41u32);
        let mut m = Mesh::default();
        for i in 0..nx * ny {
            let (x, y) = ((i % nx) as f32 * 0.005 - 0.16, (i / nx) as f32 * 0.005 - 0.1);
            let onda = 0.005 * ((x * 75.0).sin() * (y * 95.0).cos() + 0.6 * (x * 60.0 + y * 40.0).sin());
            m.positions.push([x, y, onda * 0.8 + radio.map_or(0.0, |r| r - (r * r - x * x).sqrt())]);
            m.colors.push([90; 3]);
        }
        for i in (0..nx * (ny - 1)).filter(|i| i % nx != nx - 1) {
            m.indices.extend([i, i + 1, i + nx, i + 1, i + nx + 1, i + nx]);
        }
        m.recompute_normals();
        m
    }

    /// Separación RMS (mm) de la malla a su mejor plano.
    fn ondula(m: &Mesh) -> f32 {
        let mut mom = Momentos::new(Vec3::ZERO);
        m.indices.iter().for_each(|&i| mom.mas(m.positions[i as usize].into(), 1.0));
        mom.plano(Vec3::Z).0.rms * 1000.0
    }

    /// Una pared de 1,6 × 1,2 m que ondula 9 mm, con un enchufe de 8 mm: el aplanado no deja cortes que no estaban, y el enchufe sigue ahí.
    #[test]
    fn aplanar_no_deja_escalones_y_respeta_el_enchufe() {
        let (nx, ny) = (161usize, 121usize);
        let mut m = Mesh::default();
        let enchufe = |x: f32, y: f32| (x - 0.8).abs().max((y - 0.6).abs());
        for j in 0..ny { for i in 0..nx {
            let (x, y) = (i as f32 * 0.01, j as f32 * 0.01);
            let relieve = 0.008 * ((0.05 - enchufe(x, y)) / 0.015 + 0.5).clamp(0.0, 1.0);
            m.positions.push([x, y, 0.009 * (x * 5.0).sin() * (y * 4.0 + 0.5).cos() + relieve]);
            m.colors.push([180; 3]);
        } }
        for j in 0..ny - 1 { for i in 0..nx - 1 { let a = (j * nx + i) as u32; let b = a + nx as u32; m.indices.extend([a, a + 1, b, a + 1, b + 1, b]) } }
        m.recompute_normals();
        let antes = m.clone();
        let planos = aplanar(&mut m, ParamsPlanos { tolerancia: 0.006, ..Default::default() });
        assert!(!planos.is_empty());
        let z = |m: &Mesh, x: f32, y: f32| m.positions[(y * 100.0).round() as usize * nx + (x * 100.0).round() as usize][2];
        // Fuera del enchufe, entre un vértice y el siguiente no hay más de 3,5 mm; sin repartir eran 6,7.
        let peor = m.indices.chunks_exact(3).filter(|t| t.iter().all(|&i| { let p = m.positions[i as usize]; enchufe(p[0], p[1]) > 0.08 }))
            .map(|t| { let h = [0, 1, 2].map(|k| m.positions[t[k] as usize][2]); h[0].max(h[1]).max(h[2]) - h[0].min(h[1]).min(h[2]) }).fold(0.0, f32::max);
        assert!(peor < 0.0035, "salto de {:.1} mm", peor * 1000.0);
        let sale = |m: &Mesh| z(m, 0.8, 0.6) - 0.25 * (z(m, 0.71, 0.6) + z(m, 0.89, 0.6) + z(m, 0.8, 0.51) + z(m, 0.8, 0.69));
        // Con esta pared, el aplanado solo ya lo cambia en 2,4 mm. Aquí importa que no se borre.
        assert!((0.0065..0.012).contains(&sale(&m)), "{} {}", sale(&m), sale(&antes));
    }

    #[test]
    fn una_pantalla_ondulada_queda_plana_y_sin_agujeros() {
        let mut m = pantalla(None);
        // Agujeros de 3 cm, como los que deja el LiDAR.
        let fuera = |p: [f32; 3]| [(-0.08, 0.03), (0.02, -0.04), (0.09, 0.02)].iter().any(|(x, y)| (p[0] - x).hypot(p[1] - y) < 0.015);
        m.indices = m.indices.chunks_exact(3).filter(|t| !t.iter().any(|&i| fuera(m.positions[i as usize]))).flatten().copied().collect();
        m.recompute_normals();
        assert!(ondula(&m) > 2.0);
        assert_eq!(aplanar_objeto(&mut m, ParamsPlanos::default()).len(), 1);
        assert!(ondula(&m) < 0.05, "{}", ondula(&m));
        for (x, y) in [(-0.08f32, 0.03f32), (0.02, -0.04), (0.09, 0.02)] {
            assert!(m.indices.iter().any(|&i| (m.positions[i as usize][0] - x).hypot(m.positions[i as usize][1] - y) < 0.009), "sigue el agujero");
        }
        // Todo mira hacia el mismo lado.
        assert!(m.indices.chunks_exact(3).all(|t| {
            let [a, b, c] = [t[0], t[1], t[2]].map(|i| Vec3::from(m.positions[i as usize]));
            (b - a).cross(c - a).z > -1e-9
        }));
    }

    #[test]
    fn un_cable_sobre_la_mesa_no_se_aplasta() {
        // Mesa de 60×40 cm con 0,3 mm de ruido y un cable de 5 mm de alto de lado a lado.
        let (nx, ny) = (241u32, 161u32);
        let mut m = Mesh::default();
        for i in 0..nx * ny {
            let (x, y) = ((i % nx) as f32 * 0.0025, (i / nx) as f32 * 0.0025);
            let d = (y - 0.2 - 0.03 * (x * 12.0).sin()) / 0.004;
            m.positions.push([x, y, 0.0003 * (x * 900.0).sin() * (y * 1100.0).cos() + 0.005 * (-d * d).exp()]);
            m.colors.push([90; 3]);
        }
        for i in (0..nx * (ny - 1)).filter(|i| i % nx != nx - 1) {
            m.indices.extend([i, i + 1, i + nx, i + 1, i + nx + 1, i + nx]);
        }
        m.recompute_normals();
        let altos = |m: &Mesh| m.positions.iter().filter(|p| p[2] > 0.003).count();
        let antes = altos(&m);
        assert!(!aplanar_objeto(&mut m, ParamsPlanos::default()).is_empty());
        assert!(altos(&m) * 10 > antes * 9, "{} de {antes}", altos(&m));
    }

    #[test]
    fn un_monitor_curvo_sigue_curvo() {
        // Radio de 1 m y solo 2 mm de ruido: la flecha en 32 cm es de 13 mm.
        let mut m = pantalla(Some(1.0));
        let antes = ondula(&m);
        aplanar_objeto(&mut m, ParamsPlanos::default());
        assert!(ondula(&m) > 0.6 * antes, "{} de {antes}", ondula(&m));
    }

    #[test]
    fn ajusta_un_grupo_y_reconoce_lo_curvo() {
        for (radio, curvo) in [(None, false), (Some(0.4), true)] {
            let m = pantalla(radio);
            let todos: Vec<u32> = (0..m.positions.len() as u32).collect();
            let r = ajustar(&m, &[(&todos, 0.014), (&todos[..5], 0.014)]);
            let a = r[0].as_ref().unwrap();
            assert_eq!(a.curvo, curvo);
            assert!(a.plano.normal.z.abs() > 0.998 && r[1].is_none());
        }
    }
}
