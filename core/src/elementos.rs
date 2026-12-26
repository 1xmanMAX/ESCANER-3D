//! Corregir sabiendo qué es cada cosa: las máscaras con clase de las fotos (ml/elementos) dicen qué vértices son de cada objeto, y
//! cada tipo se corrige según la forma que suele tener. Una pantalla es un rectángulo plano; un libro o una tableta, una caja fina
//! apoyada en su mesa; una taza, una superficie de revolución.
//!
//! La clase solo propone. Decide la medida: si lo que se aparta de esa forma no es ruido sino forma (un monitor curvo, un vaso
//! cuadrado), no se toca, y donde no hay vértices no se inventa nada.

use crate::acabado::Vista;
use crate::atlas::rasteriza;
use crate::camera::Intrinsics;
use crate::mesh::Mesh;
use crate::planos::{ajustar, Ajuste, Plano};
use glam::{Mat4, Vec2, Vec3};
use rayon::prelude::*;
use rustc_hash::FxHashMap;

/// Qué forma se espera de una clase.
#[repr(u32)]
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Tipo {
    /// No se corrige.
    Nada = 0,
    Pantalla = 1,
    /// Dos tableros.
    Portatil = 2,
    /// Caja fina tumbada: libro, tableta, móvil.
    Fino = 3,
    Revolucion = 4,
}

/// Clases de COCO, de 1 a 90.
pub fn tipo(clase: u32) -> Tipo {
    match clase {
        72 => Tipo::Pantalla,
        73 => Tipo::Portatil,
        77 | 84 => Tipo::Fino,
        44 | 46 | 47 | 51 | 86 => Tipo::Revolucion,
        _ => Tipo::Nada,
    }
}

#[repr(u32)]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Estado {
    /// Su tipo no se corrige.
    SinRegla = 0,
    Corregido = 1,
    /// Las medidas dicen que tiene otra forma.
    OtraForma = 2,
    /// No hay bastantes medidas para decidir.
    PocosDatos = 3,
    /// Es casi plano, pero las máscaras de las fotos no dibujan sobre él un rectángulo: no parece una pantalla ni una tapa.
    Dudoso = 4,
}

#[derive(Clone, Debug)]
pub struct Elemento {
    pub clase: u32,
    /// Parte de los votos que se lleva la clase (0–1).
    pub nota: f32,
    pub fotos: u32,
    pub vertices: Vec<u32>,
    pub estado: Estado,
    /// Movimiento medio de lo corregido (m).
    pub movido: f32,
    /// Alto sobre su mesa (Fino) o radio medio (Revolucion), en metros; 0 = no aplica.
    pub medida: f32,
    /// Superficie añadida para cerrar huecos de una pantalla o una tapa (m²).
    pub relleno: f32,
    detectados: Vec<usize>,
}

/// Una cara completa de pantalla o tapa que sustituye a los trozos que había.
struct Cara {
    caja: Rectangulo,
    n: Vec3,
    /// Parte del rectángulo sin superficie antes.
    hueco: f32,
    /// De pie y casi toda medida: se quita todo lo que tape o arrugue el cristal, no solo lo que mira como él.
    limpia: bool,
}

/// Foto dada de alta: cámara a 504 px de ancho y profundidad de la malla.
struct Camara {
    m: Mat4,
    ojo: Vec3,
    k: Intrinsics,
    h: usize,
    z: Vec<f32>,
}

const ANCHO: usize = 504;

struct Detectado {
    foto: usize,
    clase: u32,
    nota: f32,
    dentro: Vec<u32>,
    logits: Vec<f32>,
    w: usize,
    h: usize,
}

pub struct Elementos {
    malla: Mesh,
    pos: Vec<Vec3>,
    nor: Vec<Vec3>,
    vecinos: Vec<Vec<u32>>,
    arista: f32,
    /// Por foto: vértices que ve y dónde caen (0–1 en cada eje).
    vistas: Vec<Vec<(u32, Vec2)>>,
    camaras: Vec<Camara>,
    nombres: FxHashMap<String, usize>,
    /// Carpeta de las fotos, para comprobar con ellas el relieve. `None` = no se comprueba.
    pub dataset: Option<std::path::PathBuf>,
    detectados: Vec<Detectado>,
    pub elementos: Vec<Elemento>,
    /// Pantallas y tapas que `corrige` ha dejado planas, para ponerlas en otra malla (`caras_lidar`).
    pub caras: Vec<crate::caras_lidar::CaraPlana>,
}

impl Elementos {
    pub fn nuevo(mut malla: Mesh) -> Self {
        malla.recompute_normals();
        let pos: Vec<Vec3> = malla.positions.iter().map(|p| Vec3::from(*p)).collect();
        let nor = malla.normals.iter().map(|n| Vec3::from(*n)).collect();
        let mut vecinos = vec![Vec::new(); pos.len()];
        let mut largo = 0.0;
        for t in malla.indices.chunks_exact(3) {
            for k in 0..3 {
                let (a, b) = (t[k] as usize, t[(k + 1) % 3]);
                vecinos[a].push(b);
                vecinos[b as usize].push(t[k]);
                largo += pos[a].distance(pos[b as usize]);
            }
        }
        vecinos.par_iter_mut().for_each(|v| {
            v.sort_unstable();
            v.dedup();
        });
        let arista = largo / malla.indices.len().max(1) as f32;
        Self { malla, pos, nor, vecinos, arista, vistas: vec![], camaras: vec![], dataset: None, nombres: FxHashMap::default(), detectados: vec![], elementos: vec![], caras: vec![] }
    }

    /// Da de alta una foto (una vez por nombre) y calcula qué vértices ve.
    pub fn foto(&mut self, nombre: &str, k: Intrinsics, ancho: u32, alto: u32, cam_a_mundo: Mat4) -> usize {
        if let Some(i) = self.nombres.get(nombre) {
            return *i;
        }
        const W: usize = ANCHO;
        let e = W as f32 / ancho as f32;
        let (h, k) = ((alto as f32 * e) as usize, k.scaled(e, e));
        let m = cam_a_mundo.inverse();
        let ojo = cam_a_mundo.w_axis.truncate();
        let cam: Vec<Vec3> = self.pos.par_iter().map(|p| m.transform_point3(*p)).collect();
        let px = |c: Vec3| Vec2::new(k.fx * c.x / c.z + k.cx, k.fy * c.y / c.z + k.cy);
        let mut z = vec![f32::INFINITY; W * h];
        for t in self.malla.indices.chunks_exact(3) {
            let c = [cam[t[0] as usize], cam[t[1] as usize], cam[t[2] as usize]];
            if c.iter().all(|c| c.z > 0.05) {
                rasteriza(c.map(px), W, h, 0.0, |x, y, b| {
                    let d = 1.0 / (b.x / c[0].z + b.y / c[1].z + b.z / c[2].z);
                    z[y * W + x] = z[y * W + x].min(d);
                });
            }
        }
        let holgura = 1.5 * self.arista;
        let ve = (0..self.pos.len())
            .into_par_iter()
            .filter_map(|i| {
                let c = cam[i];
                if c.z <= 0.05 || self.nor[i].dot((ojo - self.pos[i]).normalize()) < 0.1 {
                    return None;
                }
                let q = px(c);
                if q.x < 0.0 || q.y < 0.0 || q.x >= W as f32 || q.y >= h as f32 || c.z > z[q.y as usize * W + q.x as usize] + holgura {
                    return None;
                }
                Some((i as u32, q / Vec2::new(W as f32, h as f32)))
            })
            .collect();
        self.vistas.push(ve);
        self.camaras.push(Camara { m, ojo, k, h, z });
        self.nombres.insert(nombre.to_string(), self.vistas.len() - 1);
        self.vistas.len() - 1
    }

    /// Un objeto visto en una foto. `mascara`: logits (> 0 = objeto) de cualquier tamaño que cubran la foto entera. ¿Cuenta?
    pub fn agrega(&mut self, foto: usize, clase: u32, nota: f32, mascara: &[f32], w: usize, h: usize) -> bool {
        let dentro: Vec<u32> = self.vistas[foto].iter().filter(|(_, q)| lee(mascara, w, h, *q) > 0.0).map(|(i, _)| *i).collect();
        if dentro.len() < 30 {
            return false;
        }
        self.detectados.push(Detectado { foto, clase, nota, dentro, logits: mascara.to_vec(), w, h });
        true
    }

    /// Junta lo visto en todas las fotos en objetos separados.
    pub fn resuelve(&mut self) -> usize {
        struct Grupo {
            /// A favor y en contra, por vértice.
            si: Vec<f32>,
            no: Vec<f32>,
            clases: FxHashMap<u32, f32>,
            fotos: Vec<usize>,
            detectados: Vec<usize>,
        }
        let n = self.pos.len();
        let mut orden: Vec<usize> = (0..self.detectados.len()).collect();
        orden.sort_by(|a, b| self.detectados[*b].nota.total_cmp(&self.detectados[*a].nota));
        let mut grupos: Vec<Grupo> = vec![];
        let mut dentro = vec![false; n];
        for (quien, d) in orden.iter().map(|i| (*i, &self.detectados[*i])) {
            d.dentro.iter().for_each(|i| dentro[*i as usize] = true);
            let ve = &self.vistas[d.foto];
            // Parecido en lo que esta foto ve: así vale que solo enseñe un lado.
            let parecido = |g: &Grupo| {
                let (mut y, mut o) = (0, 0);
                for (i, _) in ve {
                    let a = g.si[*i as usize] > g.no[*i as usize];
                    y += usize::from(a && dentro[*i as usize]);
                    o += usize::from(a || dentro[*i as usize]);
                }
                y as f32 / o.max(1) as f32
            };
            let mejor = grupos.par_iter().enumerate().filter(|(_, g)| !g.fotos.contains(&d.foto)).map(|(i, g)| (i, parecido(g))).max_by(|a, b| a.1.total_cmp(&b.1));
            let i = match mejor {
                Some((i, p)) if p > 0.3 => i,
                _ => {
                    // El mismo objeto con otro nombre en la misma foto: no abre otro grupo.
                    if grupos.iter().any(|g| g.fotos.contains(&d.foto) && parecido(g) > 0.6) {
                        d.dentro.iter().for_each(|i| dentro[*i as usize] = false);
                        continue;
                    }
                    grupos.push(Grupo { si: vec![0.0; n], no: vec![0.0; n], clases: FxHashMap::default(), fotos: vec![], detectados: vec![] });
                    grupos.len() - 1
                }
            };
            let g = &mut grupos[i];
            for (v, _) in ve {
                (if dentro[*v as usize] { &mut g.si } else { &mut g.no })[*v as usize] += d.nota;
            }
            *g.clases.entry(d.clase).or_default() += d.nota;
            g.fotos.push(d.foto);
            g.detectados.push(quien);
            d.dentro.iter().for_each(|i| dentro[*i as usize] = false);
        }
        // El mismo objeto empezado dos veces, desde lados que al principio no se solapaban. Lo pequeño dentro de lo grande no se junta.
        let suyo = |g: &Grupo| -> Vec<bool> { (0..n).map(|i| g.si[i] > g.no[i]).collect() };
        let mut partes: Vec<Vec<bool>> = grupos.par_iter().map(suyo).collect();
        let (mut a, mut b) = (0, 1);
        while a < grupos.len() {
            if b >= grupos.len() {
                (a, b) = (a + 1, a + 2);
                continue;
            }
            let (x, y) = (&partes[a], &partes[b]);
            let (nx, ny) = (x.iter().filter(|v| **v).count(), y.iter().filter(|v| **v).count());
            let ambos = x.iter().zip(y).filter(|(a, b)| **a && **b).count();
            if ambos * 2 > nx.min(ny).max(1) && nx.min(ny) * 3 > nx.max(ny) {
                let g = grupos.swap_remove(b);
                partes.swap_remove(b);
                let h = &mut grupos[a];
                (0..n).for_each(|i| (h.si[i], h.no[i]) = (h.si[i] + g.si[i], h.no[i] + g.no[i]));
                g.clases.iter().for_each(|(c, v)| *h.clases.entry(*c).or_default() += v);
                h.fotos.extend(g.fotos);
                h.detectados.extend(g.detectados);
                h.fotos.sort_unstable();
                h.fotos.dedup();
                partes[a] = suyo(&grupos[a]);
                b = a + 1;
            } else {
                b += 1;
            }
        }
        // Un objeto de verdad se reconoce en buena parte de las fotos que lo ven.
        let veces: Vec<usize> = partes.par_iter().map(|p| {
            let todos = p.iter().filter(|v| **v).count();
            self.vistas.iter().filter(|ve| 2 * ve.iter().filter(|(i, _)| p[*i as usize]).count() > todos).count()
        }).collect();
        let mut k = 0;
        grupos.retain(|g| {
            k += 1;
            4 * g.fotos.len() >= veces[k - 1]
        });
        // Cada vértice, del objeto que más votos tiene; entre uno dentro de otro (el teclado del portátil), del más grande.
        grupos.retain(|g| g.fotos.len() >= 3.min(self.vistas.len()));
        grupos.sort_by_key(|g| std::cmp::Reverse((0..n).filter(|i| g.si[*i] > g.no[*i]).count()));
        let mut de = vec![u32::MAX; n];
        self.elementos.clear();
        for g in &grupos {
            let suyos: Vec<u32> = (0..n as u32).filter(|i| g.si[*i as usize] > g.no[*i as usize]).collect();
            let (clase, votos) = g.clases.iter().max_by(|a, b| a.1.total_cmp(b.1).then(b.0.cmp(a.0))).map(|(c, v)| (*c, *v)).unwrap();
            let libres: Vec<u32> = suyos.iter().copied().filter(|i| de[*i as usize] == u32::MAX).collect();
            // Muebles y fondo no reservan vértices: lo que hay encima es de otro.
            if libres.len() < 60 || (libres.len() as f32) < 0.5 * suyos.len() as f32 || matches!(clase, 62..=67 | 70 | 82) {
                continue;
            }
            let mut v = self.trozo_mayor(&libres);
            v.sort_unstable();
            v.iter().for_each(|i| de[*i as usize] = self.elementos.len() as u32);
            let total: f32 = g.clases.values().sum();
            self.elementos.push(Elemento { clase, nota: votos / total, fotos: g.fotos.len() as u32, vertices: v, estado: Estado::SinRegla, movido: 0.0, medida: 0.0, relleno: 0.0, detectados: g.detectados.clone() });
        }
        self.elementos.len()
    }

    /// El trozo conexo más grande y los que no son motas: una tapa fina sale a trozos.
    fn trozo_mayor(&self, v: &[u32]) -> Vec<u32> {
        let mut queda: FxHashMap<u32, bool> = v.iter().map(|i| (*i, true)).collect();
        let mut trozos: Vec<Vec<u32>> = vec![];
        for s in v {
            if !std::mem::replace(queda.get_mut(s).unwrap(), false) {
                continue;
            }
            let mut t = vec![*s];
            let mut k = 0;
            while k < t.len() {
                for j in &self.vecinos[t[k] as usize] {
                    if let Some(q) = queda.get_mut(j)
                        && std::mem::replace(q, false)
                    {
                        t.push(*j);
                    }
                }
                k += 1;
            }
            trozos.push(t);
        }
        let mayor = trozos.iter().map(Vec::len).max().unwrap_or(0);
        trozos.into_iter().filter(|t| 25 * t.len() >= mayor).flatten().collect()
    }

    /// Malla corregida. La original no cambia; `estado` de cada elemento dice qué se ha hecho.
    pub fn corrige(&mut self) -> Mesh {
        let mut nueva = self.pos.clone();
        self.caras.clear();
        let leidas = std::cell::OnceCell::new();
        let fotos = || leidas.get_or_init(|| self.dataset.as_ref().and_then(|d| crate::acabado::lee_vistas(d).ok()).map(std::rc::Rc::new)).clone();
        let mut elementos = std::mem::take(&mut self.elementos);
        let mut fuera = vec![false; self.malla.indices.len() / 3];
        let mut nuevas: Vec<(Rectangulo, Vec3, [u8; 3])> = vec![];
        let mut planos: Vec<u32> = vec![];
        for e in &mut elementos {
            let mut q: Vec<(u32, Vec3)> = vec![];
            let mut caras: Vec<Cara> = vec![];
            let mut planas = vec![];
            e.relleno = 0.0;
            e.medida = 0.0;
            e.estado = match tipo(e.clase) {
                Tipo::Nada => Estado::SinRegla,
                // Una tableta sale como pantalla, portátil o libro según la foto: si está tumbada y es fina, es una caja fina.
                Tipo::Pantalla | Tipo::Portatil | Tipo::Fino => match self.fino(&e.vertices, &mut q, &mut e.medida) {
                    Estado::Corregido => Estado::Corregido,
                    x if tipo(e.clase) == Tipo::Fino => x,
                    _ => {
                        q.clear();
                        self.tableros(&e.vertices, &e.detectados, &fotos, &mut q, &mut caras, &mut planas)
                    }
                },
                Tipo::Revolucion => self.revolucion(&e.vertices, &mut q, &mut e.medida),
            };
            e.movido = 0.0;
            if e.estado == Estado::Corregido {
                self.caras.extend(planas.iter().map(|(c, n)| crate::caras_lidar::CaraPlana { centro: c.centro.into(), x: c.x.into(), y: c.y.into(), medio: c.medio.into(), n: (*n).into(), clase: e.clase }));
                e.movido = q.iter().map(|(i, p)| p.distance(self.pos[*i as usize])).sum::<f32>() / q.len().max(1) as f32;
                q.iter().for_each(|(i, p)| nueva[*i as usize] = *p);
                if tipo(e.clase) != Tipo::Revolucion {
                    // Un teclado, sí; en una pantalla de pie, los reflejos y la imagen engañan.
                    planos.extend(q.iter().map(|(i, _)| *i).filter(|i| self.nor[*i as usize].y > 0.7));
                }
            }
            for c in caras {
                // Los trozos de esa cara se van; lo demás del objeto se queda.
                let mut suyo = vec![false; self.pos.len()];
                for i in &e.vertices {
                    let p = self.pos[*i as usize];
                    let mira = self.nor[*i as usize].dot(c.n);
                    suyo[*i as usize] = c.caja.contiene(p, 0.015) && mira > 0.0 || c.limpia && c.caja.contiene(p, 0.03) && c.caja.margen(p) > 0.008 && mira > -0.3;
                }
                for (t, f) in self.malla.indices.chunks_exact(3).zip(&mut fuera) {
                    *f |= t.iter().all(|i| suyo[*i as usize]);
                }
                let mut color = [0f32; 3];
                e.vertices.iter().for_each(|i| (0..3).for_each(|k| color[k] += self.malla.colors[*i as usize][k] as f32));
                e.relleno += c.hueco * 4.0 * c.caja.medio.x * c.caja.medio.y;
                nuevas.push((c.caja, c.n, color.map(|x| (x / e.vertices.len() as f32) as u8)));
            }
        }
        self.elementos = elementos;
        let mut m = self.malla.clone();
        m.positions = nueva.iter().map(|p| p.to_array()).collect();
        if !planos.is_empty()
            && let Some(fotos) = fotos()
        {
            crate::acabado::confirma_relieve(&mut m, &fotos, &planos);
        }
        m.indices = m.indices.chunks_exact(3).zip(&fuera).filter(|(_, f)| !**f).flat_map(|(t, _)| t.iter().copied()).collect();
        for (caja, n, color) in nuevas {
            caja.rejilla(&mut m, n, self.arista, color, &self.pos, &self.malla.colors);
        }
        m.recompute_normals();
        m
    }

    /// Hasta dónde llega esa cara según las máscaras de las fotos que la ven de frente, y si hay plano medido a lo ancho y a lo alto
    /// como para completarla. Devuelve si las fotos dibujan un rectángulo, y la cara si además se puede completar.
    ///
    /// Llevadas al plano de una pantalla, las máscaras de todas las fotos dan el mismo rectángulo. Las de algo con volumen, no: cada una lo
    /// proyecta hacia un lado.
    fn completa(&self, detectados: &[usize], medidos: &[Vec3], plano: Plano, n: Vec3, lleno_min: f32) -> (bool, Option<Cara>) {
        const PASO: f32 = 0.005;
        const LADO: usize = 200;
        let c = medidos.iter().sum::<Vec3>() / medidos.len().max(1) as f32;
        let c = c - plano.normal * (plano.normal.dot(c) - plano.d);
        let a = n.any_orthonormal_vector();
        let b = n.cross(a);
        let punto = |i: usize| c + a * (((i % LADO) as f32 + 0.5 - LADO as f32 / 2.0) * PASO) + b * (((i / LADO) as f32 + 0.5 - LADO as f32 / 2.0) * PASO);
        // Cada foto que la mira de cara y no tiene nada delante, un voto.
        let vota: Vec<bool> = (0..LADO * LADO).into_par_iter().map(|i| {
            let p = punto(i);
            let (mut si, mut no) = (0, 0);
            for d in detectados.iter().map(|d| &self.detectados[*d]) {
                let v = &self.camaras[d.foto];
                if (v.ojo - p).normalize().dot(n) < 0.35 {
                    continue;
                }
                let q = v.m.transform_point3(p);
                if q.z < 0.05 {
                    continue;
                }
                let (x, y) = (v.k.fx * q.x / q.z + v.k.cx, v.k.fy * q.y / q.z + v.k.cy);
                if x < 0.0 || y < 0.0 || x >= ANCHO as f32 || y >= v.h as f32 || v.z[y as usize * ANCHO + x as usize] < q.z - 0.025 {
                    continue;
                }
                *(if lee(&d.logits, d.w, d.h, Vec2::new(x / ANCHO as f32, y / v.h as f32)) > 0.0 { &mut si } else { &mut no }) += 1;
            }
            si >= 3 && si * 10 > (si + no) * 6
        }).collect();
        // La mancha que toca lo medido.
        let casilla = |p: Vec3| {
            let (x, y) = ((p - c).dot(a) / PASO + LADO as f32 / 2.0, (p - c).dot(b) / PASO + LADO as f32 / 2.0);
            (x >= 0.0 && y >= 0.0 && x < LADO as f32 && y < LADO as f32).then(|| y as usize * LADO + x as usize)
        };
        let mut mancha = vec![false; LADO * LADO];
        let mut pila: Vec<usize> = medidos.iter().filter_map(|p| casilla(*p)).filter(|i| vota[*i]).collect();
        pila.iter().for_each(|i| mancha[*i] = true);
        while let Some(i) = pila.pop() {
            let (x, y) = (i % LADO, i / LADO);
            for (dx, dy) in [(1i32, 0i32), (-1, 0), (0, 1), (0, -1)] {
                let (x, y) = (x as i32 + dx, y as i32 + dy);
                if (0..LADO as i32).contains(&x) && (0..LADO as i32).contains(&y) {
                    let j = y as usize * LADO + x as usize;
                    if vota[j] && !std::mem::replace(&mut mancha[j], true) {
                        pila.push(j);
                    }
                }
            }
        }
        let p: Vec<Vec3> = (0..LADO * LADO).filter(|i| mancha[*i]).map(punto).collect();
        if p.len() < 100 {
            return (false, None);
        }
        let caja = Rectangulo::nuevo(&p, plano, n);
        let area = 4.0 * caja.medio.x * caja.medio.y;
        // Medido: pantallas y tapas de verdad, de 1,02 a 1,06; una cámara antigua, hasta 0,89.
        if caja.medio.min_element() < 0.04 || (p.len() as f32) * PASO * PASO < 0.96 * area {
            return (false, None);
        }
        // Qué parte tiene superficie, y si cubre el rectángulo a lo ancho y a lo alto.
        const N: usize = 16;
        let mut hay = [false; N * N];
        for q in medidos {
            let d = *q - caja.centro;
            let (x, y) = ((d.dot(caja.x) / caja.medio.x + 1.0) * 0.5 * N as f32, (d.dot(caja.y) / caja.medio.y + 1.0) * 0.5 * N as f32);
            if x >= 0.0 && y >= 0.0 && x < N as f32 && y < N as f32 {
                hay[y as usize * N + x as usize] = true;
            }
        }
        let lleno = hay.iter().filter(|h| **h).count() as f32 / (N * N) as f32;
        let ancho = (0..N).filter(|x| (0..N).any(|y| hay[y * N + x])).count();
        let alto = (0..N).filter(|y| (0..N).any(|x| hay[y * N + x])).count();
        (true, (lleno > lleno_min && 10 * ancho.min(alto) >= 7 * N).then(|| Cara { caja, n, hueco: 1.0 - lleno, limpia: false }))
    }

    /// `planos::ajustar` sobre el trozo de malla de esos grupos: con la malla entera, casi todo el tiempo se iría en lo demás.
    fn ajusta(&self, grupos: &[(&[u32], f32)]) -> Vec<Option<Ajuste>> {
        let mut de: FxHashMap<u32, u32> = FxHashMap::default();
        let mut idx = vec![];
        for i in grupos.iter().flat_map(|g| g.0) {
            de.entry(*i).or_insert_with(|| {
                idx.push(*i);
                idx.len() as u32 - 1
            });
        }
        let mut m = Mesh { positions: idx.iter().map(|i| self.malla.positions[*i as usize]).collect(), colors: vec![[0; 3]; idx.len()], ..Default::default() };
        for t in self.malla.indices.chunks_exact(3) {
            if let (Some(a), Some(b), Some(c)) = (de.get(&t[0]), de.get(&t[1]), de.get(&t[2])) {
                m.indices.extend([*a, *b, *c]);
            }
        }
        let local: Vec<(Vec<u32>, f32)> = grupos.iter().map(|(g, t)| (g.iter().map(|i| de[i]).collect(), *t)).collect();
        let vistas: Vec<(&[u32], f32)> = local.iter().map(|(g, t)| (g.as_slice(), *t)).collect();
        let mut r = ajustar(&m, &vistas);
        r.iter_mut().flatten().for_each(|a| a.dentro.iter_mut().for_each(|i| *i = idx[*i as usize]));
        r
    }

    /// Área de cada vértice: un tercio de sus triángulos.
    fn area(&self, v: &[u32]) -> f32 {
        // Con vértices repartidos por igual basta contarlos: cada uno vale √3/2·arista².
        v.len() as f32 * 0.87 * self.arista * self.arista
    }

    /// Pantallas y tapas: cada cara grande, a su plano, y el contorno recto.
    fn tableros(&self, v: &[u32], detectados: &[usize], fotos: &dyn Fn() -> Option<std::rc::Rc<Vec<Vista>>>, q: &mut Vec<(u32, Vec3)>, caras: &mut Vec<Cara>, planas: &mut Vec<(Rectangulo, Vec3)>) -> Estado {
        const TOL: f32 = 0.014;
        struct Lado {
            n: Vec3,
            plano: Plano,
            caja: Rectangulo,
            dentro: Vec<u32>,
            rectangulo: bool,
            cara: Option<Cara>,
        }
        let puntos = |v: &[u32]| v.iter().map(|i| self.pos[*i as usize]).collect::<Vec<_>>();
        // Lo que hay de esa cara, también a trozos: puede dar para toda si las fotos dicen hasta dónde llega.
        let trozos = |p: &Plano, d: Vec3| -> Vec<Vec3> {
            v.iter().map(|i| (self.pos[*i as usize], self.nor[*i as usize])).filter(|(x, n)| n.dot(d) > 0.2 && (p.normal.dot(*x) - p.d).abs() < TOL).map(|x| x.0).collect()
        };
        let mut quedan: Vec<u32> = v.to_vec();
        let mut lados: Vec<Lado> = vec![];
        let mut otra = false;
        // Detrás de una cara suele haber otra que mira al revés: se prueba aparte, porque en una tapa fina llega deshecha.
        let mut contraria: Option<(Vec3, Plano)> = None;
        for _ in 0..6 {
            if quedan.len() < 60 {
                break;
            }
            let busca = contraria.take();
            let mira = |d: Vec3| -> Vec<u32> {
                quedan.iter().copied().filter(|i| match &busca {
                    Some((d, p)) => self.nor[*i as usize].dot(*d) > 0.3 && (p.normal.dot(self.pos[*i as usize]) - p.d).abs() < 0.035,
                    None => self.nor[*i as usize].dot(d) > 0.6,
                }).collect()
            };
            let mut d = match &busca {
                Some((d, _)) => *d,
                None => {
                    // La dirección hacia la que mira más superficie, contando con que ondula.
                    let dirs: Vec<Vec3> = (0..200).map(|i| {
                        let y = 1.0 - (i as f32 + 0.5) / 100.0;
                        let a = i as f32 * 2.399_963;
                        Vec3::new((1.0 - y * y).sqrt() * a.cos(), y, (1.0 - y * y).sqrt() * a.sin())
                    }).collect();
                    let cuenta = |d: &Vec3| quedan.iter().step_by((quedan.len() / 3000).max(1)).map(|i| (self.nor[*i as usize].dot(*d) - 0.7).max(0.0)).sum::<f32>();
                    let Some(m) = dirs.par_iter().map(|d| (cuenta(d), *d)).max_by(|a, b| a.0.total_cmp(&b.0)).filter(|x| x.0 > 0.0) else { break };
                    m.1
                }
            };
            let mut a = None;
            for _ in 0..2 {
                let g = mira(d);
                a = self.ajusta(&[(&g, TOL)]).pop().flatten();
                let Some(x) = &a else { break };
                d = if x.plano.normal.dot(d) < 0.0 { -x.plano.normal } else { x.plano.normal };
            }
            let Some(mut a) = a.filter(|a| self.area(&a.dentro) >= 0.006) else {
                if busca.is_some() { continue } else { break }
            };
            let mut caja = Rectangulo::nuevo(&puntos(&a.dentro), a.plano, d).sin_apendices(&puntos(&a.dentro));
            // Junto al borde la malla hace rampa hacia lo de al lado, y una placa con rampas parece abombada: se juzga por dentro.
            let interior: Vec<u32> = a.dentro.iter().copied().filter(|i| caja.margen(self.pos[*i as usize]) > 0.012).collect();
            if caja.medio.min_element() > 0.03
                && let Some(b) = self.ajusta(&[(&interior, TOL)]).pop().flatten()
            {
                (a.plano, a.curvo) = (b.plano, b.curvo);
                caja = Rectangulo::nuevo(&puntos(&a.dentro), a.plano, d).sin_apendices(&puntos(&a.dentro));
            }
            let lleno = self.area(&a.dentro) / (4.0 * caja.medio.x * caja.medio.y).max(1e-6);
            if a.curvo {
                otra = true;
            } else {
                let (rectangulo, cara) = self.completa(detectados, &trozos(&a.plano, d), a.plano, d, 0.25);
                if let Some(c) = &cara {
                    caja = c.caja;
                }
                if cara.is_some() || (caja.medio.min_element() > 0.03 && lleno > 0.45) {
                    if busca.is_none() {
                        contraria = Some((-d, a.plano));
                    }
                    lados.push(Lado { n: d, plano: a.plano, caja, dentro: a.dentro.clone(), rectangulo, cara });
                }
            }
            let mut fuera = a.dentro;
            fuera.sort_unstable();
            quedan.retain(|i| fuera.binary_search(i).is_err());
        }
        // El plano de una cara medio vacía sale de cuatro restos: las fotos lo colocan mejor, si su imagen tiene dibujo.
        let hueco = |l: &Lado| l.cara.as_ref().map_or(0.0, |c| c.hueco);
        let mut firme = vec![false; lados.len()];
        for (l, firme) in lados.iter_mut().zip(&mut firme) {
            if hueco(l) > 0.08
                && let Some(f) = fotos()
                && let Some((n, d)) = crate::acabado::plano_por_fotos(&self.malla, &f, &l.caja.reparte(0.006), l.n)
            {
                l.plano = Plano { normal: n, d, ..l.plano };
                l.n = n;
                *firme = true;
            }
        }
        // Las dos caras de una tapa son paralelas: manda la que esté mejor colocada, y la otra se queda a su distancia.
        for i in 0..lados.len() {
            let pareja = (0..lados.len()).find(|j| *j != i && lados[*j].n.dot(lados[i].n) < -0.97 && (lados[i].plano.normal.dot(lados[*j].caja.centro) - lados[i].plano.d).abs() < 0.04);
            let Some(j) = pareja.filter(|j| (firme[i], lados[i].dentro.len()) >= (firme[*j], lados[*j].dentro.len()) && !firme[*j]) else { continue };
            if hueco(&lados[i]).max(hueco(&lados[j])) < 0.08 && lados[j].cara.is_some() {
                continue; // las dos están enteras: cada una sabe dónde está
            }
            let n = lados[i].n;
            let cero = lados[i].plano.d * lados[i].plano.normal.dot(n).signum();
            let mut h: Vec<f32> = lados[j].dentro.iter().map(|k| n.dot(self.pos[*k as usize]) - cero).collect();
            let m = h.len() / 2;
            let grueso = (-*h.select_nth_unstable_by(m, f32::total_cmp).1).max(0.003);
            lados[j].plano = Plano { normal: -n, d: -(cero - grueso), ..lados[j].plano };
            lados[j].n = -n;
        }
        for l in &mut lados {
            // Con el plano ya en su sitio, otra vez hasta dónde llega. Si es la otra cara de algo ya confirmado, basta con menos.
            if hueco(l) > 0.08 || l.cara.is_none() {
                let (r, c) = self.completa(detectados, &trozos(&l.plano, l.n), l.plano, l.n, if l.cara.is_none() { 0.12 } else { 0.25 });
                (l.rectangulo, l.cara) = (r || l.rectangulo, c.or(l.cara.take()));
                if let Some(c) = &l.cara {
                    l.caja = c.caja;
                }
            }
        }
        let mut confirmados = 0;
        let hechas = lados.len();
        for mut l in lados {
            // También lo que ondula más que la tolerancia, si está dentro del rectángulo y mira al mismo lado.
            l.dentro.sort_unstable();
            let mas: Vec<u32> = quedan.iter().copied().filter(|i| l.dentro.binary_search(i).is_err() && self.nor[*i as usize].dot(l.n) > 0.2 && l.caja.contiene(self.pos[*i as usize], 0.025)).collect();
            l.dentro.extend(mas);
            // Lo que sobresale mucho es otra cosa (el pie de un monitor): llevarlo al borde estiraría la malla.
            l.dentro.retain(|i| l.caja.margen(self.pos[*i as usize]) > -0.012);
            q.extend(l.dentro.iter().map(|i| (*i, l.caja.recorta(self.pos[*i as usize]))));
            if l.rectangulo {
                planas.push((l.caja, l.n));
                confirmados += l.dentro.len();
            }
            caras.extend(l.cara.map(|c| Cara { limpia: c.hueco < 0.3 && l.n.y.abs() < 0.7, ..c }).filter(|c| c.hueco > 0.08 || c.limpia));
        }
        // Una pantalla es casi toda caras planas. Un muñeco también tiene alguna zona que lo parece, y no por eso es una pantalla.
        if hechas > 0 && (q.len() as f32) < 0.5 * v.len() as f32 {
            q.clear();
            caras.clear();
            return Estado::OtraForma;
        }
        // Y lo que las fotos dibujan sobre esas caras es un rectángulo. Sin máscaras (las pruebas) no hay con qué comprobarlo.
        if hechas > 0 && !detectados.is_empty() && 3 * confirmados < v.len() {
            q.clear();
            caras.clear();
            return Estado::Dudoso;
        }
        if hechas > 0 { Estado::Corregido } else if otra { Estado::OtraForma } else { Estado::PocosDatos }
    }

    /// Caja fina tumbada: la tapa, paralela a la mesa y a su altura; alrededor, la mesa.
    fn fino(&self, v: &[u32], q: &mut Vec<(u32, Vec3)>, alto: &mut f32) -> Estado {
        let mut es = vec![0u8; self.pos.len()];
        v.iter().for_each(|i| es[*i as usize] = 1);
        // Anillo de mesa: de 1 a 5 cm fuera, por la malla.
        let (mut frente, mut anillo) = (v.to_vec(), vec![]);
        for paso in 1..=(0.05 / self.arista) as usize {
            let mut otro = vec![];
            for i in &frente {
                for j in &self.vecinos[*i as usize] {
                    if es[*j as usize] == 0 {
                        es[*j as usize] = 2;
                        otro.push(*j);
                    }
                }
            }
            if paso as f32 * self.arista > 0.01 {
                anillo.extend(&otro);
            }
            frente = otro;
        }
        // Lo de dentro, sin el borde, donde la malla hace rampa.
        let mut nucleo: Vec<u32> = v.to_vec();
        let mut borde = vec![false; self.pos.len()];
        for _ in 0..(0.01 / self.arista).ceil() as usize {
            let fuera: Vec<u32> = nucleo.iter().copied().filter(|i| self.vecinos[*i as usize].iter().any(|j| es[*j as usize] != 1 || borde[*j as usize])).collect();
            fuera.iter().for_each(|i| borde[*i as usize] = true);
            nucleo.retain(|i| !borde[*i as usize]);
        }
        if nucleo.len() < 60 || anillo.len() < 60 {
            return Estado::PocosDatos;
        }
        let r = self.ajusta(&[(&anillo, 0.008), (&nucleo, 0.014)]);
        let (Some(mesa), Some(tapa)) = (&r[0], &r[1]) else { return Estado::PocosDatos };
        let arriba = nucleo.iter().map(|i| self.nor[*i as usize]).sum::<Vec3>();
        let n = if mesa.plano.normal.dot(arriba) < 0.0 { -mesa.plano.normal } else { mesa.plano.normal };
        let c = mesa.dentro.iter().map(|i| self.pos[*i as usize]).sum::<Vec3>() / mesa.dentro.len() as f32;
        // No está tumbado, no es plano, o la mesa no asoma por todo su alrededor.
        if tapa.curvo || tapa.plano.normal.dot(n).abs() < 0.985 || self.area(&tapa.dentro) < 0.6 * self.area(&nucleo) {
            return Estado::OtraForma;
        }
        let mut h: Vec<f32> = tapa.dentro.iter().map(|i| (self.pos[*i as usize] - c).dot(n)).collect();
        let media = h.iter().sum::<f32>() / h.len() as f32;
        let rms = (h.iter().map(|x| (x - media).powi(2)).sum::<f32>() / h.len() as f32).sqrt();
        // El error del LiDAR va por zonas de unos 4 cm: esas son las medidas independientes.
        let error = rms / (self.area(&tapa.dentro) / 0.0016).max(1.0).sqrt();
        let m = h.len() / 2;
        let alta = *h.select_nth_unstable_by(m, f32::total_cmp).1;
        if !(0.003..0.08).contains(&alta) || alta < 2.0 * error {
            return Estado::PocosDatos;
        }
        // Tumbado y fino ENTERO: ni la cara de un monitor sobre su trasera, ni la base de un portátil con la tapa abierta.
        let sube = v.iter().filter(|i| (self.pos[**i as usize] - c).dot(n) > alta + 0.02).count();
        if n.y < 0.9 || sube as f32 > 0.05 * v.len() as f32 {
            return Estado::OtraForma;
        }
        *alto = alta;
        let llevar = |i: u32, h: f32| {
            let p = self.pos[i as usize];
            (i, p - n * ((p - c).dot(n) - h))
        };
        // Solo lo que ya está cerca: algo encima del libro se queda donde está.
        q.extend(v.iter().filter(|i| (-0.01..alta + 0.012).contains(&(self.pos[**i as usize] - c).dot(n))).map(|i| llevar(*i, alta)));
        // La rampa de alrededor, a la mesa.
        let mut cerca: Vec<u32> = v.to_vec();
        let mut visto = es.iter().map(|e| *e == 1).collect::<Vec<_>>();
        for _ in 0..(0.012 / self.arista).ceil() as usize {
            let mut otro = vec![];
            for i in &cerca {
                for j in &self.vecinos[*i as usize] {
                    if !std::mem::replace(&mut visto[*j as usize], true) {
                        otro.push(*j);
                    }
                }
            }
            q.extend(otro.iter().filter(|i| (-0.006..alta).contains(&(self.pos[**i as usize] - c).dot(n))).map(|i| llevar(*i, 0.0)));
            cerca = otro;
        }
        Estado::Corregido
    }

    /// Taza, botella, cuenco: eje vertical y un radio por altura, suave. El asa y lo que se aparte de verdad no se tocan.
    fn revolucion(&self, v: &[u32], q: &mut Vec<(u32, Vec3)>, radio: &mut f32) -> Estado {
        const TOL: f32 = 0.008;
        let lado: Vec<u32> = v.iter().copied().filter(|i| self.nor[*i as usize].y.abs() < 0.8).collect();
        if lado.len() < 200 {
            return Estado::PocosDatos;
        }
        let y0 = lado.iter().map(|i| self.pos[*i as usize].y).fold(f32::MAX, f32::min);
        let paso = (2.0 * self.arista).max(0.004);
        // Por fuera y por dentro son dos superficies: se separan por si la normal se aleja del eje.
        let medio = lado.iter().map(|i| self.pos[*i as usize]).sum::<Vec3>() / lado.len() as f32;
        let mut eje = [medio.x, medio.z, 0.0f32, 0.0];
        let centro = |e: &[f32; 4], y: f32| Vec2::new(e[0] + e[2] * (y - medio.y), e[1] + e[3] * (y - medio.y));
        let xz = |p: Vec3| Vec2::new(p.x, p.z);
        let cara = |e: &[f32; 4], i: u32| {
            let p = self.pos[i as usize];
            usize::from(xz(self.nor[i as usize]).dot(xz(p) - centro(e, p.y)) < 0.0)
        };
        let filas = |e: &[f32; 4]| -> [Vec<Option<f32>>; 2] {
            let mut f: [Vec<Vec<f32>>; 2] = Default::default();
            for i in &lado {
                let p = self.pos[*i as usize];
                let (c, k) = (cara(e, *i), ((p.y - y0) / paso) as usize);
                if f[c].len() <= k {
                    f[c].resize(k + 1, vec![]);
                }
                f[c][k].push((xz(p) - centro(e, p.y)).length());
            }
            f.map(|f| {
                let r: Vec<Option<f32>> = f.into_iter().map(|mut r| {
                    let m = r.len() / 2;
                    (r.len() >= 8).then(|| *r.select_nth_unstable_by(m, f32::total_cmp).1)
                }).collect();
                // Suave de abajo arriba: media con las de al lado.
                (0..r.len()).map(|k| r[k].map(|_| {
                    let c: Vec<f32> = r[k.saturating_sub(2)..(k + 3).min(r.len())].iter().flatten().copied().collect();
                    // Recta, para no comerse la inclinación en los extremos.
                    if k < 2 || k + 3 > r.len() || c.len() < 5 { r[k].unwrap() } else { c.iter().sum::<f32>() / c.len() as f32 }
                })).collect()
            })
        };
        for _ in 0..12 {
            let f = filas(&eje);
            let mut a = [[0f64; 5]; 4];
            for i in &lado {
                let p = self.pos[*i as usize];
                let Some(Some(r)) = f[cara(&eje, *i)].get(((p.y - y0) / paso) as usize) else { continue };
                let d = xz(p) - centro(&eje, p.y);
                let (e, u) = (d.length() - r, d.normalize_or_zero());
                let w = 1.0 / (1.0 + (e / 0.004).powi(2)) as f64;
                let t = p.y - medio.y;
                let j = [u.x, u.y, u.x * t, u.y * t].map(f64::from);
                for r in 0..4 {
                    for c in 0..4 {
                        a[r][c] += w * j[r] * j[c];
                    }
                    a[r][4] += w * j[r] * e as f64;
                }
            }
            for i in 0..4 {
                a[i][i] += 1e-3 * a[0][0].max(1.0) * if i > 1 { 1e-2 } else { 1e-3 };
            }
            for i in 0..4 {
                for r in 0..4 {
                    if r != i {
                        let m = a[r][i] / a[i][i];
                        (0..5).for_each(|c| a[r][c] -= m * a[i][c]);
                    }
                }
            }
            (0..4).for_each(|i| eje[i] += (a[i][4] / a[i][i]) as f32);
        }
        if eje[2].hypot(eje[3]) > 0.15 {
            return Estado::OtraForma; // tumbado o no es de revolución
        }
        let f = filas(&eje);
        // Al pie, la malla hace rampa hacia la mesa, y en el borde de arriba pasa de una cara a otra: ahí los radios no se parecen entre sí
        // y el de en medio no significa nada. Esas alturas no se tocan.
        let mut filas_mal: [Vec<(f32, u32)>; 2] = [vec![(0.0, 0); f[0].len()], vec![(0.0, 0); f[1].len()]];
        for i in &lado {
            let p = self.pos[*i as usize];
            let (c, k) = (cara(&eje, *i), ((p.y - y0) / paso) as usize);
            if let Some(Some(r)) = f[c].get(k) {
                let x = &mut filas_mal[c][k];
                *x = (x.0 + ((xz(p) - centro(&eje, p.y)).length() - r).abs(), x.1 + 1);
            }
        }
        let mut medias: Vec<f32> = filas_mal.iter().flatten().filter(|x| x.1 >= 8).map(|x| x.0 / x.1 as f32).collect();
        if medias.is_empty() {
            return Estado::PocosDatos;
        }
        let mitad = medias.len() / 2;
        let tope = 1.6 * *medias.select_nth_unstable_by(mitad, f32::total_cmp).1;
        // Error por sector, a todas las alturas: si se repite, es forma (un vaso cuadrado, una asa ancha), no ruido.
        let mut sector = [(0f32, 0u32); 24];
        let (mut dentro, mut suma, mut radios, mut saltados) = (vec![], 0.0, 0.0, 0);
        for i in &lado {
            let p = self.pos[*i as usize];
            let c = centro(&eje, p.y);
            let d = xz(p) - c;
            let Some(Some(r)) = f[cara(&eje, *i)].get(((p.y - y0) / paso) as usize) else { continue };
            let e = d.length() - r;
            let s = ((d.y.atan2(d.x) / std::f32::consts::TAU + 0.5) * 24.0) as usize % 24;
            let x = filas_mal[cara(&eje, *i)][((p.y - y0) / paso) as usize];
            if x.0 > tope * x.1 as f32 {
                saltados += 1;
            } else if e.abs() < TOL {
                sector[s] = (sector[s].0 + e, sector[s].1 + 1);
                suma += e * e;
                radios += r;
                let u = d.normalize_or_zero() * *r + c;
                dentro.push((*i, Vec3::new(u.x, p.y, u.y)));
            }
        }
        let vistos = sector.iter().filter(|s| s.1 >= 5).count();
        if dentro.len() < 200 || vistos < 14 {
            return Estado::PocosDatos;
        }
        let rms = (suma / dentro.len() as f32).sqrt();
        let fijo = (sector.iter().filter(|s| s.1 >= 5).map(|s| (s.0 / s.1 as f32).powi(2)).sum::<f32>() / vistos as f32).sqrt();
        if (dentro.len() as f32) < 0.75 * (lado.len() - saltados) as f32 || 2 * saltados > lado.len() || rms > 0.004 || (fijo > 0.0012 && fijo > 0.6 * rms) {
            return Estado::OtraForma;
        }
        *radio = radios / dentro.len() as f32;
        q.extend(dentro);
        Estado::Corregido
    }
}

/// Máscara interpolada en un punto de la foto (0–1 en cada eje).
fn lee(m: &[f32], w: usize, h: usize, q: Vec2) -> f32 {
    let (x, y) = ((q.x * w as f32 - 0.5).clamp(0.0, (w - 1) as f32), (q.y * h as f32 - 0.5).clamp(0.0, (h - 1) as f32));
    let (u, v) = ((x as usize).min(w - 2), (y as usize).min(h - 2));
    let (a, b, i) = (x - u as f32, y - v as f32, v * w + u);
    (m[i] * (1.0 - a) + m[i + 1] * a) * (1.0 - b) + (m[i + w] * (1.0 - a) + m[i + w + 1] * a) * b
}

/// Rectángulo sobre un plano.
#[derive(Clone, Copy)]
struct Rectangulo {
    plano: Plano,
    centro: Vec3,
    x: Vec3,
    y: Vec3,
    medio: Vec2,
}

impl Rectangulo {
    fn nuevo(p: &[Vec3], plano: Plano, n: Vec3) -> Self {
        let c = p.iter().sum::<Vec3>() / p.len() as f32;
        let a = n.any_orthonormal_vector();
        let b = n.cross(a);
        let w: Vec<Vec2> = p.iter().map(|p| Vec2::new((*p - c).dot(a), (*p - c).dot(b))).collect();
        let lados = |g: f32| {
            let (s, k) = g.to_radians().sin_cos();
            let tramo = |f: &dyn Fn(&Vec2) -> f32| {
                let mut t: Vec<f32> = w.iter().step_by((w.len() / 4000).max(1)).map(f).collect();
                t.sort_by(f32::total_cmp);
                (t[t.len() / 100], t[t.len() - 1 - t.len() / 100])
            };
            (tramo(&|p| p.x * k + p.y * s), tramo(&|p| p.y * k - p.x * s))
        };
        let area = |g: f32| {
            let (x, y) = lados(g);
            (x.1 - x.0) * (y.1 - y.0)
        };
        let g = (0..90).into_par_iter().map(|g| (area(g as f32), g as f32)).min_by(|a, b| a.0.total_cmp(&b.0)).unwrap().1;
        let (x, y) = lados(g);
        let (s, k) = g.to_radians().sin_cos();
        let (ex, ey) = (a * k + b * s, b * k - a * s);
        let centro = c + ex * (x.0 + x.1) * 0.5 + ey * (y.0 + y.1) * 0.5;
        Self { plano, centro, x: ex, y: ey, medio: Vec2::new(x.1 - x.0, y.1 - y.0) * 0.5 }
    }

    /// Recorta por cada lado lo que solo ocupa parte del ancho: el pie de un monitor, un cable.
    fn sin_apendices(mut self, p: &[Vec3]) -> Self {
        const PASO: f32 = 0.008;
        for eje in 0..2 {
            let (u, v, mu, mv) = if eje == 0 { (self.x, self.y, self.medio.x, self.medio.y) } else { (self.y, self.x, self.medio.y, self.medio.x) };
            let (nu, nv) = ((2.0 * mu / PASO) as usize + 1, (2.0 * mv / PASO) as usize + 1);
            if nu < 8 || nv < 4 { continue }
            let mut hay = vec![false; nu * nv];
            for p in p {
                let d = *p - self.centro;
                let (a, b) = (d.dot(u) + mu, d.dot(v) + mv);
                if a >= 0.0 && b >= 0.0 && a <= 2.0 * mu && b <= 2.0 * mv { hay[(a / PASO) as usize * nv + (b / PASO) as usize] = true }
            }
            let ancho: Vec<usize> = hay.chunks(nv).map(|f| f.iter().filter(|h| **h).count()).collect();
            let mut o = ancho.clone();
            o.sort_unstable();
            // Del cuarto más lleno, para que un pie largo no baje la cuenta.
            let tope = o[o.len() * 3 / 4] / 2;
            let (Some(a), Some(b)) = (ancho.iter().position(|n| *n >= tope), ancho.iter().rposition(|n| *n >= tope)) else { continue };
            // Unas filas a medio llenar en el borde son normales.
            let (lo, hi) = (if a > 2 { a as f32 * PASO } else { 0.0 }, if b + 3 < nu { (b + 1) as f32 * PASO } else { 2.0 * mu });
            self.centro += u * ((lo + hi) * 0.5 - mu);
            let m = (hi - lo) * 0.5;
            if eje == 0 { self.medio.x = m } else { self.medio.y = m }
        }
        self
    }

    /// Añade a `m` la cara entera, mirando a `n`. El color, del vértice de `pos` más cercano.
    fn rejilla(&self, m: &mut Mesh, n: Vec3, paso: f32, color: [u8; 3], pos: &[Vec3], colores: &[[u8; 3]]) {
        let cerca: Vec<(Vec2, [u8; 3])> = pos.iter().zip(colores).filter(|(p, _)| self.contiene(**p, 0.015))
            .map(|(p, c)| (Vec2::new((*p - self.centro).dot(self.x), (*p - self.centro).dot(self.y)), *c)).collect();
        let (nx, ny) = ((2.0 * self.medio.x / paso).ceil() as u32 + 1, (2.0 * self.medio.y / paso).ceil() as u32 + 1);
        let b = m.positions.len() as u32;
        let en = |i: u32| Vec2::new(((i % nx) as f32 / (nx - 1) as f32 * 2.0 - 1.0) * self.medio.x, ((i / nx) as f32 / (ny - 1) as f32 * 2.0 - 1.0) * self.medio.y);
        let tintes: Vec<[u8; 3]> = (0..nx * ny).into_par_iter().map(|i| {
            let q = en(i);
            cerca.iter().map(|(p, c)| (p.distance_squared(q), c)).min_by(|a, b| a.0.total_cmp(&b.0)).map_or(color, |x| *x.1)
        }).collect();
        m.positions.extend((0..nx * ny).map(|i| (self.centro + self.x * en(i).x + self.y * en(i).y).to_array()));
        m.colors.extend(tintes);
        let derecho = self.x.cross(self.y).dot(n) > 0.0;
        for i in (0..nx * ny).filter(|i| i % nx + 1 < nx && i / nx + 1 < ny) {
            let (p, q, r, s) = (b + i, b + i + 1, b + i + nx, b + i + nx + 1);
            m.indices.extend(if derecho { [p, q, r, q, s, r] } else { [p, r, q, q, r, s] });
        }
    }

    /// Puntos repartidos cada `paso` por dentro.
    fn reparte(&self, paso: f32) -> Vec<Vec3> {
        let (nx, ny) = ((2.0 * self.medio.x / paso) as i32, (2.0 * self.medio.y / paso) as i32);
        (1..ny).flat_map(|j| (1..nx).map(move |i| (i, j))).map(|(i, j)| self.centro + self.x * (i as f32 * paso - self.medio.x) + self.y * (j as f32 * paso - self.medio.y)).collect()
    }

    /// Distancia hacia dentro desde el borde más cercano.
    fn margen(&self, p: Vec3) -> f32 {
        let d = p - self.centro;
        (self.medio.x - d.dot(self.x).abs()).min(self.medio.y - d.dot(self.y).abs())
    }

    fn contiene(&self, p: Vec3, lejos: f32) -> bool {
        let d = p - self.centro;
        (self.plano.normal.dot(p) - self.plano.d).abs() < lejos && d.dot(self.x).abs() < self.medio.x && d.dot(self.y).abs() < self.medio.y
    }

    /// Al plano, y lo que se sale por poco, al borde.
    fn recorta(&self, p: Vec3) -> Vec3 {
        let p = p - self.plano.normal * (self.plano.normal.dot(p) - self.plano.d);
        let d = p - self.centro;
        let (u, v) = (d.dot(self.x), d.dot(self.y));
        p + self.x * (u.clamp(-self.medio.x, self.medio.x) - u) + self.y * (v.clamp(-self.medio.y, self.medio.y) - v)
    }
}

// ───────────────────────────── API C (core/include/elementos.h) ─────────────────────────────

use crate::ffi::EscMesh;
use std::ffi::{c_char, CStr};

#[repr(C)]
pub struct EscElementoInfo {
    pub clase: u32,
    pub tipo: u32,
    pub estado: u32,
    pub fotos: u32,
    pub vertices: u32,
    pub nota: f32,
    pub movido_mm: f32,
    pub medida_mm: f32,
    pub relleno_cm2: f32,
    pub centro: [f32; 3],
}

/// # Safety
/// `m` válido o NULL.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_elementos_new(m: *const EscMesh) -> *mut Elementos {
    unsafe { crate::planos::leer(m) }.map_or(std::ptr::null_mut(), |m| Box::into_raw(Box::new(Elementos::nuevo(m))))
}

/// # Safety
/// `e` de `esc_elementos_new` o NULL.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_elementos_free(e: *mut Elementos) {
    if !e.is_null() {
        drop(unsafe { Box::from_raw(e) });
    }
}

/// # Safety
/// Punteros como dice `elementos.h`.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_elementos_mascara(e: *mut Elementos, dataset: *const c_char, nombre: *const c_char, clase: u32, nota: f32, logits: *const f32, w: u32, h: u32) -> i32 {
    let Some(e) = (unsafe { e.as_mut() }) else { return -1 };
    if dataset.is_null() || nombre.is_null() || logits.is_null() || w < 2 || h < 2 {
        return -1;
    }
    let (Ok(d), Ok(n)) = (unsafe { CStr::from_ptr(dataset) }.to_str(), unsafe { CStr::from_ptr(nombre) }.to_str()) else { return -1 };
    let foto = match e.nombres.get(n) {
        Some(i) => *i,
        None => {
            let Ok(fotos) = crate::colmap::read_photos(std::path::Path::new(d)) else { return -1 };
            let Some(p) = fotos.into_iter().find(|p| p.name == n) else { return -1 };
            e.foto(n, p.intrinsics, p.width, p.height, p.cam_to_world)
        }
    };
    e.dataset.get_or_insert_with(|| d.into());
    let m = unsafe { std::slice::from_raw_parts(logits, w as usize * h as usize) };
    e.agrega(foto, clase, nota, m, w as usize, h as usize).into()
}

/// # Safety
/// `e` válido o NULL.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_elementos_resolver(e: *mut Elementos) -> u32 {
    unsafe { e.as_mut() }.map_or(0, |e| e.resuelve() as u32)
}

/// # Safety
/// `e` e `info` válidos.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_elementos_info(e: *const Elementos, i: u32, info: *mut EscElementoInfo) -> i32 {
    let (Some(e), Some(out)) = (unsafe { e.as_ref() }, unsafe { info.as_mut() }) else { return -1 };
    let Some(x) = e.elementos.get(i as usize) else { return -1 };
    let c = x.vertices.iter().map(|i| e.pos[*i as usize]).sum::<Vec3>() / x.vertices.len().max(1) as f32;
    *out = EscElementoInfo {
        clase: x.clase, tipo: tipo(x.clase) as u32, estado: x.estado as u32, fotos: x.fotos, vertices: x.vertices.len() as u32,
        nota: x.nota, movido_mm: x.movido * 1e3, medida_mm: x.medida * 1e3, relleno_cm2: x.relleno * 1e4, centro: c.to_array(),
    };
    0
}

/// # Safety
/// `e` válido.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_elementos_clase(e: *mut Elementos, i: u32, clase: u32) -> i32 {
    match unsafe { e.as_mut() }.and_then(|e| e.elementos.get_mut(i as usize)) {
        Some(x) => {
            (x.clase, x.nota) = (clase, 1.0); // lo dice quien escanea
            0
        }
        None => -1,
    }
}

/// # Safety
/// `e` válido; `de` con sitio para un i32 por vértice de la malla.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_elementos_vertices(e: *const Elementos, de: *mut i32) -> i32 {
    let Some(e) = (unsafe { e.as_ref() }) else { return -1 };
    if de.is_null() {
        return -1;
    }
    let out = unsafe { std::slice::from_raw_parts_mut(de, e.pos.len()) };
    out.fill(-1);
    for (k, x) in e.elementos.iter().enumerate() {
        x.vertices.iter().for_each(|i| out[*i as usize] = k as i32);
    }
    0
}

/// # Safety
/// `e` válido o NULL.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_elementos_caras(e: *const Elementos, sale: *mut crate::caras_lidar::CaraPlana, cabe: u32) -> i32 {
    let Some(e) = (unsafe { e.as_ref() }) else { return -1 };
    let n = e.caras.len().min(if sale.is_null() { 0 } else { cabe as usize });
    if n > 0 {
        unsafe { std::ptr::copy_nonoverlapping(e.caras.as_ptr(), sale, n) };
    }
    e.caras.len() as i32
}

/// # Safety
/// Como dice `elementos.h`.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_elementos_corregir(e: *mut Elementos) -> *mut EscMesh {
    unsafe { e.as_mut() }.map_or(std::ptr::null_mut(), |e| crate::planos::entregar(&e.corrige()))
}

#[cfg(test)]
mod tests {
    use super::*;

    const E: f32 = 0.005;

    /// Error del LiDAR en un cristal: ondas de unos 6 mm que no son forma.
    fn onda(u: f32, v: f32) -> f32 {
        0.004 * ((u * 75.0).sin() * (v * 95.0).cos() + 0.6 * (u * 160.0 + v * 120.0 + 3.0).sin())
    }

    /// Rejilla de `w`×`h` m con vértices f(u, v).
    fn rejilla(m: &mut Mesh, w: f32, h: f32, f: impl Fn(f32, f32) -> Vec3) -> Vec<u32> {
        let (nx, ny) = ((w / E) as u32 + 1, (h / E) as u32 + 1);
        let b = m.positions.len() as u32;
        for i in 0..nx * ny {
            m.positions.push(f((i % nx) as f32 * E - w / 2.0, (i / nx) as f32 * E - h / 2.0).to_array());
            m.colors.push([200; 3]);
            if i % nx + 1 < nx && i / nx + 1 < ny {
                let k = b + i;
                m.indices.extend([k, k + 1, k + nx, k + 1, k + nx + 1, k + nx]);
            }
        }
        (b..b + nx * ny).collect()
    }

    fn corrige(m: Mesh, clase: u32, v: Vec<u32>) -> (Elementos, Mesh) {
        let mut e = Elementos::nuevo(m);
        e.elementos.push(Elemento { clase, nota: 1.0, fotos: 9, vertices: v, estado: Estado::SinRegla, movido: 0.0, medida: 0.0, relleno: 0.0, detectados: vec![] });
        let m = e.corrige();
        (e, m)
    }

    /// Separación media a la superficie `d`, en mm.
    fn error(m: &Mesh, v: &[u32], d: impl Fn(Vec3) -> f32) -> f32 {
        1e3 * v.iter().map(|i| d(m.positions[*i as usize].into()).abs()).sum::<f32>() / v.len() as f32
    }

    #[test]
    fn la_pantalla_ondulada_queda_plana() {
        let mut m = Mesh::default();
        let v = rejilla(&mut m, 0.52, 0.31, |u, v| Vec3::new(u, v, onda(u, v)));
        let antes = error(&m, &v, |p| p.z);
        let (e, r) = corrige(m, 72, v.clone());
        assert_eq!(e.elementos[0].estado, Estado::Corregido);
        let ahora = error(&r, &v, |p| p.z);
        assert!(antes > 1.8 && ahora < 0.5, "{antes} → {ahora}");
    }

    #[test]
    fn un_monitor_curvo_sigue_curvo() {
        for radio in [1.0f32, 1.5, 1.8] {
            for (w, h) in [(0.6, 0.34), (0.8, 0.34)] {
                let mut m = Mesh::default();
                let v = rejilla(&mut m, w, h, |u, v| Vec3::new(radio * (u / radio).sin(), v, radio * (1.0 - (u / radio).cos()) + onda(u, v)));
                let antes = m.positions.clone();
                let (e, r) = corrige(m, 72, v);
                assert!(e.elementos[0].estado != Estado::Corregido && r.positions == antes, "radio {radio}, ancho {w}: {:?}", e.elementos[0].estado);
            }
        }
    }

    #[test]
    fn la_tableta_se_separa_de_la_mesa() {
        // 7 mm de alto, con la rampa de 1 cm y las ondas que deja el LiDAR.
        let tableta = |alto: f32| {
            let mut m = Mesh::default();
            let v = rejilla(&mut m, 0.45, 0.4, |u, v| {
                let borde = (u.abs() - 0.125).max(v.abs() - 0.085);
                let dentro = (0.5 - borde / 0.01).clamp(0.0, 1.0);
                Vec3::new(u, alto * dentro + 0.6 * dentro * onda(u, v) + 0.0004 * (u * 300.0 + v * 170.0).sin(), -v)
            });
            let suyos: Vec<u32> = v.iter().copied().filter(|i| m.positions[*i as usize][0].abs() < 0.125 && m.positions[*i as usize][2].abs() < 0.085).collect();
            (m, suyos)
        };
        // Se llame como se llame.
        for clase in [84, 73, 72] {
            let (m, suyos) = tableta(0.007);
            let antes = error(&m, &suyos, |p| p.y - 0.007);
            let (e, r) = corrige(m, clase, suyos.clone());
            let x = &e.elementos[0];
            assert!(x.estado == Estado::Corregido && (x.medida - 0.007).abs() < 0.0008, "{clase}: {:?} {}", x.estado, x.medida);
            let ahora = error(&r, &suyos, |p| p.y - 0.007);
            assert!(ahora < 0.6 * antes && ahora < 0.8, "{antes} → {ahora}");
        }
        // Un dibujo en la mesa no tiene alto: no se inventa.
        let (m, suyos) = tableta(0.0005);
        let (e, r) = corrige(m.clone(), 84, suyos);
        assert!(e.elementos[0].estado == Estado::PocosDatos && r.positions == m.positions, "{:?} {}", e.elementos[0].estado, e.elementos[0].medida);
    }

    #[test]
    fn la_taza_sale_redonda_y_el_vaso_cuadrado_sigue_cuadrado() {
        let vaso = |radio: fn(f32) -> f32, ruido: f32| {
            let mut m = Mesh::default();
            let v = rejilla(&mut m, 2.0 * std::f32::consts::PI * 0.05, 0.12, |u, v| {
                let a = -u / 0.05;
                let r = radio(a) + 0.05 * v + ruido * ((a * 7.0 + v * 200.0).sin() + (a * 3.0 - v * 130.0).cos());
                Vec3::new(r * a.cos(), v, r * a.sin())
            });
            (m, v)
        };
        let (m, v) = vaso(|_| 0.045, 0.0012);
        let d = |p: Vec3| Vec2::new(p.x, p.z).length() - 0.045 - 0.05 * p.y;
        let antes = error(&m, &v, d);
        let (e, r) = corrige(m, 47, v.clone());
        assert_eq!(e.elementos[0].estado, Estado::Corregido);
        let ahora = error(&r, &v, d);
        assert!(ahora < 0.35 * antes, "{antes} → {ahora}");
        // Cuadrado de esquinas redondas: 4 mm entre el lado y la esquina.
        let (m, v) = vaso(|a| 0.045 + 0.003 * (4.0 * a).cos(), 0.0008);
        let antes = m.positions.clone();
        let (e, r) = corrige(m, 47, v);
        assert!(e.elementos[0].estado == Estado::OtraForma && r.positions == antes, "{:?}", e.elementos[0].estado);
    }

    #[test]
    fn con_la_clase_equivocada_una_pelota_no_se_aplana() {
        for clase in [72, 73, 84, 74, 88] {
            let mut m = Mesh::default();
            let v = rejilla(&mut m, 0.6, 0.29, |u, v| {
                let (a, b) = (-u / 0.6 * std::f32::consts::TAU, v / 0.1);
                Vec3::new(b.cos() * a.cos(), b.sin(), b.cos() * a.sin()) * (0.1 + 0.3 * onda(u, v))
            });
            let antes = m.positions.clone();
            let (e, r) = corrige(m, clase, v);
            assert!(r.positions == antes, "{clase}: {:?}", e.elementos[0].estado);
        }
    }

    #[test]
    fn un_muneco_con_la_espalda_plana_no_es_una_pantalla() {
        // Bola de 12 cm de radio cortada por detrás: la parte plana es un quinto de lo que se ve.
        let mut m = Mesh::default();
        let v = rejilla(&mut m, 0.75, 0.36, |u, v| {
            let (a, b) = (-u / 0.75 * std::f32::consts::TAU, v / 0.12);
            let p = Vec3::new(b.cos() * a.cos(), b.sin(), b.cos() * a.sin()) * 0.12;
            Vec3::new(p.x.max(-0.07), p.y, p.z)
        });
        let antes = m.positions.clone();
        let (e, r) = corrige(m, 72, v);
        assert!(e.elementos[0].estado != Estado::Corregido && r.positions == antes, "{:?}", e.elementos[0].estado);
    }

    #[test]
    fn la_pantalla_agujereada_se_completa_solo_si_las_fotos_y_lo_medido_lo_apoyan() {
        // Tapa de 30×20 cm. Queda malla donde diga `hay`; las fotos ven la pantalla hasta donde diga `ve`.
        let prueba = |hay: fn(f32, f32) -> bool, ve: fn(f32, f32) -> bool, bulto: fn(f32) -> f32| {
            let mut m = Mesh::default();
            rejilla(&mut m, 0.3, 0.2, |u, v| Vec3::new(u, v, 0.5 * onda(u, v) + bulto(u)));
            let p = m.positions.clone();
            m.indices = m.indices.chunks_exact(3).filter(|t| t.iter().all(|i| hay(p[*i as usize][0], p[*i as usize][1]))).flatten().copied().collect();
            let mut e = Elementos::nuevo(m);
            let k = Intrinsics { fx: 400.0, fy: 400.0, cx: 200.0, cy: 150.0 };
            for (i, x) in [-0.1f32, -0.03, 0.03, 0.1].into_iter().enumerate() {
                let pose = Mat4::from_cols(Vec3::X.extend(0.0), Vec3::NEG_Y.extend(0.0), Vec3::NEG_Z.extend(0.0), Vec3::new(x, 0.0, 0.6).extend(1.0));
                let f = e.foto(&i.to_string(), k, 400, 300, pose);
                let mascara: Vec<f32> = (0..200 * 150)
                    .map(|p| {
                        let (u, v) = (((p % 200) as f32 * 2.0 + 1.0 - 200.0) / 400.0 * 0.6 + x, -((p / 200) as f32 * 2.0 + 1.0 - 150.0) / 400.0 * 0.6);
                        if u.abs() < 0.15 && v.abs() < 0.1 && ve(u, v) { 1.0 } else { -1.0 }
                    })
                    .collect();
                assert!(e.agrega(f, 73, 0.9, &mascara, 200, 150));
            }
            assert_eq!(e.resuelve(), 1);
            let m = e.corrige();
            let area: f32 = m.indices.chunks_exact(3).map(|t| {
                let q = |i: usize| Vec3::from(m.positions[t[i] as usize]);
                (q(1) - q(0)).cross(q(2) - q(0)).length() * 0.5
            }).sum();
            (e, area, m)
        };
        let marco = |u: f32, v: f32| u.abs() > 0.1 || v < -0.05;
        let (e, area, m) = prueba(marco, |_, _| true, |_| 0.0);
        let relleno = e.elementos[0].relleno;
        assert!(Vec3::from(e.caras[0].centro).length() < 0.004 && (e.caras[0].medio[0].max(e.caras[0].medio[1]) - 0.15).abs() < 0.006);
        assert!(relleno > 0.01 && (area - 0.06).abs() < 0.004, "{relleno} {area}");
        // Entera, plana y mirando a donde miraba.
        assert!(m.positions.iter().zip(&m.normals).skip(61 * 41).all(|(p, n)| p[2].abs() < 0.002 && n[2] > 0.99));
        // Solo se midió una esquina: no se inventa el resto.
        let (e, ..) = prueba(|u, v| u < -0.05 && v < 0.0, |_, _| true, |_| 0.0);
        assert_eq!(e.elementos[0].relleno, 0.0);
        // Las fotos ven que ahí no hay pantalla.
        let (e, area, _) = prueba(marco, marco, |_| 0.0);
        let relleno = e.elementos[0].relleno;
        assert!(relleno == 0.0 && area < 0.05, "{relleno} {area}");
        // Entera, pero con crestas de ruido de 26 mm: se van, y queda el cristal liso (en el borde, no: podría ser el marco).
        let (_, _, m) = prueba(|_, _| true, |_, _| true, |u| if ((u + 0.15) / E).round() as i32 % 12 == 6 { 0.026 } else { 0.0 });
        let peor = m.indices.iter().map(|i| m.positions[*i as usize]).filter(|p| p[1].abs() < 0.085).map(|p| p[2].abs()).fold(0.0, f32::max);
        assert!(peor < 0.003, "{peor}");
    }

    #[test]
    fn las_fotos_separan_dos_pantallas() {
        // Dos pantallas de 20 cm, una al lado de la otra, vistas desde tres sitios.
        let mut m = Mesh::default();
        let a = rejilla(&mut m, 0.2, 0.2, |u, v| Vec3::new(u - 0.13, v, 0.0));
        let b = rejilla(&mut m, 0.2, 0.2, |u, v| Vec3::new(u + 0.13, v, 0.0));
        let mut e = Elementos::nuevo(m);
        let k = Intrinsics { fx: 400.0, fy: 400.0, cx: 200.0, cy: 150.0 };
        for (i, x) in [-0.1f32, 0.0, 0.1].into_iter().enumerate() {
            // La rejilla mira hacia +z; la cámara, hacia −z.
            let pose = Mat4::from_cols(Vec3::X.extend(0.0), Vec3::NEG_Y.extend(0.0), Vec3::NEG_Z.extend(0.0), Vec3::new(x, 0.0, 0.6).extend(1.0));
            let f = e.foto(&i.to_string(), k, 400, 300, pose);
            for lado in [-1.0f32, 1.0] {
                let mascara: Vec<f32> = (0..100 * 75)
                    .map(|p| {
                        let (u, v) = (((p % 100) as f32 * 4.0 + 2.0 - 200.0) / 400.0 * 0.6 + x, ((p / 100) as f32 * 4.0 + 2.0 - 150.0) / 400.0 * 0.6);
                        0.1 - (u - 0.13 * lado).abs().max(v.abs())
                    })
                    .collect();
                assert!(e.agrega(f, if i == 1 { 73 } else { 72 }, 0.8, &mascara, 100, 75));
            }
        }
        assert_eq!(e.resuelve(), 2);
        for x in &e.elementos {
            assert!(x.clase == 72 && x.fotos == 3);
            let de = |g: &[u32]| x.vertices.iter().filter(|i| g.binary_search(i).is_ok()).count();
            assert!(de(&a).max(de(&b)) > 1500 && de(&a).min(de(&b)) == 0, "{} {}", de(&a), de(&b));
        }
    }
}
