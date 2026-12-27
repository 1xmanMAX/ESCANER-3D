//! Editar y limpiar el resultado, solo con la malla y el `.esc3d`: ni fotos ni volumen.
//!
//! Todo trabaja con marcas por triángulo. Un trozo de superficie acaba donde se estrecha o donde cambia de cara: se mide a qué distancia queda cada triángulo del
//! borde más cercano, y dos zonas anchas unidas por algo mucho más estrecho que ellas son dos trozos (cuencas de esa distancia, unidas por persistencia).

use crate::figura::anade::baricentro;
use crate::glb::MallaTexturizada;
use crate::mesh::Mesh;
use crate::spatial::HashGrid;
use glam::{IVec3, Mat4, Vec2, Vec3};
use rayon::prelude::*;
use rustc_hash::FxHashMap;
use std::path::Path;

fn punto(m: &Mesh, i: u32) -> Vec3 {
    m.positions[i as usize].into()
}

#[cfg(test)]
fn centro(m: &Mesh, t: &[u32]) -> Vec3 {
    (punto(m, t[0]) + punto(m, t[1]) + punto(m, t[2])) / 3.0
}

fn cruz(m: &Mesh, t: &[u32]) -> Vec3 {
    (punto(m, t[1]) - punto(m, t[0])).cross(punto(m, t[2]) - punto(m, t[0]))
}

// ───────────────────────────── Pasar la edición al modelo con fotos ─────────────────────────────

/// Los triángulos de una malla repartidos en cubos, para saber si un punto está a menos de `margen`.
struct Cubos<'a> {
    m: &'a Mesh,
    lado: f32,
    margen: f32,
    cubos: FxHashMap<IVec3, Vec<u32>>,
}

impl<'a> Cubos<'a> {
    fn nuevo(m: &'a Mesh, margen: f32) -> Self {
        let lado = (4.0 * margen).max(0.05);
        let partes: Vec<(IVec3, u32)> = m.indices.par_chunks_exact(3).enumerate().flat_map_iter(|(j, t)| {
            let p = [0, 1, 2].map(|k| punto(m, t[k]));
            let n = cruz(m, t).normalize_or_zero();
            let c = |v: Vec3| (v / lado).floor().as_ivec3();
            let (a, b) = (c(p[0].min(p[1]).min(p[2]) - margen), c(p[0].max(p[1]).max(p[2]) + margen));
            // De la caja de un triángulo grande, solo los cubos que toca su plano.
            let r = 0.5 * lado * (n.x.abs() + n.y.abs() + n.z.abs()) + margen;
            (a.x..=b.x).flat_map(move |x| (a.y..=b.y).flat_map(move |y| (a.z..=b.z).map(move |z| IVec3::new(x, y, z))))
                .filter(move |q| n == Vec3::ZERO || ((q.as_vec3() + 0.5) * lado - p[0]).dot(n).abs() <= r).map(move |q| (q, j as u32))
        }).collect();
        let mut cubos: FxHashMap<IVec3, Vec<u32>> = Default::default();
        for (q, j) in partes { cubos.entry(q).or_default().push(j) }
        Self { m, lado, margen, cubos }
    }

    /// El punto más cercano a menos de `margen`: triángulo, baricéntricas y distancia.
    fn cercano(&self, p: Vec3) -> Option<(usize, [f32; 3], f32)> {
        self.cubos.get(&(p / self.lado).floor().as_ivec3())?.iter().map(|&j| {
            let q = [0, 1, 2].map(|k| punto(self.m, self.m.indices[3 * j as usize + k]));
            let b = baricentro(p, q[0], q[1], q[2]);
            (j as usize, b, (q[0] * b[0] + q[1] * b[1] + q[2] * b[2]).distance(p))
        }).filter(|c| c.2 < self.margen).min_by(|a, b| a.2.total_cmp(&b.2).then(a.0.cmp(&b.0)))
    }

    /// ¿Hay malla ahí, mirando hacia el lado de `n`?
    fn hay(&self, p: Vec3, n: Vec3) -> bool {
        self.cubos.get(&(p / self.lado).floor().as_ivec3()).is_some_and(|v| v.iter().any(|&j| {
            let t = &self.m.indices[3 * j as usize..3 * j as usize + 3];
            let q = [0, 1, 2].map(|k| punto(self.m, t[k]));
            let b = baricentro(p, q[0], q[1], q[2]);
let d = (q[0] * b[0] + q[1] * b[1] + q[2] * b[2]).distance(p);
            // Pegado del todo, mire a donde mire: al poner las fotos se añaden pliegues y remates que en la malla no están.
            d < 0.3 * self.margen || (d < self.margen && cruz(self.m, t).normalize_or_zero().dot(n) > 0.3)
        }))
    }
}

/// Un triángulo del modelo que la edición corta por medio se parte hasta este tamaño (m).
const PARTE: f32 = 0.015;

/// Deja del modelo lo que sigue en `queda`. Los triángulos que la edición corta por medio se parten: el modelo suele tenerlos mucho más grandes que la malla.
pub fn recorta_modelo(t: &MallaTexturizada, queda: &Mesh, margen: f32) -> MallaTexturizada {
    let c = Cubos::nuevo(queda, margen);
    let mut out = MallaTexturizada { ancho: t.ancho, alto: t.alto, ..Default::default() };
    // Los que se quedan de cada uno, en baricéntricas.
    type Bari = [Vec3; 3];
    let hechos: Vec<Option<Vec<Bari>>> = t.indices.par_chunks_exact(3).map(|f| {
        let p = [0, 1, 2].map(|k| Vec3::from(t.posiciones[f[k] as usize]));
        let n = (p[1] - p[0]).cross(p[2] - p[0]).normalize_or_zero();
        let en = |b: Vec3| p[0] * b.x + p[1] * b.y + p[2] * b.z;
        let entero: Bari = [Vec3::X, Vec3::Y, Vec3::Z];
        let mut pila = vec![entero];
        let mut dentro: Vec<Bari> = vec![];
        while let Some(b) = pila.pop() {
            let q = b.map(en);
            let largo = q[0].distance(q[1]).max(q[1].distance(q[2])).max(q[2].distance(q[0]));
            // Muestras cada 1,5 cm, algo hacia dentro.
            let k = (largo / PARTE).ceil().clamp(1.0, 24.0) as usize;
            let (mut si, mut no) = (0, 0);
            for i in 0..k {
                for j in 0..k - i {
                    let (u, v) = ((i as f32 + 1.0 / 3.0) / k as f32, (j as f32 + 1.0 / 3.0) / k as f32);
                    if c.hay(q[0] + (q[1] - q[0]) * u + (q[2] - q[0]) * v, n) { si += 1 } else { no += 1 }
                }
            }
            if no == 0 || (largo <= PARTE && si >= no) {
                dentro.push(b);
            } else if si > 0 && largo > PARTE {
                let (x, y, z) = ((b[0] + b[1]) * 0.5, (b[1] + b[2]) * 0.5, (b[2] + b[0]) * 0.5);
                pila.extend([[b[0], x, z], [x, b[1], y], [z, y, b[2]], [x, y, z]]);
            }
        }
        // `None`: entero, que es lo de casi todos.
        if dentro.len() == 1 && dentro[0] == entero { None } else { Some(dentro) }
    }).collect();
    let mut de = vec![u32::MAX; t.posiciones.len()];
    for (f, h) in t.indices.chunks_exact(3).zip(hechos) {
        let Some(partes) = h else {
            for &i in f {
                if de[i as usize] == u32::MAX {
                    de[i as usize] = out.posiciones.len() as u32;
                    out.posiciones.push(t.posiciones[i as usize]);
                    out.uv.push(t.uv[i as usize]);
                }
                out.indices.push(de[i as usize]);
            }
            continue;
        };
        let mut hay: FxHashMap<[u32; 3], u32> = Default::default();
        for b in partes.into_iter().flatten() {
            let i = *hay.entry(b.to_array().map(f32::to_bits)).or_insert_with(|| {
                let p = [0, 1, 2].map(|k| Vec3::from(t.posiciones[f[k] as usize]));
                let u = [0, 1, 2].map(|k| Vec2::from(t.uv[f[k] as usize]));
                out.posiciones.push((p[0] * b.x + p[1] * b.y + p[2] * b.z).to_array());
                out.uv.push((u[0] * b.x + u[1] * b.y + u[2] * b.z).to_array());
                out.posiciones.len() as u32 - 1
            });
            out.indices.push(i);
        }
    }
    out
}

/// Si sobra al menos esta parte de la imagen, se recoloca en una más pequeña.
const SOBRA_ATLAS: f32 = 0.3;

/// Recoloca los trozos de imagen que se usan en una más pequeña, sin cambiarles el tamaño. `None` si no compensa.
fn recompacta(t: &MallaTexturizada, jpg: &[u8]) -> Option<(MallaTexturizada, Vec<u8>)> {
    use crate::atlas::{Trozo, encaja, rasteriza, vecinas};
    const MARGEN: usize = 3;
    let p: Vec<Vec3> = t.uv.iter().map(|u| Vec3::new(u[0] * t.ancho as f32, u[1] * t.alto as f32, 0.0)).collect();
    // Un trozo por zona unida en la imagen: los vértices no se comparten entre zonas distintas, salvo los partidos, que se unen por su sitio.
    let mut sitio: FxHashMap<[i32; 2], u32> = Default::default();
    let ix: Vec<u32> = t.indices.iter().map(|&i| { let q = p[i as usize] * 8.0; *sitio.entry([q.x.round() as i32, q.y.round() as i32]).or_insert(i) }).collect();
    let v = vecinas(&ix);
    let (mut de, mut trozos) = (vec![u32::MAX; v.len()], Vec::<Trozo>::new());
    for f in 0..v.len() {
        if de[f] != u32::MAX { continue }
        let n = trozos.len() as u32;
        let (mut pila, mut caras) = (vec![f as u32], vec![]);
        de[f] = n;
        while let Some(g) = pila.pop() {
            caras.push(g);
            for &h in &v[g as usize] { if h != u32::MAX && de[h as usize] == u32::MAX { de[h as usize] = n; pila.push(h) } }
        }
        let (lo, hi) = caras.iter().flat_map(|c| &t.indices[3 * *c as usize..3 * *c as usize + 3]).fold((Vec3::MAX, Vec3::MIN), |b, i| (b.0.min(p[*i as usize]), b.1.max(p[*i as usize])));
        // A píxel entero: se copia, no se remuestrea.
        let lo = lo.floor();
        trozos.push(Trozo { caras, eje_x: Vec3::X, eje_y: Vec3::Y, min: lo.truncate(), tam: (hi - lo).truncate(), densidad: 1.0, pos: Vec2::ZERO });
    }
    let (w, h) = encaja(&p, &t.indices, &mut trozos, t.ancho.max(t.alto).next_multiple_of(16), MARGEN);
    if (w * h) as f32 > (1.0 - SOBRA_ATLAS) * (t.ancho * t.alto) as f32 || trozos.iter().any(|t| t.densidad != 1.0) { return None }
    let img = crate::textura::lee_jpeg_bytes(jpg.to_vec()).ok()?;
    if (img.w, img.h) != (t.ancho, t.alto) { return None }
    let mut atlas = vec![0u8; w * h * 3];
    // Lo vacío, del color medio: el JPEG no gasta en un borde contra negro.
    let medio: [u8; 3] = std::array::from_fn(|k| (img.rgb.iter().skip(k).step_by(3 * 97).map(|v| *v as u64).sum::<u64>() / (img.rgb.len() / 3).div_ceil(97).max(1) as u64) as u8);
    atlas.chunks_exact_mut(3).for_each(|c| c.copy_from_slice(&medio));
    let mut out = MallaTexturizada { ancho: w, alto: h, ..Default::default() };
    for q in &trozos {
        let salto = q.pos - q.min;
        let mut nuevo: FxHashMap<u32, u32> = Default::default();
        for &c in &q.caras {
            let f = &t.indices[3 * c as usize..3 * c as usize + 3];
            let uv = [0, 1, 2].map(|k| p[f[k] as usize].truncate() + salto);
            // Con su margen, que ya estaba pintado en la imagen de antes.
            rasteriza(uv, w, h, MARGEN as f32 - 0.5, |x, y, _| {
                let (a, b) = (x as i64 - salto.x as i64, y as i64 - salto.y as i64);
                if a < 0 || b < 0 || a >= img.w as i64 || b >= img.h as i64 { return }
                let (i, j) = (3 * (b as usize * img.w + a as usize), 3 * (y * w + x));
                atlas[j..j + 3].copy_from_slice(&img.rgb[i..i + 3]);
            });
            for (k, i) in f.iter().enumerate() {
                out.indices.push(*nuevo.entry(*i).or_insert_with(|| {
                    out.posiciones.push(t.posiciones[*i as usize]);
                    out.uv.push([uv[k].x / w as f32, uv[k].y / h as f32]);
                    out.posiciones.len() as u32 - 1
                }));
            }
        }
    }
    let jpg = crate::glb::jpeg(&atlas, w, h, calidad(jpg)).ok()?;
    Some((out, jpg))
}

/// `esc_modelo_recorta`. Devuelve cuántos triángulos se han quitado, contando los partidos por lo que les falta.
pub fn recorta_esc3d(entrada: &Path, queda: &Mesh, margen: f32, salida: &Path) -> Result<u32, String> {
    let (t, jpg) = MallaTexturizada::lee_esc3d(&std::fs::read(entrada).map_err(|e| e.to_string())?).ok_or("el modelo con fotos no se puede leer")?;
    let r = recorta_modelo(&t, queda, if margen > 0.0 { margen } else { 0.01 });
    if r.indices.is_empty() { return Err("no quedaría nada: ¿es la malla de este modelo?".into()) }
    let area = |t: &MallaTexturizada| t.indices.chunks_exact(3).map(|f| { let p = [0, 1, 2].map(|k| Vec3::from(t.posiciones[f[k] as usize])); 0.5 * (p[1] - p[0]).cross(p[2] - p[0]).length() as f64 }).sum::<f64>();
    let quitado = 1.0 - area(&r) / area(&t).max(1e-12);
    let b = match recompacta(&r, &jpg) {
        // Volver a comprimir la imagen le quita algo: solo si de verdad ocupa menos.
        Some((n, j)) if j.len() < jpg.len() => n.esc3d(&j),
        _ => r.esc3d(&jpg),
    };
    guarda(salida, &b)?;
    Ok((quitado.max(0.0) * (t.indices.len() / 3) as f64).round() as u32)
}

/// La calidad con la que se guardó un JPEG, por su primera tabla. Volver a guardarlo igual casi no pierde ni engorda.
fn calidad(jpg: &[u8]) -> u8 {
    let tabla = |b: &[u8]| -> Option<Vec<u8>> { let i = b.windows(2).position(|w| w == [0xff, 0xdb])?; b.get(i + 5..i + 69).map(<[u8]>::to_vec) };
    let Some(t) = tabla(jpg) else { return 92 };
    (50..=100u8).min_by_key(|&q| crate::glb::jpeg(&[128; 192], 8, 8, q).ok().and_then(|j| tabla(&j)).map_or(u32::MAX, |u| u.iter().zip(&t).map(|(a, b)| a.abs_diff(*b) as u32).sum())).unwrap_or(92)
}

/// Hasta dónde se busca, en la malla de antes, lo que se movió junto a un vértice del modelo (m).
const JUNTO: f32 = 0.02;

/// Mueve el modelo con fotos como se movió la malla de `antes` a `ahora`: los mismos vértices, en el mismo orden. La imagen no cambia.
pub fn mueve_modelo(t: &mut MallaTexturizada, antes: &Mesh, ahora: &Mesh) {
    let c = Cubos::nuevo(antes, JUNTO);
    // Solo depende del sitio: los vértices repetidos en una costura de la imagen van juntos y no se abre.
    t.posiciones.par_iter_mut().for_each(|p| {
        let v = Vec3::from(*p);
        let Some((j, b, d)) = c.cercano(v) else { return };
        let m: Vec3 = (0..3).map(|k| { let i = antes.indices[3 * j + k]; (punto(ahora, i) - punto(antes, i)) * b[k] }).sum();
        // Lo que está algo apartado de la malla, cada vez menos: sin escalón donde deja de haber.
        *p = (v + m * (2.0 - 2.0 * d / JUNTO).min(1.0)).to_array();
    });
}

/// `esc_modelo_mueve`.
pub fn mueve_esc3d(entrada: &Path, antes: &Mesh, ahora: &Mesh, salida: &Path) -> Result<(), String> {
    if antes.positions.len() != ahora.positions.len() || antes.indices.is_empty() || antes.indices != ahora.indices { return Err("las dos mallas tienen que ser la misma, movida".into()) }
    let (mut t, jpg) = MallaTexturizada::lee_esc3d(&std::fs::read(entrada).map_err(|e| e.to_string())?).ok_or("el modelo con fotos no se puede leer")?;
    mueve_modelo(&mut t, antes, ahora);
    guarda(salida, &t.esc3d(&jpg))
}

/// `esc_modelo_escala`.
pub fn escala_esc3d(entrada: &Path, escala: f32, salida: &Path) -> Result<(), String> {
    if !(escala.is_finite() && escala > 1e-4 && escala < 1e4) { return Err("escala no válida".into()) }
    let (mut t, jpg) = MallaTexturizada::lee_esc3d(&std::fs::read(entrada).map_err(|e| e.to_string())?).ok_or("el modelo con fotos no se puede leer")?;
    t.posiciones.iter_mut().flatten().for_each(|x| *x *= escala);
    guarda(salida, &t.esc3d(&jpg))
}

/// Entero o nada: si falla a medias, el archivo de antes sigue como estaba.
fn guarda(salida: &Path, b: &[u8]) -> Result<(), String> {
    let tmp = salida.with_extension("parte");
    std::fs::write(&tmp, b).and_then(|_| std::fs::rename(&tmp, salida)).map_err(|e| e.to_string())
}

/// La malla sin lo marcado.
pub fn quita(m: &Mesh, marcas: &[u8]) -> Mesh {
    let (mut out, mut de) = (Mesh::default(), vec![u32::MAX; m.positions.len()]);
    let color = m.colors.len() == m.positions.len();
    for (t, _) in m.indices.chunks_exact(3).zip(marcas).filter(|t| *t.1 == 0) {
        for &i in t {
            let i = i as usize;
            if de[i] == u32::MAX {
                de[i] = out.positions.len() as u32;
                out.positions.push(m.positions[i]);
                if color { out.colors.push(m.colors[i]) }
            }
            out.indices.push(de[i]);
        }
    }
    out.recompute_normals();
    out
}

// ───────────────────────────── Trozos ─────────────────────────────

/// La superficie en triángulos pequeños, para medir anchuras aunque la malla venga aligerada, con triángulos de un metro.
struct Fina {
    /// Triángulo de la malla del que sale cada uno.
    de: Vec<u32>,
    centro: Vec<Vec3>,
    normal: Vec<Vec3>,
    area: Vec<f32>,
    /// Vecino por cada lado; `u32::MAX` = borde.
    vecinas: Vec<[u32; 3]>,
    /// Lado medio (m).
    paso: f32,
}

/// Lo más fino que se parte: de sobra para ver un cuello, y una casa entera sigue cabiendo en memoria.
const FINOS: f32 = 1_500_000.0;

impl Fina {
    fn nueva(m: &Mesh) -> Self {
        let area: f32 = m.indices.par_chunks_exact(3).map(|t| 0.5 * cruz(m, t).length()).sum();
        let lado = (area / FINOS * 2.3).sqrt().max(0.02);
        Self::con_lado(m, &|_| lado)
    }

    /// `lado`: lo más largo que puede quedar un lado, según dónde esté su punto medio.
    fn con_lado(m: &Mesh, lado: &dyn Fn(Vec3) -> f32) -> Self {
        // Vértices en el mismo sitio, uno solo: una malla con cantos partidos no está rota.
        let mut sitio: FxHashMap<IVec3, u32> = Default::default();
        let mut pos: Vec<Vec3> = vec![];
        let ix: Vec<u32> = {
            let v: Vec<u32> = m.positions.iter().map(|p| *sitio.entry((Vec3::from(*p) * 1e4).round().as_ivec3()).or_insert_with(|| { pos.push((*p).into()); pos.len() as u32 - 1 })).collect();
            m.indices.iter().map(|i| v[*i as usize]).collect()
        };
        // Se parte por el lado más largo mientras pase de `lado`; el punto medio de un lado es el mismo para los dos que lo comparten, así que no se abre nada.
        let mut medio: FxHashMap<(u32, u32), u32> = Default::default();
        let (mut de, mut tri) = (vec![], Vec::<[u32; 3]>::new());
        for (j, t) in ix.chunks_exact(3).enumerate() {
            let mut pila = vec![[t[0], t[1], t[2]]];
            while let Some(t) = pila.pop() {
                let l = [0, 1, 2].map(|k| pos[t[k] as usize].distance_squared(pos[t[(k + 1) % 3] as usize]));
                // Con el índice del lado para desempatar igual en los dos triángulos.
                let k = (0..3).max_by(|&a, &b| l[a].total_cmp(&l[b]).then_with(|| (t[a].min(t[(a + 1) % 3]), t[a].max(t[(a + 1) % 3])).cmp(&(t[b].min(t[(b + 1) % 3]), t[b].max(t[(b + 1) % 3]))))).unwrap();
                let (a, b, c) = (t[k], t[(k + 1) % 3], t[(k + 2) % 3]);
                if l[k] <= lado((pos[a as usize] + pos[b as usize]) * 0.5).powi(2) {
                    de.push(j as u32);
                    tri.push(t);
                    continue;
                }
                let n = *medio.entry((a.min(b), a.max(b))).or_insert_with(|| { let p = (pos[a as usize] + pos[b as usize]) * 0.5; pos.push(p); pos.len() as u32 - 1 });
                pila.extend([[a, n, c], [n, b, c]]);
            }
        }
        // Un lado partido solo por uno de los dos: se busca su vecino por el lado grande.
        let plano: Vec<u32> = tri.iter().flatten().copied().collect();
        let mut vecinas = crate::atlas::vecinas(&plano);
        let mut abiertos: FxHashMap<(u32, u32), (u32, u8)> = Default::default();
        for (f, v) in vecinas.iter().enumerate() {
            for k in 0..3 { if v[k] == u32::MAX { let (a, b) = (tri[f][k], tri[f][(k + 1) % 3]); abiertos.insert((a.min(b), a.max(b)), (f as u32, k as u8)); } }
        }
        let padre: FxHashMap<u32, (u32, u32)> = medio.iter().map(|(l, n)| (*n, *l)).collect();
        let mut une = vec![];
        for (&(a, b), &(f, k)) in &abiertos {
            // ¿Es la mitad de un lado mayor que también está abierto?
            for (n, o) in [(a, b), (b, a)] {
                let (mut n, mut veces) = (n, 0);
                while let Some(&(p, q)) = padre.get(&n) {
                    if p != o && q != o { break }
                    if let Some(&(g, _)) = abiertos.get(&(p, q)) { une.push((f, k, g)); break }
                    // Sube otro nivel por el extremo que no es el común.
                    n = if p == o { q } else { p };
                    veces += 1;
                    if veces > 40 { break }
                }
            }
        }
        for (f, k, g) in une {
            vecinas[f as usize][k as usize] = g;
            if let Some(l) = vecinas[g as usize].iter_mut().find(|l| **l == u32::MAX) { *l = f }
        }
        let c = |t: &[u32; 3]| (pos[t[0] as usize] + pos[t[1] as usize] + pos[t[2] as usize]) / 3.0;
        let n = |t: &[u32; 3]| (pos[t[1] as usize] - pos[t[0] as usize]).cross(pos[t[2] as usize] - pos[t[0] as usize]);
        let area: Vec<f32> = tri.par_iter().map(|t| 0.5 * n(t).length()).collect();
        let paso = (area.iter().sum::<f32>() / area.len().max(1) as f32 * 2.3).sqrt().max(1e-5);
        Self { de, centro: tri.par_iter().map(c).collect(), normal: tri.par_iter().map(|t| n(t).normalize_or_zero()).collect(), area, vecinas, paso }
    }

    /// Normales medias de alrededor, para que el ruido no parezca un canto.
    fn suaves(&self, vueltas: usize) -> Vec<Vec3> {
        let mut n: Vec<Vec3> = self.normal.iter().zip(&self.area).map(|(n, a)| *n * *a).collect();
        for _ in 0..vueltas {
            n = (0..n.len()).into_par_iter().map(|i| self.vecinas[i].iter().filter(|v| **v != u32::MAX).fold(n[i], |s, v| s + n[*v as usize])).collect();
        }
        n.into_par_iter().map(Vec3::normalize_or_zero).collect()
    }

    /// Distancia por la superficie al borde más cercano. También son borde los lados que `canto` dice.
    fn anchura(&self, canto: &(dyn Fn(usize, usize) -> bool + Sync)) -> Vec<f32> {
        let n = self.de.len();
        let mut d = vec![f32::MAX; n];
        let mut cola = std::collections::BinaryHeap::new();
        let clave = |d: f32| std::cmp::Reverse((d * 1e6) as u64);
        for f in 0..n {
            if self.vecinas[f].iter().any(|v| *v == u32::MAX || canto(f, *v as usize)) {
                d[f] = 0.3 * self.paso;
                cola.push((clave(d[f]), f as u32));
            }
        }
        while let Some((c, f)) = cola.pop() {
            let f = f as usize;
            if c != clave(d[f]) { continue }
            for &g in &self.vecinas[f] {
                if g == u32::MAX { continue }
                let e = d[f] + self.centro[f].distance(self.centro[g as usize]);
                if e < d[g as usize] { d[g as usize] = e; cola.push((clave(e), g)) }
            }
        }
        // Algo sin ningún borde (un objeto cerrado): tan ancho como haga falta.
        d
    }

    /// Zonas anchas separadas por cuellos: dos se unen si el paso entre ellas mide al menos `cuello` veces lo que la más estrecha.
    fn cuencas(&self, d: &[f32], cuello: f32) -> Vec<u32> {
        let n = d.len();
        let mut orden: Vec<u32> = (0..n as u32).collect();
        orden.par_sort_unstable_by(|a, b| d[*b as usize].total_cmp(&d[*a as usize]).then(a.cmp(b)));
        let mut jefe: Vec<u32> = (0..n as u32).collect();
        let mut hecho = vec![false; n];
        fn raiz(j: &mut [u32], mut i: u32) -> u32 {
            while j[i as usize] != i { j[i as usize] = j[j[i as usize] as usize]; i = j[i as usize] }
            i
        }
        for f in orden {
            hecho[f as usize] = true;
            // Va con la vecina más ancha; las demás se unen si el paso no es un cuello. La cima de cada zona es su jefe.
            let mut v: Vec<u32> = self.vecinas[f as usize].iter().filter(|g| **g != u32::MAX && hecho[**g as usize]).map(|g| raiz(&mut jefe, *g)).collect();
            v.sort_unstable_by(|a, b| d[*b as usize].total_cmp(&d[*a as usize]).then(a.cmp(b)));
            v.dedup();
            let Some(&a) = v.first() else { continue };
            jefe[f as usize] = a;
            for &b in &v[1..] { if d[f as usize] >= cuello * d[b as usize] { jefe[b as usize] = a } }
        }
        (0..n as u32).map(|i| raiz(&mut jefe, i)).collect()
    }

    /// De triángulos finos a los de la malla: el que más superficie tenga.
    fn a_la_malla(&self, de: &[u32], triangulos: usize) -> Vec<u32> {
        let mut v: Vec<Vec<(u32, f32)>> = vec![vec![]; triangulos];
        for ((t, c), a) in self.de.iter().zip(de).zip(&self.area) {
            let q = &mut v[*t as usize];
            match q.iter_mut().find(|q| q.0 == *c) { Some(q) => q.1 += a, None => q.push((*c, *a)) }
        }
        v.into_iter().map(|q| q.into_iter().max_by(|a, b| a.1.total_cmp(&b.1)).map_or(0, |q| q.0)).collect()
    }
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct EscSobra {
    pub motivo: u32,
    pub seguro: f32,
    pub area: f32,
    pub distancia: f32,
    pub lejos: f32,
    pub centro: [f32; 3],
    pub minimo: [f32; 3],
    pub maximo: [f32; 3],
    pub triangulos: u32,
}

pub const MOTA: u32 = 1;
pub const SUELTO: u32 = 2;
pub const LEJOS: u32 = 3;
pub const HILACHA: u32 = 4;

/// Lo que parece sobrar. Por triángulo, 0 o el número de su trozo; y los trozos, de más a menos seguro. `foco`: dónde se escaneaba, si se sabe.
pub fn sobrantes(m: &Mesh, foco: Option<Vec3>) -> (Vec<u32>, Vec<EscSobra>) {
    let nt = m.indices.len() / 3;
    if nt == 0 { return (vec![], vec![]) }
    let f = Fina::nueva(m);
    let n = f.de.len();
    let ancho = f.anchura(&|_, _| false);
    let zona = f.cuencas(&ancho, 0.35);
    // Por zona: superficie, borde y a qué pieza unida pertenece.
    let mut pieza = vec![u32::MAX; n];
    let mut pila = vec![];
    for i in 0..n {
        if pieza[i] != u32::MAX { continue }
        pieza[i] = i as u32;
        pila.push(i as u32);
        while let Some(a) = pila.pop() { for &b in &f.vecinas[a as usize] { if b != u32::MAX && pieza[b as usize] == u32::MAX { pieza[b as usize] = i as u32; pila.push(b) } } }
    }
    #[derive(Default, Clone)]
    struct Zona { area: f32, borde: f32, cima: f32, suma: Vec3, lo: Vec3, hi: Vec3, pieza: u32, caras: Vec<u32> }
    let mut z: FxHashMap<u32, Zona> = Default::default();
    for i in 0..n {
        let q = z.entry(zona[i]).or_insert_with(|| Zona { lo: Vec3::MAX, hi: Vec3::MIN, pieza: pieza[i], ..Default::default() });
        q.area += f.area[i];
        q.cima = q.cima.max(ancho[i].min(100.0));
        q.suma += f.centro[i] * f.area[i];
        (q.lo, q.hi) = (q.lo.min(f.centro[i]), q.hi.max(f.centro[i]));
        q.borde += f.vecinas[i].iter().filter(|v| **v == u32::MAX).count() as f32 * f.paso;
        q.caras.push(i as u32);
    }
    let mut zonas: Vec<Zona> = z.into_values().collect();
    zonas.sort_by(|a, b| b.area.total_cmp(&a.area).then(a.caras[0].cmp(&b.caras[0])));
    let total: f32 = zonas.iter().map(|z| z.area).sum();
    // Cuál es el conjunto principal. No basta la zona mayor: un techo visto por una puerta puede tener más superficie que la mesa que se quería. Se juntan las
    // zonas cercanas y manda el grupo con más superficie y más variada; lo que se ve por un hueco suele ser un plano. Si se sabe dónde se escaneaba, el de ahí.
    let lado = (0.12 * zonas[0].area.sqrt()).clamp(0.02, 0.35);
    let mut grupo: Vec<usize> = (0..zonas.len()).collect();
    fn cima(j: &[usize], mut i: usize) -> usize { while j[i] != i { i = j[i] } i }
    let mut celdas: FxHashMap<IVec3, usize> = Default::default();
    for (i, z) in zonas.iter().enumerate() {
        for p in z.caras.iter().step_by((z.caras.len() / 20_000).max(1)).map(|c| f.centro[*c as usize]) {
            let c = (p / lado).floor().as_ivec3();
            for o in 0..27 {
                if let Some(&j) = celdas.get(&(c + IVec3::new(o % 3 - 1, o / 3 % 3 - 1, o / 9 - 1))) { let (a, b) = (cima(&grupo, i), cima(&grupo, j)); if a != b { grupo[a.max(b)] = a.min(b) } }
            }
            celdas.insert(c, i);
        }
    }
    let mut notas: std::collections::BTreeMap<usize, (f32, [f32; 6], f32)> = Default::default();
    for (i, z) in zonas.iter().enumerate() {
        let q = notas.entry(cima(&grupo, i)).or_insert((0.0, [0.0; 6], f32::MAX));
        for &c in &z.caras {
            let (n, a) = (f.normal[c as usize], f.area[c as usize]);
            q.0 += a;
            for (s, v) in q.1.iter_mut().zip([n.x * n.x, n.y * n.y, n.z * n.z, n.x * n.y, n.x * n.z, n.y * n.z]) { *s += a * v }
            if let Some(p) = foco { q.2 = q.2.min(p.distance_squared(f.centro[c as usize])) }
        }
    }
    let nota = |q: &(f32, [f32; 6], f32)| {
        // Parte de las normales que no van en la dirección principal: 0 en un plano, 2/3 en una bola.
        let m = glam::Mat3::from_cols(Vec3::new(q.1[0], q.1[3], q.1[4]), Vec3::new(q.1[3], q.1[1], q.1[5]), Vec3::new(q.1[4], q.1[5], q.1[2])) * (1.0 / q.0.max(1e-9));
        let mut v = Vec3::new(1.0, 0.9, 0.8);
        for _ in 0..30 { v = (m * v).normalize_or(Vec3::X) }
        q.0 * (0.1 + (1.0 - (m * v).length()).max(0.0)) / if foco.is_some() { 1.0 + 4.0 * q.2 } else { 1.0 }
    };
    let mejor = notas.iter().map(|(g, q)| (nota(q), *g)).max_by(|a, b| a.0.total_cmp(&b.0)).unwrap();
    let del_mejor: Vec<bool> = (0..zonas.len()).map(|i| cima(&grupo, i) == mejor.1).collect();
    // Primero la mayor del grupo bueno; las demás, por tamaño.
    let primera = del_mejor.iter().position(|b| *b).unwrap();
    // Cuánto compite cada zona con el conjunto. Las de su mismo grupo, unidas por un cuello, por lo que miden ellas.
    let mut rival: Vec<f32> = (0..zonas.len()).map(|i| if del_mejor[i] { zonas[i].area / zonas[primera].area } else { nota(&notas[&cima(&grupo, i)]) / mejor.0 }).collect();
    let z = zonas.remove(primera);
    zonas.insert(0, z);
    let r = rival.remove(primera);
    rival.insert(0, r);
    let escala = zonas[0].area.sqrt();
    let cerca = (0.08 * escala).clamp(0.02, 0.25);
    let muestra = |z: &Zona, n: usize| -> Vec<Vec3> { let k = (z.caras.len() / n).max(1); z.caras.iter().step_by(k).map(|c| f.centro[*c as usize]).collect() };
    let mut es = vec![false; zonas.len()];
    es[0] = true;
    let mut puntos = muestra(&zonas[0], 60_000);
    let mut rejilla = HashGrid::new(&puntos, cerca);
    // De mayor a menor, y otra vuelta mientras entre algo: lo que solo toca a uno que ha entrado después.
    for _ in 0..4 {
        let antes = es.iter().filter(|e| **e).count();
        for i in 1..zonas.len() {
            let z = &zonas[i];
            if es[i] || z.area < 0.002 * escala * escala { continue }
            // Cuánto de la zona queda junto al conjunto, y a lo largo de cuánto se tocan. Un objeto sobre la mesa toca casi entero; media sala, por una línea de
            // metros; la pared de otra habitación, por un cuello.
            let v = muestra(z, 1500);
            let junto = v.par_iter().filter(|p| rejilla.nearest_within(&puntos, **p, cerca).is_some()).count() as f32 / v.len() as f32;
            // Alrededor de un cuello también cae dentro un semicírculo.
            let contacto = junto * z.area / cerca - 1.5 * cerca;
            if junto > if z.pieza == zonas[0].pieza { 0.3 } else { 0.6 } || contacto > 0.5 * z.area.sqrt() {
                es[i] = true;
                puntos.extend(muestra(z, 20_000));
                rejilla = HashGrid::new(&puntos, cerca);
            }
        }
        if es.iter().filter(|e| **e).count() == antes { break }
    }
    // Una tira estrecha que sale del conjunto y se aleja no es conjunto: es lo que se vio por el hueco de una puerta. Se corta donde deja de estar junto a algo ancho.
    let hondo = (0.07 * escala).clamp(0.015, 0.25);
    let mut lejania = vec![f32::MAX; n];
    let mut cola = std::collections::BinaryHeap::new();
    let clave = |d: f32| std::cmp::Reverse((d * 1e6) as u64);
    for (z, _) in zonas.iter().zip(&es).filter(|z| *z.1) {
        // Si la zona entera es estrecha (la pata de una silla), su parte más ancha.
        let h = hondo.min(0.6 * z.cima);
        for &c in &z.caras { if ancho[c as usize] >= h { lejania[c as usize] = 0.0; cola.push((clave(0.0), c)) } }
    }
    let mut suya = vec![false; n];
    zonas.iter().zip(&es).filter(|z| *z.1).for_each(|(z, _)| z.caras.iter().for_each(|c| suya[*c as usize] = true));
    while let Some((c, a)) = cola.pop() {
        let a = a as usize;
        if c != clave(lejania[a]) { continue }
        for &b in &f.vecinas[a] {
            if b == u32::MAX || !suya[b as usize] { continue }
            let e = lejania[a] + f.centro[a].distance(f.centro[b as usize]);
            if e < lejania[b as usize] { lejania[b as usize] = e; cola.push((clave(e), b)) }
        }
    }
    let mut colas: Vec<u32> = vec![];
    for (z, _) in zonas.iter_mut().zip(&es).filter(|z| *z.1) {
        let (se_va, queda): (Vec<u32>, Vec<u32>) = z.caras.iter().partition(|c| lejania[**c as usize] > 3.0 * hondo);
        z.caras = queda;
        colas.extend(se_va);
    }
    let resume = |caras: Vec<u32>, pieza: u32| -> Zona {
        let mut q = Zona { lo: Vec3::MAX, hi: Vec3::MIN, pieza, ..Default::default() };
        for &c in &caras {
            let i = c as usize;
            q.area += f.area[i];
            q.cima = q.cima.max(ancho[i].min(100.0));
            q.suma += f.centro[i] * f.area[i];
            (q.lo, q.hi) = (q.lo.min(f.centro[i]), q.hi.max(f.centro[i]));
            q.borde += f.vecinas[i].iter().filter(|v| **v == u32::MAX).count() as f32 * f.paso;
        }
        q.caras = caras;
        q
    };
    for (z, _) in zonas.iter_mut().zip(&es).filter(|z| *z.1) { *z = resume(std::mem::take(&mut z.caras), z.pieza) }
    // Las tiras, por trozos unidos.
    let mut es_cola = vec![false; n];
    colas.iter().for_each(|c| es_cola[*c as usize] = true);
    for &c in &colas {
        if !es_cola[c as usize] { continue }
        es_cola[c as usize] = false;
        let (mut pila, mut caras) = (vec![c], vec![]);
        while let Some(a) = pila.pop() { caras.push(a); for &b in &f.vecinas[a as usize] { if b != u32::MAX && es_cola[b as usize] { es_cola[b as usize] = false; pila.push(b) } } }
        zonas.push(resume(caras, pieza[c as usize]));
        es.push(false);
        rival.push(0.0);
    }
    // Lo que manda para medir distancias: el conjunto sin sus tiras.
    let puntos: Vec<Vec3> = zonas.iter().zip(&es).filter(|z| *z.1).flat_map(|(z, _)| { let k = (z.caras.len() / 60_000).max(1); z.caras.iter().step_by(k).filter(|c| lejania[**c as usize] <= hondo).map(|c| f.centro[*c as usize]).collect::<Vec<_>>() }).collect();
    let (medio, tam) = { let (mut c, mut a, mut lo, mut hi) = (Vec3::ZERO, 0.0, Vec3::MAX, Vec3::MIN); zonas.iter().zip(&es).filter(|z| *z.1).for_each(|(z, _)| { c += z.suma; a += z.area; lo = lo.min(z.lo); hi = hi.max(z.hi) }); (c / a.max(1e-9), hi - lo) };
    // Envolvente del conjunto: hasta dónde llega en muchas direcciones, sin hacer caso del 0,5 % que más sobresale. Lo de otra habitación queda fuera; una mesa
    // o una lámpara, dentro, por sueltas que parezcan.
    let caras: Vec<(Vec3, f32)> = (0..192).into_par_iter().map(|i| {
        // Repartidas por igual en la esfera (espiral de Fibonacci).
        let (y, a) = (1.0 - 2.0 * (i as f32 + 0.5) / 192.0, i as f32 * 2.399_963);
        let q = (1.0 - y * y).sqrt();
        let d = Vec3::new(q * a.cos(), y, q * a.sin());
        let mut v: Vec<f32> = puntos.iter().step_by((puntos.len() / 40_000).max(1)).map(|p| p.dot(d)).collect();
        if v.is_empty() { return (d, f32::MAX) }
        let k = (v.len() * 995 / 1000).min(v.len() - 1);
        (d, *v.select_nth_unstable_by(k, f32::total_cmp).1)
    }).collect();
    let fuera = |p: Vec3| caras.iter().map(|(d, t)| p.dot(*d) - t).fold(f32::MIN, f32::max);
    // Lo demás, junto lo que se toca: la pared y el techo de la otra habitación son un solo trozo.
    let mut de_zona = vec![u32::MAX; n];
    for (i, z) in zonas.iter().enumerate() { if !es[i] { z.caras.iter().for_each(|c| de_zona[*c as usize] = i as u32) } }
    let mut jefe: Vec<usize> = (0..zonas.len()).collect();
    fn raiz(j: &[usize], mut i: usize) -> usize { while j[i] != i { i = j[i] } i }
    for i in 0..n {
        for &v in &f.vecinas[i] {
            if v == u32::MAX || de_zona[i] == u32::MAX || de_zona[v as usize] == u32::MAX { continue }
            let (a, b) = (raiz(&jefe, de_zona[i] as usize), raiz(&jefe, de_zona[v as usize] as usize));
            jefe[a.max(b)] = a.min(b);
        }
    }
    // Y lo que está fuera de la envolvente y casi se toca: un techo visto por una puerta llega hecho jirones.
    let mut celdas: FxHashMap<IVec3, usize> = Default::default();
    for i in 0..zonas.len() {
        if es[i] { continue }
        let v = muestra(&zonas[i], 400);
        if v.iter().filter(|p| fuera(**p) > 0.03 * tam.max_element()).count() * 2 < v.len() { continue }
        for p in v {
            let c = (p / cerca).floor().as_ivec3();
            for o in 0..27 {
                let q = c + IVec3::new(o % 3 - 1, o / 3 % 3 - 1, o / 9 - 1);
                if let Some(&j) = celdas.get(&q) { let (a, b) = (raiz(&jefe, i), raiz(&jefe, j)); jefe[a.max(b)] = a.min(b); }
            }
            celdas.insert(c, i);
        }
    }
    let mut grupos: std::collections::BTreeMap<usize, Vec<usize>> = Default::default();
    (0..zonas.len()).filter(|i| !es[*i]).for_each(|i| grupos.entry(raiz(&jefe, i)).or_default().push(i));
    // Muchos puntos sueltos: distancia al conjunto con una muestra de los dos.
    let conjunto: Vec<Vec3> = puntos.iter().step_by((puntos.len() / 8000).max(1)).copied().collect();
    let grano = f.paso.max((total / conjunto.len().max(1) as f32).sqrt());
    let mut v: Vec<(EscSobra, Vec<usize>)> = grupos.into_values().map(|g| {
        let area: f32 = g.iter().map(|i| zonas[*i].area).sum();
        let borde: f32 = g.iter().map(|i| zonas[*i].borde).sum();
        let c = g.iter().map(|i| zonas[*i].suma).sum::<Vec3>() / area.max(1e-9);
        let (lo, hi) = g.iter().fold((Vec3::MAX, Vec3::MIN), |b, i| (b.0.min(zonas[*i].lo), b.1.max(zonas[*i].hi)));
        let ps: Vec<Vec3> = g.iter().flat_map(|i| muestra(&zonas[*i], 150)).collect();
        let d2: Vec<f32> = ps.par_iter().map(|p| conjunto.iter().map(|q| q.distance_squared(*p)).fold(f32::MAX, f32::min)).collect();
        let distancia = (d2.iter().copied().fold(f32::MAX, f32::min).sqrt() - grano).max(0.0);
        let mut o: Vec<f32> = d2.iter().map(|d| d.sqrt()).collect();
        o.sort_by(f32::total_cmp);
        let unido = g.iter().any(|i| zonas[*i].pieza == zonas[0].pieza);
        let deshilachado = borde / (area.max(1e-9) * 12.57).sqrt();
        let sube = |v: f32, a: f32, b: f32| ((v - a) / (b - a)).clamp(0.0, 1.0);
        // Qué parte cae fuera de la envolvente, y cuánto se aparta la mitad del trozo, frente a lo que mide el conjunto.
        let mide = tam.max_element().max(0.05);
        let v: Vec<f32> = ps.iter().map(|p| fuera(*p) / mide).collect();
        let sale = v.iter().filter(|v| **v > 0.03).count() as f32 / v.len() as f32;
        // «Lejos» son metros: una silla a 30 cm de la mesa no lo está. En algo de sobremesa, en proporción.
        let aparta = o[o.len() / 2] / (0.6 * mide).clamp(0.05, 1.2);
        let mota = area < (3e-4 * escala * escala).clamp(5e-5, 0.01);
        // Algo grande puede ser la otra mitad del escaneo, salvo que haya mucho aire en medio.
        let pequeno = 1.0 - sube(area / total, 0.05, 0.3) * if distancia > 0.5 * (0.6 * mide).clamp(0.05, 1.2) { 0.3 } else { 1.0 };
        let (motivo, seguro) = if mota && !unido && sale < 0.5 {
            // Pegada a algo puede ser un trozo de ese algo, mal unido: solo si es ínfima.
            (MOTA, if distancia > 0.5 * cerca || area < 0.1 * (3e-4 * escala * escala).clamp(5e-5, 0.01) { 0.95 } else { 0.4 })
        } else if mota && sale < 0.5 {
            // Una punta del borde: quitarla da igual, y dejarla también.
            (LEJOS, 0.0)
        } else if sale >= 0.5 {
            (LEJOS, (0.3 + 0.6 * sube(aparta, 0.5, 1.2)) * (0.85 + 0.15 * sube(deshilachado, 1.5, 4.0)) * (0.4 + 0.6 * pequeno))
        } else if !unido {
            // Dentro y suelto: un mueble que no se unió, o algo flotando. Lo decide quien mira.
            (SUELTO, (0.25 + 0.2 * sube(distancia, 0.03 * mide, 0.15 * mide)) * pequeno)
        } else {
            (LEJOS, 0.0)
        };
        // Si compite con el conjunto, quizá sea lo que se quería: se propone, pero sin marcar.
        let compite = g.iter().map(|i| rival[*i]).fold(0.0, f32::max) > 0.5 && motivo != MOTA;
        let seguro = if compite { seguro.min(0.45) } else { seguro };
        (EscSobra { motivo, seguro: seguro.clamp(0.0, 1.0), area, distancia, lejos: c.distance(medio), centro: c.to_array(), minimo: lo.to_array(), maximo: hi.to_array(), triangulos: 0 }, g)
    }).filter(|(s, _)| s.seguro >= 0.25).collect();
    // Las motas pueden ser miles: van juntas, las claras y las dudosas.
    for claras in [true, false] {
        let (m, resto): (Vec<_>, Vec<_>) = v.into_iter().partition(|(s, _)| s.motivo == MOTA && (s.seguro >= 0.5) == claras);
        v = resto;
        if m.is_empty() { continue }
        let area: f32 = m.iter().map(|m| m.0.area).sum();
        let c = m.iter().map(|m| Vec3::from(m.0.centro) * m.0.area).sum::<Vec3>() / area.max(1e-12);
        let (lo, hi) = m.iter().fold((Vec3::MAX, Vec3::MIN), |b, m| (b.0.min(m.0.minimo.into()), b.1.max(m.0.maximo.into())));
        let distancia = m.iter().map(|m| m.0.distancia).fold(f32::MAX, f32::min);
        v.push((EscSobra { motivo: MOTA, seguro: if claras { 0.95 } else { 0.4 }, area, distancia, lejos: c.distance(medio), centro: c.to_array(), minimo: lo.to_array(), maximo: hi.to_array(), triangulos: 0 }, m.into_iter().flat_map(|m| m.1).collect()));
    }
    v.sort_by(|a, b| b.0.seguro.total_cmp(&a.0.seguro).then(b.0.area.total_cmp(&a.0.area)));
    let mut num = vec![0u32; n];
    for (k, (_, g)) in v.iter().enumerate() { for i in g { zonas[*i].caras.iter().for_each(|c| num[*c as usize] = k as u32 + 1) } }
    let mut t = f.a_la_malla(&num, nt);
    let mut v: Vec<EscSobra> = v.into_iter().map(|v| v.0).collect();
    // Al final de la lista: siempre son las menos seguras.
    for mut h in hilachas(m, tam.max_element()) {
        h.0.lejos = medio.distance(h.0.centro.into());
        if h.1.iter().any(|j| t[*j as usize] > 0) { continue }
        v.push(h.0);
        h.1.iter().for_each(|j| t[*j as usize] = v.len() as u32);
    }
    t.iter().filter(|t| **t > 0).for_each(|k| v[*k as usize - 1].triangulos += 1);
    (t, v)
}

/// Una pieza delgada y cerrada: dos caras muy juntas que se dan la espalda.
struct Delgada {
    /// Triángulos de la malla.
    tri: Vec<u32>,
    area: f32,
    centro: Vec3,
    lo: Vec3,
    hi: Vec3,
    /// Cuántos sitios la sujetan, y a lo largo de cuánto en total (m).
    apoyos: u32,
    contacto: f32,
    /// Lo que se aparta cada cara de las de su lado a menos de un grueso (grados). En un tablero o una pantalla, casi nada.
    arrugas: f32,
}

/// Las piezas delgadas de menos de `grueso` de grosor.
fn delgadas(m: &Mesh, grueso: f32) -> Vec<Delgada> {
    let paso = 0.4 * grueso;
    // Puntos por toda la superficie, con su normal, en cubos de `grueso`.
    let mut red: FxHashMap<IVec3, Vec<(Vec3, Vec3)>> = Default::default();
    let celda = |p: Vec3| (p / grueso).floor().as_ivec3();
    for t in m.indices.chunks_exact(3) {
        let q = [0, 1, 2].map(|k| punto(m, t[k]));
        let n = (q[1] - q[0]).cross(q[2] - q[0]).normalize_or_zero();
        let l = q[0].distance(q[1]).max(q[1].distance(q[2])).max(q[2].distance(q[0]));
        let k = (l / paso).ceil().max(1.0) as usize;
        for i in 0..k { for j in 0..k - i {
            let (a, b) = ((i as f32 + 1.0 / 3.0) / k as f32, (j as f32 + 1.0 / 3.0) / k as f32);
            let p = q[0] * (1.0 - a - b) + q[1] * a + q[2] * b;
            red.entry(celda(p)).or_default().push((p, n));
        } }
    }
    // Hacia dentro, lo que hay hasta la otra cara.
    let grosor = |p: Vec3, n: Vec3| -> f32 {
        let c = celda(p);
        let mut g = f32::MAX;
        for o in 0..27 {
            for (q, m) in red.get(&(c + IVec3::new(o % 3 - 1, o / 3 % 3 - 1, o / 9 - 1))).into_iter().flatten() {
                if n.dot(*m) > -0.3 { continue }
                let w = *q - p;
                let t = -w.dot(n);
                if t > 0.0025 && t < g && (w + n * t).length() < 0.8 * paso { g = t }
            }
        }
        g
    };
    let marcada: rustc_hash::FxHashSet<IVec3> = red.par_iter().filter(|(_, v)| v.iter().any(|(p, n)| grosor(*p, *n) < grueso)).map(|(c, _)| *c).collect();
    if marcada.is_empty() { return vec![] }
    let junto = |p: Vec3| { let c = celda(p); (0..27).any(|o| marcada.contains(&(c + IVec3::new(o % 3 - 1, o / 3 % 3 - 1, o / 9 - 1)))) };
    let f = Fina::con_lado(m, &|p| if junto(p) { paso } else { 8.0 * grueso });
    let n = f.de.len();
    let g: Vec<f32> = (0..n).into_par_iter().map(|i| if marcada.contains(&celda(f.centro[i])) { grosor(f.centro[i], f.normal[i]) } else { f32::MAX }).collect();
    let mut fina: Vec<bool> = g.iter().map(|g| *g < grueso).collect();
    // Un triángulo suelto no hace pieza: manda la mayoría.
    for _ in 0..3 {
        fina = (0..n).into_par_iter().map(|i| {
            let v = f.vecinas[i].iter().filter(|v| **v != u32::MAX);
            let (si, no) = v.fold((0, 0), |(s, n), v| if fina[*v as usize] { (s + 1, n) } else { (s, n + 1) });
            if si >= 2 { true } else if no >= 2 { false } else { fina[i] }
        }).collect();
    }
    // Los costados de una lámina son anchos hacia dentro, y también son suyos: se crece un poco más de medio grueso y se encoge lo mismo.
    let alcance = |desde: &dyn Fn(usize) -> bool| {
        let mut d = vec![f32::MAX; n];
        let mut cola = std::collections::BinaryHeap::new();
        let clave = |d: f32| std::cmp::Reverse((d * 1e6) as u64);
        for i in 0..n { if desde(i) { d[i] = 0.0; cola.push((clave(0.0), i as u32)) } }
        while let Some((c, a)) = cola.pop() {
            let a = a as usize;
            if c != clave(d[a]) { continue }
            for &b in &f.vecinas[a] {
                if b == u32::MAX { continue }
                let e = d[a] + f.centro[a].distance(f.centro[b as usize]);
                if e < 0.7 * grueso && e < d[b as usize] { d[b as usize] = e; cola.push((clave(e), b)) }
            }
        }
        d
    };
    let crece = alcance(&|i| fina[i]);
    let mengua = alcance(&|i| crece[i] == f32::MAX);
    (0..n).for_each(|i| fina[i] |= mengua[i] == f32::MAX);
    let mut visto = vec![false; n];
    let mut r = vec![];
    for s in 0..n {
        if visto[s] || !fina[s] { continue }
        let (mut c, mut i) = (vec![s as u32], 0);
        visto[s] = true;
        let mut orilla: Vec<Vec3> = vec![];
        while i < c.len() {
            let a = c[i] as usize;
            for &v in &f.vecinas[a] {
                if v == u32::MAX { continue }
                if !fina[v as usize] { orilla.push(f.centro[a]) } else if !visto[v as usize] { visto[v as usize] = true; c.push(v) }
            }
            i += 1;
        }
        let area: f32 = c.iter().map(|j| f.area[*j as usize]).sum();
        if area < 1.5 * grueso * grueso { continue }
        let centro = c.iter().map(|j| f.centro[*j as usize] * f.area[*j as usize]).sum::<Vec3>() / area;
        let (lo, hi) = c.iter().map(|j| f.centro[*j as usize]).fold((Vec3::MAX, Vec3::MIN), |(a, b), p| (a.min(p), b.max(p)));
        if (hi - lo).length() < 1.5 * grueso { continue }
        // Sujeciones: la orilla, por grupos separados.
        let mut quedan = orilla.clone();
        let mut apoyos = 0;
        while let Some(p) = quedan.pop() {
            apoyos += 1;
            let mut pila = vec![p];
            while let Some(p) = pila.pop() { quedan.retain(|q| if q.distance_squared(p) < 2.25 * grueso * grueso { pila.push(*q); false } else { true }) }
        }
        // Cada triángulo, con los de su lado a menos de un grueso: en una pieza hecha a propósito, casi iguales.
        let k = (c.len() / 200).max(1);
        let arr: Vec<f32> = c.iter().step_by(k).map(|j| {
            let (p, n0) = (f.centro[*j as usize], f.normal[*j as usize]);
            let s = c.iter().map(|h| *h as usize).filter(|h| f.centro[*h].distance_squared(p) < grueso * grueso && f.normal[*h].dot(n0) > 0.0).map(|h| f.normal[h] * f.area[h]).sum::<Vec3>().normalize_or(n0);
            s.dot(n0).clamp(-1.0, 1.0).acos().to_degrees()
        }).collect();
        let mut tri: Vec<u32> = c.iter().map(|j| f.de[*j as usize]).collect();
        tri.sort_unstable();
        tri.dedup();
        r.push(Delgada { tri, area, centro, lo, hi, apoyos, contacto: orilla.len() as f32 * paso, arrugas: arr.iter().sum::<f32>() / arr.len() as f32 });
    }
    r
}

/// Lenguas y pellejos delgados que cuelgan de algo por una sola unión, pequeña para lo que miden (con 4 en vez de 3 ya salen piezas finas de verdad). Nunca salen marcados: un asa o un cable a medio escanear mide y
/// se arruga lo mismo (comprobado con la forma exacta), así que solo los distingue quien mira.
fn hilachas(m: &Mesh, mide: f32) -> Vec<(EscSobra, Vec<u32>)> {
    // Es para la malla que se edita, ya aligerada.
    if m.indices.len() / 3 > 400_000 { return vec![] }
    let mut v: Vec<(EscSobra, Vec<u32>)> = delgadas(m, (0.03 * mide).clamp(0.004, 0.02)).into_iter().filter_map(|d| {
        let cuello = d.contacto / d.area.sqrt();
        (d.apoyos == 1 && cuello < 3.0 && d.arrugas > 5.0).then(|| (EscSobra { motivo: HILACHA, seguro: 0.24 - 0.05 * cuello, area: d.area, centro: d.centro.to_array(), minimo: d.lo.to_array(), maximo: d.hi.to_array(), ..Default::default() }, d.tri))
    }).collect();
    v.sort_by(|a, b| b.0.area.total_cmp(&a.0.area));
    v.truncate(40);
    v.sort_by(|a, b| b.0.seguro.total_cmp(&a.0.seguro));
    v
}

/// Lo que se borra al tocar. `None` si no hay malla cerca. Llega hasta donde la superficie se estrecha o dobla, y no más allá de un alcance que crece con
/// `tamano`: así un deslizador lo amplía poco a poco, y solo hace falta mirar lo de alrededor.
pub fn trozo(m: &Mesh, p: Vec3, tamano: f32) -> Option<Vec<bool>> {
    let nt = m.indices.len() / 3;
    let lejos = |t: &[u32]| {
        let q = [0, 1, 2].map(|k| punto(m, t[k]));
        let b = baricentro(p, q[0], q[1], q[2]);
        (q[0] * b[0] + q[1] * b[1] + q[2] * b[2]).distance(p)
    };
    let d: Vec<f32> = m.indices.par_chunks_exact(3).map(lejos).collect();
    let (tocado, cerca) = d.iter().enumerate().min_by(|a, b| a.1.total_cmp(b.1))?;
    if *cerca > 0.05 { return None }
    let t = tamano.clamp(0.0, 1.0);
    if t >= 0.999 {
        // Todo lo unido, con los vértices repetidos en el mismo sitio como uno solo.
        let mut sitio: FxHashMap<IVec3, u32> = Default::default();
        let ix: Vec<u32> = m.indices.iter().map(|i| { let q = (punto(m, *i) * 1e4).round().as_ivec3(); let n = sitio.len() as u32; *sitio.entry(q).or_insert(n) }).collect();
        let v = crate::atlas::vecinas(&ix);
        let mut va = vec![false; nt];
        let mut pila = vec![tocado as u32];
        va[tocado] = true;
        while let Some(a) = pila.pop() { for &b in &v[a as usize] { if b != u32::MAX && !va[b as usize] { va[b as usize] = true; pila.push(b) } } }
        return Some(va);
    }
    let (lo, hi) = m.positions.iter().fold((Vec3::MAX, Vec3::MIN), |b, p| (b.0.min((*p).into()), b.1.max((*p).into())));
    let mide = (hi - lo).length().max(1e-3);
    let corto = (0.08 * mide).min(0.25);
    let alcance = corto * (mide / corto).powf(t);
    // Un poco más de lo que se alcanza, para que el corte no parezca un borde.
    let de: Vec<u32> = (0..nt as u32).filter(|i| d[*i as usize] < 1.25 * alcance + corto).collect();
    let mut trozo = Mesh { indices: de.iter().flat_map(|i| m.indices[3 * *i as usize..3 * *i as usize + 3].iter().copied()).collect(), ..Default::default() };
    let mut nuevo: FxHashMap<u32, u32> = Default::default();
    for i in &mut trozo.indices { let n = nuevo.len() as u32; let k = *nuevo.entry(*i).or_insert(n); if k == n { trozo.positions.push(m.positions[*i as usize]) } *i = k }
    let f = Fina::nueva(&trozo);
    let i = (0..f.de.len()).into_par_iter().filter(|i| de[f.de[*i] as usize] as usize == tocado).min_by(|a, b| f.centro[*a].distance_squared(p).total_cmp(&f.centro[*b].distance_squared(p)))?;
    let n = f.suaves(6);
    let coseno = (35.0 + 50.0 * t).to_radians().cos();
    let ancho = f.anchura(&|a, b| cantos(&f, &n, a, b, coseno));
    let z = f.cuencas(&ancho, 0.4 * (1.0 - t));
    // Distancia por la superficie desde el dedo, sin salir de su zona.
    let mut va = vec![f32::MAX; f.de.len()];
    let mut cola = std::collections::BinaryHeap::new();
    let clave = |d: f32| std::cmp::Reverse((d * 1e6) as u64);
    va[i] = 0.0;
    cola.push((clave(0.0), i as u32));
    while let Some((c, a)) = cola.pop() {
        let a = a as usize;
        if c != clave(va[a]) { continue }
        for &b in &f.vecinas[a] {
            if b == u32::MAX || z[b as usize] != z[i] { continue }
            let e = va[a] + f.centro[a].distance(f.centro[b as usize]);
            if e < va[b as usize] && e <= alcance { va[b as usize] = e; cola.push((clave(e), b)) }
        }
    }
    let mut out = vec![false; nt];
    for (k, v) in f.a_la_malla(&va.iter().map(|v| (*v < f32::MAX) as u32).collect::<Vec<_>>(), de.len()).into_iter().enumerate() { out[de[k] as usize] = v == 1 }
    // Lo tocado, siempre: que el dedo haga algo.
    out[tocado] = true;
    Some(out)
}

/// ¿Hay un canto entre dos vecinos? Las normales suavizadas lo reparten entre varias caras: se compara a un par de pasos de distancia.
fn cantos(f: &Fina, n: &[Vec3], a: usize, b: usize, coseno: f32) -> bool {
    let lejos = |desde: usize, otro: usize| -> usize {
        let dir = f.centro[desde] - f.centro[otro];
        let (mut x, mut antes) = (desde, otro);
        for _ in 0..4 {
            let Some(&y) = f.vecinas[x].iter().filter(|v| **v != u32::MAX && **v as usize != antes).max_by(|p, q| (f.centro[**p as usize] - f.centro[x]).dot(dir).total_cmp(&(f.centro[**q as usize] - f.centro[x]).dot(dir))) else { break };
            (antes, x) = (x, y as usize);
        }
        x
    };
    n[a].dot(n[b]) < 0.985 && n[lejos(a, b)].dot(n[lejos(b, a)]) < coseno
}

/// Lo rodeado en la pantalla. `vp`: proyección × vista.
pub fn lazo(m: &Mesh, vp: Mat4, poligono: &[Vec2], solo_visible: bool) -> Vec<bool> {
    const N: usize = 1024;
    // Pantalla de 0 a 1 con el origen arriba, y w (la distancia hacia delante).
    let v: Vec<Option<(Vec2, f32)>> = m.positions.par_iter().map(|p| {
        let q = vp * Vec3::from(*p).extend(1.0);
        (q.w > 1e-4).then(|| (Vec2::new(0.5 + 0.5 * q.x / q.w, 0.5 - 0.5 * q.y / q.w), q.w))
    }).collect();
    let dentro = |p: Vec2| {
        let mut si = false;
        for k in 0..poligono.len() {
            let (a, b) = (poligono[k], poligono[(k + 1) % poligono.len()]);
            if (a.y > p.y) != (b.y > p.y) && p.x < a.x + (b.x - a.x) * (p.y - a.y) / (b.y - a.y) { si = !si }
        }
        si
    };
    let mut z = vec![f32::MAX; if solo_visible { N * N } else { 0 }];
    if solo_visible {
        const FILAS: usize = 32;
        let t: Vec<[(Vec2, f32); 3]> = m.indices.par_chunks_exact(3).filter_map(|t| Some([v[t[0] as usize]?, v[t[1] as usize]?, v[t[2] as usize]?].map(|q| (q.0 * N as f32, q.1)))).collect();
        z.par_chunks_mut(N * FILAS).enumerate().for_each(|(b, z)| {
            let (y0, y1) = ((b * FILAS) as f32, (b * FILAS + FILAS) as f32);
            for q in &t {
                let (lo, hi) = (q[0].0.min(q[1].0).min(q[2].0), q[0].0.max(q[1].0).max(q[2].0));
                if hi.y < y0 || lo.y >= y1 || hi.x < 0.0 || lo.x >= N as f32 { continue }
                let ar = (q[1].0 - q[0].0).perp_dot(q[2].0 - q[0].0);
                if ar.abs() < 1e-9 { continue }
                for y in lo.y.max(y0) as usize..=hi.y.min(y1 - 1.0) as usize {
                    for x in lo.x.max(0.0) as usize..=hi.x.min(N as f32 - 1.0) as usize {
                        let p = Vec2::new(x as f32 + 0.5, y as f32 + 0.5);
                        let a = (q[1].0 - p).perp_dot(q[2].0 - p) / ar;
                        let c = (q[2].0 - p).perp_dot(q[0].0 - p) / ar;
                        let g = 1.0 - a - c;
                        if a < 0.0 || c < 0.0 || g < 0.0 { continue }
                        let w = 1.0 / (a / q[0].1 + c / q[1].1 + g / q[2].1);
                        let o = &mut z[(y - b * FILAS) * N + x];
                        *o = o.min(w);
                    }
                }
            }
        });
    }
    m.indices.par_chunks_exact(3).map(|t| {
        let Some(q) = (|| Some([v[t[0] as usize]?, v[t[1] as usize]?, v[t[2] as usize]?]))() else { return false };
        let c = (q[0].0 + q[1].0 + q[2].0) / 3.0;
        // La mayor parte dentro, no una esquina.
        let puntos = [c, (c + q[0].0) * 0.5, (c + q[1].0) * 0.5, (c + q[2].0) * 0.5];
        if puntos.iter().filter(|p| dentro(**p)).count() < 3 { return false }
        if !solo_visible { return true }
        let w = 3.0 / (1.0 / q[0].1 + 1.0 / q[1].1 + 1.0 / q[2].1);
        let grande = (q[0].0 - q[1].0).length().max((q[1].0 - q[2].0).length()) * N as f32 > 3.0;
        // Con un poco de alrededor: un triángulo menor que un píxel puede no haber pintado ninguno.
        (if grande { &puntos[..] } else { &puntos[..1] }).iter().any(|p| {
            let (x, y) = ((p.x * N as f32) as isize, (p.y * N as f32) as isize);
            x >= 0 && y >= 0 && x < N as isize && y < N as isize && w <= z[y as usize * N + x as usize] * 1.01 + 0.01 + (q[0].1 - q[1].1).abs().max((q[1].1 - q[2].1).abs())
        })
    }).collect()
}

// ───────────────────────────── Agujeros ─────────────────────────────

use crate::huecos::Parche;

/// Los agujeros que se pueden cerrar, de más a menos seguro, sobre la malla con los vértices repetidos unidos: por una costura o un canto partido no hay agujero.
/// Con ella, qué vértice de `m` es cada uno de los suyos.
fn huecos(m: &Mesh, lado: f32) -> (Mesh, Vec<u32>, Vec<(f32, Parche)>) {
    let lado = if lado > 0.0 { lado.min(0.5) } else { 0.10 };
    let mut sitio: FxHashMap<IVec3, u32> = Default::default();
    let mut u = Mesh::default();
    let mut vuelta: Vec<u32> = vec![];
    let color = m.colors.len() == m.positions.len();
    let de: Vec<u32> = m.positions.iter().enumerate().map(|(i, p)| *sitio.entry((Vec3::from(*p) * 1e5).round().as_ivec3()).or_insert_with(|| {
        u.positions.push(*p);
        u.colors.push(if color { m.colors[i] } else { [180; 3] });
        vuelta.push(i as u32);
        vuelta.len() as u32 - 1
    })).collect();
    u.indices = m.indices.chunks_exact(3).map(|t| [de[t[0] as usize], de[t[1] as usize], de[t[2] as usize]]).filter(|t| t[0] != t[1] && t[1] != t[2] && t[2] != t[0]).flatten().collect();
    u.recompute_normals();
    let mut v: Vec<(f32, Parche)> = crate::huecos::parches(&u, lado, true, &|_, _| false).into_iter().flatten().flatten().map(|p| (p.seguro(lado), p)).filter(|p| p.0 > 0.05).collect();
    // Siempre en el mismo orden: el número de cada uno vale para cerrarlo después.
    v.sort_by(|a, b| b.0.total_cmp(&a.0).then(b.1.lado.total_cmp(&a.1.lado)).then_with(|| a.1.centro.to_array().map(f32::to_bits).cmp(&b.1.centro.to_array().map(f32::to_bits))));
    (u, vuelta, v)
}

/// La malla con los agujeros elegidos cerrados; lo de antes, intacto y delante. `None` si no hay ninguno.
pub fn cierra(m: &Mesh, lado: f32, cuales: &[u8]) -> Option<Mesh> {
    let (u, vuelta, v) = huecos(m, lado);
    let mut q = u.clone();
    let (nv, ni) = (u.positions.len(), u.indices.len());
    v.iter().zip(cuales).filter(|c| *c.1 != 0).for_each(|(p, _)| p.1.pega(&mut q, true));
    if q.indices.len() == ni { return None }
    let mut r = m.clone();
    let base = r.positions.len() as u32;
    r.positions.extend(&q.positions[nv..]);
    if r.colors.len() == base as usize { r.colors.extend(&q.colors[nv..]) }
    r.indices.extend(q.indices[ni..].iter().map(|&i| if (i as usize) < nv { vuelta[i as usize] } else { base + i - nv as u32 }));
    r.recompute_normals();
    Some(r)
}

/// `esc_modelo_cierra`: los triángulos que `ahora` tiene de más, al modelo, con un trozo nuevo de imagen por parche pintado con los colores de su orilla.
pub fn cierra_esc3d(entrada: &Path, antes: &Mesh, ahora: &Mesh, salida: &Path) -> Result<(), String> {
    let (nv, ni) = (antes.positions.len(), antes.indices.len());
    if ahora.indices.len() <= ni || ahora.positions.len() < nv || ahora.indices[..ni] != antes.indices[..] { return Err("la malla nueva tiene que ser la de antes con parches".into()) }
    let (mut t, jpg) = MallaTexturizada::lee_esc3d(&std::fs::read(entrada).map_err(|e| e.to_string())?).ok_or("el modelo con fotos no se puede leer")?;
    let q = calidad(&jpg);
    let img = crate::textura::lee_jpeg_bytes(jpg)?;
    let nuevos = &ahora.indices[ni..];
    // Cada parche, por los vértices que comparte.
    let mut jefe: FxHashMap<u32, u32> = Default::default();
    fn raiz(j: &mut FxHashMap<u32, u32>, i: u32) -> u32 { let mut i = i; while let Some(&p) = j.get(&i) { if p == i { break } i = p } j.entry(i).or_insert(i); i }
    for f in nuevos.chunks_exact(3) {
        let v: Vec<u32> = f.iter().copied().filter(|i| *i as usize >= nv).collect();
        for w in v.windows(2) { let (a, b) = (raiz(&mut jefe, w[0]), raiz(&mut jefe, w[1])); jefe.insert(a.max(b), a.min(b)); }
    }
    let mut parches: std::collections::BTreeMap<u32, Vec<[u32; 3]>> = Default::default();
    for f in nuevos.chunks_exact(3) {
        let Some(&v) = f.iter().find(|i| **i as usize >= nv) else { continue };
        parches.entry(raiz(&mut jefe, v)).or_default().push([f[0], f[1], f[2]]);
    }
    let como_malla = Mesh { positions: t.posiciones.clone(), indices: t.indices.clone(), ..Default::default() };
    let c = Cubos::nuevo(&como_malla, JUNTO);
    // Texeles por metro de lo que ya hay.
    let mut dens: Vec<f32> = t.indices.chunks_exact(3).step_by((t.indices.len() / 60_000).max(1)).filter_map(|f| {
        let p = [0, 1, 2].map(|k| punto(&como_malla, f[k]));
        let u = [0, 1, 2].map(|k| Vec2::from(t.uv[f[k] as usize]) * Vec2::new(t.ancho as f32, t.alto as f32));
        let a = (p[1] - p[0]).cross(p[2] - p[0]).length();
        (a > 1e-10).then(|| ((u[1] - u[0]).perp_dot(u[2] - u[0]).abs() / a).sqrt())
    }).collect();
    dens.sort_by(f32::total_cmp);
    let dens = dens.get(dens.len() / 2).copied().unwrap_or(500.0).clamp(50.0, 4000.0);
    // Trozos de imagen: uno por parche, en filas debajo de lo que hay.
    struct Hecho { tri: Vec<[u32; 3]>, u: Vec3, v: Vec3, lo: Vec2, tam: (usize, usize), dens: f32, orilla: Vec<(Vec2, Vec3)>, en: (usize, usize) }
    const M: usize = 2;
    let p = |i: u32| punto(ahora, i);
    let muestra = |x: Vec3| -> Option<Vec3> {
        let (j, b, _) = c.cercano(x)?;
        // Un poco hacia dentro: el borde mismo mezcla con lo de al lado en la imagen.
        let b = b.map(|b| b * 0.8 + 0.2 / 3.0);
        let u = (0..3).map(|k| Vec2::from(t.uv[t.indices[3 * j + k] as usize]) * b[k]).sum::<Vec2>();
        let (x, y) = (((u.x * t.ancho as f32) as usize).min(img.w - 1), ((u.y * t.alto as f32) as usize).min(img.h - 1));
        let o = 3 * (y * img.w + x);
        Some(Vec3::new(img.rgb[o] as f32, img.rgb[o + 1] as f32, img.rgb[o + 2] as f32))
    };
    let mut hechos: Vec<Hecho> = parches.into_values().map(|tri| {
        let n = tri.iter().map(|f| (p(f[1]) - p(f[0])).cross(p(f[2]) - p(f[0]))).sum::<Vec3>().normalize_or(Vec3::Y);
        let (u, v) = n.any_orthonormal_pair();
        let q = |i: u32| Vec2::new(p(i).dot(u), p(i).dot(v));
        let (lo, hi) = tri.iter().flatten().fold((Vec2::MAX, Vec2::MIN), |b, i| (b.0.min(q(*i)), b.1.max(q(*i))));
        // El color de la orilla es suave: no hace falta más.
        let d = dens.min(96.0 / (hi - lo).max_element().max(1e-4));
        let mut o: Vec<u32> = tri.iter().flatten().copied().filter(|i| (*i as usize) < nv).collect();
        o.sort_unstable();
        o.dedup();
        let orilla = o.iter().filter_map(|i| Some((q(*i), muestra(p(*i))?))).collect();
        let tam = (((hi.x - lo.x) * d).ceil() as usize + 1 + 2 * M, ((hi.y - lo.y) * d).ceil() as usize + 1 + 2 * M);
        Hecho { tri, u, v, lo, tam, dens: d, orilla, en: (0, 0) }
    }).collect();
    hechos.sort_by_key(|h| std::cmp::Reverse(h.tam.1));
    let (mut x, mut y, mut fila) = (0, t.alto, 0);
    let ancho = t.ancho.max(hechos.iter().map(|h| h.tam.0).max().unwrap_or(0));
    for h in &mut hechos {
        if x + h.tam.0 > ancho { (x, y, fila) = (0, y + fila, 0) }
        h.en = (x, y);
        x += h.tam.0;
        fila = fila.max(h.tam.1);
    }
    let alto = (y + fila).next_multiple_of(16);
    if alto > 16384 { return Err("la imagen del modelo no puede crecer más".into()) }
    let mut atlas = vec![128u8; ancho * alto * 3];
    for (a, b) in atlas.chunks_exact_mut(3 * ancho).zip(img.rgb.chunks_exact(3 * img.w)) { a[..3 * img.w].copy_from_slice(b) }
    for h in &hechos {
        for j in 0..h.tam.1 { for i in 0..h.tam.0 {
            let q = h.lo + Vec2::new(i as f32 + 0.5 - M as f32, j as f32 + 0.5 - M as f32) / h.dens;
            let (s, w) = h.orilla.iter().fold((Vec3::ZERO, 1e-12), |(s, w), (o, c)| { let g = 1.0 / (o.distance_squared(q) + 1e-7).powf(1.5); (s + *c * g, w + g) });
            let c = if h.orilla.is_empty() { Vec3::splat(150.0) } else { s / w };
            let o = 3 * ((h.en.1 + j) * ancho + h.en.0 + i);
            atlas[o..o + 3].copy_from_slice(&c.to_array().map(|v| v.round() as u8));
        } }
    }
    let e = Vec2::new(t.ancho as f32 / ancho as f32, t.alto as f32 / alto as f32);
    t.uv.iter_mut().for_each(|u| *u = (Vec2::from(*u) * e).to_array());
    for h in &hechos {
        let mut de: FxHashMap<u32, u32> = Default::default();
        for i in h.tri.iter().flatten() {
            let k = *de.entry(*i).or_insert_with(|| {
                let q = (Vec2::new(p(*i).dot(h.u), p(*i).dot(h.v)) - h.lo) * h.dens + Vec2::new((h.en.0 + M) as f32, (h.en.1 + M) as f32);
                t.posiciones.push(ahora.positions[*i as usize]);
                t.uv.push([q.x / ancho as f32, q.y / alto as f32]);
                t.posiciones.len() as u32 - 1
            });
            t.indices.push(k);
        }
    }
    (t.ancho, t.alto) = (ancho, alto);
    let jpg = crate::glb::jpeg(&atlas, ancho, alto, q).map_err(|e| e.to_string())?;
    guarda(salida, &t.esc3d(&jpg))
}

// ───────────────────────────── Borde ─────────────────────────────

/// Lados del borde de la malla con los vértices repetidos unidos: por un canto partido no hay borde.
fn lados_del_borde(u: &Unida) -> Vec<[u32; 2]> {
    let plano: Vec<u32> = u.tri.iter().flatten().copied().collect();
    let v = crate::atlas::vecinas(&plano);
    u.tri.iter().zip(&v).flat_map(|(t, v)| (0..3).filter(|&k| v[k] == u32::MAX).map(|k| [t[k], t[(k + 1) % 3]])).collect()
}

/// Los flecos del borde: lenguas más estrechas que `ancho`, cortas, llanas y que siguen la superficie ancha de la que salen. Un cable, una pata o un asa vistos a
/// medias también tienen borde a los dos lados, pero son largos, o redondos, o miran a otra parte que lo que los sujeta: no se tocan.
pub fn flecos(m: &Mesh, ancho: f32) -> Vec<bool> {
    let nt = m.indices.len() / 3;
    let ancho = if ancho > 0.0 { ancho.clamp(0.002, 0.06) } else { 0.02 };
    let u = Unida::nueva(m);
    let b = lados_del_borde(&u);
    if b.is_empty() { return vec![false; nt] }
    // Fino solo junto al borde.
    let celda = 2.0 * ancho;
    let mut junto: rustc_hash::FxHashSet<IVec3> = Default::default();
    for l in &b {
        let (p, q) = (u.pos[l[0] as usize], u.pos[l[1] as usize]);
        let n = (p.distance(q) / celda).ceil().max(1.0) as usize;
        for i in 0..=n { let k = (p.lerp(q, i as f32 / n as f32) / celda).floor().as_ivec3(); for o in 0..27 { junto.insert(k + IVec3::new(o % 3 - 1, o / 3 % 3 - 1, o / 9 - 1)); } }
    }
    let cerca = |p: Vec3| junto.contains(&(p / celda).floor().as_ivec3());
    // Solo lo que está junto al borde y una vuelta más: por donde se corta no hay borde de verdad, y lo de allí cuenta como ancho.
    let mut toca: Vec<bool> = u.pos.par_iter().map(|p| cerca(*p)).collect();
    let v: Vec<u32> = u.tri.iter().filter(|t| t.iter().any(|v| toca[*v as usize])).flatten().copied().collect();
    v.into_iter().for_each(|v| toca[v as usize] = true);
    let quedan: Vec<u32> = (0..nt as u32).filter(|t| u.tri[*t as usize].iter().any(|v| toca[*v as usize])).collect();
    let sub = Mesh { positions: u.pos.iter().map(|p| p.to_array()).collect(), indices: quedan.iter().flat_map(|t| u.tri[*t as usize]).collect(), ..Default::default() };
    let mut f = Fina::con_lado(&sub, &|p| if cerca(p) { ancho / 3.0 } else { 8.0 * ancho });
    f.paso = ancho / 3.0;
    let n = f.de.len();
    let mut d = f.anchura(&|_, _| false);
    d.par_iter_mut().zip(&f.centro).for_each(|(d, c)| if !cerca(*c) { *d = f32::MAX });
    // Lo ancho, y lo que está a su alcance: con 1,5 una esquina recta de verdad se queda entera.
    let mut lejos = vec![f32::MAX; n];
    let mut cola = std::collections::BinaryHeap::new();
    let clave = |d: f32| std::cmp::Reverse((d * 1e6) as u64);
    for i in 0..n { if d[i] >= 0.5 * ancho { lejos[i] = 0.0; cola.push((clave(0.0), i as u32)) } }
    let tope = 0.75 * ancho;
    while let Some((k, i)) = cola.pop() {
        let i = i as usize;
        if k.0 > (lejos[i] * 1e6) as u64 { continue }
        for &v in &f.vecinas[i] {
            if v == u32::MAX { continue }
            let e = lejos[i] + f.centro[i].distance(f.centro[v as usize]);
            if e < lejos[v as usize] && e <= tope { lejos[v as usize] = e; cola.push((clave(e), v)) }
        }
    }
    let n1 = f.suaves(3);
    let mut visto = vec![false; n];
    let mut fuera = vec![false; n];
    for s in 0..n {
        if visto[s] || lejos[s] != f32::MAX { continue }
        let (mut g, mut i) = (vec![s as u32], 0);
        visto[s] = true;
        let mut base = Vec3::ZERO;
        while i < g.len() {
            for &v in &f.vecinas[g[i] as usize] {
                if v == u32::MAX { continue }
                if lejos[v as usize] == f32::MAX { if !visto[v as usize] { visto[v as usize] = true; g.push(v) } } else { base += n1[v as usize] * f.area[v as usize] }
            }
            i += 1;
        }
        // Suelto: no es un fleco de nada.
        let Some(base) = base.try_normalize() else { continue };
        let (mut lo, mut hi, mut nn, mut a) = (Vec3::MAX, Vec3::MIN, Vec3::ZERO, 0.0);
        for &j in &g { let j = j as usize; (lo, hi) = (lo.min(f.centro[j]), hi.max(f.centro[j])); nn += f.normal[j] * f.area[j]; a += f.area[j] }
        let llano = nn.length() / a.max(1e-12);
        if (hi - lo).length() < 4.0 * ancho && llano > 0.8 && nn.normalize_or_zero().dot(base) > 0.75 { g.iter().for_each(|j| fuera[*j as usize] = true) }
    }
    // Un triángulo se va si casi todo él es fleco.
    let mut s = vec![[0f32; 2]; nt];
    for i in 0..n { let q = &mut s[quedan[f.de[i] as usize] as usize]; q[0] += f.area[i]; if fuera[i] { q[1] += f.area[i] } }
    s.iter().map(|s| s[1] > 0.6 * s[0] && s[0] > 0.0).collect()
}

/// El borde, sin dientes: los mismos vértices y triángulos, movidos como mucho `tope`. Las esquinas de verdad se quedan. `None` si no hay borde.
pub fn contorno(m: &Mesh, tope: f32) -> Option<Mesh> {
    let tope = if tope > 0.0 { tope.min(0.03) } else { 0.008 };
    let u = Unida::nueva(m);
    let nv = u.pos.len();
    // El borde de cada vértice, si es una línea limpia.
    let mut al = vec![[u32::MAX; 2]; nv];
    let mut veces = vec![0u8; nv];
    for l in lados_del_borde(&u) { for (a, b) in [(l[0], l[1]), (l[1], l[0])] {
        let k = veces[a as usize];
        if k < 2 { al[a as usize][k as usize] = b }
        veces[a as usize] = k.saturating_add(1);
    } }
    let vivos: Vec<u32> = (0..nv as u32).filter(|v| veces[*v as usize] == 2).collect();
    if vivos.is_empty() { return None }
    let sigue = |v: u32, de: u32| { let q = al[v as usize]; if veces[v as usize] != 2 { None } else if q[0] == de { Some(q[1]) } else { Some(q[0]) } };
    // Esquina: a cada lado, tres topes más allá, el borde lleva una dirección clara, y las dos no siguen.
    let quieto: Vec<bool> = (0..nv as u32).into_par_iter().map(|v| {
        if veces[v as usize] != 2 { return true }
        let p = u.pos[v as usize];
        let brazo = |k: usize| {
            let (mut a, mut b, mut l, mut s) = (v, al[v as usize][k], 0.0, vec![]);
            for _ in 0..200 {
                l += u.pos[a as usize].distance(u.pos[b as usize]);
                s.push(u.pos[b as usize]);
                if l >= 6.0 * tope { break }
                let Some(c) = sigue(b, a) else { break };
                (a, b) = (b, c);
            }
            let d = (*s.last().unwrap() - p).normalize_or_zero();
            let recto = s.iter().map(|q| { let w = *q - p; (w - d * w.dot(d)).length() }).fold(0.0, f32::max);
            (d, l >= 6.0 * tope && recto < 0.5 * tope)
        };
        let (a, b) = (brazo(0), brazo(1));
        a.1 && b.1 && a.0.dot(b.0) > -0.8
    }).collect();
    let mut q = u.pos.clone();
    let ata = |x: Vec3, v: usize| { let w = x - u.pos[v]; u.pos[v] + w * (tope / w.length().max(1e-9)).min(1.0) };
    // Alisar y devolver (Taubin): el borde no se encoge.
    for _ in 0..12 { for l in [0.6, -0.62] {
        let p = q.clone();
        for &v in &vivos {
            let v = v as usize;
            if quieto[v] { continue }
            q[v] = ata(p[v] + ((p[al[v][0] as usize] + p[al[v][1] as usize]) * 0.5 - p[v]) * l, v);
        }
    } }
    // Los de dentro siguen a los del borde: si no, sus triángulos se aplastarían.
    let mut w: Vec<Vec3> = (0..nv).map(|v| q[v] - u.pos[v]).collect();
    let mut hecho: Vec<bool> = u.borde.clone();
    for baja in [0.6, 0.3] {
        let nuevos: Vec<(usize, Vec3)> = (0..nv).into_par_iter().filter(|v| !hecho[*v]).filter_map(|v| {
            let (s, n) = u.de_vertice(v as u32).iter().flat_map(|f| u.tri[*f as usize]).filter(|o| hecho[*o as usize]).fold((Vec3::ZERO, 0), |(s, n), o| (s + w[o as usize], n + 1));
            (n > 0).then(|| (v, s / n as f32 * baja))
        }).collect();
        for (v, d) in nuevos { w[v] = d; hecho[v] = true }
    }
    // Ningún triángulo se da la vuelta: donde pasaría, atrás.
    for _ in 0..8 {
        let p: Vec<Vec3> = (0..nv).map(|v| u.pos[v] + w[v]).collect();
        let mal: Vec<usize> = (0..u.tri.len()).into_par_iter().filter(|&f| {
            let (a, b) = (u.cruz(&u.pos, f), u.cruz(&p, f));
            u.tri[f].iter().any(|v| w[*v as usize] != Vec3::ZERO) && (b.dot(a) < 0.3 * a.length() * b.length() || b.length() < 0.03 * a.length())
        }).collect();
        if mal.is_empty() { break }
        for f in mal { for v in u.tri[f] { w[v as usize] *= 0.4 } }
    }
    let mut r = m.clone();
    r.positions.iter_mut().zip(&u.de).for_each(|(p, v)| *p = (Vec3::from(*p) + w[*v as usize]).to_array());
    r.recompute_normals();
    Some(r)
}

/// Flecos y contorno en una llamada, según el tamaño de vóxel con el que se fundió. `None` si no hay borde.
pub fn repasa_borde(m: &Mesh, voxel: f32) -> Option<Mesh> {
    let voxel = if voxel > 0.0 { voxel } else { 0.01 };
    let f = flecos(m, 2.0 * voxel);
    let q = f.iter().any(|x| *x).then(|| quita(m, &f.iter().map(|x| *x as u8).collect::<Vec<_>>()));
    contorno(q.as_ref().unwrap_or(m), 0.8 * voxel).or(q)
}

// ───────────────────────────── Ruido ─────────────────────────────

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct EscLimpiaInforme {
    pub ruido: f32,
    pub movido: f32,
    pub maximo: f32,
}

/// Lo más que puede medir el ruido (m). El LiDAR del iPhone, en una sala a vóxeles de 12 mm, deja 1,3 mm.
const RUIDO_MAX: f32 = 0.0015;

/// La malla con los vértices repetidos unidos, para que las costuras y los cantos partidos se muevan a la vez.
struct Unida {
    pos: Vec<Vec3>,
    tri: Vec<[u32; 3]>,
    /// Vértice unido de cada uno de la malla.
    de: Vec<u32>,
    /// Caras de cada vértice: de `ini[v]` a `ini[v + 1]` en `caras`.
    ini: Vec<u32>,
    caras: Vec<u32>,
    borde: Vec<bool>,
}

impl Unida {
    fn nueva(m: &Mesh) -> Self {
        let mut sitio: FxHashMap<[u32; 3], u32> = Default::default();
        let mut pos = vec![];
        let de: Vec<u32> = m.positions.iter().map(|p| *sitio.entry(p.map(|v| (v + 0.0).to_bits())).or_insert_with(|| { pos.push(Vec3::from(*p)); pos.len() as u32 - 1 })).collect();
        let tri: Vec<[u32; 3]> = m.indices.chunks_exact(3).map(|t| [de[t[0] as usize], de[t[1] as usize], de[t[2] as usize]]).collect();
        let mut ini = vec![0u32; pos.len() + 1];
        tri.iter().flatten().for_each(|v| ini[*v as usize + 1] += 1);
        for i in 1..ini.len() { ini[i] += ini[i - 1] }
        let (mut va, mut caras) = (ini.clone(), vec![0u32; 3 * tri.len()]);
        for (f, t) in tri.iter().enumerate() { for v in t { caras[va[*v as usize] as usize] = f as u32; va[*v as usize] += 1 } }
        let mut borde = vec![false; pos.len()];
        let plano: Vec<u32> = tri.iter().flatten().copied().collect();
        for (f, v) in crate::atlas::vecinas(&plano).iter().enumerate() { for k in 0..3 { if v[k] == u32::MAX { borde[tri[f][k] as usize] = true; borde[tri[f][(k + 1) % 3] as usize] = true } } }
        Self { pos, tri, de, ini, caras, borde }
    }

    fn de_vertice(&self, v: u32) -> &[u32] {
        &self.caras[self.ini[v as usize] as usize..self.ini[v as usize + 1] as usize]
    }

    /// Normal por el doble del área.
    fn cruz(&self, p: &[Vec3], f: usize) -> Vec3 {
        let t = self.tri[f].map(|i| p[i as usize]);
        (t[1] - t[0]).cross(t[2] - t[0])
    }

    /// Cuánto se aparta cada vértice del plano de lo que lo rodea: la mediana es el ruido. Los cantos también se apartan, pero son los menos.
    fn ruido(&self) -> f32 {
        let paso = (self.pos.len() / 60_000).max(1);
        let mut d: Vec<f32> = (0..self.pos.len()).into_par_iter().step_by(paso).filter(|v| !self.borde[*v]).filter_map(|v| {
            // Dos anillos.
            let mut c: Vec<u32> = self.de_vertice(v as u32).iter().flat_map(|f| self.tri[*f as usize]).flat_map(|w| self.de_vertice(w).iter().copied()).collect();
            c.sort_unstable();
            c.dedup();
            let (mut n, mut g, mut a) = (Vec3::ZERO, Vec3::ZERO, 0.0);
            for f in &c {
                let q = self.cruz(&self.pos, *f as usize);
                let k = q.length();
                n += q;
                a += k;
                g += k * self.tri[*f as usize].iter().map(|i| self.pos[*i as usize]).sum::<Vec3>() / 3.0;
            }
            (a > 1e-14 && c.len() > 5).then(|| ((self.pos[v] - g / a).dot(n.normalize_or_zero())).abs())
        }).collect();
        if d.is_empty() { return 0.0 }
        let k = d.len() / 2;
        1.48 * *d.select_nth_unstable_by(k, f32::total_cmp).1
    }
}

/// Quita ruido sin redondear cantos: primero se limpian las normales de las caras y luego los vértices las siguen. `None` si no compensa.
///
/// Normales: media con las de alrededor, pesando las que se parecen a una guía, que es la normal del grupo de caras más liso de los que contienen a cada una.
/// Junto a un canto ese grupo está todo a un lado, y por eso no lo redondea (Zhang y otros, «Guided Mesh Normal Filtering», 2015). Vértices: Sun y otros, 2007.
pub fn limpia(m: &Mesh, fuerza: f32) -> (Option<Mesh>, EscLimpiaInforme) {
    let mut inf = EscLimpiaInforme::default();
    let fuerza = fuerza.clamp(0.0, 1.0);
    if m.indices.is_empty() || fuerza == 0.0 { return (None, inf) }
    let u = Unida::nueva(m);
    let nf = u.tri.len();
    // En una malla aligerada quedan sobre todo los vértices de los cantos y el detalle, y se apartan mucho sin ser ruido: el del LiDAR no pasa de aquí.
    // Y en algo pequeño, menos: se escanea de cerca, y su detalle también es de milímetros.
    let (lo, hi) = u.pos.iter().fold((Vec3::MAX, Vec3::MIN), |b, p| (b.0.min(*p), b.1.max(*p)));
    inf.ruido = u.ruido().min(RUIDO_MAX).min(5e-4 * (hi - lo).length());
    if inf.ruido < 2e-5 { return (None, inf) }
    let centros: Vec<Vec3> = u.tri.par_iter().map(|t| (u.pos[t[0] as usize] + u.pos[t[1] as usize] + u.pos[t[2] as usize]) / 3.0).collect();
    let cruces: Vec<Vec3> = (0..nf).into_par_iter().map(|f| u.cruz(&u.pos, f)).collect();
    let area: Vec<f32> = cruces.par_iter().map(|c| 0.5 * c.length()).collect();
    let mut n: Vec<Vec3> = cruces.par_iter().map(|c| c.normalize_or_zero()).collect();
    // Las que comparten vértice, sin repetir.
    let junto: Vec<Vec<u32>> = u.tri.par_iter().enumerate().map(|(f, t)| {
        let mut v: Vec<u32> = t.iter().flat_map(|v| u.de_vertice(*v).iter().copied()).filter(|g| *g != f as u32).collect();
        v.sort_unstable();
        v.dedup();
        v.truncate(40);
        v
    }).collect();
    // Distancia típica entre vecinas y cuánto difieren sus normales: lo que difiera poco más que eso es ruido.
    let mediana = |mut v: Vec<f32>| { if v.is_empty() { return 0.0 } let k = v.len() / 2; *v.select_nth_unstable_by(k, f32::total_cmp).1 };
    let muestra: Vec<usize> = (0..nf).step_by((nf / 50_000).max(1)).filter(|f| area[*f] > 0.0).collect();
    let paso = mediana(muestra.iter().flat_map(|f| junto[*f].iter().map(|g| centros[*f].distance(centros[*g as usize]))).collect()).max(1e-6);
    let difiere = mediana(muestra.iter().flat_map(|f| junto[*f].iter().map(|g| (n[*f] - n[*g as usize]).length())).collect());
    let sr = (0.6 + fuerza) * difiere.clamp(0.12, 0.5);
    let vueltas = (4.0 + 24.0 * fuerza) as usize;
    for _ in 0..vueltas {
        // De cada grupo: normal media y cuánto desentona su peor cara.
        let grupo: Vec<(Vec3, f32)> = (0..nf).into_par_iter().map(|f| {
            let s = junto[f].iter().fold(n[f] * area[f], |s, g| s + n[*g as usize] * area[*g as usize]).normalize_or(n[f]);
            let (mut peor, mut suma, mut a) = (0f32, 0.0, 0.0);
            for &g in junto[f].iter().chain([&(f as u32)]) { let d = (n[g as usize] - s).length_squared(); peor = peor.max(d); suma += area[g as usize] * d; a += area[g as usize] }
            (s, peor * suma / a.max(1e-20))
        }).collect();
        n = (0..nf).into_par_iter().map(|f| {
            let guia = junto[f].iter().map(|g| grupo[*g as usize]).fold(grupo[f], |a, b| if b.1 < a.1 { b } else { a }).0;
            let mut s = n[f] * area[f];
            for &g in &junto[f] {
                let g = g as usize;
                let otra = junto[g].iter().map(|h| grupo[*h as usize]).fold(grupo[g], |a, b| if b.1 < a.1 { b } else { a }).0;
                let (d, r) = (centros[f].distance_squared(centros[g]) / (4.0 * paso * paso), (guia - otra).length_squared() / (2.0 * sr * sr));
                s += n[g] * area[g] * (-d - r).exp();
            }
            s.normalize_or(n[f])
        }).collect();
    }
    // Los vértices hacia los planos de sus caras. Ninguno más allá de unas veces el ruido: lo que sobresale más no es ruido.
    let tope = inf.ruido * (1.5 + 3.0 * fuerza);
    let mut p = u.pos.clone();
    for _ in 0..12 + (20.0 * fuerza) as usize {
        let c: Vec<Vec3> = u.tri.par_iter().map(|t| (p[t[0] as usize] + p[t[1] as usize] + p[t[2] as usize]) / 3.0).collect();
        p = (0..p.len()).into_par_iter().map(|v| {
            let fs = u.de_vertice(v as u32);
            if fs.is_empty() { return p[v] }
            let mut d = Vec3::ZERO;
            for &f in fs { d += n[f as usize] * n[f as usize].dot(c[f as usize] - p[v]) }
            let q = p[v] + d / fs.len() as f32 * if u.borde[v] { 0.5 } else { 1.0 };
            let e = q - u.pos[v];
            u.pos[v] + e.clamp_length_max(tope)
        }).collect();
    }
    // Un triángulo que se da la vuelta deja una mancha: sus vértices vuelven a su sitio.
    for _ in 0..4 {
        let mal: Vec<usize> = (0..nf).into_par_iter().filter(|&f| area[f] > 0.0 && u.cruz(&p, f).dot(n[f]) < 0.0 && cruces[f].dot(n[f]) >= 0.0).collect();
        if mal.is_empty() { break }
        for f in mal { for v in u.tri[f] { p[v as usize] = u.pos[v as usize] } }
    }
    let mut r = m.clone();
    for (q, d) in r.positions.iter_mut().zip(&u.de) { *q = p[*d as usize].to_array() }
    r.recompute_normals();
    let movido: Vec<f32> = p.iter().zip(&u.pos).map(|(a, b)| a.distance(*b)).collect();
    inf.maximo = movido.iter().copied().fold(0.0, f32::max);
    inf.movido = mediana(movido);
    let (antes, ahora) = (crate::capas::mide(m), crate::capas::mide(&r));
    // Guardia: ni paredes dobles, ni más áspera, ni superficie de menos.
    let vale = crate::capas::vale(&antes, &ahora) && ahora.rugosidad <= antes.rugosidad * 1.02;
    (vale.then_some(r), inf)
}

// ───────────────────────────── Para Swift (include/limpieza.h) ─────────────────────────────

use crate::ffi::EscMesh;
use std::ffi::{CStr, c_char};

unsafe fn avisa(error: *mut c_char, cabe: usize, t: &str) -> i32 {
    if !error.is_null() && cabe > 0 {
        let n = (0..=t.len().min(cabe - 1)).rev().find(|n| t.is_char_boundary(*n)).unwrap_or(0);
        unsafe {
            std::ptr::copy_nonoverlapping(t.as_ptr(), error.cast(), n);
            *error.add(n) = 0;
        }
    }
    -1
}

unsafe fn lee(m: *const EscMesh) -> Option<Mesh> {
    if m.is_null() { None } else { unsafe { crate::planos::leer(m) } }
}

/// # Safety
/// Punteros como dice `limpieza.h`.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_modelo_recorta(esc3d: *const c_char, queda: *const EscMesh, margen: f32, salida: *const c_char, quitados: *mut u32, error: *mut c_char, cabe: usize) -> i32 {
    let falla = |t: &str| unsafe { avisa(error, cabe, t) };
    if esc3d.is_null() || salida.is_null() { return falla("faltan datos") }
    let (Ok(e), Ok(s), Some(m)) = (unsafe { CStr::from_ptr(esc3d) }.to_str(), unsafe { CStr::from_ptr(salida) }.to_str(), unsafe { lee(queda) }) else { return falla("faltan datos") };
    match recorta_esc3d(Path::new(e), &m, margen, Path::new(s)) {
        Ok(n) => {
            if !quitados.is_null() { unsafe { *quitados = n } }
            0
        }
        Err(e) => falla(&e),
    }
}

/// # Safety
/// Punteros como dice `limpieza.h`.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_modelo_mueve(esc3d: *const c_char, antes: *const EscMesh, ahora: *const EscMesh, salida: *const c_char, error: *mut c_char, cabe: usize) -> i32 {
    let falla = |t: &str| unsafe { avisa(error, cabe, t) };
    if esc3d.is_null() || salida.is_null() { return falla("faltan datos") }
    let (Ok(e), Ok(s), Some(a), Some(b)) = (unsafe { CStr::from_ptr(esc3d) }.to_str(), unsafe { CStr::from_ptr(salida) }.to_str(), unsafe { lee(antes) }, unsafe { lee(ahora) }) else { return falla("faltan datos") };
    mueve_esc3d(Path::new(e), &a, &b, Path::new(s)).map_or_else(|e| falla(&e), |_| 0)
}

/// # Safety
/// Rutas UTF-8 acabadas en 0; `error`, con sitio para `cabe`, o NULL.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_modelo_escala(esc3d: *const c_char, escala: f32, salida: *const c_char, error: *mut c_char, cabe: usize) -> i32 {
    let falla = |t: &str| unsafe { avisa(error, cabe, t) };
    if esc3d.is_null() || salida.is_null() { return falla("faltan datos") }
    let (Ok(e), Ok(s)) = (unsafe { CStr::from_ptr(esc3d) }.to_str(), unsafe { CStr::from_ptr(salida) }.to_str()) else { return falla("faltan datos") };
    escala_esc3d(Path::new(e), escala, Path::new(s)).map_or_else(|e| falla(&e), |_| 0)
}

/// # Safety
/// `marcas` tiene un byte por triángulo.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_mesh_quita(m: *const EscMesh, marcas: *const u8) -> *mut EscMesh {
    let Some(m) = (unsafe { lee(m) }).filter(|_| !marcas.is_null()) else { return std::ptr::null_mut() };
    let r = quita(&m, unsafe { std::slice::from_raw_parts(marcas, m.indices.len() / 3) });
    if r.indices.is_empty() { std::ptr::null_mut() } else { crate::planos::entregar(&r) }
}

/// # Safety
/// `trozo` tiene un hueco por triángulo, y `salida`, `cabe`.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_mesh_sobrantes(m: *const EscMesh, foco: *const f32, trozo: *mut u32, salida: *mut EscSobra, cabe: u32) -> i32 {
    let Some(m) = (unsafe { lee(m) }).filter(|_| !trozo.is_null() && (!salida.is_null() || cabe == 0)) else { return -1 };
    let foco = if foco.is_null() { None } else { Some(Vec3::from_slice(unsafe { std::slice::from_raw_parts(foco, 3) })) };
    let (t, v) = sobrantes(&m, foco);
    let n = v.len().min(cabe as usize);
    let sale = unsafe { std::slice::from_raw_parts_mut(trozo, t.len()) };
    sale.iter_mut().zip(&t).for_each(|(s, t)| *s = if *t as usize <= n { *t } else { 0 });
    if n > 0 { unsafe { std::slice::from_raw_parts_mut(salida, n) }.copy_from_slice(&v[..n]) }
    n as i32
}

unsafe fn marca(v: &[bool], suma: u8, marcas: *mut u8) -> i32 {
    let s = unsafe { std::slice::from_raw_parts_mut(marcas, v.len()) };
    s.iter_mut().zip(v).for_each(|(s, v)| *s = (*v || (suma != 0 && *s != 0)) as u8);
    s.iter().filter(|s| **s != 0).count() as i32
}

/// # Safety
/// `punto` son 3 números y `marcas`, un byte por triángulo.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_mesh_trozo(m: *const EscMesh, punto: *const f32, tamano: f32, suma: u8, marcas: *mut u8) -> i32 {
    let Some(m) = (unsafe { lee(m) }).filter(|_| !punto.is_null() && !marcas.is_null()) else { return -1 };
    match trozo(&m, Vec3::from_slice(unsafe { std::slice::from_raw_parts(punto, 3) }), tamano) { Some(v) => unsafe { marca(&v, suma, marcas) }, None => -1 }
}

/// # Safety
/// `viewproj` son 16 números; `poligono`, 2 por punto; `marcas`, un byte por triángulo.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_mesh_lazo(m: *const EscMesh, viewproj: *const f32, poligono: *const f32, puntos: u32, solo_visible: u8, suma: u8, marcas: *mut u8) -> i32 {
    let Some(m) = (unsafe { lee(m) }).filter(|_| !viewproj.is_null() && !poligono.is_null() && !marcas.is_null() && puntos > 2) else { return -1 };
    let vp = Mat4::from_cols_slice(unsafe { std::slice::from_raw_parts(viewproj, 16) });
    let p: Vec<Vec2> = unsafe { std::slice::from_raw_parts(poligono, 2 * puntos as usize) }.chunks_exact(2).map(Vec2::from_slice).collect();
    unsafe { marca(&lazo(&m, vp, &p, solo_visible != 0), suma, marcas) }
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct EscHueco {
    pub seguro: f32,
    pub lado: f32,
    pub area: f32,
    pub centro: [f32; 3],
    pub normal: [f32; 3],
}

/// # Safety
/// `salida` tiene sitio para `cabe`; `parches` y `de` pueden ser NULL.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_mesh_huecos(m: *const EscMesh, lado: f32, salida: *mut EscHueco, cabe: u32, parches: *mut *mut EscMesh, de: *mut *mut u32) -> i32 {
    let Some(m) = (unsafe { lee(m) }).filter(|_| !salida.is_null() || cabe == 0) else { return -1 };
    let (u, _, v) = huecos(&m, lado);
    let n = v.len().min(cabe as usize);
    for (i, (s, p)) in v[..n].iter().enumerate() {
        unsafe { salida.add(i).write(EscHueco { seguro: *s, lado: p.lado, area: p.area(&u), centro: p.centro.to_array(), normal: p.normal.to_array() }) }
    }
    if !parches.is_null() || !de.is_null() {
        // Solo los parches: los vértices de la orilla que usan y los nuevos.
        let mut q = Mesh { indices: vec![], ..u.clone() };
        v[..n].iter().for_each(|p| p.1.pega(&mut q, true));
        let mut num: Vec<u32> = v[..n].iter().enumerate().flat_map(|(i, p)| std::iter::repeat_n(i as u32 + 1, p.1.triangulos())).collect();
        num.push(0);
        let q = quita(&q, &vec![0; q.indices.len() / 3]);
        unsafe {
            if !parches.is_null() { *parches = if q.indices.is_empty() { std::ptr::null_mut() } else { crate::planos::entregar(&q) } }
            // Con su largo delante, para poder soltarlo.
            if !de.is_null() { let mut b = vec![num.len() as u32 + 1]; b.extend(num); *de = (Box::into_raw(b.into_boxed_slice()) as *mut u32).add(1) }
        }
    }
    n as i32
}

/// # Safety
/// `de` viene de `esc_mesh_huecos` y no se vuelve a usar. NULL vale.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_huecos_free(de: *mut u32) {
    if !de.is_null() { unsafe { let p = de.sub(1); drop(Box::from_raw(std::ptr::slice_from_raw_parts_mut(p, *p as usize))) } }
}

/// # Safety
/// `marcas` tiene un byte por triángulo.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_mesh_flecos(m: *const EscMesh, ancho: f32, marcas: *mut u8) -> i64 {
    let Some(m) = (unsafe { lee(m) }).filter(|_| !marcas.is_null()) else { return -1 };
    let f = flecos(&m, ancho);
    f.iter().enumerate().for_each(|(i, x)| unsafe { marcas.add(i).write(*x as u8) });
    f.iter().filter(|x| **x).count() as i64
}

/// # Safety
/// `m` es una malla de este núcleo.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_mesh_repasa_borde(m: *const EscMesh, voxel: f32) -> *mut EscMesh {
    unsafe { lee(m) }.and_then(|m| repasa_borde(&m, voxel)).map_or(std::ptr::null_mut(), |r| crate::planos::entregar(&r))
}

/// # Safety
/// `m` es una malla de este núcleo.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_mesh_contorno(m: *const EscMesh, tope: f32) -> *mut EscMesh {
    unsafe { lee(m) }.and_then(|m| contorno(&m, tope)).map_or(std::ptr::null_mut(), |r| crate::planos::entregar(&r))
}

/// # Safety
/// `cuales` tiene `cuantos` bytes.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_mesh_cierra(m: *const EscMesh, lado: f32, cuales: *const u8, cuantos: u32) -> *mut EscMesh {
    let Some(m) = (unsafe { lee(m) }).filter(|_| !cuales.is_null()) else { return std::ptr::null_mut() };
    cierra(&m, lado, unsafe { std::slice::from_raw_parts(cuales, cuantos as usize) }).map_or(std::ptr::null_mut(), |r| crate::planos::entregar(&r))
}

/// # Safety
/// Punteros como dice `limpieza.h`.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_modelo_cierra(esc3d: *const c_char, antes: *const EscMesh, ahora: *const EscMesh, salida: *const c_char, error: *mut c_char, cabe: usize) -> i32 {
    let falla = |t: &str| unsafe { avisa(error, cabe, t) };
    if esc3d.is_null() || salida.is_null() { return falla("faltan datos") }
    let (Ok(e), Ok(s), Some(a), Some(b)) = (unsafe { CStr::from_ptr(esc3d) }.to_str(), unsafe { CStr::from_ptr(salida) }.to_str(), unsafe { lee(antes) }, unsafe { lee(ahora) }) else { return falla("faltan datos") };
    cierra_esc3d(Path::new(e), &a, &b, Path::new(s)).map_or_else(|e| falla(&e), |_| 0)
}

/// # Safety
/// `informe` puede ser NULL.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_mesh_limpia(m: *const EscMesh, fuerza: f32, informe: *mut EscLimpiaInforme) -> *mut EscMesh {
    let Some(m) = (unsafe { lee(m) }) else { return std::ptr::null_mut() };
    let (r, i) = limpia(&m, fuerza);
    if !informe.is_null() { unsafe { *informe = i } }
    r.map_or(std::ptr::null_mut(), |r| crate::planos::entregar(&r))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn limpia_el_ruido_y_deja_el_canto() {
        // Un escalón de 90 grados con 1 mm de ruido.
        let mut m = Mesh::default();
        chapa(&mut m, Vec3::ZERO, Vec3::X * 2.4, Vec3::Z * -1.0, 0.015);
        chapa(&mut m, Vec3::ZERO, Vec3::Y * -1.0, Vec3::X * 2.4, 0.015);
        let buena = m.clone();
        let mut t: std::collections::HashMap<[i32; 3], Vec3> = Default::default();
        let mut k = 1u32;
        for p in &mut m.positions {
            let c = p.map(|v| (v * 1e4).round() as i32);
            let r = *t.entry(c).or_insert_with(|| Vec3::from_array(std::array::from_fn(|_| { k = k.wrapping_mul(1_664_525).wrapping_add(1_013_904_223); ((k >> 8) as f32 / (1u32 << 24) as f32 - 0.5) * 0.0035 })));
            *p = (Vec3::from(*p) + r).to_array();
        }
        m.recompute_normals();
        // Lo que se aparta de las dos caras buenas, en todas partes y junto al canto.
        let error = |m: &Mesh, canto: bool| {
            let v: Vec<f32> = m.positions.iter().zip(&buena.positions).filter(|(_, b)| !canto || (b[1] > -0.005 && b[2] > -0.005)).map(|(p, b)| if b[1] > -1e-6 && b[2] > -1e-6 { p[1].hypot(p[2]) } else if b[1] > -1e-6 { p[1].abs() } else { p[2].abs() }).collect();
            v.iter().sum::<f32>() / v.len() as f32
        };
        let (r, i) = limpia(&m, 0.5);
        let r = r.unwrap();
        assert!((0.0003..0.002).contains(&i.ruido), "{i:?}");
        assert!(error(&r, false) < 0.5 * error(&m, false), "{} {}", error(&m, false), error(&r, false));
        assert!(error(&r, true) < 1.1 * error(&m, true), "canto {} {}", error(&m, true), error(&r, true));
        assert!(r.indices == m.indices && r.colors == m.colors && i.maximo < 0.004);
        // Sin ruido, nada que hacer.
        assert!(limpia(&buena, 0.5).0.is_none());
    }

    /// Rectángulo en el plano de `u` y `v`, con celdas de `paso`.
    fn chapa(m: &mut Mesh, o: Vec3, u: Vec3, v: Vec3, paso: f32) {
        let (a, b) = ((u.length() / paso).round().max(1.0) as u32, (v.length() / paso).round().max(1.0) as u32);
        let n = m.positions.len() as u32;
        for j in 0..=b { for i in 0..=a { m.positions.push((o + u * (i as f32 / a as f32) + v * (j as f32 / b as f32)).to_array()); m.colors.push([100; 3]) } }
        for j in 0..b { for i in 0..a { let q = n + j * (a + 1) + i; m.indices.extend([q, q + 1, q + a + 2, q, q + a + 2, q + a + 1]) } }
        m.recompute_normals();
    }

    /// Suelo y dos paredes de 3 m; una tira de 20 cm por el hueco de la puerta que lleva a un trozo de pared a 2,5 m; y una mota.
    fn cuarto(paso: f32) -> (Mesh, [usize; 3]) {
        let mut m = Mesh::default();
        chapa(&mut m, Vec3::ZERO, Vec3::X * 3.0, Vec3::Z * -3.0, paso);
        chapa(&mut m, Vec3::new(0.0, 0.0, -3.0), Vec3::X * 3.0, Vec3::Y * 2.4, paso);
        chapa(&mut m, Vec3::ZERO, Vec3::Z * -3.0, Vec3::Y * 2.4, paso);
        let a = m.indices.len() / 3;
        chapa(&mut m, Vec3::new(3.0, 0.0, -1.0), Vec3::X * 2.5, Vec3::Z * -0.2, paso);
        chapa(&mut m, Vec3::new(5.5, 0.0, -0.5), Vec3::Z * -1.2, Vec3::Y * 0.9, paso);
        let b = m.indices.len() / 3;
        chapa(&mut m, Vec3::new(1.0, 1.5, -1.5), Vec3::X * 0.03, Vec3::Y * 0.03, 0.03);
        let c = m.indices.len() / 3;
        (m, [a, b, c])
    }

    #[test]
    fn propone_la_otra_habitacion_y_la_mota_y_no_el_cuarto() {
        // Fina, y como llega del visor: con triángulos de medio metro.
        for paso in [0.05, 0.5] {
            let (m, [a, b, c]) = cuarto(paso);
            let (t, v) = sobrantes(&m, None);
            assert!(t[..a].iter().all(|t| *t == 0), "paso {paso}: propone {} del cuarto", t[..a].iter().filter(|t| **t > 0).count());
            // La pared del fondo, marcada, y como algo lejano.
            let pared = t[b - 1] as usize;
            assert!(pared > 0 && v[pared - 1].motivo == LEJOS && v[pared - 1].seguro >= 0.5 && v[pared - 1].lejos > 2.5, "paso {paso}: {pared} {v:?}");
            assert!(t[b..c].iter().all(|t| *t > 0 && v[*t as usize - 1].motivo == MOTA));
        }
        // Una habitación limpia no propone nada.
        let mut m = Mesh::default();
        chapa(&mut m, Vec3::ZERO, Vec3::X * 3.0, Vec3::Z * -3.0, 0.1);
        chapa(&mut m, Vec3::new(0.0, 0.0, -3.0), Vec3::X * 3.0, Vec3::Y * 2.4, 0.1);
        assert!(sobrantes(&m, None).1.is_empty(), "{:?}", sobrantes(&m, None).1);
    }

    /// Quita los triángulos con el centro donde diga `f`.
    fn perfora(m: &Mesh, f: &dyn Fn(Vec3) -> bool) -> Mesh {
        quita(m, &m.indices.chunks_exact(3).map(|t| f(centro(m, t)) as u8).collect::<Vec<_>>())
    }

    #[test]
    fn repasa_el_borde_sin_tocar_cables_ni_esquinas() {
        // Una mesa de 60 × 40 cm con dientes de 8 mm en un lado, una lengua de 1 × 4 cm en otro; y un cable de 6 mm visto a medias, que sale de ella.
        let mut m = Mesh::default();
        chapa(&mut m, Vec3::ZERO, Vec3::X * 0.6, Vec3::Y * 0.4, 0.005);
        m.positions.iter_mut().for_each(|p| if p[1] > 0.399 && p[0] > 0.02 && p[0] < 0.58 && (p[0] / 0.005).round() as i32 % 2 == 0 { p[1] += 0.008 });
        let (mesa, vm) = (m.indices.len() / 3, m.positions.len());
        chapa(&mut m, Vec3::new(0.3, 0.0, 0.0), Vec3::Y * -0.04, Vec3::X * 0.01, 0.005);
        let lengua = m.indices.len() / 3;
        let nv = m.positions.len() as u32;
        for j in 0..60u32 { for i in 0..5u32 { let a = i as f32 / 4.0 * std::f32::consts::PI; m.positions.push([0.6 + 0.005 * j as f32, 0.2 - 0.003 * a.cos(), 0.003 * a.sin()]); m.colors.push([90; 3]) } }
        for j in 0..59 { for i in 0..4 { let (a, b) = (nv + j * 5 + i, nv + j * 5 + i + 1); m.indices.extend([a, a + 5, b, b, a + 5, b + 5]) } }
        m.recompute_normals();
        let f = flecos(&m, 0.02);
        let cuantos = |a: usize, b: usize| f[a..b].iter().filter(|x| **x).count() as f32 / (b - a) as f32;
        assert!(cuantos(0, mesa) < 0.01 && cuantos(mesa, lengua) > 0.6 && cuantos(lengua, f.len()) == 0.0, "{} {} {}", cuantos(0, mesa), cuantos(mesa, lengua), cuantos(lengua, f.len()));
        let r = contorno(&m, 0.01).unwrap();
        assert!(r.indices == m.indices);
        // Los dientes, casi fuera; las esquinas, en su sitio.
        let borde = |m: &Mesh| { let y: Vec<f32> = m.positions[..vm].iter().filter(|p| p[1] > 0.394 && p[0] > 0.05 && p[0] < 0.55).map(|p| p[1]).filter(|y| *y > 0.3985).collect(); let c = y.iter().sum::<f32>() / y.len() as f32; (y.iter().map(|y| (y - c).powi(2)).sum::<f32>() / y.len() as f32).sqrt() };
        assert!(borde(&r) < 0.4 * borde(&m), "{} {}", borde(&m), borde(&r));
        for e in [Vec3::ZERO, Vec3::X * 0.6] { let i = m.positions.iter().position(|p| Vec3::from(*p).distance(e) < 1e-4).unwrap(); assert!(punto(&r, i as u32).distance(e) < 0.001) }
    }

    #[test]
    fn propone_los_agujeros_y_no_un_asa() {
        // Una pared con un agujero de 6 cm y otro de 30; y un tubo de 3 cm de radio abierto por arriba y por abajo, como un asa: su boca mide 6 cm.
        let mut m = Mesh::default();
        chapa(&mut m, Vec3::ZERO, Vec3::X * 1.2, Vec3::Y * 0.8, 0.01);
        let mut m = perfora(&m, &|c| c.distance(Vec3::new(0.3, 0.4, 0.0)) < 0.03 || c.distance(Vec3::new(0.8, 0.4, 0.0)) < 0.15);
        let (nv, lados) = (m.positions.len() as u32, 24u32);
        for j in 0..10u32 { for i in 0..lados { let a = i as f32 / lados as f32 * std::f32::consts::TAU; m.positions.push([2.0 + 0.03 * a.cos(), 0.01 * j as f32, 0.03 * a.sin()]); m.colors.push([90; 3]) } }
        for j in 0..9 { for i in 0..lados { let (a, b) = (nv + j * lados + i, nv + j * lados + (i + 1) % lados); m.indices.extend([a, a + lados, b, b, a + lados, b + lados]) } }
        m.recompute_normals();
        let (_, _, v) = huecos(&m, 0.0);
        let seguros: Vec<_> = v.iter().filter(|v| v.0 >= 0.5).collect();
        assert!(seguros.len() == 1 && seguros[0].1.centro.distance(Vec3::new(0.3, 0.4, 0.0)) < 0.01, "{:?}", v.iter().map(|v| (v.0, v.1.lado, v.1.centro)).collect::<Vec<_>>());
        // Se cierra: en su sitio, y lo de antes intacto.
        let r = cierra(&m, 0.0, &[1]).unwrap();
        assert!([70, 85, 95].iter().all(|&q| calidad(&crate::glb::jpeg(&[90; 768], 16, 16, q).unwrap()) == q));
        assert!(r.positions[..m.positions.len()] == m.positions[..] && r.indices[..m.indices.len()] == m.indices[..]);
        assert!(r.positions[m.positions.len()..].iter().all(|p| p[2].abs() < 1e-4 && Vec3::from(*p).distance(Vec3::new(0.3, 0.4, 0.0)) < 0.035));
        assert!(huecos(&r, 0.0).2.iter().all(|v| v.0 < 0.5) && cierra(&m, 0.0, &[0, 0]).is_none());
        // Y al modelo con fotos: una imagen lisa de un verde.
        let t = MallaTexturizada { posiciones: m.positions.clone(), uv: m.positions.iter().map(|p| [(p[0] / 2.1).clamp(0.0, 1.0), p[1].clamp(0.0, 1.0)]).collect(), indices: m.indices.clone(), ancho: 256, alto: 256, atlas: vec![] };
        let f = std::env::temp_dir().join(format!("escaner_hueco_{}.esc3d", std::process::id()));
        std::fs::write(&f, t.esc3d(&crate::glb::jpeg(&[30u8, 160, 60].repeat(256 * 256), 256, 256, 95).unwrap())).unwrap();
        cierra_esc3d(&f, &m, &r, &f).unwrap();
        let (q, j) = MallaTexturizada::lee_esc3d(&std::fs::read(&f).unwrap()).unwrap();
        let i = crate::textura::lee_jpeg_bytes(j).unwrap();
        assert!(q.indices.len() == r.indices.len() && i.h > 256 && (i.w, i.h) == (q.ancho, q.alto));
        for u in &q.uv { let o = 3 * (((u[1] * i.h as f32) as usize).min(i.h - 1) * i.w + ((u[0] * i.w as f32) as usize).min(i.w - 1)); assert!((i.rgb[o + 1] as i32 - 160).abs() < 12 && (i.rgb[o] as i32 - 30).abs() < 14, "{u:?} {:?}", &i.rgb[o..o + 3]) }
        std::fs::remove_file(f).unwrap();
    }

    #[test]
    fn propone_un_pellejo_y_no_una_pata_ni_un_cable() {
        // Un tablero de 1,2 × 0,8 m y 3 cm de grueso con una pata, un cable que sale por el canto y, colgando de otro canto, un pellejo arrugado de 5 × 7 × 1 cm.
        let mut m = Mesh::default();
        let caja = |m: &mut Mesh, lo: Vec3, hi: Vec3, l: f32| {
            let d = hi - lo;
            let (x, y, z) = (Vec3::X * d.x, Vec3::Y * d.y, Vec3::Z * d.z);
            chapa(m, lo, x, z, l); chapa(m, lo + y, z, x, l); chapa(m, lo, y, x, l); chapa(m, lo + z, x, y, l); chapa(m, lo, z, y, l); chapa(m, lo + x, y, z, l);
        };
        caja(&mut m, Vec3::new(0.0, 0.7, 0.0), Vec3::new(1.2, 0.73, 0.8), 0.01);
        caja(&mut m, Vec3::new(0.05, 0.0, 0.05), Vec3::new(0.09, 0.7, 0.09), 0.01);
        caja(&mut m, Vec3::new(1.2, 0.71, 0.4), Vec3::new(1.5, 0.718, 0.408), 0.004);
        let v = sobrantes(&m, None).1;
        assert!(v.iter().all(|s| s.motivo != HILACHA), "{v:?}");
        // El pellejo, cosido al agujero que deja en el canto: los vértices coinciden.
        let mut m = perfora(&m, &|c| c.z > 0.7999 && (0.55..0.60).contains(&c.x) && (0.71..0.72).contains(&c.y));
        let a = m.positions.len();
        caja(&mut m, Vec3::new(0.55, 0.71, 0.8), Vec3::new(0.60, 0.72, 0.87), 0.01);
        for p in &mut m.positions[a..] { p[1] += 0.003 * (p[2] * 300.0).sin() * (p[0] * 250.0).cos() * ((p[2] - 0.8) / 0.01).clamp(0.0, 1.0) }
        let mut m = perfora(&m, &|c| (c.z - 0.8).abs() < 1e-5 && (0.55..0.60).contains(&c.x) && (0.71..0.72).contains(&c.y));
        m.recompute_normals();
        let (t, v) = sobrantes(&m, None);
        assert!(v.iter().any(|s| s.motivo == HILACHA), "{v:?} {:?}", delgadas(&m, 0.02).iter().map(|d| (d.area, d.centro, d.apoyos, d.contacto, d.arrugas)).collect::<Vec<_>>());
        for (i, s) in v.iter().enumerate() {
            if s.motivo != HILACHA { continue }
            assert!(s.seguro < 0.25);
            assert!(t.iter().zip(m.indices.chunks_exact(3)).filter(|(k, _)| **k == i as u32 + 1).all(|(_, q)| centro(&m, q).z > 0.79));
        }
    }

    #[test]
    fn no_confunde_la_mesa_con_un_techo_mas_grande() {
        // Una mesa de dos metros cuadrados con dos cajas y una pared detrás, y un techo de cinco a 2,5 m.
        let mut m = Mesh::default();
        chapa(&mut m, Vec3::ZERO, Vec3::X * 1.6, Vec3::Z * -0.8, 0.05);
        chapa(&mut m, Vec3::new(0.0, 0.0, -0.8), Vec3::X * 1.6, Vec3::Y * 0.5, 0.05);
        for x in [0.3, 1.0] {
            chapa(&mut m, Vec3::new(x, 0.0, -0.3), Vec3::X * 0.3, Vec3::Y * 0.3, 0.05);
            chapa(&mut m, Vec3::new(x + 0.3, 0.0, -0.3), Vec3::Z * -0.3, Vec3::Y * 0.3, 0.05);
        }
        let mesa = m.indices.len() / 3;
        chapa(&mut m, Vec3::new(1.0, 2.0, -5.0), Vec3::X * 2.5, Vec3::Z * 2.0, 0.05);
        let (t, v) = sobrantes(&m, None);
        assert!(t[..mesa].iter().all(|t| *t == 0) && t[mesa..].iter().all(|t| *t == 1) && v[0].motivo == LEJOS, "{v:?}");
        // Diciéndole que se escaneaba el techo, es al revés.
        let (t, _) = sobrantes(&m, Some(Vec3::new(2.0, 1.8, -4.0)));
        assert!(t[mesa..].iter().all(|t| *t == 0) && t[0] > 0);
    }

    #[test]
    fn al_tocar_corta_por_el_cuello_y_por_el_canto() {
        let (m, [a, b, _]) = cuarto(0.05);
        let marca = |p: [f32; 3], t: f32| trozo(&m, p.into(), t).unwrap();
        // En la pared del fondo: solo ella, no la del cuarto.
        let v = marca([1.5, 1.2, -3.0], 0.8);
        let pared = 60 * 60 * 2..60 * 60 * 2 + 60 * 48 * 2;
        assert!(v[pared.clone()].iter().filter(|v| **v).count() > pared.len() * 9 / 10, "{}", v[pared.clone()].iter().filter(|v| **v).count());
        assert!((0..m.indices.len() / 3).filter(|i| v[*i] && !pared.contains(i)).count() < 200);
        // Crece poco a poco.
        let n: Vec<usize> = [0.0, 0.25, 0.5, 0.75].iter().map(|t| marca([1.5, 1.2, -3.0], *t).iter().filter(|v| **v).count()).collect();
        assert!(n[0] > 10 && n.windows(2).all(|n| n[1] > n[0]), "{n:?}");
        // En la otra habitación: no se lleva el cuarto. Y con todo, lo unido.
        let v = marca([5.5, 0.5, -1.0], 0.5);
        assert!(v[..a].iter().all(|v| !v) && v[a..b].iter().any(|v| *v));
        let v = marca([5.5, 0.5, -1.0], 1.0);
        assert!(v[a..b].iter().filter(|v| **v).count() > (b - a) * 9 / 10);
        assert!(trozo(&m, Vec3::splat(9.0), 0.5).is_none());
    }

    #[test]
    fn el_lazo_no_atraviesa() {
        let mut m = Mesh::default();
        chapa(&mut m, Vec3::new(-1.0, -1.0, -2.0), Vec3::X * 2.0, Vec3::Y * 2.0, 0.1);
        let n = m.indices.len() / 3;
        chapa(&mut m, Vec3::new(-1.0, -1.0, -3.0), Vec3::X * 2.0, Vec3::Y * 2.0, 0.1);
        let vp = Mat4::perspective_rh(1.2, 1.0, 0.1, 10.0);
        let p = [Vec2::new(0.4, 0.4), Vec2::new(0.6, 0.4), Vec2::new(0.6, 0.6), Vec2::new(0.4, 0.6)];
        let (ve, todo) = (lazo(&m, vp, &p, true), lazo(&m, vp, &p, false));
        let cuantos = |v: &[bool]| v.iter().filter(|v| **v).count();
        assert!(cuantos(&ve[..n]) > 20 && cuantos(&ve[n..]) == 0 && cuantos(&todo[n..]) > 20, "{} {} {}", cuantos(&ve[..n]), cuantos(&ve[n..]), cuantos(&todo[n..]));
        // Lo marcado está donde el dedo: en el centro de la primera pared.
        assert!((0..n).filter(|i| ve[*i]).all(|i| { let c = centro(&m, &m.indices[3 * i..3 * i + 3]); c.x.abs() < 0.35 && c.y.abs() < 0.35 }));
    }

    #[test]
    fn el_modelo_con_fotos_pierde_lo_mismo_y_conserva_la_imagen() {
        // Dos cuadrados de un metro, de solo dos triángulos, cada uno con media imagen: rojo degradado y azul degradado.
        let (w, h) = (512, 256);
        let atlas: Vec<u8> = (0..w * h).flat_map(|i| { let (x, y) = (i % w, i / w); if x < 256 { [200, y as u8 / 2, 0] } else { [0, y as u8 / 2, 200] } }).collect();
        let mut t = MallaTexturizada { ancho: w, alto: h, ..Default::default() };
        for k in 0..2 {
            let x = k as f32 * 2.0;
            t.posiciones.extend([[x, 0.0, 0.0], [x + 1.0, 0.0, 0.0], [x + 1.0, 1.0, 0.0], [x, 1.0, 0.0]]);
            let u = k as f32 * 0.5;
            t.uv.extend([[u + 0.02, 0.96], [u + 0.48, 0.96], [u + 0.48, 0.04], [u + 0.02, 0.04]]);
            let b = 4 * k as u32;
            t.indices.extend([b, b + 1, b + 2, b, b + 2, b + 3]);
        }
        let dir = std::env::temp_dir().join(format!("escaner_limpia_{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let r = dir.join("a.esc3d");
        std::fs::write(&r, t.esc3d(&crate::glb::jpeg(&atlas, w, h, 95).unwrap())).unwrap();
        // Queda el azul entero y del rojo, nada; y del azul se quita la mitad de arriba.
        let mut q = Mesh::default();
        chapa(&mut q, Vec3::new(2.0, 0.0, 0.002), Vec3::X, Vec3::Y * 0.5, 0.05);
        let n = recorta_esc3d(&r, &q, 0.0, &r).unwrap();
        assert_eq!(n, 3);
        let (m, jpg) = MallaTexturizada::lee_esc3d(&std::fs::read(&r).unwrap()).unwrap();
        assert!(m.posiciones.iter().all(|p| p[0] > 1.99 && p[1] < 0.53), "{:?}", m.posiciones.iter().fold(0f32, |a, p| a.max(p[1])));
        let area: f32 = m.indices.chunks_exact(3).map(|t| { let p = [0, 1, 2].map(|k| Vec3::from(m.posiciones[t[k] as usize])); 0.5 * (p[1] - p[0]).cross(p[2] - p[0]).length() }).sum();
        assert!((area - 0.5).abs() < 0.03, "{area}");
        // La imagen es más pequeña, y cada punto tiene el color que tenía.
        let i = crate::textura::lee_jpeg_bytes(jpg).unwrap();
        assert!(i.w * i.h < w * h * 7 / 10, "{} {}", i.w, i.h);
        for (p, u) in m.posiciones.iter().zip(&m.uv) {
            let (x, y) = (((u[0] * i.w as f32) as usize).min(i.w - 1), ((u[1] * i.h as f32) as usize).min(i.h - 1));
            let c = &i.rgb[3 * (y * i.w + x)..];
            let g = (0.96 - 0.92 * p[1]) * 256.0 / 2.0;
            assert!(c[2] > 170 && c[0] < 40 && (c[1] as f32 - g).abs() < 12.0, "{p:?} {:?} {g}", &c[..3]);
        }
        // Y se mueve con la malla: la mitad de la izquierda, 5 mm hacia delante; la costura no se abre.
        let mut mov = q.clone();
        mov.positions.iter_mut().for_each(|p| p[2] += if p[0] < 2.5 { 0.005 } else { 0.0 });
        mueve_esc3d(&r, &q, &mov, &r).unwrap();
        let (m2, _) = MallaTexturizada::lee_esc3d(&std::fs::read(&r).unwrap()).unwrap();
        assert!(m2.indices.len() == m.indices.len());
        for p in &m2.posiciones { let z = if p[0] < 2.44 { 0.005 } else if p[0] > 2.56 { 0.0 } else { continue }; assert!((p[2] - z).abs() < 0.0003, "{p:?}") }
        assert!(mueve_esc3d(&r, &q, &Mesh::default(), &r).is_err());
        // Si no es la malla de ese modelo, no toca nada.
        let antes = std::fs::read(&r).unwrap();
        let mut otra = Mesh::default();
        chapa(&mut otra, Vec3::splat(50.0), Vec3::X, Vec3::Y, 0.1);
        assert!(recorta_esc3d(&r, &otra, 0.0, &r).is_err() && std::fs::read(&r).unwrap() == antes);
        std::fs::remove_dir_all(&dir).unwrap();
    }
}
