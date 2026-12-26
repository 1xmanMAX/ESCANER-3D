//! Malla de un volumen con las paredes finas guardadas por lados (`FusionOptions::split_sides`).
//!
//! Donde dos lados opuestos hablan del mismo vóxel, una sola distancia no puede tener las dos superficies: una se come a la otra y
//! sale un agujero. Aquí la malla de siempre es la base; se le quitan las caras que se apartan de lo que vio su propio lado, se
//! cosen las que faltan con lo que vio cada lado, y lo quitado que nadie sustituyó vuelve. Sustituir la zona entera se probó y abre
//! agujeros en lo macizo (elefante: del 9 al 14 %).

use crate::mesh::Mesh;
use crate::surface_nets::{AXES, CORNERS, EDGES, extract_cells};
use crate::tsdf::{BLOCK, BLOCK_VOXELS, Block, TsdfVolume, local_index, opposite};
use glam::{IVec3, Vec3};
use rustc_hash::{FxHashMap, FxHashSet};

/// Peso mínimo de un lado respecto al otro: visto mucho menos, es ruido.
const MINORITY: f32 = 0.1;
/// Un vértice a más de esto (m) de lo que vio su lado es mezcla de las dos caras.
const FAR: f32 = 0.003;

/// Lo que sabe un vóxel del lado que mira hacia `d`: (bloque, índice, lo que dice el otro lado). Con un solo lado apuntado vale el
/// normal, salvo que sea el contrario.
fn side(vol: &TsdfVolume, g: IVec3, d: Vec3, min_weight: f32) -> Option<(&Block, usize, Option<f32>)> {
    let b = *vol.index.get(&g.div_euclid(IVec3::splat(BLOCK)))? as usize;
    let l = g.rem_euclid(IVec3::splat(BLOCK));
    let i = local_index(l.x, l.y, l.z);
    if let Some(s) = &vol.sides[b] {
        let w = [0, 1].map(|k| s[k].weight(i));
        if w[0].min(w[1]) >= min_weight.max(MINORITY * w[0].max(w[1])) && opposite(s[0].facing(i), s[1].facing(i)) {
            let k = (s[0].facing(i).dot(d) < s[1].facing(i).dot(d)) as usize;
            return Some((&s[k], i, Some(s[1 - k].tsdf(i))));
        }
    }
    let main = &vol.blocks[b];
    (main.weight(i) >= min_weight && main.facing(i).dot(d) > 0.0).then_some((main, i, None))
}
/// Un vóxel del volumen normal.
fn voxel(vol: &TsdfVolume, g: IVec3, min_weight: f32) -> Option<(&Block, usize)> {
    let b = &vol.blocks[*vol.index.get(&g.div_euclid(IVec3::splat(BLOCK)))? as usize];
    let l = g.rem_euclid(IVec3::splat(BLOCK));
    let i = local_index(l.x, l.y, l.z);
    (b.weight(i) >= min_weight).then_some((b, i))
}

pub fn extract(vol: &TsdfVolume, min_weight: f32) -> Mesh {
    let min_weight = min_weight.max(1e-6);
    let (mut mesh, ids) = extract_cells(vol, min_weight, |_| true);
    // Vóxeles vistos por dos lados, y las celdas de la malla normal que tienen cerca.
    let mut two: Vec<IVec3> = Vec::new();
    let mut near: FxHashSet<IVec3> = FxHashSet::default();
    for (b, s) in vol.sides.iter().enumerate().filter_map(|(b, s)| Some((b, s.as_ref()?))) {
        for i in (0..BLOCK_VOXELS as i32).filter(|&i| s[0].weight(i as usize) > 0.0 && s[1].weight(i as usize) > 0.0) {
            let v = vol.coords[b] * BLOCK + IVec3::new(i % BLOCK, i / BLOCK % BLOCK, i / (BLOCK * BLOCK));
            two.push(v);
            near.insert(v.div_euclid(IVec3::splat(4)));
        }
    }
    let around = |c: IVec3| (0..27).map(move |k| c + IVec3::new(k % 3 - 1, k / 3 % 3 - 1, k / 9 - 1));
    let zone: FxHashSet<IVec3> = near.iter().flat_map(|c| around(*c)).collect();
    let mut at: FxHashMap<IVec3, u32> = ids.iter().enumerate().filter(|(_, c)| zone.contains(&c.div_euclid(IVec3::splat(4)))).map(|(i, c)| (*c, i as u32)).collect();
    let normals = mesh.normals.clone();
    let mut bad: FxHashSet<u32> = FxHashSet::default();
    let vs = vol.params.voxel_size;
    let mut made: FxHashMap<IVec3, Vec<(Vec3, u32)>> = FxHashMap::default();
    // Vértice de la celda (posición, normal, color) según el lado que mira hacia `d`.
    let own = |c: IVec3, d: Vec3| -> Option<(Vec3, Vec3, [u8; 3])> {
        let (mut val, mut other, mut color, mut colored) = ([0f32; 8], [None; 8], [0f32; 3], 0.0);
        for (n, o) in CORNERS.iter().enumerate() {
            let Some((b, i, back)) = side(vol, c + *o, d, min_weight) else {
                // Solo lo vio el otro lado: la pared es fina, así que lo de fuera de allí es lo de dentro de aquí.
                let (b, i) = voxel(vol, c + *o, min_weight * 0.4)?;
                val[n] = if b.facing(i).dot(d) > 0.0 { b.tsdf(i) } else { -b.tsdf(i) };
                continue;
            };
            (val[n], other[n]) = (b.tsdf(i), back);
            color.iter_mut().zip(b.color(i)).for_each(|(c, x)| *c += x);
            colored += 1.0;
        }
        let (mut p, mut n) = (Vec3::ZERO, 0.0);
        for &(a, b) in &EDGES {
            if (val[a] >= 0.0) != (val[b] >= 0.0) {
                p += CORNERS[a].as_vec3().lerp(CORNERS[b].as_vec3(), val[a] / (val[a] - val[b]));
                n += 1.0;
            }
        }
        if n == 0.0 || colored == 0.0 {
            return None;
        }
        let p = p / n;
        let g = |a: [usize; 4], b: [usize; 4]| a.iter().map(|&i| val[i]).sum::<f32>() - b.iter().map(|&i| val[i]).sum::<f32>();
        let normal = Vec3::new(g([1, 3, 5, 7], [0, 2, 4, 6]), g([2, 3, 6, 7], [0, 1, 4, 5]), g([4, 5, 6, 7], [0, 1, 2, 3])).normalize_or_zero();
        // Que mire hacia su lado: si no, es donde acaba su banda.
        if normal.dot(d) < -0.2 {
            return None;
        }
        // Si para el otro lado este punto ya está fuera, las dos caras se han cruzado (ruido mayor que la pared): se retira la
        // mitad, y un cuarto de milímetro más.
        let push = if other.iter().all(|o| o.is_some()) {
            let w = |k: usize| (CORNERS[k].as_vec3() * p + (1.0 - CORNERS[k].as_vec3()) * (1.0 - p)).element_product();
            let depth = (0..8).map(|k| other[k].unwrap_or(0.0) * w(k)).sum::<f32>() * vol.params.truncation;
            ((depth + 0.0005) * 0.5).clamp(0.0, 1.5 * vs)
        } else {
            0.0
        };
        Some(((c.as_vec3() + 0.5 + p) * vs + normal * push, normal, color.map(|c| (c / colored) as u8)))
    };
    // Fuera los vértices normales que son mezcla de las dos caras.
    let cells: FxHashSet<IVec3> = two.iter().flat_map(|v| CORNERS.iter().map(move |o| *v - *o)).collect();
    for c in cells {
        let Some(&i) = at.get(&c) else { continue };
        let q = Vec3::from(mesh.positions[i as usize]) / vs - 0.5 - c.as_vec3();
        let (mut off, mut sum) = (0.0, 0.0);
        for o in CORNERS {
            if let Some((b, k, Some(_))) = side(vol, c + o, normals[i as usize].into(), min_weight) {
                let w = (o.as_vec3() * q + (1.0 - o.as_vec3()) * (1.0 - q)).element_product();
                off += w * b.tsdf(k);
                sum += w;
            }
        }
        if sum >= 0.3 && (off / sum).abs() * vol.params.truncation >= FAR {
            bad.insert(i);
            at.remove(&c);
        }
    }
    let (removed, kept): (Vec<&[u32]>, Vec<&[u32]>) = mesh.indices.chunks_exact(3).partition(|t| t.iter().any(|i| bad.contains(i)));
    let (removed, kept) = (removed.concat(), kept.concat());
    mesh.indices = kept;
    // El vértice normal de la celda, si mira hacia `d`.
    let normal_vertex = |c: IVec3, d: Vec3| at.get(&c).copied().filter(|&i| Vec3::from(normals[i as usize]).dot(d) > 0.5);
    let mut vertex = |mesh: &mut Mesh, c: IVec3, d: Vec3| -> Option<u32> {
        if let Some(i) = normal_vertex(c, d) {
            return Some(i);
        }
        if let Some((_, i)) = made.get(&c).and_then(|m| m.iter().find(|(e, _)| e.dot(d) > 0.0)) {
            return Some(*i);
        }
        let (p, n, color) = own(c, d)?;
        mesh.positions.push(p.to_array());
        mesh.normals.push(n.to_array());
        mesh.colors.push(color);
        let i = mesh.positions.len() as u32 - 1;
        made.entry(c).or_default().push((d, i));
        Some(i)
    };
    let mut done: FxHashSet<(IVec3, usize)> = FxHashSet::default();
    for v in two {
        let faces = {
            let (b, l) = (vol.index[&v.div_euclid(IVec3::splat(BLOCK))] as usize, v.rem_euclid(IVec3::splat(BLOCK)));
            let s = vol.sides[b].as_ref().unwrap();
            [0, 1].map(|k| s[k].facing(local_index(l.x, l.y, l.z)))
        };
        for (a, c) in (0..3).flat_map(|a| [(a, v), (a, v - AXES[a])]) {
            if !done.insert((c, a)) {
                continue;
            }
            for d in faces {
                let (Some(p), Some(q)) = (side(vol, c, d, min_weight), side(vol, c + AXES[a], d, min_weight)) else { continue };
                let (sp, sq) = (p.0.tsdf(p.1) >= 0.0, q.0.tsdf(q.1) >= 0.0);
                // El cruce ha de ser del lado que se busca: fuera hacia donde mira.
                if sp == sq || (d[a] > 0.0) == sp && d[a].abs() > 0.3 {
                    continue;
                }
                let (e1, e2) = (AXES[(a + 1) % 3], AXES[(a + 2) % 3]);
                let ring = [c, c - e1, c - e1 - e2, c - e2];
                if ring.iter().all(|c| normal_vertex(*c, d).is_some()) {
                    continue;
                }
                let [Some(i0), Some(i1), Some(i2), Some(i3)] = ring.map(|c| vertex(&mut mesh, c, d)) else { continue };
                mesh.indices.extend(if sp { [i0, i3, i2, i0, i2, i1] } else { [i0, i1, i2, i0, i2, i3] });
            }
        }
    }
    // Lo quitado que nadie sustituyó cerca vuelve: mejor desviado que agujereado.
    let replaced = |i: &u32| {
        let c = ids[*i as usize];
        bad.contains(i) && around(c).any(|e| (e - c).abs().element_sum() < 2 && made.contains_key(&e))
    };
    mesh.indices.extend(removed.chunks_exact(3).filter(|t| !t.iter().any(replaced)).flatten());
    mesh
}

/// En prueba: guardar por separado los dos lados de las paredes finas. Llamar antes de escanear y después de
/// `esc_scanner_set_object_mode`, que lo apaga.
///
/// # Safety
/// `s` válido o NULL.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esc_scanner_set_split_sides(s: *mut crate::ffi::EscScanner, on: u8) {
    if let Some(s) = unsafe { s.as_mut() } {
        s.volume.options.split_sides = on != 0;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::camera::Intrinsics;
    use crate::tsdf::{DepthFrame, FusionOptions, TsdfParams};
    use glam::Mat4;

    /// Una tapa de 30×20 cm y 2 mm de grosor, de pie, vista por delante y por detrás, con 3 mm de ruido suave y 4 mm de deriva. Vóxel de 5 mm.
    fn lid(o: FusionOptions) -> TsdfVolume {
        let mut vol = TsdfVolume::new(TsdfParams { voxel_size: 0.005, truncation: 0.02, max_depth: 2.0, ..Default::default() });
        vol.options = o;
        let (w, h) = (256usize, 192usize);
        let k = Intrinsics { fx: 212.0, fy: 212.0, cx: 128.0, cy: 96.0 };
        for i in 0..40 {
            let a = (i / 2) as f32 * 0.09 - 0.9 + if i % 2 == 0 { 0.0 } else { std::f32::consts::PI };
            let eye = Vec3::new(a.sin() * 0.6, 0.1, a.cos() * 0.6);
            let z = -eye.normalize();
            let x = z.cross(Vec3::Y).normalize();
            let pose = Mat4::from_cols(x.extend(0.0), z.cross(x).extend(0.0), z.extend(0.0), eye.extend(1.0));
            let depth: Vec<f32> = (0..w * h).map(|j| {
                let d = pose.transform_vector3(k.unproject((j % w) as f32 + 0.5, (j / w) as f32 + 0.5, 1.0));
                let (a, b) = ((-Vec3::new(0.15, 0.1, 0.001) - eye) / d, (Vec3::new(0.15, 0.1, 0.001) - eye) / d);
                let (near, far) = (a.min(b).max_element(), a.max(b).min_element());
                let p = eye + d * near;
                if near < far { near + 0.004 * (i as f32 * 1.7).sin() + 0.003 * (p.x * 60.0 + i as f32).sin() * (p.y * 70.0).cos() } else { 0.0 }
            }).collect();
            vol.integrate(&DepthFrame { depth: &depth, width: w, height: h, stride: w, confidence: None, min_confidence: 0, intrinsics: k, cam_to_world: pose, color: None });
        }
        vol
    }

    /// Parte de cada cara (sin 2 cm de borde) con malla a menos de 5 mm que mira hacia donde debe.
    fn covered(m: &Mesh) -> f32 {
        let c: Vec<(Vec3, Vec3)> = m.indices.chunks_exact(3).map(|t| {
            let [a, b, c] = [t[0], t[1], t[2]].map(|i| Vec3::from(m.positions[i as usize]));
            ((a + b + c) / 3.0, (b - a).cross(c - a))
        }).collect();
        let mut seen = 0;
        for i in 0..27 * 17 * 2 {
            let (x, y, side) = ((i % 27) as f32 * 0.01 - 0.13, (i / 27 % 17) as f32 * 0.01 - 0.08, if i / 459 == 0 { 1.0 } else { -1.0 });
            let q = Vec3::new(x, y, 0.001 * side);
            seen += c.iter().any(|(p, n)| n.z * side > 0.0 && (*p - q).abs().cmplt(Vec3::new(0.006, 0.006, 0.005)).all()) as u32;
        }
        seen as f32 / 918.0
    }

    #[test]
    fn a_thin_lid_keeps_both_faces() {
        let old = covered(&extract(&lid(FusionOptions::object()), 0.5));
        let vol = lid(FusionOptions { split_sides: true, ..FusionOptions::object() });
        let new = covered(&extract(&vol, 0.5));
        assert!(new > 0.97 && new > old + 0.1, "{old} → {new}");
        // `extract_mesh` lo usa solo cuando hay lados guardados.
        assert_eq!(crate::surface_nets::extract_mesh(&vol, 0.5).indices.len(), extract(&vol, 0.5).indices.len());
    }

    /// En algo grueso no se guarda nada aparte: ni memoria ni cambios.
    #[test]
    fn solid_things_cost_nothing() {
        let vol = |on: bool| {
            let mut v = TsdfVolume::new(TsdfParams { voxel_size: 0.01, truncation: 0.04, ..Default::default() });
            v.options = FusionOptions { split_sides: on, ..Default::default() };
            let depth: Vec<f32> = (0..128 * 96).map(|i| 1.0 + 0.1 * ((i % 128) as f32 * 0.05).sin()).collect();
            v.integrate(&DepthFrame { depth: &depth, width: 128, height: 96, stride: 128, confidence: None, min_confidence: 0,
                intrinsics: Intrinsics { fx: 106.0, fy: 106.0, cx: 64.0, cy: 48.0 }, cam_to_world: Mat4::IDENTITY, color: None });
            v
        };
        let (a, b) = (vol(false), vol(true));
        assert!(b.sides.iter().all(|s| s.is_none()));
        assert_eq!(crate::surface_nets::extract_mesh(&a, 0.2).positions, crate::surface_nets::extract_mesh(&b, 0.2).positions);
    }
}
