//! Grafo de poses global: reparte la deriva entre todas las secciones de un proyecto.
//!
//! Formulación (docs/analisis/05 §4): nodos = poses sección → proyecto (SE(3), f64). Factores:
//! - **Relativos** `T_j ≈ T_i · Z_ij` con información 6×6: odometría ARKit (secciones consecutivas
//!   de una jornada comparten marco, con deriva que crece con la distancia) y cierres por ICP.
//!   Los cierres llevan núcleo robusto (Cauchy) y, como RTAB-Map, se rechazan si tras optimizar su
//!   error supera el umbral χ² (se quita el peor y se repite).
//! - **Gravedad**: ARKit mide la inclinación con mucha precisión → el eje vertical de cada sección
//!   debe seguir vertical.
//! - **Puntos de control**: `T_i · p ≈ X` (X ya en el marco del proyecto) con σ en metros.
//! - **Prior** muy débil en todos los nodos: fija el gauge.
//!
//! Optimización: Levenberg-Marquardt con jacobianos numéricos y ecuaciones normales densas
//! (6N × 6N; con cientos de secciones sigue siendo rápido). Retracción: R ← Exp(ω)·R, t ← t + v.

use glam::{DMat3, DMat4, DQuat, DVec3};

pub type Info6 = [[f64; 6]; 6];

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum EdgeKind {
    /// Odometría (ARKit): no robusta, nunca se rechaza.
    Odometry,
    /// Cierre (ICP entre secciones que solapan): robusto y rechazable.
    Loop,
}

#[derive(Clone, Debug)]
pub struct Edge {
    pub i: usize,
    pub j: usize,
    /// Medida: T_i⁻¹ · T_j.
    pub z: DMat4,
    /// Información en el orden (ωx ωy ωz, tx ty tz).
    pub info: Info6,
    pub kind: EdgeKind,
    pub active: bool,
}

#[derive(Clone, Debug)]
pub struct PointFactor {
    pub node: usize,
    pub local: DVec3,
    pub target: DVec3,
    pub sigma: f64,
}

#[derive(Clone, Copy, Debug)]
pub struct Options {
    pub max_iterations: u32,
    /// σ de la inclinación (rad) para el factor de gravedad; 0 = sin factor.
    pub gravity_sigma: f64,
    /// Umbral χ² para rechazar cierres (6 g.l.; 22,46 = 99,9 %).
    pub reject_chi2: f64,
    /// Escala del núcleo de Cauchy en unidades de σ.
    pub cauchy_c: f64,
}

impl Default for Options {
    fn default() -> Self {
        Self { max_iterations: 50, gravity_sigma: 0.3f64.to_radians(), reject_chi2: 22.46, cauchy_c: 3.0 }
    }
}

#[derive(Clone, Debug, Default)]
pub struct Report {
    pub iterations: u32,
    pub initial_cost: f64,
    pub final_cost: f64,
    /// Índices de aristas de cierre desactivadas por inconsistentes.
    pub rejected: Vec<usize>,
    /// χ² final de cada arista (desactivadas incluidas, para mostrarlo).
    pub edge_chi2: Vec<f64>,
}

#[derive(Clone, Debug, Default)]
pub struct PoseGraph {
    pub nodes: Vec<DMat4>,
    pub fixed: Vec<bool>,
    pub edges: Vec<Edge>,
    pub points: Vec<PointFactor>,
}

// ───────────────────────────── utilidades SE(3) ─────────────────────────────

fn rot(t: &DMat4) -> DMat3 {
    DMat3::from_mat4(*t)
}
fn trans(t: &DMat4) -> DVec3 {
    t.w_axis.truncate()
}
fn make(r: DMat3, t: DVec3) -> DMat4 {
    DMat4::from_cols(r.x_axis.extend(0.0), r.y_axis.extend(0.0), r.z_axis.extend(0.0), t.extend(1.0))
}
fn so3_log(r: DMat3) -> DVec3 {
    let mut q = DQuat::from_mat3(&r).normalize();
    if q.w < 0.0 {
        q = -q;
    }
    q.to_scaled_axis()
}
fn so3_exp(w: DVec3) -> DMat3 {
    DMat3::from_quat(DQuat::from_scaled_axis(w))
}
fn retract(t: &DMat4, d: &[f64]) -> DMat4 {
    make(so3_exp(DVec3::new(d[0], d[1], d[2])) * rot(t), trans(t) + DVec3::new(d[3], d[4], d[5]))
}
/// Inversa rígida.
fn inv(t: &DMat4) -> DMat4 {
    let r = rot(t).transpose();
    make(r, -(r * trans(t)))
}

/// Matriz de información diagonal a partir de σ de rotación (rad) y traslación (m).
pub fn diag_info(sigma_rot: f64, sigma_t: f64) -> Info6 {
    let mut m = [[0.0; 6]; 6];
    for k in 0..3 {
        m[k][k] = 1.0 / (sigma_rot * sigma_rot);
        m[k + 3][k + 3] = 1.0 / (sigma_t * sigma_t);
    }
    m
}

/// Raíz de la información (Cholesky, triangular inferior L con Ω = L·Lᵀ); residuo blanqueado = Lᵀ·r.
fn chol(a: &Info6) -> Option<Info6> {
    let mut l = [[0.0f64; 6]; 6];
    for i in 0..6 {
        for j in 0..=i {
            let s = a[i][j] - (0..j).map(|k| l[i][k] * l[j][k]).sum::<f64>();
            if i == j {
                if s <= 0.0 {
                    return None;
                }
                l[i][i] = s.sqrt();
            } else {
                l[i][j] = s / l[j][j];
            }
        }
    }
    Some(l)
}

// ───────────────────────────── residuos ─────────────────────────────

/// Un bloque de residuos blanqueados que depende de hasta dos nodos.
struct Block {
    nodes: [Option<usize>; 2],
    /// Peso robusto (IRLS) fijado al inicio de cada iteración.
    weight: f64,
    kind: Kind,
}

enum Kind {
    Edge(usize, Info6),
    Gravity(usize, f64),
    Point(usize),
    Prior(usize, DMat4),
}

impl PoseGraph {
    fn edge_residual(e: &Edge, ti: &DMat4, tj: &DMat4) -> [f64; 6] {
        let err = inv(&e.z) * inv(ti) * *tj;
        let w = so3_log(rot(&err));
        let t = trans(&err);
        [w.x, w.y, w.z, t.x, t.y, t.z]
    }

    fn whiten(l: &Info6, r: &[f64; 6]) -> Vec<f64> {
        // Lᵀ·r
        (0..6).map(|i| (i..6).map(|k| l[k][i] * r[k]).sum()).collect()
    }

    fn residual(&self, b: &Block, nodes: &[DMat4]) -> Vec<f64> {
        match &b.kind {
            Kind::Edge(k, l) => {
                let e = &self.edges[*k];
                Self::whiten(l, &Self::edge_residual(e, &nodes[e.i], &nodes[e.j]))
            }
            Kind::Gravity(n, sigma) => {
                // El eje vertical (y de ARKit) de la sección debe seguir siendo vertical.
                let up = rot(&nodes[*n]) * DVec3::Y;
                vec![up.x / sigma, up.z / sigma]
            }
            Kind::Point(k) => {
                let p = &self.points[*k];
                let d = (nodes[p.node].transform_point3(p.local) - p.target) / p.sigma;
                vec![d.x, d.y, d.z]
            }
            Kind::Prior(n, z) => {
                let err = inv(z) * nodes[*n];
                let w = so3_log(rot(&err)) ; // σ 1 rad
                let t = trans(&err) / 10.0; // σ 10 m
                vec![w.x, w.y, w.z, t.x, t.y, t.z]
            }
        }
    }

    fn blocks(&self, o: &Options, prior: &[DMat4]) -> Vec<Block> {
        let mut out = Vec::new();
        for (k, e) in self.edges.iter().enumerate() {
            if !e.active {
                continue;
            }
            if let Some(l) = chol(&e.info) {
                out.push(Block { nodes: [Some(e.i), Some(e.j)], weight: 1.0, kind: Kind::Edge(k, l) });
            }
        }
        if o.gravity_sigma > 0.0 {
            for n in 0..self.nodes.len() {
                out.push(Block { nodes: [Some(n), None], weight: 1.0, kind: Kind::Gravity(n, o.gravity_sigma) });
            }
        }
        for (k, p) in self.points.iter().enumerate() {
            out.push(Block { nodes: [Some(p.node), None], weight: 1.0, kind: Kind::Point(k) });
        }
        // Prior muy débil (57°, 10 m) en todos los nodos: fija el gauge y las componentes sueltas
        // sin influir a escala de centímetros.
        for (n, t) in prior.iter().enumerate() {
            out.push(Block { nodes: [Some(n), None], weight: 1.0, kind: Kind::Prior(n, *t) });
        }
        out
    }

    fn cost(&self, blocks: &[Block], nodes: &[DMat4]) -> f64 {
        blocks.iter().map(|b| b.weight * self.residual(b, nodes).iter().map(|v| v * v).sum::<f64>()).sum()
    }

    /// χ² de una arista con las poses actuales.
    pub fn edge_chi2(&self, k: usize) -> f64 {
        let e = &self.edges[k];
        let r = Self::edge_residual(e, &self.nodes[e.i], &self.nodes[e.j]);
        (0..6).map(|a| (0..6).map(|b| r[a] * e.info[a][b] * r[b]).sum::<f64>()).sum()
    }

    fn solve_lm(&mut self, o: &Options, prior: &[DMat4], report: &mut Report) {
        let n = self.nodes.len();
        let mut param = vec![None; n];
        let mut np = 0;
        for i in 0..n {
            if !self.fixed.get(i).copied().unwrap_or(false) {
                param[i] = Some(np);
                np += 6;
            }
        }
        if np == 0 {
            return;
        }
        let mut blocks = self.blocks(o, prior);
        let mut lambda = 1e-4;
        let h_step = 1e-7;
        for _ in 0..o.max_iterations {
            report.iterations += 1;
            // Pesos robustos (Cauchy) solo para los cierres.
            for b in blocks.iter_mut() {
                if let Kind::Edge(k, _) = b.kind {
                    if self.edges[k].kind == EdgeKind::Loop {
                        let chi2 = self.edge_chi2(k);
                        b.weight = 1.0 / (1.0 + chi2 / (o.cauchy_c * o.cauchy_c));
                    }
                }
            }
            let cost0 = self.cost(&blocks, &self.nodes);
            let mut h = vec![0.0f64; np * np];
            let mut g = vec![0.0f64; np];
            let mut scratch = self.nodes.clone();
            for b in &blocks {
                let r0 = self.residual(b, &self.nodes);
                let m = r0.len();
                // Jacobiano numérico (diferencias centradas) respecto a los nodos libres del bloque.
                let mut cols: Vec<(usize, Vec<f64>)> = Vec::new();
                for node in b.nodes.iter().flatten() {
                    let Some(base) = param[*node] else { continue };
                    for k in 0..6 {
                        let mut d = [0.0; 6];
                        d[k] = h_step;
                        scratch[*node] = retract(&self.nodes[*node], &d);
                        let rp = self.residual(b, &scratch);
                        d[k] = -h_step;
                        scratch[*node] = retract(&self.nodes[*node], &d);
                        let rm = self.residual(b, &scratch);
                        scratch[*node] = self.nodes[*node];
                        cols.push((base + k, (0..m).map(|a| (rp[a] - rm[a]) / (2.0 * h_step)).collect()));
                    }
                }
                for (ca, ja) in &cols {
                    g[*ca] += b.weight * (0..m).map(|a| ja[a] * r0[a]).sum::<f64>();
                    for (cb, jb) in &cols {
                        h[ca * np + cb] += b.weight * (0..m).map(|a| ja[a] * jb[a]).sum::<f64>();
                    }
                }
            }
            // Levenberg-Marquardt.
            let mut accepted = false;
            for _ in 0..10 {
                let mut a = h.clone();
                for i in 0..np {
                    a[i * np + i] += lambda * (h[i * np + i] + 1e-9);
                }
                let Some(delta) = cholesky_solve(&mut a, &g, np) else {
                    lambda *= 10.0;
                    continue;
                };
                let mut cand = self.nodes.clone();
                for i in 0..n {
                    if let Some(base) = param[i] {
                        let d: Vec<f64> = (0..6).map(|k| -delta[base + k]).collect();
                        cand[i] = retract(&self.nodes[i], &d);
                    }
                }
                let cost1 = self.cost(&blocks, &cand);
                if cost1 < cost0 {
                    self.nodes = cand;
                    lambda = (lambda * 0.3).max(1e-9);
                    accepted = true;
                    if (cost0 - cost1) < 1e-10 * cost0.max(1e-12) {
                        return;
                    }
                    break;
                }
                lambda *= 10.0;
            }
            if !accepted {
                return;
            }
        }
    }

    /// Optimiza el grafo. Rechaza cierres inconsistentes uno a uno (el peor primero).
    pub fn optimize(&mut self, o: &Options) -> Report {
        let mut report = Report::default();
        self.fixed.resize(self.nodes.len(), false);
        let start = self.nodes.clone();
        report.initial_cost = {
            let b = self.blocks(o, &start);
            self.cost(&b, &self.nodes)
        };
        loop {
            self.solve_lm(o, &start, &mut report);
            let worst = (0..self.edges.len())
                .filter(|&k| self.edges[k].active && self.edges[k].kind == EdgeKind::Loop)
                .map(|k| (k, self.edge_chi2(k)))
                .max_by(|a, b| a.1.total_cmp(&b.1));
            match worst {
                Some((k, chi2)) if chi2 > o.reject_chi2 => {
                    self.edges[k].active = false;
                    report.rejected.push(k);
                    self.nodes = start.clone(); // reoptimizar sin el cierre malo desde el principio
                }
                _ => break,
            }
        }
        report.final_cost = {
            let b = self.blocks(o, &start);
            self.cost(&b, &self.nodes)
        };
        report.edge_chi2 = (0..self.edges.len()).map(|k| self.edge_chi2(k)).collect();
        report
    }
}

/// Cholesky denso in situ y resolución de A·x = g.
fn cholesky_solve(a: &mut [f64], g: &[f64], n: usize) -> Option<Vec<f64>> {
    for j in 0..n {
        let mut d = a[j * n + j];
        for k in 0..j {
            d -= a[j * n + k] * a[j * n + k];
        }
        if d <= 0.0 {
            return None;
        }
        let d = d.sqrt();
        a[j * n + j] = d;
        for i in j + 1..n {
            let mut s = a[i * n + j];
            for k in 0..j {
                s -= a[i * n + k] * a[j * n + k];
            }
            a[i * n + j] = s / d;
        }
    }
    let mut y = vec![0.0; n];
    for i in 0..n {
        let mut s = g[i];
        for k in 0..i {
            s -= a[i * n + k] * y[k];
        }
        y[i] = s / a[i * n + i];
    }
    let mut x = vec![0.0; n];
    for i in (0..n).rev() {
        let mut s = y[i];
        for k in i + 1..n {
            s -= a[k * n + i] * x[k];
        }
        x[i] = s / a[i * n + i];
    }
    Some(x)
}

/// Información de odometría ARKit entre dos secciones separadas `distance` metros:
/// deriva ≈ 1 % de la distancia + 1 cm, rumbo ≈ 0,5° + 0,3°/m.
pub fn arkit_odometry_info(distance: f64) -> Info6 {
    diag_info((0.5 + 0.3 * distance).to_radians(), 0.01 + 0.01 * distance)
}

// ───────────────────────────── Capa de proyecto ─────────────────────────────

/// Sección tal como la conoce la app.
#[derive(Clone, Debug)]
pub struct Section {
    /// Sección → proyecto (inicial y resultado).
    pub pose: DMat4,
    /// Centro de la sección en su marco local. El grafo trabaja con nodos centrados aquí: así las σ
    /// de rotación actúan sobre la sección y no sobre el origen de la jornada, que puede estar lejos.
    pub center: DVec3,
    pub jornada: u32,
    /// La jornada comparte el marco del proyecto (primera o relocalizada).
    pub in_project_frame: bool,
}

/// Resultado de un ICP por pares: fuente = sección `j` local, objetivo = sección `i` local.
#[derive(Clone, Debug)]
pub struct LoopMeasurement {
    pub i: usize,
    pub j: usize,
    /// T_i⁻¹·T_j medido (salida del ICP).
    pub z: DMat4,
    /// Información del ICP (perturbación izquierda en el marco de `i`).
    pub info: Info6,
}

/// Punto de control sobre una sección: `local` en el marco de la sección.
#[derive(Clone, Debug)]
pub struct ProjectGcp {
    pub section: usize,
    pub local: DVec3,
    pub survey: DVec3,
    pub sigma: f64,
}

#[derive(Clone, Debug, Default)]
pub struct ProjectReport {
    pub graph: Report,
    /// χ² y estado de cada medida ICP de entrada.
    pub loop_chi2: Vec<f64>,
    pub loop_active: Vec<bool>,
}

fn invert6(m: &Info6) -> Option<Info6> {
    let mut out = [[0.0; 6]; 6];
    let flat: Vec<f64> = m.iter().flatten().copied().collect();
    for c in 0..6 {
        let mut e = [0.0; 6];
        e[c] = 1.0;
        let x = cholesky_solve(&mut flat.clone(), &e, 6)?;
        for r in 0..6 {
            out[r][c] = x[r];
        }
    }
    Some(out)
}

/// Los miles de puntos de un ICP están correlacionados (mismo sensor, misma deriva interna): se
/// cuenta 1 de cada 100 como independiente.
const ICP_CORRELATION: f64 = 100.0;
/// Error sistemático mínimo de un ICP entre secciones.
const ICP_FLOOR_ROT_DEG: f64 = 0.1;
const ICP_FLOOR_T: f64 = 0.005;

/// Pasa la información del ICP (marco de `i`) a la del nodo `j` centrado y le añade el suelo de
/// error. En una dirección degenerada la varianza queda enorme: la arista no obliga en ella.
fn loop_info(info: &Info6, z: &DMat4, center_j: DVec3) -> Option<Info6> {
    let r = rot(z);
    let c = z.transform_point3(center_j);
    // Perturbación izquierda (ω_w, v_w) en función de la local (ω, t): ω_w = Rω; v_w = Rt + c×(Rω).
    let mut a = [[0.0; 6]; 6];
    for k in 0..3 {
        let col = r.col(k);
        let cr = c.cross(col);
        for m in 0..3 {
            a[m][k] = col[m];
            a[m + 3][k] = cr[m];
            a[m + 3][k + 3] = col[m];
        }
    }
    let mut h = [[0.0; 6]; 6];
    for x in 0..6 {
        for y in 0..6 {
            for p in 0..6 {
                for q in 0..6 {
                    h[x][y] += a[p][x] * info[p][q] * a[q][y];
                }
            }
        }
    }
    for k in 0..6 {
        // Regularización: σ máxima 1 rad / 10 m (tras dividir por la correlación).
        h[k][k] += ICP_CORRELATION * if k < 3 { 1.0 } else { 0.01 };
    }
    let mut cov = invert6(&h)?;
    for (k, row) in cov.iter_mut().enumerate() {
        for v in row.iter_mut() {
            *v *= ICP_CORRELATION;
        }
        let floor = if k < 3 { ICP_FLOOR_ROT_DEG.to_radians() } else { ICP_FLOOR_T };
        row[k] += floor * floor;
    }
    invert6(&cov)
}

/// Optimiza todas las secciones del proyecto. Con puntos de control, alterna el ajuste
/// CRS ↔ proyecto (`georef::fit`) con el grafo: corrige también la deriva no rígida, que una sola
/// transformación no puede absorber. `gcps` debe llevar solo puntos de control, no de comprobación.
pub fn optimize_project(
    sections: &mut [Section], loops: &[LoopMeasurement], gcps: &[ProjectGcp], model: crate::georef::Model, o: &Options,
) -> ProjectReport {
    let n = sections.len();
    let centre = |s: &Section| s.pose * DMat4::from_translation(s.center);
    let mut g = PoseGraph { nodes: sections.iter().map(centre).collect(), ..Default::default() };
    let dist = |a: usize, b: usize, g: &PoseGraph| (trans(&g.nodes[a]) - trans(&g.nodes[b])).length();

    for j in 1..n {
        // Odometría: la sección anterior de la misma jornada.
        if let Some(i) = (0..j).rev().find(|&i| sections[i].jornada == sections[j].jornada) {
            // Ambas están en el mismo marco ARKit: la medida es la identidad entre marcos locales.
            let z = DMat4::from_translation(-sections[i].center) * DMat4::from_translation(sections[j].center);
            let d = (sections[i].center - sections[j].center).length();
            g.edges.push(Edge { i, j, z, info: arkit_odometry_info(d), kind: EdgeKind::Odometry, active: true });
        } else if sections[j].in_project_frame {
            // Primera sección de una jornada relocalizada: atada a la más cercana de las anteriores
            // con la precisión típica de una relocalización (~1°, 3 cm + 1 %).
            let near = (0..j).filter(|&i| sections[i].in_project_frame).min_by(|&a, &b| dist(a, j, &g).total_cmp(&dist(b, j, &g)));
            if let Some(i) = near {
                let z = DMat4::from_translation(-sections[i].center) * DMat4::from_translation(sections[j].center);
                let d = dist(i, j, &g);
                g.edges.push(Edge { i, j, z, info: diag_info(1f64.to_radians(), 0.03 + 0.01 * d), kind: EdgeKind::Odometry, active: true });
            }
        }
    }
    let mut slot = Vec::with_capacity(loops.len());
    for l in loops {
        let valid = l.i < n && l.j < n && l.i != l.j;
        match valid.then(|| loop_info(&l.info, &l.z, sections[l.j].center)).flatten() {
            Some(info) => {
                let z = DMat4::from_translation(-sections[l.i].center) * l.z * DMat4::from_translation(sections[l.j].center);
                slot.push(Some(g.edges.len()));
                g.edges.push(Edge { i: l.i, j: l.j, z, info, kind: EdgeKind::Loop, active: true });
            }
            None => slot.push(None),
        }
    }

    let gcps: Vec<&ProjectGcp> = gcps.iter().filter(|p| p.section < n).collect();
    let mut graph = Report::default();
    let rounds = if gcps.len() >= model.min_points() { 8 } else { 1 };
    if rounds == 1 && n > 0 {
        g.fixed = vec![false; n];
        g.fixed[0] = true; // la sección de referencia define el marco
    }
    for round in 0..rounds {
        if rounds > 1 {
            let pairs: Vec<(DVec3, DVec3)> = gcps
                .iter()
                .map(|p| (g.nodes[p.section].transform_point3(p.local - sections[p.section].center), p.survey))
                .collect();
            let Ok(t) = crate::georef::fit(&pairs, model) else { break };
            g.points = gcps
                .iter()
                .map(|p| PointFactor {
                    node: p.section,
                    local: p.local - sections[p.section].center,
                    target: t.unapply(p.survey),
                    sigma: p.sigma.max(1e-3),
                })
                .collect();
        }
        let r = g.optimize(o);
        graph.iterations += r.iterations;
        if round == 0 {
            graph.initial_cost = r.initial_cost;
        }
        graph.final_cost = r.final_cost;
        graph.edge_chi2 = r.edge_chi2;
        graph.rejected.extend(r.rejected);
    }
    for (s, node) in sections.iter_mut().zip(&g.nodes) {
        s.pose = *node * DMat4::from_translation(-s.center);
    }
    ProjectReport {
        loop_chi2: slot.iter().map(|k| k.map_or(f64::NAN, |k| graph.edge_chi2[k])).collect(),
        loop_active: slot.iter().map(|k| k.is_some_and(|k| g.edges[k].active)).collect(),
        graph,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn pose(yaw_deg: f64, t: DVec3) -> DMat4 {
        make(DMat3::from_rotation_y(yaw_deg.to_radians()), t)
    }
    fn err(a: &DMat4, b: &DMat4) -> f64 {
        (trans(a) - trans(b)).length()
    }

    /// 12 secciones en un recorrido cerrado (edificio con patio): verdad en un cuadrado de 12 m.
    fn truth() -> Vec<DMat4> {
        (0..12)
            .map(|k| {
                let s = k as f64;
                let p = match k / 3 {
                    0 => DVec3::new(4.0 * s, 0.0, 0.0),
                    1 => DVec3::new(12.0, 0.0, -4.0 * (s - 3.0)),
                    2 => DVec3::new(12.0 - 4.0 * (s - 6.0), 0.0, -12.0),
                    _ => DVec3::new(0.0, 0.0, -12.0 + 4.0 * (s - 9.0)),
                };
                pose(0.0, p)
            })
            .collect()
    }

    /// Deriva ARKit simulada: cada tramo acumula 0,4° de rumbo y 1,5 cm de error.
    fn drifted(t: &[DMat4]) -> Vec<DMat4> {
        let mut out = vec![t[0]];
        for k in 1..t.len() {
            let rel = inv(&t[k - 1]) * t[k];
            let noise = pose(0.4, DVec3::new(0.015, 0.0, -0.01));
            out.push(out[k - 1] * rel * noise);
        }
        out
    }

    fn graph(truth: &[DMat4], measured: &[DMat4]) -> PoseGraph {
        let mut g = PoseGraph { nodes: measured.to_vec(), fixed: vec![true], ..Default::default() };
        for k in 1..measured.len() {
            let z = inv(&measured[k - 1]) * measured[k];
            g.edges.push(Edge { i: k - 1, j: k, z, info: arkit_odometry_info(4.0), kind: EdgeKind::Odometry, active: true });
        }
        // Cierre del bucle por ICP entre la última sección y la primera (preciso: 3 mm, 0,05°).
        let z = inv(&truth[0]) * truth[11];
        g.edges.push(Edge { i: 0, j: 11, z, info: diag_info(0.05f64.to_radians(), 0.003), kind: EdgeKind::Loop, active: true });
        g
    }

    #[test]
    fn loop_closure_distributes_drift() {
        let t = truth();
        let m = drifted(&t);
        let before = err(&m[11], &t[11]);
        let mut g = graph(&t, &m);
        let r = g.optimize(&Options::default());
        let after = (0..12).map(|k| err(&g.nodes[k], &t[k])).fold(0.0, f64::max);
        assert!(before > 0.5, "deriva simulada {before}");
        assert!(after < before * 0.25, "antes {before:.3} m, después máx {after:.3} m");
        assert!(r.rejected.is_empty());
        assert!(r.final_cost < r.initial_cost);
    }

    #[test]
    fn rejects_wrong_loop_closure() {
        let t = truth();
        let m = drifted(&t);
        let mut g = graph(&t, &m);
        // Cierre falso (ICP encajó en una zona repetida): 1,5 m desplazado con información alta.
        let z = inv(&t[3]) * pose(0.0, trans(&t[8]) + DVec3::new(1.5, 0.0, 0.0));
        g.edges.push(Edge { i: 3, j: 8, z, info: diag_info(0.05f64.to_radians(), 0.003), kind: EdgeKind::Loop, active: true });
        let r = g.optimize(&Options::default());
        assert_eq!(r.rejected, vec![12], "{:?}", r.edge_chi2);
        let after = (0..12).map(|k| err(&g.nodes[k], &t[k])).fold(0.0, f64::max);
        assert!(after < 0.2, "{after}");
    }

    #[test]
    fn control_points_anchor_and_correct() {
        let t = truth();
        let m = drifted(&t);
        let mut g = PoseGraph { nodes: m.clone(), ..Default::default() };
        for k in 1..m.len() {
            g.edges.push(Edge { i: k - 1, j: k, z: inv(&m[k - 1]) * m[k], info: arkit_odometry_info(4.0), kind: EdgeKind::Odometry, active: true });
        }
        // GCP en cuatro esquinas (sin cierre por ICP), σ 1 cm.
        for &k in &[0usize, 3, 6, 9] {
            for p in [DVec3::new(0.5, 0.0, 0.5), DVec3::new(-0.5, 1.0, 0.2)] {
                g.points.push(PointFactor { node: k, local: p, target: t[k].transform_point3(p), sigma: 0.01 });
            }
        }
        g.optimize(&Options::default());
        let after = (0..12).map(|k| err(&g.nodes[k], &t[k])).fold(0.0, f64::max);
        assert!(after < 0.15, "{after}");
        for &k in &[0usize, 3, 6, 9] {
            assert!(err(&g.nodes[k], &t[k]) < 0.03);
        }
    }

    #[test]
    fn gravity_removes_tilt() {
        let tilt = make(DMat3::from_rotation_x(1f64.to_radians()), DVec3::new(2.0, 0.0, 0.0));
        let mut g = PoseGraph { nodes: vec![DMat4::IDENTITY, tilt], ..Default::default() };
        g.edges.push(Edge { i: 0, j: 1, z: inv(&DMat4::IDENTITY) * tilt, info: diag_info(0.05, 0.01), kind: EdgeKind::Odometry, active: true });
        g.optimize(&Options::default());
        let up = rot(&g.nodes[1]) * DVec3::Y;
        assert!(up.y > (0.1f64.to_radians()).cos(), "{up:?}");
    }

    /// Muro ondulado + suelo alrededor de un pasillo cuadrado: nube de cada sección en marco jornada.
    fn section_cloud(k: usize, warp: &DMat4) -> Vec<glam::Vec3> {
        // Edificio: anillo de 12 m; cada sección ve los objetos a < 3,5 m de su centro.
        let c = trans(&truth()[k]);
        let w = inv(warp);
        let mut out = Vec::new();
        for b in 0..60u64 {
            // Cajas repartidas de forma pseudoaleatoria y fija por el recorrido.
            let h = |s: u64| ((b * 7919 + s * 104_729 + 13) * 2_654_435_761 % 1_000_003) as f64 / 1_000_003.0;
            let along = h(1) * 48.0;
            let base = match (along / 12.0) as u32 {
                0 => DVec3::new(along, 0.0, 0.0),
                1 => DVec3::new(12.0, 0.0, 12.0 - along),
                2 => DVec3::new(36.0 - along, 0.0, -12.0),
                _ => DVec3::new(0.0, 0.0, along - 48.0),
            } + DVec3::new(h(2) * 3.0 - 1.5, 0.0, h(3) * 3.0 - 1.5);
            let size = DVec3::new(0.3 + h(4) * 0.6, 0.4 + h(5), 0.3 + h(6) * 0.6);
            let r = DMat3::from_rotation_y(h(7) * 1.5);
            if (base - c).length() > 3.5 {
                continue;
            }
            let steps = 14;
            for a in 0..=steps {
                for d in 0..=steps {
                    let (u, v) = (a as f64 / steps as f64, d as f64 / steps as f64);
                    for f in [DVec3::new(u, v, 0.0), DVec3::new(u, v, 1.0), DVec3::new(0.0, v, u), DVec3::new(1.0, v, u), DVec3::new(u, 1.0, v)] {
                        out.push(w.transform_point3(base + r * (f * size)).as_vec3());
                    }
                }
            }
        }
        for a in -40..=40 {
            for d in -40..=40 {
                let p = c + DVec3::new(a as f64 * 0.08, -c.y, d as f64 * 0.08);
                out.push(w.transform_point3(p).as_vec3());
            }
        }
        out
    }

    /// Flujo completo de la app: nubes por sección con deriva → ICP por pares → grafo.
    #[test]
    fn project_with_real_icp_closes_the_loop() {
        // warp[k]: marco ARKit (con deriva acumulada) → verdad para la sección k.
        let warp: Vec<DMat4> = (0..12).map(|k| pose(0.12 * k as f64, DVec3::new(0.008, 0.002, -0.006) * k as f64)).collect();
        let clouds: Vec<Vec<glam::Vec3>> = (0..12).map(|k| section_cloud(k, &warp[k])).collect();
        let mut secs: Vec<Section> = (0..12)
            .map(|k| Section {
                pose: DMat4::IDENTITY,
                center: clouds[k].iter().map(|p| p.as_dvec3()).sum::<DVec3>() / clouds[k].len() as f64,
                jornada: 0,
                in_project_frame: true,
            })
            .collect();
        let mut loops = Vec::new();
        for (i, j) in (1..12).map(|j| (j - 1, j)).chain([(0, 11)]) {
            let r = crate::icp::align(&clouds[j], &clouds[i], glam::Mat4::IDENTITY,
                &crate::icp::IcpOptions { voxel_size: 0.03, initial_max_distance: 0.4, ..Default::default() }).unwrap();
            loops.push(LoopMeasurement { i, j, z: r.transform.as_dmat4(), info: r.information });
        }
        let error = |secs: &[Section]| (0..12).map(|k| {
            // Error de la sección en su centro, respecto al marco de la sección 0.
            let want = inv(&warp[0]) * warp[k];
            (secs[k].pose.transform_point3(secs[k].center) - want.transform_point3(secs[k].center)).length()
        }).fold(0.0, f64::max);
        let before = error(&secs);
        let rep = optimize_project(&mut secs, &loops, &[], crate::georef::Model::Auto, &Options::default());
        let after = error(&secs);
        println!("deriva máx {before:.3} m → {after:.4} m; χ² {:?}", rep.loop_chi2);
        assert!(before > 0.1 && after < 0.02, "{before} → {after}");
        assert!(rep.loop_active.iter().all(|a| *a), "rechazó cierres buenos: {:?}", rep.loop_chi2);
    }

    #[test]
    fn project_gcps_correct_non_rigid_drift() {
        let t = truth();
        let warp: Vec<DMat4> = (0..12).map(|k| pose(0.2 * k as f64, DVec3::new(0.02, 0.0, 0.01) * k as f64)).collect();
        let mut secs: Vec<Section> = (0..12)
            .map(|k| Section { pose: DMat4::IDENTITY, center: inv(&warp[k]).transform_point3(trans(&t[k])), jornada: 0, in_project_frame: true })
            .collect();
        let crs = crate::georef::GeoTransform {
            model: crate::georef::Model::YawScale5, scale: 0.9997,
            rotation: DMat3::from_rotation_z(0.7), translation: DVec3::new(447_000.0, 4_480_000.0, 650.0),
        };
        let gcp = |k: usize, d: DVec3| {
            let world = trans(&t[k]) + d;
            ProjectGcp { section: k, local: inv(&warp[k]).transform_point3(world), survey: crs.apply(world), sigma: 0.01 }
        };
        let control: Vec<_> = [0, 2, 4, 6, 8, 10].iter().map(|&k| gcp(k, DVec3::new(0.7, 0.3, -0.4))).collect();
        let check: Vec<_> = [1, 5, 9].iter().map(|&k| gcp(k, DVec3::new(-0.5, 1.0, 0.6))).collect();
        let check_rmse = |secs: &[Section]| {
            let at = |p: &ProjectGcp| (secs[p.section].pose.transform_point3(p.local), p.survey);
            let f = crate::georef::fit(&control.iter().map(at).collect::<Vec<_>>(), crate::georef::Model::YawScale5).unwrap();
            (check.iter().map(at).map(|(l, s)| (f.apply(l) - s).length_squared()).sum::<f64>() / 3.0).sqrt()
        };
        let before = check_rmse(&secs);
        optimize_project(&mut secs, &[], &control, crate::georef::Model::YawScale5, &Options::default());
        let after = check_rmse(&secs);
        println!("comprobación: {before:.3} m (solo ajuste rígido) → {after:.4} m (grafo)");
        assert!(after < before * 0.5 && after < 0.04, "{before} → {after}");
    }
}
