//! Georreferenciación con puntos de control (GCP), en f64.
//!
//! Diseño tomado del análisis (docs/analisis/06): OpenSfM (`compute_orientation_prior_similarity`,
//! 4 parámetros con gravedad), COLMAP (`EstimateSim3d`, Umeyama/Horn), ODM (coordenadas locales +
//! offset). Mejoras propias: puntos de **comprobación** separados de los de control (ODM y COLMAP
//! informan el error de los mismos puntos usados en el ajuste → optimista), validación cruzada
//! dejando uno fuera (LOO) y detección de GCP sospechosos.
//!
//! Marco local: mundo ARKit (x derecha, y arriba, z hacia atrás, metros). Se pasa a un ENU
//! provisional E=x, N=−z, U=y y se estima `survey = s·R·enu(local) + t` en el CRS del levantamiento
//! (ENU local, UTM, TM nacional… siempre E, N, H en metros).

use glam::{DMat3, DQuat, DVec3};

/// ARKit (y arriba) → ENU provisional (E=x, N=−z, U=y). Rotación propia (det = +1).
#[inline]
pub fn arkit_to_enu(p: DVec3) -> DVec3 {
    DVec3::new(p.x, -p.z, p.y)
}

#[repr(u32)]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum GcpRole {
    /// Interviene en el ajuste.
    Control = 0,
    /// Solo se usa para medir la precisión (independiente del ajuste).
    Check = 1,
    /// Ignorado.
    Disabled = 2,
}

#[derive(Clone, Debug)]
pub struct Gcp {
    pub name: String,
    pub role: GcpRole,
    /// Posición medida en el escaneo (mundo ARKit, m).
    pub local: DVec3,
    /// Coordenadas conocidas (E, N, H) en el CRS del proyecto.
    pub survey: DVec3,
}

#[repr(u32)]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Model {
    /// Giro en torno a la vertical + traslación (ARKit ya alineado con la gravedad). ≥ 2 GCP.
    Yaw4 = 0,
    /// Yaw4 + escala (absorbe el factor de escala combinado de UTM). ≥ 2 GCP (mejor ≥ 3).
    YawScale5 = 1,
    /// Rotación 3D + traslación. ≥ 3 GCP no colineales.
    Rigid6 = 2,
    /// Helmert 7 parámetros. ≥ 3 GCP no colineales.
    Similarity7 = 3,
    /// Yaw4 con 2 controles, YawScale5 con ≥ 3.
    Auto = 4,
}

impl Model {
    pub fn min_points(self) -> usize {
        match self {
            Model::Yaw4 | Model::YawScale5 | Model::Auto => 2,
            Model::Rigid6 | Model::Similarity7 => 3,
        }
    }
    fn resolve(self, n: usize) -> Model {
        match self {
            Model::Auto if n >= 3 => Model::YawScale5,
            Model::Auto => Model::Yaw4,
            m => m,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GeoTransform {
    pub model: Model,
    pub scale: f64,
    /// Aplicada sobre `arkit_to_enu(local)`.
    pub rotation: DMat3,
    pub translation: DVec3,
}

impl GeoTransform {
    pub fn identity() -> Self {
        Self { model: Model::Rigid6, scale: 1.0, rotation: DMat3::IDENTITY, translation: DVec3::ZERO }
    }
    #[inline]
    pub fn apply(&self, local: DVec3) -> DVec3 {
        self.scale * (self.rotation * arkit_to_enu(local)) + self.translation
    }
    /// Inversa: CRS → marco local (mundo ARKit).
    pub fn unapply(&self, survey: DVec3) -> DVec3 {
        let e = self.rotation.transpose() * (survey - self.translation) / self.scale;
        DVec3::new(e.x, e.z, -e.y)
    }
    /// Rumbo del eje −z de ARKit respecto al norte (grados, horario), útil para mostrar.
    pub fn yaw_degrees(&self) -> f64 {
        let n = self.rotation * DVec3::Y;
        n.x.atan2(n.y).to_degrees()
    }
}

#[derive(Debug, PartialEq, Eq)]
pub enum GeorefError {
    NotEnoughControl { needed: usize, got: usize },
    Degenerate,
}

/// Ajuste por mínimos cuadrados con los pares (local, survey). Centrado en f64 para que las
/// coordenadas grandes (UTM ~10⁶ m) no pierdan precisión.
pub fn fit(pairs: &[(DVec3, DVec3)], model: Model) -> Result<GeoTransform, GeorefError> {
    let model = model.resolve(pairs.len());
    if pairs.len() < model.min_points() {
        return Err(GeorefError::NotEnoughControl { needed: model.min_points(), got: pairs.len() });
    }
    let n = pairs.len() as f64;
    let ca = pairs.iter().map(|(a, _)| arkit_to_enu(*a)).sum::<DVec3>() / n;
    let cb = pairs.iter().map(|(_, b)| *b).sum::<DVec3>() / n;
    let centered: Vec<(DVec3, DVec3)> = pairs.iter().map(|(a, b)| (arkit_to_enu(*a) - ca, *b - cb)).collect();
    let spread_a: f64 = centered.iter().map(|(a, _)| a.length_squared()).sum();

    let rotation = match model {
        Model::Yaw4 | Model::YawScale5 => {
            let (mut sin, mut cos, mut horiz) = (0.0, 0.0, 0.0);
            for (a, b) in &centered {
                sin += a.x * b.y - a.y * b.x;
                cos += a.x * b.x + a.y * b.y;
                horiz += a.x * a.x + a.y * a.y;
            }
            if horiz < 1e-6 {
                return Err(GeorefError::Degenerate); // todos los GCP en la misma vertical
            }
            DMat3::from_rotation_z(sin.atan2(cos))
        }
        Model::Rigid6 | Model::Similarity7 => {
            if !well_spread(&centered) {
                return Err(GeorefError::Degenerate);
            }
            horn_rotation(&centered)
        }
        Model::Auto => unreachable!(),
    };
    let scale = match model {
        Model::YawScale5 | Model::Similarity7 => {
            if spread_a < 1e-9 {
                return Err(GeorefError::Degenerate);
            }
            centered.iter().map(|(a, b)| (rotation * *a).dot(*b)).sum::<f64>() / spread_a
        }
        _ => 1.0,
    };
    if !(scale.is_finite() && scale > 0.0) {
        return Err(GeorefError::Degenerate);
    }
    Ok(GeoTransform { model, scale, rotation, translation: cb - scale * (rotation * ca) })
}

/// Comprueba que los puntos no sean colineales (dos valores propios de la dispersión > 0).
fn well_spread(c: &[(DVec3, DVec3)]) -> bool {
    let mut cov = [[0.0f64; 3]; 3];
    for (a, _) in c {
        let v = a.to_array();
        for i in 0..3 {
            for j in 0..3 {
                cov[i][j] += v[i] * v[j];
            }
        }
    }
    let eig = jacobi_eigen(&mut [
        [cov[0][0], cov[0][1], cov[0][2], 0.0],
        [cov[1][0], cov[1][1], cov[1][2], 0.0],
        [cov[2][0], cov[2][1], cov[2][2], 0.0],
        [0.0, 0.0, 0.0, 0.0],
    ]);
    let mut v = [eig.0[0], eig.0[1], eig.0[2], eig.0[3]];
    v.sort_by(|a, b| b.total_cmp(a));
    v[0] > 0.0 && v[1] > 1e-6 * v[0].max(1e-12) && v[1] > 1e-8
}

/// Método de Horn (cuaterniones): rotación óptima R con b ≈ R·a.
fn horn_rotation(c: &[(DVec3, DVec3)]) -> DMat3 {
    let mut s = [[0.0f64; 3]; 3]; // s[i][j] = Σ a_i b_j
    for (a, b) in c {
        let (a, b) = (a.to_array(), b.to_array());
        for i in 0..3 {
            for j in 0..3 {
                s[i][j] += a[i] * b[j];
            }
        }
    }
    let [[sxx, sxy, sxz], [syx, syy, syz], [szx, szy, szz]] = s;
    let mut n = [
        [sxx + syy + szz, syz - szy, szx - sxz, sxy - syx],
        [syz - szy, sxx - syy - szz, sxy + syx, szx + sxz],
        [szx - sxz, sxy + syx, -sxx + syy - szz, syz + szy],
        [sxy - syx, szx + sxz, syz + szy, -sxx - syy + szz],
    ];
    let (vals, vecs) = jacobi_eigen(&mut n);
    let k = (0..4).max_by(|&i, &j| vals[i].total_cmp(&vals[j])).unwrap();
    let (w, x, y, z) = (vecs[0][k], vecs[1][k], vecs[2][k], vecs[3][k]);
    DMat3::from_quat(DQuat::from_xyzw(x, y, z, w).normalize())
}

/// Jacobi cíclico para matrices simétricas 4×4. Devuelve (valores, vectores en columnas).
fn jacobi_eigen(a: &mut [[f64; 4]; 4]) -> ([f64; 4], [[f64; 4]; 4]) {
    let mut v = [[0.0; 4]; 4];
    for (i, row) in v.iter_mut().enumerate() {
        row[i] = 1.0;
    }
    for _ in 0..64 {
        let off: f64 = (0..4).flat_map(|i| (0..4).map(move |j| (i, j))).filter(|(i, j)| i != j).map(|(i, j)| a[i][j] * a[i][j]).sum();
        if off < 1e-30 {
            break;
        }
        for p in 0..3 {
            for q in p + 1..4 {
                if a[p][q].abs() < 1e-300 {
                    continue;
                }
                let theta = (a[q][q] - a[p][p]) / (2.0 * a[p][q]);
                let t = theta.signum() / (theta.abs() + (theta * theta + 1.0).sqrt());
                let t = if theta == 0.0 { 1.0 } else { t };
                let c = 1.0 / (t * t + 1.0).sqrt();
                let s = t * c;
                for k in 0..4 {
                    let (akp, akq) = (a[k][p], a[k][q]);
                    a[k][p] = c * akp - s * akq;
                    a[k][q] = s * akp + c * akq;
                }
                for k in 0..4 {
                    let (apk, aqk) = (a[p][k], a[q][k]);
                    a[p][k] = c * apk - s * aqk;
                    a[q][k] = s * apk + c * aqk;
                }
                for row in v.iter_mut() {
                    let (vp, vq) = (row[p], row[q]);
                    row[p] = c * vp - s * vq;
                    row[q] = s * vp + c * vq;
                }
            }
        }
    }
    ([a[0][0], a[1][1], a[2][2], a[3][3]], v)
}

// ─────────────────────────────── Informe de residuos ───────────────────────────────

#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct AccuracyStats {
    pub count: u32,
    pub rmse_e: f64,
    pub rmse_n: f64,
    pub rmse_u: f64,
    /// √(rmse_e² + rmse_n²)
    pub rmse_h: f64,
    pub rmse_3d: f64,
    pub max_3d: f64,
}

impl AccuracyStats {
    fn from_residuals<'a>(it: impl Iterator<Item = &'a DVec3>) -> Self {
        let (mut s, mut n, mut max) = (DVec3::ZERO, 0u32, 0.0f64);
        for r in it {
            s += *r * *r;
            n += 1;
            max = max.max(r.length());
        }
        if n == 0 {
            return Self::default();
        }
        let m = s / n as f64;
        Self {
            count: n,
            rmse_e: m.x.sqrt(),
            rmse_n: m.y.sqrt(),
            rmse_u: m.z.sqrt(),
            rmse_h: (m.x + m.y).sqrt(),
            rmse_3d: (m.x + m.y + m.z).sqrt(),
            max_3d: max,
        }
    }
}

#[derive(Clone, Debug)]
pub struct GcpResidual {
    /// survey − predicho (E, N, U).
    pub residual: DVec3,
    /// Residuo dejando este control fuera del ajuste (None si no es control o no hay puntos suficientes).
    pub leave_one_out: Option<DVec3>,
    /// Probable error de medida o de identificación del GCP.
    pub suspect: bool,
}

#[derive(Clone, Debug)]
pub struct GeorefReport {
    pub transform: GeoTransform,
    pub residuals: Vec<GcpResidual>,
    /// Residuos de ajuste de los controles (optimista: los mismos puntos del ajuste).
    pub control: AccuracyStats,
    /// Puntos de comprobación: la precisión real.
    pub check: AccuracyStats,
    /// Validación cruzada de los controles: estimación honesta si no hay comprobaciones.
    pub control_loo: AccuracyStats,
}

/// Umbral mínimo para marcar un GCP como sospechoso (no marcar ruido de 2 mm).
const SUSPECT_MIN_M: f64 = 0.02;

pub fn solve(gcps: &[Gcp], model: Model) -> Result<GeorefReport, GeorefError> {
    let controls: Vec<usize> = (0..gcps.len()).filter(|&i| gcps[i].role == GcpRole::Control).collect();
    let pairs: Vec<(DVec3, DVec3)> = controls.iter().map(|&i| (gcps[i].local, gcps[i].survey)).collect();
    let transform = fit(&pairs, model)?;
    // Para LOO se usa el mismo modelo concreto que en el ajuste completo.
    let concrete = transform.model;

    let mut residuals: Vec<GcpResidual> = gcps
        .iter()
        .map(|g| GcpResidual { residual: g.survey - transform.apply(g.local), leave_one_out: None, suspect: false })
        .collect();

    // Validación cruzada. Un control es sospechoso si su error LOO supera 4× el RMS de los demás
    // ajustados sin él (con el GCP erróneo fuera, los demás encajan bien; un GCP bueno excluido
    // deja dentro el erróneo y el RMS del resto crece, así que no se marca).
    if controls.len() > concrete.min_points() {
        for (k, &i) in controls.iter().enumerate() {
            let rest: Vec<(DVec3, DVec3)> =
                pairs.iter().enumerate().filter(|(j, _)| *j != k).map(|(_, p)| *p).collect();
            if let Ok(t) = fit(&rest, concrete) {
                let e = gcps[i].survey - t.apply(gcps[i].local);
                residuals[i].leave_one_out = Some(e);
                if rest.len() > concrete.min_points() {
                    let rms = (rest.iter().map(|(a, b)| (*b - t.apply(*a)).length_squared()).sum::<f64>()
                        / rest.len() as f64)
                        .sqrt();
                    residuals[i].suspect = e.length() > SUSPECT_MIN_M.max(4.0 * rms);
                }
            }
        }
    }

    let by_role = |role| residuals.iter().zip(gcps).filter(move |(_, g)| g.role == role).map(|(r, _)| &r.residual);
    let control = AccuracyStats::from_residuals(by_role(GcpRole::Control));
    let check = AccuracyStats::from_residuals(by_role(GcpRole::Check));
    let control_loo = AccuracyStats::from_residuals(residuals.iter().filter_map(|r| r.leave_one_out.as_ref()));
    // Comprobaciones: sospechosas si superan 4× la precisión esperada por validación cruzada.
    if control_loo.count > 0 {
        for (r, g) in residuals.iter_mut().zip(gcps) {
            if g.role == GcpRole::Check {
                r.suspect = r.residual.length() > SUSPECT_MIN_M.max(4.0 * control_loo.rmse_3d);
            }
        }
    }
    Ok(GeorefReport { transform, residuals, control, check, control_loo })
}

impl GeorefReport {
    /// Informe CSV legible por topógrafos (residuos en metros).
    pub fn to_csv(&self, gcps: &[Gcp]) -> String {
        let t = &self.transform;
        let mut s = format!(
            "# modelo,{:?}\n# escala,{:.9}\n# rumbo_grados,{:.6}\n# traslacion,{:.4},{:.4},{:.4}\n",
            t.model, t.scale, t.yaw_degrees(), t.translation.x, t.translation.y, t.translation.z
        );
        s += "nombre,rol,E,N,H,dE,dN,dU,d3D,loo_dE,loo_dN,loo_dU,sospechoso\n";
        for (g, r) in gcps.iter().zip(&self.residuals) {
            let role = match g.role {
                GcpRole::Control => "control",
                GcpRole::Check => "comprobacion",
                GcpRole::Disabled => "desactivado",
            };
            let loo = r.leave_one_out.map_or(",,".to_string(), |l| format!("{:.4},{:.4},{:.4}", l.x, l.y, l.z));
            s += &format!(
                "{},{role},{:.4},{:.4},{:.4},{:.4},{:.4},{:.4},{:.4},{loo},{}\n",
                g.name.replace(',', " "), g.survey.x, g.survey.y, g.survey.z,
                r.residual.x, r.residual.y, r.residual.z, r.residual.length(), r.suspect as u8
            );
        }
        for (name, st) in [("control", &self.control), ("control_loo", &self.control_loo), ("comprobacion", &self.check)] {
            s += &format!(
                "# rmse_{name},n={},E={:.4},N={:.4},U={:.4},H={:.4},3D={:.4},max={:.4}\n",
                st.count, st.rmse_e, st.rmse_n, st.rmse_u, st.rmse_h, st.rmse_3d, st.max_3d
            );
        }
        s
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn truth(model: Model) -> GeoTransform {
        let tilt = if matches!(model, Model::Rigid6 | Model::Similarity7) {
            DMat3::from_rotation_x(0.03) * DMat3::from_rotation_y(-0.02)
        } else {
            DMat3::IDENTITY
        };
        let scale = if matches!(model, Model::YawScale5 | Model::Similarity7) { 0.99962 } else { 1.0 };
        GeoTransform {
            model,
            scale,
            rotation: DMat3::from_rotation_z(1.234) * tilt,
            translation: DVec3::new(447_312.123, 4_481_906.456, 652.789), // UTM típico
        }
    }

    fn sample_gcps(t: &GeoTransform, noise: f64) -> Vec<Gcp> {
        let locals = [
            DVec3::new(0.0, 0.0, 0.0), DVec3::new(12.0, 0.3, -1.0), DVec3::new(3.0, 1.5, -18.0),
            DVec3::new(-9.0, -0.4, -7.0), DVec3::new(6.0, 2.5, 9.0), DVec3::new(-4.0, 0.8, 5.0),
        ];
        locals
            .iter()
            .enumerate()
            .map(|(i, l)| {
                // Ruido determinista ±noise.
                let e = DVec3::new(((i * 7) % 5) as f64 - 2.0, ((i * 3) % 5) as f64 - 2.0, ((i * 11) % 5) as f64 - 2.0) * (noise / 2.0);
                Gcp {
                    name: format!("P{i}"),
                    role: if i < 4 { GcpRole::Control } else { GcpRole::Check },
                    local: *l,
                    survey: t.apply(*l) + e,
                }
            })
            .collect()
    }

    #[test]
    fn recovers_all_models_exactly() {
        for model in [Model::Yaw4, Model::YawScale5, Model::Rigid6, Model::Similarity7] {
            let t = truth(model);
            let gcps = sample_gcps(&t, 0.0);
            let r = solve(&gcps, model).unwrap();
            assert!((r.transform.scale - t.scale).abs() < 1e-9, "{model:?} escala");
            assert!(r.check.rmse_3d < 1e-6, "{model:?} check {:?}", r.check);
            assert!(r.control_loo.rmse_3d < 1e-6, "{model:?} loo");
            for g in &gcps {
                let d = r.transform.apply(g.local) - t.apply(g.local);
                assert!(d.length() < 1e-6, "{model:?} {d:?}");
            }
        }
    }

    #[test]
    fn noisy_fit_reports_check_and_flags_blunder() {
        let t = truth(Model::YawScale5);
        let mut gcps = sample_gcps(&t, 0.01);
        for g in gcps.iter_mut() {
            g.role = GcpRole::Control;
        }
        gcps[3].survey.x += 0.25; // error de 25 cm al teclear una coordenada
        let r = solve(&gcps, Model::Auto).unwrap();
        assert_eq!(r.transform.model, Model::YawScale5);
        assert!(r.residuals[3].suspect, "{:?}", r.residuals);
        assert_eq!(r.residuals.iter().filter(|x| x.suspect).count(), 1);
        // Sin el GCP erróneo, la validación cruzada vuelve al nivel del ruido.
        gcps[3].role = GcpRole::Disabled;
        let r = solve(&gcps, Model::Auto).unwrap();
        assert!(r.control_loo.rmse_3d < 0.035, "{:?}", r.control_loo);
        assert!(r.to_csv(&gcps).contains("rmse_control_loo"));
    }

    #[test]
    fn rejects_degenerate_and_insufficient() {
        let t = truth(Model::Similarity7);
        let line: Vec<Gcp> = (0..4)
            .map(|i| {
                let l = DVec3::new(i as f64, 0.0, 0.0);
                Gcp { name: String::new(), role: GcpRole::Control, local: l, survey: t.apply(l) }
            })
            .collect();
        assert_eq!(solve(&line, Model::Similarity7).unwrap_err(), GeorefError::Degenerate);
        assert!(solve(&line, Model::Yaw4).is_ok()); // con gravedad, 2 puntos en línea bastan
        assert!(matches!(solve(&line[..1], Model::Yaw4), Err(GeorefError::NotEnoughControl { .. })));
    }
}
