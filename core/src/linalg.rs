//! Álgebra lineal pequeña: autovalores/autovectores de matrices simétricas 3x3 (Jacobi).

use glam::{Mat3, Vec3};

/// Descomposición de una matriz simétrica 3x3. Devuelve (autovalores ascendentes, autovectores en columnas).
pub fn symmetric_eigen3(m: Mat3) -> (Vec3, Mat3) {
    let mut a = m.to_cols_array_2d(); // a[col][row]; simétrica así que da igual
    let mut v = [[1.0f32, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
    for _ in 0..32 {
        // Elemento fuera de la diagonal más grande.
        let (mut p, mut q) = (0usize, 1usize);
        let mut max = a[0][1].abs();
        if a[0][2].abs() > max {
            max = a[0][2].abs();
            p = 0;
            q = 2;
        }
        if a[1][2].abs() > max {
            max = a[1][2].abs();
            p = 1;
            q = 2;
        }
        if max < 1e-12 {
            break;
        }
        let theta = (a[q][q] - a[p][p]) / (2.0 * a[p][q]);
        let t = theta.signum() / (theta.abs() + (theta * theta + 1.0).sqrt());
        let t = if theta == 0.0 { 1.0 } else { t };
        let c = 1.0 / (t * t + 1.0).sqrt();
        let s = t * c;
        // Rotación de Jacobi: A' = Jᵀ A J
        for k in 0..3 {
            let akp = a[k][p];
            let akq = a[k][q];
            a[k][p] = c * akp - s * akq;
            a[k][q] = s * akp + c * akq;
        }
        for k in 0..3 {
            let apk = a[p][k];
            let aqk = a[q][k];
            a[p][k] = c * apk - s * aqk;
            a[q][k] = s * apk + c * aqk;
        }
        for row in &mut v {
            let vp = row[p];
            let vq = row[q];
            row[p] = c * vp - s * vq;
            row[q] = s * vp + c * vq;
        }
    }
    let vals = [a[0][0], a[1][1], a[2][2]];
    let mut idx = [0usize, 1, 2];
    idx.sort_by(|&i, &j| vals[i].partial_cmp(&vals[j]).unwrap_or(std::cmp::Ordering::Equal));
    let col = |i: usize| Vec3::new(v[0][i], v[1][i], v[2][i]);
    (
        Vec3::new(vals[idx[0]], vals[idx[1]], vals[idx[2]]),
        Mat3::from_cols(col(idx[0]), col(idx[1]), col(idx[2])),
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn eigen_diagonal_and_rotated() {
        let d = Mat3::from_diagonal(Vec3::new(3.0, 1.0, 2.0));
        let (vals, _) = symmetric_eigen3(d);
        assert!((vals - Vec3::new(1.0, 2.0, 3.0)).length() < 1e-5);

        let r = Mat3::from_rotation_y(0.7) * Mat3::from_rotation_x(0.3);
        let m = r * d * r.transpose();
        let (vals, vecs) = symmetric_eigen3(m);
        assert!((vals - Vec3::new(1.0, 2.0, 3.0)).length() < 1e-4);
        for i in 0..3 {
            let v = vecs.col(i);
            assert!((m * v - v * vals[i]).length() < 1e-4);
        }
    }
}
