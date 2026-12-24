//! Latitud/longitud ↔ UTM (Krüger, serie de orden 6: error < 1 mm dentro de la zona).
//!
//! Elipsoide GRS80, el de ETRS89 y SIRGAS; con WGS84 la diferencia es menor de 0,1 mm. No cambia de
//! datum: si las coordenadas vienen en ETRS89, la UTM sale en ETRS89.

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Utm {
    pub zone: u8,
    pub north: bool,
    pub easting: f64,
    pub northing: f64,
}

const A: f64 = 6_378_137.0;
const F: f64 = 1.0 / 298.257_222_101;
const K0: f64 = 0.9996;

pub fn natural_zone(lon_deg: f64) -> u8 {
    (((lon_deg + 180.0) / 6.0).floor() as i32).rem_euclid(60) as u8 + 1
}

fn series() -> (f64, [f64; 6]) {
    let n = F / (2.0 - F);
    let (n2, n3, n4, n5, n6) = (n * n, n.powi(3), n.powi(4), n.powi(5), n.powi(6));
    let radius = A / (1.0 + n) * (1.0 + n2 / 4.0 + n4 / 64.0 + n6 / 256.0);
    let alpha = [
        n / 2.0 - 2.0 / 3.0 * n2 + 5.0 / 16.0 * n3 + 41.0 / 180.0 * n4 - 127.0 / 288.0 * n5 + 7891.0 / 37800.0 * n6,
        13.0 / 48.0 * n2 - 3.0 / 5.0 * n3 + 557.0 / 1440.0 * n4 + 281.0 / 630.0 * n5 - 1_983_433.0 / 1_935_360.0 * n6,
        61.0 / 240.0 * n3 - 103.0 / 140.0 * n4 + 15061.0 / 26880.0 * n5 + 167_603.0 / 181_440.0 * n6,
        49561.0 / 161_280.0 * n4 - 179.0 / 168.0 * n5 + 6_601_661.0 / 7_257_600.0 * n6,
        34729.0 / 80640.0 * n5 - 3_418_889.0 / 1_995_840.0 * n6,
        212_378_941.0 / 319_334_400.0 * n6,
    ];
    (radius, alpha)
}

/// `zone` = `None` usa la que corresponde a la longitud. `None` si está fuera de rango (|lat| > 84° o a
/// más de 9° del meridiano central).
pub fn to_utm(lat_deg: f64, lon_deg: f64, zone: Option<u8>) -> Option<Utm> {
    if !(lat_deg.abs() <= 84.0) || !(lon_deg.abs() <= 180.0) {
        return None;
    }
    let zone = zone.unwrap_or_else(|| natural_zone(lon_deg));
    if !(1..=60).contains(&zone) {
        return None;
    }
    let mut dl = lon_deg - (zone as f64 * 6.0 - 183.0);
    dl -= 360.0 * (dl / 360.0).round();
    if dl.abs() > 9.0 {
        return None;
    }
    let (phi, lam) = (lat_deg.to_radians(), dl.to_radians());
    let e = (F * (2.0 - F)).sqrt();
    // Latitud conforme.
    let t = (phi.sin().atanh() - e * (e * phi.sin()).atanh()).sinh();
    let xi = t.atan2(lam.cos());
    let eta = (lam.sin() / (t * t + lam.cos().powi(2)).sqrt()).asinh();
    let (radius, alpha) = series();
    let (mut x, mut y) = (eta, xi);
    for (j, a) in alpha.iter().enumerate() {
        let k = 2.0 * (j + 1) as f64;
        x += a * (k * xi).cos() * (k * eta).sinh();
        y += a * (k * xi).sin() * (k * eta).cosh();
    }
    let north = lat_deg >= 0.0;
    Some(Utm { zone, north, easting: 500_000.0 + K0 * radius * x, northing: K0 * radius * y + if north { 0.0 } else { 1e7 } })
}

#[cfg(test)]
mod tests {
    use super::*;

    const REFERENCES: [(f64, f64, u8, f64, f64); 8] = [
        (40.4168, -3.7038, 30, 440290.45805, 4474257.38189),
        (43.3623, -8.4115, 29, 547684.92148, 4801217.02162),
        (41.3874, 2.1686, 31, 430488.68015, 4582097.03493),
        (40.0, -0.2, 30, 739023.87028, 4431513.02764),
        (-12.0464, -77.0428, 18, 277617.45317, 8667487.89695),
        (-34.6037, -58.3816, 21, 373317.50225, 6170036.17130),
        (59.9139, 10.7522, 32, 597979.90288, 6643118.99149),
        (0.0, 3.0, 31, 500000.00000, 0.00000),
    ];

    /// Referencias calculadas con PROJ (pyproj), EPSG:4258 → 258xx y 4326 → 327xx.
    #[test]
    fn matches_proj_to_a_millimetre() {
        for (lat, lon, zone, e, n) in REFERENCES {
            let u = to_utm(lat, lon, Some(zone)).unwrap();
            assert!((u.easting - e).abs() < 1e-3 && (u.northing - n).abs() < 1e-3, "{lat} {lon}: {u:?} frente a {e} {n}");
        }
        assert_eq!(natural_zone(-3.7), 30);
        assert_eq!(natural_zone(180.0), 1);
        assert!(to_utm(40.0, -3.7, Some(35)).is_none() && to_utm(f64::NAN, 0.0, None).is_none());
    }
}
