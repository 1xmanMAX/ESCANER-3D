use escaner_core::ffi::*;
use std::mem::MaybeUninit;

#[test]
fn ffi_roundtrip_matches_rust() {
    // ARKit local → UTM: giro 30°, escala 1, traslación grande.
    let (yaw, t) = (30f64.to_radians(), [500_000.25, 4_400_000.75, 120.5]);
    let fwd = |l: [f64; 3]| {
        let (e, n, u) = (l[0], -l[2], l[1]);
        [yaw.cos() * e - yaw.sin() * n + t[0], yaw.sin() * e + yaw.cos() * n + t[1], u + t[2]]
    };
    let locals = [[0.0, 0.0, 0.0], [10.0, 0.5, 0.0], [0.0, 1.0, -10.0], [5.0, 0.0, 5.0]];
    let gcps: Vec<EscGcp> = locals
        .iter()
        .enumerate()
        .map(|(i, l)| EscGcp { local: *l, survey: fwd(*l), role: if i == 3 { 1 } else { 0 } })
        .collect();
    let mut rep = MaybeUninit::<EscGeorefReport>::uninit();
    let mut res = vec![MaybeUninit::<EscGcpResidual>::uninit(); 4];
    let rc = unsafe { esc_georef_solve(gcps.as_ptr(), 4, 0, rep.as_mut_ptr(), res.as_mut_ptr().cast()) };
    assert_eq!(rc, 0);
    let rep = unsafe { rep.assume_init() };
    assert_eq!(rep.transform.model, 0);
    assert_eq!(rep.check.count, 1);
    assert!(rep.check.rmse_3d < 1e-6);
    let mut out = [0.0; 3];
    unsafe { esc_georef_apply(&rep.transform, [3.0, 2.0, -4.0].as_ptr(), out.as_mut_ptr()) };
    let want = fwd([3.0, 2.0, -4.0]);
    for k in 0..3 {
        assert!((out[k] - want[k]).abs() < 1e-6, "{out:?} vs {want:?}");
    }
}

