"""Una habitación con LiDAR y vídeo: ¿mejoran las fotos (densa) la malla del LiDAR, y depende de las poses?
  python espacio_lidar.py <arkit_raw/VIDEO> <upsampling/…/VIDEO> <trabajo> --nucleo libescaner_core.so --coloca examples/coloca --densa examples/densa [--tramos 0:120:2]
ARKitScenes: LiDAR y confianza del móvil, vídeo de 640×480 y, en algunos fotogramas, la profundidad de un láser. Poses: las de ARKit y las de «colocar», llevadas a las de ARKit con giro, sitio y escala.
Se juzga desde cada fotograma con láser, con la pose que ESE juego de poses le da: así no gana quien se parezca a ARKit. «capas»: rayos con dos superficies de frente a menos de 6 cm."""
import argparse, shutil, subprocess, sys, time
from pathlib import Path

AQUI = Path(__file__).resolve(); _s = AQUI.with_name("espacios.py").read_text().split("\nap = argparse")[0]; exec(compile(_s, str(AQUI.with_name("espacios.py")), "exec")); AQUI = Path(__file__).resolve()
import ctypes as C, trimesh
from scipy.ndimage import maximum_filter, minimum_filter
from scipy.spatial.transform import Slerp

ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter); ap.add_argument("raw"); ap.add_argument("laser"); ap.add_argument("trabajo"); ap.add_argument("--nucleo", required=True); ap.add_argument("--coloca", required=True); ap.add_argument("--densa", required=True); ap.add_argument("--tramos", default="0:120:2"); ap.add_argument("--voxel", type=float, default=.008)
ap.add_argument("--extra", default="lado=640,cmax=0.8,pesos=0.5/0.75/1,pmin=0.5;margen=0.01"); a = ap.parse_args(); R_, U_, S = Path(a.raw), Path(a.laser), Path(a.trabajo).resolve(); todo, giro = arkit(R_); ti = np.array([float(x[0].stem.split("_")[1]) for x in todo])
# De reconstruir.py, solo las definiciones de la API C.
_r = AQUI.with_name("reconstruir.py").read_text(); exec(_r[_r.index("f32, u32, u8p"): _r.index("def scan(")])
L = core(a.nucleo); tl = {float(p.stem.split("_")[1]): p for p in (R_ / "lowres_depth").glob("*.png")}; tk = np.array(sorted(tl)); G_ = np.linalg.matrix_power(np.array([[0, -1, 0, 0], [1, 0, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1.]]), giro)

_t = np.loadtxt(R_ / "lowres_wide.traj"); _E = np.tile(np.eye(4), (len(_t), 1, 1)); _E[:, :3, :3] = Rotation.from_rotvec(_t[:, 1:4]).as_matrix(); _E[:, :3, 3] = _t[:, 4:]; _E = np.linalg.inv(_E); _S = Slerp(_t[:, 0], Rotation.from_matrix(_E[:, :3, :3]))


def mueve(T, sel):
    """La pose en cualquier instante: el movimiento de ARKit, y encima la corrección de cada foto, repartida entre ellas. None si cae en un hueco de más de un segundo."""
    ok = np.flatnonzero(np.isfinite(T).all((1, 2))); t = ti[sel][ok]; D = T[ok] @ np.linalg.inv(np.stack([todo[i][1] for i in np.array(sel)[ok]])); c0 = np.stack([todo[i][1][:3, 3] for i in np.array(sel)[ok]]); sl = Slerp(t, Rotation.from_matrix(D[:, :3, :3])); dc = T[ok][:, :3, 3] - c0

    def f(x):
        if not t[0] <= x <= t[-1]: return None
        j = np.searchsorted(t, x); M = np.eye(4)
        if j and t[j] - t[j - 1] > 1: return None
        M[:3, :3] = sl(x).as_matrix() @ _S(x).as_matrix(); M[:3, 3] = [np.interp(x, _t[:, 0], _E[:, i, 3]) + np.interp(x, t, dc[:, i]) for i in range(3)]; return M
    return f


def lidar(T, sel, sal):
    """La malla del LiDAR como la hace la app, con diez mapas por segundo."""
    va = mueve(T, sel); u = -1; usan = []
    for t in tk:
        if ti[sel[0]] <= t <= ti[sel[-1]] and t - u > .095: u = t; usan.append(t)
    s = L.esc_scanner_new(Params(a.voxel, max(4 * a.voxel, .015), .15, 4.0, 128)); negro = np.zeros((48, 64, 4), np.uint8); n_ = []
    for t in usan:
        M = va(t)
        if M is None: continue
        i = int(np.abs(ti - t).argmin()); p = tl[t]; d = np.ascontiguousarray(np.asarray(Image.open(p)).astype(np.float32) / 1000); c = np.ascontiguousarray(np.asarray(Image.open(R_ / "confidence" / p.name)).astype(np.uint8)); h, w = d.shape; k = todo[i][2] * w / 640
        f = Frame(ptr(d, C.c_float), w, h, w * 4, ptr(c, C.c_uint8), w, 1, (C.c_float * 4)(k, k, w / 2, h / 2), (C.c_float * 16)(*M.T.ravel()), Color(2, 64, 48, ptr(negro, C.c_uint8), 256, None, 0)); n_.append(L.esc_scanner_integrate(s, C.byref(f)))
    assert min(n_) >= 0 and np.count_nonzero(n_) > .8 * len(n_), n_
    m = L.esc_scanner_extract_mesh(s, 1.0, 3); q = L.esc_mesh_remove_loose(m, 0, 200, None); nv, nt = L.esc_mesh_vertex_count(q), L.esc_mesh_triangle_count(q); V = np.ctypeslib.as_array(L.esc_mesh_positions(q), (nv, 3)).copy(); I = np.ctypeslib.as_array(L.esc_mesh_indices(q), (nt, 3)).astype(int).copy(); L.esc_mesh_free(m); L.esc_mesh_free(q); L.esc_scanner_free(s); m = trimesh.Trimesh(V, I, process=False)
    v = np.zeros(nv, [("p", "<f4", 3), ("n", "<f4", 3), ("c", "u1", 3)]); v["p"], v["n"], v["c"] = V, m.vertex_normals, 180; c = np.zeros(nt, [("k", "u1"), ("i", "<u4", 3)]); c["k"], c["i"] = 3, I  # como Mesh::write_ply
    sal.write_bytes(("ply\nformat binary_little_endian 1.0\ncomment ESCANER-3D\n" + f"element vertex {nv}\n" + "".join(f"property float {x}\n" for x in ("x", "y", "z", "nx", "ny", "nz")) + "".join(f"property uchar {x}\n" for x in ("red", "green", "blue")) + f"element face {nt}\nproperty list uchar uint vertex_indices\nend_header\n").encode() + v.tobytes() + c.tobytes())


def juzga(f, T, sel, nombre):
    """T: poses (mundo←cámara, sin girar) de los fotogramas de sel."""
    m = trimesh.load(f, process=False); va = mueve(T, sel); E, B, capas, n = [], [], 0, 0; ray = trimesh.ray.ray_pyembree.RayMeshIntersector(m)
    for g in sorted((U_ / "highres_depth").glob("*.png")):
        x = float(g.stem.split("_")[1])
        M = va(x)
        if M is None: continue
        d = np.asarray(Image.open(g)).astype(np.float32) / 1000; h, w = d.shape; k = todo[int(np.abs(ti - x).argmin())][2] * w / 640; borde = maximum_filter(d, 25) - minimum_filter(np.where(d > 0, d, 99), 25) > .06; y, u = np.mgrid[4:h:8, 4:w:8]; z = d[y, u]; v = (z > .2) & (z < 4); y, u, z = y[v], u[v], z[v]; r = np.stack([(u + .5 - w / 2) / k, (y + .5 - h / 2) / k, np.ones(len(u))], 1); largo = np.linalg.norm(r, axis=1); R, o = M[:3, :3], M[:3, 3]
        p, ir, it = ray.intersects_location(np.tile(o, (len(r), 1)), (r / largo[:, None]) @ R.T, multiple_hits=True); s = np.linalg.norm(p - o, axis=1) / largo[ir]; frente = ((m.face_normals[it] * (r[ir] @ R.T)).sum(1) < 0); e = np.full(len(r), np.inf); orden = np.lexsort((s, ir)); ir, s, frente = ir[orden], s[orden], frente[orden]; pr = np.flatnonzero(np.r_[True, ir[1:] != ir[:-1]]); e[ir[pr]] = np.abs(s[pr] - z[ir[pr]]); q = np.flatnonzero(frente); q1 = q[:-1][(ir[q[1:]] == ir[q[:-1]]) & (s[q[1:]] - s[q[:-1]] < .06) & (s[q[1:]] - s[q[:-1]] > .008)]; capas += len(np.unique(ir[q1])); n += len(r); E.append(e); B.append(borde[y, u])
    e, b = np.concatenate(E), np.concatenate(B); v = np.isfinite(e); print(f"  {nombre:34s} hay {100 * v.mean():3.0f} %, falla {np.median(e[v]) * 1000:5.1f} mm (p90 {np.percentile(e[v], 90) * 1000:4.0f}); a 1 cm {100 * (e < .01).mean():4.1f} %, a 2 cm {100 * (e < .02).mean():4.1f} %, a 5 cm {100 * (e < .05).mean():4.1f} %; cantos a 2 cm {100 * (e[b] < .02).mean():4.1f} %; capas {100 * capas / n:4.1f} %; {len(E)} fotogramas", flush=True)


for tr in a.tramos.split(","):
    sel = np.arange(len(todo))[slice(*[int(x) for x in tr.split(":")])]; v = [todo[i] for i in sel]; G = np.stack([x[1] for x in v]); nombres = [f"{i:05}.jpg" for i in range(len(v))]; W = S / tr.replace(":", "_"); shutil.rmtree(W, ignore_errors=True); (W / "images").mkdir(parents=True)
    for x, y in zip(v, nombres): Image.fromarray(np.rot90(np.asarray(Image.open(x[0]).convert("RGB")), giro).copy()).save(W / "images" / y, quality=95)
    w, h = Image.open(W / "images" / nombres[0]).size; f = np.median([x[2] for x in v]); r = subprocess.run([a.coloca, "carpeta=1", str(W), str(f * 1.03)], capture_output=True, text=True); print(f"tramo {tr}, {len(v)} fotos: {r.stdout.strip()}", flush=True); assert r.returncode == 0, r.stderr[-300:]; T = np.full((len(v), 4, 4), np.nan)
    for l in (W / "sparse/0/images.txt").read_text().splitlines():
        x = l.split()
        if len(x) >= 10 and l[0] != "#": M = np.eye(4); M[:3, :3] = Rotation.from_quat(np.array([x[2], x[3], x[4], x[1]], float)).as_matrix(); M[:3, 3] = np.array(x[5:8], float); T[nombres.index(x[9])] = np.linalg.inv(M)
    k = float((W / "sparse/0/cameras.txt").read_text().split()[4]); Gg = G @ G_; ok = np.isfinite(T).all((1, 2)); s, R, d = encuadra(T[ok], Gg[ok]); T[:, :3, 3] = s * T[:, :3, 3] @ R.T + d; T[:, :3, :3] = R @ T[:, :3, :3]
    for n, X, foc in (("ARKit", Gg, [x[2] for x in v]), ("colocar", T, [k] * len(v))):
        inv = np.linalg.inv(G_); sin = X @ inv; q = np.flatnonzero(np.isfinite(X).all((1, 2))); lidar(sin, sel, W / f"lidar_{n}.ply"); juzga(W / f"lidar_{n}.ply", sin, sel, f"LiDAR, poses de {n}"); cam, im = [], []
        for i in q: x = np.linalg.inv(X[i]); o = Rotation.from_matrix(x[:3, :3]).as_quat(); cam.append(f"{i + 1} PINHOLE {w} {h} {foc[i]} {foc[i]} {w / 2} {h / 2}\n"); im.append(f"{i + 1} {o[3]} {o[0]} {o[1]} {o[2]} {x[0, 3]} {x[1, 3]} {x[2, 3]} {i + 1} {nombres[i]}\n\n")
        (W / "sparse/0/images.txt").write_text("".join(im)); (W / "sparse/0/cameras.txt").write_text("".join(cam)); t = time.time()
        for j, extra in enumerate(a.extra.split(";")):
            r = subprocess.run([a.densa, str(W), str(W / f"d_{n}"), f"voxel={a.voxel}", f"guia={W / f'lidar_{n}.ply'}", *[x.replace("/", ",") for x in (a.extra.split(";")[0] + (f",{extra},lee=1,poses=0" if j else "")).split(",")]], capture_output=True, text=True); f_ = W / f"d_{n}" / "malla.ply"
            if r.returncode or not f_.exists(): print("  densa FALLA", r.stderr[-300:], flush=True); break
            Y = X.copy(); p = np.frombuffer((W / f"d_{n}" / "poses.f32").read_bytes(), np.float32).reshape(-1, 4, 4).astype(float); Y[q] = p; juzga(f_, Y @ inv, sel, f"… y las fotos ({extra[:24]}) {time.time() - t:.0f} s")
