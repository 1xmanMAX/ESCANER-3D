"""Prueba común: la misma medida para cualquier método (LiDAR, solo fotos, redes multivista, splats, Object Capture…).
  python comun.py <captura> <malla.ply|.obj|.npz con v,t> [--camaras centros.npy] [--nombre X] [--csv resultados.csv]
Sin `--camaras`: la malla ya está en metros y en el marco de la captura; solo se admite un giro y un desplazamiento pequeños.
Con `--camaras` (N×3, el centro que el método da a cada foto, en el orden de las fotos; nan = no la ha colocado): método solo con fotos, sin
escala. Se encaja escala, giro y posición con las cámaras y después punto a punto con la forma. «escala libre» sale en la fila: no es una
medida en metros. Solo se juzga el objeto y lo que alguna foto llega a ver, como en ajuste.py."""
import argparse
from pathlib import Path

import numpy as np

AQUI = Path(__file__).resolve(); __file__ = str(AQUI.with_name("ajuste.py"))
exec(compile(AQUI.with_name("ajuste.py").read_text().replace('if __name__ == "__main__":', "if False:"), "ajuste", "exec"))


def lee(p):
    p = Path(p)
    if p.suffix == ".npz": z = np.load(p); return z["v"].astype(float), z["t"].astype(int)
    if p.suffix == ".obj":
        v, t = [], []
        for l in p.read_text().splitlines():
            q = l.split()
            if q[:1] == ["v"]: v.append([float(x) for x in q[1:4]])
            elif q[:1] == ["f"]: c = [int(x.split("/")[0]) for x in q[1:]]; c = [x - 1 if x > 0 else len(v) + x for x in c]; t += [[c[0], c[i], c[i + 1]] for i in range(1, len(c) - 1)]
        return np.array(v), np.array(t)
    import trimesh
    m = trimesh.load(p, process=False, force="mesh"); return np.asarray(m.vertices, float), np.asarray(m.faces, int)


def semejanza(a, b):
    """Escala, giro y desplazamiento de a hacia b (Umeyama)."""
    ca, cb = a.mean(0), b.mean(0); A, B = a - ca, b - cb; U, S, Vt = np.linalg.svd(A.T @ B); D = np.array([1, 1, np.sign(np.linalg.det(Vt.T @ U.T))])
    R = Vt.T @ np.diag(D) @ U.T; s = (S * D).sum() / (A**2).sum(); return s, R, cb - s * R @ ca


ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument("captura"); ap.add_argument("malla"); ap.add_argument("--camaras"); ap.add_argument("--nombre"); ap.add_argument("--csv")
a = ap.parse_args(); D = Path(a.captura); z = np.load(D / "camaras.npz"); P, k = z["cam_a_mundo"], z["k"].astype(float); v, t = lee(a.malla); libre = ""
g = np.load(D / "verdad.npz")["triangulos"].astype(float); lo, hi = g.reshape(-1, 3).min(0), g.reshape(-1, 3).max(0)
if a.camaras:
    c = np.load(a.camaras).astype(float); ok = np.isfinite(c).all(1); dentro = np.ones(ok.sum(), bool)
    for _ in range(5):  # sin las fotos mal colocadas
        s, R, d = semejanza(c[ok][dentro], P[ok, :3, 3][dentro]); e = np.linalg.norm(s * c[ok] @ R.T + d - P[ok, :3, 3], axis=1); dentro = e <= max(3 * np.median(e), 1e-4)
    v = s * v @ R.T + d; tree = cKDTree(sample(g, max(np.ptp(g.reshape(-1, 3), 0).max() / 500, 0.0005), np.random.default_rng(5))); total = s
    for _ in range(40):
        p = v[((v > lo - .03) & (v < hi + .03)).all(1) & (v[:, 1] > lo[1] + .012)]
        if len(p) < 100: raise SystemExit("la malla no cae sobre el objeto: revisa el orden de las cámaras")
        p = p[:: max(1, len(p) // 40000)]; d, i = tree.query(p, workers=-1); u = d < max(np.percentile(d, 80), .002); q, R, x = semejanza(p[u], tree.data[i[u]]); q = np.clip(q, .97, 1.03); v = q * v @ R.T + x; total *= q
    libre = f"  escala libre, {ok.sum()}/{len(c)} fotos colocadas, cámaras a {1000 * np.median(e):.1f} mm"
mide = medidor(D, [np.load(D / f"prof_{i:03}.npy") for i in range(len(P))], P, k, 0.005); r = mide(v, t); n = a.nombre or Path(a.malla).stem
print(f"{D.name:13s} {n:26s} forma {r['forma_medio']:5.2f} (p95 {r['forma_p95']:5.1f}) mm  a 5 mm {r['forma_cub5']:5.1f} %, a 2 mm {r['forma_cub2']:5.1f} %{libre}")
if a.csv:
    f = Path(a.csv); nuevo = not f.exists()
    with f.open("a") as h: h.write("captura,metodo,forma_mm,p95_mm,cubierto_5mm,cubierto_2mm,escala_libre\n" * nuevo + f"{D.name},{n},{r['forma_medio']:.3f},{r['forma_p95']:.3f},{r['forma_cub5']:.2f},{r['forma_cub2']:.2f},{int(bool(libre))}\n")
