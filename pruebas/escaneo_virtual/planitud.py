"""¿Salen planas las pantallas y los tableros? Mide mallas de las capturas de mushroom.py dentro de los contornos de marcas.json, mirando desde la foto marcada.
  python planitud.py <captura mm_…> --nucleo libescaner_core.so [--mallas nombre=malla.npz,…]
Por zona: RMS y p95 de la distancia al plano que mejor encaja (mm), «saltos» (parte del contorno con malla a más de 2 cm de ese plano) y «falta» (parte sin malla). El plano se busca por votos, así que un trozo
hundido o el fondo que se ve por un agujero cuentan como salto, no como ondulación. Sin --mallas mide el LiDAR de la app en modo objeto y normal, tal cual y tras esc_mesh_aplanar_objeto."""
import argparse, json
from pathlib import Path

AQUI = Path(__file__).resolve()
exec(compile(AQUI.with_name("prompt_malla.py").read_text().split("\nap = argparse")[0], str(AQUI.with_name("prompt_malla.py")), "exec"))
from PIL import ImageDraw


def zona(v, t, T, k, contorno, dibuja, w=1008, h=756):
    im = Image.new("L", (w, h)); ImageDraw.Draw(im).polygon([tuple(p) for p in contorno], fill=1); m = ndimage.binary_erosion(np.asarray(im) > 0, iterations=8); z = dibuja(v, t, T, k, w, h); y, x = np.nonzero(m & (z > 0))
    if len(x) < max(0.05 * m.sum(), 200): return dict(rms=np.nan, p95=np.nan, salto=0.0, falta=100.0)
    d = z[y, x].astype(float); p = np.stack([(x + .5 - k[2]) / k[0] * d, (y + .5 - k[3]) / k[1] * d, d], 1); rng = np.random.default_rng(0); mejor = (0, None)
    for _ in range(400):
        q = p[rng.choice(len(p), 3, replace=False)]; n = np.cross(q[1] - q[0], q[2] - q[0]); l = np.linalg.norm(n)
        if l < 1e-4: continue
        c = (np.abs((p[::7] - q[0]) @ n / l) < .008).sum()
        if c > mejor[0]: mejor = (c, (q[0], n / l))
    c, n = mejor[1]
    for _ in range(5): u = np.abs((p - c) @ n) < .02; c = p[u].mean(0); n = np.linalg.svd((p[u] - c)[:: max(1, u.sum() // 5000)], full_matrices=False)[2][2]
    e = 1000 * np.abs((p - c) @ n); u = e < 20; return dict(rms=float(np.sqrt((e[u] ** 2).mean())), p95=float(np.percentile(e[u], 95)), salto=100 * float((~u).sum() / m.sum()), falta=100 * float(1 - len(x) / m.sum()))


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter); ap.add_argument("captura"); ap.add_argument("--nucleo", required=True); ap.add_argument("--mallas", default=""); ap.add_argument("--csv"); a = ap.parse_args(); a.objeto = True; PESO, MOTAS, PLANO = .5, 150, -1; L, dibuja = core(a.nucleo), dibujante(); P = C.c_void_p
    for n_, r_, t_ in [("mesh_load", P, [C.c_char_p]), ("mesh_aplanar_objeto", P, [P, Planos, C.POINTER(u32)])]: f_ = getattr(L, "esc_" + n_); f_.restype, f_.argtypes = r_, t_
    D = Path(a.captura); j = json.loads((D / "marcas.json").read_text()); cam = np.load(D / "camaras.npz"); T, k = cam["cam_a_mundo"], cam["k"].astype(float); S = D / "app"; S.mkdir(exist_ok=True); mallas = {}

    def aplana(ply_):
        m = L.esc_mesh_load(str(ply_).encode()); r = L.esc_mesh_aplanar_objeto(m, Planos(0, 0, 0), None); nv, nt = L.esc_mesh_vertex_count(r), L.esc_mesh_triangle_count(r)
        v, t = np.ctypeslib.as_array(L.esc_mesh_positions(r), (nv, 3)).copy(), np.ctypeslib.as_array(L.esc_mesh_indices(r), (nt, 3)).astype(int); L.esc_mesh_free(r); L.esc_mesh_free(m); return v, t

    for x in filter(None, a.mallas.split(",")):
        n, f = x.split("="); z = np.load(f); mallas[n] = (z["v"], z["t"])
        if (Path(f).with_suffix(".ply")).exists(): mallas[n + " + aplanar"] = aplana(Path(f).with_suffix(".ply"))
    if not a.mallas:
        k, _, _, fotos, ark, fu = carga(D, S, L); l, c = fu["LiDAR"]
        for n, o in (("LiDAR objeto", True), ("LiDAR normal", False)): a.objeto = o; f = S / f"{n.replace(' ', '_')}.ply"; v, t, _ = scan(L, list(zip(l, c, fotos, ark)), k, .005, f); mallas[n] = (v, t); mallas[n + " + aplanar"] = aplana(f)
    for n, (v, t) in mallas.items():
        r = {z: zona(v, t, T[j["foto"]], k, j[z], dibuja) for z in ("pantalla", "tablero")}
        print(f"{D.name:7s} {n:26s} " + "  ".join(f"{z}: rms {q['rms']:5.2f} p95 {q['p95']:5.1f} mm, saltos {q['salto']:3.0f} %, falta {q['falta']:3.0f} %" for z, q in r.items()), flush=True)
        if a.csv:
            with open(a.csv, "a") as h_: [h_.write(f"{D.name},{n},{z},{q['rms']:.3f},{q['p95']:.2f},{q['salto']:.1f},{q['falta']:.1f}\n") for z, q in r.items()]
