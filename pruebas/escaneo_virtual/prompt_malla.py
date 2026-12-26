"""¿Cuánto pierde PromptDA si su «prompt» de 256×192 se dibuja desde la malla ya fusionada, en vez de ser el LiDAR de cada foto?
  python prompt_malla.py <captura> … --nucleo libescaner_core.so --promptda-repo PromptDA --ckpt pesos.ckpt [--voxel 0.005] [--salida carpeta]
Las fotos que guarda la app no llevan LiDAR. La malla es la de la app (LiDAR, modo objeto, poses de ARKit con deriva de 3 mm) y se dibuja desde
esas mismas poses. Mide la profundidad contra la exacta, en mm: dentro del objeto, en sus bordes y en todo; y la malla que sale de cada una."""
import argparse, subprocess, tempfile
from pathlib import Path

AQUI = Path(__file__).resolve()
exec(compile(AQUI.with_name("ajuste.py").read_text().replace('if __name__ == "__main__":', "if False:"), str(AQUI.with_name("ajuste.py")), "exec"))
from scipy import ndimage

DIBUJA = r"""
#include <math.h>
// Profundidad (z de cámara) de una malla en ow×oh; 0 = nada. Recorta por delante descartando triángulos a menos de 5 cm.
void dibuja(const float *v, const unsigned *t, long nt, const double *R, const double *c, const double *k, int w, int h, float *z) {
    for (long i = 0; i < (long)w * h; i++) z[i] = 0;
    for (long n = 0; n < nt; n++) {
        double p[3][3]; int ok = 1;
        for (int j = 0; j < 3; j++) {
            const float *q = v + 3 * (long)t[3 * n + j]; double d[3] = {q[0] - c[0], q[1] - c[1], q[2] - c[2]}, e[3];
            for (int a = 0; a < 3; a++) e[a] = d[0] * R[a] + d[1] * R[3 + a] + d[2] * R[6 + a];
            if (e[2] < 0.05) { ok = 0; break; }
            p[j][0] = e[0] / e[2] * k[0] + k[2] - 0.5; p[j][1] = e[1] / e[2] * k[1] + k[3] - 0.5; p[j][2] = 1 / e[2];
        }
        if (!ok) continue;
        double A = (p[1][0] - p[0][0]) * (p[2][1] - p[0][1]) - (p[2][0] - p[0][0]) * (p[1][1] - p[0][1]);
        if (fabs(A) < 1e-12) continue;
        int x0 = (int)ceil(fmax(0, fmin(p[0][0], fmin(p[1][0], p[2][0])))), x1 = (int)floor(fmin(w - 1, fmax(p[0][0], fmax(p[1][0], p[2][0]))));
        int y0 = (int)ceil(fmax(0, fmin(p[0][1], fmin(p[1][1], p[2][1])))), y1 = (int)floor(fmin(h - 1, fmax(p[0][1], fmax(p[1][1], p[2][1]))));
        for (int y = y0; y <= y1; y++) for (int x = x0; x <= x1; x++) {
            double a = ((p[1][0] - x) * (p[2][1] - y) - (p[2][0] - x) * (p[1][1] - y)) / A, b = ((p[2][0] - x) * (p[0][1] - y) - (p[0][0] - x) * (p[2][1] - y)) / A;
            if (a < -1e-9 || b < -1e-9 || a + b > 1 + 1e-9) continue;
            float d = (float)(1 / (a * p[0][2] + b * p[1][2] + (1 - a - b) * p[2][2])); float *o = z + (long)y * w + x;
            if (*o == 0 || d < *o) *o = d;
        }
    }
}"""


def dibujante():
    d = tempfile.mkdtemp(); (Path(d) / "d.c").write_text(DIBUJA); subprocess.run(["cc", "-O2", "-shared", "-fPIC", "-o", d + "/d.so", d + "/d.c", "-lm"], check=True)
    f = C.CDLL(d + "/d.so").dibuja; dp = lambda x: np.ascontiguousarray(x, np.float64)

    def dibuja(v, t, T, k, w=256, h=192, ancho=1008):
        v, t, z, s = np.ascontiguousarray(v, np.float32), np.ascontiguousarray(t, np.uint32), np.empty((h, w), np.float32), w / ancho
        R, c, q = dp(T[:3, :3]), dp(T[:3, 3]), dp(k * s)
        f(ptr(v, f32), ptr(t, u32), C.c_long(len(t)), ptr(R, C.c_double), ptr(c, C.c_double), ptr(q, C.c_double), w, h, ptr(z, f32)); return z
    return dibuja


def red(L, net, foto, d, c):
    import torch
    d, c = np.ascontiguousarray(d, np.float32), np.ascontiguousarray(c, np.uint8); prompt, lo, hi = np.empty((192, 256), np.float32), f32(), f32()
    assert L.esc_prompt_prepare(ptr(d, f32), 256, 192, 1024, ptr(c, C.c_uint8), 256, 1, ptr(prompt, f32), C.byref(lo), C.byref(hi)) == 0
    with torch.no_grad():
        x = net(torch.from_numpy(foto.copy()).permute(2, 0, 1)[None].float() / 255, torch.from_numpy(prompt)[None, None])
    return (x[0, 0].numpy() * (hi.value - lo.value) + lo.value).astype(np.float32)


def como_la_app(L, x, d, c):
    """Quitar lo que el prompt no respalda y ponerlo a su escala."""
    x, d, c = x.copy(), np.ascontiguousarray(d, np.float32), np.ascontiguousarray(c, np.uint8); h, w = x.shape
    L.esc_depth_reject_unsupported(ptr(x, f32), w, h, ptr(d, f32), 256, 192, 1024, ptr(c, C.c_uint8), 256, 1, 1)
    L.esc_depth_align(ptr(x, f32), w, h, ptr(d, f32), 256, 192, 1024, ptr(c, C.c_uint8), 256, 0.0); return x


def cantos(z):
    q = np.where(z > 0, z, 9); return ndimage.maximum_filter(q, 3) - ndimage.minimum_filter(q, 3) > 0.05 * q


class Error:
    """|profundidad − exacta| en mm: interior del objeto, a 4 px o menos de un salto del 5 %, y la escena entera hasta 4 m."""
    def __init__(s, caja, k): s.caja, s.k, s.e, s.n = caja, k, {z: [] for z in ("objeto", "borde", "todo")}, {z: 0 for z in ("objeto", "borde", "todo")}

    def suma(s, x, g, T):
        h, w = g.shape
        if x.shape != g.shape: x = x[((np.arange(h) + 0.5) * x.shape[0] / h).astype(int)][:, ((np.arange(w) + 0.5) * x.shape[1] / w).astype(int)]
        v, u = np.mgrid[0:h, 0:w] + 0.5; p = np.stack([(u - s.k[2]) / s.k[0] * g, (v - s.k[3]) / s.k[1] * g, g], -1) @ T[:3, :3].T + T[:3, 3]
        ok = (g > 0) & (g < 4); lleno = np.where(ok, g, 9); salto = ndimage.maximum_filter(lleno, 3) - ndimage.minimum_filter(lleno, 3) > 0.05 * lleno
        canto = ndimage.binary_dilation(salto, iterations=4); obj = ok & ((p > s.caja[0]) & (p < s.caja[1])).all(-1)
        for z, m in (("objeto", obj & ~canto), ("borde", canto & ndimage.binary_dilation(obj, iterations=5) & ok), ("todo", ok)):
            s.n[z] += m.sum(); m = m & (x > 0); s.e[z].append(1000 * np.abs(x[m] - g[m]))

    def resumen(s):
        r = {}
        for z in s.e:
            e = np.concatenate(s.e[z]); r[z] = dict(medio=e.mean(), mediano=np.median(e), p90=np.percentile(e, 90), mas_de_2cm=(e > 20).mean() * 100, con_dato=100 * len(e) / max(s.n[z], 1))
        return r


ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument("capturas", nargs="+"); ap.add_argument("--nucleo", required=True); ap.add_argument("--promptda-repo", required=True); ap.add_argument("--ckpt", required=True)
ap.add_argument("--voxel", type=float, default=0.005); ap.add_argument("--fino", type=float, default=0.003, help="vóxel de las mallas que se comparan"); ap.add_argument("--salida", default=".")
ap.add_argument("--prompts", default="LiDAR,malla", help="también «malla 3 mm», «malla sin cantos», «segunda vuelta» (después de «malla») y «exacta»"); ap.add_argument("--nombre", default="", help="para distinguir unos pesos de otros")
if __name__ == "__main__":
    a = ap.parse_args(); a.objeto = True; PESO, MOTAS, PLANO = 0.5, 150, -1; L, dibuja = core(a.nucleo), dibujante()
    sys.path.insert(0, a.promptda_repo)
    from promptda.promptda import PromptDA
    net = PromptDA("vits", a.ckpt).eval()
    for cap in a.capturas:
        D = Path(cap); S = Path(a.salida) / D.name; S.mkdir(parents=True, exist_ok=True); k, poses, depths, photos, arkit, fuentes = carga(D, S, L)
        lidar, conf = fuentes["LiDAR"]; gt = np.load(D / "verdad.npz")["triangulos"].reshape(-1, 3); caja = gt.min(0) - 0.005, gt.max(0) + 0.005; caja[0][1] = max(caja[0][1], 0.012)
        v, t, _ = scan(L, list(zip(lidar, conf, photos, arkit)), k, a.voxel, S / "base.ply"); lleno = np.full((192, 256), 2, np.uint8)
        pinta = lambda v, t: [(z, np.where(z > 0, lleno, 0)) for z in (dibuja(v, t, T, k) for T in arkit)]
        prompts = {"LiDAR": list(zip(lidar, conf)), "malla": pinta(v, t)}
        if "malla 3 mm" in a.prompts: prompts["malla 3 mm"] = pinta(*scan(L, list(zip(lidar, conf, photos, arkit)), k, 0.003, S / "base3.ply")[:2])
        # Los píxeles de los saltos de profundidad no entran en la red: se rellenan con el vecino. Después sí cuentan para aceptar lo que da.
        prompts["malla sin cantos"] = prompts["malla"]
        if "segunda vuelta" in a.prompts:  # la malla que salió de «malla», dibujada otra vez
            z = np.load(S / "malla_malla.npz"); prompts["segunda vuelta"] = pinta(z["v"], z["t"])
        # Tope: la profundidad exacta. Lo que falle con ella es de la red; el resto, de la malla.
        iy, ix = ((np.arange(192) + 0.5) * 756 / 192).astype(int), ((np.arange(256) + 0.5) * 1008 / 256).astype(int)
        prompts["exacta"] = [(np.where(g < 5, g, 0)[iy][:, ix].astype(np.float32), np.where((g > 0) & (g < 5), 2, 0)[iy][:, ix].astype(np.uint8)) for g in depths]
        prompts = {n: prompts[n] for n in a.prompts.split(",")}
        res, mide = {}, medidor(D, depths, poses, k, a.fino)
        for nombre, pr in prompts.items():
            cache = S / f"red{a.nombre}_{nombre}.npy"
            if not cache.exists(): np.save(cache, np.stack([red(L, net, p, z, np.where(cantos(z), 0, c) if "cantos" in nombre else c) for p, (z, c) in zip(photos, pr)]))
            cruda = np.load(cache, mmap_mode="r"); app = [como_la_app(L, np.array(x), *p) for x, p in zip(cruda, pr)]
            for etapa, prof in (("prompt", [p[0] for p in pr]), ("red", cruda), ("red en la app", app)):
                e = Error(caja, k)
                for x, g, T in zip(prof, depths, poses): e.suma(x, g, T)
                res[f"{nombre} · {etapa}"] = r = e.resumen()
                print(f"{D.name:9s} {nombre + ' · ' + etapa:24s} " + "  ".join(f"{z} {q['medio']:6.2f}/{q['mediano']:5.2f} mm >2cm {q['mas_de_2cm']:4.1f} % dato {q['con_dato']:5.1f} %" for z, q in r.items()), flush=True)
            big = [np.asarray(Image.fromarray(np.asarray(c, np.uint8)).resize((1008, 756), 0)) for _, c in pr]
            v2, t2, _ = scan(L, list(zip(app, big, photos, arkit)), k, a.fino, S / f"malla_{nombre}.ply"); np.savez(S / f"malla_{nombre}.npz", v=v2, t=t2)
            m = mide(v2, t2); res[f"{nombre} · malla final"] = m
            print(f"{D.name:9s} {nombre + ' · malla final':24s} sitio {m['medio']:5.2f}/{m['p95']:5.2f}  forma {m['forma_medio']:5.2f}/{m['forma_p95']:5.2f} mm  a 5 mm {m['forma_cub5']:5.1f} %, a 2 mm {m['forma_cub2']:5.1f} %", flush=True)
        j = S / f"resultado{a.nombre}.json"; res = (json.loads(j.read_text()) if j.exists() else {}) | res
        j.write_text(json.dumps(res, ensure_ascii=False, indent=1, default=float))
