"""Depth Anything 3 como lo hará el iPhone: ventanas de pocas fotos, pesos de pocos bits, unión en Rust (esc_mv_*), ajuste conjunto y malla a 3 mm.
  python ventanas_da3.py <captura> … --codigo Depth-Anything-3/src --pesos DA3-BASE --nombre da3-base --nucleo libescaner_core.so [--ventana 8] [--bits 8] [--sin-lidar] [--guarda carpeta]
La red va en PyTorch con el mismo reparto que en Core ML (ml/da3/convert_coreml.py), en bf16. Los pesos cuantizados se simulan igual que allí: 8 bits por canal, 4 por
bloques de 32, 6 con paleta de 64 valores cada 16 canales. `--guarda` deja lo que da la red, y la siguiente vez no la ejecuta."""
import argparse, ctypes as C, sys
from pathlib import Path

AQUI = Path(__file__).resolve(); sys.path[:0] = [str(AQUI.parent), str(AQUI.parents[2] / "ml/da3")]
exec(compile(AQUI.with_name("ajuste.py").read_text().split('\nif __name__ == "__main__"')[0], str(AQUI.with_name("ajuste.py")), "exec"))


class K4(C.Structure):
    _fields_ = [(n, f32) for n in ("fx", "fy", "cx", "cy")]


def cuantiza(red, bits):
    import torch
    with torch.no_grad():
        for m in red.modules() if bits < 16 else []:
            if not isinstance(m, (torch.nn.Linear, torch.nn.Conv2d, torch.nn.ConvTranspose2d)): continue
            x = m.weight.reshape(m.weight.shape[0], -1).clone(); tope = 2 ** (bits - 1) - 1
            if bits == 6:
                for g in range(0, len(x), 16):
                    y = x[g : g + 16].reshape(-1); z = torch.quantile(y[torch.randperm(len(y))[:200000]], (torch.arange(64) + 0.5) / 64); z = (0.5 * z + 0.5 * torch.linspace(y.min(), y.max(), 64)).sort().values
                    for _ in range(12): i = torch.bucketize(y, (z[1:] + z[:-1]) / 2); q = torch.bincount(i, minlength=64); z = torch.where(q > 0, torch.bincount(i, y, 64) / q.clamp_min(1), z).sort().values.float()
                    x[g : g + 16] = z[torch.bucketize(y, (z[1:] + z[:-1]) / 2)].reshape(x[g : g + 16].shape)
            else:
                y = x.reshape(len(x), -1, 32) if bits == 4 and x.shape[1] % 32 == 0 else x[:, None]; s = (y.abs().amax(2, keepdim=True) / tope).clamp_min(1e-12); x = ((y / s).round().clamp(-tope, tope) * s).reshape(x.shape)
            m.weight.copy_(x.reshape(m.weight.shape))


class Red:
    def __init__(self, a):
        import convert_coreml as Q, torch
        self.Q, self.torch = Q, torch; r = Q.carga(a.codigo, a.pesos, a.nombre); torch.manual_seed(0); cuantiza(r, a.bits); self.p = Q.Partida(r, 378, 504, 2048); self.r = r

    def __call__(self, fotos, ventanas, entradas):
        t = self.torch; x = t.from_numpy(np.stack([np.asarray(Image.fromarray(f).resize((504, 378), Image.BOX)) for f in fotos])).permute(0, 3, 1, 2).float() / 255; out = []
        with t.inference_mode():
            with t.autocast("cpu", dtype=t.bfloat16): vec = [self.p.f(f[None]).float() for f in x]
            for g, e in zip(ventanas, entradas):
                v = self.p.v.setdefault(len(g), self.Q.Vistas(self.r, len(g), 378, 504, 2048).eval())
                with t.autocast("cpu", dtype=t.bfloat16): *r, q = v(t.cat([vec[i] for i in g]), t.from_numpy(e))
                h = [self.p.c(*[k[i : i + 1].float() for k in r]) for i in range(len(g))]; out.append((t.cat([d for d, _ in h]).numpy(), t.cat([c for _, c in h]).numpy(), q.float().numpy()))
        return out


ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument("capturas", nargs="+"); ap.add_argument("--codigo", required=True); ap.add_argument("--pesos", required=True); ap.add_argument("--nombre", required=True); ap.add_argument("--nucleo", required=True); ap.add_argument("--ventana", type=int, default=8)
ap.add_argument("--bits", type=int, default=16, choices=[4, 6, 8, 16]); ap.add_argument("--sin-lidar", action="store_true"); ap.add_argument("--voxel", type=float, default=0.003); ap.add_argument("--guarda", type=Path); a = ap.parse_args(); a.objeto = True; PESO, MOTAS, PLANO = 0.5, 150, -1
L, P = core(a.nucleo), C.c_void_p; red = None
for n, r, t in [("new", P, [K4, u32, u32, f32p, u32, u32]), ("free", None, [P]), ("window_count", u32, [P]), ("window", C.c_int32, [P, u32, C.POINTER(u32), P, f32p]), ("add", C.c_int32, [P, u32, f32p, f32p, f32p]), ("lidar", C.c_int32, [P, u32, f32p, u8p, u32, u32]), ("solve", C.c_int32, [P, f32p]), ("depth", C.c_int32, [P, u32, f32p])]:
    f = getattr(L, "esc_mv_" + n); f.restype, f.argtypes = r, t
for cap in a.capturas:
    D = Path(cap); S = D / "app"; S.mkdir(exist_ok=True); k, poses, depths, photos, arkit, fu = carga(D, S, L); n, N = len(photos), a.ventana; mide = medidor(D, depths, poses, k, 0.005)
    m = L.esc_mv_new(K4(*(np.array(k) * 504 / photos[0].shape[1])), 504, 378, ptr(np.ascontiguousarray(arkit.transpose(0, 2, 1), np.float32), f32), n, N); vs = []
    for v in range(L.esc_mv_window_count(m)): g, e = (u32 * N)(), np.empty((N, 9), np.float32); L.esc_mv_window(m, v, g, None, ptr(e, f32)); vs.append((list(g), e))
    cache = a.guarda and a.guarda / f"{D.name}_{Path(a.pesos).name}_{N}_{a.bits}.npz"; t0 = time.time()
    if cache and cache.exists(): z = np.load(cache); sale = list(zip(z["d"], z["c"], z["q"]))
    else:
        red = red or Red(a); sale = red(photos, [g for g, _ in vs], [e for _, e in vs])
        if cache: a.guarda.mkdir(parents=True, exist_ok=True); np.savez(cache, d=np.stack([s[0] for s in sale]), c=np.stack([s[1] for s in sale]), q=np.stack([s[2] for s in sale]))
    t1 = time.time()
    for v, s in enumerate(sale): x = [np.ascontiguousarray(q, np.float32) for q in s]; assert L.esc_mv_add(m, v, *[ptr(q, f32) for q in x]) == 0
    if not a.sin_lidar: [L.esc_mv_lidar(m, i, ptr(l, f32), ptr(c, C.c_uint8), 256, 192) for i, (l, c) in enumerate(zip(*fu["LiDAR"]))]
    des = (f32 * 2)(); L.esc_mv_solve(m, des); prof = np.empty((n, 378, 504), np.float32); [L.esc_mv_depth(m, i, ptr(prof[i], f32)) for i in range(n)]; L.esc_mv_free(m); t2 = time.time()
    print(f"{D.name}: {len(vs)} ventanas de {N}, {t1 - t0:.0f} s de red en esta CPU, unión {t2 - t1:.1f} s, desacuerdo entre fotos {100 * des[0]:.2f} → {100 * des[1]:.2f} %", flush=True)
    ds, Ts, _, seg = ajusta(L, list(prof), [(x > 0).astype(np.uint8) * 2 for x in prof], photos, k, arkit)
    for nombre, d, T in [("unión", prof, arkit), ("unión y ajuste", ds, Ts)]:
        v, t, _ = scan(L, [(np.ascontiguousarray(x), None, p, M) for x, p, M in zip(d, photos, T)], k, a.voxel, S / "da3.ply"); r = mide(v, t)
        print(f"{D.name:12s} {Path(a.pesos).name} {N} fotos {a.bits} bits{' sin LiDAR' if a.sin_lidar else ''} · {nombre:15s} forma {r['forma_medio']:5.2f} (p95 {r['forma_p95']:5.2f}) mm  a 5 mm {r['forma_cub5']:5.1f} %, a 2 mm {r['forma_cub2']:5.1f} %", flush=True)
        if a.guarda: np.savez(a.guarda / f"malla_{D.name}_{Path(a.pesos).name}_{N}_{a.bits}{'_solofotos' if a.sin_lidar else ''}.npz", v=v, t=t)
