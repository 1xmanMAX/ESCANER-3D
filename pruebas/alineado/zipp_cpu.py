"""Medida de ZIPP en PyTorch de CPU + ajuste de haces con las poses de ARKit y el LiDAR como tendencia. Solo para evaluar.

Reescrito a partir de https://github.com/xth430/zipp (MIT, Copyright (c) 2026 The ZIPP Authors): red por foto (features.py),
desplazamiento común por pareja (pair_shift.py), búsqueda fina y confianza (measure.py). Los pesos `zipp.pt` son CC BY-NC 4.0:
no van en el repositorio ni en la app. Cambios: sin CUDA ni Triton; la profundidad es la del LiDAR y no la de VGGT-Ω; el ajuste
lleva tendencias a la pose de ARKit y a la profundidad, con K fija; y se descarta lo que el LiDAR dice que está tapado."""
import math
import time

import numpy as np
import torch
import torch.nn as nn
import torch.nn.functional as F
import torchvision.models as tvm

# El bucle de measure.py, sin GPU: coste de los n×n candidatos sumado sobre las 49 tomas.
FUENTE = r"""
#include <math.h>
#include <stddef.h>
void etapa(const float *m, int h, int w, int C, const float *fa, const float *wa, const double *y, const double *rel, const unsigned char *vale, int M, int P, int R, float *coste) {
  int n = 2 * R + 1, k = n + 1;
  #pragma omp parallel for schedule(dynamic, 8)
  for (int q = 0; q < M; q++) {
    float num[81] = {0}, den[81] = {0}, tot = 0;
    for (int p = 0; p < P; p++) {
      float a = wa[q * P + p]; tot += a;
      if (a <= 0 || !vale[q * P + p]) continue;
      double px = (y[2 * q] + rel[2 * (q * P + p)] + 1) / 2 * w - 0.5 - R, py = (y[2 * q + 1] + rel[2 * (q * P + p) + 1] + 1) / 2 * h - 0.5 - R;
      if (!(fabs(px) < 1e6 && fabs(py) < 1e6)) continue;
      int x0 = (int)floor(px), y0 = (int)floor(py); float fx = px - x0, fy = py - y0, d[100];
      const float *f = fa + (size_t)(q * P + p) * C;
      for (int j = 0; j < k; j++) for (int i = 0; i < k; i++) {
        int X = x0 + i, Y = y0 + j; float t = 0;
        if (X >= 0 && X < w && Y >= 0 && Y < h) { const float *v = m + ((size_t)Y * w + X) * C;
          #pragma omp simd reduction(+:t)
          for (int c = 0; c < C; c++) t += v[c] * f[c]; }
        d[j * k + i] = t;
      }
      for (int j = 0; j < n; j++) for (int i = 0; i < n; i++) {
        double cx = px + i + 0.5, cy = py + j + 0.5;
        if (cx <= 0 || cy <= 0 || cx >= w || cy >= h) continue;
        float c = (1 - fy) * ((1 - fx) * d[j * k + i] + fx * d[j * k + i + 1]) + fy * ((1 - fx) * d[(j + 1) * k + i] + fx * d[(j + 1) * k + i + 1]);
        num[j * n + i] += a * (1 - c); den[j * n + i] += a;
      }
    }
    if (tot < 1e-6f) tot = 1e-6f;
    for (int g = 0; g < n * n; g++) coste[q * n * n + g] = (num[g] + (tot > den[g] ? tot - den[g] : 0)) / tot;
  }
}
"""


def _nucleo():
    import ctypes, hashlib, subprocess, tempfile
    from pathlib import Path
    d = Path(tempfile.gettempdir()) / f"zipp_cpu_{hashlib.sha1(FUENTE.encode()).hexdigest()[:10]}.so"
    if not d.exists():
        subprocess.run(["gcc", "-O3", "-march=native", "-ffast-math", "-fno-finite-math-only", "-fopenmp", "-shared", "-fPIC", "-x", "c", "-", "-o", str(d), "-lm"], input=FUENTE.encode(), check=True)
    f = ctypes.CDLL(str(d)).etapa; f.restype = None; I, P = ctypes.c_int, ctypes.c_void_p; f.argtypes = [P, I, I, I, P, P, P, P, P, I, I, I, P]; return f


NUCLEO = _nucleo()
C, FINOS = 64, (8, 4, 2, 1)
CANALES = {1: 64, 2: 128, 4: 256, 8: 512, 16: 512}
TAPS, SEP, R = 7, 4, 3
TAU, RC = 0.02, 13
MARCO = 518.0  # px del lado mayor en que se expresan residuos y sigmas


class Red(nn.Module):
    def __init__(self):
        super().__init__()
        self.vgg = nn.ModuleList(tvm.vgg19_bn(weights=None).features[:40])
        self.inp, self.blk, self.out = nn.ModuleDict(), nn.ModuleDict(), nn.ModuleDict()
        for s in (16,) + FINOS:
            self.inp[str(s)] = nn.Conv2d(CANALES[s], C, 1); self.blk[str(s)] = nn.Conv2d(C, C, 3, 1, 1); self.out[str(s)] = nn.Conv2d(C, C, 1)

    def forward(self, x):
        x = (x - x.new_tensor([0.485, 0.456, 0.406]).view(1, 3, 1, 1)) / x.new_tensor([0.229, 0.224, 0.225]).view(1, 3, 1, 1)
        r, s = {}, 1
        for capa in self.vgg:
            if isinstance(capa, nn.MaxPool2d):
                r[s] = x
                if s == 8:
                    break
                s *= 2
            x = capa(x)
        r[16] = F.avg_pool2d(r[8], 2)
        o, h = {}, None
        for s in (16,) + FINOS:
            z = self.inp[str(s)](r[s])
            if h is not None:
                z = z + F.interpolate(h, size=z.shape[-2:], mode="bilinear", align_corners=False)
            h = z
            o[s] = F.normalize(self.out[str(s)](F.relu(self.blk[str(s)](z))), dim=1)
        return o


def carga_red(ruta):
    sd = torch.load(ruta, map_location="cpu", weights_only=True)["sd"]
    red = Red(); red.load_state_dict({k[4:]: v for k, v in sd.items() if k.startswith("dec.")}); return red.eval()


def lienzo(w, h):
    """El tamaño de entrada de ZIPP: unos 1024 parches de 16 px con la forma de la foto."""
    return tuple(16 * max(1, round(32 * math.sqrt(r))) for r in (w / h, h / w))


def muestrea(m, x):
    """m (C,h,w), x (...,2) en [-1,1] → (...,C); fuera, cero."""
    return F.grid_sample(m[None], x.reshape(1, -1, 1, 2).float(), align_corners=False, padding_mode="zeros")[0, :, :, 0].T.reshape(*x.shape[:-1], -1)


def parabola(c0, cm, cp):
    d = cm - 2 * c0 + cp
    return torch.where(torch.isfinite(d) & (d > 1e-9), (cm - cp) / (2 * d.clamp(min=1e-9)), torch.zeros_like(d))


class Zipp:
    """fotos: RGB u8 (H,W,3). prof, conf: LiDAR (h,w), 0 = nada. k: fx fy cx cy en píxeles de la foto. poses: cámara→mundo (N,4,4)."""

    def __init__(self, red, fotos, prof, conf, k, poses, vecinas=8, consultas=588, sigma_t=0.005, sigma_r=0.005):
        self.N = len(fotos); H, W = fotos[0].shape[:2]; self.W, self.H = W, H
        self.cache = {}; self.t = {}; t0 = time.time()
        lw, lh = lienzo(W, H); self.mapas = []
        with torch.inference_mode():
            for p in fotos:
                x = torch.from_numpy(np.array(p)).permute(2, 0, 1)[None].float() / 255
                o = red(F.interpolate(x, size=(lh, lw), mode="bicubic", antialias=True, align_corners=False).clamp(0, 1))
                self.mapas.append({s: v[0].half() for s, v in o.items()})
        self.t["red"] = time.time() - t0
        # Todo en coordenadas [-1,1] de la foto: x = a·X/Z + b.
        self.a = torch.tensor([2 * k[0] / W, 2 * k[1] / H], dtype=torch.float64); self.b = torch.tensor([2 * k[2] / W - 1, 2 * k[3] / H - 1], dtype=torch.float64)
        self.px = torch.tensor([MARCO / 2, MARCO * H / W / 2], dtype=torch.float64)  # [-1,1] → px del marco
        self.T0 = torch.linalg.inv(torch.as_tensor(np.array(poses), dtype=torch.float64)); self.T = self.T0.clone()
        self.sig = (sigma_t, sigma_r)
        self.prof, self.hay = [], []
        from scipy.ndimage import distance_transform_edt
        for d, c in zip(prof, conf):
            d = np.asarray(d, np.float32); ok = (d > 0) & (np.asarray(c) > 0)
            i = distance_transform_edt(~ok, return_distances=False, return_indices=True)  # huecos: el vecino válido más cercano
            s = np.where(np.asarray(c) >= 2, 0.01, 0.04); s[~ok] = 0.5
            self.prof.append(torch.from_numpy(d[tuple(i)])); self.hay.append(torch.from_numpy(s.astype(np.float32)))
        nx = round(math.sqrt(consultas * 4 / 3)); ny = round(consultas / nx)
        gx, gy = torch.meshgrid((torch.arange(nx) + 0.5) / nx * 1.9 - 0.95, (torch.arange(ny) + 0.5) / ny * 1.9 - 0.95, indexing="xy")
        self.q = torch.stack([gx.flatten(), gy.flatten()], 1).double(); self.nq = len(self.q)
        self.dq = torch.stack([self.lee(d, self.q) for d in self.prof]).double()       # (N,nq)
        self.sq = torch.stack([self.lee(s, self.q) for s in self.hay]).double()
        self.dl = torch.zeros_like(self.dq)
        self.pares = self.elige(vecinas)

    @staticmethod
    def lee(m, x):
        """Vecino más cercano: no mezcla superficies."""
        h, w = m.shape; i = ((x[..., 0] + 1) / 2 * w).long().clamp(0, w - 1); j = ((x[..., 1] + 1) / 2 * h).long().clamp(0, h - 1)
        return m[j, i]

    def puntos(self, a, x, d):
        return torch.cat([(x - self.b) / self.a * d[..., None], d[..., None]], -1)

    def pasa(self, a, b, X):
        """Punto en la cámara a → (posición en b, z en b)."""
        M = self.T[b] @ torch.linalg.inv(self.T[a]); Y = X @ M[:3, :3].T + M[:3, 3]; z = Y[..., 2]
        return Y[..., :2] / z.clamp(min=1e-6)[..., None] * self.a + self.b, z, Y

    def elige(self, n):
        """Las vecinas: mitad las que más solapan, mitad las más separadas con solape de más del 30 % (como ajuste_conjunto)."""
        O = np.zeros((self.N, self.N)); cen = torch.linalg.inv(self.T)[:, :3, 3].numpy()
        for a in range(self.N):
            X = self.puntos(a, self.q, self.dq[a])
            for b in range(self.N):
                if a != b:
                    y, z, _ = self.pasa(a, b, X); v = (y.abs() < 1).all(1) & (z > 0); v &= z < self.lee(self.prof[b], y) * 1.1
                    O[a, b] = v.double().mean()
        O = np.minimum(O, O.T); pares = []
        for a in range(self.N):
            o = np.argsort(-O[a]); s = [b for b in o[: n // 2] if O[a, b] > 0.02]
            dis = np.linalg.norm(cen - cen[a], axis=1)
            s += [b for b in np.argsort(-dis) if O[a, b] > 0.3 and b not in s][: n - len(s)]
            s += [b for b in o if O[a, b] > 0.02 and b not in s][: n - len(s)]
            pares += [(a, int(b)) for b in s]
        return pares

    def nhwc(self, b, s):
        """Mapa (h,w,C) en f32, guardando los últimos."""
        if (b, s) not in self.cache:
            if len(self.cache) > 60:
                self.cache.pop(next(iter(self.cache)))
            self.cache[b, s] = self.mapas[b][s].float().permute(1, 2, 0).contiguous()
        return self.cache[b, s]

    @torch.inference_mode()
    def mide(self, etapas, grueso):
        """Todas las parejas: posición medida, peso y qué consultas valen."""
        t0 = time.time(); out = []; g7 = (torch.arange(TAPS) - TAPS // 2).double(); gy, gx = torch.meshgrid(g7, g7, indexing="ij"); g7 = torch.stack([gx, gy], -1).reshape(-1, 2)
        n = 2 * R + 1; 
        for a in range(self.N):
            vecinas = [b for x, b in self.pares if x == a]
            if not vecinas:
                continue
            cache = {}
            for s in etapas:
                m = self.mapas[a][s].float(); h, w = m.shape[-2:]; paso = torch.tensor([2 / w, 2 / h], dtype=torch.float64)
                x = self.q[:, None] + g7[None] * paso * SEP                       # (nq,49,2)
                d = self.lee(self.prof[a], x).double() * torch.exp(self.dl[a])[:, None]
                cache[s] = (muestrea(m, x), self.puntos(a, x, d), (x.abs() < 1).all(-1).float())
            Xq = self.puntos(a, self.q, self.dq[a] * torch.exp(self.dl[a]))
            for b in vecinas:
                y0, z, _ = self.pasa(a, b, Xq)
                ok = (z > 1e-6) & (y0.abs() < 1).all(1) & (z < self.lee(self.prof[b], y0) * 1.06 + 0.01)
                if ok.sum() < 8:
                    continue
                i = torch.nonzero(ok)[:, 0]; yq = y0[i]; y = yq.clone()
                if grueso:
                    y = self.desplaza(a, b, self.q[i], y)
                bien = torch.ones(len(i), dtype=torch.bool)
                for s in etapas:
                    fa, X, wa = cache[s]; fa, wa = fa[i], wa[i]
                    p, zz, _ = self.pasa(a, b, X[i]); rel = p - yq[:, None]; vale = (zz > 1e-6) & torch.isfinite(rel).all(-1)
                    m = self.nhwc(b, s); h, w = m.shape[:2]; celda = torch.tensor([2 / w, 2 / h], dtype=torch.float64)
                    rel = torch.where(vale[..., None], rel, 0).contiguous(); yy = y.contiguous(); fa, wa, vv = fa.contiguous(), wa.contiguous(), vale.contiguous()
                    coste = torch.empty(len(i), n * n); NUCLEO(m.data_ptr(), h, w, C, fa.data_ptr(), wa.data_ptr(), yy.data_ptr(), rel.data_ptr(), vv.data_ptr(), len(i), TAPS * TAPS, R, coste.data_ptr())
                    c = coste.reshape(-1, n, n).double(); cmin, k = coste.min(1); jy, jx = k // n, k % n; M = torch.arange(len(k)); cy, cx = jy.clamp(1, n - 2), jx.clamp(1, n - 2)
                    g = lambda dy, dx: c[M, cy + dy, cx + dx]
                    hxx, hyy = g(0, 1) - 2 * g(0, 0) + g(0, -1), g(1, 0) - 2 * g(0, 0) + g(-1, 0); hxy = (g(1, 1) - g(1, -1) - g(-1, 1) + g(-1, -1)) / 4
                    dx = torch.where(jx == cx, parabola(g(0, 0), g(0, -1), g(0, 1)), 0.0); dy = torch.where(jy == cy, parabola(g(0, 0), g(-1, 0), g(1, 0)), 0.0)
                    y = y + (torch.stack([jx + dx, jy + dy], 1) - R) * celda
                # Precisión en px del marco: raíz del determinante de H / (2·c_min).
                cp = celda * self.px; det = (hxx / cp[0] ** 2) * (hyy / cp[1] ** 2) - (hxy / (cp[0] * cp[1])) ** 2
                bien &= (hxx > 0) & (det > 0) & (y.abs() < 1).all(1)
                peso = torch.sqrt(det.clamp(min=0)) / (2 * cmin.double().clamp(min=1e-4))
                out.append((torch.full((int(bien.sum()),), a), torch.full((int(bien.sum()),), b), i[bien], y[bien], peso[bien]))
        self.obs = [torch.cat(x) for x in zip(*out)]; self.t["medida"] = self.t.get("medida", 0) + time.time() - t0

    def desplaza(self, a, b, q, y):
        """Un desplazamiento común por pareja en s16 y ±2 celdas por consulta."""
        m = self.mapas[b][16].float(); h, w = m.shape[-2:]; f = F.normalize(muestrea(self.mapas[a][16].float(), q), dim=-1)
        S = f @ m.reshape(C, -1); uv = (y + 1) / 2 * torch.tensor([w, h]) - 0.5

        def ventana(c, r):
            e = torch.arange(-r, r + 1); X = c[:, 0, None, None] + e[None, None, :]; Y = c[:, 1, None, None] + e[None, :, None]; ok = (X >= 0) & (X < w) & (Y >= 0) & (Y < h)
            v = S.gather(1, (Y.clamp(0, h - 1) * w + X.clamp(0, w - 1)).reshape(len(c), -1)).reshape(-1, 2 * r + 1, 2 * r + 1); return torch.where(ok, v, float("-inf"))

        def vertice(E):
            P = E.shape[-1]; k = E.flatten(1).argmin(1); j, i = k // P, k % P; M = torch.arange(len(k)); inf = torch.full((len(k), P + 2, P + 2), float("inf")); inf[:, 1:-1, 1:-1] = E.float()
            g = lambda dy, dx: inf[M, j + 1 + dy, i + 1 + dx].double()
            return torch.stack([i + parabola(g(0, 0), g(0, -1), g(0, 1)), j + parabola(g(0, 0), g(-1, 0), g(1, 0))], 1)
        c = torch.round(uv).long(); H = torch.softmax(ventana(c, RC).flatten(1) / TAU, 1).nan_to_num(0).double().sum(0).reshape(1, 2 * RC + 1, -1)
        uv = uv + (vertice(-H) - RC if H.sum() > 0 else 0); c = torch.round(uv).long(); E = 1 - ventana(c, 2); mal = ~torch.isfinite(E).flatten(1).any(1)
        fin = c + vertice(E) - 2; fin[mal] = uv[mal]
        return (fin + 0.5) / torch.tensor([w, h]) * 2 - 1

    def ajusta(self, vueltas=40):
        """LM con Schur: 6 por foto y una corrección de profundidad por consulta. Cauchy de 1 px, como ZIPP."""
        t0 = time.time(); a, b, i, y, w = self.obs; N, Q = self.N, self.N * self.nq; q = a * self.nq + i; m = y * self.px
        st, sr = self.sig; X0 = self.puntos(None, self.q[i], self.dq[a, i])

        def evalua(T, dl):
            Ti = torch.linalg.inv(T); M = T[b] @ Ti[a]; X = X0 * torch.exp(dl.flatten()[q])[:, None]; Y = torch.einsum("mij,mj->mi", M[:, :3, :3], X) + M[:, :3, 3]
            z = Y[:, 2].clamp(min=1e-4); r = (Y[:, :2] / z[:, None] * self.a + self.b) * self.px - m
            D = T @ torch.linalg.inv(self.T0); g = self.log(D[:, :3, :3]) / sr; t = (self.centro(T) - self.centro(self.T0)) / st
            return M, X, Y, z, r, g, t

        def coste(T, dl):
            _, _, _, _, r, g, t = evalua(T, dl); return float((w * torch.log1p((r**2).sum(1))).sum() + (g**2).sum() + (t**2).sum() + ((dl / self.sq) ** 2).sum())
        T, dl = self.T.clone(), self.dl.clone(); E, lam, malos = coste(T, dl), 1e-4, 0
        for it in range(vueltas):
            M, X, Y, z, r, g, t = evalua(T, dl); s = w / (1 + (r**2).sum(1)); e = self.a * self.px
            P = torch.zeros(len(r), 2, 3, dtype=torch.float64); P[:, 0, 0] = e[0] / z; P[:, 1, 1] = e[1] / z; P[:, 0, 2] = -e[0] * Y[:, 0] / z**2; P[:, 1, 2] = -e[1] * Y[:, 1] / z**2
            Jb = torch.cat([-P @ self.cruz(Y), P], 2); PR = P @ M[:, :3, :3]; Ja = -torch.cat([-PR @ self.cruz(X), PR], 2); Jd = (PR @ X[:, :, None])[:, :, 0]
            H = torch.zeros(N * N, 6, 6, dtype=torch.float64); G = torch.zeros(N, 6, dtype=torch.float64); sw = s[:, None, None]
            for u, Ju in ((a, Ja), (b, Jb)):
                G.index_add_(0, u, (s[:, None] * torch.einsum("mki,mk->mi", Ju, r)))
                for v, Jv in ((a, Ja), (b, Jb)):
                    H.index_add_(0, u * N + v, sw * torch.einsum("mki,mkj->mij", Ju, Jv))
            H = H.reshape(N, N, 6, 6).permute(0, 2, 1, 3).reshape(6 * N, 6 * N)
            # Tendencia a ARKit: giro y centro. Con T' = exp(ξ)·T el centro se mueve −Rᵀv.
            for n in range(N):
                o = 6 * n; H[range(o, o + 3), range(o, o + 3)] += 1 / sr**2; H[range(o + 3, o + 6), range(o + 3, o + 6)] += 1 / st**2; G[n, :3] += g[n] / sr; G[n, 3:] += -T[n, :3, :3] @ t[n] / st
            Hd = (1 / self.sq**2).flatten().clone(); gd = (dl / self.sq**2).flatten().clone(); Hd.index_add_(0, q, s * (Jd**2).sum(1)); gd.index_add_(0, q, s * (Jd * r).sum(1))
            W = torch.zeros(Q, 6 * N, dtype=torch.float64)
            for u, Ju in ((a, Ja), (b, Jb)):
                W.index_put_((q[:, None].expand(-1, 6), 6 * u[:, None] + torch.arange(6)), s[:, None] * torch.einsum("mki,mk->mi", Ju, Jd), accumulate=True)
            while True:
                hd = Hd * (1 + lam); S = H + torch.diag(torch.diag(H)) * lam - W.T @ (W / hd[:, None]); x = torch.linalg.solve(S, -(G.flatten() - W.T @ (gd / hd))); xd = -(gd + W @ x) / hd
                T2 = self.exp(x.reshape(N, 6)) @ T; dl2 = dl + xd.reshape(dl.shape); E2 = coste(T2, dl2)
                if E2 < E:
                    break
                lam *= 5; malos += 1
                if malos > 12:
                    break
            if E2 >= E:
                break
            fin = E - E2 < 3e-5 * E; T, dl, E, lam, malos = T2, dl2, E2, max(lam / 5, 1e-9), 0
            if fin:
                break
        self.T, self.dl = T, dl; self.t["ajuste"] = self.t.get("ajuste", 0) + time.time() - t0

    centro = staticmethod(lambda T: -(T[:, :3, :3].transpose(1, 2) @ T[:, :3, 3:])[:, :, 0])

    @staticmethod
    def cruz(v):
        o = torch.zeros(len(v), 3, 3, dtype=v.dtype); o[:, 0, 1], o[:, 0, 2], o[:, 1, 0], o[:, 1, 2], o[:, 2, 0], o[:, 2, 1] = -v[:, 2], v[:, 1], v[:, 2], -v[:, 0], -v[:, 1], v[:, 0]
        return o

    @staticmethod
    def exp(x):
        A = torch.zeros(len(x), 4, 4, dtype=x.dtype); A[:, :3, :3] = Zipp.cruz(x[:, :3]); A[:, :3, 3] = x[:, 3:]; return torch.matrix_exp(A)

    @staticmethod
    def log(M):  # giros pequeños
        return torch.stack([M[:, 2, 1] - M[:, 1, 2], M[:, 0, 2] - M[:, 2, 0], M[:, 1, 0] - M[:, 0, 1]], 1) / 2

    def corre(self):
        """El calendario de ZIPP: s8→s1 con desplazamiento común, ajuste, s2→s1, ajuste. Devuelve cámara→mundo."""
        self.mide((8, 4, 2, 1), True); self.ajusta(); self.mide((2, 1), False); self.ajusta()
        return torch.linalg.inv(self.T).numpy()
