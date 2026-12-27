"""¿Se repite la escala que deduce el cierre?  python cierre_mitades.py poses <vídeo.sec> <salida.poses>   (y luego `cierre … poses=<salida.poses>`)
  python cierre_mitades.py mide <nombre> <salida.poses>    la misma cuenta de Cierre::escala con todo y con cada mitad del recorrido
  python cierre_mitades.py dentro <vídeo> <upsampling.zip> <escala>   error del LiDAR por metro DENTRO de cada foto del láser (pose_o_sensor.py): no depende de dónde esté el láser"""
import sys, numpy as np
que = sys.argv[1]
if que == 'poses':
    s = []
    with open(sys.argv[2], 'rb') as f:
        f.read(4)
        while len(b := f.read(88)) == 88:
            s.append(' '.join(map(repr, [float(np.frombuffer(b[:8], '<f8')[0]), *map(float, np.frombuffer(b[8:72], '<f4'))]))); f.seek(256 * 192 * 3, 1); f.seek(int.from_bytes(f.read(4), 'little'), 1)
    open(sys.argv[3], 'w').write('\n'.join(s))
elif que == 'mide':
    a, b = [np.loadtxt(sys.argv[3] + x) for x in ('', '.sale')]; t = a[:, 0]; A, B = a[:, 13:16], b[:, 13:16]
    def escala(i0, i1):
        v = []
        for i in range(i0, i1, 5):
            d = np.linalg.norm(A[i:i1] - A[i], axis=1); j = np.nonzero((d > .4) & (t[i:i1] - t[i] < 15))[0]
            if len(j): v.append(d[j[0]] / max(.1, np.linalg.norm(B[i + j[0]] - B[i])))
        return np.median(v) if len(v) > 15 else np.nan
    n = len(t); print(sys.argv[2], 'todo %.4f | primera mitad %.4f | segunda %.4f' % (escala(0, n), escala(0, n // 2), escala(n // 2, n)))
else:
    import zipfile, cv2; from scipy.ndimage import maximum_filter, minimum_filter
    z = zipfile.ZipFile(sys.argv[3]); lee = lambda n: cv2.imdecode(np.frombuffer(z.read(n), 'u1'), -1).astype(float); S = []
    for esc in (1., float(sys.argv[4])):
        X, Y, F = [], [], []
        for n in sorted(x for x in z.namelist() if '/highres_depth/' in x and x.endswith('.png')):
            L = lee(n) / 1000; d = lee(n.replace('highres', 'lowres')) / 1000 * esc; c = lee(n.replace('highres_depth', 'confidence')); h, w = d.shape; H, W = L.shape
            l = L[np.ix_(((np.arange(h) + .5) * H / h).astype(int), ((np.arange(w) + .5) * W / w).astype(int))]
            ok = (l > .3) & (l < 4) & (c == 2) & (maximum_filter(d, 5) - minimum_filter(d, 5) < .04 * d) & (maximum_filter(l, 5) - minimum_filter(np.where(l > 0, l, 99), 5) < .04 * l)
            if ok.sum() < 2000: continue
            e = (d - l)[ok]; m = ((d + l) / 2)[ok]; q = np.abs(e - np.median(e)) < .06
            if q.sum() < 2000: continue
            x, y = m[q] - np.median(m[q]), e[q] - np.median(e[q]); X.append(x); Y.append(y)
        def recta(x, y):
            A = np.c_[x, np.ones(len(x))]; s = np.linalg.lstsq(A, y, rcond=None)[0]
            for _ in range(10): g = np.maximum(np.abs(A @ s - y), .002) ** -.5; s = np.linalg.lstsq(A * g[:, None], y * g, rcond=None)[0]
            return 100 * s[0]
        k = len(X); r = np.random.default_rng(0); S.append((recta(np.concatenate(X), np.concatenate(Y)), np.std([recta(np.concatenate([X[i] for i in I]), np.concatenate([Y[i] for i in I])) for I in r.integers(0, k, (12, k))])))
    print(sys.argv[2], k, 'fotos | dentro, sin tocar %+.2f ± %.2f %% | × %s: %+.2f %%' % (*S[0], sys.argv[4], S[1][0]))
