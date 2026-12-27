"""Baja de ARKitScenes raw (solo investigación; nada al repositorio) lo justo de un vídeo, leyendo trozos de sus zip: python cierre_descarga.py <vídeo> <carpeta> [hz=10]
Deja <carpeta>/<vídeo>.sec: «SEC1» y, por fotograma, t f64 · cámara → mundo OpenCV, 16 f32 por columnas · fx fy cx cy de la profundidad · 256×192 u16 en mm ·
256×192 u8 de confianza · largo u32 y JPEG gris de 640×480 (0 = sin foto: va en uno de cada tres)."""
import sys, struct, urllib.request, zlib, concurrent.futures as cf, numpy as np, cv2, os, time
vid, out = sys.argv[1:3]; hz = float(sys.argv[3]) if len(sys.argv) > 3 else 10
B = f'https://docs-assets.developer.apple.com/ml-research/datasets/arkitscenes/v1/raw/Validation/{vid}/'
def trozo(f, a, b):
    for i in range(6):
        try:
            with urllib.request.urlopen(urllib.request.Request(B + f, headers={'Range': f'bytes={a}-{b}'}), timeout=60) as r: return r.read()
        except Exception as e:
            if i == 5: raise
            time.sleep(2 ** i)
def indice(f):
    n = int(urllib.request.urlopen(urllib.request.Request(B + f, method='HEAD'), timeout=60).headers['Content-Length'])
    c = trozo(f, max(0, n - 66000), n - 1); i = c.rindex(b'PK\5\6')
    size, off = struct.unpack('<II', c[i + 12:i + 20])
    if (j := c.rfind(b'PK\6\6')) >= 0: size, off = struct.unpack('<QQ', c[j + 40:j + 56])  # zip64
    d = trozo(f, off, off + size - 1); p = 0; r = {}
    while d[p:p + 4] == b'PK\1\2':
        met, = struct.unpack('<H', d[p + 10:p + 12]); cs, = struct.unpack('<I', d[p + 20:p + 24]); a, b, k = struct.unpack('<HHH', d[p + 28:p + 34]); o, = struct.unpack('<I', d[p + 42:p + 46])
        if o == 0xffffffff:  # en el campo extra del zip64, tras los tamaños que tampoco quepan
            x, q = d[p + 46 + a:p + 46 + a + b], 0
            while struct.unpack('<H', x[q:q + 2])[0] != 1: q += 4 + struct.unpack('<H', x[q + 2:q + 4])[0]
            o, = struct.unpack('<Q', x[q + 4 + 8 * d[p + 20:p + 28].count(b'\xff\xff\xff\xff'):][:8])
        nom = d[p + 46:p + 46 + a].decode(); p += 46 + a + b + k
        if nom.endswith(('.png', '.pincam')): r[float(nom.rsplit('_', 1)[1].rsplit('.', 1)[0])] = (o, cs, met)
    return f, r
def saca(ix, t, tol=.02):
    f, r = ix; k = min(r, key=lambda x: abs(x - t))
    if abs(k - t) > tol: return None, None
    o, cs, met = r[k]; b = trozo(f, o, o + 30 + 400 + cs); a, e = struct.unpack('<HH', b[26:30]); b = b[30 + a + e:30 + a + e + cs]
    return k, (zlib.decompress(b, -15) if met == 8 else b)
def R(w):
    return cv2.Rodrigues(np.asarray(w))[0]
tr = np.array([l.split() for l in trozo('lowres_wide.traj', 0, 10**8).decode().splitlines() if len(l.split()) == 7], float)
D, C, K, V = [indice(f) for f in ('lowres_depth.zip', 'confidence.zip', 'lowres_wide_intrinsics.zip', 'vga_wide.zip')]
def pose(t):
    i = np.searchsorted(tr[:, 0], t); 
    if i == 0 or i >= len(tr): return None
    a, b = tr[i - 1], tr[i]; f = (t - a[0]) / (b[0] - a[0])
    Ra, Rb = R(a[1:4]).T, R(b[1:4]).T; ca, cb = -Ra @ a[4:7], -Rb @ b[4:7]
    M = np.eye(4); M[:3, :3] = Ra @ R(f * cv2.Rodrigues(Ra.T @ Rb)[0]); M[:3, 3] = ca + f * (cb - ca); return M
def uno(a):
    i, t = a
    if i % 3 == 0: t = min(V[1], key=lambda x: abs(x - t))  # la foto y la profundidad, de la misma hora
    td, z = saca(D, t)
    if z is None: return b''
    M = pose(td)
    if M is None: return b''
    z = cv2.imdecode(np.frombuffer(z, 'u1'), -1); _, c = saca(C, td); _, k = saca(K, td, .1)
    if c is None or k is None or z.shape != (192, 256): return b''
    c = cv2.imdecode(np.frombuffer(c, 'u1'), 0); k = [float(x) for x in k.split()][2:6]; j = b''
    if i % 3 == 0:
        tv, v = saca(V, td, .012)
        if v is not None: j = cv2.imencode('.jpg', cv2.imdecode(np.frombuffer(v, 'u1'), 0), [1, 93])[1].tobytes()
    return struct.pack('<d', td) + M.T.astype('<f4').tobytes() + np.array(k, '<f4').tobytes() + z.astype('<u2').tobytes() + c.astype('u1').tobytes() + struct.pack('<I', len(j)) + j
ts = np.arange(tr[0, 0], tr[-1, 0], 1 / hz)
with cf.ThreadPoolExecutor(16) as ex, open(f'{out}/{vid}.tmp', 'wb') as s:
    s.write(b'SEC1'); n = [s.write(x) > 0 for x in ex.map(uno, enumerate(ts))]
os.rename(f'{out}/{vid}.tmp', f'{out}/{vid}.sec'); print(vid, sum(n), 'de', len(ts), 'fotogramas', os.path.getsize(f'{out}/{vid}.sec') >> 20, 'MB')
