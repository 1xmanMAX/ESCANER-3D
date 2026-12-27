"""De un objeto de mobilebrick.py (con --deriva) a un .sec para examples/cierre.rs: python cierre_objetos.py <mb_objeto> <salida.sec>"""
import sys, struct, numpy as np, cv2
from pathlib import Path
D = Path(sys.argv[1]); c = np.load(D / 'camaras.npz'); l = np.load(D / 'lidar_real.npz'); k = c['k'] * 256 / c['tam'][0]
with open(sys.argv[2], 'wb') as s:
    s.write(b'SEC1')
    for i, M in enumerate(c['arkit']):
        g = cv2.resize(cv2.imread(str(D / f'foto_{i:03}.png'), 0), (640, 480), interpolation=cv2.INTER_AREA); j = cv2.imencode('.jpg', g, [1, 95])[1].tobytes()
        s.write(struct.pack('<d', 100 + .25 * i) + M.T.astype('<f4').tobytes() + k.astype('<f4').tobytes() + (l['l'][i] * 1000).round().astype('<u2').tobytes() + l['c'][i].astype('u1').tobytes() + struct.pack('<I', len(j)) + j)
v = np.linalg.norm(np.diff(c['arkit'][:, :3, 3], axis=0), axis=1); print(D.name, len(c['arkit']), 'fotos; paso medio', round(1000 * v.mean(), 1), 'mm, mayor', round(1000 * v.max(), 1))
