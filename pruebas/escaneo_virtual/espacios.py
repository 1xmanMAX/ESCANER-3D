"""Un espacio con vídeo o muchas fotos seguidas, sin poses ni LiDAR: cuántas coloca `core/src/colocar`, con qué error, y cuánto tarda y ocupa.
  python espacios.py mushroom <…/room_datasets/computer/iphone/long_capture> --coloca examples/coloca --salida carpeta [--tramos 0:60,0:120,0:472,0:472:2]
  python espacios.py arkit <carpeta de una grabación «raw», con vga_wide y lowres_wide.traj> …
Tramos: primera:última:paso. MuSHRoom (CC BY 4.0): fotogramas que eligió Polycam de un vídeo de iPhone 12 Pro Max, 738×994; ARKitScenes: vídeo de 640×480 de un iPad. Las poses de referencia son las de Polycam y
ARKit, que derivan unos centímetros por sala: el error que sale aquí es también suyo. Se encaja giro, sitio y escala (el giro, por la orientación de las cámaras). «Bien»: a menos de 10 cm y 2° de la referencia, contando las que faltan como mal."""
import argparse, json, shutil, subprocess, sys, time
from pathlib import Path

AQUI = Path(__file__).resolve(); _s = AQUI.with_name("sin_poses.py").read_text().split("\ndef puntos(")[0]; exec(compile(_s, str(AQUI.with_name("sin_poses.py")), "exec"))


def mushroom(D):
    A = np.array([[1, 0, 0, 0], [0, 0, 1, 0], [0, -1, 0, 0], [0, 0, 0, 1.]]); fr = sorted(json.loads((D / "transformations.json").read_text())["frames"], key=lambda f: f["file_path"])
    return [(D / f["file_path"], A @ np.array(f["transform_matrix"]) @ np.diag([1, -1, -1, 1.]), f["fl_x"]) for f in fr], 0


def arkit(D):
    from scipy.spatial.transform import Slerp
    t = np.loadtxt(D / "lowres_wide.traj"); E = np.tile(np.eye(4), (len(t), 1, 1)); E[:, :3, :3] = Rotation.from_rotvec(t[:, 1:4]).as_matrix(); E[:, :3, 3] = t[:, 4:]; T = np.linalg.inv(E); sl = Slerp(t[:, 0], Rotation.from_matrix(T[:, :3, :3])); o = []
    pin = {float(p.stem.split("_")[1]): p for p in (D / "lowres_wide_intrinsics").glob("*.pincam")}; ts = np.array(sorted(pin))
    for f in sorted((D / "vga_wide").glob("*.png"), key=lambda p: float(p.stem.split("_")[1])):
        s = float(f.stem.split("_")[1])
        if not t[0, 0] <= s <= t[-1, 0]: continue
        M = np.eye(4); M[:3, :3] = sl(s).as_matrix(); M[:3, 3] = [np.interp(s, t[:, 0], T[:, i, 3]) for i in range(3)]; k = np.loadtxt(pin[ts[np.abs(ts - s).argmin()]]); o.append((f, M, k[2] * 640 / k[0]))
    u = np.median([M[:3, :3].T[:, 2] for _, M, _ in o], 0); return o, int(np.round(np.arctan2(u[0], -u[1]) / (np.pi / 2))) % 4


def encuadra(T, G):
    """Giro, tamaño y sitio que llevan unas poses a otras. El giro, por hacia dónde miran las cámaras: en un baño apenas se mueven, y sus centros no lo fijan. Repetido sin las que caen lejos."""
    d = np.ones(len(T), bool)
    for _ in range(8):
        U, _, Vt = np.linalg.svd(sum(a[:3, :3] @ b[:3, :3].T for a, b in zip(T[d], G[d]))); R = (U @ np.diag([1, 1, np.linalg.det(U @ Vt)]) @ Vt).T; a, b = T[:, :3, 3] @ R.T, G[:, :3, 3]; A, B = a[d] - a[d].mean(0), b[d] - b[d].mean(0); s = (A * B).sum() / max((A * A).sum(), 1e-12); x = b[d].mean(0) - s * a[d].mean(0); e = np.linalg.norm(s * a + x - b, axis=1); d = e <= max(3 * np.median(e), .01)
    return s, R, x


def corre(orden):
    """Como subprocess.run, con la memoria máxima de ese proceso en GB."""
    import os, tempfile, types
    with tempfile.TemporaryFile("w+") as o, tempfile.TemporaryFile("w+") as e: p = subprocess.Popen(orden, stdout=o, stderr=e); _, st, u = os.wait4(p.pid, 0); o.seek(0); e.seek(0); p.returncode = os.waitstatus_to_exitcode(st); return types.SimpleNamespace(returncode=p.returncode, stdout=o.read(), stderr=e.read(), memoria=u.ru_maxrss / 1e6)


ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter); ap.add_argument("que", choices=["mushroom", "arkit"]); ap.add_argument("datos"); ap.add_argument("--coloca", required=True); ap.add_argument("--salida", required=True); ap.add_argument("--tramos", default="0:60,0:120,0:472:2,0:472"); ap.add_argument("--opciones", default="afina=2"); ap.add_argument("--exif", type=float, default=1.03, help="error de la focal dada")
if __name__ == "__main__":
    a = ap.parse_args(); D = Path(a.datos); todo, q = globals()[a.que](D); S = Path(a.salida); S.mkdir(parents=True, exist_ok=True); giro = np.eye(4)
    for _ in range(q): giro = giro @ np.array([[0, -1, 0, 0], [1, 0, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1.]])
    for tr in a.tramos.split(","):
        v = todo[slice(*[int(x) for x in tr.split(":")])]; W = S / f"{D.parent.name if a.que == 'mushroom' else D.name}_{tr.replace(':', '_')}"; shutil.rmtree(W, ignore_errors=True); (W / "images").mkdir(parents=True)
        for i, (f, _, _) in enumerate(v): Image.fromarray(np.rot90(np.asarray(Image.open(f).convert("RGB")), q).copy()).save(W / f"images/{i:05}.jpg", quality=95)
        G = np.stack([M for _, M, _ in v]) @ giro; f = np.median([x[2] for x in v]); t = time.time(); r = corre([a.coloca, str(W / "images"), str(f * a.exif), str(W / "s.txt"), "puntos=1", *a.opciones.split()]); t = time.time() - t
        if r.returncode: print(tr, "FALLA", r.stderr[-400:]); continue
        L = (W / "s.txt").read_text().splitlines(); T = np.full((len(v), 4, 4), np.nan)
        for i, l in enumerate(L[1:]):
            x = l.split()[1:]
            if len(x) == 12: M = np.eye(4); M[:3, :3] = np.reshape(x[:9], (3, 3)).astype(float); M[:3, 3] = np.array(x[9:], float); T[i] = np.linalg.inv(M)
        m, M = mide(T, G) if len(v) <= 250 else mide(T[::2], G[::2]); ok = np.isfinite(T).all((1, 2)); s_, R, d = encuadra(T[ok], G[ok]) if ok.sum() >= 3 else (1, np.eye(3), np.zeros(3))
        c = np.linalg.norm(s_ * T[:, :3, 3] @ R.T + d - G[:, :3, 3], axis=1); g = np.degrees([Rotation.from_matrix((R @ x[:3, :3]).T @ y[:3, :3]).magnitude() if o else np.nan for x, y, o in zip(T, G, ok)]); bien = ((c < .1) & (g < 2)).mean() * 100; paso = np.median(np.linalg.norm(np.diff(G[:, :3, 3], axis=0), axis=1))
        print(f"{W.name:28s} {len(v):3d} fotos cada {100 * paso:3.0f} cm, {np.ptp(G[:, :3, 3], 0).max():.1f} m: puestas {ok.sum():3d}, bien {bien:3.0f} %, centro {100 * np.nanmedian(c):.1f} cm (p90 {100 * np.nanpercentile(c, 90) if ok.any() else np.nan:.1f}), giro {np.nanmedian(g):.2f}°, AUC5 {m['auc5']:.0f}, focal {100 * (float(L[0].split()[0]) / f - 1):+.1f} %, {t:.0f} s, {r.memoria:.1f} GB", flush=True); print("    " + r.stdout.strip().replace("\n", " | "), flush=True)
