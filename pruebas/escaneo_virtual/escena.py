"""Una habitación solo con fotos seguidas, como ESCENA de gaussianas (Brush, el de la app): ¿se ve bien en fotos que no se han usado?
  python escena.py <…/room_datasets/computer> <trabajo> --coloca examples/coloca --escena examples/escena [--tramos 0:120] [--niveles 0,1]
MuSHRoom (CC BY 4.0). Una de cada ocho fotos se aparta del entrenamiento; su pose sale de colocar todas juntas. Se compara con las poses de Polycam, con los mismos puntos de partida (los SIFT de «colocar», con el
color de las fotos). PSNR, SSIM y LPIPS (AlexNet) a 960 píxeles de lado; «peor»: media de la cuarta parte peor."""
import argparse, os, shutil, subprocess, sys
from pathlib import Path

AQUI = Path(__file__).resolve(); _s = AQUI.with_name("espacios.py").read_text().split("\nap = argparse")[0]; exec(compile(_s, str(AQUI.with_name("espacios.py")), "exec")); AQUI = Path(__file__).resolve()
from scipy.ndimage import uniform_filter

ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter); ap.add_argument("sala"); ap.add_argument("trabajo"); ap.add_argument("--coloca", required=True); ap.add_argument("--escena", required=True); ap.add_argument("--tramos", default="0:120"); ap.add_argument("--niveles", default="0,1"); ap.add_argument("--pasos", default="0"); ap.add_argument("--lado", default="0", help="resolución de entrenamiento; 0 = la del preajuste"); ap.add_argument("--poses", default="colocar,Polycam"); ap.add_argument("--hueco", default="", help="primera:última del tramo, o auto:N = las N seguidas más alejadas de las demás (solo por posición): además de 1 de cada 8, se aparta ese trozo entero de recorrido"); ap.add_argument("--muestra", help="carpeta para una imagen con foto y escena juntas")
a = ap.parse_args(); D = Path(a.sala) / "iphone/long_capture"; todo, _ = mushroom(D); fr = sorted(json.loads((D / "transformations.json").read_text())["frames"], key=lambda f: f["file_path"]); S = Path(a.trabajo).resolve()
try:
    import hashlib, torch, lpips, torchvision
    # El AlexNet oficial de PyTorch viene en un formato antiguo que la carga segura ya no admite: solo se abre si su huella es la que lleva en el nombre.
    u = torchvision.models.AlexNet_Weights.IMAGENET1K_V1.url; p_ = Path(torch.hub.get_dir()) / "checkpoints" / u.split("/")[-1]; p_.parent.mkdir(parents=True, exist_ok=True)
    if not p_.exists(): torch.hub.download_url_to_file(u, str(p_), hash_prefix="7be5be79", progress=False)
    assert hashlib.sha256(p_.read_bytes()).hexdigest().startswith("7be5be79"), "AlexNet: la huella no coincide"
    red = lpips.LPIPS(net="alex", pretrained=False, pnet_rand=True, verbose=False); red.load_state_dict(torch.load(Path(lpips.__file__).parent / "weights/v0.1/alex.pth", weights_only=False, map_location="cpu"), strict=False); q_ = torchvision.models.alexnet(); q_.load_state_dict(torch.load(p_, weights_only=False, map_location="cpu")); capas = [m for m in q_.features if isinstance(m, torch.nn.Conv2d)]
    for m, x in zip([m for m in red.net.modules() if isinstance(m, torch.nn.Conv2d)], capas): m.load_state_dict(x.state_dict())
    red.eval(); x_ = torch.rand(1, 3, 64, 64) * 2 - 1; assert float(red(x_, x_)) == 0 and .3 < float(red(x_, -torch.ones_like(x_))) < 3
except ImportError: red = None


def nota(x, y):
    x, y = (np.asarray(v).astype(np.float64) / 255 for v in (x, y)); psnr = -10 * np.log10(max(((x - y) ** 2).mean(), 1e-10)); m = lambda v: uniform_filter(v, (7, 7, 0)); a_, b_ = m(x), m(y); va, vb, ab = m(x * x) - a_ * a_, m(y * y) - b_ * b_, m(x * y) - a_ * b_; ssim = (((2 * a_ * b_ + 1e-4) * (2 * ab + 9e-4)) / ((a_**2 + b_**2 + 1e-4) * (va + vb + 9e-4))).mean(); l = np.nan
    if red is not None:
        with torch.no_grad(): t = lambda v: torch.from_numpy(v).permute(2, 0, 1)[None].float() * 2 - 1; l = float(red(t(x), t(y)))
    return psnr, ssim, l


def escribe(W, nombres, T, ks, cuales, wh, pts):
    (W / "sparse/0").mkdir(parents=True, exist_ok=True); cam, im = [], []
    for i in cuales: M = np.linalg.inv(T[i]); o = Rotation.from_matrix(M[:3, :3]).as_quat(); k = ks[i]; cam.append(f"{i + 1} PINHOLE {wh[0]} {wh[1]} {k[0]} {k[1]} {k[2]} {k[3]}\n"); im.append(f"{i + 1} {o[3]} {o[0]} {o[1]} {o[2]} {M[0, 3]} {M[1, 3]} {M[2, 3]} {i + 1} {nombres[i]}\n\n")
    (W / "sparse/0/images.txt").write_text("".join(im)); (W / "sparse/0/cameras.txt").write_text("".join(cam)); (W / "sparse/0/points3D.txt").write_text(pts)


for tr in a.tramos.split(","):
    sel = list(range(len(todo)))[slice(*[int(x) for x in tr.split(":")])]; v = [todo[i] for i in sel]; f = np.median([x[2] for x in v]); nombres = [f"{i:05}.jpg" for i in range(len(v))]; B = S / tr.replace(":", "_"); shutil.rmtree(B, ignore_errors=True); (B / "todas/images").mkdir(parents=True); [shutil.copy(x[0], B / "todas/images" / y) for x, y in zip(v, nombres)]; w, h = Image.open(v[0][0]).size
    r = subprocess.run([a.coloca, "carpeta=1", str(B / "todas"), str(f * 1.03)], capture_output=True, text=True, env=os.environ | {"ESC_PISTAS": "1"}); print(f"tramo {tr}: " + r.stdout.strip(), r.stderr[-200:], flush=True); assert r.returncode == 0; T = np.full((len(v), 4, 4), np.nan)
    for l in (B / "todas/sparse/0/images.txt").read_text().splitlines():
        x = l.split()
        if len(x) >= 10 and l[0] != "#": M = np.eye(4); M[:3, :3] = Rotation.from_quat(np.array([x[2], x[3], x[4], x[1]], float)).as_matrix(); M[:3, 3] = np.array(x[5:8], float); T[nombres.index(x[9])] = np.linalg.inv(M)
    k = float((B / "todas/sparse/0/cameras.txt").read_text().split()[4]); G = np.stack([x[1] for x in v]); ok = np.isfinite(T).all((1, 2)); s, R, d = encuadra(T[ok], G[ok]); T[:, :3, 3] = s * T[:, :3, 3] @ R.T + d; T[:, :3, :3] = R @ T[:, :3, :3]; P = np.array([l.split()[1:4] for l in (B / "todas/sparse/0/points3D.txt").read_text().splitlines()], float); P = s * P @ R.T + d
    if a.hueco.startswith("auto:"):
        n_ = int(a.hueco[5:]); D_ = np.linalg.norm(G[:, None, :3, 3] - G[None, :, :3, 3], axis=2); i_ = max(range(len(G) - n_ + 1), key=lambda i: np.median(np.delete(D_[i : i + n_], np.s_[i : i + n_], 1).min(1))); tramo = (i_, i_ + n_); print(f"  tramo apartado: {i_}:{i_ + n_}", flush=True)
    else: tramo = tuple(int(x) for x in a.hueco.split(":")) if a.hueco else (0, 0)
    van = np.flatnonzero(ok); prueba = van[4::8]; hueco = van[(van >= tramo[0]) & (van < tramo[1])]; prueba = np.union1d(prueba, hueco); entrena = np.setdiff1d(van, prueba)
    # Semilla: solo puntos que ven al menos dos fotos de entrenar, y con su color. Si no, lo apartado se colaría por ahí.
    P = P[[len(set(map(int, l.split())) & set(entrena.tolist())) >= 2 for l in (B / "todas/sparse/0/pistas.txt").read_text().splitlines()]]
    # El color de cada punto: el de la foto que lo ve más cerca del centro.
    col, mejor = np.full((len(P), 3), 128), np.full(len(P), np.inf)
    for i in entrena:
        c = (P - T[i][:3, 3]) @ T[i][:3, :3]; z = np.where(c[:, 2] > .1, c[:, 2], 1); u = np.stack([k * c[:, 0] / z + w / 2, k * c[:, 1] / z + h / 2], 1); lejos = np.hypot(u[:, 0] - w / 2, u[:, 1] - h / 2); e = (c[:, 2] > .1) & (u >= 0).all(1) & (u[:, 0] < w) & (u[:, 1] < h) & (lejos < mejor); im = np.asarray(Image.open(B / "todas/images" / nombres[i]).convert("RGB")); col[e] = im[u[e, 1].astype(int), u[e, 0].astype(int)]; mejor[e] = lejos[e]
    pts = "".join(f"{i + 1} {p[0]} {p[1]} {p[2]} {c[0]} {c[1]} {c[2]} 1\n" for i, (p, c) in enumerate(zip(P, col))); print(f"  {len(entrena)} fotos para entrenar, {len(prueba)} apartadas, {len(P)} puntos", flush=True)
    for n, X, ks in (("colocar", T, [[k, k, w / 2, h / 2]] * len(v)), ("Polycam", G, [[fr[i][q] for q in ("fl_x", "fl_y", "cx", "cy")] for i in sel])):
        if n not in a.poses.split(","): continue
        for c, q in (("entrena", entrena), ("prueba", prueba)): (B / n / c / "images").mkdir(parents=True); [shutil.copy(B / "todas/images" / nombres[i], B / n / c / "images") for i in q]; escribe(B / n / c, nombres, X, ks, q, (w, h), pts)
        for nivel in a.niveles.split(","):
            E = B / n / f"n{nivel}"; r = subprocess.run([a.escena, str(B / n / "entrena"), str(B / n / "prueba"), str(E), f"nivel={nivel}", f"pasos={a.pasos}", f"lado={a.lado}"], capture_output=True, text=True)
            if r.returncode: print(f"  {n}, nivel {nivel}: FALLA {r.returncode} {[l for l in r.stderr.splitlines() if l.strip()][:25]}", flush=True); continue
            m = []; tira = []
            for i in prueba: y = Image.open(E / "pinta" / nombres[i].replace(".jpg", ".png")); x = Image.open(B / "todas/images" / nombres[i]).convert("RGB").resize(y.size, Image.LANCZOS); m.append(nota(x, y)); tira.append((x, y))
            m = np.array(m); C = X[entrena]; cerca = [np.linalg.norm(C[:, :3, 3] - X[i][:3, 3], axis=1) for i in prueba]; lejos = np.array([c.min() for c in cerca]); gira = np.array([np.degrees(np.arccos(np.clip((C[c.argsort()[:5], :3, 2] @ X[i][:3, 2]), -1, 1))).min() for c, i in zip(cerca, prueba)]); print(f"  {n:8s} nivel {nivel}: {r.stdout.strip()}", flush=True)
            for t, q in (("1 de cada 8", ~np.isin(prueba, hueco)), ("tramo entero", np.isin(prueba, hueco))):
                if q.any(): z = m[q]; o = np.argsort(z[:, 0])[: max(1, len(z) // 4)]; print(f"     {t:12s} {q.sum():3d} fotos, a {100 * np.median(lejos[q]):.0f} cm (máx. {100 * lejos[q].max():.0f}) y {np.median(gira[q]):.0f}° de la de entrenar más cercana: PSNR {z[:, 0].mean():.2f} (peor {z[o, 0].mean():.2f}), SSIM {z[:, 1].mean():.3f}, LPIPS {z[:, 2].mean():.3f}", flush=True)
            (E / "notas.json").write_text(json.dumps([dict(foto=int(i), hueco=bool(i in hueco), cm=100 * float(l), grados=float(g), psnr=float(x[0]), ssim=float(x[1]), lpips=float(x[2])) for i, l, g, x in zip(prueba, lejos, gira, m)])); (E / "memoria.txt").write_text(r.stderr)
            if a.muestra: Path(a.muestra).mkdir(parents=True, exist_ok=True); grupos = [("", [t for t, i in zip(tira, prueba) if i not in hueco])] + ([("_tramo", [t for t, i in zip(tira, prueba) if i in hueco])] if len(hueco) else [])
            for sufijo, tg in grupos if a.muestra else []: q = tg[:: max(1, len(tg) // 6)][:6]; c = Image.new("RGB", (len(q) * 300, 808)); [c.paste(z.resize((300, 404)), (300 * i, 404 * j)) for i, p in enumerate(q) for j, z in enumerate(p)]; c.save(Path(a.muestra) / f"{tr.replace(':', '_')}_{n}_{nivel}{sufijo}.jpg", quality=88)
