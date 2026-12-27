"""Motor B de la comparación final: PromptDA (los pesos para objetos de la app) + alinear y acabado.
  python motor_b.py <captura mb_…_deriva> … --nucleo libescaner_core.so --ejemplos <carpeta con acabado> --promptda-repo PromptDA --ckpt vits_t.ckpt --salida carpeta
El LiDAR de cada foto es la pista de la red; lo que no respalda se quita y el resto va a su escala, como en la app. Vóxel de 5 mm. Las mismas 60 fotos como mucho que los demás.
Si alinear o acabado fallan (el LiDAR no ha dejado objeto), cuenta la malla sin afinar y se dice. Deja <salida>/<captura>_B/malla.npz, para comun.py."""
import argparse, subprocess, sys, time
from pathlib import Path

AQUI = Path(__file__).resolve()
exec(compile(AQUI.with_name("prompt_malla.py").read_text().split("\nap = argparse")[0], str(AQUI.with_name("prompt_malla.py")), "exec"))
exec(compile(AQUI.with_name("acabado.py").read_text().split("\nap = argparse")[0], str(AQUI.with_name("acabado.py")), "exec"))

ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
for x in ("--nucleo", "--ejemplos", "--promptda-repo", "--ckpt", "--salida"): ap.add_argument(x, required=True)
ap.add_argument("capturas", nargs="+"); ap.add_argument("--voxel", type=float, default=0.005); ap.add_argument("--fotos", type=int, default=60)
if __name__ == "__main__":
    a = ap.parse_args(); a.objeto = True; PESO, MOTAS, PLANO = 0.5, 150, -1; L = core(a.nucleo); sys.path.insert(0, a.promptda_repo)
    L.esc_fotos_alinear.argtypes = [C.c_char_p, C.c_char_p, C.c_void_p, C.c_void_p, C.c_void_p, C.c_char_p, C.c_size_t]
    from promptda.promptda import PromptDA
    net = PromptDA("vits", a.ckpt).eval()
    for cap in a.capturas:
        D = Path(cap); S = Path(a.salida) / f"{D.name}_B"; S.mkdir(parents=True, exist_ok=True); t0 = time.time()
        k, _, _, fotos, arkit, fu = carga(D, S, L); lidar, conf = fu["LiDAR"]; usa = np.unique(np.linspace(0, len(fotos) - 1, a.fotos).round().astype(int))
        fotos, l, c, T = [fotos[i] for i in usa], [lidar[i] for i in usa], [conf[i] for i in usa], arkit[usa]
        prof = [como_la_app(L, red(L, net, f, x, q), x, q) for f, x, q in zip(fotos, l, c)]
        big = [np.asarray(Image.fromarray(np.asarray(q, np.uint8)).resize((1008, 756), 0)) for q in c]; m = S / "base.ply"; scan(L, list(zip(prof, big, fotos, T)), k, a.voxel, m); nota = "afinada"
        try:
            W = S / "app"; W.mkdir(exist_ok=True); dataset(W, fotos, k, T); (W / "sparse/0/images_arkit.txt").unlink(missing_ok=True); (W / "profundidad").mkdir(exist_ok=True)
            for i, q in enumerate(prof): (W / f"profundidad/{i:05}.bin").write_bytes(np.array(q.shape[::-1], np.uint32).tobytes() + q.tobytes())
            err = C.create_string_buffer(512); assert L.esc_fotos_alinear(str(W).encode(), str(m).encode(), None, None, None, err, 512) == 0, err.value
            o = subprocess.run([str(Path(a.ejemplos) / "acabado"), str(W), str(m), str(S / "fina.ply")], capture_output=True, text=True); assert o.returncode == 0, o.stderr[-400:]; m = S / "fina.ply"
        except AssertionError as e: nota = f"SIN afinar: {e}"
        v, t = ply(m)[:2]; np.savez(S / "malla.npz", v=v, t=t); print(f"{D.name}: {len(usa)} fotos, {len(t)} caras, {nota}, {time.time() - t0:.0f} s", flush=True)
