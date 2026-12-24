"""Imagen de comparación con Blender: foto original | mallas reconstruidas | mapa de error (azul 0 mm, rojo ≥ `--max` mm).
  python comparar.py <captura> --foto 3 [--max 10] [--mallas LiDAR,PromptDA]"""
import argparse
from pathlib import Path

import bpy
import numpy as np
from mathutils import Matrix
from PIL import Image

ap = argparse.ArgumentParser(); ap.add_argument("captura"); ap.add_argument("--foto", type=int, default=3); ap.add_argument("--max", type=float, default=10)
ap.add_argument("--mallas", default="LiDAR,PromptDA"); a = ap.parse_args(); D = Path(a.captura)
bpy.ops.wm.read_factory_settings(use_empty=True); sc = bpy.context.scene
cams = np.load(D / "camaras.npz"); T = cams["cam_a_mundo"][a.foto]; W, H = cams["tam"]
B = np.array([[1, 0, 0], [0, 0, -1], [0, 1, 0]], float)  # app → Blender
M = np.eye(4); M[:3, :3] = B @ T[:3, :3] @ np.diag([1, -1, -1]); M[:3, 3] = B @ T[:3, 3]
cam = bpy.data.objects.new("c", bpy.data.cameras.new("c")); sc.collection.objects.link(cam); sc.camera = cam
cam.matrix_world = Matrix(M.tolist()); cam.data.sensor_width = 36; cam.data.lens = cams["k"][0] / W * 36; cam.data.clip_start = 0.01
r = sc.render; r.engine = "CYCLES"; sc.cycles.samples = 8; sc.cycles.use_denoising = True; r.resolution_x, r.resolution_y, r.resolution_percentage = int(W), int(H), 60
sc.view_settings.view_transform = "Standard"; r.image_settings.file_format = "PNG"
sc.world = bpy.data.worlds.new("w"); sc.world.use_nodes = True; next(x for x in sc.world.node_tree.nodes if x.type == "BACKGROUND").inputs[0].default_value = (.9, .92, 1, 1)
imgs = [Image.open(D / f"foto_{a.foto:03}.png").convert("RGB").resize((int(W * .6), int(H * .6)))]
row2 = [Image.new("RGB", imgs[0].size, "white")]
size = np.ptp(np.load(D / "verdad.npz")["triangulos"].reshape(-1, 3), 0).max()
for name in a.mallas.split(","):
    z = np.load(D / f"malla_{name}.npz"); e = np.clip(z["e"] * 1000 / a.max, 0, 1)
    near = (np.abs(z["v"][:, [0, 2]]) < size).all(1); far = ~near
    heat = np.stack([np.clip(1.5 - np.abs(4 * e - 3 + c), 0, 1) for c in (0, 1, 2)], 1); heat[far | (z["v"][:, 1] < 0.012)] = 0.6
    for col, dst in ((z["c"] / 255, imgs), (heat, row2)):
        lin = np.where(col <= .04045, col / 12.92, ((col + .055) / 1.055) ** 2.4)
        me = bpy.data.meshes.new("m"); me.from_pydata((z["v"] @ B.T).tolist(), [], z["t"].tolist())
        at = me.color_attributes.new("c", "FLOAT_COLOR", "POINT"); at.data.foreach_set("color", np.c_[lin, np.ones(len(lin))].astype(np.float32).ravel())
        mat = bpy.data.materials.new("m"); mat.use_nodes = True; n = mat.node_tree.nodes; c = n.new("ShaderNodeVertexColor"); c.layer_name = "c"
        p = next(x for x in n if x.type == "BSDF_PRINCIPLED"); p.inputs["Roughness"].default_value = 1; mat.node_tree.links.new(c.outputs[0], p.inputs["Base Color"])
        me.materials.append(mat); o = bpy.data.objects.new("m", me); sc.collection.objects.link(o)
        r.filepath = str(D / "tmp.png"); bpy.ops.render.render(write_still=True); dst.append(Image.open(D / "tmp.png").convert("RGB").copy()); bpy.data.objects.remove(o)
w, h = imgs[0].size; s = Image.new("RGB", (w * len(imgs), h * 2), "white")
for j, rr in enumerate((imgs, row2)):
    for i, m in enumerate(rr): s.paste(m, (i * w, j * h))
s.save(D / "comparacion.png"); (D / "tmp.png").unlink()
