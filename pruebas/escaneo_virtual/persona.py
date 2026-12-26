"""«Foto 3D» de una persona de pie, simulada con Blender: un arco corto con el iPhone en vertical mientras ella respira y balancea los brazos.
  python persona.py <CesiumMan.glb> <salida> [--mueve 1] [--fotos 40] [--distancia 1.8]
El maniquí, de Khronos glTF-Sample-Assets (CC BY 4.0). Escribe lo mismo que renderizar.py, con las fotos tumbadas como salen del sensor, más masks/NNNNN.png (la figura,
exacta) y verdad.npz con la postura de la foto central. --mueve: 1 = brazos ±3 cm en la mano, tronco ±1 cm y algo de giro, en ciclos de 3 a 5 s de un recorrido de 8 s."""
import argparse, math
from pathlib import Path

import bpy
import numpy as np
from mathutils import Euler, Matrix, Vector

ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter); ap.add_argument("modelo"); ap.add_argument("salida"); ap.add_argument("--mueve", type=float, default=0); ap.add_argument("--fotos", type=int, default=40); ap.add_argument("--distancia", type=float, default=1.8); ap.add_argument("--muestras", type=int, default=6)
a = ap.parse_args(); out = Path(a.salida); (out / "masks").mkdir(parents=True, exist_ok=True); W, H, F = 1008, 756, 761.0
bpy.ops.wm.read_factory_settings(use_empty=True); sc = bpy.context.scene
_s = Path(__file__).with_name("renderizar.py").read_text(); exec(_s[_s.index("def material("):_s.index('if a.modelo == "pieza"')])
Y = lambda v: np.stack([v[..., 0], v[..., 2], -v[..., 1]], -1)

bpy.ops.import_scene.gltf(filepath=a.modelo); arm = bpy.data.objects["Armature"]; man = next(o for o in bpy.data.objects if o.type == "MESH" and len(o.data.vertices) > 1000)
for o in [o for o in bpy.data.objects if o.type == "MESH" and o != man]: bpy.data.objects.remove(o)
sc.frame_set(12); base = {b.name: b.matrix_basis.copy() for b in arm.pose.bones}  # a mitad de un paso: los pies casi juntos
arm.animation_data_clear(); raiz = bpy.data.objects.new("raiz", None); sc.collection.objects.link(raiz); bpy.context.view_layer.update()
for o in list(bpy.data.objects):
    if o.parent is None and o != raiz: o.parent = raiz


def tris():
    dg = bpy.context.evaluated_depsgraph_get(); e = man.evaluated_get(dg); m = e.to_mesh(); m.calc_loop_triangles(); v = np.array([(man.matrix_world @ x.co)[:] for x in m.vertices]); t = v[np.array([t.vertices[:] for t in m.loop_triangles])]; e.to_mesh_clear(); return t


def postura(t):
    """t en segundos. Los pies no se mueven: todo cuelga del tronco."""
    g = math.radians(3.0) * a.mueve; onda = lambda ciclo, fase: math.sin(2 * math.pi * t / ciclo + fase)
    for b in arm.pose.bones:
        m, r = base[b.name].copy(), (0, 0, 0)
        if b.name in ("Skeleton_arm_joint_L__4_", "Skeleton_arm_joint_R"): f = 0.0 if "L" in b.name else 1.3; r = (g * onda(3.1, f), 0.6 * g * onda(4.3, f), g * onda(3.7, 2 * f))
        elif b.name == "Skeleton_torso_joint_2": r = (0.35 * g * onda(4.0, 0.4), 0, 0.35 * g * onda(5.0, 0))
        elif b.name == "Skeleton_neck_joint_1": r = (0.6 * g * onda(4.7, 1), 0.6 * g * onda(3.9, 2), 0)
        b.matrix_basis = m @ Euler(r).to_matrix().to_4x4()
    bpy.context.view_layer.update()


T0 = 4.0; postura(T0); t = tris(); raiz.scale = (1.75 / np.ptp(t.reshape(-1, 3)[:, 2]),) * 3; bpy.context.view_layer.update(); t = tris().reshape(-1, 3); raiz.location -= Vector(((t[:, 0].min() + t[:, 0].max()) / 2, (t[:, 1].min() + t[:, 1].max()) / 2, t[:, 2].min())); bpy.context.view_layer.update()
verdad = tris(); np.savez(out / "verdad.npz", triangulos=Y(verdad).astype(np.float32)); v = verdad.reshape(-1, 3); print("tamaño (m)", np.ptp(v, axis=0).round(2))
q = []; [(postura(x), q.append(np.linalg.norm(tris() - verdad, axis=-1).max(1))) for x in np.linspace(0, 8, 9)]; q = 1000 * np.array(q); print(f"se mueve respecto a la foto central: mediana {np.median(q):.0f} mm, p95 {np.percentile(q, 95):.0f}, máximo {q.max():.0f}"); postura(T0)

bpy.ops.mesh.primitive_plane_add(size=6); bpy.context.object.data.materials.append(material("suelo", (0.45, 0.33, 0.22), (0.72, 0.62, 0.48), 6)); wall = material("pared", (0.62, 0.66, 0.62), (0.72, 0.74, 0.70), 2, 0.9)
for x, y in ((0, 2), (2.6, 0), (-2.6, 0)): bpy.ops.mesh.primitive_plane_add(size=6, location=(x, y, 2), rotation=(0, math.pi / 2, 0) if x else (math.pi / 2, 0, 0)); bpy.context.object.data.materials.append(wall)
for loc, dim in (((0.62, 0.25, 0.4), (0.45, 0.5, 0.8)), ((-1.3, 1.5, 0.9), (1.0, 0.5, 1.8))): bpy.ops.mesh.primitive_cube_add(size=1, location=loc); o = bpy.context.object; o.scale = dim; o.data.materials.append(material("mueble", (0.35, 0.22, 0.13), (0.5, 0.33, 0.2), 9))  # el primero, pegado a la persona
sc.world = bpy.data.worlds.new("w"); sc.world.use_nodes = True; bg = next(x for x in sc.world.node_tree.nodes if x.type == "BACKGROUND"); bg.inputs[0].default_value = (0.75, 0.85, 1, 1); bg.inputs[1].default_value = 0.7
for loc, e in (((1.4, -2.4, 3), 90), ((-1.5, -1.0, 3), 60)): bpy.ops.object.light_add(type="AREA", location=loc); o = bpy.context.object; o.data.energy = e; o.data.size = 1.5; o.rotation_euler = (-Vector(loc) + Vector((0, 0, 1))).to_track_quat("-Z", "Y").to_euler()
cam = bpy.data.objects.new("cam", bpy.data.cameras.new("cam")); sc.collection.objects.link(cam); sc.camera = cam; cam.data.sensor_width = 36; cam.data.lens = F / W * 36; cam.data.clip_start = 0.01
r = sc.render; r.engine = "CYCLES"; r.resolution_x, r.resolution_y, r.resolution_percentage = W, H, 100; sc.cycles.device = "CPU"; r.threads_mode = "AUTO"; sc.view_settings.view_transform = "Standard"
pm = bpy.data.materials.new("prof"); pm.use_nodes = True; n, l = pm.node_tree.nodes, pm.node_tree.links; n.clear(); c, e, o = n.new("ShaderNodeCameraData"), n.new("ShaderNodeEmission"), n.new("ShaderNodeOutputMaterial"); l.new(c.outputs["View Z Depth"], e.inputs["Strength"]); l.new(e.outputs[0], o.inputs[0])


def prof():
    sc.view_layers[0].material_override = pm; sc.cycles.samples = 1; sc.cycles.use_denoising = False; r.film_transparent = True; r.filter_size = 0.01; r.image_settings.file_format = "OPEN_EXR"; r.image_settings.color_mode = "RGB"; r.image_settings.color_depth = "32"; r.filepath = str(out / "p.exr"); bpy.ops.render.render(write_still=True)
    im = bpy.data.images.load(str(out / "p.exr")); px = np.empty(W * H * im.channels, np.float32); im.pixels.foreach_get(px); bpy.data.images.remove(im); return px.reshape(H, W, -1)[::-1, :, 0].copy()


rng, poses = np.random.default_rng(1), []; frente = -math.pi / 2; from PIL import Image
for i in range(a.fotos):
    x = i / (a.fotos - 1); postura(8 * x)  # de un lado al otro, y arriba y abajo a la vez: el arco en cruz que pide la app
    th = frente + math.radians(35) * math.sin(math.pi * (x - 0.5)) + rng.normal(0, 0.01); z = 1.15 + 0.2 * math.sin(4 * math.pi * x) + rng.normal(0, 0.01); d = a.distancia + rng.normal(0, 0.02); eye = Vector((d * math.cos(th), d * math.sin(th), z)); look = Vector((*rng.normal(0, 0.015, 2), 0.92))
    M = ((look - eye).to_track_quat("-Z", "Y").to_matrix() @ Matrix.Rotation(math.pi / 2, 3, "Z")).to_4x4(); M.translation = eye; cam.matrix_world = M; bpy.context.view_layer.update(); M = np.array(cam.matrix_world); P = np.eye(4); P[:3, :3] = np.stack([Y(M[:3, 0]), -Y(M[:3, 1]), -Y(M[:3, 2])], 1); P[:3, 3] = Y(M[:3, 3]); poses.append(P)
    r.image_settings.file_format = "PNG"; r.image_settings.color_mode = "RGB"; r.image_settings.color_depth = "8"; sc.view_layers[0].material_override = None; sc.cycles.samples = a.muestras; sc.cycles.use_denoising = True; r.film_transparent = False; r.filter_size = 1.5; r.filepath = str(out / f"foto_{i:03}.png"); bpy.ops.render.render(write_still=True)
    p = prof(); np.save(out / f"prof_{i:03}.npy", p); man.hide_render = True; q = prof(); man.hide_render = False; Image.fromarray(((np.abs(p - q) > 1e-4) * 255).astype(np.uint8)).save(out / f"masks/{i:05}.png")
np.savez(out / "camaras.npz", cam_a_mundo=np.array(poses), k=np.array([F, F, W / 2, H / 2]), tam=[W, H]); (out / "p.exr").unlink()
