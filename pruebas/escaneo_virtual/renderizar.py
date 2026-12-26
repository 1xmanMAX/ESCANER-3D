"""«Hace las fotos» de un modelo 3D con Blender, como un iPhone que lo rodea.
  python renderizar.py <modelo.gltf | pieza | balde | escritorio> <salida> --distancia 1.3 [--fotos 48]   (pip install bpy, Python 3.13)
Escribe foto_NNN.png, prof_NNN.npy (metros, exacta), camaras.npz y verdad.npz (malla original; y vertical, en metros)."""
import argparse
import math
from pathlib import Path

import bpy
import numpy as np
from mathutils import Vector

ap = argparse.ArgumentParser(description=__doc__)
ap.add_argument("modelo"); ap.add_argument("salida"); ap.add_argument("--distancia", type=float, required=True)
ap.add_argument("--habitacion", action="store_true", help="cuatro paredes a 2 m, en vez de cielo abierto")
ap.add_argument("--fotos", type=int, default=48); ap.add_argument("--muestras", type=int, default=12)
ap.add_argument("--alto", type=float, help="escalar el modelo a esta altura (m)"); ap.add_argument("--solo", help="solo la pieza con este nombre")
ap.add_argument("--opaco", action="store_true", help="quitar la transparencia")
ap.add_argument("--escala", type=float, default=1, help="fotos más grandes: 2 = 2016×1512, 4 = 12 MP como el iPhone")
ap.add_argument("--recorte", type=float, default=0, help="calcular solo el objeto y este margen (parte del ancho de la foto); lo demás, negro. Para 12 MP")
a = ap.parse_args()
out = Path(a.salida); out.mkdir(parents=True, exist_ok=True)
W, H, F = round(1008 * a.escala), round(756 * a.escala), 761.0 * a.escala  # cámara principal del iPhone, a la resolución que usa la app con PromptDA

bpy.ops.wm.read_factory_settings(use_empty=True)
sc = bpy.context.scene


def material(name, a_, b_, scale, rough=0.6):
    """Color irregular, para que las fotos tengan textura."""
    m = bpy.data.materials.new(name); m.use_nodes = True
    n, l = m.node_tree.nodes, m.node_tree.links
    bsdf = next(x for x in n if x.type == "BSDF_PRINCIPLED"); bsdf.inputs["Roughness"].default_value = rough
    noise, ramp, co = n.new("ShaderNodeTexNoise"), n.new("ShaderNodeValToRGB"), n.new("ShaderNodeTexCoord")
    noise.inputs["Scale"].default_value = scale; noise.inputs["Detail"].default_value = 8
    ramp.color_ramp.elements[0].color, ramp.color_ramp.elements[1].color = (*a_, 1), (*b_, 1)
    ramp.color_ramp.elements[0].position, ramp.color_ramp.elements[1].position = 0.35, 0.65
    l.new(co.outputs["Object"], noise.inputs["Vector"]); l.new(noise.outputs[0], ramp.inputs[0]); l.new(ramp.outputs[0], bsdf.inputs["Base Color"])
    return m


if a.modelo == "pieza":
    # Escalera de 30×20 cm con peldaños de 10, 7.5 y 5 cm; un cilindro de Ø6×8 cm encima y una muesca de 4 cm.
    parts = []
    for x, h in ((-0.10, 0.10), (0.0, 0.075), (0.10, 0.05)):
        bpy.ops.mesh.primitive_cube_add(size=1, location=(x, 0, h / 2)); o = bpy.context.object
        o.scale = (0.1, 0.2, h); parts.append(o)
    bpy.ops.mesh.primitive_cylinder_add(vertices=96, radius=0.03, depth=0.08, location=(-0.10, 0, 0.14)); parts.append(bpy.context.object)
    bpy.ops.mesh.primitive_cube_add(size=1, location=(0.13, 0, 0.05)); cut = bpy.context.object; cut.scale = (0.04 * 2, 0.04, 0.2)
    bpy.context.view_layer.update()
    mod = parts[2].modifiers.new("muesca", "BOOLEAN"); mod.operation = "DIFFERENCE"; mod.object = cut; mod.solver = "EXACT"
    cut.hide_render = True; cut.hide_set(True)
    mats = [material(f"m{i}", c, tuple(0.6 * v for v in c), 25) for i, c in enumerate([(0.8, 0.25, 0.1), (0.15, 0.45, 0.75), (0.8, 0.7, 0.2), (0.2, 0.6, 0.3)])]
    for o, m in zip(parts, mats): o.data.materials.append(m)
elif a.modelo == "balde":
    # Balde liso y claro: Ø30 cm arriba, Ø22 abajo, 28 de alto, pared de 4 mm, borde y asa. Curvo y sin textura.
    prof = [(0.0, 0.0), (0.11, 0.0), (0.15, 0.28), (0.158, 0.28), (0.158, 0.27), (0.1535, 0.27), (0.1535, 0.28), (0.146, 0.28), (0.106, 0.004), (0.0, 0.004)]
    n = 160
    vs = [(r * math.cos(2 * math.pi * j / n), r * math.sin(2 * math.pi * j / n), z) for r, z in prof for j in range(n)]
    fs = [(i * n + j, i * n + (j + 1) % n, (i + 1) * n + (j + 1) % n, (i + 1) * n + j) for i in range(len(prof) - 1) for j in range(n)]
    me = bpy.data.meshes.new("balde"); me.from_pydata(vs, [], fs); body = bpy.data.objects.new("balde", me); sc.collection.objects.link(body)
    bpy.ops.mesh.primitive_torus_add(major_radius=0.155, minor_radius=0.004, location=(0, 0, 0.275), rotation=(math.radians(25), 0, 0)); handle = bpy.context.object
    parts = [body, handle]; white = bpy.data.materials.new("blanco"); white.use_nodes = True
    q = next(x for x in white.node_tree.nodes if x.type == "BSDF_PRINCIPLED"); q.inputs["Base Color"].default_value = (0.85, 0.86, 0.88, 1); q.inputs["Roughness"].default_value = 0.35
    for o in parts: o.data.materials.append(white)
elif a.modelo == "escritorio":
    # Lo que falla en un escaneo real: pantallas encendidas y con brillo (portátil y monitor), una tableta de 6,5 mm, cables de 4 y 6 mm,
    # un ratón y un estuche curvo. La mesa es el suelo de la escena.
    parts, pantallas = [], []

    def liso(nombre, color, rough):
        m = bpy.data.materials.new(nombre); m.use_nodes = True; q = next(x for x in m.node_tree.nodes if x.type == "BSDF_PRINCIPLED")
        q.inputs["Base Color"].default_value = (*color, 1); q.inputs["Roughness"].default_value = rough; return m

    def encendida(nombre, semilla):
        """Fondo de pantalla: colores vivos que dan luz, bajo un cristal con reflejos."""
        m = material(nombre, (0.02, 0.05, 0.35), (0.9, 0.25, 0.1), 5 + semilla, 0.06); n, l = m.node_tree.nodes, m.node_tree.links
        q = next(x for x in n if x.type == "BSDF_PRINCIPLED"); c = q.inputs["Base Color"].links[0].from_socket
        l.new(c, q.inputs["Emission Color"]); q.inputs["Emission Strength"].default_value = 0.8; return m

    def caja(dim, mat, donde, giro=(0, 0, 0), padre=None):
        bpy.ops.mesh.primitive_cube_add(size=1); o = bpy.context.object; o.scale = dim; bpy.ops.object.transform_apply(location=False, rotation=False, scale=True)
        b = o.modifiers.new("canto", "BEVEL"); b.width = min(0.002, min(dim) / 4); b.segments = 2
        o.data.materials.append(mat); o.location, o.rotation_euler = donde, giro
        if padre: o.parent = padre
        parts.append(o); return o

    gris, negro, blanco = liso("aluminio", (0.55, 0.56, 0.58), 0.35), liso("negro", (0.03, 0.03, 0.035), 0.4), liso("blanco", (0.85, 0.85, 0.85), 0.4)
    def pantalla(ancho, alto, grueso, donde, giro, semilla, mat):
        marco = caja((ancho, grueso, alto), mat, donde, giro); bpy.context.view_layer.update()
        o = caja((ancho - 0.012, 0.0006, alto - 0.012), encendida(f"pantalla{semilla}", semilla), (0, 0, 0)); o.modifiers.clear()
        o.matrix_world = marco.matrix_world @ o.matrix_world; bpy.context.view_layer.update(); o.location = marco.matrix_world @ Vector((0, -grueso / 2, 0)); bpy.context.view_layer.update()
        pantallas.append([list(o.matrix_world @ Vector(v)) for v in ((0, 0, 0), ((ancho - 0.012) / 2, 0, 0), (0, 0, (alto - 0.012) / 2))])

    # Portátil abierto 110°.
    caja((0.32, 0.22, 0.016), gris, (-0.18, -0.05, 0.008))
    for f in range(5):
        for c in range(13): caja((0.019, 0.017, 0.0015), negro, (-0.18 + (c - 6) * 0.0225, 0.03 - f * 0.021, 0.0167))
    g = math.radians(20); pantalla(0.32, 0.21, 0.006, (-0.18, 0.062 + 0.105 * math.sin(g), 0.016 + 0.105 * math.cos(g)), (-g, 0, 0), 0, gris)
    # Monitor con pie.
    pantalla(0.52, 0.31, 0.02, (0.22, 0.27, 0.27), (0, 0, math.radians(-12)), 1, negro)
    caja((0.05, 0.02, 0.2), negro, (0.223, 0.295, 0.11), (0, 0, math.radians(-12))); caja((0.22, 0.16, 0.012), negro, (0.22, 0.28, 0.006), (0, 0, math.radians(-12)))
    # Tableta apagada, tumbada.
    caja((0.25, 0.17, 0.0065), negro, (0.2, -0.12, 0.00325), (0, 0, math.radians(15))); t_ = liso("cristal", (0.02, 0.02, 0.025), 0.05)
    o = caja((0.235, 0.157, 0.0004), t_, (0.2, -0.12, 0.0067), (0, 0, math.radians(15))); o.modifiers.clear(); bpy.context.view_layer.update()
    pantallas.append([list(o.matrix_world @ Vector(v)) for v in ((0, 0, 0), (0.1175, 0, 0), (0, 0.0785, 0))])
    # Cables: uno blanco de 4 mm y otro negro de 6.
    for mat, rad, pts in ((blanco, 0.002, [(-0.02, -0.02), (0.04, 0.05), (0.0, 0.12), (0.06, 0.18), (0.16, 0.12), (0.34, 0.05)]), (negro, 0.003, [(-0.34, -0.02), (-0.42, -0.1), (-0.36, -0.2), (-0.2, -0.24), (-0.05, -0.2), (0.02, -0.26)])):
        cu = bpy.data.curves.new("cable", "CURVE"); cu.dimensions = "3D"; cu.bevel_depth = rad; cu.bevel_resolution = 4; sp = cu.splines.new("NURBS"); sp.points.add(len(pts) - 1); sp.use_endpoint_u = True; sp.order_u = 4
        for q, (x, y) in zip(sp.points, pts): q.co = (x, y, rad, 1)
        o = bpy.data.objects.new("cable", cu); sc.collection.objects.link(o); o.data.materials.append(mat); parts.append(o)
    # Ratón y estuche.
    for dim, donde, mat in (((0.032, 0.055, 0.018), (0.42, -0.12, 0.018), blanco), ((0.11, 0.04, 0.032), (-0.1, -0.31, 0.032), material("estuche", (0.1, 0.35, 0.5), (0.8, 0.5, 0.15), 30))):
        bpy.ops.mesh.primitive_uv_sphere_add(segments=64, ring_count=32); o = bpy.context.object; o.scale = dim; o.location = donde; o.data.materials.append(mat); parts.append(o)
else:
    before = set(bpy.data.objects); bpy.ops.import_scene.gltf(filepath=a.modelo)
    new = set(bpy.data.objects) - before
    for o in [o for o in new if a.solo and o.type == "MESH" and o.name != a.solo]: new.discard(o); bpy.data.objects.remove(o)
    parts = [o for o in new if o.type == "MESH"]
    for m in {m for o in parts for m in o.data.materials if a.opaco and m}:
        for b in (x for x in m.node_tree.nodes if x.type == "BSDF_PRINCIPLED"):
            for k in ("Transmission Weight", "Alpha"):
                for l in list(b.inputs[k].links): m.node_tree.links.remove(l)
                b.inputs[k].default_value = 0.0 if k.startswith("T") else 1.0
    # Todo colgado de un vacío: se mueve y se escala de una vez, tenga la jerarquía que tenga.
    root = bpy.data.objects.new("raiz", None); sc.collection.objects.link(root); bpy.context.view_layer.update()
    for o in new:
        if o.parent is None: o.parent = root
bpy.context.view_layer.update()


def triangles():
    dg, tris = bpy.context.evaluated_depsgraph_get(), []
    for o in parts:
        e = o.evaluated_get(dg); m = e.to_mesh(); m.calc_loop_triangles()
        v = np.array([(o.matrix_world @ x.co)[:] for x in m.vertices])
        tris.append(v[np.array([t.vertices[:] for t in m.loop_triangles])]); e.to_mesh_clear()
    return np.concatenate(tris)


if a.alto:
    z = triangles().reshape(-1, 3)[:, 2]; root.scale = (a.alto / np.ptp(z),) * 3; bpy.context.view_layer.update()
t = triangles(); lo, hi = t.reshape(-1, 3).min(0), t.reshape(-1, 3).max(0)
# En el escritorio, z = 0 ya es la mesa: el ratón se hunde en ella a propósito, y con -lo[2] todo lo demás quedaría en el aire.
shift = Vector((-(lo[0] + hi[0]) / 2, -(lo[1] + hi[1]) / 2, 0 if a.modelo == "escritorio" else -lo[2]))
for o in {(o if o.parent is None else next(p for p in [o.parent] if p)) for o in parts}: o.location += shift
bpy.context.view_layer.update()
t = triangles(); size = t.reshape(-1, 3).max(0) - t.reshape(-1, 3).min(0)
Y = lambda v: np.stack([v[..., 0], v[..., 2], -v[..., 1]], -1)  # Blender (z vertical) → app (y vertical)
if a.modelo == "escritorio":  # centro y dos medios lados de cada cristal: ahí el LiDAR mide mal (ajuste.py)
    p = np.array(pantallas); p[:, 1:] -= p[:, :1]; p[:, 0] += np.array(shift); np.save(out / "pantallas.npy", Y(p).astype(np.float32))
np.savez(out / "verdad.npz", triangulos=Y(t).astype(np.float32))
print("tamaño (m):", size.round(4), "triángulos:", len(t))

bpy.ops.mesh.primitive_plane_add(size=max(3.0, size.max() * 3)); floor = bpy.context.object
floor.data.materials.append(material("suelo", (0.45, 0.33, 0.22), (0.72, 0.62, 0.48), 6))
if a.habitacion:
    wall = material("pared", (0.62, 0.66, 0.62), (0.72, 0.74, 0.70), 2, 0.9)
    floor.scale *= 4 / floor.dimensions.x
    for x, y in ((2, 0), (-2, 0), (0, 2), (0, -2)):
        bpy.ops.mesh.primitive_plane_add(size=4, location=(x, y, 2), rotation=(0, math.pi / 2, 0) if x else (math.pi / 2, 0, 0)); bpy.context.object.data.materials.append(wall)
    # Un par de muebles pegados a la pared, para que no sea una caja vacía.
    for loc, dim in (((1.6, 1.2, 0.4), (0.7, 1.2, 0.8)), ((-1.2, 1.7, 0.9), (1.0, 0.5, 1.8))):
        bpy.ops.mesh.primitive_cube_add(size=1, location=loc); bpy.context.object.scale = dim
        bpy.context.object.data.materials.append(material("mueble", (0.35, 0.22, 0.13), (0.5, 0.33, 0.2), 9))
sc.world = bpy.data.worlds.new("w"); sc.world.use_nodes = True
bg = next(x for x in sc.world.node_tree.nodes if x.type == "BACKGROUND"); bg.inputs[0].default_value = (0.75, 0.85, 1, 1); bg.inputs[1].default_value = 0.7
for loc, e in (((1.4, -1.4, 3), 60), ((-1.5, 0.8, 3), 40)):
    bpy.ops.object.light_add(type="AREA", location=loc); q = bpy.context.object; q.data.energy = e; q.data.size = 1.5
    q.rotation_euler = (-Vector(loc)).to_track_quat("-Z", "Y").to_euler()

cam = bpy.data.objects.new("cam", bpy.data.cameras.new("cam")); sc.collection.objects.link(cam); sc.camera = cam
cam.data.sensor_width = 36; cam.data.lens = F / W * 36; cam.data.clip_start = 0.01
r = sc.render; r.engine = "CYCLES"; r.resolution_x, r.resolution_y, r.resolution_percentage = W, H, 100
sc.cycles.device = "CPU"; r.threads_mode = "AUTO"; sc.view_settings.view_transform = "Standard"; r.use_persistent_data = True
depth_mat = bpy.data.materials.new("prof"); depth_mat.use_nodes = True; n, l = depth_mat.node_tree.nodes, depth_mat.node_tree.links; n.clear()
c, e, o = n.new("ShaderNodeCameraData"), n.new("ShaderNodeEmission"), n.new("ShaderNodeOutputMaterial")
l.new(c.outputs["View Z Depth"], e.inputs["Strength"]); l.new(e.outputs[0], o.inputs[0])

poses, rng = [], np.random.default_rng(1)
rings = [(0.35, 0.40), (0.75, 0.35), (1.1, 0.25)]  # altura del ángulo (rad) y parte de las fotos
i = 0
for ang, part in rings:
    count = round(a.fotos * part)
    for j in range(count):
        th = 2 * math.pi * (j + rng.uniform(-0.2, 0.2)) / count; d = a.distancia * rng.uniform(0.92, 1.08); el = ang + rng.uniform(-0.05, 0.05)
        eye = Vector((d * math.cos(el) * math.cos(th), d * math.cos(el) * math.sin(th), size[2] / 2 + d * math.sin(el)))
        look = Vector((*(rng.uniform(-0.05, 0.05, 2) * a.distancia), size[2] * rng.uniform(0.4, 0.6)))
        cam.location = eye; cam.rotation_euler = (look - eye).to_track_quat("-Z", "Y").to_euler(); bpy.context.view_layer.update()
        M = np.array(cam.matrix_world); T = np.eye(4)
        T[:3, :3] = np.stack([Y(M[:3, 0]), -Y(M[:3, 1]), -Y(M[:3, 2])], 1); T[:3, 3] = Y(M[:3, 3])
        poses.append(T)
        if a.recorte:
            from bpy_extras.object_utils import world_to_camera_view
            q = t.reshape(-1, 3); l0, l1 = q.min(0), q.max(0); q = [world_to_camera_view(sc, cam, Vector((x, y, z))) for x in (l0[0], l1[0]) for y in (l0[1], l1[1]) for z in (l0[2], l1[2])]
            m = a.recorte; r.use_border = True; r.use_crop_to_border = False
            r.border_min_x, r.border_max_x = max(min(p.x for p in q) - m, 0), min(max(p.x for p in q) + m, 1); r.border_min_y, r.border_max_y = max(min(p.y for p in q) - m * W / H, 0), min(max(p.y for p in q) + m * W / H, 1)
        r.image_settings.file_format = "PNG"; r.image_settings.color_mode = "RGB"; sc.view_layers[0].material_override = None
        sc.cycles.samples = a.muestras; sc.cycles.use_denoising = True; r.film_transparent = False; r.filter_size = 1.5
        r.filepath = str(out / f"foto_{i:03}.png"); bpy.ops.render.render(write_still=True)
        sc.view_layers[0].material_override = depth_mat; sc.cycles.samples = 1; sc.cycles.use_denoising = False; r.film_transparent = True; r.filter_size = 0.01
        r.image_settings.file_format = "OPEN_EXR"; r.image_settings.color_mode = "RGB"; r.image_settings.color_depth = "32"
        r.filepath = str(out / "p.exr"); bpy.ops.render.render(write_still=True)
        im = bpy.data.images.load(str(out / "p.exr")); px = np.empty(W * H * im.channels, np.float32); im.pixels.foreach_get(px); bpy.data.images.remove(im)
        np.save(out / f"prof_{i:03}.npy", px.reshape(H, W, -1)[::-1, :, 0])
        i += 1
np.savez(out / "camaras.npz", cam_a_mundo=np.array(poses), k=np.array([F, F, W / 2, H / 2]), tam=[W, H])
(out / "p.exr").unlink(); print("fotos:", i)
