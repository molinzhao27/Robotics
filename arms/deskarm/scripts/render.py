"""Run with Blender in background after python -m scripts.scene. No addons required."""

import json
import math
import sys
from pathlib import Path

import bpy
from mathutils import Matrix, Vector

root = Path(__file__).resolve().parents[1]
scenes = json.loads((root / ".work/scenes.json").read_text())
args = sys.argv[sys.argv.index("--") + 1 :]
mode = args[0]
moving = mode == "transfer"
if moving:
    movie = json.loads((root / ".work/motion.json").read_text())
    scenes[mode] = movie["parts"]
if mode in ("desk", "tap"):
    keys = json.loads((root / ".work/keys.json").read_text())
    keypose = max(keys["poses"], key=lambda p: p["key"])
    scenes[mode] = json.loads((root / "sim/parts.json").read_text())
    for part in scenes[mode]:
        part["pose"] = [
            list(row) for row in Matrix(keypose["bodies"][part["body"]]) @ Matrix(part["pose"])
        ]
size = int(args[1]) if len(args) > 1 else 1500
samples = int(args[2]) if len(args) > 2 else 32
bpy.ops.wm.read_factory_settings(use_empty=True)
scene = bpy.context.scene
scene.render.engine = "CYCLES"
scene.cycles.samples = samples
scene.cycles.use_denoising = True
scene.cycles.max_bounces = 6
scene.cycles.diffuse_bounces = 3
scene.render.threads_mode = "FIXED"
scene.render.threads = 8
scene.render.resolution_x = size
scene.render.resolution_y = int(
    size * (0.75 if moving else 0.74 if mode in ("hero", "profile", "matched", "front") else 0.68)
)
scene.render.resolution_percentage = 100
scene.render.image_settings.file_format = "PNG"
scene.render.filepath = str(root / ("docs/images/" + mode + ".png"))
scene.world = bpy.data.worlds.new("Studio")
scene.world.use_nodes = True
scene.world.node_tree.nodes["Background"].inputs[0].default_value = (0.86, 0.91, 1.0, 1)
scene.world.node_tree.nodes["Background"].inputs[1].default_value = 0.21
scene.view_settings.view_transform = "AgX"
scene.view_settings.look = "AgX - Medium High Contrast"
scene.view_settings.exposure = -0.62
scale = 0.01


def vec(x):
    return Vector(x) * scale


def linear(v):
    v = v / 255
    return v / 12.92 if v < 0.04045 else ((v + 0.055) / 1.055) ** 2.4


mats = {}


def mat(c):
    if c in mats:
        return mats[c]
    m = bpy.data.materials.new(c)
    m.use_nodes = True
    n = m.node_tree.nodes["Principled BSDF"]
    n.inputs["Base Color"].default_value = (*map(linear, bytes.fromhex(c)), 1)
    n.inputs["Roughness"].default_value = 0.42
    if c in ("535860", "85898e", "43464c", "d8a246", "ef8747"):
        n.inputs["Metallic"].default_value = 0.72
        n.inputs["Roughness"].default_value = 0.30
    if c == "272a2e":
        n.inputs["Roughness"].default_value = 0.46
    mats[c] = m
    return m


def finish(o, c, edge=0.38):
    o.data.materials.append(mat(c))
    if edge:
        b = o.modifiers.new("Edge", "BEVEL")
        b.width = edge * scale
        b.segments = 3
        b.limit_method = "ANGLE"
        b.angle_limit = math.radians(29)
        b.harden_normals = True
        normal = o.modifiers.new("Normals", "WEIGHTED_NORMAL")
        normal.keep_sharp = True
    return o


def cube(pos, dims, c, edge=0.1):
    bpy.ops.mesh.primitive_cube_add(size=1, location=vec(pos))
    obj = bpy.context.object
    obj.dimensions = vec(dims)
    bpy.ops.object.transform_apply(location=False, rotation=False, scale=True)
    return finish(obj, c, edge)


def marker(x, y, r, c, width):
    bpy.ops.mesh.primitive_torus_add(
        major_radius=r * scale,
        minor_radius=width * scale,
        major_segments=128,
        minor_segments=8,
        location=vec((x, y, -0.02)),
    )
    finish(bpy.context.object, c, 0)


def add_light(name, pos, power, radius, aim):
    light = bpy.data.lights.new(name, "AREA")
    light.shape = "DISK"
    light.energy = power
    light.size = radius
    obj = bpy.data.objects.new(name, light)
    scene.collection.objects.link(obj)
    obj.location = vec(pos)
    obj.rotation_euler = (vec(aim) - obj.location).to_track_quat("-Z", "Y").to_euler()


def camera(direction, aim, width):
    cam = bpy.data.cameras.new("Assembly")
    cam.type = "ORTHO"
    cam.ortho_scale = width * scale
    obj = bpy.data.objects.new("Assembly", cam)
    scene.collection.objects.link(obj)
    scene.camera = obj
    obj.location = vec(aim) + Vector(direction).normalized() * 14
    obj.rotation_euler = (vec(aim) - obj.location).to_track_quat("-Z", "Y").to_euler()


objects = []
for p in scenes[mode]:
    bpy.ops.wm.stl_import(filepath=str(root / p["file"]), global_scale=1.0)
    ob = bpy.context.object
    ob.data.transform(Matrix.Scale(scale, 4))
    m = Matrix(p["pose"])
    m.translation *= scale
    ob.matrix_world = m
    ob.name = p["name"]
    objects.append((ob, p["body"], m))
    finish(ob, p["color"], 0.135 if p["file"].startswith("print/") and not moving else 0)
bpy.context.view_layer.update()
views = {
    "tip": ((1, -0.46, 0.28), (156, -4, 1), 91),
    "tap": ((1, -0.46, 0.37), (188, 4, 27), 155),
    "front": ((-0.38, -1, 0.32), (72, 7, 113), 636),
    "claw": ((0.72, -0.73, 0.98), (100, 0, 1), 215),
    "swap": ((0.64, -0.84, 0.55), (87, 1, 18), 309),
    "matched": ((-0.26, -1, 0.31), (65, 7, 106), 630),
    "roll": ((0.41, -1, 0.50), (70, 0, -2), 246),
    "edge": ((-0.31, -1, 0.20), (-11, 0, -3), 323),
    "saddle": ((-0.32, -1, 0.25), (-65, 0, -49), 314),
    "transfer": ((0.92, -1, 0.37), (87, 0, 124), 555),
    "desk": ((-0.38, -1, 0.46), (93, 0, 103), 616),
    "profile": ((0.18, -1, 0.18), (57, 8, 130), 696),
    "hero": ((-0.38, -1, 0.32), (72, 7, 113), 636),
    "section": ((-0.12, -1, 0.21), (0, 0, 48), 158),
    "base": ((-0.76, -1, 0.55), (0, 0, 115), 402),
    "arm": ((0.38, -0.55, 1), (64, 4, 12), 383),
    "hand": ((0.12, -0.24, 1.0), (98, 0, 0), 179),
    "check": ((0.14, -0.48, 1.0), (0, 0, 3), 138),
}
direction, aim, width = views[mode]
camera(direction, aim, width)
add_light("Key", (-235, -255, 505), 390, 3.8, aim)
add_light("Rim", (215, 310, 405), 450, 2.8, aim)
add_light("Fill", (420, -100, 130), 99, 3.8, aim)
if mode in ("tap", "desk"):
    cube((190, 0, 4.5), (100, 138, 9), "545e64", 2)
    for i, (x, y) in enumerate(keys["positions"], start=1):
        active = keys["selected"] == i
        z = 15.5 - (keypose["key"] if active else 0)
        cube((x, y, z - 4), (8, 8, 5), "353d40", 0.5)
        cube((x, y, z), (17, 17, 3), "f08753" if active else "343a41", 0.74)
if mode == "desk":
    sys.path.insert(0, str(root))
    from scripts.studio import studio

    studio(cube, finish, mat, vec, add_light, scale, scene)
elif mode in ("profile", "hero", "matched", "front", "edge", "saddle", "transfer"):
    if mode in ("edge", "hero", "profile", "transfer", "matched", "front"):
        length = 160 if mode == "edge" else 600
        depth = 122 if mode == "edge" else 450 if mode == "matched" else 290 if not moving else 400
        cube((-38 + length / 2, 0, -10), (length, depth, 20), "dedfdb", 1.25)
    if mode in ("hero", "profile", "matched", "front"):
        add_light("Front strip", (-92, -360, 123), 115, 3.8, (0, 0, 145))
    if mode in ("edge", "saddle"):
        add_light("Below", (-135, -205, -135), 86, 2.1, (-18, 0, -32))
    # A seamless matte sweep keeps the dark wrist visible even in the tall pose.
    tangent = Vector((direction[0], direction[1], 0)).normalized()
    cross = Vector((-tangent.y, tangent.x, 0))
    outline = [(1700, 0), (-640, 0)]
    for step in range(1, 33):
        a = math.pi * step / 64
        outline.append((-640 - 200 * math.sin(a), 200 - 200 * math.cos(a)))
    outline.append((-840, 1700))
    verts = [
        tuple(vec(tangent * r + cross * v + Vector((0, 0, z - 210))))
        for r, z in outline
        for v in (-1800, 1800)
    ]
    faces = [(i, i + 1, i + 3, i + 2) for i in range(0, len(verts) - 2, 2)]
    mesh = bpy.data.meshes.new("Sweep")
    mesh.from_pydata(verts, [], faces)
    mesh.update()
    for face in mesh.polygons:
        face.use_smooth = True
    backdrop = bpy.data.objects.new("Backdrop", mesh)
    scene.collection.objects.link(backdrop)
    finish(backdrop, "afb6b9", 0)
    add_light("Sweep softbox", (-32, 90, 610), 395, 6.0, (0, 430, 270))
elif mode in ("base", "section", "check", "tap"):
    cube((0, 0, -4), (4000, 4000, 8), "bcc2c5", 0)
else:
    cube((0, 0, -103), (4000, 4000, 8), "b0b8bc", 0)
if moving:
    # Use the same high-visibility practice object as the offline viewer.
    for obj, body_name, _ in objects:
        if body_name == "block":
            obj.data.materials[0] = mat("ed7542")
    folder = root / ".work/frames"
    folder.mkdir(exist_ok=True)
    scene.render.use_persistent_data = True
    scene.cycles.use_animated_seed = False
    for location in ("start", "goal"):
        x, y = movie[location]
        color = "37454e" if location == "start" else "236d68"
        marker(x, y, 25, color, 0.58)
        for sign in (-1, 1):
            cube((x + 27 * sign, y, 0), (7, 0.9, 0.07), color, 0)
            cube((x, y + 27 * sign, 0), (0.9, 7, 0.07), color, 0)
    selected = list(map(int, args[3:])) or range(len(movie["poses"]))
    for i in selected:
        for obj, body, local in objects:
            mat = Matrix(movie["poses"][i]["bodies"][body])
            mat.translation *= scale
            obj.matrix_world = mat @ local
        scene.render.filepath = str(folder / f"{i:04}.png")
        bpy.ops.render.render(write_still=True)
else:
    bpy.ops.render.render(write_still=True)
