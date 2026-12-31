"""Render the A Seam cover. Blender only.

blender -b --factory-startup -P render.py -- MESH.npz OUT_PREFIX VIEW[,VIEW] [--final] [--size WxH]
"""
import json
import sys
from math import radians

import bpy
import numpy as np
from mathutils import Matrix, Vector

args = sys.argv[sys.argv.index("--") + 1:]
npz, prefix, views = args[:3]
final = "--final" in args
size = args[args.index("--size") + 1] if "--size" in args else ("1280x1600" if final else "640x800")
W, H = map(int, size.split("x"))
d = np.load(npz)
meta, pose = json.loads(str(d["meta"])), str(d["pose"])

for o in list(bpy.data.objects):
    bpy.data.objects.remove(o)
sc = bpy.context.scene


def linear(h):
    c = [int(h[i:i + 2], 16) / 255 for i in (1, 3, 5)]
    return [x / 12.92 if x <= .04045 else ((x + .055) / 1.055) ** 2.4 for x in c] + [1]


def knit(nt, bsdf, color):
    """Fine V stitch from the UVs in mm. A closer, flatter gauge at the bends."""
    def node(kind, **kw):
        n = nt.nodes.new("ShaderNode" + kind)
        for k, v in kw.items():
            setattr(n, k, v)
        return n

    def m(op, a, b=0., c=0.):
        n = node("Math", operation=op)
        for i, x in enumerate((a, b, c)):
            if hasattr(x, "links"):
                nt.links.new(x, n.inputs[i])
            else:
                n.inputs[i].default_value = x
        return n.outputs[0]

    sep = node("SeparateXYZ")
    nt.links.new(node("UVMap", uv_map="knit").outputs[0], sep.inputs[0])
    u, v = sep.outputs[0], sep.outputs[1]
    zone = node("Attribute", attribute_name="bend").outputs["Fac"]

    def stitch(wale, course):
        tri = m("ABSOLUTE", m("SUBTRACT", m("MULTIPLY", m("FRACT", m("DIVIDE", u, wale)), 2.), 1.))
        phase = m("ADD", m("DIVIDE", v, course), m("MULTIPLY", tri, .8))
        yarn = m("MULTIPLY_ADD", m("COSINE", m("MULTIPLY", phase, 6.28318)), .5, .5)
        return m("MULTIPLY", yarn, m("SUBTRACT", 1., m("POWER", m("ABSOLUTE", m("SUBTRACT", m("MULTIPLY", tri, 2.), 1.)), 3.)))

    body, bend = stitch(1.0, .8), stitch(.7, .55)
    h = m("ADD", m("MULTIPLY", body, m("SUBTRACT", 1., zone)), m("MULTIPLY", m("MULTIPLY", bend, .7), zone))
    bump = node("Bump")
    bump.inputs["Strength"].default_value = .55
    bump.inputs["Distance"].default_value = .11
    nt.links.new(h, bump.inputs["Height"])
    nt.links.new(bump.outputs[0], bsdf.inputs["Normal"])
    shade = m("SUBTRACT", m("MULTIPLY_ADD", h, .07, .95), m("MULTIPLY", zone, .035))
    mix = node("Mix", data_type="RGBA", blend_type="MULTIPLY")
    mix.inputs[0].default_value = 1.
    mix.inputs[6].default_value = color
    nt.links.new(shade, mix.inputs[7])
    nt.links.new(mix.outputs[2], bsdf.inputs["Base Color"])
    bsdf.inputs["Sheen Weight"].default_value = .3
    bsdf.inputs["Roughness"].default_value = .88


mats = {}


def material(m):
    key = (m["color"], m["process"], m["group"])
    if key in mats:
        return mats[key]
    mat = bpy.data.materials.new("_".join(key))
    mat.use_nodes = True
    nt = mat.node_tree
    b = nt.nodes["Principled BSDF"]
    b.inputs["Base Color"].default_value = linear(m["color"])
    metal = m["group"] == "drive" or m["color"] == "#B8935A"
    b.inputs["Metallic"].default_value = 1. if metal else 0.
    b.inputs["Roughness"].default_value = .3 if metal else (.85 if m["group"] == "balanced" else .5)
    if m["process"] == "textile":
        knit(nt, b, linear(m["color"]))
    elif "nail" in m["name"]:
        b.inputs["Roughness"].default_value = .32
    elif "dots" in m["name"]:
        b.inputs["Roughness"].default_value = .45
    mats[key] = mat
    return mat


lo, hi = Vector((1e9,) * 3), Vector((-1e9,) * 3)
for i, m in enumerate(meta):
    v, f = d[f"v{i}"].astype(float), d[f"f{i}"]
    me = bpy.data.meshes.new(m["name"])
    me.from_pydata(v.tolist(), [], f.tolist())
    me.materials.append(material(m))
    if f"uv{i}" in d:
        layer = me.uv_layers.new(name="knit")
        layer.data.foreach_set("uv", d[f"uv{i}"].ravel())
        att = me.attributes.new("bend", "FLOAT", "CORNER")
        att.data.foreach_set("value", d[f"z{i}"].ravel())
    ob = bpy.data.objects.new(m["name"], me)
    sc.collection.objects.link(ob)
    # CAD faces do not share vertices. Weld, then shade smooth by angle.
    bpy.context.view_layer.objects.active = ob
    ob.select_set(True)
    bpy.ops.object.mode_set(mode="EDIT")
    bpy.ops.mesh.select_all(action="SELECT")
    bpy.ops.mesh.remove_doubles(threshold=.002)
    bpy.ops.object.mode_set(mode="OBJECT")
    bpy.ops.object.shade_smooth_by_angle(angle=radians(32))
    ob.select_set(False)
    lo = Vector(map(min, lo, v.min(0)))
    hi = Vector(map(max, hi, v.max(0)))
mid, r = (lo + hi) / 2, (hi - lo).length / 2

DIRS = {"back": (.15, -.25, 1), "tq": (-.75, -.45, .8), "tqu": (.75, -.45, .8),
        "palm": (-.12, -.15, -1), "palmtq": (-.7, -.2, -.75), "thumb": (-1, -.05, .1),
        "ulnar": (1, 0, .15), "front": (-.25, 1, .3), "wrist": (-.3, -1, .4),
        "top": (0, 0, 1), "under": (0, 0, -1), "joint": (-.75, .05, .7)}
world = bpy.data.worlds.new("w")
sc.world = world
world.use_nodes = True
world.node_tree.nodes["Background"].inputs[0].default_value = (*linear("#0D0F10")[:3], 1)
world.node_tree.nodes["Background"].inputs[1].default_value = 1.
cam = bpy.data.objects.new("cam", bpy.data.cameras.new("cam"))
sc.collection.objects.link(cam)
sc.camera = cam
cam.data.lens = 85
cam.data.clip_end = 1e5
lights = []
for name, energy, sz in (("key", 1.25, 1.1), ("rim", .9, .5), ("fill", .13, 2.5)):
    L = bpy.data.lights.new(name, "AREA")
    L.size = sz * r
    L.energy = energy * r * r * 52
    o = bpy.data.objects.new(name, L)
    sc.collection.objects.link(o)
    if name == "rim":
        L.color = (.86, .93, 1.)
    lights.append(o)
sc.render.engine = "CYCLES" if final else "BLENDER_EEVEE"
if final:
    pr = bpy.context.preferences.addons["cycles"].preferences
    for kind in ("OPTIX", "CUDA", "METAL"):
        try:
            pr.compute_device_type = kind
        except TypeError:
            continue
        pr.get_devices()
        for x in pr.devices:
            x.use = x.type == kind
        sc.cycles.device = "GPU"
        break
    sc.cycles.samples = 64
    sc.cycles.use_denoising = True
else:
    sc.eevee.taa_render_samples = 24
    sc.eevee.use_raytracing = True
sc.render.resolution_x, sc.render.resolution_y = W, H
sc.view_settings.view_transform = "Standard"


def look(o, target, up=Vector((0, 1, 0))):
    z = (o.location - target).normalized()
    x = up.cross(z).normalized()
    o.matrix_world = Matrix.Translation(o.location) @ Matrix((x, z.cross(x), z)).transposed().to_4x4()


zoom = float(args[args.index("--zoom") + 1]) if "--zoom" in args else 1.
if "--at" in args:
    mid = Vector(map(float, args[args.index("--at") + 1].split(",")))
for view in views.split(","):
    v = Vector(DIRS[view]).normalized()
    up = Vector((0, 0, 1)) if view in ("front", "wrist") else Vector((0, 1, 0))
    cam.location = mid + v * r * 5.4 / zoom
    look(cam, mid, up)
    x = cam.matrix_world.to_3x3() @ Vector((1, 0, 0))
    y = cam.matrix_world.to_3x3() @ Vector((0, 1, 0))
    side = -1 if x.x < 0 else 1             # key from the thumb side
    for o, (a, b, c) in zip(lights, ((-2.1 * side, 1.1, .75), (1.7 * side, .7, -1.3), (1.0 * side, -.8, 2.4))):
        o.location = mid + r * (a * x + b * y + c * v)
        look(o, mid, up)
    sc.render.filepath = f"{prefix}_{pose}_{view}.png"
    bpy.ops.render.render(write_still=True)
