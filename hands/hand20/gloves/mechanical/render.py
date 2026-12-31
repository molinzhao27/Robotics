"""Inspection renders of the Plate cover on the posed mechanism.

Two stages, one file:
  python render.py mesh OUT [--pose rest] [--variant mechanical] [--modules a,b]
  Blender -b --factory-startup -P render.py -- shots OUT [view ...]
The first stage needs CadQuery, the second needs Blender only.
"""
import json
import sys
from pathlib import Path

VIEWS = {  # name: (camera direction, target, ortho width) in wrist mm
    "back34": ((-.55, -.75, 1.0), (-8, 88, -8), 235),
    "back": ((0, -.02, 1), (-12, 88, 0), 235),
    "palm": ((0, -.02, -1), (-12, 88, 0), 235),
    "palm34": ((.55, -.55, -1.0), (-8, 88, -12), 235),
    "thumb": ((-1, -.05, .18), (-8, 88, -12), 235),
    "little": ((1, -.05, .25), (-8, 88, -12), 235),
    "knuckle": ((-.75, .15, .75), (-24, 128, 0), 92),
    "finger": ((-.8, .05, .35), (-26, 150, -8), 100),
    "under": ((.35, .55, -1), (-6, 138, -8), 105),
    "cuff": ((-.35, -.8, .7), (0, 28, 4), 120),
    "tips": ((-.2, .9, .5), (-10, 170, -15), 110),
}


def mesh(argv):
    import argparse
    import numpy as np
    p = argparse.ArgumentParser()
    p.add_argument("out", type=Path)
    p.add_argument("--pose", default="rest")
    p.add_argument("--variant", default="mechanical")
    p.add_argument("--modules")
    p.add_argument("--links", help="comma separated link prefixes to keep")
    a = p.parse_args(argv)
    sys.path.insert(0, str(Path.cwd()))
    from handcad.skeleton import delta
    from meshes import load
    items, errors = load(a.out.parent / "mesh-cache", a.variant, a.modules.split(",") if a.modules else None)
    a.out.mkdir(parents=True, exist_ok=True)
    D, listing = delta(a.pose), []
    for info, v, f in items:
        if a.links and not info["link"].startswith(tuple(a.links.split(","))):
            continue
        T = D[info["link"]]
        np.savez(a.out / f"{info['name']}.npz", v=np.array(v) @ T[:3, :3].T + T[:3, 3], f=np.array(f))
        listing.append(info)
    (a.out / "parts.json").write_text(json.dumps(listing))
    print(len(listing), "meshes;", errors or "all modules present")
    if any(e.startswith("mechanical") for e in errors):
        sys.exit(1)


def shots(argv):
    import bpy
    import numpy as np
    from mathutils import Vector
    out = Path(argv[0])
    views = argv[1:] or list(VIEWS)
    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene = bpy.context.scene
    mats = {}

    def material(part):
        key = (part["color"].lower(), part["group"] in ("mechanical", "drive"))
        if key in mats:
            return mats[key]
        rgb = [int(key[0][i:i+2], 16) / 255 for i in (1, 3, 5)]
        lin = [c / 12.92 if c <= .04045 else ((c + .055) / 1.055) ** 2.4 for c in rgb]
        m = bpy.data.materials.new(key[0])
        m.use_nodes = True
        b = m.node_tree.nodes["Principled BSDF"]
        b.inputs["Base Color"].default_value = (*lin, 1)
        light = part["group"] == "mechanical" and min(rgb) > .85
        metal = not light and (part["group"] == "drive" or any(
            w in part["material"].lower() for w in ("steel", "brass", "bronze", "alumin", "nickel")))
        b.inputs["Roughness"].default_value = (.8 if "TPU" in part["material"] else .5) if light else .32 if metal else .6
        b.inputs["Metallic"].default_value = 1. if metal else 0.
        mats[key] = m
        return m

    for part in json.loads((out / "parts.json").read_text()):
        d = np.load(out / f"{part['name']}.npz")
        me = bpy.data.meshes.new(part["name"])
        me.from_pydata(d["v"].tolist(), [], d["f"].tolist())
        me.shade_smooth()
        me.set_sharp_from_angle(angle=.52)
        me.materials.append(material(part))
        bpy.context.collection.objects.link(bpy.data.objects.new(part["name"], me))

    world = bpy.data.worlds.new("w")
    scene.world = world
    world.use_nodes = True
    world.node_tree.nodes["Background"].inputs[0].default_value = (.36, .38, .41, 1)
    world.node_tree.nodes["Background"].inputs[1].default_value = .55
    cam = bpy.data.objects.new("cam", bpy.data.cameras.new("cam"))
    cam.data.type = "ORTHO"
    cam.data.clip_end = 5000
    bpy.context.collection.objects.link(cam)
    scene.camera = cam
    lamps = []
    for name, size, power in (("key", 420, 9e6), ("fill", 600, 2.2e6), ("rim", 160, 4.5e6)):
        o = bpy.data.objects.new(name, bpy.data.lights.new(name, "AREA"))
        o.data.size, o.data.energy = size, power
        bpy.context.collection.objects.link(o)
        lamps.append(o)
    scene.render.engine = "CYCLES"
    prefs = bpy.context.preferences.addons["cycles"].preferences
    prefs.compute_device_type = "METAL" if sys.platform == "darwin" else "OPTIX"
    prefs.get_devices()
    for dev in prefs.devices:
        dev.use = True
    scene.cycles.device = "GPU"
    scene.cycles.samples = 40
    scene.cycles.use_denoising = True
    scene.view_settings.view_transform = "AgX"
    scene.render.resolution_x, scene.render.resolution_y = 1200, 1200

    def aim(o, target):
        o.rotation_euler = (Vector(target) - o.location).to_track_quat("-Z", "Y").to_euler()

    for name in views:
        direction, target, width = VIEWS[name]
        d, t = Vector(direction).normalized(), Vector(target)
        cam.location = t + d * 900
        up = Vector((0, 1, 0)) if abs(d.y) < .8 else Vector((0, 0, 1))
        z = d
        x = up.cross(z).normalized()
        y = z.cross(x)
        from mathutils import Matrix
        cam.rotation_euler = Matrix((x, y, z)).transposed().to_euler()
        cam.data.ortho_scale = width
        for o, v in zip(lamps, (d + x * -.8 + y * .9, d + x * 1.0 - y * .3, -d * .35 + x * .9 + y * .6)):
            o.location = t + v.normalized() * 600
            aim(o, t)
        scene.render.filepath = str(out / f"{name}.png")
        bpy.ops.render.render(write_still=True)


if __name__ == "__main__":
    args = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else sys.argv[1:]
    {"mesh": mesh, "shots": shots}[args[0]](args[1:])
