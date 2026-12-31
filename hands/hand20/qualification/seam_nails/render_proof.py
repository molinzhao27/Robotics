"""Picture of the kit in use. Two steps, from hands/hand20:

python -m qualification.seam_nails.render_proof --export NEUTRAL_EXPORT --kit OUT      # writes OUT/proof.npz
blender -b --factory-startup -t 1 -P qualification/seam_nails/render_proof.py -- OUT/proof.npz OUT/proof

The nail shown is the CAD nail of the locked export, not a photo of a cut film.
"""
import sys


def collect(export, kit):
    import json
    from pathlib import Path

    import numpy as np

    from .source import DIGITS, Export
    from .tools import Tip, mesh
    from .verify import load
    ex, kit = Export(export), Path(kit)
    doc, data = json.loads((kit / "manifest.json").read_text()), {}
    for k, d in enumerate(DIGITS):
        t = Tip(ex.glove(d))
        seat = doc["nails"][d]["finger_from_bed"]
        knit, nail = mesh(t.outside), ex.nail(d)
        for row, kinds in enumerate((("form",), ("knit", "nail", "gauge"), ("knit", "nail"))):
            for kind in kinds:
                if kind in ("form", "gauge"):
                    m = load(kit / f"stl/{d}_{kind}.stl")
                    m.apply_transform(np.array(seat[kind]))
                    if kind == "gauge":
                        m.apply_translation([0, -.2, -.2])
                else:
                    m = {"knit": knit, "nail": nail}[kind].copy()
                m.apply_translation([38 * k, -44 * row, 0])
                data[f"{kind}|{d}|{row}|v"], data[f"{kind}|{d}|{row}|f"] = m.vertices, m.faces
    np.savez_compressed(kit / "proof.npz", **data)


def draw(npz, prefix):
    from math import radians

    import bpy
    import numpy as np
    from mathutils import Vector
    for o in list(bpy.data.objects):
        bpy.data.objects.remove(o)
    sc, d = bpy.context.scene, np.load(npz)
    look = {"form": ((.10, .23, .42, 1), .5), "gauge": ((.85, .30, .06, 1), .45),
            "knit": ((.30, .31, .33, 1), .9), "nail": ((.80, .76, .69, 1), .32)}
    mats = {}
    for k, (rgba, rough) in look.items():
        m = mats[k] = bpy.data.materials.new(k)
        m.use_nodes = True
        b = m.node_tree.nodes["Principled BSDF"]
        b.inputs["Base Color"].default_value, b.inputs["Roughness"].default_value = rgba, rough
    for key in [k[:-2] for k in d.files if k.endswith("|v")]:
        me = bpy.data.meshes.new(key)
        me.from_pydata(d[key + "|v"].tolist(), [], d[key + "|f"].tolist())
        me.materials.append(mats[key.split("|")[0]])
        o = bpy.data.objects.new(key, me)
        sc.collection.objects.link(o)
        bpy.context.view_layer.objects.active = o
        o.select_set(True)
        bpy.ops.object.mode_set(mode="EDIT")
        bpy.ops.mesh.select_all(action="SELECT")
        bpy.ops.mesh.remove_doubles(threshold=.002)
        bpy.ops.object.mode_set(mode="OBJECT")
        bpy.ops.object.shade_smooth_by_angle(angle=radians(30))
        o.select_set(False)
    sc.world = bpy.data.worlds.new("w")
    sc.world.use_nodes = True
    sc.world.node_tree.nodes["Background"].inputs[0].default_value = (.05, .055, .065, 1)
    sc.world.node_tree.nodes["Background"].inputs[1].default_value = 4.
    for at, power, size in (((-60, 60, 160), 1.9e5, 60), ((220, -40, 90), 7e4, 40), ((80, -220, 120), 5e4, 90)):
        L = bpy.data.lights.new("l", "AREA")
        L.energy, L.size = power, size
        o = bpy.data.objects.new("l", L)
        sc.collection.objects.link(o)
        o.location = at
        o.rotation_euler = (Vector((76, -33, 0)) - o.location).to_track_quat("-Z", "Y").to_euler()
    cam = bpy.data.objects.new("c", bpy.data.cameras.new("c"))
    sc.collection.objects.link(cam)
    sc.camera, cam.data.type, cam.data.clip_end = cam, "ORTHO", 2000
    sc.render.engine, sc.cycles.device = "CYCLES", "CPU"      # one thread with -t 1, never the graphics card
    sc.cycles.samples, sc.cycles.use_denoising, sc.cycles.max_bounces = 32, True, 4
    sc.view_settings.view_transform = "Standard"
    for name, target, tilt, wide, size in (("overview", (76, -33, 0), 30, 196, (1600, 1080)),
                                           ("middle", (76, -53, 2), 30, 84, (1100, 1200))):
        t = Vector(target)
        v = Vector((0, -np.sin(radians(tilt)), np.cos(radians(tilt)))).normalized()
        cam.location = t + 400 * v
        cam.rotation_euler = (t - cam.location).to_track_quat("-Z", "Y").to_euler()
        cam.data.ortho_scale = wide
        sc.render.resolution_x, sc.render.resolution_y = size
        sc.render.filepath = f"{prefix}_{name}.png"
        bpy.ops.render.render(write_still=True)


if __name__ == "__main__":
    if "bpy" in sys.modules or "--" in sys.argv:
        draw(*sys.argv[sys.argv.index("--") + 1:][:2])
    else:
        import argparse
        a = argparse.ArgumentParser()
        a.add_argument("--export", required=True)
        a.add_argument("--kit", required=True)
        a = a.parse_args()
        collect(a.export, a.kit)
