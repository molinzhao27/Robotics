"""Picture of the tools on the fingers, processor only. Two steps, from hands/hand20:

python -m qualification.pearl_nails.render_proof --export NEUTRAL --kit KIT --out OUT              # OUT/tools.npz
python -m qualification.pearl_nails.render_proof --export HERO --pose hero --kit KIT --out OUT     # OUT/hero.npz
blender -b --factory-startup -t 1 -P qualification/pearl_nails/render_proof.py -- OUT/tools.npz OUT/tools overview

Views: overview and middle for tools.npz, hand and tips for neutral.npz (`--pose neutral`) and hero.npz.
The nail shown is the CAD nail, not a photo of a cut film.
"""
import sys


def collect(export, kit, out, pose=None):
    """The tools on their fingers, or with a pose the whole cover in that pose."""
    import json
    from pathlib import Path

    import numpy as np

    from qualification.seam_nails.verify import load

    from .source import DIGITS, SKIN, Export, nail_name
    from .tools import Tip, mesh
    ex, kit = Export(export, pose or "neutral"), Path(kit)
    doc, shown = json.loads((kit / "manifest.json").read_text()), {}
    if doc["source"][pose or "neutral"] != ex.hashes:
        raise ValueError("the kit was built from another export")
    if pose:
        for name in (SKIN, *map(nail_name, DIGITS)):
            shown[f"{'skin' if name == SKIN else 'nail'}|{name}|0"] = load(ex.folder / ex.parts[name]["stl"])
    for k, d in enumerate(() if pose else DIGITS):
        seat, skin = doc["nails"][d]["finger_from_bed"], mesh(Tip(ex.glove(d)).outside)
        for row, kinds in enumerate((("form",), ("skin", "nail", "gauge"), ("skin", "nail"))):
            for kind in kinds:
                if kind in seat:
                    m = load(kit / f"stl/pearl_{d}_{kind}.stl").apply_transform(np.array(seat[kind]))
                else:
                    m = skin.copy() if kind == "skin" else ex.nail(d)
                shown[f"{kind}|{d}|{row}"] = m.apply_translation([36 * k, -54 * row, 0])
    Path(out).mkdir(parents=True, exist_ok=True)
    np.savez_compressed(Path(out) / f"{pose or 'tools'}.npz", **{f"{k}|{x}": q for k, m in shown.items() for x, q in (("v", m.vertices), ("f", m.faces))})


VIEWS = {"overview": ((72, -44, 0), 30, 190, (1500, 1200)), "middle": ((72, -60, 2), 32, 104, (1000, 1200)),
         "hand": ((-20, 95, -20), -28, 230, (1200, 1200)),
         "tips": ((-20, 120, -30), -78, 200, (1200, 900))}


def draw(npz, prefix, view):
    from math import radians

    import bpy
    import numpy as np
    from mathutils import Vector
    for o in list(bpy.data.objects):
        bpy.data.objects.remove(o)
    sc, d = bpy.context.scene, np.load(npz)
    look = {"form": ((.08, .20, .36, 1), .5), "gauge": ((.80, .22, .05, 1), .45),
            "skin": ((.66, .64, .60, 1), .85), "nail": ((.90, .86, .78, 1), .22)}
    mats = {}
    for k, (rgba, rough) in look.items():
        m = mats[k] = bpy.data.materials.new(k)
        m.use_nodes = True
        b = m.node_tree.nodes["Principled BSDF"]
        b.inputs["Base Color"].default_value, b.inputs["Roughness"].default_value = rgba, rough
    for key in [k[:-2] for k in d.files if k.endswith("|v")]:
        if view == "middle" and "|middle|" not in key:
            continue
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
    sc.world.node_tree.nodes["Background"].inputs[0].default_value = (.10, .11, .13, 1)
    sc.world.node_tree.nodes["Background"].inputs[1].default_value = 1.6
    aim = Vector(VIEWS[view][0])
    front = (((-60, 330, 90), 2.5e5, 60),) if view == "tips" else ()
    for at, power, size in (((-80, 60, 90), 1.6e5, 40), ((230, -20, 70), 6e4, 30), *front):
        L = bpy.data.lights.new("l", "AREA")
        L.energy, L.size = power, size
        o = bpy.data.objects.new("l", L)
        sc.collection.objects.link(o)
        o.location = at
        o.rotation_euler = (aim - o.location).to_track_quat("-Z", "Y").to_euler()
    cam = bpy.data.objects.new("c", bpy.data.cameras.new("c"))
    sc.collection.objects.link(cam)
    sc.camera, cam.data.type, cam.data.clip_end = cam, "ORTHO", 2000
    sc.render.engine, sc.cycles.device, sc.cycles.samples = "CYCLES", "CPU", 24
    sc.cycles.max_bounces, sc.cycles.use_denoising = 3, True
    sc.cycles.denoiser, sc.cycles.denoising_use_gpu = "OPENIMAGEDENOISE", False
    sc.view_settings.view_transform = "Standard"
    _, tilt, wide, size = VIEWS[view]
    cam.location = aim + 400 * Vector((0, -np.sin(radians(tilt)), np.cos(radians(tilt)))).normalized()
    cam.rotation_euler = (aim - cam.location).to_track_quat("-Z", "Y").to_euler()
    cam.data.ortho_scale = wide
    sc.render.resolution_x, sc.render.resolution_y = size
    sc.render.filepath = f"{prefix}_{view}.png"
    bpy.ops.render.render(write_still=True)


if __name__ == "__main__":
    if "--" in sys.argv:
        draw(*sys.argv[sys.argv.index("--") + 1:][:3])
    else:
        import argparse
        a = argparse.ArgumentParser()
        a.add_argument("--export", required=True)
        a.add_argument("--kit", required=True)
        a.add_argument("--out", required=True)
        a.add_argument("--pose", choices=("neutral", "hero"))
        a = a.parse_args()
        collect(a.export, a.kit, a.out, a.pose)
