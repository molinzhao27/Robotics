"""Complete a partial Slim hand with labelled placeholders, so the pipeline can run early.

Every Slim builder that exists is used as is. A missing `fingers` or `palm` is
filled from the architect's reference links, a plain pad and a palm block.
Those rows carry `standin: true`, so does the manifest, and strict readers
refuse it. Never print it or quote it as Slim hardware.

    python -m slim.simulation.standin --out .work/standin
"""
import argparse
from importlib import import_module
from importlib.util import find_spec
import json
from pathlib import Path

import numpy as np

from .rig import load

PAD = dict(half_width=8.5, sole=7.5, crown=3.0)   # mm. Covered pad target is 17 x 15.5.
PALM_X, PALM_Y, PALM_Z = (-20, 42), (2, 50), (-10.5, 10.2)   # Contract s0.2 checked palm model.


def _box(x, y, z):
    import cadquery as cq
    return cq.Solid.makeBox(x[1] - x[0], y[1] - y[0], z[1] - z[0], (x[0], y[0], z[0]))


def pad_solid(length, core, pad=PAD):
    """Soft sole and nose over a 14 wide core, drive frame. `crown` rounds its long edges."""
    import cadquery as cq

    w, r = pad["half_width"], pad["crown"]
    skin = cq.Workplane(obj=_box((-w, w), (14.2, length), (-pad["sole"], 5.)))
    skin = skin.edges("(<Z and (not <Y)) or (>Y and |Z)").fillet(r).val()
    return skin.intersect(_box((-20, 20), (0, 60), (-20, 2.))).cut(core).clean()


def missing():
    return [m for m in ("fingers", "thumb", "palm", "electronics") if find_spec("slim." + m) is None]


def _filler(rig, modules, pad):
    """(name, link, shape key, shape, link-from-shape, material, process, meta) per missing module."""
    from slim.architecture import reference, stack

    rows, neutral, metal = [], rig.sk.frames(), "7075-T6 aluminium"
    owner = lambda link: {"palm": "palm", "thumb": "thumb"}.get(link.split("_")[0], "fingers")
    for j in rig.joints:
        frame = rig.sk.drive_frame(j.name)
        on = {link: np.linalg.solve(neutral[link], frame) for link in (j.parent, j.child)}
        for kind, link, screws in (("rotor", j.child, stack.rotor_screws()), ("ear", j.parent, stack.ear_screws())):
            if owner(link) in modules:
                rows += [(f"{j.name}_{kind}_screw_{i}", link, f"{kind}_screw_{i}", s, on[link], "stainless steel", "buy",
                          dict(joint=j.name, mass_g=.06)) for i, s in enumerate(screws, 1)]
        if j.parent == "palm" and "palm" in modules:
            rows.append((f"{j.name}_seat", "palm", "seat", stack.seat(), on["palm"], metal, "machine", {}))
        if owner(j.child) not in modules:
            continue
        child = next((k.name for k in rig.joints if k.parent == j.name), None)
        a, b, c = rig.sk.lengths(j.digit)
        if child is None:
            core = reference.tip(c)
            # The reference core is one metal solid. Count it as plastic to keep the tip light.
            rows.append((j.name + "_link", j.name, j.name + "_link", core, on[j.name], "PETG", "print", {}))
            rows.append((j.name + "_pad", j.name, j.name + "_pad", pad_solid(c, core, pad), on[j.name],
                         "Polyurethane elastomer", "cast", {}))
        else:
            bone = child.split("_")[1] in ("pip", "dip", "ip")
            shape = reference.bone(a if child.endswith("pip") else b) if bone else reference.elbow(j.name, child)
            rows.append((j.name + "_link", j.name, j.name + "_link", shape, on[j.name], metal, "machine", {}))
    if "palm" in modules:
        block = _box(PALM_X, PALM_Y, PALM_Z)
        motors = [stack.axial(-12., 12., 12.3).moved(_location(rig.sk.drive_frame(j.name)))
                  for j in rig.joints if j.parent == "palm"]
        rows.append(("palm_block", "palm", "palm_block", block.cut(*motors), np.eye(4), "PETG", "print", dict(mass_g=90.)))
    return rows


def _location(T):
    import cadquery as cq
    from OCP.gp import gp_Trsf
    move = gp_Trsf()
    move.SetValues(*np.asarray(T)[:3].ravel().tolist())
    return cq.Location(move)


def write(out, pad=PAD, pads=False):
    """Export every real module plus fillers. `pads` adds a trial soft sole to each real fingertip."""
    from handcad.core import place
    from handcad.export_mesh import write_stl
    from slim import drives

    out, rig, gone = Path(out), load("slim"), missing()
    neutral, rows, meshes = rig.sk.frames(), [], {}
    (out / "reference").mkdir(parents=True, exist_ok=True)

    def emit(name, link, group, key, shape, placed, material, process, meta):
        stl = f"reference/{key}.stl"
        if key not in meshes:
            volume = shape.Volume()
            meshes[key] = dict(volume_mm3=volume, **write_stl(out / stl, shape, volume, False, np.eye(4)))
            del meshes[key]["bounds_mm"]
        rows.append(dict(name=name, link=link, body=link, group=group, material=material, process=process,
                         pose_mode="rigid", meta=meta, printable=False, stl=stl, body_from_stl=placed.tolist(),
                         world_from_stl=(neutral[link] @ placed).tolist(), **meshes[key]))

    motor = drives.local_shapes()
    looks = dict(stator=("SUS304 / motor assembly", "buy"), rotor=("SUS304 output", "reference"),
                 contacts=("plated copper (assumed)", "reference"))
    for j in rig.joints:
        for role, (material, process) in looks.items():
            link = j.child if role == "rotor" else j.parent
            emit(f"drive_{j.name}_{role}", link, "drive", "drive_" + role, motor[role],
                 np.linalg.solve(neutral[link], rig.sk.drive_frame(j.name)), material, process,
                 dict(joint=j.name, role=role, mass_g=drives.MASS[role]))
    tips = {}
    for module in ("fingers", "thumb", "palm", "electronics"):
        if find_spec("slim." + module):
            for p in import_module("slim." + module).build():
                if module == "fingers" and p.link.endswith("_dip") and p.process != "buy":
                    tips.setdefault(p.link, []).append(place(p.shape, np.linalg.inv(rig.sk.drive_frame(p.link))))
                emit(p.name, p.link, p.group, p.name, place(p.shape, np.linalg.inv(neutral[p.link])), np.eye(4),
                     p.material, p.process, p.meta)
    for name, link, key, shape, placed, material, process, meta in _filler(rig, gone, pad):
        group = {"palm": "palm", "thumb": "thumb"}.get(link.split("_")[0], "finger")
        emit(name, link, group, key, shape, placed, material, process, {"standin": True, **meta})
    if pads:
        for joint, solids in tips.items():
            shape = pad_solid(rig.sk.lengths(joint.split("_")[0])[2], solids[0].fuse(*solids[1:]), pad)
            emit(joint + "_pad", joint, "finger", joint + "_pad", max(shape.Solids(), key=lambda x: x.Volume()),
                 np.linalg.solve(neutral[joint], rig.sk.drive_frame(joint)), "Polyurethane elastomer", "cast",
                 dict(standin=True, role="Trial 2 mm sole, not a designed part"))
    manifest = dict(schema="hand20.export.v1", profile="slim", profile_schema=rig.sk.CONFIG["schema"], standin=bool(gone or pads),
                    standin_modules=gone, variant="mechanism", pose="neutral", diagnostic=True,
                    errors=[f"placeholder {m}" for m in gone], units="mm", trial_pads=bool(pads), pad_mm=pad,
                    joint_limits_degrees={j.name: list(j.limits) for j in rig.joints},
                    world_from_body={k: t.tolist() for k, t in neutral.items()}, parts=rows)
    (out / "manifest.json").write_text(json.dumps(manifest, indent=1) + "\n")
    return out / "manifest.json"


def write_pads_from_manifest(base_manifest, out, pad=PAD):
    """Overlay 4 labelled trial 2 mm fingertip pads onto a validated strict mechanism manifest."""
    import shutil
    from handcad.core import place
    from handcad.export_mesh import write_stl

    base_manifest = Path(base_manifest).resolve()
    base = json.loads(base_manifest.read_text())
    out, rig = Path(out), load("slim")
    neutral = rig.sk.frames()
    out.mkdir(parents=True, exist_ok=True)
    # Copy existing validated STLs without re-tessellating
    for rel in {p["stl"] for p in base["parts"]}:
        src = base_manifest.parent / rel
        dst = out / rel
        dst.parent.mkdir(parents=True, exist_ok=True)
        if not dst.exists():
            shutil.copy2(src, dst)
    tips = {}
    for p in import_module("slim.fingers").build():
        if p.link.endswith("_dip") and p.process != "buy":
            tips.setdefault(p.link, []).append(place(p.shape, np.linalg.inv(rig.sk.drive_frame(p.link))))
    rows = list(base["parts"])
    (out / "reference").mkdir(parents=True, exist_ok=True)
    for joint, solids in sorted(tips.items()):
        shape = pad_solid(rig.sk.lengths(joint.split("_")[0])[2], solids[0].fuse(*solids[1:]), pad)
        solid = max(shape.Solids(), key=lambda x: x.Volume())
        stl = f"reference/{joint}_pad.stl"
        volume = solid.Volume()
        mesh_info = write_stl(out / stl, solid, volume, True, np.eye(4))
        del mesh_info["bounds_mm"]
        placed = np.linalg.solve(neutral[joint], rig.sk.drive_frame(joint))
        rows.append(dict(
            name=joint + "_pad", link=joint, body=joint, group="finger",
            material="Polyurethane elastomer", process="cast", pose_mode="rigid",
            meta=dict(standin=True, role="Trial 2 mm sole control, not a designed part"),
            printable=False, stl=stl, body_from_stl=placed.tolist(),
            world_from_stl=(neutral[joint] @ placed).tolist(), volume_mm3=volume, **mesh_info,
        ))
    manifest = dict(base, standin=True, standin_modules=[], diagnostic=True, trial_pads=True, pad_mm=pad,
                    errors=["trial 2 mm fingertip pad stand-in control"], parts=rows)
    (out / "manifest.json").write_text(json.dumps(manifest, indent=1) + "\n")
    return out / "manifest.json"


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--crown", type=float, default=PAD["crown"], help="long-edge radius of the placeholder finger pads, mm")
    parser.add_argument("--pads", action="store_true", help="add a trial soft sole to every real fingertip")
    parser.add_argument("--from-manifest", type=Path, default=None,
                        help="overlay trial 2 mm pads onto an existing validated strict mechanism manifest.json")
    args = parser.parse_args()
    if args.from_manifest:
        print(write_pads_from_manifest(args.from_manifest, args.out, {**PAD, "crown": args.crown}))
    else:
        print(write(args.out, {**PAD, "crown": args.crown}, args.pads))
