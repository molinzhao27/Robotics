"""Re-open a rig and compare what Blender evaluates with slim.profile. Changes nothing on disk.

blender -b RIG.blend --factory-startup --python-exit-code 1 -P check.py -- \
    [--project HAND20_ROOT] [--export EXPORT_DIR] [--report check.json] [--samples samples.json]
The reference frames, hierarchy, axes, limits, and named poses come from the
project's own slim.profile module, not from the rig code. No order assumptions.
"""
import argparse
import hashlib
import json
import math
import sys
import time
from pathlib import Path

import bpy
import numpy as np

HERE = Path(__file__).resolve().parent
sys.dont_write_bytecode = True
sys.path.insert(0, str(HERE))
import motion as motions  # noqa: E402

p = argparse.ArgumentParser(prog="check.py")
p.add_argument("--project", type=Path, default=HERE.parents[1])
p.add_argument("--export", type=Path)
p.add_argument("--report", type=Path)
p.add_argument("--samples", type=Path, help="write the played joint angles for clearance.py")
p.add_argument("--random", type=int, default=60)
a = p.parse_args(sys.argv[sys.argv.index("--") + 1:])
sys.path.insert(0, str(a.project))
from slim import profile  # noqa: E402

began, report, bad = time.time(), {}, []
rig = bpy.data.objects["HAND20 rig"]
bones = rig.pose.bones
parts = [o for o in bpy.data.objects if "cad_link" in o]
JOINTS_BY_NAME = {j.name: j for j in profile.joints()}
AXIS = {name: "XYZ".index(bones[name]["axis"]) for name in JOINTS_BY_NAME}
FLIP = np.diag([-1.0, 1.0, -1.0, 1.0])
LIMITS = {name: j.limits for name, j in JOINTS_BY_NAME.items()}


def expect(ok, text):
    print("PASS" if ok else "FAIL", text, flush=True)
    if not ok:
        bad.append(text)


def pose(q):
    for j, i in AXIS.items():
        e = [0.0, 0.0, 0.0]
        e[i] = math.radians(q[j])
        bones[j].rotation_euler = e
    bpy.context.view_layer.update()


def worst(q):
    """Largest part placement error in mm and degrees, bones included, from evaluated world matrices."""
    F, mm, deg = profile.frames(q), 0.0, 0.0
    dg = bpy.context.evaluated_depsgraph_get()
    ev = rig.evaluated_get(dg)
    got = [(o["cad_link"], np.array(o.evaluated_get(dg).matrix_world, float)) for o in parts]
    got += [(b.name, np.array(ev.matrix_world @ b.matrix, float) @ FLIP) for b in ev.pose.bones]
    for link, M in got:
        T = F[link]
        mm = max(mm, float(np.linalg.norm(M[:3, 3] * 1e3 - T[:3, 3])))
        deg = max(deg, math.degrees(float(np.linalg.norm(M[:3, :3] - T[:3, :3]) / math.sqrt(2))))
    return mm, deg


def summary(rows):
    return dict(cases=len(rows), max_mm=round(max(r[0] for r in rows), 7), max_deg=round(max(r[1] for r in rows), 7))


def close(s, mm=5e-4, deg=5e-4):
    return s["max_mm"] < mm and s["max_deg"] < deg


# --- the file itself
scene = bpy.context.scene
drivers = [
    f"{o.name}"
    for block in ("objects", "armatures", "materials", "scenes", "worlds", "lights", "cameras", "meshes", "node_groups")
    for o in getattr(bpy.data, block)
    if (ad := getattr(o, "animation_data", None)) and len(ad.drivers)
]
external = [x for x in bpy.utils.blend_paths(absolute=False, packed=False, local=False) if x]
expect(not bpy.data.libraries and not external, f"no linked libraries or external files {external}")
expect(not drivers and not any(t.use_module or t.name.endswith(".py") for t in bpy.data.texts), "no drivers, no scripts")

# Check no staging paths retained in file browsers, custom properties, or texts
staging_hits = []
for screen in bpy.data.screens:
    for area in screen.areas:
        for space in area.spaces:
            if space.type == "FILE_BROWSER" and space.params:
                d = space.params.directory
                if isinstance(d, bytes):
                    d = d.decode("utf-8", errors="replace")
                if d and d not in ("//", "/"):
                    staging_hits.append(f"FILE_BROWSER:{d}")
for k, v in rig.items():
    if isinstance(v, str) and ("/home/" in v or "/mnt/" in v or "/tmp/" in v):
        staging_hits.append(f"rig[{k}]")
for t in bpy.data.texts:
    body = t.as_string()
    if "/home/" in body or "/mnt/" in body or "/tmp/" in body:
        staging_hits.append(f"text:{t.name}")
expect(not staging_hits, f"no staging paths retained {staging_hits}")

units = scene.unit_settings
expect(
    units.system == "METRIC"
    and units.scale_length == 1.0
    and units.length_unit == "MILLIMETERS"
    and rig.matrix_world == rig.matrix_world.Identity(4),
    "1:1 metres (mm display), rig on the wrist origin",
)
digest = hashlib.sha256(json.dumps(profile.CONFIG, sort_keys=True).encode()).hexdigest()
expect(rig["skeleton_sha256"] == digest, "rig was built from this profile")

# --- 20/20 hierarchy, axes, and limits by joint name (no order assumptions)
bone_names = {b.name for b in bones}
expected_bones = {"palm", *JOINTS_BY_NAME}
hierarchy_ok = (
    len(parts) == rig["parts"]
    and bone_names == expected_bones
    and bones["palm"].parent is None
    and all(bones[name].parent is not None and bones[name].parent.name == j.parent for name, j in JOINTS_BY_NAME.items())
)
expect(hierarchy_ok, f"{len(parts)} parts, 20/20 named axes and parent hierarchy match profile")
expect(all(np.allclose(o.matrix_basis, np.eye(4)) for o in parts), "parts carry no transform of their own")
expect(
    all(sum(bones[name].lock_rotation) == 2 and all(bones[name].lock_location) and all(bones[name].lock_scale) for name in JOINTS_BY_NAME),
    "one free rotation axis per joint, location and scale locked",
)

# Verify neutral world rotation axis direction and constraint limits for all 20 joints
played = rig.animation_data.action if rig.animation_data else None
motion_action = bpy.data.actions.get("Motion proof")
if rig.animation_data:
    rig.animation_data.action = None
pose(profile.pose("neutral"))
F0 = profile.frames("neutral")
dg = bpy.context.evaluated_depsgraph_get()
ev = rig.evaluated_get(dg)
axis_err, limit_err = 0.0, 0.0
for name, j in JOINTS_BY_NAME.items():
    pb = ev.pose.bones[name]
    idx = AXIS[name]
    M_bone = np.array(ev.matrix_world @ pb.matrix, float)
    got_axis = M_bone[:3, idx]
    exp_axis = F0[name][:3, :3] @ np.array(j.axis, float)
    axis_err = max(axis_err, float(np.linalg.norm(got_axis - exp_axis)))
    con = next((c for c in bones[name].constraints if c.type == "LIMIT_ROTATION"), None)
    if con is None or con.owner_space != "LOCAL" or not con.use_transform_limit:
        limit_err = float("inf")
    else:
        a_char = "xyz"[idx]
        lo = math.degrees(getattr(con, f"min_{a_char}"))
        hi = math.degrees(getattr(con, f"max_{a_char}"))
        limit_err = max(limit_err, abs(lo - j.limits[0]), abs(hi - j.limits[1]))
report["axes_20"] = dict(count=len(JOINTS_BY_NAME), max_axis_vec_err=round(axis_err, 8), max_limit_deg_err=round(limit_err, 8))
expect(axis_err < 1e-6 and limit_err < 1e-5, f"20/20 world rotation axes ({axis_err:.2e}) and limits ({limit_err:.2e} deg) match profile")

# --- placement of real vertices at neutral
if a.export:
    rows = {r["name"]: r for r in json.loads((a.export / "manifest.json").read_text())["parts"]}
    pose(profile.pose())
    err = 0.0
    for o in parts:
        co = np.empty(len(o.data.vertices) * 3, "f4")
        o.data.vertices.foreach_get("co", co)
        M = np.array(o.matrix_world, float)
        w = (co.reshape(-1, 3) @ M[:3, :3].T + M[:3, 3]) * 1e3
        err = max(err, float(np.abs([w.min(0), w.max(0)] - np.array(rows[o.name]["bounds_mm"])).max()))
        if len(o.data.polygons) != rows[o.name]["triangles"]:
            bad.append(f"{o.name}: triangle count")
    report["neutral_vertices_max_mm"] = round(err, 7)
    expect(err < 2e-3, f"part vertices match the export within {err:.6f} mm")

# --- named poses, typed in and through their Actions
names = sorted(profile.POSES)
typed, stored = {}, {}
for n in names:
    pose(profile.pose(n))
    typed[n] = worst(n)
for n in names:
    act = bpy.data.actions[f"Pose {n}"]
    rig.animation_data_create().action = act
    rig.animation_data.action_slot = act.slots[0]
    scene.frame_set(1)
    stored[n] = worst(n)
rig.animation_data.action = None
report["poses"] = {n: dict(mm=round(typed[n][0], 7), deg=round(typed[n][1], 7), action_mm=round(stored[n][0], 7)) for n in names}
s, t = summary(list(typed.values())), summary(list(stored.values()))
expect(close(s) and close(t), f"{len(names)} poses: {s['max_mm']} mm, {s['max_deg']} deg, as Actions {t['max_mm']} mm")

# --- every axis at both limits, then 15 degrees past them
ends, over = [], []
for j, (lo, hi) in LIMITS.items():
    for v, push in ((lo, -15), (hi, 15)):
        pose({**profile.pose(), j: v})
        ends.append(worst({j: v}))
        pose({**profile.pose(), j: v + push})
        over.append(worst({j: v}))
report["limits"], report["past_limits"] = summary(ends), summary(over)
expect(close(report["limits"]), f"both ends of 20 axes {report['limits']}")
expect(close(report["past_limits"]), f"15 deg past each end stops at the limit {report['past_limits']}")

# --- drift
pose(profile.pose())
before, rng, rows = [np.array(o.matrix_world) for o in parts], np.random.default_rng(20), []
for _ in range(a.random):
    q = {j: float(rng.uniform(*LIMITS[j])) for j in LIMITS}
    pose(q)
    rows.append(worst(q))
report["random_poses"] = summary(rows)
pose(profile.pose())
same = all(np.array_equal(b, np.array(o.matrix_world)) for b, o in zip(before, parts))
expect(close(report["random_poses"]) and same, f"{a.random} random poses {report['random_poses']}, neutral returns bit for bit: {same}")

# --- the motion exactly as Blender plays it, on frames and half frames
if motion_action:
    rig.animation_data.action = motion_action
    rig.animation_data.action_slot = motion_action.slots[0]
    plan = json.loads(rig["motion"])
    track = motions.keys(plan, profile.POSES, profile.JOINTS)
    rows, warned, table, off = [], {}, [], 0.0
    for k in range(2 * (scene.frame_end - scene.frame_start) + 1):
        f = scene.frame_start + k / 2
        scene.frame_set(int(f), subframe=f % 1)
        ev = rig.evaluated_get(bpy.context.evaluated_depsgraph_get())
        q = {j: math.degrees(ev.pose.bones[j].rotation_euler[i]) for j, i in AXIS.items()}
        sec = (f - 1) / plan["fps"]
        off = max(off, max(abs(q[j] - v) for j, v in motions.sample(track, sec).items()))
        rows.append(worst(q))
        for w in profile.motion_warnings(q, margin_mm=0.4):
            warned.setdefault(w, sec)
        table.append(dict(t=round(sec, 5), frame=f, deg={j: round(v, 6) for j, v in q.items()}))
    report["motion"] = dict(**summary(rows), max_angle_from_plan_deg=round(off, 6), profile_warnings=warned)
    expect(close(report["motion"]) and off < 1e-3 and not warned, f"motion {report['motion']}")
    if a.samples:
        a.samples.write_text(json.dumps(dict(schema="hand20.rig.samples.v1", glb_sha256=rig["glb_sha256"], rows=table)) + "\n")

report = dict(
    schema="hand20.rig.check.v1",
    ok=not bad,
    failed=bad,
    blender=bpy.app.version_string,
    parts=len(parts),
    blend_sha256=hashlib.sha256(Path(bpy.data.filepath).read_bytes()).hexdigest(),
    glb_sha256=rig["glb_sha256"],
    manifest_sha256=rig["manifest_sha256"],
    skeleton_sha256=digest,
    **report,
    seconds=round(time.time() - began, 1),
)
if a.report:
    a.report.write_text(json.dumps(report, indent=1) + "\n")
print("CHECK", "ok" if not bad else f"FAILED {bad}", report["seconds"], "s", flush=True)
raise SystemExit(bool(bad))
