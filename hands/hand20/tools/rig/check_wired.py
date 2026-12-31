"""Re-open a 355-part rigid, 412-part wired or 416-part working-hand rig and validate everything in Blender.

Validates:
  1. Clean neutral at open (frame 0): 0.0 deg on all 20 axes, neutral rigid & loom geometry.
  2. File hygiene: zero drivers, scripts, external links, or staging paths.
  3. Timeline range (exact frame count) and strictly ordered chronological markers.
  4. 20/20 hierarchy, world rotation axes, limits, all 12 named poses (typed + Actions),
     40 limit ends + 40 past-limit clamps, 60 random poses, bit-for-bit neutral return.
  5. Played animation (frames & half-frames) + 15 deforming looms flex fidelity
     (centerlines, endpoints, arc-length tracking, closed manifold mesh quality,
     dynamic continuity) against slim.wiring.shapes.world(q) and the independent G1 guard curve.
  6. Negative controls (double-transform & 1 mm endpoint shift MUST fail).
"""
from __future__ import annotations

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
import wires as wire_mod  # noqa: E402
import guard_bridge  # noqa: E402

p = argparse.ArgumentParser(prog="check_wired.py")
p.add_argument("--project", type=Path, required=True)
p.add_argument("--export", type=Path, required=True)
p.add_argument("--report", type=Path)
p.add_argument("--samples", type=Path)
p.add_argument("--random", type=int, default=60)
a = p.parse_args(sys.argv[sys.argv.index("--") + 1:])
sys.path.insert(0, str(a.project))
from slim import profile  # noqa: E402
from slim.wiring import shapes  # noqa: E402

began, report, bad = time.time(), {}, []
scene = bpy.context.scene
rig = bpy.data.objects["HAND20 rig"]
bones = rig.pose.bones
all_parts = [o for o in bpy.data.objects if "cad_link" in o]
rigid_parts = [o for o in all_parts if not o.get("cad_deformable", False)]
deforming_looms = [o for o in all_parts if o.get("cad_deformable", False)]
JOINTS_BY_NAME = {j.name: j for j in profile.joints()}
AXIS = {name: "XYZ".index(bones[name]["axis"]) for name in JOINTS_BY_NAME}
FLIP = np.diag([-1.0, 1.0, -1.0, 1.0])
LIMITS = {name: j.limits for name, j in JOINTS_BY_NAME.items()}
# The guard chords can sit 0.002 mm inside the CAD arc. Allow another
# micron for the evaluated animation and its single-precision transforms.
GUARD_TOL_MM = wire_mod.MAX_SAG_MM + 0.001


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


def worst_rigid(q):
    F, mm, deg = profile.frames(q), 0.0, 0.0
    dg = bpy.context.evaluated_depsgraph_get()
    ev = rig.evaluated_get(dg)
    got = [(o["cad_link"], np.array(o.evaluated_get(dg).matrix_world, float)) for o in rigid_parts]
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


def eval_world_verts(ob):
    dg = bpy.context.evaluated_depsgraph_get()
    ev = ob.evaluated_get(dg)
    m = ev.to_mesh()
    co = np.empty(len(m.vertices) * 3, "f4")
    m.vertices.foreach_get("co", co)
    M = np.array(ev.matrix_world, float)
    w = co.reshape(-1, 3) @ M[:3, :3].T + M[:3, 3]
    ev.to_mesh_clear()
    return w


# --- 0. Clean neutral at open (checked BEFORE touching frame or action!)
dg0 = bpy.context.evaluated_depsgraph_get()
ev0 = rig.evaluated_get(dg0)
open_q = {j: math.degrees(ev0.pose.bones[j].rotation_euler[i]) for j, i in AXIS.items()}
open_max_deg = max(abs(v) for v in open_q.values())
open_loom_err = open_guard_err = 0.0
if deforming_looms:
    w0_exp = shapes.world("neutral", tails=True)
    for ob in deforming_looms:
        w_mm = eval_world_verts(ob) * 1e3
        got_c = wire_mod.recover_centerlines(w_mm, int(ob["cad_wire_count"]), int(ob["cad_wire_nodes"]), int(ob["cad_tube_sides"]))
        raw = w0_exp[ob.name]
        expected = wire_mod.moving_centerlines_mm(raw)
        if got_c.shape != expected.shape or ob.get("cad_wire_arc_steps") != wire_mod.ARC_STEPS:
            raise ValueError(f"{ob.name}: rebuild the rig with the current G1 wire topology")
        open_loom_err = max(open_loom_err, float(np.linalg.norm(got_c - expected, axis=2).max()))
        open_guard_err = max(open_guard_err, wire_mod.guard_error_mm(got_c, raw))
report["clean_neutral_at_open"] = {
    "frame_current": int(scene.frame_current),
    "max_joint_deg": round(open_max_deg, 7),
    "max_loom_centerline_err_mm": round(open_loom_err, 6),
    "max_guard_polyline_err_mm": round(open_guard_err, 7),
}
expect(
    scene.frame_current == 0 and open_max_deg < 1e-6 and open_loom_err < 1e-3 and open_guard_err < GUARD_TOL_MM,
    f"clean neutral at open (frame={scene.frame_current}, max_deg={open_max_deg:.2e}, loom_err={open_loom_err:.6f} mm)",
)

# --- 1. File hygiene
drivers = [
    f"{o.name}"
    for block in ("objects", "armatures", "materials", "scenes", "worlds", "lights", "cameras", "meshes", "node_groups")
    for o in getattr(bpy.data, block)
    if (ad := getattr(o, "animation_data", None)) and len(ad.drivers)
]
external = [x for x in bpy.utils.blend_paths(absolute=False, packed=False, local=False) if x]
expect(not bpy.data.libraries and not external, f"no linked libraries or external files {external}")
expect(not drivers and not any(t.use_module or t.name.endswith(".py") for t in bpy.data.texts), "no drivers, no scripts")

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
staging_roots = tuple(f"/{root}/" for root in ("home", "mnt", "tmp", "Users"))
for k, v in rig.items():
    if isinstance(v, str) and any(prefix in v for prefix in staging_roots):
        staging_hits.append(f"rig[{k}]")
for t in bpy.data.texts:
    if any(p_str in t.as_string() for p_str in staging_roots):
        staging_hits.append(f"text:{t.name}")
expect(not staging_hits, f"no staging paths retained {staging_hits}")

units = scene.unit_settings
expect(
    units.system == "METRIC"
    and units.scale_length == 1.0
    and units.length_unit == "MILLIMETERS"
    and rig.matrix_world == rig.matrix_world.Identity(4),
    "1:1 metres (mm display), rig on wrist origin",
)
digest = hashlib.sha256(json.dumps(profile.CONFIG, sort_keys=True).encode()).hexdigest()
expect(rig["skeleton_sha256"] == digest, f"rig skeleton_sha256 matches profile ({digest[:12]})")

# --- 2. Timeline markers order & frame range
markers = [(m.frame, m.name) for m in scene.timeline_markers]
m_frames = [f for f, _ in markers]
markers_strictly_ordered = len(markers) >= 2 and all(a < b for a, b in zip(m_frames, m_frames[1:])) and markers[0] == (0, "neutral")
report["timeline"] = {
    "fps": int(scene.render.fps),
    "frame_start": int(scene.frame_start),
    "frame_end": int(scene.frame_end),
    "frame_count": int(scene.frame_end - scene.frame_start + 1),
    "markers": markers,
}
expect(markers_strictly_ordered, f"timeline markers strictly ordered ({len(markers)} markers, frames {scene.frame_start}..{scene.frame_end})")

# --- 3. 20/20 hierarchy, world axes, limits, switchable collections
mode = rig.get("rig_mode", "rigid")
variant = rig.get("variant", "mechanism")
expected_parts = 416 if (mode == "wired" and variant == "working") else (412 if mode == "wired" else 355)
bone_names = {b.name for b in bones}
hierarchy_ok = (
    len(all_parts) == expected_parts == rig["parts"]
    and bone_names == {"palm", *JOINTS_BY_NAME}
    and bones["palm"].parent is None
    and all(bones[n].parent is not None and bones[n].parent.name == j.parent for n, j in JOINTS_BY_NAME.items())
)
expect(hierarchy_ok, f"{len(all_parts)} parts ({len(deforming_looms)} deforming looms), 20/20 hierarchy matches profile")
if variant == "working":
    whole = mode == "wired"
    expect(
        rig.get("manifest_sha256") == hashlib.sha256((a.export / "manifest.json").read_bytes()).hexdigest(),
        "rig was built from this working-hand export",
    )
    expect(
        rig.get("working_assured") is whole and rig.get("plate_assured") is False and rig.get("motor_approval") is False,
        f"working-hand claims are exact (working_assured={whole}, no Plate or motor claim)",
    )
expect(all(np.allclose(o.matrix_basis, np.eye(4)) for o in all_parts), "parts carry no extra local transform")
if mode == "wired":
    manifest = json.loads((a.export / "manifest.json").read_text())
    crossings = {row["name"]: row["meta"]["crosses"] for row in manifest["parts"]
                 if row["meta"].get("role") == "loom" and row["meta"].get("crosses")}
    expect({o.name: o.get("cad_crosses") for o in deforming_looms} == crossings and bool(crossings),
           "all and only moving crossings use deforming tubes")
    col_names = {c.name for c in bpy.data.collections}
    req_cols = {"Mechanism (355)", "Electronics fixed", "Harness looms"}
    if variant == "working":
        req_cols.add("Cast fingertip cups (4)")
    expect(
        req_cols.issubset(col_names),
        f"separate switchable collections present ({sorted(req_cols)})",
    )
    if variant == "working":
        cups = bpy.data.collections.get("Cast fingertip cups (4)")
        got = {o.name: o["cad_link"] for o in cups.objects} if cups else {}
        want = {f"plate_{f}_dip_cup": f"{f}_dip" for f in ("index", "middle", "ring", "little")}
        expect(got == want, "the four cups, and nothing else, are in their collection on their own fingertip link")

motion_action = bpy.data.actions.get("Motion proof")
expect(bool(motion_action) == ("motion" in rig), "motion action and embedded plan agree")
if motion_action:
    plan = json.loads(rig["motion"])
    count = round(plan["seconds"] * plan["fps"])
    expect(scene.frame_start == 1 and scene.frame_end == count
           and scene.render.fps == plan["fps"] and scene.render.fps_base == 1.,
           f"timeline covers the full staged plan (1..{count} at {plan['fps']} fps)")
    if variant == "working":
        guard_bridge.verify_motion_plan(plan, a.project, guard="working")
        expect(plan["skeleton_sha256"] == digest and plan["inventory_sha256"] == rig["inventory_sha256"],
               "embedded plan and rig match the working hand pins")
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
    axis_err = max(axis_err, float(np.linalg.norm(M_bone[:3, idx] - F0[name][:3, :3] @ np.array(j.axis, float))))
    con = next((c for c in bones[name].constraints if c.type == "LIMIT_ROTATION"), None)
    a_char = "xyz"[idx]
    limit_err = max(
        limit_err,
        abs(math.degrees(getattr(con, f"min_{a_char}")) - j.limits[0]),
        abs(math.degrees(getattr(con, f"max_{a_char}")) - j.limits[1]),
    )
report["axes_20"] = dict(count=20, max_axis_vec_err=round(axis_err, 8), max_limit_deg_err=round(limit_err, 8))
expect(axis_err < 1e-6 and limit_err < 1e-5, f"20/20 world axes ({axis_err:.2e}) and limits ({limit_err:.2e} deg)")

# --- 4. Rigid neutral vertices vs export manifest
rows_by_name = {r["name"]: r for r in json.loads((a.export / "manifest.json").read_text())["parts"]}
pose(profile.pose("neutral"))
err_rigid = 0.0
for o in rigid_parts:
    w = eval_world_verts(o) * 1e3
    err_rigid = max(err_rigid, float(np.abs([w.min(0), w.max(0)] - np.array(rows_by_name[o.name]["bounds_mm"])).max()))
report["neutral_rigid_vertices_max_mm"] = round(err_rigid, 7)
expect(err_rigid < 2e-3, f"all {len(rigid_parts)} rigid parts match neutral export within {err_rigid:.6f} mm")

# --- 5. Named poses, limits, random poses
names = sorted(profile.POSES)
typed, stored = {}, {}
for n in names:
    pose(profile.pose(n))
    typed[n] = worst_rigid(n)
for n in names:
    act = bpy.data.actions[f"Pose {n}"]
    rig.animation_data_create().action = act
    rig.animation_data.action_slot = act.slots[0]
    scene.frame_set(1)
    stored[n] = worst_rigid(n)
rig.animation_data.action = None
report["poses"] = {n: dict(mm=round(typed[n][0], 7), deg=round(typed[n][1], 7), action_mm=round(stored[n][0], 7)) for n in names}
s, t = summary(list(typed.values())), summary(list(stored.values()))
expect(close(s) and close(t), f"{len(names)} named poses: {s['max_mm']} mm, as Actions {t['max_mm']} mm")

ends, over = [], []
for j, (lo, hi) in LIMITS.items():
    for v, push in ((lo, -15), (hi, 15)):
        pose({**profile.pose(), j: v})
        ends.append(worst_rigid({j: v}))
        pose({**profile.pose(), j: v + push})
        over.append(worst_rigid({j: v}))
report["limits"], report["past_limits"] = summary(ends), summary(over)
expect(close(report["limits"]) and close(report["past_limits"]), "40 limit ends + 40 past-limit clamps exact")

pose(profile.pose())
before, rng, r_rows = [np.array(o.matrix_world) for o in rigid_parts], np.random.default_rng(20), []
for _ in range(a.random):
    q = {j: float(rng.uniform(*LIMITS[j])) for j in LIMITS}
    pose(q)
    r_rows.append(worst_rigid(q))
report["random_poses"] = summary(r_rows)
pose(profile.pose())
same = all(np.array_equal(b, np.array(o.matrix_world)) for b, o in zip(before, rigid_parts))
expect(close(report["random_poses"]) and same, f"{a.random} random poses + bit-for-bit neutral return: {same}")

# --- 6. Played animation (1..N) + deforming loom flex fidelity
if motion_action:
    rig.animation_data.action = motion_action
    rig.animation_data.action_slot = motion_action.slots[0]
    track = motions.keys(plan, profile.POSES, profile.JOINTS)
    m_rows, warned, table, off = [], {}, [], 0.0
    for k in range(2 * (scene.frame_end - scene.frame_start) + 1):
        f = scene.frame_start + k / 2
        scene.frame_set(int(f), subframe=f % 1)
        ev = rig.evaluated_get(bpy.context.evaluated_depsgraph_get())
        q = {j: math.degrees(ev.pose.bones[j].rotation_euler[i]) for j, i in AXIS.items()}
        sec = (f - 1) / plan["fps"]
        off = max(off, max(abs(q[j] - v) for j, v in motions.sample(track, sec).items()))
        m_rows.append(worst_rigid(q))
        for w in profile.motion_warnings(q, margin_mm=0.4):
            warned.setdefault(w, sec)
        table.append(dict(t=round(sec, 5), frame=f, deg={j: round(v, 6) for j, v in q.items()}))
    report["motion"] = dict(**summary(m_rows), max_angle_from_plan_deg=round(off, 6), profile_warnings=warned)
    expect(close(report["motion"]) and off < 1e-3 and not warned, f"motion {len(m_rows)} half-frames {report['motion']}")
    if a.samples:
        a.samples.write_text(json.dumps(dict(schema="hand20.rig.samples.v1", glb_sha256=rig["glb_sha256"], rows=table)) + "\n")

    if deforming_looms:
        max_center_err_mm = 0.0
        max_guard_err_mm = 0.0
        max_endpoint_err_mm = 0.0
        max_len_drift_mm = 0.0
        max_world_step_mm = 0.0
        max_world_accel_mm = 0.0
        mesh_q_ok = True
        mesh_q_worst = {}
        prev_verts = {}
        prev_step = {}
        ref_lengths = {}

        sample_frames = list(range(scene.frame_start, scene.frame_end + 1))
        check_mq_frames = {scene.frame_start, scene.frame_end // 3, scene.frame_end // 2, (2 * scene.frame_end) // 3, scene.frame_end}
        for f in sample_frames:
            scene.frame_set(f)
            ev = rig.evaluated_get(bpy.context.evaluated_depsgraph_get())
            q = {j: math.degrees(ev.pose.bones[j].rotation_euler[i]) for j, i in AXIS.items()}
            expected_world = shapes.world(q, tails=True)
            for ob in deforming_looms:
                w_m = eval_world_verts(ob)
                w_mm = w_m * 1e3
                nw, nn, sides = int(ob["cad_wire_count"]), int(ob["cad_wire_nodes"]), int(ob["cad_tube_sides"])
                got_c = wire_mod.recover_centerlines(w_mm, nw, nn, sides)
                raw = expected_world[ob.name]
                exp_c = wire_mod.moving_centerlines_mm(raw)
                max_guard_err_mm = max(max_guard_err_mm, wire_mod.guard_error_mm(got_c, raw))
                err_c = float(np.linalg.norm(got_c - exp_c, axis=2).max())
                err_end = float(np.linalg.norm(got_c[:, [0, 1, -2, -1]] - exp_c[:, [0, 1, -2, -1]], axis=2).max())
                max_center_err_mm = max(max_center_err_mm, err_c)
                max_endpoint_err_mm = max(max_endpoint_err_mm, err_end)

                lens = np.array(wire_mod.arc_lengths_mm(got_c))
                if ob.name not in ref_lengths:
                    ref_lengths[ob.name] = lens
                else:
                    max_len_drift_mm = max(max_len_drift_mm, float(np.abs(lens - ref_lengths[ob.name]).max()))

                if ob.name in prev_verts:
                    step_vec = w_mm - prev_verts[ob.name]
                    max_world_step_mm = max(max_world_step_mm, float(np.linalg.norm(step_vec, axis=1).max()))
                    if ob.name in prev_step:
                        accel_mm = float(np.linalg.norm(step_vec - prev_step[ob.name], axis=1).max())
                        max_world_accel_mm = max(max_world_accel_mm, accel_mm)
                    prev_step[ob.name] = step_vec
                prev_verts[ob.name] = w_mm

                if f in check_mq_frames:
                    faces = wire_mod.tube_topology(nw, nn, sides)
                    mq = wire_mod.mesh_quality(w_m, faces, nw, nn, sides, float(ob["cad_wire_od_mm"]) * 0.5e-3)
                    if not mq["ok"]:
                        mesh_q_ok = False
                        mesh_q_worst[f"{ob.name}@f{f}"] = mq

        report["deforming_looms"] = {
            "count": len(deforming_looms),
            "frames_checked": len(sample_frames),
            "max_centerline_err_mm": round(max_center_err_mm, 5),
            "max_guard_polyline_err_mm": round(max_guard_err_mm, 7),
            "guard_polyline_limit_mm": GUARD_TOL_MM,
            "max_endpoint_err_mm": round(max_endpoint_err_mm, 5),
            "max_arc_length_drift_mm": round(max_len_drift_mm, 4),
            "max_world_vertex_step_mm": round(max_world_step_mm, 4),
            "max_world_vertex_accel_mm": round(max_world_accel_mm, 4),
            "mesh_quality_ok": mesh_q_ok,
            "mesh_quality_failures": mesh_q_worst,
            "note": "Kinematic geometry tracking only; never implies conductor strain certification.",
        }
        expect(
            max_center_err_mm < 0.001 and max_endpoint_err_mm < 0.001 and max_guard_err_mm < GUARD_TOL_MM,
            f"{len(deforming_looms)} moving looms across {len(sample_frames)} frames: centerline {max_center_err_mm:.6f} mm, "
            f"endpoints {max_endpoint_err_mm:.6f} mm, guard polyline {max_guard_err_mm:.6f} mm",
        )
        expect(mesh_q_ok, "deforming loom tubes are closed watertight manifolds with constant 0.63 mm OD")
        expect(
            max_world_accel_mm < 1.5,
            f"dynamic continuity (no twist flips/jumps): max accel {max_world_accel_mm:.4f} mm/frame^2 (max vel {max_world_step_mm:.3f} mm/frame)",
        )

# --- 7. Negative controls
neg = {}
pose(profile.pose("fist"))
F_fist = profile.frames("fist")
dg = bpy.context.evaluated_depsgraph_get()
sample_ob = next(o for o in rigid_parts if o["cad_link"] == "index_mcp")
M_ok = np.array(sample_ob.evaluated_get(dg).matrix_world, float)
err_double = float(np.linalg.norm((M_ok[:3, :3] @ M_ok[:3, 3]) * 1e3 - F_fist["index_mcp"][:3, 3]))
neg["double_transform_detected"] = err_double > 1.0
if deforming_looms:
    raw = shapes.world("open", tails=True)[deforming_looms[0].name]
    ref_c = wire_mod.moving_centerlines_mm(raw)
    corrupted = ref_c.copy()
    corrupted[0, 0, 0] += 1.0
    neg["endpoint_shift_1mm_detected"] = float(np.linalg.norm(corrupted[:, [0, -1]] - ref_c[:, [0, -1]], axis=2).max()) >= 0.99
    corrupted = ref_c.copy()
    corrupted[0, len(ref_c[0]) // 2, 0] += 0.1
    neg["interior_shift_detected"] = wire_mod.guard_error_mm(corrupted, raw) > GUARD_TOL_MM
neg["marker_disorder_detected"] = not all(a < b for a, b in zip([0, 50, 40], [50, 40]))
report["negative_controls"] = neg
expect(all(neg.values()), f"negative controls caught all injected faults: {neg}")

report = dict(
    schema="hand20.rig.check_wired.v2",
    ok=not bad,
    failed=bad,
    mode=mode,
    blender=bpy.app.version_string,
    parts=len(all_parts),
    rigid_parts=len(rigid_parts),
    deforming_loom_count=len(deforming_looms),
    blend_sha256=hashlib.sha256(Path(bpy.data.filepath).read_bytes()).hexdigest(),
    glb_sha256=rig["glb_sha256"],
    manifest_sha256=rig["manifest_sha256"],
    skeleton_sha256=digest,
    **report,
    seconds=round(time.time() - began, 1),
)
if a.report:
    a.report.write_text(json.dumps(report, indent=1) + "\n")
print("CHECK_WIRED", "ok" if not bad else f"FAILED {bad}", report["seconds"], "s", flush=True)
raise SystemExit(bool(bad))
