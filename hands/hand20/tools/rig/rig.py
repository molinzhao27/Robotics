"""Build an editable Blender rig from one strict HAND20 export (355 rigid, 412 wired, 416 working hand).

Clean neutral at open (frame 0): opening the .blend shows the exact neutral CAD
pose (`0.0 deg` on all 20 axes, all 15 deforming crossing looms at Basis neutral).
Pressing Play (frames 1..N) plays the verified staged motion with synchronized
20-axis FK and real `slim.wiring.shapes` Absolute Shape Key loom deformation.
Zero drivers, scripts, add-ons, external links, or staging paths.
"""
from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path

import bpy
import numpy as np
from mathutils import Matrix

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.dont_write_bytecode = True
import finishes  # noqa: E402
import guard_bridge  # noqa: E402
import hand  # noqa: E402
import motion as motions  # noqa: E402
import wires as wire_mod  # noqa: E402

CORE = ("finger", "thumb", "palm", "drive")
WIRED_GROUPS = (*CORE, "electronics")
WORKING_CUPS = frozenset((
    "plate_index_dip_cup",
    "plate_middle_dip_cup",
    "plate_ring_dip_cup",
    "plate_little_dip_cup",
))
FLIP = np.diag([-1.0, 1.0, -1.0, 1.0])
COLOURS = dict(index="THEME04", middle="THEME03", ring="THEME09", little="THEME01", thumb="THEME06")
BONE = 0.014
TUBE_SIDES = 10

README = """HAND20 Slim, editable {parts}-part {mode} rig

Opens at clean NEUTRAL (frame 0). {motion}
Select 'HAND20 rig', Pose Mode, pick a ring and press R to pose any of the 20 axes.
Exact values: sidebar (N) > Item > Rotation, in degrees (Swing = Z, Bend = X).
Named poses are stored as Actions ('Pose open', 'Pose pinch_index', 'Pose fist', etc.).

VISIBILITY TOGGLE: Hide 'Electronics fixed' and 'Harness looms' collections to
view the exposed 355-part rigid mechanism separately.

LIMITATIONS: Kinematic CAD visualization only — NOT a motor controller, time law,
load case, or conductor strain certification. Joint limits alone do not prevent
self-collision; use verified staged paths (slim.reach.get_path) between poses.
"""
WORKING_README = """
WORKING HAND: the bare mechanism with four cast fingertip cups, in their own
collection 'Cast fingertip cups (4)'. The cups are rigid here and are the original
stock pads of this export. The pinch poses are PRECONTACT: the two pads stop a
fraction of a millimetre apart. No contact force, pad squash or grip is shown.
"""


def readme(parts, mode, plan, working):
    motion = f"Press Spacebar (frames 1..end) to play:\n{plan['name']}." if plan else "No motion is stored."
    return README.format(parts=parts, mode=mode, motion=motion) + (WORKING_README if working else "")


def collection(name, parent=None):
    out = bpy.data.collections.new(name)
    (parent or bpy.context.scene.collection).children.link(out)
    return out


def widget(axis, where):
    """Ring around a joint axis with a pointer along the finger, in bone axes."""
    r, n = 0.0118, 48
    ring = [(math.cos(2 * math.pi * i / n) * r, math.sin(2 * math.pi * i / n) * r) for i in range(n)]
    flat = [*ring, (0, r), (0, r + 0.005), (-0.0015, r + 0.003), (0.0015, r + 0.003)]
    verts = [(where, y, z) if axis == 0 else (z, y, where) for z, y in flat]
    verts += [(0, 0, 0), (where * 1.25, 0, 0) if axis == 0 else (0, 0, where * 1.25)]
    edges = [(i, (i + 1) % n) for i in range(n)] + [(n, n + 1), (n + 1, n + 2), (n + 1, n + 3), (n + 4, n + 5)]
    return verts, edges


def armature(H, home):
    data = bpy.data.armatures.new("HAND20 rig")
    rig = bpy.data.objects.new("HAND20 rig", data)
    home.objects.link(rig)
    bpy.context.view_layer.objects.active = rig
    rig.select_set(True)
    bpy.ops.object.mode_set(mode="EDIT")
    for name, frame in H.neutral.items():
        b = data.edit_bones.new(name)
        M = Matrix(frame @ FLIP)
        b.head, b.tail = M.translation, M.translation + M.col[1].to_3d() * BONE
        b.align_roll(M.col[2].to_3d())
    for j in H.joints:
        data.edit_bones[j.name].parent = data.edit_bones[j.parent]
    bpy.ops.object.mode_set(mode="OBJECT")

    shapes = collection("Rig widgets", home)
    shapes.hide_viewport = shapes.hide_render = True
    made = {}
    for key, axis, where in (("bend", 0, -0.0128), ("swing", 2, -0.0128)):
        mesh = bpy.data.meshes.new(f"Ring {key}")
        v, e = widget(axis, where)
        mesh.from_pydata(v, e, [])
        made[key] = bpy.data.objects.new(f"Ring {key}", mesh)
        shapes.objects.link(made[key])
    groups = {d: data.collections.new(d) for d in dict.fromkeys(j.digit for j in H.joints)}
    data.collections.new("fixed").assign(data.bones["palm"])
    for pb in rig.pose.bones:
        pb.rotation_mode = "XYZ"
        pb.lock_location = pb.lock_scale = pb.lock_rotation = (True,) * 3
    data.bones["palm"].hide_select = True
    for j in H.joints:
        pb, axis = rig.pose.bones[j.name], 2 if j.axis == hand.SWING else 0
        pb.lock_rotation[axis] = False
        limit = pb.constraints.new("LIMIT_ROTATION")
        limit.name, limit.owner_space, limit.use_transform_limit = "Joint limits", "LOCAL", True
        limit.use_legacy_behavior = False
        for i, a in enumerate("xyz"):
            lo, hi = j.limits if i == axis else (0.0, 0.0)
            setattr(limit, f"use_limit_{a}", True)
            setattr(limit, f"min_{a}", math.radians(lo))
            setattr(limit, f"max_{a}", math.radians(hi))
        pb["axis"], pb["limits_degrees"] = "XYZ"[axis], list(j.limits)
        pb.custom_shape = made["swing" if axis == 2 else "bend"]
        pb.use_custom_shape_bone_size = False
        pb.color.palette = data.bones[j.name].color.palette = COLOURS.get(j.digit, "THEME10")
        groups[j.digit].assign(data.bones[j.name])
    rig.show_in_front = True
    data.show_names = False
    return rig


def _parent_to_bone(ob, rig, bone_name):
    ob.parent, ob.parent_type, ob.parent_bone = rig, "BONE", bone_name
    ob.matrix_parent_inverse = Matrix(FLIP) @ Matrix.Translation((0, -rig.data.bones[bone_name].length, 0))


def add_rigid_part(H, row, rig, material, home):
    """Add one rigid part in its link frame."""
    v, f = H.meshes[row["name"]]
    mesh = bpy.data.meshes.new(row["name"])
    mesh.from_pydata(v.tolist(), [], f.tolist())
    finishes.attributes(mesh, v, H, row)
    mesh.polygons.foreach_set("use_smooth", np.ones(len(f), bool))
    mesh.set_sharp_from_angle(angle=math.radians(30))
    mesh.materials.append(material)
    ob = bpy.data.objects.new(row["name"], mesh)
    shade = ob.modifiers.new("Shading normals", "WEIGHTED_NORMAL")
    shade.mode, shade.keep_sharp = "FACE_AREA_WITH_ANGLE", True
    _parent_to_bone(ob, rig, row["link"])
    ob.hide_select = True
    for key in ("link", "group", "material", "process", "stl_sha256"):
        ob[f"cad_{key}"] = row[key]
    if row.get("sku"):
        ob["cad_sku"] = row["sku"]
    if row["meta"].get("role"):
        ob["cad_role"] = row["meta"]["role"]
    ob["cad_deformable"] = False
    home.objects.link(ob)
    return ob


def curves(action):
    """F-curves of the only slot of an action."""
    strip = action.layers[0].strips[0]
    return strip.channelbag(action.slots[0]).fcurves


def add_deforming_loom(H, row, rig, material, home, project_root, plan, poses):
    """Build one 4-conductor deforming crossing loom from real slim.wiring.shapes centerlines.

    Basis (key 0, frame 0) is exact neutral (0.0 deg). Active motion frames (1..N)
    are appended as Absolute Shape Keys (`use_relative=False`, keyed `eval_time`).
    Parented to `j_a.parent` so upstream FK comes from the armature with zero double transform.
    """
    if str(project_root) not in sys.path:
        sys.path.insert(0, str(project_root))
    from slim.profile import drive_frame  # noqa: E402
    from slim.wiring import routes, shapes  # noqa: E402

    crosses = row["meta"]["crosses"]
    j_a = H.joints_by_name[crosses]
    parent_bone = j_a.parent
    radius_m = float(row["meta"].get("wire_od_mm", routes.OD)) * 0.5e-3

    F_drive0 = drive_frame(crosses, "neutral").copy()
    F_drive0[:3, 3] *= 1e-3
    T_parent_from_drive = np.linalg.inv(H.neutral[parent_bone]) @ F_drive0
    ref_normal = T_parent_from_drive[:3, 0]

    def local_lines(angle_deg: float) -> np.ndarray:
        raw = shapes._tails(shapes.crossing(crosses, float(angle_deg)))
        drive_m = wire_mod.moving_centerlines_mm(raw) * 1e-3
        return drive_m @ T_parent_from_drive[:3, :3].T + T_parent_from_drive[:3, 3]

    neutral_lines = local_lines(0.0)
    n_wires, n_nodes, _ = neutral_lines.shape
    if n_wires != routes.WIRES:
        raise ValueError(f"{crosses}: wire count differs from the solved route")
    neutral_verts = wire_mod.sweep_tubes(neutral_lines, radius_m, ref_normal, sides=TUBE_SIDES)
    faces = wire_mod.tube_topology(n_wires, n_nodes, sides=TUBE_SIDES)

    mesh = bpy.data.meshes.new(row["name"])
    mesh.from_pydata(neutral_verts.tolist(), [], faces.tolist())
    mesh.polygons.foreach_set("use_smooth", np.ones(len(faces), bool))
    mesh.materials.append(material)

    ob = bpy.data.objects.new(row["name"], mesh)
    _parent_to_bone(ob, rig, parent_bone)
    ob.hide_select = True
    for key in ("link", "group", "material", "process", "stl_sha256"):
        ob[f"cad_{key}"] = row[key]
    ob["cad_role"] = "loom"
    ob["cad_crosses"] = crosses
    ob["cad_parent_bone"] = parent_bone
    ob["cad_deformable"] = True
    ob["cad_wire_od_mm"] = float(row["meta"].get("wire_od_mm", routes.OD))
    ob["cad_wire_count"] = n_wires
    ob["cad_wire_nodes"] = n_nodes
    ob["cad_wire_arc_steps"] = wire_mod.ARC_STEPS
    ob["cad_tube_sides"] = TUBE_SIDES
    home.objects.link(ob)

    if plan and poses:
        fps, seconds = plan["fps"], plan["seconds"]
        track = motions.keys(plan, poses, [j.name for j in H.joints])
        key_frames = wire_mod.select_crossing_frames(track, crosses, fps, seconds)

        # Key 0 = Basis (neutral at frame 0), keys 1..K = motion frames 1..N
        ob.shape_key_add(name="Basis", from_mix=False)
        sk = mesh.shape_keys
        sk.use_relative = False
        sk.key_blocks[0].interpolation = "KEY_LINEAR"
        sk.key_blocks[0].data.foreach_set("co", neutral_verts.astype("f4").ravel())

        for f in key_frames:
            q_deg = motions.sample(track, (f - 1) / fps)[crosses]
            lines = local_lines(q_deg)
            if lines.shape != neutral_lines.shape:
                raise ValueError(f"{crosses}: wire topology changed at frame {f}")
            verts = wire_mod.sweep_tubes(lines, radius_m, ref_normal, sides=TUBE_SIDES)
            kb = ob.shape_key_add(name=f"f{f:04d}", from_mix=False)
            kb.interpolation = "KEY_LINEAR"
            kb.data.foreach_set("co", verts.astype("f4").ravel())

        # Frame 0 -> Basis (neutral); frames 1..N -> active motion shape keys
        sk.eval_time = sk.key_blocks[0].frame
        sk.keyframe_insert("eval_time", frame=0)
        for idx, f in enumerate(key_frames, start=1):
            sk.eval_time = sk.key_blocks[idx].frame
            sk.keyframe_insert("eval_time", frame=f)
        for fc in curves(sk.animation_data.action):
            for i_kp, kp in enumerate(fc.keyframe_points):
                # Constant jump from frame 0 (neutral rest) to frame 1 (motion start), linear thereafter
                kp.interpolation = "CONSTANT" if i_kp == 0 else "LINEAR"
            fc.update()
        ob["cad_shape_key_frames"] = json.dumps(key_frames)

    return ob


def use_action(rig, action):
    ad = rig.animation_data or rig.animation_data_create()
    ad.action = action
    if action and action.slots:
        ad.action_slot = action.slots[0]


def add_poses(H, rig, poses):
    """One single-frame Action per named pose, kept in the file and marked for the pose library."""
    for name, q in poses.items():
        action = bpy.data.actions.new(f"Pose {name}")
        action.use_fake_user = True
        use_action(rig, action)
        for j in H.joints:
            pb, axis = rig.pose.bones[j.name], "XYZ".index(rig.pose.bones[j.name]["axis"])
            if not j.limits[0] - 1e-6 <= q[j.name] <= j.limits[1] + 1e-6:
                raise ValueError(f"pose {name}: {j.name} is outside its limits")
            pb.rotation_euler[axis] = math.radians(q[j.name])
            pb.keyframe_insert("rotation_euler", index=axis, frame=1, group=j.digit)
        action.asset_mark()
        action.asset_data.description = "End pose only. Use slim.reach.get_path for staged transitions."
    use_action(rig, None)
    for pb in rig.pose.bones:
        pb.rotation_euler = (0, 0, 0)


def add_motion(H, rig, plan, poses):
    """Editable keys: frame 0 = clean neutral, frames 1..N = verified staged motion + timeline markers."""
    scene, fps = bpy.context.scene, plan["fps"]
    action = bpy.data.actions.new("Motion proof")
    action.use_fake_user = True
    use_action(rig, action)
    track = motions.keys(plan, poses, [j.name for j in H.joints])
    for j in H.joints:
        pb, axis = rig.pose.bones[j.name], "XYZ".index(rig.pose.bones[j.name]["axis"])
        # Frame 0: clean neutral
        pb.rotation_euler[axis] = 0.0
        pb.keyframe_insert("rotation_euler", index=axis, frame=0, group=j.digit)
        # Frames 1..N: staged motion keys
        for t, deg in track[j.name]:
            if not j.limits[0] - 1e-6 <= deg <= j.limits[1] + 1e-6:
                raise ValueError(f"{j.name} = {deg} is outside its limits")
            pb.rotation_euler[axis] = math.radians(deg)
            pb.keyframe_insert("rotation_euler", index=axis, frame=1 + t * fps, group=j.digit)
    for fc in curves(action):
        k = fc.keyframe_points
        for i, p in enumerate(k):
            if i == 0:
                p.interpolation = "CONSTANT"
                continue
            before = (p.co.x - k[i - 1].co.x) / 3 if i > 1 else 1.0
            after = (k[i + 1].co.x - p.co.x) / 3 if i + 1 < len(k) else 1.0
            p.interpolation, p.handle_left_type, p.handle_right_type = "BEZIER", "FREE", "FREE"
            p.handle_left, p.handle_right = (p.co.x - before, p.co.y), (p.co.x + after, p.co.y)
        fc.update()

    scene.render.fps, scene.frame_start = fps, 1
    scene.frame_end = round(plan["seconds"] * fps)
    rig["motion"] = json.dumps(plan)

    # Chronological timeline markers for frame 0 (neutral) and every staged waypoint knot
    scene.timeline_markers.clear()
    scene.timeline_markers.new("neutral", frame=0)
    used_frames = {0}
    if plan.get("segments"):
        first_seg = plan["segments"][0]
        f0 = 1
        scene.timeline_markers.new(first_seg["from"], frame=f0)
        used_frames.add(f0)
        for seg in plan["segments"]:
            f_end = int(round(1 + seg["t"][1] * fps))
            while f_end in used_frames:
                f_end += 1
            scene.timeline_markers.new(seg["to"], frame=f_end)
            used_frames.add(f_end)
    return action


def interface():
    """Open ready to inspect/pose: solid material preview through camera, sidebar open, zero remembered paths."""
    for screen in bpy.data.screens:
        for area in screen.areas:
            for space in area.spaces:
                if space.type == "VIEW_3D":
                    space.shading.type = "SOLID"
                    space.shading.color_type = "MATERIAL"
                    space.shading.light = "STUDIO"
                    space.shading.studio_light = "studio.sl"
                    space.shading.show_specular_highlight = True
                    space.shading.show_cavity = True
                    space.clip_start, space.clip_end, space.show_region_ui = 0.001, 20.0, True
                    space.overlay.show_extras = False
                    if space.region_3d:
                        space.region_3d.view_perspective = "CAMERA"
                elif space.type == "FILE_BROWSER" and space.params:
                    space.params.directory = b"x" * 200
                    space.params.directory = b"//"


def build(export, mode="wired", plan=None, poses=None, project_root=None, studio=True, *, allow_unqualified_kinematic=False, bare_inventory=None):
    """Rig one shipping export in an empty Blender. Opens cleanly at frame 0 (neutral)."""
    if mode not in ("rigid", "wired"):
        raise ValueError(f"mode must be 'rigid' or 'wired', got {mode!r}")
    groups = CORE if mode == "rigid" else WIRED_GROUPS
    H = hand.load(export)
    working_export = H.manifest.get("variant") == "working"
    is_working = working_export and mode == "wired"
    if project_root is None and (working_export or plan is not None):
        raise ValueError("--project is required for a working hand or staged motion")
    if plan is not None and (plan.get("skeleton_sha256") != H.manifest["skeleton_sha256"]
                             or not plan.get("inventory_sha256")):
        raise ValueError("missing or stale motion pins. Generate a fresh staged_motion.py plan")
    guard_info = None
    if project_root is not None:
        # Fail closed on stale/unpinned/tampered geometry or tampered/refused clip waypoints
        guard_info = guard_bridge.verify_export_against_inventory(
            H.manifest, project_root, bare_inventory=bare_inventory, manifest_sha256=H.manifest_sha256
        )
        # A working hand plays checked paths only. verify_motion_plan refuses a plan without path ids.
        if plan is not None:
            plan_guard = "working" if working_export else "plate"
            guard_bridge.verify_motion_plan(
                plan,
                project_root,
                allow_kinematic_unqualified=allow_unqualified_kinematic,
                guard=plan_guard,
            )
    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene = bpy.context.scene
    units = scene.unit_settings
    units.system, units.scale_length, units.length_unit = "METRIC", 1.0, "MILLIMETERS"
    units.system_rotation = "DEGREES"

    top = collection("HAND20 Slim" if H.manifest.get("profile") == "slim" else "HAND20")
    rig = armature(H, top)
    mech_col = collection("Mechanism (355)", top)
    elec_col = collection("Electronics fixed", top) if mode == "wired" else None
    loom_col = collection("Harness looms", top) if mode == "wired" else None
    cups_col = collection("Cast fingertip cups (4)", top) if is_working else None

    library, homes, parts, left = finishes.Library(), {}, [], []
    deforming_count = 0
    for row in H.parts:
        if is_working and row["group"] == "mechanical" and row["name"] in WORKING_CUPS:
            if row["pose_mode"] != "rigid":
                raise ValueError(f"{row['name']} deforms with the pose, a bone cannot carry it")
            parts.append(add_rigid_part(H, row, rig, library.pick(row), cups_col))
            continue
        if row["group"] not in groups:
            left.append(row["name"])
            continue
        if row["group"] in CORE:
            if row["pose_mode"] != "rigid":
                raise ValueError(f"{row['name']} deforms with the pose, a bone cannot carry it")
            home = homes.setdefault(row["group"], None) or collection(f"Parts {row['group']}", mech_col)
            homes[row["group"]] = home
            parts.append(add_rigid_part(H, row, rig, library.pick(row), home))
        else:
            role = row["meta"].get("role")
            if role == "loom" and row["meta"].get("crosses"):
                if project_root is None:
                    raise ValueError("--project is required to build deforming crossing looms")
                home = homes.setdefault("loom_deforming", None) or collection("Joint looms deforming", loom_col)
                homes["loom_deforming"] = home
                parts.append(add_deforming_loom(H, row, rig, library.pick(row), home, project_root, plan, poses))
                deforming_count += 1
            elif role == "loom":
                home = homes.setdefault("loom_fixed", None) or collection("Palm looms fixed", loom_col)
                homes["loom_fixed"] = home
                parts.append(add_rigid_part(H, row, rig, library.pick(row), home))
            elif role == "rear tap":
                home = homes.setdefault("motor_taps", None) or collection("Motor taps", elec_col)
                homes["motor_taps"] = home
                parts.append(add_rigid_part(H, row, rig, library.pick(row), home))
            else:
                home = homes.setdefault("board_band", None) or collection("Board and band", elec_col)
                homes["board_band"] = home
                parts.append(add_rigid_part(H, row, rig, library.pick(row), home))

    missing = set(CORE) - set(homes)
    if missing:
        raise ValueError(f"the export has no {sorted(missing)} parts")
    if is_working and (left or {o.name for o in cups_col.objects} != WORKING_CUPS):
        raise ValueError(f"working hand is not complete: left out {left}, cups {[o.name for o in cups_col.objects]}")

    for key in ("schema", "skeleton_sha256", "variant", "pose"):
        rig[key] = H.manifest[key]
    rig["rig_mode"] = mode
    rig["glb_sha256"], rig["manifest_sha256"] = H.glb_sha256, H.manifest_sha256
    rig["parts"], rig["deforming_looms"], rig["left_out"] = len(parts), deforming_count, json.dumps(left)
    if guard_info is not None:
        rig["inventory_sha256"] = guard_info["inventory_sha256"]
        # The rigid view of a working hand has no cups, wires or boards, so the audit does not cover it.
        partial = working_export and not is_working
        rig["qualification_boundary"] = (
            "working_hand_rigid_subset_not_assured" if partial else guard_info["qualification_boundary"]
        )
        rig["working_assured"] = bool(guard_info.get("working_assured", False)) and not partial
        rig["plate_assured"] = bool(guard_info["plate_assured"])
        rig["motor_approval"] = False

    if poses:
        add_poses(H, rig, poses)
    if studio:
        finishes.studio(collection("Studio"), plan)
    if plan:
        add_motion(H, rig, plan, poses)
        scene.frame_set(0)  # Clean neutral at open!

    bpy.data.texts.new("READ ME").write(readme(len(parts), mode, plan, is_working))
    bpy.context.view_layer.objects.active = rig
    rig.select_set(True)
    bpy.ops.object.mode_set(mode="POSE")
    interface()
    print(
        f"RIG [{mode}] {len(parts)} parts ({deforming_count} deforming looms), "
        f"{len(H.joints)} axes, frames {scene.frame_start}..{scene.frame_end}, "
        f"open_frame={scene.frame_current}, markers={len(scene.timeline_markers)}, unmapped={library.unmapped}",
        flush=True,
    )
    return H, rig, parts


def read_poses(path, joints):
    """Named poses from slim/architecture/profile.json, plus neutral (order-independent)."""
    named = json.loads(Path(path).read_text())["poses"]
    joint_names = {j.name for j in joints}
    out = {"neutral": {name: 0.0 for name in sorted(joint_names)}}
    for name, rows in named.items():
        if set(rows) == joint_names:
            out[name] = {k: float(rows[k]) for k in sorted(joint_names)}
            continue
        vec = {}
        for digit, kinds in hand.CHAINS.items():
            if digit not in rows:
                raise ValueError(f"pose {name!r} missing digit {digit!r}")
            vals = rows[digit]
            if len(vals) != len(kinds):
                raise ValueError(f"pose {name!r} digit {digit!r}: expected {len(kinds)} values, got {len(vals)}")
            for kind, val in zip(kinds, vals, strict=True):
                jname = f"{digit}_{kind}"
                if jname not in joint_names:
                    raise ValueError(f"pose {name!r} references unknown joint {jname!r}")
                vec[jname] = float(val)
        if set(vec) != joint_names:
            raise ValueError(f"pose {name!r} does not cover all {len(joint_names)} joints")
        out[name] = vec
    return out


def main():
    p = argparse.ArgumentParser(prog="rig.py")
    p.add_argument("--export", type=Path, required=True, help="strict neutral export directory")
    p.add_argument("--out", type=Path, required=True, help=".blend to write")
    p.add_argument("--mode", choices=("rigid", "wired"), default="wired")
    p.add_argument("--project", type=Path, help="HAND20 source root (required for wired mode)")
    p.add_argument("--poses", type=Path, default=HERE.parents[1] / "slim/architecture/profile.json")
    p.add_argument("--motion", type=Path, help="fresh staged_motion.py plan pinned to the export and selected guard")
    p.add_argument("--allow-unqualified-kinematic", action="store_true",
                   help="explicitly opt in to kinematic-only study of allowlist-refused transitions")
    p.add_argument("--bare-inventory", type=Path, default=None,
                   help="companion 412-part bare_inventory.json pinned via guard_bridge.py pin-bare")
    a = p.parse_args(sys.argv[sys.argv.index("--") + 1:])
    poses = read_poses(a.poses, hand.load(a.export).joints)
    build(
        a.export,
        mode=a.mode,
        plan=motions.load(a.motion) if a.motion else None,
        poses=poses,
        project_root=a.project,
        allow_unqualified_kinematic=a.allow_unqualified_kinematic,
        bare_inventory=a.bare_inventory,
    )
    a.out.parent.mkdir(parents=True, exist_ok=True)
    bpy.context.preferences.filepaths.save_version = 0
    bpy.ops.wm.save_as_mainfile(filepath=str(a.out.resolve()), compress=True, relative_remap=False)
    print("RIG saved", a.out.name, hand.sha256(a.out))


if __name__ == "__main__":
    main()
