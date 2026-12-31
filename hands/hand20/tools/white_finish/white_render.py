"""Apply exact fingertip warm-white finish to all 40 structural parts of HAND20 416 working rig
and render preview + studio presentation shots in Blender 5.3.1 / Cycles.

Presentation/shading ONLY — zero CAD, mesh, vertex, armature, or actuator transform edits.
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
from mathutils import Matrix, Vector

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.dont_write_bytecode = True

import role_map  # noqa: E402

# Shot definitions (camera angles in rig238 upright hand frame:
# az=0 dorsal (+Z), az=90 radial/thumb side (+X, along finger flex axes), az=180 palm (-Z))
SHOTS = {
    "preview": dict(
        filename="preview.png",
        frame=1,  # open pose
        azimuth=140.0,
        elevation=7.0,
        target=(-0.004, 0.088, -0.016),
        distance=1.06,
        lens=145.0,
        fstop=22.0,
        size=(1080, 1350),
        samples=48,
        exposure=0.05,
        label="Fast preview (open, 3/4 palm/mechanism, existing studio lighting)",
    ),
    "hero_three_quarter": dict(
        filename="hero_three_quarter.png",
        frame=1,  # open pose
        azimuth=142.0,
        elevation=7.0,
        target=(-0.004, 0.088, -0.016),
        distance=1.08,
        lens=148.0,
        fstop=22.0,
        size=(1600, 2000),
        samples=128,
        exposure=0.05,
        label="Studio hero three-quarter (open, 1600x2000)",
    ),
    "side_index_ok": dict(
        filename="side_index_ok.png",
        frame=73,  # contact_index / pinch_index pose (tips just meet)
        azimuth=94.0,
        elevation=4.0,
        target=(-0.002, 0.090, -0.014),
        distance=1.08,
        lens=150.0,
        fstop=22.0,
        size=(1600, 2000),
        samples=128,
        exposure=0.05,
        label="Side index OK looking along flex axes (frame 73 pinch_index, 1600x2000)",
    ),
    "palm_view": dict(
        filename="palm_view.png",
        frame=1,  # open pose
        azimuth=180.0,
        elevation=5.0,
        target=(-0.002, 0.088, -0.016),
        distance=1.10,
        lens=148.0,
        fstop=22.0,
        size=(1600, 2000),
        samples=128,
        exposure=0.05,
        label="Palm-facing studio view (open, 1600x2000)",
    ),
}


def _direction(azimuth_deg: float, elevation_deg: float) -> Vector:
    a, e = math.radians(azimuth_deg), math.radians(elevation_deg)
    return Vector((math.sin(a) * math.cos(e), math.sin(e), math.cos(a) * math.cos(e)))


def _mesh_geometry_digest(ob) -> tuple[str, list[float]]:
    """Hash local vertex coordinates (float32) + flattened 4x4 matrix_world."""
    me = ob.data
    n = len(me.vertices)
    coords = np.empty(n * 3, dtype=np.float32)
    me.vertices.foreach_get("co", coords)
    h = hashlib.sha256(coords.tobytes()).hexdigest()
    mat = [float(v) for row in ob.matrix_world for v in row]
    return h, mat


def _find_fingertip_white_material():
    """Retrieve the exact warm-white fingertip material from plate_index_dip_cup."""
    ref = bpy.data.objects.get("plate_index_dip_cup")
    if ref is None or not ref.data.materials:
        raise RuntimeError("Missing reference fingertip object 'plate_index_dip_cup' or its material")
    mat = ref.data.materials[0]
    bsdf = next((n for n in mat.node_tree.nodes if n.type == "BSDF_PRINCIPLED"), None)
    if bsdf is None:
        raise RuntimeError(f"Reference fingertip material {mat.name!r} has no BSDF_PRINCIPLED node")
    rgba = [round(float(v), 6) for v in bsdf.inputs["Base Color"].default_value]
    # Verify all 5 existing fingertips share this exact material / color
    for fname in sorted(role_map.EXISTING_FINGERTIP_WHITE):
        fob = bpy.data.objects.get(fname)
        if fob is None or not fob.data.materials:
            raise RuntimeError(f"Missing fingertip object/material: {fname}")
        fmat = fob.data.materials[0]
        fbsdf = next(n for n in fmat.node_tree.nodes if n.type == "BSDF_PRINCIPLED")
        frgba = [round(float(v), 6) for v in fbsdf.inputs["Base Color"].default_value]
        if max(abs(a - b) for a, b in zip(rgba, frgba)) > 1e-4:
            raise RuntimeError(f"Fingertip color mismatch on {fname}: {frgba} vs {rgba}")
    return mat, rgba


def apply_white_structural_finish() -> dict:
    """Apply exact fingertip warm-white shader to the 40 structural parts; audit all 416 parts."""
    scene = bpy.context.scene
    scene.frame_set(0)
    bpy.context.view_layer.update()

    cad_objs = sorted(
        (ob for ob in bpy.data.objects if "cad_link" in ob and ob.type == "MESH"),
        key=lambda o: o.name,
    )
    part_names = [ob.name for ob in cad_objs]
    audit = role_map.audit_part_names(part_names)
    if not audit["ok"]:
        raise RuntimeError(
            f"Role-map audit failed: total={audit['total_parts']} "
            f"missing={audit['missing_expected_white']} unowned={audit['unowned_parts']}"
        )

    pre_state = {ob.name: _mesh_geometry_digest(ob) for ob in cad_objs}
    white_mat, white_rgba = _find_fingertip_white_material()

    reassigned = []
    kept = []
    mat_counts_before = {}
    mat_counts_after = {}

    for ob in cad_objs:
        old_mname = ob.data.materials[0].name if ob.data.materials else "<none>"
        mat_counts_before[old_mname] = mat_counts_before.get(old_mname, 0) + 1
        action, bucket = role_map.classify_part_name(ob.name)
        if action == "structural_to_white":
            ob.data.materials.clear()
            ob.data.materials.append(white_mat)
            reassigned.append({"name": ob.name, "bucket": bucket, "previous_material": old_mname})
        else:
            kept.append({"name": ob.name, "action": action, "bucket": bucket, "material": old_mname})
        new_mname = ob.data.materials[0].name if ob.data.materials else "<none>"
        mat_counts_after[new_mname] = mat_counts_after.get(new_mname, 0) + 1

    bpy.context.view_layer.update()

    # Prove ZERO geometry or transform changes across all 416 parts
    vertex_hash_mismatches = []
    max_matrix_delta = 0.0
    for ob in cad_objs:
        h_before, m_before = pre_state[ob.name]
        h_after, m_after = _mesh_geometry_digest(ob)
        if h_before != h_after:
            vertex_hash_mismatches.append(ob.name)
        delta = max(abs(a - b) for a, b in zip(m_before, m_after))
        if delta > max_matrix_delta:
            max_matrix_delta = delta

    if vertex_hash_mismatches or max_matrix_delta > 0.0:
        raise RuntimeError(
            f"Geometry/transform integrity failed: vertex_mismatches={vertex_hash_mismatches}, "
            f"max_matrix_delta={max_matrix_delta}"
        )

    return {
        "schema": "hand20.white244.audit.v1",
        "blender_version": bpy.app.version_string,
        "warm_white_material_name": white_mat.name,
        "warm_white_base_color_linear_rgba": white_rgba,
        "role_audit": {k: v for k, v in audit.items() if k != "role_map"},
        "geometry_integrity": {
            "parts_checked": len(cad_objs),
            "vertex_hash_mismatches": 0,
            "max_world_matrix_delta": max_matrix_delta,
            "cad_transforms_unchanged": True,
        },
        "material_counts_before": dict(sorted(mat_counts_before.items())),
        "material_counts_after": dict(sorted(mat_counts_after.items())),
        "reassigned_structural_parts": reassigned,
    }


def _softbox(home, name, azimuth, elevation, distance, size, watts, tint, target, feather=0.36):
    light = bpy.data.lights.new(name, "AREA")
    light.shape, light.size, light.size_y = "RECTANGLE", *size
    light.energy, light.color = watts, tint
    if light.node_tree is None:
        light.use_nodes = True
    nodes, links = light.node_tree.nodes, light.node_tree.links
    nodes.clear()
    split = nodes.new("ShaderNodeSeparateXYZ")
    links.new(nodes.new("ShaderNodeNewGeometry").outputs["Parametric"], split.inputs[0])
    level = nodes.new("ShaderNodeMath")
    level.operation = "MULTIPLY"
    for axis in (0, 1):
        edge, ease = nodes.new("ShaderNodeMath"), nodes.new("ShaderNodeMapRange")
        edge.operation, edge.inputs[1].default_value = "PINGPONG", 0.5
        ease.interpolation_type = "SMOOTHSTEP"
        ease.inputs[2].default_value, ease.inputs[3].default_value = feather, 0.05
        links.new(split.outputs[axis], edge.inputs[0])
        links.new(edge.outputs[0], ease.inputs[0])
        links.new(ease.outputs[0], level.inputs[axis])
    emit = nodes.new("ShaderNodeEmission")
    links.new(level.outputs[0], emit.inputs["Strength"])
    links.new(emit.outputs[0], nodes.new("ShaderNodeOutputLight").inputs[0])
    ob = bpy.data.objects.new(name, light)
    z = _direction(azimuth, elevation)
    x = Vector((0, 1, 0)).cross(z).normalized()
    ob.matrix_world = Matrix.Translation(Vector(target) + z * distance) @ Matrix((x, z.cross(x), z)).transposed().to_4x4()
    ob.visible_camera = False
    ob.hide_select = True
    home.objects.link(ob)


def _setup_shot_camera_and_lights(shot: dict):
    """Position camera & neutral dark graphite studio lighting relative to shot azimuth."""
    scene = bpy.context.scene
    old = bpy.data.collections.get("Studio")
    if old:
        for ob in list(old.objects):
            bpy.data.objects.remove(ob, do_unlink=True)
        home = old
    else:
        home = bpy.data.collections.new("Studio")
        scene.collection.children.link(home)

    az = float(shot["azimuth"])
    el = float(shot["elevation"])
    target = shot["target"]
    dist = float(shot["distance"])

    lens = bpy.data.cameras.new("WhiteStudioCam")
    lens.sensor_width, lens.lens = 36.0, float(shot["lens"])
    lens.clip_start, lens.clip_end = 0.02, 20.0
    lens.dof.use_dof = True
    lens.dof.focus_distance = dist
    lens.dof.aperture_fstop = float(shot["fstop"])

    cam = bpy.data.objects.new("WhiteStudioCam", lens)
    z = _direction(az, el)
    x = Vector((0, 1, 0)).cross(z).normalized()
    cam.matrix_world = Matrix.Translation(Vector(target) + z * dist) @ Matrix((x, z.cross(x), z)).transposed().to_4x4()
    home.objects.link(cam)
    scene.camera = cam

    # Sculpted studio softboxes anchored to camera azimuth so every view has crisp relief on warm white
    # and clean metallic highlights on machined steel actuators without blowing out white faces.
    warm_key = (1.0, 0.975, 0.945)
    soft_neutral = (0.975, 0.985, 1.0)
    pale_rim = (0.93, 0.96, 1.0)

    _softbox(home, "Key Strip Warm", az - 46, 28, 1.05, (0.28, 1.10), 17.5, warm_key, target, feather=0.36)
    _softbox(home, "Fill Broad Soft", az + 24, -4, 1.18, (0.95, 1.05), 11.5, soft_neutral, (target[0], 0.055, target[2]), feather=0.44)
    _softbox(home, "Fill Side Sculpt", az + 58, 20, 1.12, (0.60, 0.90), 9.5, warm_key, target, feather=0.40)
    _softbox(home, "Rim Pale Far", az + 140, 18, 0.90, (0.16, 1.05), 14.0, pale_rim, target, feather=0.30)
    _softbox(home, "Rim Pale Near", az - 142, 22, 0.92, (0.18, 0.95), 11.0, pale_rim, target, feather=0.32)

    # Neutral dark graphite radial gradient backdrop (excellent contrast against warm white)
    world = scene.world = bpy.data.worlds.new("Neutral Graphite Studio")
    n, link = world.node_tree.nodes, world.node_tree.links
    n.clear()
    ambient = n.new("ShaderNodeBackground")
    backdrop = n.new("ShaderNodeBackground")
    pick = n.new("ShaderNodeMixShader")
    ambient.inputs[0].default_value = (0.98, 0.99, 1.0, 1.0)
    ambient.inputs[1].default_value = 0.022

    where = n.new("ShaderNodeTexCoord")
    ball = n.new("ShaderNodeVectorMath")
    tone = n.new("ShaderNodeMapRange")
    ball.operation = "DISTANCE"
    ball.inputs[1].default_value = (0.50, 0.48, 0.0)
    tone.interpolation_type = "SMOOTHSTEP"
    tone.inputs[1].default_value, tone.inputs[2].default_value = 0.0, 0.85
    tone.inputs[3].default_value, tone.inputs[4].default_value = 0.044, 0.012
    backdrop.inputs[0].default_value = (0.96, 0.98, 1.0, 1.0)
    link.new(where.outputs["Window"], ball.inputs[0])
    link.new(ball.outputs["Value"], tone.inputs[0])
    link.new(tone.outputs[0], backdrop.inputs[1])
    link.new(n.new("ShaderNodeLightPath").outputs["Is Camera Ray"], pick.inputs[0])
    link.new(ambient.outputs[0], pick.inputs[1])
    link.new(backdrop.outputs[0], pick.inputs[2])
    link.new(pick.outputs[0], n.new("ShaderNodeOutputWorld").inputs[0])

    scene.view_settings.view_transform = "AgX"
    try:
        scene.view_settings.look = "AgX - Medium High Contrast"
    except TypeError:
        scene.view_settings.look = "None"
    scene.view_settings.exposure = float(shot["exposure"])


def _configure_cycles(device: str, threads: int):
    scene = bpy.context.scene
    render, cycles = scene.render, scene.cycles
    render.engine = "CYCLES"
    render.threads_mode, render.threads = "FIXED", threads
    render.use_persistent_data = True
    if device == "CPU":
        cycles.device = "CPU"
        cycles.denoising_use_gpu = False
    else:
        prefs = bpy.context.preferences.addons["cycles"].preferences
        prefs.compute_device_type = device
        prefs.get_devices()
        for d in prefs.devices:
            d.use = d.type == device
        if not any(d.use for d in prefs.devices):
            raise SystemExit(f"No {device} device available; refusing fallback")
        cycles.device = "GPU"
        cycles.denoising_use_gpu = True
    cycles.use_adaptive_sampling = True
    cycles.adaptive_threshold = 0.012
    cycles.use_denoising = True
    cycles.denoiser = "OPENIMAGEDENOISE"
    cycles.denoising_input_passes = "RGB_ALBEDO_NORMAL"
    cycles.max_bounces = 8
    cycles.diffuse_bounces = 3
    cycles.glossy_bounces = 5
    cycles.sample_clamp_indirect = 4.0
    cycles.caustics_reflective = cycles.caustics_refractive = False
    settings = render.image_settings
    settings.file_format, settings.color_mode, settings.color_depth = "PNG", "RGB", "8"
    settings.compression = 30
    for prop in render.bl_rna.properties:
        if prop.identifier.startswith("use_stamp"):
            setattr(render, prop.identifier, False)


def main() -> int:
    argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
    ap = argparse.ArgumentParser(prog="white_render.py")
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--shots", nargs="+", choices=sorted(SHOTS), required=True)
    ap.add_argument("--device", choices=("OPTIX", "CUDA", "CPU"), default="OPTIX")
    ap.add_argument("--threads", type=int, default=1)
    ap.add_argument("--save-blend", type=Path, default=None)
    ap.add_argument("--audit-out", type=Path, default=None)
    ap.add_argument("--samples-override", type=int, default=None)
    args = ap.parse_args(argv)

    t0 = time.monotonic()
    out_dir = args.out.resolve()
    out_dir.mkdir(parents=True, exist_ok=True)

    audit = apply_white_structural_finish()

    if args.save_blend:
        args.save_blend.parent.mkdir(parents=True, exist_ok=True)
        bpy.context.scene.frame_set(0)
        bpy.ops.wm.save_as_mainfile(filepath=str(args.save_blend.resolve()), compress=True)
        print(f"SAVED_BLEND {args.save_blend.name}", flush=True)

    _configure_cycles(args.device, args.threads)
    scene = bpy.context.scene

    rendered = {}
    for sname in args.shots:
        shot = SHOTS[sname]
        _setup_shot_camera_and_lights(shot)
        scene.frame_set(shot["frame"])
        bpy.context.view_layer.update()
        scene.render.resolution_x, scene.render.resolution_y = shot["size"]
        scene.render.resolution_percentage = 100
        scene.cycles.samples = args.samples_override or shot["samples"]

        dest = out_dir / shot["filename"]
        part = out_dir / f".{shot['filename']}"
        scene.render.filepath = str(part)
        ts = time.monotonic()
        bpy.ops.render.render(write_still=True)
        part.rename(dest)
        dt = round(time.monotonic() - ts, 2)
        rendered[sname] = {
            "file": shot["filename"],
            "frame": shot["frame"],
            "size": list(shot["size"]),
            "samples": scene.cycles.samples,
            "azimuth_deg": shot["azimuth"],
            "elevation_deg": shot["elevation"],
            "elapsed_s": dt,
        }
        print(f"RENDERED {shot['filename']} ({shot['size'][0]}x{shot['size'][1]}, {scene.cycles.samples} spp) in {dt}s", flush=True)

    audit["rendered_shots"] = rendered
    audit["total_elapsed_s"] = round(time.monotonic() - t0, 2)
    if args.audit_out:
        args.audit_out.parent.mkdir(parents=True, exist_ok=True)
        args.audit_out.write_text(json.dumps(audit, indent=2) + "\n", encoding="utf-8")
        print(f"WROTE_AUDIT {args.audit_out.name}", flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
