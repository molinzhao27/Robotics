"""Motion81 look-dev & renderer for the verified 412-part HAND20 Slim wired rig (Blender 5.3.1).

Keeps all 412 CAD objects, kinematics, wire shape keys, and 263-frame animation
100% unaltered. Preserves the verified motion80 look (ground 17-4PH H900 steel,
white-free pigment satin dark graphite across all 5 tips, warm copper-amber
interconnects, AgX highlight roll-off, broad soft palm/cuff fill, palm34_pinch
camera) with one subtle cool grazing rear wrist softbox for clean silhouette separation.
On the working hand the named structures, cast cups and thumb pad share one warm-white finish.
The 412-part look keeps its dark thumb pad.
Simulated kinematic study only — no true physical contact or motor-control claims.
"""
from __future__ import annotations

import argparse
import math
import re
import sys
import time
from pathlib import Path

import bpy
import numpy as np
from mathutils import Matrix, Vector

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "render"))
try:
    import hand20_white
finally:
    sys.path.pop(0)

ANGLES = {
    "palm34_pinch": dict(
        label="Palm34 nudged toward Profile (clear f73 pinch read)",
        azimuth=(134.0, 150.0),
        elevation=6.5,
        target=(-0.005, 0.094, -0.017),
        distance=1.24,
        lens=165.0,
        fstop=22.0,
    ),
}


def linear(code: str):
    c = np.array([int(code[i:i + 2], 16) for i in (1, 3, 5)]) / 255.0
    return tuple(float(v) for v in np.where(c <= 0.04045, c / 12.92, ((c + 0.055) / 1.055) ** 2.4)) + (1.0,)


class Graph:
    def __init__(self, name: str):
        self.material = bpy.data.materials.new(name)
        self.tree = self.material.node_tree
        self.tree.nodes.clear()

    def __call__(self, kind: str, out=0, props=None, **inputs):
        node = self.tree.nodes.new(f"ShaderNode{kind}")
        for key, value in (props or {}).items():
            setattr(node, key, value)
        for key, value in inputs.items():
            socket = node.inputs[int(key[1:]) if re.fullmatch(r"i\d+", key) else key.replace("_", " ")]
            if isinstance(value, bpy.types.NodeSocket):
                self.tree.links.new(value, socket)
            else:
                socket.default_value = value
        return node.outputs[out]

    def attr(self, name: str):
        return self("Attribute", 1, {"attribute_name": name})

    def math(self, op: str, a, b=0.0):
        return self("Math", 0, {"operation": op}, i0=a, i1=b)

    def ramp(self, x, lo, hi, a, b):
        return self("MapRange", 0, {"interpolation_type": "SMOOTHSTEP"}, i0=x, i1=lo, i2=hi, i3=a, i4=b)

    def stretch(self, v, scale):
        return self("VectorMath", 0, {"operation": "MULTIPLY"}, i0=v, i1=scale)

    def noise(self, v, scale, detail=3.0, rough=0.58):
        return self("TexNoise", 0, Vector=v, Scale=scale, Detail=detail, Roughness=rough)

    def finish(self, height=None, depth_mm=0.0, edge_mm=0.08, **surface):
        normal = self("Bevel", 0, {"samples": 6}, Radius=edge_mm * 1e-3)
        if height is not None:
            normal = self("Bump", 0, Height=height, Strength=1.0, Distance=depth_mm * 1e-3, Normal=normal)
        self.tree.links.new(
            self("BsdfPrincipled", 0, Normal=normal, **surface),
            self.tree.nodes.new("ShaderNodeOutputMaterial").inputs[0],
        )
        return self.material

    def world_tangent(self, v):
        t = self(
            "VectorTransform",
            0,
            {"vector_type": "VECTOR", "convert_from": "OBJECT", "convert_to": "WORLD"},
            Vector=v,
        )
        return self("VectorMath", 0, {"operation": "NORMALIZE"}, i0=t)


def turned_steel(name, code, rough, aniso=0.52):
    g = Graph(name)
    x, y, z = g("SeparateXYZ", 0, Vector=g.attr("lathe")).node.outputs
    radius = g.math("SQRT", g.math("ADD", g.math("MULTIPLY", y, y), g.math("MULTIPLY", z, z)))
    ring = g("CombineXYZ", 0, X=radius, Y=x)
    fine = g.noise(ring, 8.0, 2.5, 0.62)
    level = g.math("ADD", g.math("MULTIPLY", fine, 0.72), g.math("MULTIPLY", g.noise(ring, 1.8, 1.0), 0.28))
    return g.finish(
        fine,
        0.00045,
        0.08,
        Base_Color=linear(code),
        Metallic=0.96,
        Anisotropic=aniso,
        Tangent=g.world_tangent(g.attr("turning")),
        Roughness=g.ramp(level, 0.28, 0.72, rough - 0.04, rough + 0.06),
    )


def ground_17_4ph(name, code, rough=0.35, aniso=0.45):
    g = Graph(name)
    p = g.attr("cad")
    fine = g.noise(g.stretch(p, (11.0, 0.28, 11.0)), 1.0, 3.2, 0.62)
    broad = g.noise(g.stretch(p, (0.9, 0.08, 0.9)), 1.0, 1.5, 0.50)
    level = g.math("ADD", g.math("MULTIPLY", fine, 0.74), g.math("MULTIPLY", broad, 0.26))
    return g.finish(
        fine,
        0.0009,
        0.075,
        Base_Color=linear(code),
        Metallic=0.94,
        Anisotropic=aniso,
        Tangent=g.world_tangent((0.0, 1.0, 0.0)),
        Roughness=g.ramp(level, 0.28, 0.72, rough - 0.05, rough + 0.07),
    )


def satin_graphite(name, code, rough=0.46, metallic=0.0, grain=0.005, edge=0.09, coat=0.08, ior=1.50):
    g = Graph(name)
    height = g.noise(g.attr("cad"), 6.0, 2.2, 0.6) if grain else None
    return g.finish(
        height,
        grain,
        edge,
        Base_Color=linear(code),
        Roughness=rough,
        Metallic=metallic,
        IOR=ior,
        Coat_Weight=coat,
        Coat_Roughness=0.38,
    )


def warm_copper_wire(name, code, rough=0.32):
    g = Graph(name)
    g.tree.links.new(
        g(
            "BsdfPrincipled",
            0,
            Base_Color=linear(code),
            Roughness=rough,
            Metallic=0.08,
            IOR=1.52,
            Coat_Weight=0.16,
            Coat_Roughness=0.28,
        ),
        g.tree.nodes.new("ShaderNodeOutputMaterial").inputs[0],
    )
    return g.material


MOTION81_FINISHES = {
    "steel_17_4ph": lambda: ground_17_4ph("M81: Ground 17-4PH H900 Steel", "#70757B", 0.35, 0.45),
    "palm_metal": lambda: ground_17_4ph("M81: Bead-Blasted Dark Palm Metal", "#4A4F55", 0.40, 0.30),
    "motor_stator": lambda: turned_steel("M81: Motor Stator Ground Steel", "#8B9096", 0.34, 0.48),
    "motor_rotor": lambda: turned_steel("M81: Motor Pivot Turned Steel", "#A2A7AD", 0.30, 0.56),
    "copper_contacts": lambda: satin_graphite("M81: Warm Copper-Gold Contacts", "#C6863E", 0.28, 1.0, grain=0.0, edge=0.04, coat=0.0),
    "brass": lambda: satin_graphite("M81: Warm Brass Inserts", "#BA8A44", 0.32, 1.0, grain=0.0, edge=0.05, coat=0.0),
    "charcoal_pin": lambda: satin_graphite("M81: Charcoal Pins & Screws", "#35393F", 0.28, 0.92, grain=0.0, edge=0.04, coat=0.0),
    "steel_pin": lambda: satin_graphite("M81: Satin Stainless Screws", "#7D8389", 0.30, 0.95, grain=0.0, edge=0.04, coat=0.0),
    "tip_graphite": lambda: satin_graphite("M81: Pigment Satin Dark Graphite Tip", "#30343A", 0.46, 0.0, grain=0.005, edge=0.10, coat=0.10),
    "cast_contact_white": lambda: satin_graphite("M81: Fingertip Warm White", hand20_white.COLOUR, 0.48, 0.0, grain=0.006, edge=0.10, coat=0.05, ior=1.48),
    "thumb_pad_graphite": lambda: satin_graphite("M81: Satin Dark Graphite Thumb Pad", "#35393F", 0.52, 0.0, grain=0.006, edge=0.10, coat=0.06),
    "cuff_graphite": lambda: satin_graphite("M81: Readable Dark Graphite Cuff/Frame", "#2E3238", 0.46, 0.0, grain=0.005, edge=0.11, coat=0.09),
    "film_graphite": lambda: satin_graphite("M81: Dark Graphite Insulator", "#2C3035", 0.34, 0.0, grain=0.0, edge=0.03, coat=0.05, ior=1.56),
    "pcb": lambda: satin_graphite("M81: Dark Graphite FR-4 Interposer", "#2A2F34", 0.42, 0.0, grain=0.003, edge=0.06, coat=0.06),
    "connector": lambda: satin_graphite("M81: Charcoal Connector", "#343940", 0.44, 0.0, grain=0.0, edge=0.05, coat=0.04),
    "band": lambda: satin_graphite("M81: Charcoal Wrist Band", "#31353B", 0.52, 0.0, grain=0.005, edge=0.08, coat=0.04),
    "tap": lambda: satin_graphite("M81: Dark Espresso-Graphite Motor Tap", "#383431", 0.42, 0.0, grain=0.003, edge=0.04, coat=0.05),
    "copper_wire": lambda: warm_copper_wire("M81: Warm Copper-Amber Interconnects", "#B87234", 0.32),
}


def classify_object(ob, working=False) -> str:
    group = ob.get("cad_group", "")
    mat = ob.get("cad_material", "").lower()
    role = ob.get("cad_role", "")
    name = ob.name.lower()
    if group == "drive":
        if "rotor" in name:
            return "motor_rotor"
        if "contact" in name:
            return "copper_contacts"
        return "motor_stator"
    if group == "electronics":
        if role == "loom" or "wire" in mat:
            return "copper_wire"
        if role == "rear tap" or "tap" in mat:
            return "tap"
        if "fr-4" in mat:
            return "pcb"
        if "connector" in mat:
            return "connector"
        return "band"
    if "screw" in name and ("steel" in mat or "1.4567" in mat):
        return "steel_pin" if "thumb" in name and "1.4567" in mat else "charcoal_pin"
    if "brass" in mat:
        return "brass"
    # The staged mesh carries CAD identity and process, but no finish note or colour.
    # Only the working look replaces the graphite structural shaders.
    if working and hand20_white.structural(ob.name, group, ob.get("cad_material"), ob.get("cad_process")):
        return "cast_contact_white"
    if hand20_white.contact(ob.name, group, mat, ob.get("cad_process", "cast")):
        return "cast_contact_white" if working or group == "mechanical" else "thumb_pad_graphite"
    if "tip" in name and "petg" in mat:
        return "tip_graphite"
    if "pad" in name and "elastomer" in mat:
        return "thumb_pad_graphite"
    if "petg" in mat:
        return "cuff_graphite"
    if "pet sheet" in mat:
        return "film_graphite"
    if "17-4ph" in mat:
        return "steel_17_4ph"
    if "7075" in mat:
        return "steel_17_4ph" if group in ("finger", "thumb") else "palm_metal"
    return "charcoal_pin"


def apply_materials():
    rig = bpy.data.objects.get("HAND20 rig")
    working = rig is not None and rig.get("variant") == "working"
    made = {}
    for ob in bpy.data.objects:
        if "cad_link" not in ob or ob.type != "MESH":
            continue
        key = classify_object(ob, working)
        if key not in made:
            m = MOTION81_FINISHES[key]()
            shader = next(n for n in m.node_tree.nodes if n.type == "BSDF_PRINCIPLED")
            m.diffuse_color = shader.inputs["Base Color"].default_value
            m.metallic = shader.inputs["Metallic"].default_value * 0.65
            m.roughness = 0.42
            made[key] = m
        ob.data.materials.clear()
        ob.data.materials.append(made[key])


def _direction(azimuth_deg: float, elevation_deg: float) -> Vector:
    a, e = math.radians(azimuth_deg), math.radians(elevation_deg)
    return Vector((math.sin(a) * math.cos(e), math.sin(e), math.cos(a) * math.cos(e)))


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


def setup_studio(angle_name: str, size: tuple[int, int]):
    view = ANGLES[angle_name]
    scene = bpy.context.scene
    old = bpy.data.collections.get("Studio")
    if old:
        for ob in list(old.objects):
            bpy.data.objects.remove(ob, do_unlink=True)
        home = old
    else:
        home = bpy.data.collections.new("Studio")
        scene.collection.children.link(home)

    first, last = view["azimuth"]
    middle = 0.5 * (first + last)
    target = view["target"]

    orbit = bpy.data.objects.new("Cinema orbit", None)
    orbit.empty_display_size, orbit.location = 0.02, target
    home.objects.link(orbit)

    lens = bpy.data.cameras.new("Cinema camera")
    lens.sensor_width, lens.lens = 36.0, view["lens"]
    lens.clip_start, lens.clip_end = 0.02, 20.0
    lens.dof.use_dof, lens.dof.focus_distance, lens.dof.aperture_fstop = True, view["distance"], view["fstop"]

    cam = bpy.data.objects.new("Cinema camera", lens)
    e = math.radians(view["elevation"])
    cam.parent = orbit
    cam.location = (0.0, math.sin(e) * view["distance"], math.cos(e) * view["distance"])
    cam.rotation_euler = (-e, 0.0, 0.0)
    home.objects.link(cam)
    scene.camera = cam

    orbit.rotation_mode = "XYZ"
    for f, a in ((scene.frame_start, first), (scene.frame_end, last)):
        orbit.rotation_euler = (0.0, math.radians(a), 0.0)
        orbit.keyframe_insert("rotation_euler", index=1, frame=f)

    warm_strip = (1.0, 0.972, 0.935)
    soft_neutral = (0.98, 0.985, 0.995)
    pale_rim = (0.94, 0.965, 1.0)
    cool_wrist = (0.91, 0.955, 1.0)

    _softbox(home, "Key Strip Warm", middle - 48, 28, 1.05, (0.28, 1.10), 20.0, warm_strip, target, feather=0.35)
    _softbox(home, "Fill Palm Broad", middle + 16, -6, 1.15, (0.95, 1.05), 18.0, soft_neutral, (target[0], 0.055, target[2]), feather=0.42)
    _softbox(home, "Fill Pivot Soft", middle + 52, 18, 1.10, (0.65, 0.95), 14.0, warm_strip, target, feather=0.40)
    _softbox(home, "Rim Pale Far", middle + 142, 16, 0.88, (0.16, 1.05), 16.0, pale_rim, target, feather=0.30)
    _softbox(home, "Rim Pale Near", middle - 144, 24, 0.90, (0.18, 0.95), 12.0, pale_rim, target, feather=0.32)
    # Very subtle cool grazing softbox from behind to separate dark wrist/cuff edges cleanly without re-darkening
    _softbox(home, "Rim Wrist Graze", middle + 162, -12, 0.82, (0.22, 0.42), 9.0, cool_wrist, (target[0], 0.018, target[2]), feather=0.34)

    world = scene.world = bpy.data.worlds.new("Neutral Studio M81")
    n, link = world.node_tree.nodes, world.node_tree.links
    n.clear()
    ambient = n.new("ShaderNodeBackground")
    backdrop = n.new("ShaderNodeBackground")
    pick = n.new("ShaderNodeMixShader")
    ambient.inputs[0].default_value = (1.0, 0.995, 0.99, 1.0)
    ambient.inputs[1].default_value = 0.028

    where = n.new("ShaderNodeTexCoord")
    ball = n.new("ShaderNodeVectorMath")
    tone = n.new("ShaderNodeMapRange")
    ball.operation = "DISTANCE"
    ball.inputs[1].default_value = (0.48, 0.48, 0.0)
    tone.interpolation_type = "SMOOTHSTEP"
    tone.inputs[1].default_value, tone.inputs[2].default_value = 0.0, 0.82
    tone.inputs[3].default_value, tone.inputs[4].default_value = 0.048, 0.015
    backdrop.inputs[0].default_value = (1.0, 1.0, 1.0, 1.0)
    link.new(where.outputs["Window"], ball.inputs[0])
    link.new(ball.outputs["Value"], tone.inputs[0])
    link.new(tone.outputs[0], backdrop.inputs[1])
    link.new(n.new("ShaderNodeLightPath").outputs["Is Camera Ray"], pick.inputs[0])
    link.new(ambient.outputs[0], pick.inputs[1])
    link.new(backdrop.outputs[0], pick.inputs[2])
    link.new(pick.outputs[0], n.new("ShaderNodeOutputWorld").inputs[0])

    render, cycles = scene.render, scene.cycles
    render.engine = "CYCLES"
    render.resolution_x, render.resolution_y = size
    render.resolution_percentage = 100
    cycles.use_adaptive_sampling, cycles.adaptive_threshold = True, 0.012
    cycles.use_denoising, cycles.denoiser, cycles.denoising_input_passes = True, "OPENIMAGEDENOISE", "RGB_ALBEDO_NORMAL"
    cycles.max_bounces, cycles.diffuse_bounces, cycles.glossy_bounces, cycles.sample_clamp_indirect = 8, 3, 5, 4.0
    cycles.caustics_reflective = cycles.caustics_refractive = False
    scene.view_settings.view_transform = "AgX"
    try:
        scene.view_settings.look = "AgX - Medium High Contrast"
    except TypeError:
        scene.view_settings.look = "None"
    scene.view_settings.exposure = 0.15


def main():
    p = argparse.ArgumentParser(prog="cinema_look.py")
    p.add_argument("mode", choices=("frames", "join"))
    p.add_argument("dir", type=Path)
    p.add_argument("video", type=Path, nargs="?")
    p.add_argument("--angle", choices=tuple(ANGLES), default="palm34_pinch")
    p.add_argument("--frames", type=int, nargs="+", default=None)
    p.add_argument("--range", type=int, nargs="+", default=None)
    p.add_argument("--size", type=int, nargs=2, default=(1440, 1440))
    p.add_argument("--samples", type=int, default=128)
    p.add_argument("--fps", type=int, default=30)
    p.add_argument("--crf", choices=("HIGH", "PERC_LOSSLESS", "LOSSLESS"), default="HIGH")
    p.add_argument("--device", choices=("OPTIX", "CUDA", "METAL", "CPU"), default="OPTIX")
    a = p.parse_args(sys.argv[sys.argv.index("--") + 1:])
    a.dir = a.dir.resolve()

    if a.mode == "frames":
        apply_materials()
        setup_studio(a.angle, tuple(a.size))
        scene, cycles = bpy.context.scene, bpy.context.scene.cycles
        if a.device == "CPU":
            cycles.device = "CPU"
        else:
            prefs = bpy.context.preferences.addons["cycles"].preferences
            prefs.compute_device_type = a.device
            prefs.get_devices()
            for d in prefs.devices:
                d.use = d.type == a.device
            if not any(d.use for d in prefs.devices):
                raise SystemExit(f"no {a.device} device, not falling back")
            cycles.device, cycles.denoising_use_gpu = "GPU", True
        render, settings = scene.render, scene.render.image_settings
        render.threads_mode, render.threads, render.use_persistent_data = "FIXED", 1, True
        cycles.samples = a.samples
        settings.file_format, settings.color_mode, settings.color_depth = "PNG", "RGB", "8"
        a.dir.mkdir(parents=True, exist_ok=True)
        if a.frames:
            frame_list = a.frames
        else:
            first, last, *step = a.range or (scene.frame_start, scene.frame_end)
            frame_list = list(range(first, last + 1, *(step or (1,))))
        for f in frame_list:
            out_png = a.dir / f"{f:04d}.png"
            if out_png.is_file():
                continue
            t0 = time.time()
            scene.frame_set(f)
            part = a.dir / f".{f:04d}.png"
            render.filepath = str(part)
            bpy.ops.render.render(write_still=True)
            part.rename(out_png)
            print(f"M81 {a.angle} f={f:04d} {time.time() - t0:.2f} s", flush=True)
    else:
        frames = sorted(a.dir.glob("[0-9]*.png"))
        if not frames or [int(f.stem) for f in frames] != list(range(1, len(frames) + 1)) or not a.video:
            raise SystemExit("join needs contiguous frames 1..N and an output video path")
        bpy.ops.wm.read_factory_settings(use_empty=True)
        scene = bpy.context.scene
        size = bpy.data.images.load(str(frames[0])).size
        editor = scene.sequence_editor_create()
        strips = editor.strips if hasattr(editor, "strips") else editor.sequences
        strip = strips.new_image("frames", str(frames[0]), channel=1, frame_start=1)
        for f in frames[1:]:
            strip.elements.append(f.name)
        render = scene.render
        render.resolution_x, render.resolution_y, render.resolution_percentage = *size, 100
        render.fps, scene.frame_start, scene.frame_end = a.fps, 1, len(frames)
        scene.view_settings.view_transform = "Standard"
        render.threads_mode, render.threads = "FIXED", 1
        settings = render.image_settings
        if hasattr(settings, "media_type"):
            settings.media_type = "VIDEO"
        settings.file_format = "FFMPEG"
        ff = render.ffmpeg
        ff.format, ff.codec, ff.audio_codec = "MPEG4", "H264", "NONE"
        ff.constant_rate_factor, ff.ffmpeg_preset, ff.gopsize = a.crf, "BEST", a.fps
        render.use_file_extension = False
        render.filepath = str(a.video.resolve())
        render.use_stamp = render.use_stamp_date = False
        bpy.ops.render.render(animation=True)
        print("JOINED", len(frames), "frames", tuple(size), a.video.name, a.video.stat().st_size, flush=True)


if __name__ == "__main__":
    main()
