"""Materials, reference camera and lights for the rig. Shading only, no geometry.

Preserves the proven 355-part studio look and adds CAD-faithful materials for
the 57-part electronics/harness (FR-4 interposer, connectors, dark wrist band,
rear motor taps, and insulated wire bundles).
"""
from __future__ import annotations

import math
import re
import sys
from pathlib import Path

import bpy
import numpy as np
from mathutils import Matrix, Vector

# rig.py is launched by filename from Blender. Keep its own finishes module first.
sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "render"))
try:
    import hand20_white
finally:
    sys.path.pop(0)

# Hand turned so its fingers point up: azimuth 0 faces the back, 90 the output side, 180 the palm.
VIEW = dict(
    azimuth=(122, 154),
    elevation=8,
    target=(-0.006, 0.090, -0.022),
    distance=1.06,
    lens=135,
    fstop=22,
    size=(1080, 1350),
)


def linear(code):
    c = np.array([int(code[i:i + 2], 16) for i in (1, 3, 5)]) / 255
    return tuple(float(v) for v in np.where(c <= 0.04045, c / 12.92, ((c + 0.055) / 1.055) ** 2.4)) + (1.0,)


class Graph:
    """Call with a node name, get its output socket."""

    def __init__(self, name):
        self.material = bpy.data.materials.new(name)
        self.tree = self.material.node_tree
        self.tree.nodes.clear()

    def __call__(self, kind, out=0, props=None, **inputs):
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

    def attr(self, name):
        return self("Attribute", 1, {"attribute_name": name})

    def math(self, op, a, b=0.0):
        return self("Math", 0, {"operation": op}, i0=a, i1=b)

    def ramp(self, x, lo, hi, a, b):
        return self("MapRange", 0, {"interpolation_type": "SMOOTHSTEP"}, i0=x, i1=lo, i2=hi, i3=a, i4=b)

    def stretch(self, v, scale):
        return self("VectorMath", 0, {"operation": "MULTIPLY"}, i0=v, i1=scale)

    def noise(self, v, scale, detail=2.0, rough=0.5):
        return self("TexNoise", 0, Vector=v, Scale=scale, Detail=detail, Roughness=rough)

    def finish(self, height=None, depth_mm=0.0, edge_mm=0.1, **surface):
        """Softened highlight on edges, plus an optional fine relief. Normals only."""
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


def turned(name, code, rough, aniso=0.45):
    """Satin turned metal with concentric marks about the motor axis."""
    g = Graph(name)
    x, y, z = g("SeparateXYZ", 0, Vector=g.attr("lathe")).node.outputs
    radius = g.math("SQRT", g.math("ADD", g.math("MULTIPLY", y, y), g.math("MULTIPLY", z, z)))
    ring = g("CombineXYZ", 0, X=radius, Y=x)
    fine = g.noise(ring, 7.0, 2.0, 0.6)
    level = g.math("ADD", g.math("MULTIPLY", fine, 0.7), g.math("MULTIPLY", g.noise(ring, 1.6, 1.0), 0.3))
    return g.finish(
        fine,
        0.0004,
        0.12,
        Base_Color=linear(code),
        Metallic=1.0,
        Anisotropic=aniso,
        Tangent=g.world_tangent(g.attr("turning")),
        Roughness=g.ramp(level, 0.3, 0.7, rough - 0.05, rough + 0.06),
    )


def brushed(name, code, rough):
    """Fine lengthwise satin brush along the link."""
    g = Graph(name)
    p = g.attr("cad")
    fine = g.noise(g.stretch(p, (9.0, 0.22, 9.0)), 1.0, 3.0, 0.6)
    broad = g.noise(g.stretch(p, (0.7, 0.05, 0.7)), 1.0)
    level = g.math("ADD", g.math("MULTIPLY", fine, 0.7), g.math("MULTIPLY", broad, 0.3))
    return g.finish(
        fine,
        0.0009,
        0.10,
        Base_Color=linear(code),
        Metallic=1.0,
        Anisotropic=0.45,
        Tangent=g.world_tangent((0.0, 1.0, 0.0)),
        Roughness=g.ramp(level, 0.3, 0.7, rough - 0.05, rough + 0.07),
    )


def satin(name, code, rough, metallic=0.0, grain=0.0, edge=0.15, ior=1.5):
    g = Graph(name)
    height = g.noise(g.attr("cad"), 5.0, 2.0, 0.6) if grain else None
    return g.finish(height, grain, edge, Base_Color=linear(code), Roughness=rough, Metallic=metallic, IOR=ior)


def jacket(name, code, rough=0.38):
    """Smooth extruded dielectric wire jacket (no heavy bevel on 0.63 mm tubes)."""
    g = Graph(name)
    self_tree = g.tree
    self_tree.links.new(
        g("BsdfPrincipled", 0, Base_Color=linear(code), Roughness=rough, Metallic=0.0, IOR=1.50),
        self_tree.nodes.new("ShaderNodeOutputMaterial").inputs[0],
    )
    return g.material


FINISHES = {
    "motor": lambda: turned("Motor body, satin nickel", "#C9CBCA", 0.28),
    "output": lambda: turned("Motor output, fine turned", "#D4D6D5", 0.23, 0.6),
    "contacts": lambda: satin("Motor contacts, gold", "#D5A755", 0.25, 1.0, edge=0.05),
    "anodise": lambda: brushed("7075, graphite anodise", "#555B60", 0.34),
    "oxide": lambda: brushed("17-4PH, black oxide", "#43484C", 0.32),
    "gunmetal": lambda: satin("Screws, dark", "#6A7076", 0.20, 1.0, edge=0.05),
    "steel": lambda: satin("Screws, stainless", "#B4B7B8", 0.22, 1.0, edge=0.05),
    "brass": lambda: satin("Inserts, brass", "#C6A15B", 0.30, 1.0, edge=0.05),
    "print": lambda: satin("PETG print, graphite", "#23282B", 0.52, grain=0.006),
    "film": lambda: satin("PET insulator", "#23282B", 0.30, edge=0.03, ior=1.58),
    "pad": lambda: satin("Polyurethane pad", "#D9D8D4", 0.55, grain=0.008, ior=1.49),
    "warm_white": lambda: satin("Fingertip warm white", hand20_white.COLOUR, 0.55, grain=0.008, ior=1.49),
    # 57-part electronics & harness (CAD-faithful colors)
    "pcb": lambda: satin("Interposer PCB, FR-4", "#14484B", 0.42, edge=0.08, ior=1.55),
    "connector": lambda: satin("Connector housing", "#343B40", 0.45, edge=0.06, ior=1.52),
    "band": lambda: satin("Wrist loom band, elastomer", "#30393D", 0.58, grain=0.006, edge=0.08, ior=1.49),
    "tap": lambda: satin("Rear motor tap, insulated", "#246F71", 0.44, edge=0.05, ior=1.52),
    "wire": lambda: jacket("Insulated loom wires", "#1D5F63", 0.36),
}


def classify(row):
    stuff, name = row["material"].lower(), row["name"]
    # The contacts and coated structures share a single cached Blender material.
    if hand20_white.coated(row) or hand20_white.fingertip(row):
        return "warm_white"
    if row["group"] == "drive":
        return {"stator": "motor", "rotor": "output", "contacts": "contacts"}.get(row["meta"].get("role"))
    if row["group"] == "electronics":
        if "fr-4" in stuff:
            return "pcb"
        if "connector" in stuff:
            return "connector"
        if "tap" in stuff:
            return "tap"
        if "wire" in stuff:
            return "wire"
        if "elastomer" in stuff:
            return "band"
    if "screw" in name and "steel" in stuff:
        return "gunmetal" if int(row["color"][1:3], 16) < 90 else "steel"
    for word, key in (
        ("brass", "brass"),
        ("elastomer", "pad"),
        ("petg", "print"),
        ("pet sheet", "film"),
        ("7075", "anodise"),
        ("17-4ph", "oxide"),
    ):
        if word in stuff:
            return key
    return None


class Library:
    def __init__(self):
        self.made, self.unmapped = {}, []

    def pick(self, row):
        key = classify(row)
        if key is None:
            self.unmapped.append(row["name"])
            key = row["color"]
        if key not in self.made:
            m = FINISHES[key]() if key in FINISHES else satin(f"CAD colour {key}", key, 0.5)
            shader = next(n for n in m.node_tree.nodes if n.type == "BSDF_PRINCIPLED")
            m.diffuse_color = shader.inputs["Base Color"].default_value
            m.metallic, m.roughness = shader.inputs["Metallic"].default_value * 0.6, 0.45
            self.made[key] = m
        return self.made[key]


def attributes(mesh, v, H, row):
    """Texture coordinates in mm, fixed to the part, so finishes do not swim in motion."""
    def put(name, values):
        mesh.attributes.new(name, "FLOAT_VECTOR", "POINT").data.foreach_set("vector", np.asarray(values, "f4").ravel())

    put("cad", v * 1e3)
    if row["group"] != "drive":
        return
    joint = next(j for j in H.joints if j.name == row["meta"]["joint"])
    J = np.linalg.inv(H.neutral[row["link"]]) @ H.neutral[joint.name]
    axis = -(J[:3, :3] @ joint.axis)
    p = v - J[:3, 3]
    side = np.cross(axis, (1.0, 0, 0) if abs(axis[0]) < 0.7 else (0, 1.0, 0))
    side /= np.linalg.norm(side)
    put("lathe", np.c_[p @ axis, p @ side, p @ np.cross(axis, side)] * 1e3)
    put("turning", np.cross(axis, p) * 1e3)


def _direction(azimuth, elevation):
    a, e = math.radians(azimuth), math.radians(elevation)
    return Vector((math.sin(a) * math.cos(e), math.sin(e), math.cos(a) * math.cos(e)))


def softbox(home, name, azimuth, elevation, distance, size, watts, tint=(1, 1, 1), feather=0.3, target=None):
    """Area light with soft edges, so its reflection has no hard rim."""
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
    aim = Vector(VIEW["target"] if target is None else target)
    ob.matrix_world = Matrix.Translation(aim + z * distance) @ Matrix((x, z.cross(x), z)).transposed().to_4x4()
    ob.visible_camera = False
    ob.hide_select = True
    home.objects.link(ob)


def studio(home, plan=None):
    """Reference camera on an orbit empty, softboxes and a dark seamless world."""
    scene, view = bpy.context.scene, {**VIEW, **((plan or {}).get("camera") or {})}
    first, last = view["azimuth"]
    middle = (first + last) / 2
    orbit = bpy.data.objects.new("Camera orbit", None)
    orbit.empty_display_size, orbit.location = 0.02, view["target"]
    home.objects.link(orbit)
    lens = bpy.data.cameras.new("Reference camera")
    lens.sensor_width, lens.lens, lens.clip_start, lens.clip_end = 36.0, view["lens"], 0.02, 20.0
    lens.dof.use_dof, lens.dof.focus_distance, lens.dof.aperture_fstop = True, view["distance"], view["fstop"]
    cam = bpy.data.objects.new("Reference camera", lens)
    e = math.radians(view["elevation"])
    cam.parent = orbit
    cam.location = (0, math.sin(e) * view["distance"], math.cos(e) * view["distance"])
    cam.rotation_euler = (-e, 0, 0)
    home.objects.link(cam)
    scene.camera = cam
    if plan:
        orbit.rotation_mode = "XYZ"
        for t, a in ((0.0, first), (plan["seconds"], last)):
            orbit.rotation_euler = (0, math.radians(a), 0)
            orbit.keyframe_insert("rotation_euler", index=1, frame=1 + t * plan["fps"])
    else:
        orbit.rotation_euler = (0, math.radians(middle), 0)
    warm, cool = (1, 0.975, 0.945), (0.89, 0.95, 1.0)
    target = view["target"]
    softbox(home, "Key", middle - 62, 42, 0.80, (0.34, 0.60), 14.0, warm, target=target)
    softbox(home, "Output faces", 180 - middle + 8, 0, 0.90, (0.55, 0.95), 15.0, (0.97, 0.985, 1), target=target)
    softbox(home, "Rim far", middle + 142, 20, 0.72, (0.10, 0.75), 15.0, cool, target=target)
    softbox(home, "Rim near", middle - 140, 26, 0.74, (0.10, 0.75), 15.0, cool, target=target)
    softbox(home, "Front", middle + 44, 22, 0.95, (0.60, 0.95), 26.0, cool, target=target)
    softbox(home, "Top", middle, 82, 0.80, (0.50, 0.30), 10.0, target=target)

    world = scene.world = bpy.data.worlds.new("Charcoal")
    n, link = world.node_tree.nodes, world.node_tree.links
    n.clear()
    ambient, backdrop, pick = n.new("ShaderNodeBackground"), n.new("ShaderNodeBackground"), n.new("ShaderNodeMixShader")
    ambient.inputs[0].default_value, ambient.inputs[1].default_value = (0.86, 0.92, 1, 1), 0.014
    where, ball, tone = n.new("ShaderNodeTexCoord"), n.new("ShaderNodeVectorMath"), n.new("ShaderNodeMapRange")
    ball.operation, ball.inputs[1].default_value = "DISTANCE", (0.42, 0.56, 0.0)
    tone.interpolation_type = "SMOOTHSTEP"
    tone.inputs[1].default_value, tone.inputs[2].default_value = 0.0, 0.85
    tone.inputs[3].default_value, tone.inputs[4].default_value = 0.042, 0.013
    backdrop.inputs[0].default_value = (0.90, 0.95, 1.0, 1)
    link.new(where.outputs["Window"], ball.inputs[0])
    link.new(ball.outputs["Value"], tone.inputs[0])
    link.new(tone.outputs[0], backdrop.inputs[1])
    link.new(n.new("ShaderNodeLightPath").outputs["Is Camera Ray"], pick.inputs[0])
    link.new(ambient.outputs[0], pick.inputs[1])
    link.new(backdrop.outputs[0], pick.inputs[2])
    link.new(pick.outputs[0], n.new("ShaderNodeOutputWorld").inputs[0])

    render, cycles = scene.render, scene.cycles
    render.engine = "CYCLES"
    render.resolution_x, render.resolution_y = view["size"]
    cycles.samples, cycles.use_adaptive_sampling, cycles.adaptive_threshold = 128, True, 0.015
    cycles.use_denoising, cycles.denoiser, cycles.denoising_input_passes = True, "OPENIMAGEDENOISE", "RGB_ALBEDO_NORMAL"
    cycles.max_bounces, cycles.diffuse_bounces, cycles.glossy_bounces, cycles.sample_clamp_indirect = 8, 3, 5, 6.0
    cycles.caustics_reflective = cycles.caustics_refractive = False
    scene.view_settings.view_transform = "Khronos PBR Neutral"
