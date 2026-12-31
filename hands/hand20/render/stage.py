"""Studio: paper sweep, stand, softboxes and fitted cameras. All SI units."""

import math

import bpy
import numpy as np
from mathutils import Matrix, Vector

NECK = 0.030  # stand height below the arm face
CREASE = NECK + 0.025  # wrist crease above the floor
CENTRE = Vector((0.0, 0.0, 0.140))
WALL = 1.30
# "night": one key raking in from the thumb side, a quiet fill, and a pool of light on
# the paper behind the shadow side, so white turns through grey and still separates.
# "graphite": wider, brighter cards for metal, which shows its surroundings.
# "slate": the cards of "graphite" before mid-grey paper. The hand stands on it (`floor`, metres), and a wide,
# slow curve (`sweep`) keeps the bright band of the bend out of the picture.
# "studio": even pale sweep with a stand. `halo` is watts, side (degrees), height, size.
SETS = {
    "night": dict(paper="#2A2B2C", world=0.010, stand=False, wrist=0.004,
                  margins=(0.09, 0.075, -0.012),
                  key=(-80, 32, 0.80, (0.36, 0.62), 11.5), edge=2.4, back=1.7, front=1.75, top=1.9,
                  sheet=0.0, halo=(13.0, 9, 0.02, 0.34)),
    "studio": dict(paper="#A3AAAD", world=0.24, stand=True, wrist=-0.025,
                   margins=(0.09, 0.09, 0.09),
                   key=(-74, 36, 0.78, (0.42, 0.62), 11.5), edge=5.2, back=2.2, front=3.2, top=3.0,
                   sheet=17.0, halo=None),
    "graphite": dict(paper="#2A2C2E", world=0.045, stand=False, wrist=-0.025,
                     margins=(0.08, 0.07, 0.05),
                     key=(-64, 32, 0.85, (0.58, 0.72), 12.0), edge=4.4, back=3.4, front=5.6, top=3.2,
                     sheet=0.0, halo=(17.0, 6, 0.03, 0.42)),
    "slate": dict(paper="#90969A", world=0.11, stand=False, wrist=-0.025,
                  margins=(0.08, 0.07, 0.05),
                  key=(-64, 32, 0.85, (0.58, 0.72), 12.0), edge=4.4, back=3.4, front=5.6, top=2.4,
                  sheet=0.0, halo=None, floor=0.0299,
                  sweep=dict(half=6.0, curve=2.6, wall=3.0, height=7.6, steps=96)),
    # Close-ups bring their own lights, see views.detail_lights.
    "detail": dict(paper="#1B1D20", world=0.012, stand=False, wrist=0.0, margins=(0.05, 0.05, 0.05), halo=None),
}


def add_mesh(name, verts, faces, material, collection, smooth=True):
    mesh = bpy.data.meshes.new(name)
    mesh.from_pydata([tuple(v) for v in verts], [], faces)
    mesh.polygons.foreach_set("use_smooth", [smooth] * len(faces))
    if smooth:
        mesh.set_sharp_from_angle(angle=math.radians(35))
    mesh.materials.append(material)
    ob = bpy.data.objects.new(name, mesh)
    ob["studio_prop"] = True
    collection.objects.link(ob)
    return ob


def loft(name, rings, material, collection):
    """Closed solid through equal-length rings of points."""
    n = len(rings[0])
    faces = [tuple(range(n))[::-1], tuple(range((len(rings) - 1) * n, len(rings) * n))]
    faces += [(k * n + i, k * n + (i + 1) % n, (k + 1) * n + (i + 1) % n, (k + 1) * n + i)
              for k in range(len(rings) - 1) for i in range(n)]
    return add_mesh(name, [p for r in rings for p in r], faces, material, collection)


def rounded(w, d, r, z, n=16):
    """Rounded rectangle outline at height z."""
    out = []
    for cx, cy, start in ((1, 1, 0), (-1, 1, 90), (-1, -1, 180), (1, -1, 270)):
        for a in np.radians(np.linspace(start, start + 90, n)):
            out.append((cx * (w / 2 - r) + r * math.cos(a), cy * (d / 2 - r) + r * math.sin(a), z))
    return out


def stand(collection, body, spot=(0.0, 0.0, 0.0)):
    """Photography prop, not part of the hand: weighted disc and a plain neck.

    The neck sits 1 mm inside the 60 x 31 R7 arm face, so the wrist reads as
    the end of the product.
    """
    base, edge = 0.007, 0.0012
    disc = []
    for k in range(5):
        a = math.radians(90 * k / 4)
        disc.append((0.050 - edge * (1 - math.cos(a)), base - edge * (1 - math.sin(a))))
    profile = [(0.0488, 0.0), (0.050, 0.0012), *disc]
    rings = [[(r * math.cos(t), r * math.sin(t), z) for t in np.linspace(0, 2 * np.pi, 160, False)]
             for r, z in profile]
    objects = [loft("prop_stand_base", rings, body, collection)]
    rings = [rounded(0.058 + 2 * f, 0.029 + 2 * f, 0.006 + f, z)
             for f, z in [(0.004 * (1 - math.sin(math.radians(a))),
                           base + 0.004 * (1 - math.cos(math.radians(a))))
                          for a in range(0, 91, 15)] + [(0.0, NECK - 0.0002)]]
    objects.append(loft("prop_stand_neck", rings, body, collection))
    for ob in objects:
        ob.location = spot
    return objects


def sweep(material, collection, half=4.0, room=1.0, curve=0.55, wall=WALL, height=5.0, steps=64):
    """Seamless paper that always turns to face the camera. The wall is WALL * room behind the hand, or `wall`."""
    r, front, back = curve, -4.0, max(wall, WALL * room) - curve
    line = [(front, 0.0)]
    line += [(back + r * math.sin(a), r - r * math.cos(a)) for a in np.linspace(0, math.pi / 2, steps)]
    line += [(back + r, height)]
    verts = [(x, y, z) for y, z in line for x in (-half, half)]
    faces = [(2 * i, 2 * i + 1, 2 * i + 3, 2 * i + 2) for i in range(len(line) - 1)]
    return add_mesh("prop_paper", verts, faces, material, collection)


def orbit(target, azimuth, elevation, distance):
    """Azimuth 0 faces the back of the hand, negative goes round to the thumb."""
    a, e = math.radians(azimuth), math.radians(elevation)
    return Vector(target) + float(distance) * Vector(
        (math.sin(a) * math.cos(e), -math.cos(a) * math.cos(e), math.sin(e)))


def aim(ob, target):
    z = (ob.location - Vector(target)).normalized()
    x = (Vector((0, 0, 1)).cross(z) if abs(z.z) < 0.999 else Vector((1, 0, 0))).normalized()
    ob.rotation_euler = Matrix((x, z.cross(x), z)).transposed().to_euler()


def softbox(name, target, azimuth, elevation, distance, size, watts, tint=(1, 1, 1),
            only=None, feather=0.22):
    """Area light with a feathered diffuser, so its reflection has no hard rim."""
    light = bpy.data.lights.new(name, "AREA")
    light.shape, light.size, light.size_y = "RECTANGLE", *size
    light.energy, light.color = watts, tint
    if hasattr(light, "use_nodes") and light.node_tree is None:
        light.use_nodes = True
    nodes, links = light.node_tree.nodes, light.node_tree.links
    nodes.clear()
    geo = nodes.new("ShaderNodeNewGeometry")
    split = nodes.new("ShaderNodeSeparateXYZ")
    links.new(geo.outputs["Parametric"], split.inputs[0])
    level = None
    for axis in (0, 1):
        # Distance from the nearest edge of the unit square, eased to full output.
        pp = nodes.new("ShaderNodeMath")
        pp.operation, pp.inputs[1].default_value = "PINGPONG", 0.5
        links.new(split.outputs[axis], pp.inputs[0])
        ease = nodes.new("ShaderNodeMapRange")
        ease.interpolation_type = "SMOOTHSTEP"
        links.new(pp.outputs[0], ease.inputs[0])
        ease.inputs[2].default_value = feather if isinstance(feather, float) else feather[axis]
        ease.inputs[3].default_value = 0.08
        if level is None:
            level = ease.outputs[0]
        else:
            times = nodes.new("ShaderNodeMath")
            times.operation = "MULTIPLY"
            links.new(level, times.inputs[0])
            links.new(ease.outputs[0], times.inputs[1])
            level = times.outputs[0]
    emit, out = nodes.new("ShaderNodeEmission"), nodes.new("ShaderNodeOutputLight")
    links.new(level, emit.inputs["Strength"])
    links.new(emit.outputs[0], out.inputs[0])
    ob = bpy.data.objects.new(name, light)
    ob.location = orbit(target, azimuth, elevation, distance)
    aim(ob, target)
    bpy.context.scene.collection.objects.link(ob)
    ob.visible_camera = False
    if only:
        ob.light_linking.receiver_collection = only
    return ob


def nail_card(name, centre, normal, eye, nails, watts, lift=3.0, side=-15.0, size=(0.34, 0.50)):
    """A soft card where these nails mirror the camera, seen by the nails and in reflection only.

    It draws one long highlight beside the crown of the arch, as a strip box does.
    `lift` slides it along the nail, `side` across it, both in degrees of nail surface.
    """
    n, v = Vector(normal).normalized(), (Vector(eye) - Vector(centre)).normalized()
    if n @ v < 0.12:
        return None
    across = Vector((0, 0, 1)).cross(n).normalized()
    n = (n + math.tan(math.radians(lift)) * Vector((0, 0, 1)) + math.tan(math.radians(side)) * across).normalized()
    way = 2 * (n @ v) * n - v
    # Wide, because an arched nail squeezes the card to a fifth of its width.
    ob = softbox(name, centre, 0, 0, 0.36, size, watts, (1.0, 0.995, 0.985), nails, (0.30, 0.16))
    ob.location = Vector(centre) + 0.36 * way
    aim(ob, centre)
    ob.visible_diffuse = False
    return ob


def rig(view, look, subject, backdrop, width=1.0, metal=None):
    """One main light from the thumb side, thin edges behind. Turns with the camera.

    A wide subject gets every light `width` times larger and further away. That
    keeps the same softness and level, and evens the falloff along the row.
    `metal`: the hardware. White beside it would burn out in the light that dark metal
    needs to show its shape, so the cards for it are linked to these parts only.
    """
    for ob in [o for o in bpy.data.objects if o.type == "LIGHT"]:
        bpy.data.objects.remove(ob)
    if "lights" in view and look is SETS["detail"]:
        toward = (orbit(view["target"], view["az"], view["el"], 1.0) - view["target"]).normalized()
        for one in view["lights"]:
            softbox(one["name"], view["target"] - toward * one["back"], view["az"] + one["az"], one["el"],
                    one["distance"], one["size"], one["watts"], one["tint"],
                    {"hand": subject, "paper": backdrop}.get(one["only"]), one["feather"])
        return
    # Seen from the palm the thumb is on the other side of the picture, so mirror.
    f = -1 if view.get("flip") else 1
    turn, k = view.get("turn", view["az"] + 32 * f), view.get("light", {})
    power = lambda name: look[name] * k.get(name, 1) * width**2  # noqa: E731
    az, el, distance, size, watts = look["key"]
    softbox("Key", CENTRE, turn + f * az, el, distance * width, (size[0] * width, size[1] * width),
            watts * k.get("key", 1) * width**2, (1.0, 0.975, 0.945))
    softbox("Edge", CENTRE, turn + f * 122, 24, 0.66 * width, (0.11 * width, 0.66 * width), power("edge"),
            (0.945, 0.972, 1.0), subject)
    softbox("Thumb edge", CENTRE, turn - f * 146, 18, 0.70 * width, (0.08 * width, 0.60 * width), power("back"),
            (0.95, 0.98, 1.0), subject)
    softbox("Front", CENTRE, turn + f * 16, 18, 1.15 * width, (0.85 * width, 0.85 * width), power("front"),
            (0.95, 0.98, 1.0))
    softbox("Top", CENTRE, turn, 82, 0.85 * width, (0.55 * width, 0.40 * width), power("top"))
    if metal and metal.objects:
        card = 11.0 * k.get("metal", 1) * width**2
        # Where the flat backs and flat sides of the links mirror the camera, a little past square,
        # so each face takes the falling edge of the card and grades from light to dark.
        softbox("Metal back card", CENTRE, 14 * f - view["az"], 10, 0.80 * width, (0.55 * width, 0.90 * width), card,
                (1.0, 0.985, 0.965), metal, 0.48)
        softbox("Metal side card", CENTRE, 180 - view["az"], 8, 0.75 * width, (0.32 * width, 0.80 * width), 0.36 * card,
                (0.97, 0.985, 1.0), metal, 0.45)
    if look["halo"]:
        watts, side, height, size = look["halo"]
        out = orbit((0, 0, 0), view["az"], 0, 1.0)
        spot = CENTRE + Vector((0, 0, height)) - WALL * width * out
        spot += f * math.tan(math.radians(side)) * WALL * width * Vector((0, 0, 1)).cross(out)
        softbox("Halo", spot, view["az"], 30, 0.62 * width, (size * width, size * width),
                watts * k.get("halo", 1) * width**2, (1.0, 0.99, 0.975), backdrop, 0.5)
    if look["sheet"]:
        softbox("Paper", (0, 0, 0.1), view["az"] + 10, 62, 1.6, (0.9, 0.9), look["sheet"] * k.get("sheet", 1),
                (0.97, 0.985, 1.0), backdrop, 0.45)


def _basis(eye, target, roll=0.0):
    z = (Vector(eye) - Vector(target)).normalized()
    x = Vector((0, 0, 1)).cross(z).normalized()
    y, a = z.cross(x), math.radians(roll)
    return np.array([x * math.cos(a) + y * math.sin(a), y * math.cos(a) - x * math.sin(a), z])


def _project(points, target, view):
    """Normalised picture coordinates, (-0.5, 0.5) wide, of points or spheres."""
    eye = orbit(target, view["az"], view["el"], view["distance"])
    basis = _basis(eye, target, view.get("roll", 0.0))
    focal, aspect = view["lens"] / 36, view["size"][0] / view["size"][1]
    out = []
    for p, r in points:
        q = basis @ (np.array(p) - np.array(eye))
        c, s = focal * q[:2] / -q[2], focal * r / -q[2]
        out.append([[c[0] - s, (c[1] - s) * aspect], [c[0] + s, (c[1] + s) * aspect]])
    return np.array(out), basis


def fit(points, view):
    """Set target and distance from margins (sides, top, bottom), as picture fractions.

    A negative bottom margin lets the wrist run out of the frame.
    """
    view = {"distance": 1.0, **view}
    side, top, bottom = view["margins"]
    pts = np.array([p for p, _ in points])
    target = (pts.min(0) + pts.max(0)) / 2
    room = np.array([1 - 2 * side, 1 - top - bottom])
    middle = np.array([0.0, (bottom - top) / 2])
    for _ in range(60):
        q, basis = _project(points, target, view)
        lo, hi = q[:, 0].min(0), q[:, 1].max(0)
        scale = view["distance"] * 36 / view["lens"]
        off = (lo + hi) / 2 - middle
        if bottom < 0:  # the wrist leaves the frame even when the width sets the scale
            off[1] = lo[1] - (bottom - 0.5)
        target = target + basis[0] * off[0] * scale
        target = target + basis[1] * off[1] * scale * view["size"][1] / view["size"][0]
        view["distance"] *= 1 + 0.8 * (max((hi - lo) / room) - 1)
    view["target"] = Vector(target)
    return view


def camera(view):
    scene = bpy.context.scene
    ob = scene.camera
    if ob is None:
        ob = bpy.data.objects.new("Camera", bpy.data.cameras.new("Camera"))
        scene.collection.objects.link(ob)
        scene.camera = ob
    lens = ob.data
    lens.sensor_fit, lens.sensor_width, lens.lens = "HORIZONTAL", 36.0, view["lens"]
    lens.clip_start, lens.clip_end = 0.02, 30.0
    ob.location = orbit(view["target"], view["az"], view["el"], view["distance"])
    ob.rotation_euler = Matrix(_basis(ob.location, view["target"], view.get("roll", 0.0))).transposed().to_euler()
    lens.dof.use_dof = True
    lens.dof.focus_distance = view["distance"] - view.get("focus", 0.0)
    lens.dof.aperture_fstop, lens.dof.aperture_blades = view["fstop"], 0
    scene.render.resolution_x, scene.render.resolution_y = view["size"]
    return ob


def lowest(objects):
    """Height of the lowest vertex, metres."""
    low = math.inf
    for ob in objects:
        co = np.empty(3 * len(ob.data.vertices), "f4")
        ob.data.vertices.foreach_get("co", co)
        up = np.array(ob.matrix_world)[2]
        low = min(low, float((co.reshape(-1, 3) @ up[:3]).min(initial=math.inf)) + up[3])
    return low


def solid(objects, directions=96):
    """Outermost points of each object in many directions: the outline, without bounding box corners."""
    k = np.arange(directions) + 0.5
    polar, turn = np.arccos(1 - 2 * k / directions), np.pi * (1 + 5**0.5) * k
    rays = np.stack([np.cos(turn) * np.sin(polar), np.sin(turn) * np.sin(polar), np.cos(polar)])
    out = []
    for ob in objects:
        co = np.empty(3 * len(ob.data.vertices), "f4")
        ob.data.vertices.foreach_get("co", co)
        M, co = np.array(ob.matrix_world), co.reshape(-1, 3)
        world = co @ M[:3, :3].T + M[:3, 3]
        out += [(p, 0.0) for p in world[np.unique(np.argmax(world @ rays, axis=0))]]
    return out


def room(points, view):
    """Clear space round the outline as fractions of the picture: left, right, top, bottom."""
    q, _ = _project(points, view["target"], view)
    lo, hi = q[:, 0].min(0) + 0.5, 0.5 - q[:, 1].max(0)
    return [round(float(v), 4) for v in (lo[0], hi[0], hi[1], lo[1])]


def outside(objects, view):
    """Parts whose surface leaves the picture. The box is quick, the outline decides."""
    out = []
    for ob in objects:
        box = [(ob.matrix_world @ Vector(c), 0.0) for c in ob.bound_box]
        if all(np.abs(_project(points(), view["target"], view)[0]).max() > 0.5
               for points in (lambda: box, lambda: solid([ob]))):
            out.append(ob.name)
    return out


def square(normal, along):
    """Azimuth, elevation and roll of the camera that looks straight at a face with `along` upright."""
    n, up = Vector(normal).normalized(), Vector(along).normalized()
    az, el = math.degrees(math.atan2(n.x, -n.y)), math.degrees(math.asin(max(-1.0, min(1.0, n.z))))
    x, y, _ = _basis(n, (0, 0, 0))
    return az, el, math.degrees(math.atan2(-(up @ Vector(x)), up @ Vector(y)))
