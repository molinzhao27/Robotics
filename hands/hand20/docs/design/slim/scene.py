"""Blender 5 scene for the HAND20 Slim surface study.

blender -b --factory-startup -P scene.py -- --mesh build/reach.npz --view hero --out hero.png
Views: hero, back, detail, nail, plan_back, plan_palm, plan_side. --clay skips the knit.
"""
import argparse, math, sys
import bpy, numpy as np
from mathutils import Matrix, Vector

ap = argparse.ArgumentParser()
ap.add_argument("--mesh", required=True); ap.add_argument("--view", default="hero"); ap.add_argument("--out", required=True)
ap.add_argument("--width", type=int, default=1600); ap.add_argument("--samples", type=int, default=128)
ap.add_argument("--clay", action="store_true"); ap.add_argument("--gpu", action="store_true"); ap.add_argument("--threads", type=int, default=4)
ap.add_argument("--save", default=""); ap.add_argument("--alpha", action="store_true"); ap.add_argument("--exposure", type=float, default=0)
o = ap.parse_args(sys.argv[sys.argv.index("--") + 1:])

bpy.ops.wm.read_factory_settings(use_empty=True)
S = bpy.context.scene
MM = .01                                   # 1 blender unit = 100 mm

# ---------------------------------------------------------------- mesh
z = np.load(o.mesh)
v, f = z["v"] * MM, z["f"]
me = bpy.data.meshes.new("hand20_slim")
me.vertices.add(len(v)); me.vertices.foreach_set("co", v.ravel())
me.loops.add(f.size); me.loops.foreach_set("vertex_index", f.ravel())
me.polygons.add(len(f)); me.polygons.foreach_set("loop_start", np.arange(0, f.size, 3, dtype=np.int32))
me.update(calc_edges=True)
me.polygons.foreach_set("use_smooth", np.ones(len(f), bool))
for n in ("uv_digit", "uv_palm"):
    l = me.uv_layers.new(name=n, do_init=False); l.uv.foreach_set("vector", z[n].reshape(-1))
for n in ("m_digit", "m_dot", "m_flex", "m_tip", "nail", "nail_u", "nail_v", "back"):
    me.attributes.new(n, "FLOAT", "POINT").data.foreach_set("value", z[n])
hand = bpy.data.objects.new("hand20_slim", me); S.collection.objects.link(hand)


# ---------------------------------------------------------------- shader helpers
class G:
    """Tiny expression layer over math nodes, so the knit reads as formulas."""
    def __init__(s, tree): s.t = tree
    def n(s, kind, **k):
        q = s.t.nodes.new(kind)
        for a, b in k.items(): setattr(q, a, b)
        return q
    def m(s, op, *a, clamp=False):
        q = s.n("ShaderNodeMath", operation=op, use_clamp=clamp)
        for i, x in enumerate(a):
            if isinstance(x, (int, float)): q.inputs[i].default_value = x
            else: s.t.links.new(x, q.inputs[i])
        return q.outputs[0]
    def add(s, *a):
        r = a[0]
        for b in a[1:]: r = s.m("ADD", r, b)
        return r
    def mul(s, *a):
        r = a[0]
        for b in a[1:]: r = s.m("MULTIPLY", r, b)
        return r
    def sub(s, a, b): return s.m("SUBTRACT", a, b)
    def mix(s, a, b, t): return s.add(s.mul(a, s.sub(1., t)), s.mul(b, t))
    def ss(s, x, a, b):
        q = s.n("ShaderNodeMapRange", interpolation_type="SMOOTHSTEP")
        s.t.links.new(x, q.inputs[0]); q.inputs[1].default_value = a; q.inputs[2].default_value = b
        return q.outputs[0]
    def attr(s, name): return s.n("ShaderNodeAttribute", attribute_name=name).outputs["Fac"]
    def uv(s, name):
        q = s.n("ShaderNodeSeparateXYZ"); s.t.links.new(s.n("ShaderNodeUVMap", uv_map=name).outputs[0], q.inputs[0])
        return q.outputs[0], q.outputs[1]


def jersey(g, u, v):
    """Fine single jersey: two leaning yarn legs per wale, one pair per course."""
    x = g.m("ABSOLUTE", g.sub(g.m("FRACT", u), .5))
    leg = g.m("SQRT", g.m("MAXIMUM", g.sub(1., g.m("POWER", g.mul(g.sub(x, .25), 4.0), 2.)), 0.))
    row = g.m("COSINE", g.mul(g.sub(v, g.mul(x, 1.15)), 2 * math.pi))
    return g.mul(leg, g.add(.62, g.mul(row, .38)))


def pearl(g, u, v):
    """Staggered round micro dots, 2 wales x 2 courses, 1 mm apart."""
    def dot(du, dv):
        a = g.mul(g.sub(g.m("FRACT", g.add(g.mul(u, .5), du)), .5), 2.0)
        b = g.mul(g.sub(g.m("FRACT", g.add(g.mul(v, .5), dv)), .5), 1.70)
        r2 = g.add(g.mul(a, a), g.mul(b, b))
        return g.m("SQRT", g.m("MAXIMUM", g.sub(1., g.mul(r2, 2.5)), 0.))
    return g.m("MAXIMUM", dot(0., 0.), dot(.5, .5))


mat = bpy.data.materials.new("matte white fine knit"); hand.data.materials.append(mat)
mat.use_nodes = True; T = mat.node_tree; T.nodes.clear(); g = G(T); L = T.links.new
out = g.n("ShaderNodeOutputMaterial"); bs = g.n("ShaderNodeBsdfPrincipled"); L(bs.outputs[0], out.inputs[0])
bs.inputs["Roughness"].default_value = .86; bs.inputs["Specular IOR Level"].default_value = .22
bs.inputs["Sheen Weight"].default_value = .10; bs.inputs["Sheen Roughness"].default_value = .45
WHITE = (.86, .86, .845, 1)
if o.clay:
    bs.inputs["Base Color"].default_value = WHITE
else:
    ud, vd = g.uv("uv_digit"); up, vp = g.uv("uv_palm")
    md, dot, flex, nail = (g.attr(k) for k in ("m_digit", "m_dot", "m_flex", "nail"))
    def field(u, v, fx):
        base = jersey(g, u, v)
        grip = g.add(g.mul(pearl(g, u, v), .74), g.mul(base, .26))
        fine = g.mul(jersey(g, u, g.mul(v, 1.35)), .92)     # same wales, tighter courses
        h = g.mix(base, grip, dot)
        return g.mix(h, fine, fx) if fx is not None else h
    h = g.mix(field(up, vp, None), field(ud, vd, flex), md)
    h = g.mix(h, .5, g.mul(g.attr("m_tip"), 1.))
    plate = g.sub(1., g.ss(nail, -.22, .06))
    h = g.mul(h, g.sub(1., g.sub(1., g.ss(nail, -.05, .55))))
    nz = g.n("ShaderNodeTexNoise"); nz.inputs["Scale"].default_value = 260; nz.inputs["Detail"].default_value = 2
    geo = g.n("ShaderNodeNewGeometry"); L(geo.outputs["Position"], nz.inputs["Vector"])
    h2 = g.add(h, g.mul(nz.outputs[0], .10, g.sub(1., plate)))
    b = g.n("ShaderNodeBump"); b.inputs["Strength"].default_value = 1.0; b.inputs["Distance"].default_value = .125 * MM
    L(h2, b.inputs["Height"]); L(b.outputs[0], bs.inputs["Normal"])
    # valleys between yarns sit a little darker, grip zones a hair warmer grey
    shade = g.mix(g.add(.84, g.mul(h, .16)), .93, plate)
    shade = g.mul(shade, g.sub(1., g.mul(dot, .015, g.sub(1., plate))))
    c = g.n("ShaderNodeVectorMath", operation="SCALE"); c.inputs[0].default_value = WHITE[:3]; L(shade, c.inputs["Scale"])
    L(c.outputs[0], bs.inputs["Base Color"])
    L(g.mix(.88, .40, plate), bs.inputs["Roughness"]); L(g.mix(.20, .42, plate), bs.inputs["Specular IOR Level"])
    L(g.mix(.10, 0., plate), bs.inputs["Sheen Weight"])

# ---------------------------------------------------------------- studio
W = bpy.data.worlds.new("dark"); S.world = W; W.use_nodes = True
W.node_tree.nodes["Background"].inputs[0].default_value = (.0062, .0065, .0074, 1)
W.node_tree.nodes["Background"].inputs[1].default_value = 1


def aim(ob, at, up=(0, 0, 1)):
    d = (Vector(at) - ob.location).normalized(); x = d.cross(Vector(up)).normalized(); y = x.cross(d)
    ob.matrix_world = Matrix.Translation(ob.location) @ Matrix((x, y, -d)).transposed().to_4x4()


def area(loc, at, size, power, color=(1, 1, 1)):
    l = bpy.data.lights.new("a", "AREA"); l.shape = "RECTANGLE"; l.size, l.size_y = size; l.energy = power; l.color = color
    ob = bpy.data.objects.new("a", l); S.collection.objects.link(ob); ob.location = loc; aim(ob, at); return ob


cam = bpy.data.objects.new("cam", bpy.data.cameras.new("cam")); S.collection.objects.link(cam); S.camera = cam
R = S.render
# view: eye direction, target, up, focal or ortho width, aspect(h/w), roll, lights in camera space (right, up, toward)
V = {
    "hero":  dict(eye=(-.42, -.10, -1), at=(-14, 80, -22), up=(.0, 1, 0), lens=160, dist=11.2, asp=1.25, roll=-14),
    "back":  dict(eye=(-.62, -.12, 1), at=(-12, 82, -16), up=(0, 1, 0), lens=165, dist=11.6, asp=1.25, roll=10),
    "side":  dict(eye=(-1, -.05, .1), at=(-20, 84, -20), up=(0, 1, 0), lens=165, dist=11.6, asp=1.25, roll=0),
    "detail": dict(eye=(-.42, -.10, -1), at=(-24, 150, -12), up=(0, 1, 0), lens=230, dist=11, asp=.75, roll=-14),
    "nail":  dict(eye=(-.62, .5, 1), at=(-16, 153, -14), up=(0, 1, 0), lens=250, dist=11, asp=.75, roll=10),
    "plan_back": dict(eye=(0, 0, 1), at=(-14, 92, 0), up=(0, 1, 0), ortho=215, asp=1.06, roll=0),
    "plan_palm": dict(eye=(0, 0, -1), at=(-14, 92, 0), up=(0, 1, 0), ortho=215, asp=1.06, roll=0),
    "plan_side": dict(eye=(1, 0, 0), at=(0, 92, -8), up=(0, 1, 0), ortho=215, asp=1.06, roll=0),
}[o.view]
at = Vector(V["at"]) * MM; e = Vector(V["eye"]).normalized()
cam.location = at + e * V.get("dist", 12); aim(cam, at, V["up"])
cam.matrix_world = cam.matrix_world @ Matrix.Rotation(math.radians(V["roll"]), 4, "Z")
if "ortho" in V: cam.data.type = "ORTHO"; cam.data.ortho_scale = V["ortho"] * MM * max(1, V["asp"])
else: cam.data.lens = V["lens"]; cam.data.sensor_width = 36
cam.data.sensor_fit = "AUTO"
M = cam.matrix_world.to_3x3(); cx, cy, cz = M.col


def cl(r, u, t, size, p, c=(1, 1, 1), to=(0, 0, 0)):
    return area(at + cx * r + cy * u + cz * t, at + cx * to[0] + cy * to[1] + cz * to[2], size, p, c)


if o.view.startswith("plan"):
    cl(-3.6, 2.8, 1.9, (1.2, 2.2), 215); cl(3.8, .4, .5, (.8, 3), 30, (.93, .965, 1)); cl(0, 0, 7, (5, 5), 16)
else:
    cl(3.3, 3.3, 1.9, (1.5, 2.2), 245, (1, .985, .96))        # raking key from the thumb side
    cl(-3.4, 1.2, -2.6, (.6, 3.4), 70, (.93, .965, 1))        # thin cool rim, opposite edge
    cl(-1.5, 2.5, 5.5, (4, 4), 6)                            # low fill so white stays white
R.engine = "CYCLES"; C = S.cycles; C.samples = o.samples; C.use_denoising = True; C.adaptive_threshold = .012
C.max_bounces = 6; C.diffuse_bounces = 4
if o.gpu:
    p = bpy.context.preferences.addons["cycles"].preferences; p.compute_device_type = "OPTIX"; p.get_devices()
    for d in p.devices: d.use = d.type == "OPTIX"
    C.device = "GPU"; C.denoiser = "OPTIX"
else:
    R.threads_mode = "FIXED"; R.threads = o.threads
C.denoising_input_passes = "RGB_ALBEDO_NORMAL"
R.resolution_x = o.width; R.resolution_y = int(o.width * V["asp"])
R.film_transparent = o.alpha
S.view_settings.view_transform = "AgX"; S.view_settings.look = "AgX - Medium High Contrast"; S.view_settings.exposure = .95 + o.exposure
R.image_settings.file_format = "PNG"; R.image_settings.color_depth = "8"; R.filepath = o.out
if o.save: bpy.ops.wm.save_as_mainfile(filepath=o.save, compress=True)
bpy.ops.render.render(write_still=True)
print("saved", o.out)
