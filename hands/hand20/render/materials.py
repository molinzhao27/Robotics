"""HAND20 colour, material and finish. Colours are the sRGB values in style.md.

Every finish is a shader. Grain, knit and rounded edges change the shading
normal only, never the CAD silhouette. Lengths in the shaders are mm.
"""

import re

import bpy
import numpy as np

import cad
import hand20_white
from finishes import classify, own_colour
from release import TIP

MM = 1e-3


def linear(code):
    c = np.array([int(code[i : i + 2], 16) for i in (1, 3, 5)]) / 255
    return tuple(np.where(c <= 0.04045, c / 12.92, ((c + 0.055) / 1.055) ** 2.4)) + (1.0,)


class Graph:
    """Small wrapper: call with a node name, get its output socket."""

    def __init__(self, name):
        self.material = bpy.data.materials.new(name)
        self.tree = self.material.node_tree
        self.tree.nodes.clear()

    def __call__(self, kind, out=0, props=None, **inputs):
        node = self.tree.nodes.new(f"ShaderNode{kind}")
        for key, value in (props or {}).items():
            setattr(node, key, value)
        for key, value in inputs.items():
            key = int(key[1:]) if re.fullmatch(r"i\d+", key) else key.replace("_", " ")
            socket = node.inputs[key]
            if isinstance(value, bpy.types.NodeSocket):
                self.tree.links.new(value, socket)
            else:
                socket.default_value = value
        return node.outputs[out]

    def attr(self, name):
        return self("Attribute", 1, {"attribute_name": name})

    def math(self, op, a, b=0.0, c=0.0):
        return self("Math", 0, {"operation": op}, i0=a, i1=b, i2=c)

    def vec(self, op, a, b=(0, 0, 0), out=0):
        return self("VectorMath", out, {"operation": op}, i0=a, i1=b)

    def ramp(self, x, lo, hi, a=0.0, b=1.0):
        return self("MapRange", 0, {"interpolation_type": "SMOOTHSTEP"},
                    i0=x, i1=lo, i2=hi, i3=a, i4=b)

    def mix(self, f, a, b, kind="FLOAT"):
        # Socket order in the Mix node: factor, then float, vector and colour pairs.
        at, out = {"FLOAT": (2, 0), "VECTOR": (4, 1), "RGBA": (6, 2)}[kind]
        return self("Mix", out, {"data_type": kind}, **{"i0": f, f"i{at}": a, f"i{at + 1}": b})

    def noise(self, vector, scale, detail=2.0, rough=0.5):
        return self("TexNoise", 0, Vector=vector, Scale=scale, Detail=detail, Roughness=rough)

    def edge(self, radius_mm, samples=6):
        """Light-catching edge. Real parts are never infinitely sharp."""
        return self("Bevel", 0, {"samples": samples}, Radius=radius_mm * MM)

    def bump(self, height, depth_mm, normal=None):
        """Height 0 to 1 spans depth_mm."""
        kw = {} if normal is None else {"Normal": normal}
        return self("Bump", 0, Height=height, Strength=1.0, Distance=depth_mm * MM, **kw)

    def surface(self, **inputs):
        self.tree.links.new(self("BsdfPrincipled", 0, **inputs),
                            self.tree.nodes.new("ShaderNodeOutputMaterial").inputs[0])
        return self.material


# ---------------------------------------------------------------- hard parts
def handled(g, level, amount=0.16):
    """Slow uneven sheen over the tool marks, so a flat face is not one flat grey."""
    cloud = g.noise(g.attr("cad"), 0.22, 3.0, 0.55)
    return g.math("ADD", level, g.math("MULTIPLY", g.math("SUBTRACT", cloud, 0.5), amount * 2))


def turned_metal(name, code, rough, aniso=0.45, grain=0.0005, turned=True):
    """Satin metal. Turned parts carry concentric tool marks about their axis."""
    g = Graph(name)
    if not turned:
        p = g.attr("cad")
        fine = g.noise(g.vec("MULTIPLY", p, (0.25, 0.25, 9.0)), 1.0, 3.0)
        return g.surface(Base_Color=linear(code), Metallic=1.0,
                         Roughness=g.ramp(fine, 0.25, 0.75, rough - 0.04, rough + 0.06),
                         Normal=g.bump(fine, grain, g.edge(0.12)))
    split = g("SeparateXYZ", 0, Vector=g.attr("lathe")).node
    x, y, z = split.outputs
    radius = g.math("SQRT", g.math("ADD", g.math("MULTIPLY", y, y), g.math("MULTIPLY", z, z)))
    ring = g("CombineXYZ", 0, X=radius, Y=x)
    fine = g.noise(ring, 7.0, 2.0, 0.6)
    broad = g.noise(ring, 1.6, 1.0)
    tangent = g("VectorTransform", 0, {"vector_type": "VECTOR", "convert_from": "OBJECT",
                                       "convert_to": "WORLD"}, Vector=g.attr("turning"))
    level = g.math("ADD", g.math("MULTIPLY", fine, 0.7), g.math("MULTIPLY", broad, 0.3))
    level = handled(g, level)
    return g.surface(Base_Color=linear(code), Metallic=1.0, Anisotropic=aniso,
                     Tangent=g.vec("NORMALIZE", tangent),
                     Roughness=g.ramp(level, 0.3, 0.7, rough - 0.05, rough + 0.06),
                     Normal=g.bump(fine, grain, g.edge(0.14)))


def satin(name, code, rough, coat=0.0, grain=0.0, scale=7.0, edge=0.18, ior=1.5, metallic=0.0):
    """Anodised, moulded or printed part with an optional isotropic blast texture."""
    g = Graph(name)
    normal = g.edge(edge)
    level = rough
    if grain:
        blast = g.noise(g.attr("cad"), scale, 2.0, 0.6)
        normal = g.bump(blast, grain, normal)
        level = g.ramp(blast, 0.3, 0.7, rough - 0.04, rough + 0.05)
    return g.surface(Base_Color=linear(code), Roughness=level, IOR=ior, Metallic=metallic,
                     Coat_Weight=coat, Coat_Roughness=0.25, Normal=normal)


def machined(name, code, rough, streak, aniso, blast=0.0):
    """Cut or ground metal, marks along the link. `blast` adds an isotropic etch."""
    g = Graph(name)
    p = g.attr("cad")
    fine = g.noise(g.vec("MULTIPLY", p, (9.0, 0.22, 9.0)), 1.0, 3.0, 0.6)
    broad = g.noise(g.vec("MULTIPLY", p, (0.7, 0.05, 0.7)), 1.0, 2.0)
    level = handled(g, g.math("ADD", g.math("MULTIPLY", fine, 0.7), g.math("MULTIPLY", broad, 0.3)))
    normal = g.bump(fine, streak, g.edge(0.10, 8))
    if blast:
        normal = g.bump(g.noise(p, 7.0, 2.0, 0.6), blast, normal)
    tangent = g("VectorTransform", 0, {"vector_type": "VECTOR", "convert_from": "OBJECT",
                                       "convert_to": "WORLD"}, Vector=(0.0, 1.0, 0.0))
    return g.surface(Base_Color=linear(code), Metallic=1.0, Anisotropic=aniso,
                     Tangent=g.vec("NORMALIZE", tangent), Normal=normal,
                     Roughness=g.ramp(level, 0.3, 0.7, rough - 0.05, rough + 0.06))


# Size 4 hexalobular socket as the baseline CAD models it: across lobes, across
# valleys, depth. LOBE is the lobe tip radius, in the proportion of a size 6.
SOCKET, LOBE = (1.32, 0.93, 0.30), 0.10


def t4_screw(name, code, rough):
    """Low head with a drawn T4 socket. Shading only, the CAD head stays a flat disc.

    The outline is evaluated at the surface and again 0.30 mm down the line of
    sight, so floor and wall shift with the view as they would in a real socket.
    """
    g = Graph(name)
    across, valley, depth = SOCKET
    c30, s30 = 3**0.5 / 2, 0.5
    d1 = across / 2 - LOBE
    # Valley radius that makes both arcs tangent.
    ri = (d1**2 + valley**2 / 4 - d1 * valley * c30 - LOBE**2) / (2 * LOBE + 2 * d1 * c30 - valley)
    d2 = valley / 2 + ri
    cx, cy = d2 * c30, d2 * s30

    def inside(u, v):
        """Distance to the outline in mm, positive inside."""
        r = g.math("SQRT", g.math("ADD", g.math("MULTIPLY", u, u), g.math("MULTIPLY", v, v)))
        a = g.math("PINGPONG", g.math("ARCTAN2", v, u), np.pi / 6)
        x, y = g.math("MULTIPLY", r, g.math("COSINE", a)), g.math("MULTIPLY", r, g.math("SINE", a))

        def away(px, py):
            dx, dy = g.math("SUBTRACT", x, px), g.math("SUBTRACT", y, py)
            return g.math("SQRT", g.math("ADD", g.math("MULTIPLY", dx, dx), g.math("MULTIPLY", dy, dy)))

        # Which arc is nearest: the line through both centres divides them.
        turn = g.math("SUBTRACT", g.math("MULTIPLY", g.math("SUBTRACT", x, d1), cy),
                      g.math("MULTIPLY", y, cx - d1))
        return g.mix(g.math("GREATER_THAN", turn, 0.0), g.math("SUBTRACT", away(cx, cy), ri),
                     g.math("SUBTRACT", LOBE, away(d1, 0.0)))

    u, v, w = g("SeparateXYZ", 0, Vector=g.attr("socket")).node.outputs
    sight = g("VectorTransform", 0, {"vector_type": "VECTOR", "convert_from": "WORLD",
                                     "convert_to": "OBJECT"}, Vector=g("NewGeometry", 4))
    sx, sz = g.attr("socket_x"), g.attr("socket_z")
    down = g.math("DIVIDE", depth, g.math("MAXIMUM", g.vec("DOT_PRODUCT", sight, sz, 1), 0.15))
    slide = lambda axis: g.math("MULTIPLY", g.vec("DOT_PRODUCT", sight, axis, 1), down)  # noqa: E731
    rim = inside(u, v)
    floor = inside(g.math("SUBTRACT", u, slide(sx)),
                   g.math("SUBTRACT", v, slide(g.vec("CROSS_PRODUCT", sz, sx))))
    top = g.math("GREATER_THAN", w, -0.02)  # the head face only, never the tip or sides
    hole = g.math("MULTIPLY", g.ramp(rim, -0.008, 0.008), top)
    dark = g.mix(g.ramp(floor, -0.02, 0.02), linear("#141617"), linear("#26292B"), "RGBA")
    grain = g.noise(g.attr("cad"), 6.0, 2.0, 0.6)
    lip = g.mix(top, 1.0, g.ramp(rim, -0.05, 0.01, 1.0, 0.0))
    return g.surface(Base_Color=g.mix(hole, linear(code), dark, "RGBA"),
                     Metallic=g.math("SUBTRACT", 1.0, hole),
                     Specular_IOR_Level=0.15,
                     Roughness=g.mix(hole, g.ramp(grain, 0.3, 0.7, rough - 0.03, rough + 0.05), 0.7),
                     Normal=g.bump(lip, 0.02, g.edge(0.05)))


def paint(name, code):
    """Eggshell white over a sanded shell, with barely visible spray texture."""
    g = Graph(name)
    p = g.attr("cad")
    peel, mist = g.noise(p, 0.9, 1.0), g.noise(p, 9.0, 2.0)
    level = g.math("ADD", g.math("MULTIPLY", peel, 0.8), g.math("MULTIPLY", mist, 0.2))
    return g.surface(Base_Color=linear(code), Roughness=0.38, IOR=1.5,
                     Coat_Weight=0.15, Coat_Roughness=0.22,
                     Normal=g.bump(level, 0.006, g.edge(0.30, 8)))


def porcelain_nail(name, code):
    """Satin nail under a thin clear coat: soft body, one broad readable highlight."""
    g = Graph(name)
    p = g.attr("cad")
    breath = g.noise(p, 0.20, 1.0, 0.5)  # polish is never perfectly even
    return g.surface(Base_Color=linear(code), IOR=1.50, Roughness=g.ramp(breath, 0.3, 0.7, 0.31, 0.34),
                     Subsurface_Weight=0.08, Subsurface_Scale=1.2 * MM,
                     Subsurface_Radius=(1.0, 0.85, 0.78),
                     Coat_Weight=0.55, Coat_Roughness=0.17, Coat_IOR=1.5,
                     Normal=g.edge(0.08, 8))


def sintered(name, code):
    """Fine powder-bed white: dry, dense and slightly warm, with a grain only a macro resolves."""
    g = Graph(name)
    p = g.attr("cad")
    grain, cloud = g.noise(p, 5.5, 3.0, 0.65), g.noise(p, 0.16, 2.0)
    tone = g("VectorMath", 0, {"operation": "SCALE"}, i0=linear(code)[:3], Scale=g.ramp(cloud, 0.3, 0.7, 0.985, 1.0))
    return g.surface(Base_Color=tone, Roughness=g.ramp(grain, 0.3, 0.7, 0.54, 0.66), IOR=1.48,
                     Diffuse_Roughness=0.35, Specular_IOR_Level=0.42,
                     Subsurface_Weight=0.05, Subsurface_Scale=0.8 * MM, Subsurface_Radius=(1.0, 0.9, 0.8),
                     Normal=g.bump(grain, 0.012, g.edge(0.32, 8)))


def petg_nail(name, code):
    """Satin PETG nail. No clear coat: its gloss against the matte shell and a rounded rim that
    catches the light are what separate it from the shell at a distance."""
    g = Graph(name)
    breath = g.noise(g.attr("cad"), 0.20, 1.0, 0.5)
    return g.surface(Base_Color=linear(code), IOR=1.57, Roughness=g.ramp(breath, 0.3, 0.7, 0.21, 0.25),
                     Subsurface_Weight=0.06, Subsurface_Scale=1.0 * MM, Subsurface_Radius=(1.0, 0.9, 0.8),
                     Normal=g.edge(0.20, 8))


# ---------------------------------------------------------------- soft covers
def silicone(name, code):
    """Pearl skin, a fine matte shell: shallow scattering under one broad, dry highlight."""
    g = Graph(name)
    p = g.attr("cad")
    pore = g.noise(p, 3.2, 3.0, 0.6)
    fresnel = g("LayerWeight", 1, Blend=0.35)
    pearl = g.mix(g.math("MULTIPLY", fresnel, 0.35), linear(code), linear("#F7F2F1"), "RGBA")
    return g.surface(Base_Color=pearl, IOR=1.43,
                     Roughness=g.ramp(pore, 0.3, 0.7, 0.50, 0.57),
                     Subsurface_Weight=0.22, Subsurface_Scale=2.6 * MM,
                     Subsurface_Radius=(1.0, 0.72, 0.55),
                     Coat_Weight=0.10, Coat_Roughness=0.42, Coat_IOR=1.42,
                     Normal=g.bump(pore, 0.004))


KNIT_MEAN = 0.65  # tile relief whose shade is the average of the tile's


def knit_tile(wales=8, courses=10, px=56, aspect=0.8):
    """Tiling plain-knit relief from interlooped yarn centre lines, 0 to 1."""
    name = "HAND20 knit relief"
    if name in bpy.data.images:
        return bpy.data.images[name]
    rng = np.random.default_rng(20)
    w, h, ph = wales * px, round(courses * px * aspect), px * aspect
    height = np.full((h, w), -1.0)
    swing, depth, yarn = 0.225, 0.15, 0.205  # in wales
    t = np.linspace(0, 2 * np.pi * wales, wales * 240, endpoint=False)
    wander = lambda amp: sum(amp * rng.normal() * np.sin(t / wales * k + rng.uniform(0, 6.28))  # noqa: E731
                             for k in range(1, 9))
    reach = int(yarn * px) + 2
    oy, ox = np.mgrid[-reach : reach + 1, -reach : reach + 1]
    for row in range(courses):
        cx = (t / (2 * np.pi) + swing * np.sin(2 * t) + wander(0.008)) * px
        cy = (row + 0.5 + 0.8 * np.cos(t) + wander(0.010)) * ph
        cz = -depth * np.cos(2 * t) - 0.09 * np.cos(t)
        dx, dy = np.gradient(cx), np.gradient(cy)
        n = np.hypot(dx, dy)
        run = np.cumsum(n) / px
        for i in range(len(t)):
            ix, iy = int(round(cx[i])), int(round(cy[i]))
            qx, qy = ox + ix - cx[i], oy + iy - cy[i]
            d = np.hypot(qx, qy) / px / yarn
            m = d < 1
            across = (qy[m] * dx[i] - qx[m] * dy[i]) / n[i] / px / yarn
            ply = 0.13 * np.abs(np.cos(9.7 * run[i] + 1.5 * np.arcsin(np.clip(across, -1, 1))))
            z = cz[i] + yarn * (np.sqrt(1 - d[m] ** 2) + ply)
            yy, xx = (oy[m] + iy) % h, (ox[m] + ix) % w
            better = z > height[yy, xx]
            height[yy[better], xx[better]] = z[better]
    level = np.clip((height + 0.22) / (height.max() + 0.22), 0, 1)
    return _image(name, np.repeat(level[..., None], 3, 2))


def dot_tile(px=48):
    """Two domes in a cell of 1 by sqrt(3): a tiling hexagonal lattice."""
    name = "HAND20 grip dots"
    if name in bpy.data.images:
        return bpy.data.images[name]
    w, h = px, round(px * 3**0.5)
    y, x = np.mgrid[0:h, 0:w]
    x, y = (x + 0.5) / w, (y + 0.5) / h * 3**0.5
    d = np.full(x.shape, 9.0)
    for cx, cy in ((0, 0), (1, 0), (0, 3**0.5), (1, 3**0.5), (0.5, 3**0.5 / 2)):
        d = np.minimum(d, np.hypot(x - cx, y - cy))
    level = np.sqrt(np.clip(1 - (d / 0.33) ** 2, 0, 1))
    return _image(name, np.repeat(level[..., None], 3, 2))


def _image(name, rgb):
    h, w, _ = rgb.shape
    image = bpy.data.images.new(name, w, h, float_buffer=True, is_data=True)
    rgba = np.ones((h, w, 4), "f4")
    rgba[..., :3] = rgb
    image.pixels.foreach_set(rgba.ravel())
    image.pack()
    return image


# Neutral-hand map area in mm: x0, x1, y0, y1. The thumb has its own flat frame.
HAND_AREA, THUMB_AREA = (-75.0, 75.0, -10.0, 215.0), (-30.0, 30.0, -45.0, 75.0)


def _ellipse(x, y, cx, cy, rx, ry, degrees=0.0, power=2.4):
    """Signed distance-like value in mm, positive inside."""
    a = np.radians(degrees)
    u, v = (x - cx) * np.cos(a) + (y - cy) * np.sin(a), (y - cy) * np.cos(a) - (x - cx) * np.sin(a)
    return (1 - (np.abs(u / rx) ** power + np.abs(v / ry) ** power) ** (1 / power)) * min(rx, ry)


def zone_maps(export, px=5):
    """Where grip dots go, palm side only, as a distance in mm packed about 0.5."""
    N = {k: T[:3, 3] * 1e3 for k, T in export.neutral().items()}

    def grid(area):
        x0, x1, y0, y1 = area
        return np.meshgrid(np.arange(x0 + 0.5 / px, x1, 1 / px), np.arange(y0 + 0.5 / px, y1, 1 / px))

    x, y = grid(HAND_AREA)
    # Thenar and heel: two long ovals, as on a palm rather than a grid.
    root, knuckle = N["thumb_opposition"], N["thumb_mcp"]
    lean = np.degrees(np.arctan2(knuckle[1] - root[1], knuckle[0] - root[0])) - 90
    centre = (root + knuckle) / 2 + [9, -1, 0]
    heel = 0.62 * N["little_mcp"][0]
    dots = np.maximum(_ellipse(x, y, centre[0], centre[1], 14.5, 29, 0.8 * lean, 2.1),
                      _ellipse(x, y, heel, 41, 14.5, 31, 7, 2.1))
    # One pill across the palm under the four knuckles.
    first, last = N["index_mcp"], N["little_mcp"]
    middle, across = (first + last) / 2, first - last
    dots = np.maximum(dots, _ellipse(x, y, middle[0], middle[1] - 2, np.hypot(*across[:2]) / 2 + 5, 7.5,
                                     np.degrees(np.arctan2(across[1], across[0])), 3.0))
    for digit in ("index", "middle", "ring", "little"):
        # Along and across each finger, including any fan built into its base.
        (cx, cy, _), tip = N[f"{digit}_dip"], TIP[digit]
        ax, ay = export.neutral()[f"{digit}_dip"][:2, 1]
        u, v = (x - cx) * ay - (y - cy) * ax, (x - cx) * ax + (y - cy) * ay
        dots = np.maximum(dots, _ellipse(u, v, 0, 0.55 * tip, 10.5, 0.46 * tip))
    x2, y2 = grid(THUMB_AREA)
    ip = np.linalg.norm(N["thumb_ip"] - N["thumb_mcp"])
    thumb_dots = _ellipse(x2, y2, 0, ip + 0.52 * TIP["thumb"], 11.5, 0.46 * TIP["thumb"])
    pack = lambda a: np.clip(np.stack([a / 4] * 3, -1) + 0.5, 0, 1)  # noqa: E731
    return _image("HAND20 zones, hand", pack(dots)), _image("HAND20 zones, thumb", pack(thumb_dots))


def cloth(name, code, export, wale=0.80, relief=0.10, zoned=True, dots=True, sheen=0.22):
    """Taut seamless knit, drawn in neutral-hand coordinates.

    One yarn, one gauge and one white throughout. Wales run round each digit as on a
    tube and lie flat across the palm. Tiny silicone dots cover only the pads.
    All of it is shading.
    """
    g = Graph(name)
    p, n = g.attr("rest"), g.attr("rest_normal")
    split = lambda v: g("SeparateXYZ", 0, Vector=v).node.outputs  # noqa: E731
    # Inside a cylinder about the thumb, use its own rolled frame.
    T = np.linalg.inv(export.neutral()["thumb_mcp"])
    T[:3, 3] *= 1e3

    def framed(v, T, shift=1.0):
        return g("CombineXYZ", 0, **{
            k: g.math("ADD", g.vec("DOT_PRODUCT", v, tuple(T[i, :3]), 1), float(T[i, 3]) * shift)
            for i, k in enumerate("XYZ")})

    q, m = framed(p, T), framed(n, T, 0.0)
    s = split(q)
    axial = g.math("SQRT", g.math("ADD", g.math("MULTIPLY", s[0], s[0]), g.math("MULTIPLY", s[2], s[2])))
    thumb = g.math("MULTIPLY", g.math("GREATER_THAN", s[1], -3.0), g.math("LESS_THAN", axial, 21.0))
    hand = split(p)
    p, n = g.mix(thumb, p, q, "VECTOR"), g.mix(thumb, n, m, "VECTOR")
    c, normal = split(p), split(n)
    a = split(g.vec("ABSOLUTE", n))
    side = g.ramp(g.math("SUBTRACT", a[0], a[2]), -0.16, 0.16)
    end = g.ramp(g.math("SUBTRACT", a[1], g.math("MAXIMUM", a[0], a[2])), -0.02, 0.10)

    def tile(image, u, v, width, height):
        uv = g("CombineXYZ", 0, X=g.math("MULTIPLY", u, 1 / width), Y=g.math("MULTIPLY", v, 1 / height))
        return g("TexImage", 0, {"image": image, "interpolation": "Linear"}, Vector=uv)

    # Fingers are tubes: a flat projection from two sides beats against itself on their
    # shoulders. The circumference is a whole number of tiles, so the wrap has no seam.
    def tube(q):
        c = split(q)
        around = 8 * wale * round(2 * np.pi * 9.4 / (8 * wale)) / (2 * np.pi)
        u = g.math("MULTIPLY", g.math("ARCTAN2", c[0], c[2]), around)
        return tile(knit_tile(), u, c[1], 8 * wale, 8 * wale)

    sheet = lambda u, v: tile(knit_tile(), u, v, 8 * wale, 8 * wale)  # noqa: E731
    flat = g.mix(end, g.mix(side, sheet(c[0], c[1]), sheet(c[2], c[1])), sheet(c[0], c[2]))
    N, near, local = export.neutral(), 99.0, q
    finger = 0.0
    for digit in ("index", "middle", "ring", "little"):
        D = np.linalg.inv(N[f"{digit}_mcp"])
        D[:3, 3] *= 1e3
        f = framed(g.attr("rest"), D)
        off = g.math("ABSOLUTE", split(f)[0])
        mine = g.math("LESS_THAN", off, near)
        past = g.ramp(split(f)[1], 17.0, 25.0)  # beyond the web
        local, finger = g.mix(mine, local, f, "VECTOR"), g.mix(mine, finger, past)
        near = g.math("MINIMUM", off, near)
    local = g.mix(thumb, local, q, "VECTOR")
    round_ = g.mix(thumb, finger, g.ramp(s[1], 2.0, 10.0))
    cap = g.ramp(a[1], 0.72, 0.86)  # the closed end, where wales would meet at a point
    height, rough = g.mix(g.math("MULTIPLY", round_, g.math("SUBTRACT", 1.0, cap)), flat, tube(local)), 0.86
    # Pulled past this the pattern would smear, so it goes over into plain cloth of the same tone.
    height = g.mix(g.ramp(split(g.attr("strain"))[0], 0.45, 0.90), height, KNIT_MEAN)
    fuzz = g.noise(p, 11.0, 3.0, 0.7)
    dot = 0.0
    if zoned and dots:
        maps = zone_maps(export)

        def zone(image, area, xy):
            x0, x1, y0, y1 = area
            uv = g("CombineXYZ", 0, X=g("MapRange", 0, i0=xy[0], i1=x0, i2=x1),
                   Y=g("MapRange", 0, i0=xy[1], i1=y0, i2=y1))
            return g("TexImage", 0, {"image": image, "extension": "EXTEND"}, Vector=uv)

        z = split(g.mix(thumb, zone(maps[0], HAND_AREA, hand), zone(maps[1], THUMB_AREA, s), "RGBA"))
        palmar = g.ramp(normal[2], -0.55, -0.15, 1.0, 0.0)
        pitch = 1.0
        lattice = tile(dot_tile(), c[0], c[1], pitch, pitch * 3**0.5)
        dot = g.math("MULTIPLY", lattice, g.math("MULTIPLY", palmar, g.ramp(z[0], 0.48, 0.80)))
        rough = g.ramp(dot, 0.02, 0.3, 0.86, 0.55)
    base = linear(code)
    shade = g.ramp(height, 0.05, 0.75, 0.86, 1.01)
    shade = g.math("MAXIMUM", shade, g.ramp(dot, 0.0, 0.2, 0.0, 1.0))
    colour = g("VectorMath", 0, {"operation": "SCALE"}, i0=base[:3], Scale=shade)
    level = g.math("ADD", g.math("MULTIPLY", height, 0.92), g.math("MULTIPLY", fuzz, 0.08))
    bumped = g.bump(level, relief)
    if zoned and dots:
        bumped = g.bump(dot, 0.055, bumped)
    return g.surface(Base_Color=colour, Roughness=rough, Specular_IOR_Level=0.25,
                     Sheen_Weight=sheen, Sheen_Roughness=0.35, Diffuse_Roughness=0.6, Normal=bumped)


# ----------------------------------------------------------------- the library
def contact_satin(name, code):
    """One surface recipe for the cast cups, thumb pad and matching structural coating."""
    return satin(name, code, 0.50, 0.0, 0.004, 3.0, 0.34, ior=1.49)


# Swatches in style.md are appearances. Bronze and teal carry a slightly lifted or
# muted base so the lit part, not the shader input, lands on the swatch.
FINISHES = {
    "gear": lambda: turned_metal("Hardened gear steel, ground", "#A9A8A4", 0.27, 0.55, 0.0006),
    "rope": lambda: satin("Bare 316 rope", "#B9BABA", 0.30, edge=0.03, metallic=1.0),
    "screw_steel": lambda: satin("Stainless screws", "#8E9294", 0.30, edge=0.06, metallic=1.0),
    "nickel": lambda: turned_metal("Drive, brushed stainless", "#B8BCBE", 0.30, 0.58, 0.0006),
    "rotor": lambda: turned_metal("Drive output, brushed steel", "#C4C7C8", 0.24, 0.78, 0.0006),
    "bronze": lambda: turned_metal("Pivot, bronze anodise", "#C9AA7B", 0.30, 0.6),
    "bronze_flat": lambda: turned_metal("Bronze line", "#C9AA7B", 0.30, turned=False),
    "aluminium": lambda: turned_metal("Milled aluminium", "#C2C5C6", 0.32, turned=False),
    "brass": lambda: turned_metal("Brass", "#C6A15B", 0.30, turned=False),
    "gold": lambda: turned_metal("Contacts", "#D5A755", 0.28, turned=False),
    "screw": lambda: satin("Black oxide screws", "#43484D", 0.34, edge=0.06, ior=1.9, metallic=0.72),
    "screw_t4": lambda: t4_screw("Black oxide screws, T4 socket drawn", "#484D52", 0.34),
    "screw_t4_plain": lambda: t4_screw("Stainless screws, T4 socket drawn", "#A9AAA9", 0.34),
    # Etched and anodised aluminium scatters more than ground, oxidised steel.
    "anodise": lambda: machined("Aluminium, graphite anodise", "#505255", 0.36, 0.0007, 0.42, 0.0010),
    "oxide": lambda: machined("Steel, black oxide, ground", "#48494B", 0.29, 0.0010, 0.55),
    "steel": lambda: machined("Steel, brushed", "#969A9D", 0.32, 0.0008, 0.50),
    "structure": lambda: satin("Satin-black resin", "#212325", 0.44, 0.14, 0.006, 5.5, 0.20),
    # The printed palm and wrist: a dry, even matte, a step lighter than the tips, so the
    # exposed end reads as the housing it is.
    "shell": lambda: satin("Graphite print, fine matte", "#2D3033", 0.47, 0.10, 0.010, 5.5, 0.34),
    "flex": lambda: satin("Amber insulated wiring", "#9B5B26", 0.38, 0.22, edge=0.06),
    "tap": lambda: satin("Dark polyimide motor tap", "#262524", 0.42, 0.14, edge=0.06),
    "splice": lambda: satin("Amber insulation", "#965624", 0.42, 0.14, edge=0.08),
    "board": lambda: satin("Charcoal FR-4 solder mask", "#1D2829", 0.38, 0.30, edge=0.08),
    "connector": lambda: satin("Connector body", "#383F44", 0.42, edge=0.08),
    "rubber": lambda: satin("Graphite elastomer", "#2A2F33", 0.64, 0.0, 0.006, 5.0, 0.2),
    "pad": lambda: satin("Warm grey grip", "#8E918F", 0.75, 0.0, 0.010, 4.0, 0.2),
    "silicone": lambda code="#F6F2EC": silicone("Pearl silicone", code),
    "paint": lambda: paint("Eggshell white", "#F4F5F3"),
    "sintered": lambda: sintered("Sintered white", "#EBE8E1"),
    # The covers' whites. Each takes the CAD colour of its part, the default is for a GLB without one.
    # TPU 95A is a little darker, warmer and drier than the PETG beside it.
    "petg": lambda code="#F0F0ED": satin("Matte white PETG", code, 0.58, 0.0, 0.010, 5.5, 0.30, ior=1.57),
    "petg_nail": lambda code="#F8F7F2": petg_nail("Satin warm-white PETG nail", code),
    "tpu": lambda code="#E6E5E0": satin("Soft warm-white TPU 95A", code, 0.72, 0.0, 0.012, 4.0, 0.34, ior=1.50),
    # Cast in an open mould: smoother than the printed whites, softer edges, no gloss.
    # Cast in a smooth mould, polymer not chosen. The same surface as the thumb pad, in its own CAD colour.
    "elastomer": lambda code=hand20_white.COLOUR: contact_satin("Warm-white cast elastomer", code),
    "urethane": lambda code="#F1F0EC": contact_satin("Warm white polyurethane", code),
    "warm_white": lambda code=hand20_white.COLOUR: contact_satin("Warm-white structural finish", code),
    "grip": lambda code="#F1F0EC": satin("White grip", code, 0.70, 0.0, 0.010, 4.0, 0.2),
    "nail": lambda code="#EFEDE8": porcelain_nail("Porcelain satin nail", code),
    "pivot_dark": lambda: turned_metal("Dark pivot", "#4A5054", 0.27, 0.65),
    "section": lambda: satin("Section face", "#D8CFC2", 0.80, edge=0.02),
}
CLOTHS = {
    # No dots unless the cover asks for them by name, so none are mapped on by default.
    "knit": dict(code="#EAEAE8", wale=0.62, relief=0.085, dots=False),
    "knit_dots": dict(code="#EAEAE8", wale=0.62, relief=0.085),
    "twill": dict(code="#F2F2EF", wale=0.40, relief=0.032, zoned=False),
}
class Library:
    def __init__(self):
        self.made, self.unmapped = {}, {}

    def finish(self, key, export=None, code=None):
        own = dict(code=code) if code else {}
        name = " ".join([key, *own.values()])
        if key not in CLOTHS:
            if name not in self.made:
                self.made[name] = FINISHES[key](**own)
            return self.made[name]
        # The knit is mapped on the straight hand, so it depends on the skeleton.
        name += f" {export.manifest['skeleton_sha256'][:8]}"
        if name not in self.made:
            self.made[name] = cloth(f"HAND20 {name}", export=export, **{**CLOTHS[key], **own})
        return self.made[name]

    def pick(self, row, export):
        key = classify(row)
        if cad.socket(export, row):
            key = "screw_t4" if key == "screw" else "screw_t4_plain"
        if key is None:  # keep the CAD colour and say so in the report
            self.unmapped[row["name"]] = f"{row['material']} {row['color']}"
            key = f"cad {row['color']}"
            if key not in self.made:
                self.made[key] = satin(key, row["color"], 0.5)
            return key, self.made[key]
        return key, self.finish(key, export, own_colour(row, key))
