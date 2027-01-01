"""Build a desk scene around the arm: a 16-inch MacBook Pro and any number of small objects.

Frame: the arm's yaw axis is the origin and the arm is clamped to the desk's SIDE edge. +X points
across the desk, +Y toward the back of the desk, so someone using the laptop sits at -Y.
Lengths are metres in this file unless a name ends in _mm.
"""

from __future__ import annotations

import copy
import io
from dataclasses import dataclass, field, replace
from functools import cache
from xml.etree import ElementTree as ET

import mujoco as mj
import numpy as np
from PIL import Image, ImageDraw, ImageFont
from scipy.spatial import ConvexHull

from . import ARM, STAMP

ARM_XML = ARM / STAMP["variant"] / "sim/deskarm.xml"
# Desk edges in metres. The clamp hangs on the short -X side; the laptop user sits at -Y.
DESK_X, DESK_Y, DESK_T = (-0.038, 1.162), (-0.30, 0.30), 0.020

# 16-inch MacBook Pro outer size from Apple's specification.
MAC_W, MAC_D, MAC_H = 0.3557, 0.2481, 0.0168
# Everything below is an ESTIMATE. Measure the real laptop before trusting it.
DECK_TOP = 0.0113
LID_T = 0.0048
PITCH = 0.0190
CAP = 0.0164
TRAVEL = 0.0010
FIELD_BACK = 0.021  # hinge edge to the back of the function row

ROWS = [
    [("esc", 1.5)] + [(f"f{i}", 1) for i in range(1, 13)] + [("power", 1)],
    [(c, 1) for c in "`1234567890-="] + [("delete", 1.5)],
    [("tab", 1.5)] + [(c, 1) for c in "qwertyuiop[]\\"],
    [("caps", 1.75)] + [(c, 1) for c in "asdfghjkl;'"] + [("return", 1.75)],
    [("shift", 2.25)] + [(c, 1) for c in "zxcvbnm,./"] + [("rshift", 2.25)],
    [("fn", 1), ("ctrl", 1), ("opt", 1), ("cmd", 1.25), ("space", 5), ("rcmd", 1.25), ("ropt", 1)]
    + [("left", 1), ("updown", 1), ("right", 1)],
]
UNITS = 14.5


def key_layout():
    """name -> (x, y, width, depth) in the laptop frame. Up and down share one column."""
    keys = {}
    for r, row in enumerate(ROWS):
        assert abs(sum(w for _, w in row) - UNITS) < 1e-9
        x = -UNITS / 2 * PITCH
        y = MAC_D / 2 - FIELD_BACK - (r + 0.5) * PITCH
        for name, w in row:
            cx, width = x + w * PITCH / 2, w * PITCH - (PITCH - CAP)
            if name == "updown":
                keys["up"] = (cx, y + CAP / 4, width, CAP / 2 - 0.0006)
                keys["down"] = (cx, y - CAP / 4, width, CAP / 2 - 0.0006)
            else:
                keys[name] = (cx, y, width, CAP)
            x += w * PITCH
    return keys


KEYS = key_layout()


@dataclass(frozen=True)
class Cup:
    """An open, tapered cup. The default is a small hard-plastic cup the jaws can pinch."""

    top_r: float = 0.036
    bottom_r: float = 0.027
    height: float = 0.080
    wall: float = 0.003
    mass: float = 0.030
    rgba: tuple = (0.90, 0.35, 0.22, 1)
    handle: bool = False


MUG = Cup(0.041, 0.040, 0.094, 0.0045, 0.330, (0.93, 0.92, 0.88, 1), True)

# Simple things to put on the desk: shape, MuJoCo half-sizes (m), mass (kg), colour, rest height.
KINDS = {
    "cube": ("box", (0.012, 0.012, 0.012), 0.007, (0.95, 0.68, 0.16, 1), 0.012),
    "ball": ("sphere", (0.016,), 0.012, (0.88, 0.29, 0.25, 1), 0.016),
    "can": ("cylinder", (0.017, 0.030), 0.030, (0.25, 0.52, 0.78, 1), 0.030),
    "marker": ("capsule", (0.0065, 0.055), 0.012, (0.16, 0.22, 0.36, 1), 0.0065),
    "cup": Cup(),
    "mug": MUG,
}


@dataclass(frozen=True)
class Obj:
    """One loose object. xy is its centre in metres, yaw in radians."""

    name: str
    kind: str
    xy: tuple
    yaw: float = 0.0
    rgba: tuple | None = None
    scale: float = 1.0
    friction: float = 0.7
    mass: float | None = None


# Fixed cameras on the desk, never on the arm: eye, target (m) and vertical field of view (deg).
CAMERAS = {
    "front": ((0.32, -0.62, 0.52), (0.30, 0.0, 0.03), 46.0),
    "side": ((0.86, -0.40, 0.58), (0.28, 0.0, 0.04), 40.0),
}


@dataclass(frozen=True)
class Layout:
    """Where everything is. Angles are radians. xy is the object's centre in metres."""

    mac: bool = True
    mac_xy: tuple = (0.300, 0.060)
    mac_yaw: float = 0.0
    lid: float = np.radians(110)
    objects: tuple = (Obj("cup", "cup", (0.190, -0.180)), Obj("cube", "cube", (0.330, -0.190)))
    cameras: dict = field(default_factory=lambda: dict(CAMERAS))
    desk_rgba: tuple = (0.79, 0.68, 0.55, 1)
    key_stiffness: float = 300.0
    key_preload_n: float = 0.35

    def obj(self, name):
        return next(o for o in self.objects if o.name == name)


def nums(v):
    return " ".join(f"{x:.8g}" for x in np.atleast_1d(v))


def add(parent, kind, **kw):
    return ET.SubElement(
        parent, kind, {k: v if isinstance(v, str) else nums(v) for k, v in kw.items()}
    )


def yaw_quat(a):
    return [np.cos(a / 2), 0, 0, np.sin(a / 2)]


# Contact groups: 1 = desk and laptop, 2 = loose objects, 4 = arm (set by the arm export).
FIXED = dict(contype="1", conaffinity="6")
LOOSE = dict(contype="2", conaffinity="7", condim="4", solref="0.005 1")
SEEN = dict(contype="0", conaffinity="0", density="0")


@cache
def legend(name, w, d):
    scale = 5000
    img = Image.new("RGB", (max(16, round(w * scale)), max(16, round(d * scale))), (24, 24, 26))
    label = {
        "space": "", "power": "", "left": "<", "right": ">", "up": "^", "down": "v",
        "rshift": "shift", "rcmd": "cmd", "ropt": "opt",
    }.get(name, name.upper() if len(name) == 1 else name)
    if label:
        font = ImageFont.load_default(size=40 if len(label) == 1 else 21)
        ImageDraw.Draw(img).text(
            (img.width / 2, img.height / 2), label, fill=(235, 235, 235), font=font, anchor="mm"
        )
    out = io.BytesIO()
    img.save(out, "PNG")
    return out.getvalue()


def add_laptop(world, asset, files, s: Layout):
    mac = add(world, "body", name="mac", pos=[*s.mac_xy, 0], quat=yaw_quat(s.mac_yaw))
    metal = dict(rgba="0.30 0.31 0.33 1", friction="0.45 0.003 0.0001", **FIXED)

    def slab(name, x0, x1, y0, y1, z0, z1, **kw):
        attr = metal | kw
        add(mac, "geom", name=name, type="box", pos=[(x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2],
            size=[(x1 - x0) / 2, (y1 - y0) / 2, (z1 - z0) / 2], **attr)

    w, d = MAC_W / 2, MAC_D / 2
    fx = UNITS * PITCH / 2 + 0.001
    fy1 = d - FIELD_BACK + 0.001
    fy0 = fy1 - 6 * PITCH - 0.002
    slab("mac_floor", -w, w, -d, d, 0.001, 0.0088, rgba="0.07 0.07 0.08 1")
    slab("mac_palm", -w, w, -d, fy0, 0.0088, DECK_TOP)
    slab("mac_back", -w, w, fy1, d, 0.0088, DECK_TOP)
    slab("mac_left", -w, -fx, fy0, fy1, 0.0088, DECK_TOP)
    slab("mac_right", fx, w, fy0, fy1, 0.0088, DECK_TOP)
    slab("trackpad", -0.080, 0.080, -d + 0.006, fy0 - 0.006, DECK_TOP, DECK_TOP + 0.0001,
         rgba="0.36 0.37 0.39 1", contype="0", conaffinity="0")
    # The lid pivots at the back edge. lid = 90 degrees is upright, larger leans away.
    t = s.lid - np.pi / 2
    lid = add(mac, "body", name="lid", pos=[0, d - 0.004, DECK_TOP],
              quat=[np.cos(-t / 2), np.sin(-t / 2), 0, 0])
    high = MAC_D - 0.006
    add(lid, "geom", name="mac_lid", type="box", pos=[0, LID_T / 2, high / 2],
        size=[w, LID_T / 2, high / 2], **metal)
    add(lid, "geom", name="screen", type="box", pos=[0, -0.0002, high / 2 + 0.002],
        size=[w - 0.004, 0.0002, high / 2 - 0.006], material="screen", **SEEN)
    add(asset, "material", name="screen", rgba="0.16 0.27 0.44 1", emission="0.6")
    for name, (x, y, kw, kd) in KEYS.items():
        body = add(mac, "body", name=f"key:{name}", pos=[x, y, DECK_TOP - 0.0004])
        k = s.key_stiffness
        add(body, "joint", name=f"key:{name}", type="slide", axis=[0, 0, -1], range=[0, TRAVEL],
            stiffness=k, springref=-s.key_preload_n / k, damping=0.6, armature=0.0005,
            solreflimit=[0.004, 1], solimplimit=[0.995, 0.9999, 0.0001])
        i = len(files)
        files[f"legend{i}.png"] = legend(name, kw, kd)
        add(asset, "texture", name=f"legend{i}", type="2d", file=f"legend{i}.png")
        add(asset, "material", name=f"cap{i}", texture=f"legend{i}", specular="0.1")
        add(body, "geom", name=f"key:{name}", type="box", size=[kw / 2, kd / 2, 0.0004],
            mass=0.0008, material=f"cap{i}", solref="0.004 1", friction="0.7 0.003 0.0001",
            **FIXED)


def add_cup(world, o: Obj, c: Cup):
    name, k = o.name, o.scale
    c = replace(c, top_r=c.top_r * k, bottom_r=c.bottom_r * k, height=c.height * k,
                mass=o.mass or c.mass, rgba=o.rgba or c.rgba)
    body = add(world, "body", name=name, pos=[*o.xy, 0.0003], quat=yaw_quat(o.yaw))
    add(body, "freejoint", name=name)
    n = 20
    lean = np.arctan2(c.top_r - c.bottom_r, c.height)
    slant = np.hypot(c.top_r - c.bottom_r, c.height)
    mid = (c.top_r + c.bottom_r) / 2 - c.wall / 2
    share = c.mass / (n + 3 + 3 * c.handle)
    look = dict(rgba=c.rgba, friction=[o.friction, 0.003, 0.0001], **LOOSE)
    for i in range(n):
        a = 2 * np.pi * i / n
        # Rotate about Z to the azimuth, then lean the panel outward about its tangent.
        q = np.zeros(4)
        mj.mju_mulQuat(q, np.array(yaw_quat(a)),
                       np.array([np.cos(lean / 2), 0, np.sin(lean / 2), 0]))
        add(body, "geom", name=f"{name}_wall{i}", type="box", quat=q, mass=share,
            pos=[mid * np.cos(a), mid * np.sin(a), c.height / 2],
            size=[c.wall / 2, c.top_r * np.tan(np.pi / n), slant / 2], **look)
    add(body, "geom", name=f"{name}_floor", type="cylinder", pos=[0, 0, 0.0015],
        size=[c.bottom_r - 0.001, 0.0015], mass=3 * share, **look)
    if c.handle:
        r = c.top_r
        for i, (x, z, sx, sz) in enumerate(
            [(r + 0.012, 0.072, 0.014, 0.005), (r + 0.024, 0.047, 0.005, 0.030),
             (r + 0.012, 0.022, 0.014, 0.005)]):
            add(body, "geom", name=f"{name}_handle{i}", type="box", pos=[x, 0, z],
                size=[sx, 0.005, sz], mass=share, **look)


def add_object(world, o: Obj):
    shape = KINDS[o.kind]
    if isinstance(shape, Cup):
        return add_cup(world, o, shape)
    kind, size, mass, rgba, rest = shape
    lying = [0.5**0.5, 0.5**0.5, 0, 0] if kind == "capsule" else [1, 0, 0, 0]
    quat = np.zeros(4)
    mj.mju_mulQuat(quat, np.array(yaw_quat(o.yaw)), np.array(lying, float))
    body = add(world, "body", name=o.name, pos=[*o.xy, rest * o.scale + 0.0002], quat=quat)
    add(body, "freejoint", name=o.name)
    add(body, "geom", name=o.name, type=kind, size=np.array(size) * o.scale, mass=o.mass or mass,
        rgba=o.rgba or rgba, friction=[o.friction, 0.003, 0.0001], **LOOSE)


def look_at(eye, target, up=(0, 0, 1)):
    eye, target = np.array(eye, float), np.array(target, float)
    back = (eye - target) / np.linalg.norm(eye - target)
    right = np.cross(up, back)
    right /= np.linalg.norm(right)
    return dict(pos=eye, xyaxes=np.r_[right, np.cross(back, right)])


def on_laptop(s: Layout, xy, margin=0.0):
    """Is a desk point (m) under the laptop footprint, grown by a margin?"""
    c, n = np.cos(s.mac_yaw), np.sin(s.mac_yaw)
    dx, dy = xy[0] - s.mac_xy[0], xy[1] - s.mac_xy[1]
    u, v = c * dx + n * dy, -n * dx + c * dy
    behind = 0.09 if s.lid > np.pi / 2 else 0.0  # the leaning lid overhangs the back edge
    return abs(u) < MAC_W / 2 + margin and -MAC_D / 2 - margin < v < MAC_D / 2 + behind + margin


@cache
def footprint():
    """Outline of everything the frozen arm's fixed base puts above the desk, in metres."""
    m = mj.MjModel.from_xml_path(str(ARM_XML))
    d = mj.MjData(m)
    mj.mj_forward(m, d)
    points = []
    for g in np.flatnonzero((m.geom_bodyid == m.body("base").id) & (m.geom_type == mj.mjtGeom.mjGEOM_MESH)):
        k = m.geom_dataid[g]
        v = m.mesh_vert[m.mesh_vertadr[k] : m.mesh_vertadr[k] + m.mesh_vertnum[k]]
        v = v @ d.geom_xmat[g].reshape(3, 3).T + d.geom_xpos[g]
        points.append(v[v[:, 2] > 0.0005, :2])
    points = np.vstack(points)
    corners = points[ConvexHull(points).vertices]
    t = np.linspace(0, 1, 12, endpoint=False)[:, None]
    ring = [p + (q - p) * t for p, q in zip(corners, np.roll(corners, -1, axis=0))]
    return np.vstack([*ring, corners.mean(0)[None]])


def clears_base(s: Layout, margin=0.004):
    """The laptop must not sit on the arm's clamp. Two fixed bodies never report a contact."""
    return not any(on_laptop(s, p, margin) for p in footprint())


@cache
def _arm_xml_root():
    root = ET.parse(ARM_XML).getroot()
    root.set("model", "Deskworld")
    world, asset = root.find("worldbody"), root.find("asset")
    for mesh in asset.findall("mesh"):
        if mesh.get("file"):
            mesh.set("file", str((ARM_XML.parent / mesh.get("file")).resolve()))
    world.remove(world.find('site[@name="target"]'))
    world.remove(world.find('body[@name="block"]'))
    root.remove(root.find("keyframe"))
    for cam in world.findall("camera"):
        world.remove(cam)
    table = world.find('geom[@name="table"]')
    table.set("pos", nums([sum(DESK_X) / 2, sum(DESK_Y) / 2, -DESK_T / 2]))
    table.set("size", nums([np.ptp(DESK_X) / 2, np.ptp(DESK_Y) / 2, DESK_T / 2]))
    glob = root.find("visual/global")
    glob.set("offwidth", "1600")
    glob.set("offheight", "1200")
    return root


def build(s: Layout = Layout()):
    root = copy.deepcopy(_arm_xml_root())
    world, asset = root.find("worldbody"), root.find("asset")
    asset.find('material[@name="surface"]').set("rgba", nums(s.desk_rgba))
    files = {}
    if s.mac:
        add_laptop(world, asset, files, s)
    for o in s.objects:
        add_object(world, o)
    for name, (eye, target, fovy) in s.cameras.items():
        add(world, "camera", name=name, fovy=fovy, **look_at(eye, target))
    add(world, "camera", name="hero", fovy="34", **look_at((0.98, -0.86, 0.66), (0.24, -0.01, 0.10)))
    return mj.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"), files)
