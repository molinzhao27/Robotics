"""One-piece dorsal shield, palm panel and grip (world mm)."""
from __future__ import annotations

from functools import lru_cache
from math import cos, pi, sin

import cadquery as cq
import numpy as np
from scipy.interpolate import PchipInterpolator

from . import palm
from .core import Part
from .mechanical_shell import GRIP, PETG, STEEL, TPU, WALL, WHITE, _blend, block, largest, loft, post, screw, single
from .skeleton import CONFIG, FINGERS, drive_frame

OVER_ARM = CONFIG["interface"]["head_limit_x"] + .55   # shell underside above a spread axis
SPLIT = (3.6, 4.4)      # cuff top and shield side edge, one 0.8 reveal
# Back and palm share these, so they meet on one side line. A steady rhythm keeps the
# skin within 0.4 mm of the curves below.
STATIONS = (-2.4, 0., 2., 4., 6., 8.5, 12., 17., 23., 30., 37., 44., 51., 58., 65., 72., 79., 86.)
_Y = (-6., 0., 7., 24., 44., 58., 72., 95.)


def _curve(values):
    return PchipInterpolator(_Y, values)


_BASE = {f: drive_frame(f"{f}_spread")[:3, 3] for f in FINGERS}
_SIDE = max(abs(_BASE["index"][0]), abs(_BASE["little"][0])) + 11.
_LEFT = _curve((-33., -33., -38.4, -42.6, -47.6, -_SIDE + .8, -_SIDE, -_SIDE))
_RIGHT = _curve((33., 33., 38.4, 42.6, 47.6, _SIDE - .8, _SIDE, _SIDE))
_TOP = _curve((17.3, 17.3, 21.1, 21.2, 21.0, 19.0, 17.8, 17.5))
_POWER = _curve((5.1, 5.1, 5.6, 5., 5.6, 7., 7.6, 7.6))
_DEPTH = _curve((17.3, 17.3, 17.8, 18.3, 18.2, 17.6, 17.6, 17.6))
_FALL = _curve((0., 0., 0., .2, 1.2, 2.4, 2.8, 2.8))    # little side sits lower


def _section(y, inset, face):
    """Half section. The back (+1) closes on z=0, the palm (-1) runs up past the split."""
    lo, hi = float(_LEFT(y)) + inset, float(_RIGHT(y)) - inset
    top, fall = (float(_TOP(y)), float(_FALL(y))) if face > 0 else (float(_DEPTH(y)), 0.)
    n, pts = float(_POWER(y)), []
    for i in range(15):
        t = pi * (1 - i/14)
        c, s = cos(t), sin(t)
        u = np.sign(c) * abs(c)**(2/n)
        z = (top - inset - fall*(u + 1)/2) * abs(s)**(2/n) if 0 < i < 14 else 0.
        pts.append(cq.Vector((lo + hi)/2 + (hi - lo)/2*u, y, face*z))
    if face < 0:    # one curve for skin and rim, a seam between them would stop the edge roll
        rise = [z + inset for z in (.8, 2.4, 4.)]
        pts = [*(cq.Vector(lo, y, z) for z in rise[::-1]), *pts[1:-1], *(cq.Vector(hi, y, z) for z in rise)]
    return cq.Wire.assembleEdges([cq.Edge.makeSpline(pts), cq.Edge.makeLine(pts[-1], pts[0])])


def _miss(p, face=1):
    """How far a point sits from the outer skin, as a fraction of its half section."""
    lo, hi, n = float(_LEFT(p.y)), float(_RIGHT(p.y)), float(_POWER(p.y))
    u = (2*p.x - lo - hi)/(hi - lo)
    top = float(_TOP(p.y)) - float(_FALL(p.y))*(u + 1)/2 if face > 0 else float(_DEPTH(p.y))
    return abs((abs(u)**n + (max(face*p.z, 0.)/top)**n)**(1/n) - 1.)


@lru_cache(maxsize=12)
def _hull(inset, start, end, face=1):
    ys = [start, *[y for y in STATIONS if start + 1. < y < end - 3.], end]
    return loft([_section(y, inset, face) for y in ys])


def _rolled(body, face=1):
    """Roll the free rim of the solid blank, before it is hollowed."""
    rims = [e for e in body.Edges() if e.Length() > 1. and e.Center().y > .5 and
            _miss(e.positionAt(.41), face) < .02]
    # Where the edge runs out at the wrist it meets the split line and stays square.
    free = [e for e in rims if min(e.startPoint().y, e.endPoint().y) > .5]
    for group in (rims, free, sorted(free, key=lambda e: e.Center().z)[:2]):
        for r in (.5, .35):
            if out := _blend(body, r, group):
                return out
    raise ValueError("the free edge did not accept a roll")


def _outline():
    """Plan area. The front edge is one soft line that follows the knuckle arc."""
    b = _BASE
    front = [(b[f][0], b[f][1] + 14.1) for f in FINGERS]
    left, right = (-60., front[0][1] - 5.5), (60., front[-1][1] - 9.)
    return (cq.Workplane("XY", origin=(0, 0, -5)).moveTo(-60, -3.8).lineTo(*left)
            .spline([*front, right], includeCurrent=True).lineTo(60, -3.8).close().extrude(60).val())


def _side_edges():
    """Each side edge rises in one line to the knuckles. The thumb side opens for the wires."""
    lines = {-1: ((9.5, 6.4), (34., 8.4), (57., 12.6), (100., 14.6)),
             1: ((11., SPLIT[1]), (40., 6.4), (70., 9.4), (100., 13.4))}
    for side, points in lines.items():
        start = 5. if side < 0 else points[0][0]
        rail = points if side < 0 else points[1:]
        yield (cq.Workplane("YZ", origin=(-80 if side < 0 else 0, 0, 0)).moveTo(-9, -9).lineTo(-9, SPLIT[1])
               .lineTo(start, SPLIT[1]).spline(list(rail), tangents=[(1, 0), (1, .02)], includeCurrent=True)
               .lineTo(100, -9).close().extrude(80).val())


def shield():
    """Outer hull minus a shaped void. Ribs and lands are what the void leaves behind.

    Fusing them on afterwards would ask OCC to resolve spline skins ten times.
    """
    void, screws, bores = _hull(WALL, -4.9, 94.), [], []
    deep, bead = _hull(WALL + 1.4, -4.6, 93.), _hull(2.3, -4.4, 93.5)   # no shared end planes
    for x, y in palm.SHIELD_XY:
        wall = np.sign(x)*60
        void = void.cut(post(x, y, palm.SHIELD_Z, 40, 3.5).fuse(
            block(min(x, wall), max(x, wall), y - .6, y + .6, palm.SHIELD_Z + .6, 40)))
        seat = palm.SHIELD_Z + 2.4
        bores.append(post(x, y, 0, 40, 1.25).fuse(post(x, y, seat, 40, 2.25)).clean())
        screws.append((x, y, seat))
    # Two ribs beside the service guard, one cross rib behind the knuckles.
    ribs = [block(s*31.4 - .6, s*31.4 + .6, 8., 50., 12., 40) for s in (-1, 1)]
    ribs.append(block(-42, 42, 49.4, 50.6, 12., 40))
    for rib in ribs:
        void = void.cut(rib.cut(deep))
    # Local thinning over the four guard screws, above the guard only.
    for x, y in palm.LID_XY:
        void = void.fuse(post(x, y, 5., 19.15, 2.5))
    # The first 3.8 mm sit in the wrist rebate. A bead drops into the shared groove.
    void = void.cut(block(-40, 40, -3.1, -2.1, SPLIT[1], 30).cut(bead))
    # Room for the frame towers that carry the four lands.
    for x, y in palm.SHIELD_XY:
        void = void.fuse(post(x, y, 0., palm.SHIELD_Z - .02, 3.25))
    body = _hull(0., -4.8, 92.).intersect(_outline())
    for edge in _side_edges():
        body = body.cut(edge)
    body = largest(_rolled(largest(body)).cut(void))
    for bore in bores:
        body = body.cut(bore)
    return largest(body), screws


# Palmar panel. One free edge: thumb crease, below the knuckles, back to the little-finger side.
CREASE = ((-17.5, 20.), (-6., 37.), (10., 45.), (30., 41.), (60., 25.))
POSTS = ((-7.9, 14.), (8.1, 14.), (10.4, 33.), (20.7, 24.))     # bear on the webs of the frame
HOOK_Y = 38.            # distal edge of the centre window in the frame
WEB = (-4.25, 3.75)     # its palmar and dorsal faces
PAD = (20.5, 24.5, 21., 24.)     # hypothenar grip: centre and size


def _trim():
    """Everything the panel may occupy. The top rim is rolled so both ends of the edge are soft."""
    blank = (cq.Workplane("XY", origin=(0, 0, -40)).moveTo(-60, -9).lineTo(-60, 9.).lineTo(-31, 9.)
             .spline(list(CREASE), tangents=[(1, 0), (1, -.6)], includeCurrent=True)
             .lineTo(60, -9).close().extrude(40 + SPLIT[0]).val())
    rim = [e for e in blank.Edges() if e.BoundingBox().zmin > 3. and e.Center().y > 2. and abs(e.Center().x) < 59.]
    return _blend(blank, 3., rim) or _blend(blank, 2., rim) or blank


def _oval(grow, z0=-30., z1=0.):
    x, y, w, h = PAD
    return palm._rounded("XY", (x, y, z0), w + 2*grow, h + 2*grow, 8. + grow, z1 - z0)


def panel():
    """Cuff and palm in one shell, held by the two wrist screws and one snap hook."""
    void = _hull(1.4, -.6, 60., -1)
    for x, y in POSTS:
        void = void.cut(post(x, y, -40, WEB[0] - .1, 2.2))
    lands = [palm._rounded("XY", (x, y + .3, -40.), 6.4, 6.6, 2.7, 24.6) for x, y in palm.CUFF_XY]
    ribs = [block(x - .6, x + .6, 3., 43., -40, -14.2) for x in (-7.9, 8.1)]
    ribs.append(block(-20, 36, 33.4, 34.6, -40, -14.2))
    for tool in (*lands, *ribs, _oval(2.4, -40., -15.)):
        void = void.cut(tool)
    # Feet of the shield towers on the frame, 0.2 clear.
    for x0, x1 in ((-36.7, -23.), (23., 36.7)):
        void = void.fuse(block(x0, x1, 3.6, 10., -3.7, 6., 3.1))
    body = largest(_hull(0., -.02, 58., -1).intersect(_trim()))
    body = largest(_rolled(body, -1).cut(void))
    below = block(-40, 40, -5, 5, -30, SPLIT[0])
    rebate = palm._neck(-3.8, .6).cut(palm._neck(-4., .8, 1.4)).intersect(below)
    bead = palm._neck(-3.1, -2.1, 1.).cut(palm._neck(-3.3, -1.9, 2.5)).intersect(below)
    hook = (cq.Workplane("YZ", origin=(-4., 0, 0)).polyline([
        (HOOK_Y - 2.4, -17.), (HOOK_Y - .3, -17.), (HOOK_Y - .3, WEB[1] + .2), (HOOK_Y + .8, WEB[1] + 1.),
        (HOOK_Y + .8, WEB[1] + 1.3), (HOOK_Y - .6, WEB[1] + 2.6), (HOOK_Y - 2.4, WEB[1] + 2.6)])
        .close().extrude(8.).val())
    body = body.fuse(rebate, bead, hook)
    cuts = [post(x, y, -30, -17., 2.1) for x, y in palm.CUFF_XY]
    cuts += [post(x, y, -30, -10., 1.25) for x, y in palm.CUFF_XY]
    cuts.append(block(-34, -29.8, -4.1, .0, -3.2, 3.2))      # leave the wrist key free
    recess = _oval(.12).cut(_hull(.9, -.6, 59., -1))
    x, y, w, h = PAD
    studs = [(x + a*w*.27, y + b*h*.3) for a in (-1, 1) for b in (-1, 1)]
    for tool in (*cuts, recess, *[post(a, b, -40, -5, 1.3) for a, b in studs]):
        body = body.cut(tool)
    grip = _oval(0.).intersect(_hull(-.6, -.4, 58., -1)).cut(_hull(.85, -.7, 61., -1))
    for a, b in studs:      # soft mushroom studs pulled through the shell
        grip = grip.fuse(post(a, b, -17.8, -14.7, 1.25), post(a, b, -14.85, -13.9, 1.9))
    return largest(body), single(grip)


def build_palm() -> list[Part]:
    (shell, screws), (lower, grip) = shield(), panel()
    parts = [
        Part("plate_shield", "palm", shell, PETG, "print", WHITE, "mechanical", {
            "role": "One-piece dorsal shield", "fasteners": "4 x M2x6 from the back",
            "wall_mm": WALL, "bed": "Dorsal face up, support inside only"}),
        Part("plate_palm", "palm", lower, PETG, "print", WHITE, "mechanical", {
            "role": "Cuff half and palm panel in one shell", "wall_mm": 1.4,
            "fasteners": "Shares the two M2 cuff screws of the palm, one snap hook in the centre window",
            "bed": "Palmar face up, support inside only"}),
        Part("plate_palm_grip", "palm", grip, TPU, "print", GRIP, "mechanical", {
            "role": "Grip pad on the little-finger side", "retention": "Four mushroom studs through the shell",
            "bed": "Outer face up"}),
    ]
    for i, (x, y, z) in enumerate(screws, 1):
        parts.append(Part(f"plate_shield_screw_{i}", "palm", screw(6.).translate((x, y, z)),
                          "Blackened alloy steel", "buy", STEEL, "mechanical",
                          {"thread": "M2x0.4", "length_mm": 6., "grip_mm": 2.4, "engagement_mm": 3.6,
                           "drive": "1.3 mm hex", "head": "Low socket, 3.8 x 1.2", "torque_nm_max": .10}))
    return parts
