"""One-piece openable collar for the Slim wrist, in palm world mm (+Y to the fingers, +Z back of the hand).

It takes the place of `slim.palm.cuff_tongue()` inside the same outline. The ring is open at the thumb side, slides on
from the little-finger side after the glove is on, and is held by the two cuff screws the palm already has. A thin skirt
inside the glove ends in an elastic cord. The cord lies in the palm's own groove and the collar keeps it there.
"""
from __future__ import annotations
import json
from functools import lru_cache
from pathlib import Path
import cadquery as cq
import numpy as np
from slim import palm as SP

HERE = Path(__file__).resolve().parent
W, H, R = SP.WRIST                         # 60 x 29, corner 9.5
Y0, Y1 = SP.CUFF_START, SP.CUFF_END        # -3.8 .. 3.2, as the closed tongue
GROOVE = (-3.45, -1.75)                    # the palm's bead groove
NECK_IN, FLOOR_IN = SP.CUFF_T + SP.CUFF_FIT, 2.5 + SP.CUFF_FIT       # palm surfaces, inward from the 60 x 29 outline
RIM, HOLD = 1.2, 1.3                       # wall beside the skirt, wall over the cord
CORD, SKIRT = 1.0, .25                     # elastic cord, one layer of skirt under light pressure (assumed)
FLANGE = dict(half=18.5, y=.35, z=11.4)    # stiffener across the back, beyond the end of the palm's neck
LIP_TOP, GAP, TONGUE_END, KEY_X, KEY_TOP = 1.2, .25, -1.8, -27.2, 2.8
KEY_Y, KEY_Y1 = -1.65, 2.2                 # the key starts beyond the cord and stops short of the thumb gusset
LIP_INTO = .3                              # overlap of the Pearl lip with the skin, whose wall is 0.65


def tube(y0, y1, inset): return SP._wrist_tube(y0, y1, inset)
def box(x0, x1, y0, y1, z0, z1): return cq.Solid.makeBox(x1 - x0, y1 - y0, z1 - z0, cq.Vector(x0, y0, z0))


def prism_x(points, x0, x1):
    """Outline in Y and Z, extruded along X."""
    return cq.Solid.extrudeLinear(cq.Wire.makePolygon([(x0, y, z) for y, z in points], close=True), [], (x1 - x0, 0, 0))


def _one(s, name):
    s = s.clean()
    if not s.isValid() or len(s.Solids()) != 1: raise ValueError(f'{name}: {len(s.Solids())} solids, valid {s.isValid()}')
    return s.Solids()[0]


def flange(z=FLANGE['z']):
    """Self-supporting at 45 degrees when printed with the arm side down."""
    a, y, top = FLANGE['half'], FLANGE['y'], H / 2 - RIM + .1; d = top - z
    s = prism_x([(y, top), (y + d, z), (Y1, z), (Y1, top)], -a, a)
    for m in (-1, 1):                      # ends run out over 3 mm so the stiffness does not stop at a step
        s = s.cut(cq.Solid.extrudeLinear(cq.Wire.makePolygon([(m * a, y - 1, z - .01), (m * (a - 3), y - 1, z - .01), (m * a, y - 1, top)], close=True), [], (0, 6, 0)))
    return s


def _tongue():
    """End of the back arm. It drops into the palm's thumb-side key slot and lies behind the lip of the palmar arm."""
    x0, z1 = -W / 2, KEY_TOP
    s = box(x0 + RIM + GAP, KEY_X, KEY_Y, KEY_Y1, TONGUE_END, z1).fuse(box(x0 + .3, KEY_X, KEY_Y, KEY_Y1, LIP_TOP + GAP, z1))
    far = 20.
    along = cq.Solid.extrudeLinear(cq.Wire.makePolygon([(x0 - 1, KEY_Y, LIP_TOP + GAP), (x0 - 1, KEY_Y + far, LIP_TOP + GAP - far), (x0 - 1, KEY_Y - 1, LIP_TOP + GAP - far),
                                                      (x0 - 1, KEY_Y - 1, LIP_TOP + GAP)], close=True), [], (12, 0, 0))
    inward = cq.Solid.extrudeLinear(cq.Wire.makePolygon([(x0 + HOLD, KEY_Y, -9), (x0 + HOLD + far, KEY_Y + far, -9), (x0 + HOLD + far, KEY_Y - 1, -9), (x0 + HOLD, KEY_Y - 1, -9)], close=True), [], (0, 0, 20))
    lead = cq.Solid.extrudeLinear(cq.Wire.makePolygon([(KEY_X + .01, -5, TONGUE_END - .01), (KEY_X - .8, -5, TONGUE_END - .01), (KEY_X + .01, -5, TONGUE_END + 1.2)], close=True), [], (0, 10, 0))
    return s.cut(along, inward, lead)       # `lead` helps it ride over the edge of the neck


@lru_cache(maxsize=1)
def pearl_opening():
    """Inside of the Pearl skin at three heights near its hem, {y: 96 points x, z}."""
    return {float(y): np.array(q) for y, q in json.loads((HERE / 'data' / 'pearl_opening.json').read_text())['levels'].items()}


def pearl_lip(into=LIP_INTO):
    """Soft inward lip just above the Pearl hem, cast with the skin. It closes the 1 to 2 mm gap round the collar that the
    old ring's filler closed, so Pearl can use the same collar as Seam. It stays below the screw heads and their driver
    lanes. `into` buries its outer face in the skin wall so the two become one body in every pose."""
    rings = []
    for y, q in sorted(pearl_opening().items()):
        d = np.roll(q, -1, 0) - np.roll(q, 1, 0); q = q + into * np.c_[d[:, 1], -d[:, 0]] / np.linalg.norm(d, axis=1)[:, None]
        rings.append(cq.Wire.makePolygon([(x, y, z) for x, z in q], close=True))
    return _one(cq.Solid.makeLoft(rings, True).cut(tube(min(pearl_opening()) - 1, max(pearl_opening()) + 1, 0)), 'pearl lip')


def collar(stiff=True):
    """The same part for Seam and Pearl."""
    s = tube(Y0, Y1, 0).cut(tube(Y0 - 1, GROOVE[1], HOLD), tube(GROOVE[1] - .01, Y1 + 1, RIM)); z = -H / 2
    s = s.fuse(*[SP._slab(SP._rect(x, y, 6., 6.), z, z + SP.CUFF_PAD, 2.5) for x, y in SP.CUFF_XY])
    if stiff: s = s.fuse(flange())
    s = s.cut(box(-W / 2 - 4, KEY_X + 1, Y0 - 1, Y1 + 1, LIP_TOP, LIP_TOP + GAP), box(-W / 2 + RIM, KEY_X + 1, Y0 - 1, Y1 + 1, TONGUE_END - GAP, LIP_TOP + .1))
    return _one(s.fuse(_tongue()).cut(*[SP._cyl(x, y, z - 1., z + 4., 1.2) for x, y in SP.CUFF_XY]), 'collar')


def cord():
    """Hemmed cord at rest in the groove. Reference only."""
    d = CORD + 2 * SKIRT; y = sum(GROOVE) / 2
    path = cq.Wire.assembleEdges(SP._section(y, *(v - 2 * (FLOOR_IN - d / 2) for v in (W, H)), R - (FLOOR_IN - d / 2)).Edges())
    start = path.startPoint(); t = path.tangentAt(0)
    return cq.Workplane(cq.Plane(origin=start.toTuple(), xDir=(0, 1, 0), normal=t.toTuple())).circle(d / 2).sweep(cq.Workplane(obj=path), transition='round').val()


def screws():
    f = [q for q in SP.fixings() if q.head == 'cuff']
    return [q.locate(SP._screw(q.length, q.head).translate((0, 0, q.grip))) for q in f]


def skirt_band():
    """Room the skirt needs on the neck, one layer thick. Reference only."""
    return tube(GROOVE[1], 0., NECK_IN - SKIRT).cut(tube(GROOVE[1] - 1, 1., NECK_IN), box(-31, -26, -5, 1, -3.15, 3.15), *[box(x - 4.5, x + 4.5, -5, 1, -16, -10) for x, _ in SP.CUFF_XY])


def gauge(hold=(1.40, 1.55, 1.70), height=12.):
    """Three straight pieces of the palm groove with a roof at three heights. Slide a hemmed cord in from the end and
    pull on the skirt. It prints on its end, so the profile is true. The middle one is the designed fit."""
    slot, wide, deep = NECK_IN - RIM, GROOVE[1] - GROOVE[0], FLOOR_IN - NECK_IN; s = None
    for i, h in enumerate(hold):
        y = i * 9.; b = cq.Workplane('XY').box(12., 9., height, centered=False).val().translate(cq.Vector(0, y, 0))
        b = b.cut(cq.Workplane('XY').box(wide, h, height + 2, centered=False).val().translate(cq.Vector(3., y + 3., -1)),
                  cq.Workplane('XY').box(10., slot, height + 2, centered=False).val().translate(cq.Vector(4., y + 3. + deep, -1)))
        s = b if s is None else s.fuse(b)
    return _one(s, 'groove gauge')


def stub(y0=-18., y1=7.1):
    """The palm's wrist as a solid block for a pull test without a hand. It stands on its arm side without support.

    Every surface the collar, cord and skirt touch is the palm's own: outline, shoulder, cord groove, neck, key slot, the
    two screw lands and their insert pockets. The cable duct, side cavities and tray are filled. The thumb wall and ulnar
    rib beyond Y 3.55 are left off, so the screws and key hold the collar alone, which is the harder case."""
    neck = tube(GROOVE[1], y1, NECK_IN); room = box(-40, 40, y0, y1, -20, 20)
    core = box(-26.4, 27., -1., y1, -10.5, 8.2).intersect(neck)
    s = SP._wrist().intersect(room).fuse(core, *[q.intersect(room) for q in SP._cuff_stops()])
    slot = cq.Solid.makeBox(3.55, -SP.SHOULDER_Y, 6.3, cq.Vector(-W / 2 - .4, SP.SHOULDER_Y, -3.15))      # as in slim.palm._wrist_cuts
    return _one(s.cut(slot, *[f.locate(SP._insert(f.kind)[1]) for f in SP.fixings() if f.head == 'cuff']), 'wrist stub')
