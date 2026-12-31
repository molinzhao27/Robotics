"""Four-part split mold for the bare Slim cast pad `thumb_ip_pad`.

The cavity is the exact source BRep from slim.thumb. Nothing here resculpts it.
Drive-local mm, as in slim.thumb: +X crest side, +Y toward the nose, +Z back of
the thumb. The hard core tapers toward the nose, so nearly all of it can leave
rearward. Only the front halves of the two retention buttons cannot, and both
buttons share the plane Y = 16.9. A small loose shoe carries just those halves:

  block  sole and outer wall up to the parting plane, leaves first along -Z
  lid    flat top with the upper edge radius, leaves along +Z
  slide  the inside of the pad and the rear half of each button, leaves along -Y
  shoe   the front half of each button seat, last out, eased past half a button rim.
         Two dovetail rails on the slide carry it until then
"""
from __future__ import annotations

from functools import lru_cache
from math import radians, tan
from pathlib import Path
import sys

HAND20 = Path(__file__).resolve().parents[2]
if str(HAND20) not in sys.path:
    sys.path.insert(0, str(HAND20))

import cadquery as cq

from slim import thumb
from slim.profile import CONFIG, lengths
from slim.tipshape import thumb_core_form

PARTING = 1.4                     # Inside the vertical band of the outer wall
SPLIT = thumb._BUTTONS[0][1]      # Y of both button axes
FLOOR = thumb._CORE_Z[0]          # Inner floor of the pad, Z = -4.4
TOP = thumb._CORE_Z[1] - .8       # Flat top of the pad, Z = 3.2
X, Y, Z = (-24., 21.), (0., 42.), (-11.6, 8.2)
CORE_X0 = -9.                     # Core runs past the pad edge onto a shelf
SHOE_TOP = -2.22                  # Just over the button tops
RAILS = ((-6.7, 1.3), (.4, 1.1))   # Dovetail centre X and half width at the foot
SIDE, FACE = .15, .10             # Core clearance, across and in height
TILT, FOOT = 8., 33.5             # Pouring lean about X and Z, foot Y at X = Z = 0
TAB = -9.                         # Slide stands proud of the mold by this much
RUNNER_X, GATE_Y, RUNNER_R, GATE_R, PORT_R = -13.5, 24.4, 1.5, .8, 2.2
RISER = (10.3, 11.7, -5.4)        # X range and low end of the slot at the crest
VENT_Z, VENT_R = -2.55, .6        # Meets the button heads above their shoulders
BOLTS = ((-19.5, 4.), (17., 4.), (-19.5, 24.), (17., 29.))
PEGS = ((-19.5, 13.5), (17., 17.))
UP = (tan(radians(TILT)), -1., -tan(radians(TILT)))   # Vertical while pouring


def box(x0, x1, y0, y1, z0, z1) -> cq.Shape:
    return cq.Solid.makeBox(x1 - x0, y1 - y0, z1 - z0, (x0, y0, z0))


def rod(p, d, length, r) -> cq.Shape:
    return cq.Solid.makeCylinder(r, length, cq.Vector(*p), cq.Vector(*d))


def one(shape: cq.Shape) -> cq.Shape:
    """Main solid. Refuses to hide a real second piece."""
    solids = sorted(shape.Solids(), key=lambda s: -s.Volume())
    if any(s.Volume() > .5 for s in solids[1:]):
        raise ValueError(f'loose pieces: {[round(s.Volume(), 3) for s in solids]}')
    return solids[0]


def pad_end() -> float:
    return lengths('thumb')[2] - CONFIG['interface']['tip_allowance']


@lru_cache(maxsize=1)
def source() -> dict[str, cq.Shape]:
    """The production pad and the printed core it snaps into."""
    end = pad_end()
    core = thumb._core(end - 3.)
    return {'pad': thumb._pad(end, core), 'core': core}


def envelope() -> cq.Shape:
    """Block of PETG with a leaning foot, so standing it up sets the tilt."""
    body = box(*X, *Y, *Z)
    foot = cq.Plane(origin=(0, FOOT, 0), normal=tuple(-c for c in UP))
    return body.cut(cq.Workplane(foot).rect(200, 200).extrude(60).val())


def front_form() -> cq.Shape:
    """Hard core outline ahead of the inner nose wall."""
    form = thumb_core_form(thumb._CORE_Y0 - 6., pad_end() - 3.)
    return form.intersect(box(-20, 20, 21.3, 40, -20, TOP))


def shoe_raw(grow=0.) -> cq.Shape:
    """Low bar that carries the front half of both button seats."""
    return box(CORE_X0 - 1. if grow else CORE_X0, 8., SPLIT, 21.4, FLOOR - grow, SHOE_TOP + grow)


def rails(grow=0.) -> cq.Shape:
    """Dovetails under the slide. They carry the shoe over the empty cavity.

    They run along Y, so the slide still draws straight out between the buttons.
    """
    top, low, out = SHOE_TOP + FACE, -3.4, []
    for x, half in RAILS:
        a, b, z0 = half + grow, half - .5 + grow, low - grow
        up = top + (.3 if grow == 0 else 0.)         # Root into the slide body
        pts = [(x - a, z0), (x + a, z0), (x + b, top), (x + b, up + 1e-3), (x - b, up + 1e-3), (x - b, top)]
        out.append(cq.Workplane('XZ', origin=(0, SPLIT - .2, 0)).polyline(pts).close()
                   .extrude(-(20.5 + grow - SPLIT + .2)).val())
    return cq.Compound.makeCompound(out)


def slide_raw(x=0., z=0.) -> cq.Shape:
    """Everything inside the pad that can leave rearward. x and z add clearance."""
    main = box(CORE_X0 - x, 11.25 + x, TAB, 9.6, FLOOR - z, TOP)
    inner = box(CORE_X0 - x, 8., 9., 21.4, FLOOR - z, TOP)    # Y 21.4 is the slide stop
    lobe = box(4. - x, 11.25 + x, TAB, 8.5, -5.65 - z, 0.)
    heel = thumb._heel(.15 + z).intersect(box(-20, 20, 0, 40, -20, TOP))
    return main.fuse(inner, lobe, heel, front_form())


def channels() -> dict[str, cq.Shape]:
    y0 = Y[0] - 1.
    runner = rod((RUNNER_X, y0, PARTING), (0, 1, 0), GATE_Y + 1.4 - y0, RUNNER_R).fuse(
        rod((RUNNER_X, GATE_Y, PARTING), (1, 0, 0), 4.4, RUNNER_R - .15),
        rod((RUNNER_X, GATE_Y, PARTING), (1, 0, 0), -RUNNER_X - 4.2, GATE_R)
        .translate((0, GATE_R - RUNNER_R + .2, 0)),
        rod((RUNNER_X, y0, PARTING), (0, 1, 0), 7., PORT_R))
    riser = box(*RISER[:2], y0, 9.9, RISER[2], PARTING)
    vents = [rod((x + .2, TAB - 1, VENT_Z), (0, 1, 0), y - TAB, VENT_R)
             for x, y in thumb._BUTTONS]
    return {'runner': runner, 'riser': riser, 'vents': cq.Compound.makeCompound(vents)}


@lru_cache(maxsize=1)
def tool() -> dict[str, cq.Shape]:
    """The closed-mold solids, all in the drive frame."""
    pad, body, ch = source()['pad'], envelope(), channels()
    low, high = box(-90, 90, -90, 90, -90, PARTING), box(-90, 90, -90, 90, PARTING, 90)
    holes = [rod((x, y, Z[0] - 1), (0, 0, 1), 30, 1.7) for x, y in BOLTS]
    sockets = [cq.Solid.makeCone(2.4, 1.6, 2.8, cq.Vector(x, y, PARTING), cq.Vector(0, 0, 1))
               for x, y in PEGS]
    pegs = [cq.Solid.makeCone(2.2, 1.4, 2.4, cq.Vector(x, y, PARTING), cq.Vector(0, 0, 1))
            for x, y in PEGS]
    room = slide_raw(SIDE, FACE)
    block = body.intersect(low).cut(pad, room, ch['runner'], ch['riser'], *holes)
    lid = body.intersect(high).cut(pad, room, ch['runner'], *holes, *sockets)
    slide = slide_raw().cut(shoe_raw(FACE)).fuse(*rails().Solids()).cut(pad, ch['riser'], ch['vents'], box(-90, 90, -90, 90, TOP - FACE, 90))
    return {'block': one(one(block).fuse(*pegs).clean()), 'lid': one(lid.clean()),
            'slide': one(slide.clean()), 'shoe': one(shoe_raw().cut(pad, *rails(.12).Solids()).clean())}


def on_bed(name: str, shape: cq.Shape) -> cq.Shape:
    """Print pose: block on its sole side, lid on its back, slide on its tab, shoe flat."""
    if name == 'lid':
        shape = shape.rotate(cq.Vector(0, 0, 0), cq.Vector(1, 0, 0), 180)
    elif name == 'slide':
        shape = shape.rotate(cq.Vector(0, 0, 0), cq.Vector(1, 0, 0), 90)
    b = shape.BoundingBox(.01)
    return shape.translate((-(b.xmin + b.xmax) / 2, -(b.ymin + b.ymax) / 2, -b.zmin))
