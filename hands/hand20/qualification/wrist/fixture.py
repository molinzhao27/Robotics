"""HAND20 wrist bench fixture, WF1. Unpowered assembly jig.

Hand frame in mm. The arm face is y -25, fingers point to +y (up on the
bench), +z is the back of the hand, +x the little finger. One C-section stand
is printed on its palmar face, so every layer contains the whole load path
from deck to foot and nothing needs support.

    python fixture.py            # writes step/, stl/ and dimensions.json
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path

import cadquery as cq

HERE = Path(__file__).resolve().parent

# Common wrist datum, frozen by the hand contract. check.py measures the palm.
FACE_Y = -25.0
FACE_W, FACE_D, FACE_R = 60.0, 31.0, 7.0
ARM_XZ = tuple((x, z) for x in (-18.0, 18.0) for z in (-8.0, 8.0))

# Stand
HEIGHT = 70.0                    # arm face to bench
DECK = 8.5
BACK, FRONT = -30.0, 15.5        # z, palmar print face to dorsal face
TOP_X, KNEE_X = 34.0, 41.0       # leg outside, at the deck and at the foot
IN_TOP, IN_BOT = 27.0, 33.0      # leg inside, at the deck and at the bench
FOOT_X, FOOT_T = 84.0, 10.0
M3_HOLE = 3.6                    # prints lying down, so ISO 273 coarse
SLOT_X, SLOT_Z = 10.0, -9.0      # half width, closed end
BAR_FRONT, BAR_T, BAR_LIFT = -16.0, 8.0, 4.0
STRAP_X, STRAP_W, STRAP_Z = (-15.0, -5.0, 5.0, 15.0), 3.0, (-26.5, -19.5)
BOLT_X, BOLT_Z, BOLT_D = 63.0, -7.0, 9.0   # passes M6 or 1/4 in at 125..127
BED_CHAMFER, FRONT_CHAMFER = 1.0, 0.8
GAUGE_T = 2.0

# Hardware
SCREW_L, WASHER_T, WASHER_D = 16.0, 0.5, 7.0   # ISO 4762 M3x16, ISO 7089 M3
HEAD_D, HEAD_H = 5.5, 3.0

BENCH_Y = FACE_Y - HEIGHT
UNDER_Y = FACE_Y - DECK
FOOT_Y = BENCH_Y + FOOT_T
BAR_Y = BENCH_Y + BAR_LIFT, BENCH_Y + BAR_LIFT + BAR_T
REACH = SCREW_L - DECK - WASHER_T


def _box(x0, x1, y0, y1, z0, z1):
    return cq.Workplane("XY").box(x1-x0, y1-y0, z1-z0, centered=False).translate((x0, y0, z0))


def _along_y(points, y0, y1):
    """Extrude an (x, z) outline or circle list from y0 up to y1."""
    # XZ workplane normal is -y, local axes are +x, +z.
    return cq.Workplane("XZ", origin=(0, y1, 0)).polyline(points).close().extrude(y1-y0)


def _drill(x, z, d, y0, y1):
    return cq.Workplane(obj=cq.Solid.makeCylinder(d/2, y1-y0, cq.Vector(x, y0, z),
                                                 cq.Vector(0, 1, 0)))


def _teardrop(x, z, d, y0, y1):
    """Round hole with a 45 degree roof toward +z, which is up in the print."""
    r, k = d/2, d/2 * 2**-0.5
    roof = _along_y([(x-k, z+k), (x+k, z+k), (x, z + r*2**0.5)], y0, y1)
    return _drill(x, z, d, y0, y1).union(roof)


def _corner(x, y):
    """Selector for the z-parallel edge at (x, y) and its mirror image."""
    t = 0.01
    return cq.selectors.BoxSelector((x-t, y-t, -99), (x+t, y+t, 99), boundingbox=False) + \
        cq.selectors.BoxSelector((-x-t, y-t, -99), (-x+t, y+t, 99), boundingbox=False)


def cable_slot(y0, y1, front=FRONT + 5):
    """Common opening, open to the back of the hand so a loom can lift out."""
    return (_box(-SLOT_X, SLOT_X, y0, y1, SLOT_Z, front)
            .edges("|Y and <Z").fillet(4.0))


def stand() -> cq.Workplane:
    half = [(TOP_X, FACE_Y), (KNEE_X, FOOT_Y), (FOOT_X, FOOT_Y), (FOOT_X, BENCH_Y),
            (IN_BOT, BENCH_Y), (IN_TOP, UNDER_Y)]
    outline = half + [(-x, y) for x, y in reversed(half)]
    body = (cq.Workplane("XY", origin=(0, 0, BACK)).polyline(outline).close()
            .extrude(FRONT - BACK))
    for (x, y), r in ((half[0], 3.0), (half[1], 5.0), (half[2], 3.0), (half[3], 2.0),
                      (half[4], 2.0), (half[5], 4.0)):
        body = body.edges("|Z").edges(_corner(x, y)).fillet(r)
    body = body.faces("<Z").edges().chamfer(BED_CHAMFER)
    body = body.faces(">Z").edges().chamfer(FRONT_CHAMFER)

    # Strap bar. Set back from the driver lanes and lifted so a strap passes below.
    grip = IN_BOT + 2.0
    bar = (_box(-grip, grip, *BAR_Y, BACK, BAR_FRONT)
           .faces(">Z").edges(">Y").fillet(3.0)
           .faces("<Z").edges("|X").chamfer(BED_CHAMFER))
    body = body.union(bar)
    for x in STRAP_X:
        body = body.cut(_box(x-STRAP_W/2, x+STRAP_W/2, BAR_Y[0]-1, BAR_Y[1]+1, *STRAP_Z))

    slot = cable_slot(UNDER_Y - 1, FACE_Y + 1)
    body = body.cut(slot)
    # Round every edge the loom can touch. The lower one takes the bend.
    t = 0.01
    lower = cq.selectors.BoxSelector((-SLOT_X-t, UNDER_Y-t, SLOT_Z-t),
                                     (SLOT_X+t, UNDER_Y+t, FRONT+t), boundingbox=True)
    upper = cq.selectors.BoxSelector((-SLOT_X-t, FACE_Y-t, SLOT_Z-t),
                                     (SLOT_X+t, FACE_Y+t, FRONT+t), boundingbox=True)
    body = body.edges(lower).fillet(2.5).edges(upper).chamfer(0.6)

    for x, z in ARM_XZ:
        body = body.cut(_drill(x, z, M3_HOLE, UNDER_Y-1, FACE_Y+1))
    for s in (-1, 1):
        body = body.cut(_teardrop(s*BOLT_X, BOLT_Z, BOLT_D, BENCH_Y-1, FOOT_Y+1))
    for x, label in ((-BOLT_X, "HAND20 WF1"), (BOLT_X, "HAND BACK")):
        text = (cq.Workplane("XY", origin=(x, FOOT_Y - FOOT_T/2, FRONT - 0.6))
                .text(label, 5.0, 2.0, font="Arial", kind="bold"))
        body = body.cut(text)
    return body


def gauge() -> cq.Workplane:
    """Thin copy of the wrist pattern. Try this on the palm before the stand."""
    y0, y1 = FACE_Y - GAUGE_T, FACE_Y
    plate = _box(-FACE_W/2, FACE_W/2, y0, y1, -FACE_D/2, FACE_D/2).edges("|Y").fillet(FACE_R)
    plate = plate.cut(cable_slot(y0-1, y1+1))
    for x, z in ARM_XZ:
        plate = plate.cut(_drill(x, z, M3_HOLE, y0-1, y1+1))
    return plate


def printed(name, body):
    """Move to the bed. Stand on its palmar face, gauge flat."""
    if name == "WF1_gauge":
        body = body.rotate((0, 0, 0), (1, 0, 0), 90)
    b = body.val().BoundingBox()
    return body.translate((-(b.xmin+b.xmax)/2, -(b.ymin+b.ymax)/2, -b.zmin))


def dimensions():
    return {
        "frame": "hand mm, +x little finger, +y fingertips (up), +z back of hand",
        "arm_face_y": FACE_Y, "arm_face": [FACE_W, FACE_D, FACE_R], "arm_xz": ARM_XZ,
        "bench_y": BENCH_Y, "height": HEIGHT, "deck_thickness": DECK,
        "under_deck_clear": HEIGHT - DECK, "depth_z": [BACK, FRONT],
        "overall_xyz": [2*FOOT_X, HEIGHT, FRONT - BACK], "m3_hole": M3_HOLE,
        "cable_slot": {"width": 2*SLOT_X, "z": [SLOT_Z, FRONT], "open": "+z"},
        "strap_bar": {"y": BAR_Y, "z": [BACK, BAR_FRONT], "slots_x": STRAP_X,
                      "slot": [STRAP_W, STRAP_Z[1]-STRAP_Z[0]]},
        "foot": {"thickness": FOOT_T, "x": [KNEE_X, FOOT_X]},
        "bench_bolt": {"x": [-BOLT_X, BOLT_X], "z": BOLT_Z, "hole": BOLT_D},
        "wrist_screw": {"size": "ISO 4762 M3x16", "washer": "ISO 7089 M3",
                        "nominal_reach": REACH},
        "gauge_thickness": GAUGE_T,
    }


PARTS = {"WF1_stand": stand, "WF1_gauge": gauge}


def export(out: Path):
    for folder in ("step", "stl"):
        (out/folder).mkdir(parents=True, exist_ok=True)
    for name, build in PARTS.items():
        body = build()
        shape = body.val()
        if len(body.solids().vals()) != 1 or not shape.isValid():
            raise ValueError(f"{name} is not one valid solid")
        cq.exporters.export(cq.Workplane(obj=body.solids().val()), str(out/"step"/f"{name}.step"))
        cq.exporters.export(printed(name, body), str(out/"stl"/f"{name}.stl"),
                            tolerance=0.02, angularTolerance=0.1)
        print(name, f"{shape.Volume()/1000:.1f} cm3")
    (out/"dimensions.json").write_text(json.dumps(dimensions(), indent=1) + "\n")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, default=HERE)
    export(parser.parse_args().out)
