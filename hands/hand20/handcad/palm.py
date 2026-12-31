"""Fixed HAND20 load frame, service guard, cuff and arm interface (world mm)."""
from __future__ import annotations

from dataclasses import dataclass
from functools import lru_cache
from math import sqrt

import cadquery as cq
import numpy as np

from . import mounts
from .core import Part, place
from .skeleton import CONFIG, drive_frame, drive_stack, joints

GRAPHITE = "#23282B"
BRONZE = "#B8935A"
CUFF_XY = ((-22., 2.5), (22., 2.5))
BOARD_XY = tuple((x, y) for x in (-20., 20.) for y in (19., 29.))
LID_XY = tuple((x, y) for x in (-26.5, 26.5) for y in (7., 41.))
ARM_XZ = tuple((x, z) for x in (-18., 18.) for z in (-8., 8.))
BASES = tuple(j.name for j in joints() if j.parent == "palm")
SHIELD_XY = ((-33.5, 6.8), (33.5, 6.8), (-34., 46.), (34., 33.5))
SHIELD_Z = 12.
SEAT_YZ = ((-13.7, -5.5), (-13.7, 5.5))
BOARD_Z, INSULATOR = 10., .5
GUARD_Z, GUARD_THICKNESS = 16., 1.2


def _rounded(plane, centre, width, height, radius, thickness):
    """Rounded prismatic stock, centred at the start of the extrusion."""
    return (cq.Workplane(plane, origin=centre).rect(width, height)
            .extrude(thickness).edges("|" + {"XZ": "Y", "XY": "Z", "YZ": "X"}[plane])
            .fillet(radius).val())


def _neck(start, end, inset=0.):
    # XZ has normal -Y. All offsets leave the corner centres at (±23, ±7).
    return _rounded("XZ", (0, end, 0), 66 - 2*inset, 34 - 2*inset,
                    10 - inset, end - start)


def _cylinder(x, y, z, radius, length):
    return cq.Solid.makeCylinder(radius, length, (x, y, z))


def cuff_tongue() -> cq.Shape:
    """Common compliant cuff, with the clamping pads seated, for a cover owner.

    Fuse or bond to a cover at the distal edge. The two screws and threaded
    receivers are on the hand. There is no duplicate cuff in the bare build.
    """
    rim = _neck(-3.8, 3.2).cut(_neck(-4., 3.5, 1.4))
    bead = _neck(-3.1, -2.1, 1.).cut(_neck(-3.3, -1.9, 2.5))
    key = cq.Solid.makeBox(1.8, 3.4, 5.6, (-32., -3.6, -2.8))
    pads = [_rounded("XY", (x, y, -17.), 6., 6., 2.7, 1.6) for x, y in CUFF_XY]
    holes = [_cylinder(x, y, -18., 1.2, 4.) for x, y in CUFF_XY]
    return rim.fuse(bead, key, *pads).cut(*holes).clean()


def _section(y, x, z, width, height, radius):
    """XZ loft section. Keep the seam and arc order identical at every station."""
    w, h, r = width/2, height/2, radius
    return (cq.Workplane("XZ", origin=(x, y, z)).moveTo(r-w, -h)
            .lineTo(w-r, -h).radiusArc((w, r-h), -r)
            .lineTo(w, h-r).radiusArc((w-r, h), -r)
            .lineTo(r-w, h).radiusArc((-w, h-r), -r)
            .lineTo(-w, r-h).radiusArc((r-w, -h), -r).close().val())


def _window(points, z, depth, radius):
    wire = cq.Wire.makePolygon([(x, y, z) for x, y in points], close=True)
    profile = wire.fillet2D(radius, wire.Vertices())
    return cq.Solid.extrudeLinear(profile, [], (0, 0, depth))


def _wrist():
    flange = _rounded("XZ", (0, -22., 0), 60., 31., 7., 3.)
    transition = cq.Solid.makeLoft([
        _section(y, 0, 0, w, h, r) for y, w, h, r in (
            (-22., 60., 31., 7.), (-19., 57., 28.8, 7.5),
            (-16., 55.4, 27.2, 8.), (-12., 58.5, 29.5, 9.),
            (-8.5, 65.3, 33.6, 9.9), (-7., 66., 34., 10.))
    ])
    body = flange.fuse(transition, _neck(-7., -4.))
    # A recessed bronze-coloured wear strip protects the cuff shoulder.
    band = _neck(-5.4, -4.6).cut(_neck(-5.5, -4.5, .6))
    heel = body.cut(band).fuse(_neck(-4., -3.3, 1.6),
                               _neck(-3.3, -1.9, 2.8), _neck(-1.9, 0., 1.6))
    keyway = cq.Solid.makeBox(3., 4., 6., (-33., -4., -3.))
    # The opening expands at the arm face. The last two stations control
    # the roof under the cuff bead and tangent entry onto the tie saddle.
    duct = cq.Solid.makeLoft([
        _section(y, 0, z, 17.6, h, .8) for y, z, h in (
            (-26., 0., 12.5), (-22., 0., 12.5), (-15., 4., 9.),
            (-10., 7., 7.), (-5., 9.8, 5.3), (-3., 10.5, 4.6),
            (0., 11., 4.6), (1., 11., 4.6))
    ], ruled=True)
    # Relief pockets either side of the four insert columns. Open at the
    # arm face so debris and support material can be removed before mating.
    relief = [_rounded("XZ", (s*x, -7., 0), w, h, r, 19.)
              for s in (-1, 1) for x, w, h, r in (
                  (23.75, 3.8, 15., 1.8), (12.25, 3.5, 21., 1.5))]
    # Open the lightening pockets laterally for support removal. Leave both
    # rails of M3 bosses uninterrupted and provide a palmar threading window.
    side = _rounded("YZ", (-35., -14.5, 0), 12., 7., 3.4, 70.)
    access = _rounded("XY", (0, -14.5, -20.), 14., 12., 4., 26.)
    return heel.cut(keyway, duct, *relief, side, access).clean(), band


def _saddle():
    rest = _rounded("XZ", (0, 5., 6.25), 20., 7.5, 1.2, 5.)
    # A straight through-window takes a 2 x 0.8 elastomer tie around the
    # 1.5 mm roof. Leave the sides open to thread it from either side.
    slot = cq.Solid.makeBox(24., 3., 2., (-12., 1., 6.5))
    return rest.cut(slot)


def _bridge():
    """Four longitudinal load paths with a shared distal shear web."""
    hull = _window([(-28., -.8), (28., -.8), (31., 16.), (30., 44.),
                    (-38., 44.), (-32., 31.), (-21., 21.), (-30.5, 9.)],
                   -4.25, 8., 3.8)
    windows = [_window([(-5., 6.), (5., 6.), (8.5, 38.), (-8.5, 38.)], -5., 10., 4.4)]
    for s in (-1, 1):
        windows.append(_window([(s*x, y) for x, y in (
            (11., 6.), (22., 6.), (16.7, 19.), (16.7, 36.), (12.9, 36.))],
            -5., 10., 1.8))
    # Taper the ulnar rail around the PCB feet and the little saddle takeoff.
    windows.append(_window([(22.5, 11.), (27., 11.), (27., 30.),
                            (23.5, 30.), (23.5, 19.)], -5., 10., 1.65))
    web = hull.cut(*windows).clean().Solids()[0]
    perimeter = [e for e in web.Edges() if e.BoundingBox().zlen < 1e-5]
    return web.fillet(.8, perimeter)


def _tower(x, y, z):
    """Spread load from the top screw land into the web with a flared root."""
    r = 3.
    foot = cq.Solid.makeCone(r+.8, r, 2., (x, y, 3.))
    return foot.fuse(_cylinder(x, y, 5., r, z-5.))


def _shield_supports():
    # Short buttresses tie the posts to the outer rails. The two distal
    # stations follow the stagger of the index and little finger saddles.
    for (x, y), (dx, dy) in zip(SHIELD_XY, ((7., 0), (-7., 0), (0, -7.), (-9., 0)),
                                strict=True):
        foot = _rounded("XY", (x+dx/2, y+dy/2, -3.5),
                        abs(dx)+6., abs(dy)+6., 2.95, 6.5)
        yield foot.fuse(_cylinder(x, y, -3.5, 3., SHIELD_Z+3.5)).clean()


def _guard():
    flank = [(29.5, 4.), (29.5, 10.5), (24.35, 18.),
             (24.35, 30.), (29.5, 37.5), (29.5, 44.)]
    blank = _window([*flank, *((-x, y) for x, y in reversed(flank))],
                    GUARD_Z, GUARD_THICKNESS, 3.1)
    windows = [_window([(-3.6, 8.), (3.6, 8.), (6., 40.), (-6., 40.)], 15., 4., 3.4)]
    for s in (-1, 1):
        windows.append(_window([(s*x, y) for x, y in (
            (7.6, 8.), (20., 8.), (23., 40.), (10., 40.))], 15., 4., 5.))
    body = blank.cut(*windows).clean().Solids()[0]
    rims = [e for e in body.Edges() if e.BoundingBox().zlen < 1e-5]
    body = body.fillet(.4, rims)
    return body.cut(*[_cylinder(x, y, 15., 1.2, 4.) for x, y in LID_XY]).clean()


def seat_frame(joint):
    """Same machined part on all five axes. Clock the thumb tab inboard."""
    frame = drive_frame(joint)
    if joint == "thumb_opposition":
        frame = frame @ np.array([[1, 0, 0, 0], [0, 0, 1, 0],
                                  [0, -1, 0, 0], [0, 0, 0, 1]])
    return frame


def tail_keepout(joint: str, tail_depth: float | None = None) -> cq.Shape:
    """Reserve the rear cylinder through the specified projection from the can.

    Omit tail_depth to retain the contract allowance. Pass the sum of the flat
    shoe and ribbon gauges for a straight-pack check, or the bend projection.
    """
    start, _ = drive_stack(tail_depth=tail_depth)
    body = CONFIG["interface"]
    depth = -body["motor_length"]/2 - start
    if joint not in BASES or depth <= 0:
        raise ValueError("Expected a base motor and a positive tail depth")
    tool = cq.Solid.makeCylinder(body["motor_diameter"]/2, depth, (start, 0, 0), (1, 0, 0))
    return place(tool, drive_frame(joint))


def _carrier():
    # Extend past the start of the corner arcs before recutting the bore.
    # This keeps both flanks straight, with no V notch at the flange root.
    flange = _rounded("YZ", (-1.75, -10.25, 0), 14.5, 18.8, 3., 2.5)
    holes = [cq.Solid.makeCylinder(1.2, 4., (-2., y, z), (1, 0, 0)) for y, z in SEAT_YZ]
    return mounts.seat().fuse(flange).cut(mounts.seat_tools(), *holes).clean()


def _seat_supports():
    pad = _rounded("YZ", (-8.15, -13.7, 0), 8., 17.6, 3.6, 6.4)
    return [place(pad, seat_frame(name)) for name in BASES]


def _ribs():
    # Load enters the shear web at staggered stations. The little saddle
    # starts lower and earlier, so it forks directly from the outer rail.
    starts = {"index_spread": (-30., 40.), "middle_spread": (-11., 40.),
              "ring_spread": (11., 38.), "little_spread": (25.5, 22.)}
    for joint, (x0, y0) in starts.items():
        x, y, z = drive_frame(joint)[:3, 3]
        y1, z1 = y - 16.4, z - 5.35
        yield cq.Solid.makeLoft([
            _section(y0, x0, -.25, 10., 7.6, 2.),
            _section((y0+y1)/2, (x0+x)/2, (z1-.25)/2, 6.8, 7., 2.),
            _section(y1, x, z1, 14., 5.4, 2.),
        ])


@dataclass(frozen=True)
class _Fixing:
    """Thread mouth and screw parameters. Local +Z faces the tool."""
    name: str
    point: tuple
    normal: tuple
    grip: float = 0.
    length: float = 0.
    arm: bool = False

    def locate(self, shape):
        plane = cq.Plane(self.point, xDir=(1, 0, 0), normal=self.normal)
        return shape.moved(plane.location)


def _fixings():
    # Set the two cuff inserts 0.3 mm subflush, past the corner radius.
    # Both have the full 1.3 mm radial wall throughout their embedded length.
    for role, holes, z, grip, length in (("board", BOARD_XY, BOARD_Z-INSULATOR,
                                           1.2+INSULATOR, 5.),
                                          ("lid", LID_XY, GUARD_Z, GUARD_THICKNESS, 5.),
                                          ("cuff", CUFF_XY, -15.1, 1.9, 6.)):
        for i, (x, y) in enumerate(holes, 1):
            yield _Fixing(f"{role}_{i}", (x, y, z), (0, 0, 1 if z > 0 else -1), grip, length)
    for i, (x, z) in enumerate(ARM_XZ, 1):
        yield _Fixing(f"arm_{i}", (x, -25., z), (0, -1, 0), arm=True)
    for i, (x, y) in enumerate(SHIELD_XY, 1):
        yield _Fixing(f"shield_{i}", (x, y, SHIELD_Z), (0, 0, 1))
    for name in BASES:
        frame = seat_frame(name)
        for i, (y, z) in enumerate(SEAT_YZ, 1):
            position = (frame @ (-1.75, y, z, 1))[:3]
            yield _Fixing(f"{name}_{i}", tuple(position), tuple(frame[:3, 0]), 2.5, 6.)


@lru_cache(maxsize=2)
def _receiver(arm):
    """Ruthex pilot stock after setting. Displaced knurl material omitted."""
    outer, thread, length, blind = (2., 1.5, 5.7, 8.4) if arm else (1.6, 1., 4., 5.1)
    body = _cylinder(0, 0, -length, outer, length)
    tap = _cylinder(0, 0, -blind, thread, blind+1.)
    return body.cut(tap), _cylinder(0, 0, -blind, outer, blind+.6)


@lru_cache(maxsize=3)
def _screw(length, cuff):
    """NBK M2 low socket head, AF1.3 recess, underhead at z=0."""
    r, h, depth = (1.6, 1.1, 1.2) if cuff else (1.9, 1.3, .7)
    blank = (cq.Workplane("XZ").polyline([
        (0, -length), (.84, -length), (1., .16-length), (1., 0),
        (r, 0), (r, h-.2), (r-.2, h), (0, h),
    ]).close().revolve(360, (0, 0), (0, 1)).val())
    recess = (cq.Workplane("XY", origin=(0, 0, h-depth))
              .polygon(6, 2*1.3/sqrt(3.)).extrude(depth+.1).val())
    return blank.cut(recess)


def _chassis(fixings):
    wrist, band = _wrist()
    stops = [_rounded("XY", (x, y+.5, -15.4), 9., 8., 3., 13.)
             .intersect(_neck(-.5, 8., 1.6)) for x, y in CUFF_XY]
    towers = [_tower(x, y, z) for z, holes in ((BOARD_Z-INSULATOR, BOARD_XY), (GUARD_Z, LID_XY))
              for x, y in holes]
    body = _bridge().fuse(wrist, _saddle(), *stops, *towers, *_shield_supports(), *_ribs(),
                          *_seat_supports()).clean()
    thumb_clearance = place(mounts.seat_tools(), drive_frame("thumb_opposition"))
    pockets = [f.locate(_receiver(f.arm)[1]) for f in fixings]
    return body.cut(thumb_clearance, *pockets).clean(), band


def _part(name, shape, material, process, color=GRAPHITE, **meta):
    return Part(f"palm_{name}", "palm", shape, material, process, color, "palm", meta)


def build() -> list[Part]:
    """Fixed neutral-world parts, one record per manufactured or bought item."""
    fixings = list(_fixings())
    body, band = _chassis(fixings)
    items = [
        _part("frame", body, "PETG", "print", arm_face_y_mm=-25., arm_xz_mm=ARM_XZ,
              role="Integral wrist, cable saddle, ribbed palm and five seat lands"),
        _part("guard", _guard(), "PETG", "print", fasteners="4 x M2x5 from dorsal side"),
        _part("wrist_band", band, "Bronze pigmented polyurethane", "cast", BRONZE,
              role="Bonded cuff shoulder wear strip"),
    ]
    plate = _carrier()
    for i, (x, y) in enumerate(BOARD_XY, 1):
        ring = _cylinder(x, y, BOARD_Z-INSULATOR, 2.5, INSULATOR)
        ring = ring.cut(_cylinder(x, y, BOARD_Z-1., 1.2, 2.))
        items.append(_part(f"board_{i}_insulator", ring, "PET sheet", "machine",
                           role="Punched insulating washer, OD5 ID2.4 thickness 0.5"))
    for name in BASES:
        items.append(_part(f"{name}_seat", place(plate, seat_frame(name)),
                           "7075-T6 aluminium", "machine", joint=name,
                           fasteners="4 x M1.6x4 through rear and 2 x M2x6 through tab",
                           finish="Graphite anodise, mask lands and bore"))
        items.extend(mounts.ear_screws(name, "palm"))
    for f in fixings:
        insert = _receiver(f.arm)[0]
        items.append(_part(f"{f.name}_insert", f.locate(insert), "Brass", "buy", BRONZE,
                           thread="M3x0.5" if f.arm else "M2x0.4",
                           length_mm=5.7 if f.arm else 4.,
                           sku="RX-M3x5,7" if f.arm else "RX-M2x4", manufacturer="ruthex",
                           pilot_diameter_mm=4. if f.arm else 3.2,
                           role="Installed heat-set insert, displaced knurl omitted"))
        if f.length:
            cuff = f.name.startswith("cuff_")
            screw = _screw(f.length, cuff).translate((0, 0, f.grip))
            material = "Stainless steel" if cuff else "Blackened alloy steel"
            items.append(_part(f"{f.name}_screw", f.locate(screw), material,
                               "buy", "#181B1D", thread="M2x0.4", length_mm=f.length,
                               sku="SSHS-M2-6-SD" if cuff else f"SLH-M2-{int(f.length)}",
                               manufacturer="NBK", drive="1.3 mm hex", grip_mm=f.grip,
                               uncertainty="Check underhead bearing, grip and preload on sample"))
    return items
