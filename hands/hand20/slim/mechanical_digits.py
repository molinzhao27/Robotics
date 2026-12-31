"""Slim Plate finger and thumb covers: swept panels, contact pads, fingertips and nails.

- A dorsal panel is one swept skin that also saddles the next drive. No collar, band,
  rib or side wall, so the drives, ear screws and looms stay in view.
- Palmar pads are separate small ovals on the bone or on the motor can.
- Panels and pads bond on named lands one tape above the hardware. Nothing here snaps.
- Fingertips follow the approved Panel A profile, with a broad flush nail (81-84% of the
  visible tip width) in a closed elastomer seat.
- Every cover stays narrower than the 22.45 mm drive stack.

Fitting, removal and open checks: slim/docs/mechanical_digits.md.
"""
from __future__ import annotations

from functools import lru_cache
from math import cos, pi, radians, sin, sqrt, tan

import cadquery as cq
import numpy as np

from handcad.core import place
from slim import links, thumb
from slim.architecture import stack
from slim.profile import CONFIG, Part, drive_frame, frames, joints, lengths

from .mechanical_sweep import (
    CAN_R,
    CHILD_R,
    CLEAR,
    TAPE,
    crown,
    curve,
    drive_void,
    ear_heads,
    edge_break,
    flip,
    hollow,
    pocket,
    saddle,
    seamed,
    smooth,
    stations,
    tongue,
    yz_prism,
)
from .mechanical_shell import (
    GRIP,
    NAIL,
    NAIL_T,
    PETG,
    PETG_NAIL,
    TPU,
    WALL,
    WHITE,
    box,
    carve,
    cyl_x,
    largest,
    loft,
    nail_plan_prism,
    single,
    soft_ellipse_wire,
)

_BY_NAME = {j.name: j for j in joints()}


def _relief_slope(joint: str) -> float:
    """Palmar folding clearance plane slope through the bend axis."""
    return tan(radians((180.0 - _BY_NAME[joint].limits[1]) / 2.0 - 6.0))


def _palmar_wedge(origin_y: float, slope: float, direction: float) -> cq.Shape:
    """Cut away palmar material below the folding clearance plane."""
    dx = direction * 60.0
    pts = [
        (origin_y, 0.0),
        (origin_y + dx, -60.0 * slope),
        (origin_y + dx, -90.0),
        (origin_y, -90.0),
    ]
    return cq.Workplane("YZ", origin=(-20.0, 0, 0)).polyline(pts).close().extrude(40.0).val()


# --- Finger phalanges --------------------------------------------------------

SADDLE_TOP = 10.32    # 1.1 mm of panel over the seat flat, the highest hard point
SEAT_FAR = 6.3        # a panel ends this far past the axis of the drive it lies on
EDGE_R = 0.45           # crest edge at the mouth and end roll, both lofted, no fillet
_LIP = 0.50


@lru_cache(maxsize=32)
def _bone_form(joint: str, target: str, gap: float, top_end: float = links.GAP) -> cq.Shape:
    """Hard phalanx of slim.links grown by `gap`, neck flare and dorsal slope included.

    Plain faces that stay outside the real loft, so later cuts are quick and exact.
    """
    span = float(_BY_NAME[target].origin[1, 3])
    x0, x1, z, r = links.REAR - gap, links.SIDE + gap, links.TOP + gap, 3.2 + gap
    bar = (cq.Workplane("XZ", origin=(0.5 * (x0 + x1), 13.1, 0)).rect(x1 - x0, 2 * z)
           .extrude(-(span - 4.0 - 13.1)).edges("|Y").fillet(r).val())
    # The flare is convex toward the bone, so chords between stations stay outside it.
    rows = []
    for y in (6.0, links.START, 9.3, 10.4, 11.7, 13.1):
        flare = min(1.0, max(0.0, 1.0 - (y - links.START) / 4.6)) ** 3
        rows.append(links._section(y, x0, x1 + (links.FRONT - links.SIDE) * flare, -z, z, r))
    neck = cq.Solid.makeLoft(rows, ruled=True)
    y1, top = links.START + 4.6, links.TOP
    rise = (top - links.NECK_TOP) / 4.6
    over = yz_prism([(5.0, links.NECK_TOP - rise * (links.START - 5.0) + gap), (y1, top + gap),
                     (span - top_end, top - 0.8 + gap), (span - 3.0, top - 0.8 + gap),
                     (span - 3.0, 20.0), (5.0, 20.0)], -20.0, 20.0)
    return bar.fuse(neck).cut(over).clean()


def _bone_lands(joint: str, target: str) -> list[cq.Shape]:
    """Bond lands on the dorsal flat, one on the printed cheek and one on the metal."""
    span = float(_BY_NAME[target].origin[1, 3])
    out = []
    for x0, x1, end in ((-6.0, links.SPLIT - 0.2, 5.5), (links.SPLIT + 0.2, 5.9, links.GAP)):
        block = box(x0, x1, 9.0, span - end - 0.3, 5.0, links.TOP + 0.75)
        out.append(largest(block.cut(_bone_form(joint, target, TAPE, end))))
    return out


# --- Upright printed rims ----------------------------------------------------
# `crown` rolls an edge first and lets the drive clearance cut through the roll, which leaves
# a 25 to 45 degree feather that a 0.4 nozzle drops. A rimmed section is already vertical at a
# flat rim just above that clearance, so the cut only ever meets the inside of the rim.

RIM_R = 0.28            # round on the outside corner of a rim
RIM_LAND = 0.62         # flat rim before the inside steps down to the bond lands
RIM_LAND_CAN = 0.34     # the same over a can, where the wall is 2 mm and the tape needs the width
RIM_LIFT = 0.05         # rim above the hardware clearance
_CAN_ARCH = CAN_R + CLEAR + RIM_LIFT
# From here to here past the drive axis the inside floor rises to the rim, so no land or cut edge
# hangs below the free end. The can land runs further in on -X instead, over the bare can.
FREE_END = (2.2, 4.0)
CAN_LAND_X = ((-6.3, -2.10), (2.65, 6.2))


def _rimmed(y: float, top: float, left: tuple, right: tuple, rise: tuple | None = None) -> cq.Wire:
    """Crowned section between two flat rims. Each side is (x, rim z, power, land, corner radius, inside floor).

    `rise` keeps each side upright that much higher before the crown turns in, so the last
    layers of a thin edge still hold a full line. It also samples the crown closer at both rims.
    """
    P = lambda p: cq.Vector(float(p[0]), float(y), float(p[1]))

    def side(x, z, n, land, r, floor, up):
        """Crest to rim corner, then corner arc and inside step. A rim below Z = 0 gets a straight flank."""
        sign, a, base = np.sign(x), abs(x), _soft_base(z) + up
        h, land = top - base, min(land, 0.45 * a)
        r = min(r, 0.45 * (top - z), 0.45 * land)
        low = max(0.0, z + r - base)
        t = np.linspace(pi / 2.0, float(np.arcsin((low / h) ** (n / 2.0))), 240)
        pts = np.column_stack((a * np.cos(t) ** (2.0 / n), base + h * np.sin(t) ** (2.0 / n)))
        if z + r < base:
            pts = np.vstack((pts, [(a, v) for v in np.linspace(base, z + r, 40)[1:]]))
        end, k = pts[-1, 0], r * (1.0 - sqrt(0.5))
        tail = np.array([(end - k, z + k), (end - r, z), (end - land, z), (end - land - min(0.12, 0.2 * a), floor)])
        return pts * (sign, 1.0), tail * (sign, 1.0)

    (lp, lt), (rp, rt) = (side(*v, up) for v, up in zip((left, right), rise or (0.0, 0.0)))
    pts = np.vstack((lp[::-1], rp[1:]))
    s = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(pts, axis=0), axis=1))]
    u, at = np.linspace(0.0, 1.0, 27), np.linspace(0.0, s[-1], 27)
    if rise:
        u = np.linspace(0.0, 1.0, 33)
        u = 0.4 * u + 0.3 * (1.0 - np.cos(pi * u))
        at = u * s[-1]
    q = np.column_stack([np.interp(at, s, pts[:, i]) for i in (0, 1)])
    line = lambda u, v: cq.Edge.makeLine(P(u), P(v))
    # Every section shares one knot vector and nine edges, so the loft stays light and fair.
    return cq.Wire.assembleEdges([
        cq.Edge.makeSpline([P(p) for p in q], parameters=[float(v) for v in u]),
        cq.Edge.makeThreePointArc(P(q[-1]), P(rt[0]), P(rt[1])), line(rt[1], rt[2]), line(rt[2], rt[3]),
        line(rt[3], lt[3]), line(lt[3], lt[2]), line(lt[2], lt[1]),
        cq.Edge.makeThreePointArc(P(lt[1]), P(lt[0]), P(q[0])),
    ])


def _soft_base(z: float) -> float:
    """Height where a crown turns upright: the rim, or about Z = 0 when the rim is lower."""
    return 0.5 * (z + sqrt(z * z + 0.6))


def _shoulder_power(top: float, rim: float, a: float, wide: float = 11.05, power: float = 3.5, u: float = 0.82,
                    up: float = 0.0) -> float:
    """Crown power that keeps the shoulder on the full flank's surface while its rim climbs."""
    base = _soft_base(rim) + up
    want = (top * (1.0 - (u * a / wide) ** power) ** (1.0 / power) - base) / (top - base)
    lo, hi = 1.8, 6.0
    for _ in range(40):
        mid = 0.5 * (lo + hi)
        lo, hi = (mid, hi) if (1.0 - u ** mid) ** (1.0 / mid) < want else (lo, mid)
    return 0.5 * (lo + hi)


def _blunt(y: float, e: float, l: float = 4.8, keep: float = 0.58) -> float:
    """Plan width factor of a rounded end that stays wide enough to stand on, 1 before it."""
    return 1.0 - (1.0 - keep) * (1.0 - tongue((y - (e - l)) / l, 2.2))


# The rim over a can: one low arch concentric with the drive, level again at the free end.
def _can_rim(span: float, e: float) -> list[tuple[float, float]]:
    return [(span - 3.4, 7.66), (span - 1.7, 8.18), (span, _CAN_ARCH + 0.02), (span + 1.7, 8.18),
            (span + 3.4, 7.66), (span + 4.6, 7.36), (e + 1.0, 7.30)]


def _back_panel(joint: str, target: str) -> tuple[cq.Shape, dict]:
    """Dorsal panel: crescent start, open flanks, saddle over the next drive."""
    span = float(_BY_NAME[target].origin[1, 3])
    short = joint.endswith("_pip")
    e = span + SEAT_FAR - (0.5 if short else 0.0)
    low = -3.6 if short else -1.2           # lowest point of the +X flank
    mid = max(16.0, span - 10.5)
    top = curve((2.0, 8.5), (7.6, 9.20), (13.0, 9.55), (mid, 9.68), (span - 3.0, SADDLE_TOP - 0.04), (span, SADDLE_TOP), (e + 1.0, SADDLE_TOP - 0.08))
    rim = sqrt(CHILD_R ** 2 - 9.2 ** 2)      # where the crown meets the mouth

    def skin(shift: float):
        """Loft the panel with a round crest edge. `shift` moves the inner stations only."""
        ys = stations([y + shift for y in (span - 8.0, span - 9.3, span - 10.6, span - 12.0, 10.0, 12.5, 7.0, 3.0,
                                           *np.linspace(span - 13.8, 14.6, max(2, round((span - 28.4) / 1.9))))],
                      [span - 6.5, span - 5.0, span - 3.5, span - 1.5, span + 0.5, span + 2.5,
                       e - 2.4, e - 1.4, e - 0.7, e - 0.28, e - 0.04,
                       rim - 0.25, rim - 0.1, rim + 0.15, rim + 0.5, rim + 1.0])
        wires = []
        for y in ys:
            k = smooth(y, span - 11.0, span - 1.0)
            w = max(0.10, tongue((y - (e - 5.0)) / 5.0, 3.0))
            x0, x1 = -10.95 + 4.15 * k, 11.05 - 4.15 * k
            right = low + (7.3 - low) * smooth(y, span - 12.0, span - 2.2)
            wires.append(crown(y, x0 * w, x1 * w, float(top(y)) - _end_roll(y, rim - 0.1, e, EDGE_R), 3.2,
                               6.95 + 0.35 * k, right, _LIP))
        return largest(loft(wires).cut(cyl_x(0.0, CHILD_R)))

    lands = _bone_lands(joint, target)
    lands += [saddle(span, x, 62.0, 122.0) for x in ((-6.3, -2.60), (2.65, 6.2))]
    tool = pocket([_bone_form(joint, target, CLEAR, 5.5), *drive_void(span)], lands, [])
    # The kernel sometimes drops this cut, depending on where section curves meet the
    # pocket. `hollow` notices, and the same form with moved stations is tried next.
    for shift in (0.25, -0.3, 0.0, 0.5, -0.6, 0.12):
        try:
            panel = hollow(skin(shift), tool, *ear_heads(span))
            return seamed(panel, 0.013, (0.38 * span + 7.0, 0.66 * span + 7.0) if not short else (0.5 * span + 4.0,), None), {
                "edge_radius_mm": EDGE_R}
        except ValueError:
            continue
    raise ValueError(f"{joint}: no valid panel")


RIMMED = ("index_pip", "ring_pip", "little_pip")      # print on the +X flank. Middle keeps `_back_panel`


# Upright height above the rim on the bone and over the can. The Kobra X toolpaths of the ring and
# little panels are complete without it.
RIMMED_MCP = ("index_mcp",)      # the same rims on a long panel. Remove the name to get `_back_panel` again
PANEL_RISE = {"index_pip": (0.28, 0.30), "index_mcp": (0.40, 0.30)}
PANEL_SIDE = {"index_pip": (8.75, 8.75, 8.75, 3.7)}     # -X edge at three stations, +X shoulder power


def _long_skin(y: float, span: float, top: float) -> tuple[float, float, float]:
    """Half widths at Z = 0 and crown power of `_back_panel`, so a rimmed long panel keeps that surface.

    The power is higher at the mouth. The bracket flare broke through the crest there on +X.
    """
    in_ = 4.15 * smooth(y, span - 11.0, span - 1.0)
    return 10.95 - in_, 11.05 - in_, 3.2 + 0.5 * (1.0 - smooth(y, 10.0, 15.0))


def _rimmed_panel(joint: str, target: str) -> tuple[cq.Shape, dict]:
    """The short dorsal panel of `_back_panel` with upright rims instead of cut lips."""
    span = float(_BY_NAME[target].origin[1, 3])
    short = joint.endswith("_pip")
    e = span + SEAT_FAR - (0.5 if short else 0.0)
    low = -3.6 if short else -1.2            # lowest point of the +X flank
    top = curve((2.0, 8.5), (7.6, 9.20), (13.0, 9.55), (max(16.0, span - 10.5), 9.68), (span - 3.0, SADDLE_TOP - 0.04),
                (span, SADDLE_TOP), (e + 1.0, SADDLE_TOP - 0.08))
    # The crest starts upright where the crown, less its roll, meets the mouth cylinder.
    y0 = 8.24
    rise = PANEL_RISE.get(joint)
    x_a, x_b, x_c, power = PANEL_SIDE.get(joint, (8.10, 8.50, 8.80, 3.5))
    end = span - 5.5                         # last station with bone below the panel
    r3 = 3.2 + CLEAR                         # corner of the bone clearance and its centre
    cx, cz = links.SIDE + CLEAR - r3, links.TOP + CLEAR - r3

    def bone_x(z: float, y: float) -> float:
        """Half width of the bone clearance at height z, lower where the bone falls to the drive."""
        z += 0.8 * float(np.clip((y - 13.1) / (span - 8.4 - 13.1), 0.0, 1.0)) if span > 21.6 else 0.0
        return cx + sqrt(max(0.0, r3 ** 2 - max(0.0, z - cz) ** 2))

    rim_z, free, keep = _can_rim(span, e), FREE_END, 0.58
    if not short:                            # the long panel reaches further round the can, as `_back_panel` does
        rim_z, free, keep = [*rim_z[:4], (span + 3.4, 7.62), (span + 4.3, 7.18), (e + 1.0, 7.12)], (3.0, 4.8), 0.45
    left_z = curve((0.0, 7.64), (13.5, 7.62), (end, 7.36), *rim_z)
    left_x = curve((0.0, x_a), (y0, x_b), (span - 9.5, x_c), (end, 7.70), (span - 3.0, 6.35), (span, 5.85), (e + 1.0, 5.25))

    def skin(shift: float):
        ys = stations(np.linspace(9.5, span - 4.6, round((span - 14.1) / 0.85)) + shift,
                      [y0, y0 + 0.08, y0 + 0.22, y0 + 0.5, span - 3.7, span - 2.7, span - 1.4,
                       span, span + 1.6, e - 2.9, e - 1.9, e - 1.2, e - 0.7, e - 0.28, e - 0.04], 0.7)
        wires = []
        for y in ys:
            w, k, c = _blunt(y, e, keep=keep), smooth(y, max(span - 12.6, 11.3), span - 5.3), smooth(y, span - 7.0, span - 1.0)
            zl, xl = float(left_z(y)), float(left_x(y)) * w
            zr = low + (zl - low) * k
            deep = 1.0 - smooth(zr, 0.0, 6.0)
            # The flank only turns in once its rim has climbed past the side of the bone.
            xr = max(xl, min(11.05, bone_x(zr, y) + RIM_LAND + 0.55 * deep)) if y < end else xl
            roll = _end_roll(y, y0, e, 0.40, 0.5) if y < span else _end_roll(y, y0, e, EDGE_R)
            crest = float(top(y))
            nl, nr = 3.1 - 0.95 * c, _shoulder_power(crest, zr, xr, power=power)
            nr += (2.15 - nr) * c
            up = (rise[0] + (rise[1] - rise[0]) * c, rise[1] * c) if rise else (0.0, 0.0)
            if not short:
                a, b, m = _long_skin(y, span, crest)
                at = (1.0 - ((zl + 0.15) / crest) ** 3.2) ** (1.0 / 3.2)       # the old skin just above the rim
                xl, side = (a * at + 0.2 * c) * w, (b * at + 0.2 * c) * w
                xr = max(side, min(11.05, bone_x(zr, y) + RIM_LAND + 0.55 * deep)) if y < end else side
                # Matched nearer the crest than on the short panels, or the +X shoulder gets a crease.
                nl, nr = _shoulder_power(crest, zl, xl, a * w, 3.2, 0.68, up[0]), _shoulder_power(
                    crest, zr, xr, b * w, m, 0.68, up[1])
            land = RIM_LAND + (RIM_LAND_CAN - RIM_LAND) * smooth(y, end, span - 2.0)
            floor = max(zl - 0.75, 6.55 if y > span - 1.0 else 6.8)
            lift = smooth(y, span + free[0], span + free[1])
            level = lambda v: v + (zl + 0.03 - v) * lift
            wires.append(_rimmed(
                y, crest - roll, (-xl, zl, nl, land, RIM_R, level(floor)),
                (xr, zr, nr, land + 0.75 * deep, RIM_R + 0.2 * deep, level(min(max(3.5, zr - 0.6), floor))),
                up if rise else None))
        return largest(loft(wires).cut(cyl_x(0.0, CHILD_R)))

    lands = _bone_lands(joint, target)
    lands += [saddle(span, x, 57.0, 122.0) for x in CAN_LAND_X]
    tool = pocket([_bone_form(joint, target, CLEAR, 5.5), *drive_void(span)], lands, [])
    for shift in (0.0, 0.25, -0.3):
        try:
            panel = hollow(skin(shift), tool, *ear_heads(span))
            return seamed(panel, 0.013, (0.5 * span + 4.0,) if short else (0.38 * span + 7.0, 0.66 * span + 7.0), None), {
                "edge_radius_mm": RIM_R, "rim_land_mm": RIM_LAND}
        except ValueError:
            continue
    raise ValueError(f"{joint}: no valid panel")


def _end_roll(y: float, y0: float, y1: float, r: float = 0.6, l: float = 0.8) -> float:
    """Drop of the crown in the last `l` mm at either end, a quarter round of height r."""
    d = max(0.0, (y - (y1 - l)) / l, ((y0 + l) - y) / l)
    return r * (1.0 - sqrt(max(0.0, 1.0 - min(1.0, d) ** 2)))


def _bone_pad(joint: str, target: str) -> cq.Shape:
    """Palmar oval pad on the flat of a long phalanx, drawn dorsal up."""
    span = float(_BY_NAME[target].origin[1, 3])
    a, b, f = _relief_slope(joint), _relief_slope(target), links.BOTTOM
    # Both ends stay inside the planes the two neighbours fold to, no cut is needed.
    y0, e = max(9.35 / a, sqrt(CHILD_R ** 2 - 6.9 ** 2)) + 0.05, span - 9.35 / b - 0.05
    top = curve((y0 - 1.0, 8.95), (y0 + 1.0, 9.15), (0.5 * (y0 + e), 9.50), (e - 1.0, 9.15), (e + 1.0, 8.95))
    ends = (0.05, 0.35, 0.9, 1.8, 3.0, 4.5, 6.2)
    g = min(1.0, 0.044 * (e - y0) + 0.17)       # an oval, also on the shorter fingers
    ys = [*[y0 + d for d in ends], *np.linspace(y0 + 8.0, e - 8.0, 3), *[e - d for d in reversed(ends)]]
    wires = []
    for y in ys:
        w = max(0.10, tongue((y - (e - 7.5)) / 7.5, 2.3) * tongue((y0 + 7.5 - y) / 7.5, 2.3))
        wires.append(crown(y, -9.7 * g * w, 9.8 * g * w, float(top(y)) - _end_roll(y, y0, e, 0.5), 3.0, 7.0, 7.0, 0.45))
    x0, x1, z = links.REAR - CLEAR, links.SIDE + CLEAR, f + CLEAR
    core = (cq.Workplane("XZ", origin=(0.5 * (x0 + x1), 4.0, 0)).rect(x1 - x0, 2 * z)
            .extrude(-(span - 9.0)).edges("|Y").fillet(3.2 + CLEAR).val())
    land = box(-6.2 * g, 6.1 * g, y0 + 1.2, e - 1.2, f + TAPE, f + 0.75)
    return seamed(flip(hollow(loft(wires), pocket([core], [land], []))), 0.013, (0.5 * (y0 + e) - 2.1, 0.5 * (y0 + e) + 2.1), None)


def _can_pad(joint: str, target: str) -> cq.Shape:
    """Palmar pad on the stator can of the next drive, drawn dorsal up.

    The child sweeps X > 2.65 and everything outside R 12, so the pad stays on
    the free -X side inside R 11.85. It stands proud of the bare can, so an
    object meets the pad before the motor.
    """
    span = float(_BY_NAME[target].origin[1, 3])
    a = _relief_slope(joint)
    y0, e = min(9.15 / a, span - 7.0), span + 5.7
    if _BY_NAME[target].limits[1] > 90.0:    # a deep fold sweeps closer, so stay inside its radius
        y0 = span - 7.2
    ys = [y0 + 0.05, y0 + 0.35, y0 + 0.9, y0 + 1.8, y0 + 3.0, y0 + 4.5, *np.linspace(y0 + 6.0, e - 5.0, 3),
          e - 3.6, e - 2.4, e - 1.5, e - 0.8, e - 0.35, e - 0.05]
    crest = 10.10
    top = curve((y0 - 1.0, 8.95), (y0, 9.1), (span - 3.0, crest - 0.15), (span + 1.0, crest), (e, crest - 0.15), (e + 1.0, crest - 0.20))
    c, h = -5.7, 4.85                        # stays beside the seat plate, over the bare can
    wires = []
    for y in ys:
        w = max(0.10, tongue((y - (e - 5.4)) / 5.4, 2.4) * tongue((y0 + 6.0 - y) / 6.0, 2.4))
        wires.append(crown(y, c - h * w, c + h * w, float(top(y)) - _end_roll(y, y0, e, 0.5), 2.8, 7.3, 7.3, 0.45))
    z = links.BOTTOM + CLEAR
    core = box(-12.0, 12.0, 4.0, span - 5.0, -z, z)
    free = cq.Solid.makeCylinder(11.85, 15.4, (-13.0, span, 0.0), (1, 0, 0))
    keep = [cyl_x(0.0, CHILD_R), flip(_palmar_wedge(0.0, a, 1.0)),
            box(-14.0, 14.0, span - 1.0, span + 12.0, 6.0, 14.0).cut(free)]
    tool = pocket([core, *drive_void(span)], [saddle(span, (-8.8, -2.6), 58.0, 122.0)], keep)
    return flip(hollow(loft(wires), tool, *ear_heads(span)))


def _palm_panel(joint: str, target: str) -> cq.Shape | None:
    """Pad on the bone where the folding planes leave a flat, else on the next can.

    PIP links carry none. The fingertip wraps the last can and folds through that space.
    """
    if joint.endswith("_pip"):
        return None
    span = float(_BY_NAME[target].origin[1, 3])
    return _bone_pad(joint, target) if span > 40.0 else _can_pad(joint, target)


@lru_cache(maxsize=16)
def _phalanx_shells(joint: str, target: str) -> tuple[cq.Shape, cq.Shape | None, dict]:
    """Dorsal panel and palmar pad of one finger phalanx."""
    span = float(_BY_NAME[target].origin[1, 3])
    back, meta = (_rimmed_panel if joint in (*RIMMED, *RIMMED_MCP) else _back_panel)(joint, target)
    clamp = _palm_panel(joint, target)
    bb = back.BoundingBox()
    low = clamp.BoundingBox().zmin if clamp else bb.zmin
    return back, clamp, {
        "outer_width_mm": round(bb.xmax - bb.xmin, 2), "outer_depth_mm": round(bb.zmax - low, 2),
        "span_covered_mm": round(bb.ymax - bb.ymin, 2), "wall_mm": WALL, **meta}


_BOND = {
    "retention": "Bonded on named lands, no snap. Peel off from the free lip",
    "bond_line_mm": TAPE, "clearance_elsewhere_mm": CLEAR,
}


def phalanx_parts(joint: str, target: str) -> list[Part]:
    frame = drive_frame(joint)
    back, clamp, meta = _phalanx_shells(joint, target)
    out = [Part(f"plate_{joint}_back", joint, place(back, frame), PETG, "print", WHITE, "mechanical",
                {**meta, **_BOND, "joint": joint, "role": "Dorsal panel swept over the next drive",
                 "bond_to": f"{joint}_link and {joint}_cheek dorsal flats, drive_{target}_stator can",
                 "bed": "On the +X flank" if joint in RIMMED else "Crown up on tree support, or on the +X flank"})]
    if clamp is not None:
        out.append(Part(f"plate_{joint}_clamp", joint, place(clamp, frame), PETG, "print", WHITE, "mechanical",
                        {**meta, **_BOND, "joint": joint, "role": "Palmar pad over bone and drive",
                         "bond_to": f"{joint}_link and {joint}_cheek palmar flat" if clamp.BoundingBox().ymax < 40.0 and clamp.BoundingBox().ymin < 13.0
                         else f"drive_{target}_stator can",
                         "bed": "Crown up on tree support"}))
    return out


# --- Knuckle petals on the spread links --------------------------------------

PETAL_R = 8.0         # plan radius about the spread axis
PETAL_RISE = 0.18     # upright height above the rim, up to 0.35 at the thin flare near Y 9
_YOKE_FALL = ((-9.0, 11.2), (8.5, 11.2), (9.6, 11.0), (10.8, 10.35), (12.05, 9.0), (13.3, 7.65), (14.5, 6.9),
              (15.6, 6.6), (18.0, 6.6))          # rotor disc, neck and falling yoke, bare metal


@lru_cache(maxsize=1)
def _spread_bridge_shape() -> cq.Shape:
    """Petal from the spread rotor over the first bend drive (link frame)."""
    span = float(CONFIG["spread_offset"])
    e = span + 5.4                          # leaves room for 5 degrees of extension
    top = curve((-PETAL_R, 12.45), (0.0, 12.65), (7.0, 12.53), (9.5, 12.34), (15.0, 11.20), (span - 4.0, SADDLE_TOP), (e + 1.0, SADDLE_TOP - 0.08))
    half = curve((-PETAL_R, PETAL_R), (3.0, 7.8), (13.0, 6.5), (span - 3.0, 5.6), (e + 1.0, 5.5))
    # The rim follows the hardware: flat over the rotor, down the yoke, one low arch over the can.
    rim = curve((-PETAL_R, 11.53), (9.0, 11.53), (9.8, 11.36), (10.8, 10.78), (12.05, 9.46), (13.3, 8.16), (14.6, 7.42),
                (16.5, 7.20), (span - 5.4, 7.20), *_can_rim(span, e))
    ys = [-PETAL_R + 0.04, -7.7, -7.0, -5.8, -4.0, -1.5, 1.5, 4.5, 7.0, 8.6, 9.7, 10.7, 11.7, 12.7, 13.7, 15.0, 16.6, 18.4,
          20.0, 21.4, 22.7, 24.0, 25.3, e - 2.9, e - 1.9, e - 1.2, e - 0.7, e - 0.28, e - 0.04]
    wires = []
    for y in ys:
        w = max(0.10, _blunt(y, e) * tongue(-y / PETAL_R, 2.0))
        r0 = max(0.0, (-PETAL_R + 0.7 - y) / 0.7)
        r1 = max(0.0, (y - (e - 0.8)) / 0.8)
        roll = 0.36 * (1.0 - sqrt(max(0.0, 1.0 - r0 ** 2))) + 0.45 * (1.0 - sqrt(max(0.0, 1.0 - r1 ** 2)))
        z, h, n = float(rim(y)), float(half(y)) * w, 2.7 - 0.5 * smooth(y, 11.0, 17.0)
        land = RIM_LAND + (RIM_LAND_CAN - RIM_LAND) * smooth(y, 16.0, 20.0)
        up = PETAL_RISE + 0.17 * smooth(y, 3.0, 8.0) * (1.0 - smooth(y, 10.5, 15.0))
        wires.append(_rimmed(y, float(top(y)) - roll, *((x, z, n, land, RIM_R, max(z - 0.75, 6.55 if y > 19.0 else 7.05)) for x in (-h, h)),
                             (up, up)))
    clock = np.linalg.inv(frames()["index_spread"]) @ drive_frame("index_spread")
    # The bond land is the flat disc between its screws.
    yoke = yz_prism([(-9.0, 0.0), *[(y, z + CLEAR) for y, z in _YOKE_FALL], (18.0, 0.0)], -9.0, 9.0)
    disc = cq.Solid.makeCylinder(6.6, 0.9, (0, 0, stack.FRONT + TAPE), (0, 0, 1)).cut(
        *[place(cq.Solid.makeCylinder(1.55, 6.0, (8.0, y, z), (1, 0, 0)), clock) for y, z in stack.ROTOR_YZ])
    lands = [disc, *[saddle(span, x, 57.0, 128.0) for x in ((-6.2, -2.60), (2.65, 6.1))]]
    return hollow(loft(wires), pocket([yoke, *drive_void(span)], lands, []), *ear_heads(span))


def spread_parts(joint: str) -> list[Part]:
    """Knuckle petal that turns with the spread joint."""
    target = joint.replace("_spread", "_mcp")
    return [Part(f"plate_{joint}_cap", joint, place(_spread_bridge_shape(), frames()[joint]), PETG, "print", WHITE,
                 "mechanical", {**_BOND, "joint": joint, "role": "Knuckle petal over spread rotor and first bend drive",
                                "wall_mm": 1.25, "plan_radius_mm": PETAL_R,
                                "bond_to": f"{joint}_yoke rotor flange, drive_{target}_stator can",
                                "rim_land_mm": RIM_LAND, "bed": "Distal end down, brim"})]


# --- Fingertips: user-approved Panel A half-pointy side profile & broad nails ---
# Frozen middle-finger control stations from verification/fingertips/data/approved_curves.json
# (embedded directly here to avoid cross-repo code coupling).
from scipy.interpolate import PchipInterpolator as _Pchip
from scipy.optimize import brentq

_L3_MID = 26.187
_OUTER_Y_MID = np.array([0.0, 5.0, 10.5, 14.5, 17.5, 20.6, 22.5, 24.3, 25.4, _L3_MID])
_OUTER_ZD_MID = np.array([9.5, 8.6, 8.0, 7.7, 7.5, 7.1, 6.7, 6.1, 5.4, 4.0])
_OUTER_ZP_MID = np.array([-9.7, -9.5, -9.2, -8.2, -6.4, -4.0, -2.0, 0.3, 2.1, 4.0])
_PLAN_Y_MID = np.array([0.0, 5.0, 10.5, 14.5, 17.5, 20.6, 23.0, 25.0, _L3_MID])
_PLAN_HW_MID = np.array([11.4, 10.8, 10.0, 9.1, 8.3, 7.4, 6.0, 3.8, 0.0])

# Approved formed hard-core cavity stations (with +0.35 mm internal palmar relief
# at y=20.6..22.3 so the hard tip keeps >= 0.90 mm PETG under the 46-deg pocket roof
# while the outer black curve stays 100% unchanged and TPU wall stays >= 1.20 mm).
_HARD_Y_MID = np.array([12.30, 16.5, 18.5, 20.6, 22.3, 23.4, 24.187])
_HARD_ZD_MID = np.array([5.60, 5.60, 5.55, 5.30, 4.90, 4.35, 3.20])
_HARD_ZP_MID = np.array([-6.20, -5.80, -4.40, -2.75, -0.95, 1.15, 3.20])

# Per-digit parameters: (nail_chord_frac, cuticle_y, distal_reveal_mm, lateral_lean_mm, width_scale, z_scale)
_NAIL_SPEC = {
    "index":  (0.805, 12.10, 0.65, +0.40, 0.99, 0.99),
    "middle": (0.805, 12.30, 0.687, +0.10, 1.00, 1.00),
    "ring":   (0.805, 12.05, 0.65, -0.35, 0.98, 0.99),
    "little": (0.805, 11.80, 0.60, -0.45, 0.91, 0.93),
}
_NAIL_PROUD = 0.14  # Exact approved blue nail proudness (<= 0.15 mm)
# Parametric internal FDM printability & continuous-seat controls (preserve approved exterior):
NAIL_EDGE_BLUNT_MM = 0.75    # Blunt lateral C-wrap internal wall width (>= 0.65 mm for 0.4 mm Arachne)
CUTICLE_FLAT_MM = 0.15       # Small bed land at the thumb cuticle, the outline stays round
TIP_CUTICLE_FLAT_MM = 0.05   # same on the fingers, short enough that its corners do not show
NAIL_RECESS_Z_MM = 0.80      # Crown nail underside offset (-Z) leaving >= 0.85 mm crown elastomer floor
NAIL_RECESS_Y_MM = 0.35      # Distal rollover underside offset (-Y) preventing distal knife-edge
NAIL_GAP = 0.08              # Side gap around the nail in its seat
SEAT_FLOOR_MIN_MM = 0.520    # Cast-seated >=0.50 mm floor above tip44 + 0.15 mm slip (floor163, zero width loss)
NAIL_SHOULDER_ND_BUMP = {'index': 0.13, 'middle': 0.13, 'ring': 0.13, 'little': 0.13}  # Smooth proximal-wing + shoulder arch on nail_outer (<=0.15 mm lift; 0.000 mm on X=0 & plan)
# Extra nail height on the outside only, where the wall over the core was under 0.40.
# (side of X, from Y, to Y, squareness added to the dorsal section). Underside and seat do not follow it.
NAIL_SIDE_LIFT = {"index": (), "middle": (), "ring": (), "little": ()}
NAIL_ROOT_MM = 8.0            # length of the round cuticle end
NAIL_ROOT_POW = 2.0           # an ellipse, it clears the step of the core neck
NAIL_TIP_SHARE = 0.86        # the free edge keeps this share of the tip width, so the margin stays even
# Nail half width / local fingertip half width at mid nail, (-X, +X) side
NAIL_SIDE_FRAC = {"index": (0.805, 0.805), "middle": (0.805, 0.805), "ring": (0.805, 0.805), "little": (0.805, 0.805)}
THUMB_NAIL_RECESS_Z_MM = 0.85
THUMB_FLOOR_MIN_MM = 0.55    # Guaranteed thumb dorsal shell floor above core_void and Z=3.25 pad split


def _pchip_pair(st_y: np.ndarray, hi: np.ndarray, lo: np.ndarray, y_val: float, tip_factor: float = 0.92):
    y0, y1 = float(st_y[0]), float(st_y[-1])
    su = (st_y - y0) / (y1 - y0)
    u = float(np.clip((y_val - y0) / (y1 - y0), 0.0, 1.0))
    root = np.sqrt(1.0 - su[:-1])
    mid_s = 0.5 * (hi + lo)
    dz_s = np.r_[
        0.5 * (hi - lo)[:-1] / root,
        0.5 * (hi[-2] - lo[-2]) / np.sqrt(1.0 - su[-2]) * tip_factor,
    ]
    mid = float(_Pchip(su, mid_s)(u))
    dz = float(_Pchip(su, dz_s)(u)) * sqrt(max(0.0, 1.0 - u))
    return mid + dz, mid - dz


def _pchip_hw(st_y: np.ndarray, hw: np.ndarray, y_val: float, tip_factor: float = 0.92) -> float:
    y0, y1 = float(st_y[0]), float(st_y[-1])
    su = (st_y - y0) / (y1 - y0)
    u = float(np.clip((y_val - y0) / (y1 - y0), 0.0, 1.0))
    rt = np.sqrt(1.0 - su[:-1])
    dx = np.r_[hw[:-1] / rt, hw[-2] / np.sqrt(1.0 - su[-2]) * tip_factor]
    return float(_Pchip(su, dx)(u)) * sqrt(max(0.0, 1.0 - u))


def _map_y_to_middle(y: float, length: float) -> float:
    """Map digit Y in [12.30, length] linearly onto middle-finger [12.30, 26.187]."""
    y0 = 12.30
    if y <= y0:
        return y
    return y0 + (y - y0) * (_L3_MID - y0) / max(1.0, length - y0)


# Tip lengths the approved curve was drawn for. The metal link, its tongue and both screws keep
# them. Whatever the live length adds goes in front, as printed core and skin.
TIP_DRAWN_L3 = {"index": 24.610, "middle": 26.187, "ring": 23.857, "little": 21.455}
TIP_ROOT_Y = 8.0          # the skin stretches from here on
TIP_ROOT_HW = 9.45        # half width beside the drive can, no wider than the can stack
TIP_ROOT_ZD = 8.95        # crown over the drive can
TIP_BELLY = 1.5           # the pulp stays full this much further forward


@lru_cache(maxsize=8)
def _tip_skin(digit: str, length: float):
    """Crown, pulp and half width of the fingertip over Y: the approved curve, stretched to the live length."""
    _, _, _, _, w_sc, z_sc = _NAIL_SPEC[digit]
    drawn = TIP_DRAWN_L3[digit]
    u = np.linspace(0.0, 1.0, 400)
    ys = TIP_ROOT_Y + (drawn - TIP_ROOT_Y) * u
    live = ys + (length - drawn) * u * (1.5 - 0.5 * u)     # eases in, so the root keeps its shape
    step = 0.05
    grid = np.arange(2.0, length, step)
    rows = []
    for y in grid:
        q = _map_y_to_middle(float(np.interp(y, np.r_[0.0, live], np.r_[0.0, ys])), drawn)
        belly = TIP_BELLY * smooth(q, 7.0, 16.0) * (1.0 - smooth(q, 15.5, 25.5))
        zd = _pchip_pair(_OUTER_Y_MID, _OUTER_ZD_MID, _OUTER_ZP_MID, q, 0.92)[0]
        zp = _pchip_pair(_OUTER_Y_MID, _OUTER_ZD_MID, _OUTER_ZP_MID, q - belly, 0.92)[1]
        hw = _pchip_hw(_PLAN_Y_MID, _PLAN_HW_MID, q, 0.92)
        root = 1.0 - smooth(q, 8.5, 17.5)
        if hw > TIP_ROOT_HW:
            hw += (TIP_ROOT_HW - hw) * root
        w, z = (s + (1.0 - s) * 0.6 * root for s in (w_sc, z_sc))
        rows.append((min(zd, TIP_ROOT_ZD) * z, zp * z, hw * w))
    raw = np.array(rows)
    # One millimetre of smoothing takes out the slope breaks of the root. The nose stays exact.
    t = np.arange(-60, 61) * step
    kernel = np.exp(-0.5 * t ** 2)
    kernel /= kernel.sum()
    fair = np.column_stack([np.convolve(np.pad(c, 60, mode="reflect", reflect_type="odd"), kernel, "valid") for c in raw.T])
    k = np.array([smooth(float(y), length - 9.0, length - 5.0) for y in grid])[:, None]
    fair = fair * (1.0 - k) + raw * k
    fade = np.sqrt(np.maximum(1.0 - grid / length, 1e-9))   # round nose, so its steep end interpolates cleanly
    mid, dz = 0.5 * (fair[:, 0] + fair[:, 1]), 0.5 * (fair[:, 0] - fair[:, 1]) / fade

    def at(y: float) -> tuple[float, float, float]:
        y = min(max(y, 2.0), length)
        f = sqrt(max(0.0, 1.0 - y / length))
        m, h = float(np.interp(y, grid, mid)), float(np.interp(y, grid, dz)) * f
        return m + h, m - h, float(np.interp(y, grid, fair[:, 2] / fade)) * f
    return at


def _tip_outer_section(digit: str, length: float, y: float, inset: float = 0.0):
    """Fingertip cross-section at Y, drive-local mm: x0, x1, z0, z1 and the two oval powers.

    One curve for all fingers with its own width, depth and slight lean per finger.
    """
    lean = _NAIL_SPEC[digit][3]
    zd, zp, hw = _tip_skin(digit, length)(min(y, length))

    # Subtle natural lateral lean ramping smoothly from 0 at Y=12.30 to full lean at tip
    v = float(np.clip((y - 12.30) / max(1.0, length - 12.30), 0.0, 1.0))
    cx = lean * (v ** 1.3)

    w = max(0.32, hw - inset)
    z_up = zd - inset
    z_dn = zp + inset
    if z_up <= z_dn + 0.30:
        mid = 0.5 * (z_up + z_dn)
        z_up, z_dn = mid + 0.16, mid - 0.16
    return cx - w, cx + w, z_dn, z_up, 2.18, 2.05


def _tip_cavity_loft(digit: str, length: float) -> cq.Shape:
    """Realistic 0.15 mm slip-fit internal cavity matching the live slim.tipshape (tip37) core.

    Preserves the approved Panel A external black curve 100% unchanged while
    providing realistic assembly clearance over slim.links.terminal().
    """
    from slim.tipshape import finger_tip_form
    return finger_tip_form(length, inset=-0.15, stations=18)


def _two_sided(left: cq.Wire, right: cq.Wire, samples: int) -> cq.Wire:
    """-X half of one station and +X half of the other. They meet flat on the crown and the pulp."""
    knots = [i / samples for i in range(samples + 1)]
    pts = [(right if 4 * i <= samples or 4 * i >= 3 * samples else left).Edges()[0].positionAt(k, mode="parameter")
           for i, k in enumerate(knots[:-1])]
    return cq.Wire.assembleEdges([cq.Edge.makeSpline(pts, periodic=True, parameters=knots)])


@lru_cache(maxsize=8)
def _tip_loft(digit: str, length: float, inset: float = 0.0, z_shift: float = 0.0, y0: float = 12.10, nd_bump: float = 0.0, lift: bool = False) -> cq.Shape:
    front = length - max(0.0, inset)
    y_nose = front - min(8.2, 0.72 * (front - max(y0, 12.10)))
    ys = [
        *np.linspace(y0, y_nose, 5 if y0 > 12.0 else 9)[:-1],
        *[y_nose + (front - y_nose) * sin(radians(a)) for a in (0, 12, 24, 35, 46, 56, 65, 73, 80, 85, 88.5)],
    ]
    wires = []
    for y in ys:
        x0, x1, zd, zu, nd, np_ = _tip_outer_section(digit, length, float(y), inset)
        bump = 0.0
        if nd_bump > 0.0:
            if digit in ('index', 'middle'):
                # Smooth C1 flat-top plateau over proximal wing + shoulder (Y=11.8..18.2), ramp 2.2 mm at ends
                sc = (length - 12.30) / (_L3_MID - 12.30)
                y_lo, y_hi, ramp = 11.8, 12.30 + 6.0 * sc, 2.2
                yf = float(y)
                if y_lo <= yf <= y_hi:
                    bump = nd_bump
                elif y_lo - ramp < yf < y_lo:
                    bump = 0.5 * nd_bump * (1.0 + cos(pi * (y_lo - yf) / ramp))
                elif y_hi < yf < y_hi + ramp:
                    bump = 0.5 * nd_bump * (1.0 + cos(pi * (yf - y_hi) / ramp))
            else:
                y_pk = 12.30 + (16.5 - 12.30) * (length - 12.30) / (_L3_MID - 12.30)
                y_hw = 5.8 * (length - 12.30) / (_L3_MID - 12.30)
                dy = abs(float(y) - y_pk)
                if dy < y_hw:
                    bump = 0.5 * nd_bump * (1.0 + cos(pi * dy / y_hw))
        more = [0.0, 0.0]                                 # -X, +X
        for sg, lo, hi, dn in NAIL_SIDE_LIFT[digit] if lift else ():
            more[sg > 0] += 0.5 * dn * (1.0 + cos(pi * min(1.0, max(lo - y, y - hi, 0.0) / 2.2)))
        halves = [soft_ellipse_wire(float(y), x0, x1, zd + z_shift, zu + z_shift, nd + bump + m, np_, samples=28 if y0 > 12.0 else 36, uniform=y0 < 12.0) for m in more[:1 + (more[0] != more[1])]]
        wires.append(halves[0] if len(halves) == 1 else _two_sided(*halves, 36))
    return loft(wires, ruled=y0 > 12.0)


TIP_Y0 = 4.0          # loft start, inside the mouth
MOUTH_CAN_R = 8.55    # beside the seat plate the tip wraps the bare R8 can
MOUTH_EAR_R = 11.72   # the seat ears reach R11.2 and stay within |X| 2.3
MOUTH_ARM_Y = 12.20   # on +X the mouth steps forward over the metal arm of its own link
EAR_SCREW_YZ = 6.788  # front ear screws, a 2.5 mm driver passes them from -X with the tip on
EAR_LANE_R = 1.40


@lru_cache(maxsize=4)
def _mouth_y(slope: float):
    """Rear edge of the tip as one smooth function y(x, z), so no two cuts meet on the skin."""
    y = np.arange(2.0, 14.0, 0.004)
    fold, crown_cut = np.arctan(slope), radians(45.0)

    def union(a, b, k: float):
        h = np.clip(0.5 + 0.5 * (a - b) / k, 0.0, 1.0)
        return b + (a - b) * h + k * h * (1.0 - h)

    def rear(x: float, z: float) -> float:
        reach = 6.2
        ear = 1.0 - smooth(abs(x), 2.6, 2.6 + reach) if x < 0.0 else 1.0
        drum = MOUTH_CAN_R + (MOUTH_EAR_R - MOUTH_CAN_R) * ear - np.hypot(y, z)
        lane = EAR_LANE_R - np.hypot(y - EAR_SCREW_YZ, abs(z) - EAR_SCREW_YZ)
        gone = union(union(drum, -(z * cos(fold) + y * sin(fold)), 2.2), lane, 1.8)
        gone = union(gone, z * cos(crown_cut) - y * sin(crown_cut), 2.6)
        inside = np.flatnonzero(gone > 0.0)
        back = float(y[inside[-1]]) if len(inside) else 2.0
        arm = MOUTH_ARM_Y * max(0.0, 1.0 - (abs(z) / 12.5) ** 4) ** 0.25
        side = smooth(x, 2.2, 7.5)
        return back + side * max(0.0, arm - back)
    return rear


@lru_cache(maxsize=4)
def _mouth(slope: float) -> cq.Shape:
    """Everything behind the rear edge of the tip."""
    rear, zs, wires = _mouth_y(slope), np.linspace(-11.4, 11.4, 45), []
    for x in np.linspace(-11.4, 11.4, 39):
        front = cq.Edge.makeSpline([cq.Vector(float(x), rear(float(x), float(z)), float(z)) for z in zs],
                                   parameters=[k / 44 for k in range(45)])
        a, b = front.endPoint(), front.startPoint()
        c, e = cq.Vector(a.x, -6.0, a.z), cq.Vector(b.x, -6.0, b.z)
        wires.append(cq.Wire.assembleEdges([front, *(cq.Edge.makeLine(p, q) for p, q in ((a, c), (c, e), (e, b)))]))
    return loft(wires)


BEAD = (12.95, 13.12, 13.38, 13.55)  # cup bead stations, core groove is Y 12.85 to 13.65
# One baseline for the four finger cups, the nominal hardness of the bare thumb pad. Printed TPU 95A did not
# slice, and the cup has to stretch over its bead. A design value, nothing here is measured.
CUP_MATERIAL, CUP_PROCESS = "Cast elastomer, nominal Shore A 40, soft warm white", "cast"


def nail_wire(cx: float, y0: float, y1: float, half, z: float, left=None, grow: float = 0.0) -> cq.Wire:
    """One fair closed outline. `half(y)` must fall to zero at both ends. `left` is the -X side if it differs.

    `grow` moves the whole outline out along its normal, so a seat keeps the same gap all round.
    """
    y = 0.5 * (y0 + y1) - 0.5 * (y1 - y0) * np.cos(np.linspace(0.0, pi, 29))
    w, u = (np.array([max(0.0, f(v)) for v in y]) for f in (half, left or half))
    pts = [(cx, y0), *[(cx + a, b) for a, b in zip(w[1:-1], y[1:-1])], (cx, y1),
           *[(cx - a, b) for a, b in zip(u[-2:0:-1], y[-2:0:-1])]]
    if grow:
        q = np.array(pts)
        t = np.roll(q, -1, axis=0) - np.roll(q, 1, axis=0)
        pts = q + grow * np.column_stack([t[:, 1], -t[:, 0]]) / np.linalg.norm(t, axis=1)[:, None]
    return cq.Wire.assembleEdges([cq.Edge.makeSpline([cq.Vector(float(a), float(b), z) for a, b in pts], periodic=True)])


def nail_outline(cx: float, y0: float, y1: float, half, z0: float, z1: float, left=None, grow: float = 0.0) -> cq.Shape:
    """Prism of one nail outline."""
    return cq.Solid.extrudeLinear(nail_wire(cx, y0, y1, half, z0, left, grow), [], (0, 0, z1 - z0))


def nail_half(y0: float, y1: float, limit: float, side, share: float = 0.90, root_len: float = 6.4, root_pow: float = 2.3):
    """Oval cuticle, near-parallel sides and a free edge that follows the fingertip.

    `side(y)` is the local half width of the finger in plan, zero at its apex.
    The three limits join as a smooth minimum, so no slope break is left.
    """
    def half(y: float) -> float:
        if y <= y0 or y >= y1:
            return 0.0
        u = min(1.0, (y - y0) / root_len)
        root = 1.04 * limit * (1.0 - (1.0 - u) ** root_pow) ** (1.0 / root_pow)
        t = (y - y0) / (y1 - y0)
        free = share * side(y, t)
        return (root ** -9 + free ** -9 + (1.02 * limit) ** -9) ** (-1.0 / 9.0)
    return half


def nail_side(y0: float, y1: float, side, y: float, target: float):
    """Finger nail side that is exactly `target` wide at station `y`."""
    def make(limit: float):
        return nail_half(y0, y1, limit, side, NAIL_TIP_SHARE, NAIL_ROOT_MM, NAIL_ROOT_POW)
    return make(float(brentq(lambda v: make(v)(y) - target, 0.5 * target, 3.0 * target)))


def _core_bead(length: float) -> cq.Shape:
    """Elastic ring that seats in the core's own perimeter groove. A real 0.25 undercut."""
    w, p, d, _ = links._tip_sizes(length)
    depth = 0.25
    rows = [(y, depth_ - w, w - depth_, depth_ - p, d - depth_, 3.1)
            for y, depth_ in zip(BEAD, (0.0, depth, depth, 0.0))]
    core = cq.Solid.makeLoft([links._section(*row) for row in rows], ruled=True)
    return box(-9.5, 9.5, BEAD[0], BEAD[-1], -9.0, 9.0).cut(core)


def _neck_void(length: float, grow: float = 0.0) -> cq.Shape:
    """Straight pull-on path over the core. The mouth already steps forward over the metal arm."""
    w, p, d, _ = links._tip_sizes(length)
    c = 0.20 + grow
    path = cq.Workplane("XY").box(2 * (w + 0.15 + grow), 9.0 + grow, p + d + 2 * c).edges("|Y").fillet(3.1 + c).val()   # the core corner is 3.1
    path = path.translate((0.0, TIP_START_Y - 4.5 + 0.05 + 0.5 * grow, 0.5 * (d - p)))  # grows distally too, no slit at the step
    metal = [links._section(y, 0.0, w + c, -p - c, d + c, 2.2) for y in (7.0, links.TIP_START - links.SLIDE + c)]   # its corners are tighter
    return path.fuse(cq.Solid.makeLoft(metal, ruled=True))


TIP_START_Y = links.TIP_START


@lru_cache(maxsize=16)
def _core_guard(length: float, by: float) -> cq.Shape:
    """Space within `by` of the hard core, up to 1 mm behind its nose.

    An inset form grows its corners more than its flats and would cost the nail edge
    0.1 there, so each station is traced to the real distance instead. Even stations give one
    smooth face. Strips would graze the nail underside, leave facets and stall the kernel.
    """
    import trimesh
    from slim.tipshape import finger_tip_form
    v, f = finger_tip_form(length, inset=0.0, stations=18).tessellate(0.003, 0.05)
    core = trimesh.Trimesh([p.toTuple() for p in v], f)
    end = float(core.bounds[1][1])
    a = np.linspace(0.0, 2.0 * pi, 97)[:-1]
    ray = np.column_stack([np.cos(a), np.zeros_like(a), np.sin(a)])
    wires = []
    for y in np.linspace(11.4, end - 1.0, 2 + int((end - 12.4) / 0.6)):
        rho = np.full(len(a), 14.0)
        for _ in range(200):                      # walk in from outside, never past the wanted distance
            q = ray * rho[:, None] + (0.0, max(y, 12.6), 0.4)
            step = trimesh.proximity.closest_point(core, q)[1] - by
            rho = np.maximum(0.5, rho - step)
            if np.abs(step).max() < 2e-4:
                break
        wave = np.fft.rfft(rho)
        wave[21:] = 0.0                           # mesh facets out, corners stay
        p = (ray * np.fft.irfft(wave, len(a))[:, None] + (0.0, y, 0.4))[::2]
        wires.append(cq.Wire.assembleEdges([cq.Edge.makeSpline(
            [cq.Vector(*map(float, q)) for q in p], periodic=True, parameters=[k / len(p) for k in range(len(p) + 1)])]))
    return loft(wires)


def _small_faces(shape: cq.Shape, area: float) -> cq.Shape:
    """Same solid with its faces split in place. No cut is involved.

    The volume integral is up to 5% off on one trimmed face over the whole part, and the exporter checks every mesh with it.
    """
    from OCP.ShapeFix import ShapeFix_Shape
    from OCP.ShapeUpgrade import ShapeUpgrade_ShapeDivideArea

    split = ShapeUpgrade_ShapeDivideArea(shape.wrapped)
    split.MaxArea = area
    split.Perform()
    fix = ShapeFix_Shape(split.Result())
    fix.Perform()
    solids = cq.Shape.cast(fix.Shape()).Solids()
    if len(solids) != 1 or not solids[0].isValid():
        raise ValueError("split faces did not close to one valid solid")
    return solids[0]


def tip_parts(joint: str) -> list[Part]:
    """Elastomer fingertip that wraps the last drive can, and its broad flush nail."""
    digit = joint.rsplit("_", 1)[0]
    length = lengths(digit)[2]
    frame = drive_frame(joint)
    from slim.tipshape import finger_tip_form

    outer = _tip_loft(digit, length, y0=TIP_Y0)
    nd_b = NAIL_SHOULDER_ND_BUMP.get(digit, 0.0)
    nail_outer = _tip_loft(digit, length, z_shift=_NAIL_PROUD, y0=TIP_Y0, nd_bump=nd_b) if nd_b > 0.0 else outer.translate((0.0, 0.0, _NAIL_PROUD))
    nail_under = nail_outer.translate((0.0, -NAIL_RECESS_Y_MM, -NAIL_RECESS_Z_MM))

    _, y_cuticle, y_reveal, lean, _, _ = _NAIL_SPEC[digit]
    y_tip = length - y_reveal
    x0_vis, x1_vis, *_ = _tip_outer_section(digit, length, 0.5 * (y_cuticle + y_tip), inset=0.0)
    visible_dorsal_w, cx_nail = x1_vis - x0_vis, 0.5 * (x0_vis + x1_vis)
    nail_w = 0.5 * sum(NAIL_SIDE_FRAC[digit]) * visible_dorsal_w        # both at mid nail

    def side(y: float, t: float) -> float:
        return _tip_skin(digit, length)(min(length, y + y_reveal * t ** 3))[2]

    # The nail edge crosses the core shoulder near its middle, and the core sits off the leaning
    # tip centre. Each side is therefore as wide as its own depth allows, on a fair outline.
    y_mid = 0.5 * (y_cuticle + y_tip)
    left, right = (nail_side(y_cuticle, y_tip, side, y_mid, f * 0.5 * visible_dorsal_w) for f in NAIL_SIDE_FRAC[digit])

    def crown_block(rim: float) -> cq.Shape:
        """Core side of the nail rim, `rim` inside the outline at Z 5, with 2.5 degrees of draft."""
        draft = tan(radians(2.5))
        return loft([nail_wire(cx_nail, y_cuticle, y_tip, right, z, left, -rim - (z - 5.0) * draft) for z in (0.0, 14.0)], ruled=True)

    plan = nail_outline(cx_nail, y_cuticle, y_tip, right, 0.0, 14.0, left)
    z_skirt = 4.20 if digit == "little" else 4.50

    cavity = _tip_cavity_loft(digit, length)
    slope = _relief_slope(joint)
    rear = _mouth_y(slope)

    floor_mm = SEAT_FLOOR_MIN_MM + (0.012 if digit == "middle" else 0.0)     # the middle nail has the depth to spare

    def bed(outline, rim: float, drop: float, floor: float) -> cq.Shape:
        """Nail space: `drop` lowers the seat, `floor` is the elastomer kept above the hard core."""
        guard = _core_guard(length, round(0.15 + floor, 4))
        for nudge in (0.0, 0.01, 0.02, 0.03, -0.01):          # the kernel can hand back the tool instead of the rest
            tool = nail_under.translate((0.0, 0.0, -drop)).intersect(crown_block(rim + nudge))
            space = largest(outline.cut(tool))
            if abs(space.Volume() + tool.Volume() - outline.Volume()) < 0.02 * outline.Volume():
                break
        else:
            raise ValueError(f"{digit}: no valid nail space")
        return largest(carve(space,
                             box(-12.0, 12.0, 0.0, y_cuticle + TIP_CUTICLE_FLAT_MM - (NAIL_GAP if drop else 0.0), -10.0, 15.0),
                             box(-15.0, 15.0, 0.0, length + 2.0, -10.0, z_skirt - drop),
                             guard, _neck_void(length, floor)))

    # The nail keeps one tape under itself and NAIL_GAP around. The seat floor stays closed.
    # Only the shoulders reach the floor limit, 5 mm off the tape land, so they need contact room, not tape.
    nail_top = _tip_loft(digit, length, z_shift=_NAIL_PROUD, y0=TIP_Y0, nd_bump=nd_b, lift=True)
    nail = largest(nail_top.intersect(bed(plan, NAIL_EDGE_BLUNT_MM, 0.0, floor_mm + 0.07)))
    seat = bed(nail_outline(cx_nail, y_cuticle, y_tip, right, 0.0, 14.0, left, NAIL_GAP), NAIL_EDGE_BLUNT_MM + NAIL_GAP, TAPE, floor_mm)

    def on_rear(edge) -> bool:
        return all(abs(p.y - rear(p.x, p.z)) < 0.03 for p in (edge.positionAt(t) for t in (0.0, 0.25, 0.5, 0.75, 1.0)))

    shell, r = edge_break(largest(outer.cut(_mouth(slope))), on_rear, (0.40, 0.28))
    cup = largest(carve(shell, _neck_void(length), cavity.cut(_core_bead(length)), seat))      # one by one, their fusion stalls the kernel
    cup, nail = _small_faces(cup, 60.0), _small_faces(nail, 12.0)

    meta = {
        "joint": joint,
        "profile_authority": "verification/fingertips/data/middle.csv (Panel A, R_lip=1.484 mm, apex z=+4.0 mm)",
        "nail_width_mm": round(nail_w, 2),
        "visible_dorsal_width_mm": round(visible_dorsal_w, 2),
        "nail_width_ratio": round(nail_w / visible_dorsal_w, 3),
        "nail_proud_mm": _NAIL_PROUD,
        "distal_reveal_mm": y_reveal,
        "lateral_lean_mm": lean,
        "cavity_fit_mm": 0.15,
        "mouth_can_radius_mm": MOUTH_CAN_R, "mouth_ear_radius_mm": MOUTH_EAR_R,
        "edge_radius_mm": r,
        "bead_undercut_mm": 0.25,
        "nail_bond_line_mm": TAPE,
        "nail_side_gap_mm": NAIL_GAP,
        "retention": "Cup: elastic bead in the core groove at Y 13.25, stretch over the nose to remove. Nail: bonded on a tape land, stays on the cup",
        "manufacturing_note": "Cup: cast elastomer, Shore 40A to 60A trial range. Bead grip and stretch are not measured",
    }
    return [
        Part(f"plate_{joint}_cup", joint, place(cup, frame), CUP_MATERIAL, CUP_PROCESS, GRIP, "mechanical",
             {**meta, "role": "Half-pointy elastomer fingertip with crescent mouth",
              "polymer": "Not chosen, urethane or silicone"}),
        Part(f"plate_{joint}_nail", joint, place(nail, frame), PETG_NAIL, "print", NAIL, "mechanical",
             {**meta, "role": "Broad flush arched nail plate", "wall_mm": NAIL_T, "bed": "Cuticle down on edge, 3 mm brim"}),
    ]


# --- Thumb: hood over the S web, one palmar pad, slim tip cap and its nail -----

# Web half height of slim.thumb._mcp: flat root, then a straight taper to the seat.
_WEB_Z = ((9.0, 6.0), (13.63, 6.0), (22.5, 5.0))


def _web_land(x0: float, x1: float, y0: float, y1: float) -> cq.Shape:
    """Bonding foot one tape above the tapered web, drawn dorsal up."""
    z = [(y, float(np.interp(y, *zip(*_WEB_Z))) + TAPE) for y in sorted({y0, *(v for v, _ in _WEB_Z if y0 < v < y1), y1})]
    return yz_prism([*z, (y1, 7.1), (y0, 7.1)], x0, x1)


def _web_foot(x0: float, x1: float, y0: float, y1: float, r: float = 1.6) -> cq.Shape:
    """The land with round plan corners. It is fused under a cover that spans above the web."""
    plan = cq.Workplane("XY", origin=(0.5 * (x0 + x1), 0.5 * (y0 + y1), 0.0)).rect(x1 - x0, y1 - y0).extrude(12.0).edges("|Z").fillet(r).val()
    return _web_land(x0, x1, y0, y1).intersect(plan)


def _thumb_hood(span: float) -> cq.Shape:
    """Dorsal hood from the MCP crescent to a saddle on the IP drive."""
    e = span + SEAT_FAR - 0.5
    top = curve((4.0, 8.4), (8.6, 9.0), (15.0, 9.80), (23.0, 10.22), (span, SADDLE_TOP), (e + 1.0, SADDLE_TOP - 0.08))
    rim = sqrt(CHILD_R ** 2 - 8.75 ** 2)
    ys = [4.0, 6.5, rim - 0.25, rim - 0.1, rim + 0.15, rim + 0.5, rim + 1.0, 10.8, 12.5, 15.0, 17.5, 20.0, 22.5, 25.0, span - 3.5, span - 1.5, span + 0.5, span + 2.5,
          e - 2.4, e - 1.4, e - 0.7, e - 0.28, e - 0.04]
    wires = []
    for y in sorted(ys):
        k = smooth(y, 13.0, span - 1.0)
        w = max(0.10, tongue((y - (e - 5.0)) / 5.0, 3.0))
        z = 6.55 + 0.75 * k
        t = float(top(y)) - _end_roll(y, rim - 0.1, e, EDGE_R)
        cut = ((z + 0.45) / t) ** 3.0                     # x0/x1 name the visible edge
        g = w / (1.0 - cut) ** (1.0 / 3.0)
        # The rotor side corner stands back, the curled index nail passes there in a fist.
        x0, x1 = -7.6 + 2.2 * k, 8.8 - 3.4 * k - 1.4 * (1.0 - smooth(y, 10.5, 16.5))
        c, h = 0.5 * (x0 + x1), 0.5 * (x1 - x0) * g
        wires.append(crown(y, c - h, c + h, t, 3.0, z, z, 0.45))
    foot = _web_foot(-1.5, 6.4, 13.0, 20.4)
    lands = [*[saddle(span, x, 62.0, 122.0) for x in ((-5.3, -2.60), (2.65, 5.2))]]
    skin = largest(loft(wires).cut(cyl_x(0.0, CHILD_R)))
    hood = single(hollow(skin, pocket(drive_void(span), lands, []), *ear_heads(span)).fuse(foot))
    return seamed(hood, 0.013, (18.03, 26.03), None)


def _web_pad(span: float) -> cq.Shape:
    """Palmar oval on the web, between the planes of both folds."""
    y0, e = 12.35, span - 9.0
    ends = (0.05, 0.3, 0.75, 1.4, 2.3, 3.4)
    ys = [*[y0 + d for d in ends], 0.5 * (y0 + e), *[e - d for d in reversed(ends)]]
    top = curve((y0 - 1.0, 8.1), (0.5 * (y0 + e), 8.45), (e + 1.0, 7.9))
    r, wires = 0.5 * (e - y0), []
    for y in ys:
        w = max(0.10, tongue(abs(y - y0 - r) / r, 2.3))
        t = float(top(y)) - _end_roll(y, y0, e, 0.5)
        h = 5.5 * w / (1.0 - (6.85 / t) ** 2.8) ** (1.0 / 2.8)
        wires.append(crown(y, 3.5 - h, 3.5 + h, t, 2.8, 6.4, 6.4, 0.45))
    web = box(-20.0, 20.0, 4.0, 23.0, 0.0, 6.0 + CLEAR)
    return flip(single(hollow(loft(wires), web).fuse(_web_foot(-1.3, 6.2, y0 + 0.9, e - 0.9))))


def _thumb_mcp_parts() -> list[Part]:
    """Thumb proximal hood and pad on the thumb_mcp S web."""
    joint, target = "thumb_mcp", "thumb_ip"
    frame = drive_frame(joint)
    span = float(_BY_NAME[target].origin[1, 3])
    back = _thumb_hood(span)
    meta = {**_BOND, "joint": joint, "wall_mm": WALL}
    return [
        Part("plate_thumb_mcp_back", joint, place(back, frame), PETG, "print", WHITE, "mechanical",
             {**meta, "edge_radius_mm": EDGE_R, "role": "Thumb hood swept over the IP drive",
              "bond_to": "thumb_mcp_yoke dorsal web, drive_thumb_ip_stator can", "bed": "Crown up on tree support"}),
        Part("plate_thumb_mcp_clamp", joint, place(_web_pad(span), frame), PETG, "print", WHITE, "mechanical",
             {**meta, "role": "Thumb palmar pad", "bond_to": "thumb_mcp_yoke palmar web", "bed": "Crown up on tree support"}),
    ]


THUMB_L = 28.39              # reach, apex near Z 3.9
_THUMB_X = (-6.85, 8.85)     # asymmetric +X widening inside the soft pad; centered on assembled thumb
_THUMB_Z0 = 3.40             # 0.20 above the pad top


def _thumb_plan(y: float) -> float:
    """Plan width factor of the thumb cap."""
    return tongue((y - 15.5) / (THUMB_L - 15.5), 2.3)


@lru_cache(maxsize=1)
def _thumb_cap() -> cq.Shape:
    """Slim lens-edged cap over the thumb core, before any cut."""
    top = curve((4.0, 7.45), (9.0, 7.55), (13.0, 7.30), (18.0, 6.75), (22.0, 6.15), (26.0, 5.40), (THUMB_L, 4.9))
    nose = 19.0
    ys = [6.0, 8.0, 9.62, 9.72, 9.95, 10.3, 10.8, 12.0, 14.0, 16.5, *[nose + (THUMB_L - nose) * sin(radians(a)) for a in (0, 14, 28, 41, 53, 64, 73, 81, 86, 88.5)]]
    c, h, apex = 0.5 * sum(_THUMB_X), 0.5 * (_THUMB_X[1] - _THUMB_X[0]), _THUMB_Z0 + 0.45
    wires = []
    for y in ys:
        w = max(0.04, _thumb_plan(y))
        u = max(0.0, (y - nose) / (THUMB_L - nose))
        k = sqrt(max(0.0, 1.0 - u ** 4))
        z1 = apex + 0.18 + (float(top(y)) - _end_roll(y, 9.6, 60.0, 0.7, 1.2) - apex - 0.18) * k
        z0 = apex - 0.18 + (_THUMB_Z0 - apex + 0.18) * k
        wires.append(soft_ellipse_wire(y, c - h * w, c + h * w, z0, z1, 2.2, 5.0, samples=36, uniform=True))
    return loft(wires)


def _thumb_ip_parts() -> list[Part]:
    """Soft dorsal cap over the thumb core and its broad flush nail.

    The cast thumb_ip_pad ends at Y 26.4 and the reach is 28.39, so whatever closes
    that gap meets objects first. The cap is therefore elastomer like the finger
    cups. The hard nail sits 0.97 behind its edge at the tip. At the sides the pad
    is wider than the cap.
    """
    from slim.tipshape import thumb_core_form
    joint = "thumb_ip"
    frame = drive_frame(joint)
    outer = _thumb_cap()
    nail_outer = outer.translate((0.0, 0.0, _NAIL_PROUD))
    nail_under = nail_outer.translate((0.0, -NAIL_RECESS_Y_MM, -THUMB_NAIL_RECESS_Z_MM))
    visible_w = _THUMB_X[1] - _THUMB_X[0]
    cx, y0, y1 = 0.5 * sum(_THUMB_X), 11.05, 27.42

    def side(y: float, t: float) -> float:
        return 0.5 * visible_w * _thumb_plan(min(THUMB_L, y + (THUMB_L - y1) * t ** 3))

    half = nail_half(y0, y1, 0.925 * visible_w / 2.0, side)
    plan = nail_outline(cx, y0, y1, half, 2.0, 14.0)
    inner = nail_outline(cx, y0, y1, lambda y: max(0.0, half(y) - NAIL_EDGE_BLUNT_MM * min(1.0, half(y) / 3.0)), 2.0, 14.0)

    # Core roof is 4.02. The land follows the real core, the rest clears it.
    form = thumb_core_form(6.0, 23.4)
    core = [form.translate(d) for d in ((0.0, 0.0, CLEAR), (0.0, CLEAR, 0.0), (CLEAR, 0.0, 0.1), (-CLEAR, 0.0, 0.1))]
    land_prox = box(-4.6, 5.4, 12.90, 14.35, 3.6, 4.02 + CLEAR + 0.1)
    land_dist = box(-3.8, 4.6, 20.55, 21.65, 3.6, 4.02 + CLEAR + 0.1)
    # Screw band Y in [14.35, 20.55] stays recessed at full CLEAR=0.28 mm for screw-head clearance & registration
    land = land_prox.fuse(land_dist).cut(form.translate((0.0, 0.0, TAPE)))
    fm = THUMB_FLOOR_MIN_MM + TAPE
    guard = [box(-6.10 - fm, 6.95 + fm, 0.0, 23.70 + fm, -8.0, 4.02 + CLEAR + fm, radius=0.6),
             box(-20.0, 20.0, 0.0, 30.0, -10.0, _THUMB_Z0 + 0.14 + fm)]        # above the rolled lower edge
    root = box(-20.0, 20.0, 0.0, y0 + CUTICLE_FLAT_MM, -10.0, 15.0)
    bed = largest(carve(plan, nail_under.intersect(inner), *guard, cyl_x(0.0, CHILD_R + fm), root))
    nail = largest(nail_outer.intersect(bed))
    wide = nail_outline(cx, y0 - NAIL_GAP, y1 + NAIL_GAP, lambda y: half(min(y1 - 1e-3, max(y0 + 1e-3, y))) + NAIL_GAP
                        if y0 - NAIL_GAP < y < y1 + NAIL_GAP else 0.0, 2.0, 14.0)
    core_side = nail_outline(cx, y0, y1, lambda y: max(0.0, half(y) - (NAIL_EDGE_BLUNT_MM + NAIL_GAP) * min(1.0, half(y) / 3.0)), 2.0, 14.0)
    down = (0.0, 0.0, -TAPE)
    seat = largest(carve(wide, nail_under.translate(down).intersect(core_side), *(g.translate(down) for g in guard),
                         cyl_x(0.0, CHILD_R + fm - TAPE), root.translate((0.0, -NAIL_GAP, 0.0))))
    skin = largest(outer.cut(cyl_x(0.0, CHILD_R)))
    clear = [core[0].cut(land), *(c.cut(land) for c in core[1:])]
    shell = largest(carve(skin, *clear, seat))
    shell, nail = seamed(shell, 0.313, z=None), seamed(nail, 0.313, z=None)

    meta = {
        **_BOND,
        "joint": joint,
        "nail_width_mm": round(2.0 * max(half(v) for v in np.linspace(y0, y1, 60)), 2),
        "visible_dorsal_width_mm": round(visible_w, 2),
        "nail_width_ratio": round(2.0 * max(half(v) for v in np.linspace(y0, y1, 60)) / visible_w, 3),
        "nail_proud_mm": _NAIL_PROUD,
        "nail_tip_setback_mm": round(THUMB_L - y1, 2),
        "wall_mm": NAIL_T,
    }
    return [
        Part("plate_thumb_ip_shell", joint, place(shell, frame), TPU, "print", GRIP, "mechanical",
             {**meta, "role": "Soft thumb cap, leads the hard nail all round", "bond_to": "thumb_ip_tip roof between its screws",
              "bed": "Crown up on tree support"}),
        Part("plate_thumb_ip_nail", joint, place(nail, frame), PETG_NAIL, "print", NAIL, "mechanical",
             {**meta, "role": "Broad flush arched thumb nail plate", "bond_to": "plate_thumb_ip_shell nail land",
              "bed": "Cuticle down on edge, 3 mm brim"}),
    ]


def build_digit(digit: str) -> list[Part]:
    if digit == "thumb":
        return [*_thumb_mcp_parts(), *_thumb_ip_parts()]
    spread, mcp, pip, dip = (f"{digit}_{s}" for s in ("spread", "mcp", "pip", "dip"))
    return [
        *spread_parts(spread),
        *phalanx_parts(mcp, pip),
        *phalanx_parts(pip, dip),
        *tip_parts(dip),
    ]
