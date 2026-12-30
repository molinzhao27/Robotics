"""Talon fingers with a soft semicircular point (millimetres, neutral hand frame).

Straight edges only. Each finger leaves the palm slim, is widest at one hard
knuckle and narrows to a small round point. The outer edge turns in steeply and
the gripping edge stays shallow. A TPU boot forms the point itself. It slides
over a flat PLA tongue, reaches further back along the gripping edge, and sits
flush with the finger. Both fingers share the outline and the boot.

The sleeve and its pair of detents are symmetric through the XY plane.
Flip one sleeve over to install it on the other finger.
"""

from __future__ import annotations

from math import asin, atan2, cos, degrees, hypot, pi, radians, sin, sqrt

import cadquery as cq

from deskarm.geometry import CX, ECC, ROUND_CENTRE, ROUND_RADIUS, rotate, translate

from .common import BLACK, TPU

# Outline as (x, distance from the palm centreline).
HALF = 6.0  # finger runs z = -6 to +6, centred on the roll axis
OUT_ROOT = (116.5, 26.0)  # outer edge leaves the corner of the servo mount
IN_ROOT = (119.6, 14.6)  # gripping edge leaves the front wall
KNUCKLE = (142.5, 40.5)
KNEE = (143.5, 23.6)
TIP = ROUND_CENTRE  # centre of the semicircular point
TIP_R = ROUND_RADIUS
KNUCKLE_R, KNEE_R = 2.6, 3.0
EDGE = 1.1  # soft rim on the long edges

SEAM_IN, SEAM_OUT = 13.5, 8.0  # boot length on the gripping and outer edges
WALL, SKIN = 1.6, 1.6  # boot thickness around the point, and above and below
SQUEEZE = 0.05  # per side
BUTTON_R, BUTTON_H = 1.5, 0.7  # snap that stops the boot sliding off

SWING_R = 23.6  # hook starts outside this radius around the pivot
DISC_R = 12.4
FRONT = 119.6  # front wall of the servo mount
RIB_LOW = 13.2  # underside of the moving arm, 0.85 above the mount
FLARE = 14.0  # hub to arm


def tangent(start, side):
    """Unit run and outward normal of the edge from start touching the round tip."""
    dx, dy = TIP[0] - start[0], TIP[1] - start[1]
    a = atan2(dy, dx) + side * asin(TIP_R / hypot(dx, dy))
    return (cos(a), sin(a)), (-side * sin(a), side * cos(a))


OUT_RUN, OUT_N = tangent(KNUCKLE, 1)
IN_RUN, IN_N = tangent(KNEE, -1)


def on(edge, back, inset=0.0):
    """Point on a tip edge, `back` behind its tangent point, moved in by inset."""
    run, n = (OUT_RUN, OUT_N) if edge == "out" else (IN_RUN, IN_N)
    r = TIP_R - inset
    return TIP[0] + n[0] * r - run[0] * back, TIP[1] + n[1] * r - run[1] * back


def extend(a, b, x):
    return x, a[1] + (x - a[0]) * (b[1] - a[1]) / (b[0] - a[0])


def prism(points, lo, hi):
    return cq.Workplane("XY", origin=(0, 0, lo)).polyline(points).close().extrude(hi - lo)


def pointed(lead_in, lead_out, inset, lo, hi):
    """Outline from lead_in round the semicircular point to lead_out."""
    r = TIP_R - inset
    m = (OUT_N[0] + IN_N[0], OUT_N[1] + IN_N[1])
    k = r / hypot(*m)
    w = cq.Workplane("XY", origin=(0, 0, lo)).polyline([*lead_in, on("in", 0, inset)])
    w = w.threePointArc((TIP[0] + m[0] * k, TIP[1] + m[1] * k), on("out", 0, inset))
    for p in lead_out:
        w = w.lineTo(*p)
    return w.close().extrude(hi - lo)


def round_vertical(work, spots):
    """Fillet the vertical edges standing at the given plan points."""
    for (x, y), r in spots:
        near = [
            e for e in work.edges("|Z").vals() if hypot(e.Center().x - x, e.Center().y - y) < 0.05
        ]
        work = cq.Workplane(obj=work.val().fillet(r, near))
    return work


def talon(lo, hi):
    """The whole plan outline, run back to the servo axis."""
    w = pointed(
        [extend(IN_ROOT, KNEE, CX), KNEE], [KNUCKLE, extend(OUT_ROOT, KNUCKLE, CX)], 0, lo, hi
    )
    return round_vertical(w, [(KNUCKLE, KNUCKLE_R), (KNEE, KNEE_R)])


def nose(half):
    """Side profile: the point is a semicircle in elevation as well."""
    end = TIP[0] + TIP_R - (HALF - half)
    c = end - half
    w = cq.Workplane("XZ", origin=(0, 80, 0)).moveTo(60, -half).lineTo(c, -half)
    return w.threePointArc((end, 0), (c, half)).lineTo(60, half).close().extrude(160).val()


def rims(solid):
    """Soften the closed top and bottom outlines."""
    return cq.Workplane(obj=solid).faces("|Z").edges().fillet(EDGE).val()


def ahead(grow=0.0):
    """Everything in front of the boot seam."""
    a, b = on("in", SEAM_IN + grow), on("out", SEAM_OUT + grow)
    d = (b[0] - a[0], b[1] - a[1])
    p, q = (a[0] - 3 * d[0], a[1] - 3 * d[1]), (b[0] + 3 * d[0], b[1] + 3 * d[1])
    return prism([p, (190, p[1]), (190, q[1]), q], -40, 40).val()


def core(inset, half, button):
    """Flat tongue inside the boot, with a round snap above and below."""
    back = 24.0
    w = pointed([on("in", back, inset)], [on("out", back, inset)], inset, -half, half)
    w = w.val().intersect(nose(half))
    a, b = on("in", 7.0), on("out", 7.0)
    x, y = (a[0] + b[0]) / 2, (a[1] + b[1]) / 2
    # Domed by a cone so the soft boot rides over it.
    top = cq.Solid.makeCone(BUTTON_R + 0.6, BUTTON_R - 0.2, button, (x, y, half), (0, 0, 1))
    low = cq.Solid.makeCone(BUTTON_R + 0.6, BUTTON_R - 0.2, button, (x, y, -half), (0, 0, -1))
    return w.fuse(top, low)


def front():
    """Complete finger shape, including the volume of the boot."""
    return rims(talon(-HALF, HALF).val()).intersect(nose(HALF))


def body():
    """Front of the finger in PLA: cut at the seam, tongue exposed."""
    return front().cut(ahead()).fuse(core(WALL, HALF - SKIN, BUTTON_H).intersect(ahead(1.0)))


def cap(*, seated=False):
    """Boot in the moving frame. The assembled pocket conforms to the tongue."""
    pocket = core(WALL if seated else WALL + SQUEEZE, HALF - SKIN, BUTTON_H + 0.1)
    return front().intersect(ahead()).cut(pocket).clean()


def web():
    """Radius where the gripping edge meets the front wall."""
    u = (KNEE[0] - IN_ROOT[0], KNEE[1] - IN_ROOT[1])
    n = hypot(*u)
    u = (u[0] / n, u[1] / n)
    t = 4.0
    radius = t * sqrt((1 + u[1]) / (1 - u[1]))
    p, q = (FRONT, IN_ROOT[1] - t), (FRONT + t * u[0], IN_ROOT[1] + t * u[1])
    c = (FRONT + radius, IN_ROOT[1] - t)
    m = (p[0] + q[0]) / 2 - c[0], (p[1] + q[1]) / 2 - c[1]
    k = radius / hypot(*m)
    w = cq.Workplane("XY", origin=(0, 0, -HALF)).moveTo(FRONT - 1, p[1]).lineTo(*p)
    w = w.threePointArc((c[0] + m[0] * k, c[1] + m[1] * k), q).lineTo(q[0] - 1.2, q[1] + 1.2)
    return w.lineTo(FRONT - 1, IN_ROOT[1] + 1).close().extrude(2 * HALF).val()


def still(belly):
    """Fixed finger. It leaves the front corner of the mount, clear of the pocket."""
    tie = [(112, 26), (112, 23.9), (116, 23.9), (116, 16), (119.5, 16), (119.5, 23), OUT_ROOT]
    whole = body().fuse(prism(tie, -HALF + EDGE, HALF - EDGE).val(), web())
    # Nothing may enter the servo pocket or its insertion path.
    pocket = cq.Solid.makeBox(40, 60.2, 60, (76.0, -36.2, -30))
    return whole.cut(pocket).clean().mirror("XZ")


def hub_meets(a, b, side):
    """Where an edge line leaves the round hub."""
    u = (b[0] - a[0], b[1] - a[1])
    n = hypot(*u)
    u = (u[0] / n, u[1] / n)
    f = (a[0] - CX, a[1] - ECC)
    h = f[0] * u[0] + f[1] * u[1]
    t = -h + sqrt(h * h - (f[0] ** 2 + f[1] ** 2) + DISC_R**2)
    return a[0] + t * u[0], a[1] + t * u[1]


def hook(profile, disc, seat, top):
    """Moving finger: an arm from the servo disc drops to the same talon at the knuckle."""
    m = (KNUCKLE[0] - KNEE[0], KNUCKLE[1] - KNEE[1])
    behind = prism(
        [
            (KNEE[0] - 9 * m[0], KNEE[1] - 9 * m[1]),
            (KNUCKLE[0] + 9 * m[0], KNUCKLE[1] + 9 * m[1]),
            (0, 200),
            (0, -200),
        ],
        -60,
        60,
    ).val()
    hub = cq.Solid.makeCylinder(DISC_R, top - RIB_LOW, (CX, ECC, RIB_LOW))
    arm = cq.Workplane(obj=hub.fuse(talon(RIB_LOW, top).val().intersect(behind)).clean())
    spots = [(hub_meets(OUT_ROOT, KNUCKLE, 1), FLARE), (hub_meets(IN_ROOT, KNEE, -1), FLARE)]
    arm = round_vertical(arm, spots).faces(">Z").edges().chamfer(0.8).val()
    arm = arm.cut(cq.Solid.makeCylinder(DISC_R + 0.25, seat - RIB_LOW, (CX, ECC, RIB_LOW)))
    keep = cq.Solid.makeCylinder(SWING_R, 80, (CX, ECC, -40))
    drop = talon(-HALF, RIB_LOW + 1).val().intersect(behind)
    drop = cq.Workplane(obj=drop).faces("<Z").edges().fillet(EDGE).val().cut(keep)
    return arm.fuse(drop, body().cut(keep)).clean()


TOE_IN = -degrees(atan2(OUT_RUN[1], OUT_RUN[0]))
TIP_ANGLE = degrees(atan2(IN_RUN[1], IN_RUN[0]) - atan2(OUT_RUN[1], OUT_RUN[0]))
BEND = degrees(atan2(KNUCKLE[1] - OUT_ROOT[1], KNUCKLE[0] - OUT_ROOT[0])) + TOE_IN
ACROSS = hypot(KNUCKLE[0] - KNEE[0], KNUCKLE[1] - KNEE[1])
_a, _b = on("in", SEAM_IN), on("out", SEAM_OUT)
SEAM = degrees(atan2(_a[0] - _b[0], _b[1] - _a[1]))  # seam normal, measured from +X


def print_cap(*, seated=False):
    """Put the open seam on the bed. The curved contact points upward."""
    x, y = on("in", SEAM_IN)
    return (
        cap(seated=seated)
        .translate((-x, -y, 0))
        .rotate((0, 0, 0), (0, 0, 1), -SEAM)
        .rotate((0, 0, 0), (0, 1, 0), -90)
    )


def tip_pose(fixed=False):
    x, y = on("in", SEAM_IN)
    pose = translate(x, y) @ rotate("z", radians(SEAM)) @ rotate("y", pi / 2)
    return rotate("x", pi) @ pose if fixed else pose


def coupon():
    """Crop a handle just behind the actual shoulder. Same print direction as both jaws."""
    return body().intersect(ahead(8.0)).clean().mirror("XZ")


def contact_parts(d):
    boot = print_cap()
    for link in ("hand", "hook"):
        d.add(
            "38_round_tip_TPU",
            link,
            boot,
            TPU,
            up="+Z",
            group="claw",
            pose=tip_pose(link == "hand"),
            note="Two identical sleeves. Print on the flat open seam. Turn one over before fitting.",
        )
    d.add(
        "00g_tip_fit",
        "test",
        coupon(),
        BLACK,
        up="+Z",
        group="check",
        note="Check one sleeve on the tongue first. Remove supports from both snap bumps.",
    )
