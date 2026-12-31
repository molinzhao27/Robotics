"""Articulated shells for the bend links, one rigid set per phalanx.

Three kinds of link carry a stator seat at their far end:
  cap    spread link, knuckle cap and clamp only
  wrap   proximal phalanx, long shell and a real palmar pad
  clip   middle phalanx, short shell whose clamp also grips the seat below
Tips have no seat. A soft cup and a snap-on back share the common tip post.
"""
from __future__ import annotations

from dataclasses import dataclass
from functools import lru_cache
from math import asin, cos, degrees, pi, radians, sin, sqrt, tan

import cadquery as cq
import numpy as np

from . import mounts
from .core import Part, place
from .mechanical_shell import (_blend, ARM_SIDE, BARREL, BRASS, FIT, GRIP, NAIL_WHITE, PETG, PETG_NAIL, SHELL_X, STEEL, TPU, WALL, WHITE, axial, block,
                               carve, corner, edge_radius, flip, insert, insert_pocket, largest, lips, loft, post, profile, screw,
                               seat_size, single, sleeve, soften)
from .skeleton import DIGITS, drive_frame, joints, lengths

COL_X, COL_R = -6.3, 2.6    # clamp column on the wire side of the bridge
JOIN_Z = -4.9               # the two halves meet here, level with the bridge
REVEAL = .12                # half of the hairline between them
SWEEP = 12.45               # parent-side limit for a child bridge at R 12.2
BACK = {"cap": 11.2, "clip": 11.2, "wrap": 15.0}
FLOOR = {"cap": -9.6, "clip": -9.6, "wrap": -9.4}
BLEND = 5.6
_LIMIT = {j.name: j.limits for j in joints()}


def _cap_angle(reach):
    """Knuckle cap end, from dorsal. A short child brings its column close."""
    outer = seat_size()[1] + FIT + WALL
    return 54. if reach is None else min(54., degrees(asin(min(1., (reach - COL_R - .8) / outer))))


def _ray(origin, angle, side):
    """Folding clearance: the palmar region below a line leaving the hinge."""
    reach = side*60
    return profile([(origin, 0), (origin + reach, -60*tan(radians(angle))), (origin + reach, -120), (origin, -120)])


@lru_cache(maxsize=16)
def _skin(span, kind, reach, lead, trail):
    """The complete wrapped sleeve before it is parted. Edges still sharp."""
    r0, floor = edge_radius(), FLOOR[kind]
    outer = sleeve(span, floor, 0., 5., BLEND)
    inner = sleeve(span, floor, WALL, 3., BLEND)
    phi = radians(_cap_angle(reach))
    ray = (span + 40*sin(phi), 40*cos(phi))
    ahead = profile([(span, 0), ray, (span + 60, ray[1]), (span + 60, -60), (span, -60)])
    cuts = [axial(span, BARREL + 1.), ahead, _ray(span, trail, -1)]
    if kind == "cap":   # the machined elbow rises through the proximal end
        cuts += [block(-30, 30, -10, 15.85, 5.6, 30), block(-30, 30, -10, 10.4, -30, 30),
                 block(-5.1, 30, -10, 15.85, -5, 30)]
    else:
        cuts += [axial(0, r0), _ray(0, lead, 1), block(-30, 30, -10, 9.6, 0, 30)]
    return outer, inner, cuts


@lru_cache(maxsize=16)
def back_shell(span, kind, reach, lead, trail):
    """Dorsal shell with full side walls, seat grip, clamp column and one hidden rib."""
    outer, inner, cuts = _skin(span, kind, reach, lead, trail)
    y = span - BACK[kind]
    # Between close hinges the side wall narrows to nothing. Stop it above that.
    z = 0. if kind != "cap" else 99.
    while z < 6. and span - sqrt((BARREL + 1.)**2 - z*z) - sqrt(edge_radius()**2 - z*z) < 1.4:
        z += .1
    below = block(-30, 30, -10, span + 40, -40, z if 0 < z < 6. else JOIN_Z + REVEAL)
    shell = carve(outer, inner, below, *cuts)
    shell = soften(shell)
    # Structure goes in after the edge blends, so bearing faces stay true. It ends
    # inside the wall: coincident skins make the booleans slow and fragile.
    core = sleeve(span, FLOOR[kind], .5, 4., BLEND)
    keep = cq.Compound.makeCompound([axial(span, BARREL + .5)])
    column = post(COL_X, y, JOIN_Z, 14 if kind != "cap" else 5.4, COL_R).intersect(core)
    if kind == "cap":
        ribs = [block(SHELL_X[0] + .3, COL_X, y - 2., y + 2.6, JOIN_Z + .3, 5.2)]
    else:
        ribs = [block(COL_X - .6, COL_X + .6, y - 4.2, y + 4.2, 6.8, 14).intersect(core).cut(axial(0, edge_radius() + .4))]
    if kind == "wrap":  # one stiffening hoop inside, never visible outside
        hoop = core.cut(sleeve(span, FLOOR[kind], WALL + 1., 2., BLEND))
        ribs.append(hoop.intersect(block(-30, 30, .46*span - .6, .46*span + .6, 6.4, 20)))
    body = shell.fuse(column, *[r.cut(keep) for r in (*ribs, *lips(span))]).clean()
    return single(body.cut(flip(insert_pocket()).translate((COL_X, y, JOIN_Z)))), y


@lru_cache(maxsize=16)
def palm_clamp(span, kind, reach, rest, lead, trail, tongue=False):
    """Palmar tray that closes the sleeve. rest is the underside of the bridge.

    tongue: a link without a bridge. The clamp hooks under the corner of the seat
    and leaves the output side of the yoke free.
    Returns clamp, screw land height and a captive TPU pad (proximal links only).
    The pad drops through a window from inside. Its flange is trapped under the bridge.
    """
    outer, inner, cuts = _skin(span, kind, reach, lead, trail)
    y, floor = span - BACK[kind], FLOOR[kind]
    above = block(-30, 30, -10, span + 40, JOIN_Z - REVEAL, 40)
    if kind == "wrap":
        tray = carve(outer, inner, above, *cuts)
    else:               # too short to hollow, so it bears directly on the bridge
        tray = carve(outer, above, *cuts, axial(0, SWEEP + .15), axial(span, seat_size()[1] + (.15 if tongue else .35)))
        if tongue:
            tray = carve(tray, block(-2.9, 30, -10, span - 9.6, -40, 40))
    tray = soften(tray)
    seat_z = JOIN_Z - 2.
    foot = [axial(0, BARREL + .7), axial(span, BARREL + .7), *[c for c in cuts if c.BoundingBox().zmin < -100]]
    foot = carve(post(COL_X, y, floor + .6, JOIN_Z, COL_R).intersect(outer), *foot)
    body = tray.fuse(foot)
    tools = [post(COL_X, y, seat_z - .1, 0, 1.2), post(COL_X, y, -20, seat_z, 2.15)]
    pad = None
    if kind == "wrap":
        lo, hi = SHELL_X
        ys = [v.Y for v in tray.Vertices() if v.Z < floor + .6]
        a, b = min(ys) + 1.6, max(ys) - 1.6
        x0, x1 = COL_X + COL_R + .5, hi - 2.6
        r = min(4., (b - a)/2 - .1)
        window = block(x0, x1, a, b, floor - 1, floor + WALL + 1.6, r)
        face = block(x0 + .1, x1 - .1, a + .1, b - .1, floor - .5, floor + WALL + .4, r - .1)
        face = face.fillet(.45, [e for e in face.Edges() if e.Center().z < floor - .49])
        flange = block(x0 - .4, x1 + .9, a - 1.1, b + 1.1, floor + WALL + .05, rest - .05, r).cut(
            post(COL_X, y, -20, 0, COL_R + .2))
        room = carve(outer, *cuts)
        pad = single(face.fuse(flange.intersect(sleeve(span, floor, WALL + .05, 3., BLEND)).intersect(room)).clean())
        body = body.cut(window)
    return largest(body.cut(*tools).clean()), y, seat_z, pad


def link_parts(joint, target, span, kind, reach=None, rest=-4.5, lead=0, trail=0, frame=None, tongue=False):
    frame = drive_frame(joint) if frame is None else frame
    shell, y = back_shell(span, kind, reach, lead, trail)
    clamp, _, seat_z, pad = palm_clamp(span, kind, reach, rest, lead, trail, tongue)

    def part(name, shape, material, process, color, **meta):
        return Part(f"plate_{joint}_{name}", joint, place(shape, frame), material, process, color,
                    "mechanical", {"joint": joint, "grips": f"{target} stator seat", **meta})
    yield part("back", shell, PETG, "print", WHITE, role="Dorsal shell and knuckle cap", wall_mm=WALL,
               bed="Dorsal face up, tree support inside only")
    yield part("clamp", clamp, PETG, "print", WHITE, role="Palmar half of the sleeve", bed="Parting face up")
    if pad is not None:
        yield part("pad", pad, TPU, "print", GRIP, role="Captive grip pad", bed="Flange down")
    at = (COL_X, y, JOIN_Z)
    yield part("insert", flip(insert()).translate(at), "Brass", "buy", BRASS, thread="M2x0.4",
               length_mm=4., outside_mm=3.2)
    yield part("screw", flip(screw(6.)).translate((COL_X, y, seat_z)), "Blackened alloy steel", "buy", STEEL,
               thread="M2x0.4", length_mm=6., drive="1.3 mm hex", head="Low socket, 3.8 x 1.2", grip_mm=2., engagement_mm=4.,
               torque_nm_max=.10)


# --- fingertips -----------------------------------------------------------

NAIL = 1.3


@dataclass(frozen=True)
class TipForm:
    """Long oval fingertip. nose is the plan length of the rounded front."""
    length: float
    side: tuple[float, float]
    nose: float
    power: float
    chin: float

    def at(self, y, inset=0.):
        """Section centre, half width, top, bottom and superellipse power at y."""
        lo, hi = self.side[0] + inset, self.side[1] - inset
        front, zn = self.length - inset, -1.2
        top, low = corner(FIT + WALL)[0] - inset, -8.8 + inset
        u = np.clip((y - front + self.nose)/self.nose, 0., 1.)
        v = np.clip((y - 8.)/(front - 13.), 0., 1.)
        b = np.clip((y - front + 5.)/5., 0., 1.)
        crown = top - 2.2*v**1.6
        s = np.clip((y - front + self.chin)/self.chin, 0., 1.)
        return ((lo + hi)/2, (hi - lo)/2*np.sqrt(1 - u**2.3), zn + (crown - zn)*(1 - b**2.5)**.4,
                zn - (zn - low)*(1 - s**2.5)**.4, self.power - .3*u, zn)

    def contains(self, points, inset):
        x, y, z = points[points[:, 1] > 12.6].T
        if y.max() >= self.length - inset - .05:
            return False
        c, w, up, dn, n, zn = self.at(y, inset)
        h = np.where(z > zn, up - zn, zn - dn)
        return bool(np.all((abs(x - c)/w)**n + (abs(z - zn)/h)**n <= 1.))

    def solid(self, inset=0.):
        front = self.length - inset
        y0 = max(front - self.nose, 9.)
        ys = [*np.linspace(4., y0, max(3, round((y0 - 4.)/2.)))[:-1],
              *[y0 + (front - y0)*sin(radians(t)) for t in (0, 14, 27, 39, 50, 60, 69, 77, 84)]]
        wires = []
        for y in ys:
            c, w, up, dn, n, zn = (float(q) for q in self.at(y, inset))
            pts = []
            for i in range(20):
                x, z = cos(pi*i/10), sin(pi*i/10)
                h = up - zn if z > 0 else zn - dn
                pts.append(cq.Vector(c + w*np.sign(x)*abs(x)**(2/n), y, zn + h*np.sign(z)*abs(z)**(2/n)))
            wires.append(cq.Wire.assembleEdges([cq.Edge.makeSpline(pts, periodic=True)]))
        return loft(wires)


def _fit_tip(length, side, hard, soft=()):
    """The most slender oval that still leaves material over every hard point.

    soft: a grip already on the core. The cup slips over it and needs less cover there.
    """
    def cloud(shapes):
        return np.array([v.toTuple() for s in shapes for v in s.tessellate(.1, .3)[0]])
    points, grip = cloud(hard), cloud(soft) if soft else None
    # Soft layer over the hard point nearest the skin, then the roundest outline.
    for margin in (.7, .55, .4):
        for power in (2.5, 2.8, 3.2, 3.7, 4.2, 4.8):
            for nose in np.arange(length - 9., 5., -.75):
                for chin in (12., 10., 8., 6.5, 5.):
                    form = TipForm(length, side, float(nose), power, chin)
                    if form.contains(points, margin) and (grip is None or form.contains(grip, .5)):
                        return form, margin
    raise ValueError("hard tip does not fit inside the soft outline")


def _nail_plan(length, side, digit="index", grow=0.):
    """Broad natural nail planform (~81-84% dorsal chord width, curved cuticle, 0.5 mm distal setback)."""
    w_frac = {"index": 0.83, "middle": 0.84, "ring": 0.83, "little": 0.81, "thumb": 0.81}.get(digit, 0.83)
    cx = 0.5 * (side[0] + side[1])
    half_w = 0.5 * (side[1] - side[0]) * w_frac + grow
    y_cut = max(12.2, length - 14.5) - grow
    y_tip = length - 0.55 + grow
    span = y_tip - y_cut
    w_prox = half_w * 0.90
    w_dist = half_w * 0.92
    pts = [
        (cx, y_cut),
        (cx + 0.55 * w_prox, y_cut + 0.04 * span),
        (cx + 0.92 * w_prox, y_cut + 0.14 * span),
        (cx + 0.99 * half_w, y_cut + 0.30 * span),
        (cx + half_w, y_cut + 0.52 * span),
        (cx + 0.98 * half_w, y_cut + 0.74 * span),
        (cx + 0.84 * w_dist, y_cut + 0.90 * span),
        (cx + 0.45 * w_dist, y_tip - 0.025 * span),
        (cx, y_tip),
        (cx - 0.45 * w_dist, y_tip - 0.025 * span),
        (cx - 0.84 * w_dist, y_cut + 0.90 * span),
        (cx - 0.98 * half_w, y_cut + 0.74 * span),
        (cx - half_w, y_cut + 0.52 * span),
        (cx - 0.99 * half_w, y_cut + 0.30 * span),
        (cx - 0.92 * w_prox, y_cut + 0.14 * span),
        (cx - 0.55 * w_prox, y_cut + 0.04 * span),
    ]
    wire = cq.Wire.assembleEdges([cq.Edge.makeSpline([cq.Vector(x, y, 4.5) for x, y in pts], periodic=True)])
    return cq.Solid.extrudeLinear(wire, [], (0, 0, 20.0))


def tip_parts(joint):
    """Soft one-piece cup round the hard tip, and the nail plate that locks it."""
    frame, digit = drive_frame(joint), joint.rsplit("_", 1)[0]
    length, back = lengths(digit)[2], np.linalg.inv(frame)
    if digit == "thumb":    # its owner adds a captive grip below the hard tip
        from . import thumb
        real = [p for p in thumb.build() if p.link == joint]
    else:
        real = mounts.terminal(joint, "finger")
    hard = {p.name: place(p.shape, back) for p in real}
    core = next(s for n, s in hard.items() if n.endswith("_tip"))
    rigid = [s for n, s in hard.items() if not n.endswith("_grip")]
    far = [s.BoundingBox() for s in rigid]
    ahead = [b for b in far if b.ymax > 10.]
    lo, hi = min(b.xmin for b in ahead), ARM_SIDE
    grips = [s for n, s in hard.items() if n.endswith("_grip")]
    side = (min(SHELL_X[0], lo - .5), hi + (1.55 if grips else 1.25))
    arms = [b for b in far if b.xmax > 8.]
    corner_y = max(b.ymax for b in arms)
    fit, cover = _fit_tip(length, side, rigid, grips)
    form, under = fit.solid(), fit.solid(NAIL)
    y = length - 6.

    def oval(a, z0, z1):
        return cq.Workplane("XY", origin=(0, y, z0)).ellipse(a, a - 1.).extrude(z1 - z0).val()
    # Trim the plain stock first, so the lofted skins meet each other only once.
    stock = largest(_nail_plan(length, side, digit).cut(axial(0, edge_radius())))
    plate = largest(largest(stock.intersect(form)).cut(under))
    plate = _blend(plate, .2, [e for e in plate.Edges() if e.Length() > 2.]) or plate
    stem = oval(4.0, 5.1, 20).intersect(form)
    bore = oval(2.82, 4., 5.66).fuse(oval(3.1, 5.62, 6.5))
    plate = single(plate.fuse(stem).cut(bore, block(-6, 6, y - .35, y + .35, 4., 7.2)).clean())
    # The cup is the rest of the oval: pad, nose, flanks and the bed below the nail.
    arm = block(5.8, hi + .12, 0, corner_y + .15, -4.75, 4.75, 0)
    heads = block(lo - .05, 0, 12.6, 17.5, -4.4, 4.4)
    seatbed = form.cut(fit.solid(NAIL + .05)).intersect(_nail_plan(length, side, digit, .12))
    cup = form.cut(axial(0, edge_radius()), seatbed, oval(4.15, 4.9, 20))
    cup = cup.cut(core, arm, heads, *grips)
    cup = largest(cup)
    meta = {"joint": joint, "retention": "Snap on the common 6 x 4 tip post, through the cup",
            "least_soft_cover_mm": cover, "nose_mm": fit.nose}
    yield Part(f"plate_{joint}_nail", joint, place(plate, frame), PETG_NAIL, "print", NAIL_WHITE, "mechanical",
               {**meta, "role": "Broad flush natural nail plate and lock", "bed": "Dorsal face up"})
    yield Part(f"plate_{joint}_cup", joint, place(cup, frame), TPU, "print", GRIP, "mechanical",
               {**meta, "role": "Soft fingertip, pad nose and both flanks", "bed": "Proximal face down"})


# Folding rays, degrees below the bone. Parent and child share 180 - limit.
def _rays(joint, share=.44):
    room = 180. - _LIMIT[joint][1] - 4.
    return min(share*room, 46.), min((1 - share)*room, 46.)


def build_digit(digit):
    a, b, _ = lengths(digit)
    if digit == "thumb":
        base = drive_frame("thumb_mcp").copy()
        base[:3, 3] -= 24.*base[:3, 1]
        return [*link_parts("thumb_cmc", "thumb_mcp", 24., "cap", trail=56., frame=base, tongue=True),
                *link_parts("thumb_mcp", "thumb_ip", b, "clip", lead=40, trail=_rays("thumb_ip")[0]),
                *tip_parts("thumb_ip")]
    spread, mcp, pip, dip = (f"{digit}_{s}" for s in ("spread", "mcp", "pip", "dip"))
    base = drive_frame(mcp).copy()
    base[:3, 3] = drive_frame(spread)[:3, 3]
    (t0, l1), (t1, l2), (t2, _) = _rays(mcp), _rays(pip), _rays(dip)
    return [*link_parts(spread, mcp, 24., "cap", trail=t0, frame=base),
            *link_parts(mcp, pip, a, "wrap", reach=b - BACK["clip"], rest=-5.4 if a > 35 else -4.5, lead=l1, trail=t1),
            *link_parts(pip, dip, b, "clip", lead=l2, trail=t2),
            *tip_parts(dip)]
