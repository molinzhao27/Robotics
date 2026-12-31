"""Can the thin tap wall on little_pip_link be fixed locally? In-memory study, no source CAD is changed.

    python -m engineering.small_taps.little_wall.little_wall [--scan GROUP | --figure]     from hands/hand20

Lengths mm, little_pip drive frame (+X output, +Y distal, +Z dorsal). Geometry only: no strength,
heat or shop capability is rated here.
"""
from __future__ import annotations

import argparse
import hashlib
import json
from functools import lru_cache
from math import hypot, sqrt
from pathlib import Path

import cadquery as cq

from engineering.small_taps import small_taps as taps
from slim import drives, links
from slim.architecture import stack
from slim.profile import lengths

HERE = Path(__file__).parent
JOINT, NEXT = 'little_pip', 'little_dip'
SPAN = float(lengths('little')[1])
Y, Z = links._cheek_fixings(JOINT, NEXT)
END = SPAN - links.GAP                # flat end face of the body above the seat
SEAT, ENTRY = stack.SEAT_FRONT, stack.SEAT_BACK
EAR_FRONT = stack.I['stator_ear_x'][1]
R6H = taps.roots('M1.6x0.35')['6H limit, sharp V']
PAD_R, FILLET, TOP = 1.70, 1.00, 2.05  # pad radius about the tap, blend radius, pad height in X
MIN_GAP = .40                          # smallest nominal gap already used between this body and the motor


def pad_outline(r=PAD_R, f=FILLET, z0=Z, back=.30):
    """Closed YZ wire: arc about the tap, two concave blends into the end face, closed inside the body."""
    c = END + f - Y
    w = sqrt((r + f) ** 2 - c ** 2)                       # blend centres at z0 +- w
    ty, tz = Y + c * r / (r + f), w * r / (r + f)         # arc to blend tangent points
    uy, uz = Y + c, w
    n = hypot(ty - uy + (END - uy), tz - uz)              # mid blend point, along the bisector
    my, mz = uy + f * (ty - uy + END - uy) / n, uz + f * (tz - uz) / n
    w0 = cq.Workplane('YZ', origin=(SEAT, 0, 0)).moveTo(END - back, z0 - w).lineTo(END, z0 - w)
    return (w0.threePointArc((my, z0 - mz), (ty, z0 - tz)).threePointArc((Y + r, z0), (ty, z0 + tz))
            .threePointArc((my, z0 + mz), (END, z0 + w)).lineTo(END - back, z0 + w).close())


@lru_cache(maxsize=None)
def current():
    return links._metal(JOINT, NEXT)


@lru_cache(maxsize=None)
def candidate(r=PAD_R, top=TOP):
    """Current link plus one pad per tap, with the tap holes cut again."""
    pads = [pad_outline(r, z0=s * Z).extrude(top - SEAT).val() for s in (-1, 1)]
    holes = [stack.axial(ENTRY - .1, ENTRY + links.TAP_DEPTH, .8, Y, s * Z) for s in (-1, 1)]
    return links._solid(current().fuse(*pads).cut(*holes))


@lru_cache(maxsize=None)
def added(r=PAD_R, top=TOP):
    return candidate(r, top).cut(current())


@lru_cache(maxsize=None)
def motor(sweep=0.):
    """Next motor's fixed body in its seat. With `sweep` it also fills its straight way in from +X."""
    s = drives.local_shapes()['stator'].translate((0, SPAN, 0))
    if not sweep:
        return s
    flat = [cq.Face.makeFromWires(f.outerWire()) for x in (1.5, 5.) for f in
            cq.Face.makePlane(60, 60, (x, SPAN, 0), (1, 0, 0)).intersect(s).Faces()]
    rows = [cq.Solid.extrudeLinear(f, cq.Vector(sweep, 0, 0)) for f in flat]
    return cq.Compound.makeCompound([s, *rows])


def wall(solid, x, r, y=Y, z=Z):
    """Least metal around a round tool in the plane at X, with the tap hole itself plugged."""
    return taps.radial(taps.filled(solid, y, z), x, y, z, r)


def pad_choice():
    """Wall gained against room left to the motor, seated or sliding in."""
    out = {}
    for r in (1.5, 1.6, 1.7, 1.8, 1.9):
        out[f'{r:.2f}'] = dict(wall_6H=r - R6H, motor_gap=added(r).distance(motor(30.)),
                               volume_mm3=added(r).Volume())
    return out


def tap_root(x, full, root, bore=.65, lead=taps.LEAD_P * .35):
    """Cut radius at X for a tap whose chamfer runs from the thread root down to the drill."""
    past = x - (ENTRY + full)
    return root if past <= 0 else max(bore, root - (root - bore) * past / lead)


@lru_cache(maxsize=None)
def moved(d):
    """Metal and cheek with both screws moved `d` toward the own drive."""
    keep = links._cheek_fixings
    links._cheek_fixings = lambda a, b: (Y - d, Z) if (a, b) == (JOINT, NEXT) else keep(a, b)
    try:
        return links._metal(JOINT, NEXT), links._cheek(JOINT, NEXT)
    finally:
        links._cheek_fixings = keep


def floor_wall(cheek, y):
    """Least printed plastic around the 1.80 screw hole in the clamping floor."""
    x = ENTRY - links.FLOOR / 2
    cut = cq.Face.makePlane(80, 80, (x, y, Z), (1, 0, 0)).intersect(cheek)
    c = cq.Vertex.makeVertex(x, y, Z)
    rows = sorted(e.distance(c) for f in cut.Faces() for w in f.Wires() for e in w.Edges())
    return next(v for v in rows if v > .91) - .9


def options():
    """Wall past the seat face at the 6H limit. That number is also the total error each option can absorb."""
    x = SEAT + 1e-3
    bare = END - Y
    out = {'as drawn, 2.60 full thread': dict(wall=wall(current(), x, tap_root(x, 2.6, R6H)), changes='none'),
           'tap, full thread stopped at 2.40': dict(wall=bare - tap_root(x, 2.4, R6H), changes='process',
                                                    screw_spare=2.4 - 2.5),
           'thread mill, full thread stopped at 2.50': dict(wall=bare - .65, changes='process', screw_spare=2.5 - 2.5)}
    for d in (.2, .3, .4):
        m, c = moved(d)
        out[f'screws moved {d:.2f} back'] = dict(
            wall=wall(m, x, R6H, Y - d), changes='link, printed cheek and screw stations',
            cheek_floor=floor_wall(c, Y - d), own_side=wall(m, SEAT - .01, R6H, Y - d))
    out['local pad'] = dict(wall=wall(candidate(), x, R6H), changes='link only')
    for v in out.values():
        v['with_0.08_error'] = v['wall'] - taps.SHIFT
    return out


def checks():
    a, b = current(), candidate()
    low, high = a.BoundingBox(), b.BoundingBox()
    seat = cq.Face.makePlane(80, 80, (SEAT - .5, SPAN, 0), (1, 0, 0)).intersect(stack.seat().translate((0, SPAN, 0)))
    outer = cq.Face.makeFromWires(max(seat.Faces(), key=lambda f: f.Area()).outerWire())
    shadow = cq.Solid.extrudeLinear(outer.translate(cq.Vector(-20, 0, 0)), cq.Vector(60, 0, 0))
    x = SEAT + 1e-3
    return dict(valid=b.isValid(), solids=len(b.Solids()), removed_mm3=a.cut(b).Volume(), added_mm3=added().Volume(),
                box_change=max(abs(getattr(low, k) - getattr(high, k)) for k in ('xmin', 'xmax', 'ymin', 'ymax', 'zmin', 'zmax')),
                outside_seat_outline_mm3=added().cut(shadow, a).Volume(),
                below_ear_front=EAR_FRONT - TOP, own_keepout_overlap_mm3=added().intersect(links.own_keepout()).Volume(),
                child_zone_axial_gap=links.STEP - TOP, drill_wall_above_pad=END - Y - .65,
                wall={k: dict(before=wall(a, x, r), after=wall(b, x, r)) for k, r in taps.roots('M1.6x0.35').items()},
                cutter=cutter())


def cutter(d=1.60, n=120, off=None):
    """A straight end mill from +X along the pad edge, on the seat face, against the finished link."""
    b, hit = candidate(), 0.
    edge = pad_outline().val().offset2D(d / 2 + .005 if off is None else off)[0]
    tools = [stack.axial(SEAT + .005, 25., d / 2, p.y, p.z) for i in range(n)
             for p in [edge.positionAt(i / n)] if p.y > END + d / 2]
    for t in tools:
        hit = max(hit, t.intersect(b).Volume())
    near = cq.Solid.makeBox(20, 1., 5., (SEAT, END - 1., Z - 2.5)).intersect(current())
    return dict(diameter=d, positions=len(tools), clash_mm3=hit, wall_height=near.BoundingBox(1e-3).xmax - SEAT)


NEAR = 3.                              # the scan reports solids closer than this


def apart(a, b):
    """Largest gap between two boxes along any axis."""
    return max(max(getattr(a, f'{k}min') - getattr(b, f'{k}max'), getattr(b, f'{k}min') - getattr(a, f'{k}max'))
               for k in 'xyz')


GROUPS = ('mechanism', 'pip_cover', 'mcp_cover', 'tip_cover')


def group(name):
    """Neutral world solids near this link. Covers are slow to build, so each is its own group."""
    from slim import mechanical_digits as covers
    if name == 'mechanism':
        return [*links.phalanx('little_mcp', JOINT)[:2], *links.phalanx(JOINT, NEXT)[1:],
                *links.terminal(NEXT), *[p for p in drives.build() if p.name.startswith(('drive_little_pip', 'drive_little_dip'))]]
    return covers.tip_parts(NEXT) if name == 'tip_cover' else covers.phalanx_parts(
        *((JOINT, NEXT) if name == 'pip_cover' else ('little_mcp', JOINT)))


def scan(which='mechanism', shape=None):
    """Exact distance from the added metal to one group of little-finger solids through both joints.

    Only faces near the metal are measured. A point test catches metal buried inside a solid.
    """
    from handcad.core import place
    from qualification.slim import coupon
    from slim import electronics
    from slim.profile import delta, drive_frame, joints
    import numpy as np

    lim = {j.name: j.limits for j in joints()}
    F = drive_frame(JOINT)
    parts = group(which)
    shape, best = shape or added(), {}
    box = shape.BoundingBox()
    inside = [s.Center() for s in shape.Solids()]

    def test(name, s, q):
        if apart(s.BoundingBox(), box) > NEAR:
            return
        faces = [f for f in s.Faces() if apart(f.BoundingBox(), box) <= NEAR]
        buried = any(v.isInside(c) for v in s.Solids() for c in inside)
        if not faces and not buried:
            return
        g = 0. if buried else shape.distance(cq.Compound.makeCompound(faces))
        if g <= NEAR and (name not in best or g < best[name]['gap']):
            best[name] = dict(gap=g, overlap_mm3=shape.intersect(s).Volume() if g < 1e-6 else 0., pose=q)

    runs = [{JOINT: 0., NEXT: float(a)} for a in np.arange(lim[NEXT][0], lim[NEXT][1] + .1, 5)]
    runs += [{JOINT: float(a), NEXT: 0.} for a in np.arange(lim[JOINT][0], lim[JOINT][1] + .1, 10)]
    for q in runs:
        D = delta(q)
        back = np.linalg.inv(D[JOINT] @ F)
        for p in parts:
            if p.link != JOINT or q == runs[0]:
                test(p.name, place(p.shape, back @ D[p.link]), q)
    out = dict(poses=len(runs), solids=[p.name for p in parts], nearest=best)
    if which != 'mechanism':
        return out
    wires = 0
    for q in (runs[0], *runs[4:17:4], {JOINT: 110., NEXT: 80.}):
        back = np.linalg.inv(delta(q)[JOINT] @ F)
        for p in electronics.build(q):
            if 'little' in p.name:
                wires += 1
                test(p.name, place(p.shape, back), q)
    cup = coupon.cup().BoundingBox()
    return dict(out, wire_solids_checked=wires, motor_seated=shape.distance(motor()), motor_sliding_in=shape.distance(motor(30.)),
                ear_screw_lanes=min(shape.distance(t.translate((0, SPAN, 0))) for t in stack.seat_tools().Solids()),
                centring_cup_axial_gap=cup.xmin - box.xmax)


def evaluate():
    root = HERE.parents[2]
    files = (*taps.SOURCES, 'slim/drives.py', 'engineering/small_taps/small_taps.py')
    return dict(status='BUILD HOLD. Study geometry only. Not in the CAD, drawings or any order.',
                sources={p: hashlib.sha256((root / p).read_bytes()).hexdigest() for p in files},
                pad=dict(radius=PAD_R, fillet=FILLET, top_x=TOP, height=TOP - SEAT),
                pad_choice=pad_choice(), options=options(), checks=checks())


if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('--scan', choices=GROUPS)
    ap.add_argument('--figure', action='store_true')
    a = ap.parse_args()
    if a.figure:
        from engineering.small_taps.little_wall.figure import draw
        draw(HERE / 'sections.png')
    else:
        path = HERE / ('scan.json' if a.scan else 'results.json')
        data = {**(json.loads(path.read_text()) if path.exists() else {}), a.scan: scan(a.scan)} if a.scan else evaluate()
        path.write_text(json.dumps(taps.tidy(data), indent=1) + '\n')
