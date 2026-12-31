"""Blind and through tap checks for the small Slim links. Reads the CAD, never changes it.

    python -m engineering.small_taps.small_taps [--figure]     from hands/hand20

Lengths mm, drive-local frames. Published inputs and their sources are in sources.json.
Limits marked "proposed" are drawing suggestions, not standards and not strength ratings.
"""
from __future__ import annotations

import argparse
import hashlib
import json
from functools import lru_cache
from math import radians, sqrt, tan
from pathlib import Path

import cadquery as cq

from slim import links, thumb
from slim.architecture import stack
from slim.profile import FINGERS, lengths

HERE = Path(__file__).parent
SOURCES = ('slim/links.py', 'slim/thumb.py', 'slim/tipshape.py', 'slim/architecture/stack.py',
           'slim/architecture/profile.json')
X0, SEAT = stack.SEAT_BACK, stack.SEAT_FRONT

# 6H limits (minor, pitch, major reference) and the P1 tap's pitch limit above basic.
THREAD = {'M1.6x0.35': dict(P=.35, D=1.6, D1=(1.221, 1.321), D2=(1.373, 1.458), Dref=1.736, p1=.025),
          'M2x0.4': dict(P=.40, D=2.0, D1=(1.567, 1.679), D2=(1.740, 1.830), Dref=2.148, p1=.025)}
LEAD_P = 1.5                         # tap chamfer, pitches
DRILL = (1.25, 1.30)
FULL = 2.60                          # proposed least full thread
DEPTH = (3.50, 4.10)                 # proposed full-diameter drill depth
SHIFT = .08                          # repo's assumed position plus profile error, not a shop capability
CENTRE = .80                         # external centre, about half the major diameter (rule of thumb)
MILL_LC = .46                        # flute length of the 3xD M1.6 thread mill


def point(d, angle=118.):
    return d / 2 / tan(radians(angle / 2))


def roots(name):
    """Outer radius of the cut thread: basic, then sharp V at the P1 tap limit and at the 6H limit."""
    t = THREAD[name]
    H = t['P'] * sqrt(3) / 2
    return {'CAD cylinder': t['D'] / 2, 'P1 tap, sharp V': (t['D2'][0] + t['p1'] + H) / 2,
            '6H reference major': t['Dref'] / 2, '6H limit, sharp V': (t['D2'][1] + H) / 2}


@lru_cache(maxsize=None)
def metal(digit, kind):
    joint = f'{digit}_{kind}'
    target = f"{digit}_{'pip' if kind == 'mcp' else 'dip'}"
    y, z = links._cheek_fixings(joint, target)
    return links._metal(joint, target), y, z


def filled(shape, y, z):
    """The link with one nominal tap hole plugged, so tools can be tested against real outer faces."""
    return shape.fuse(stack.axial(X0, X0 + links.TAP_DEPTH, .8, y, z)).clean()


def wall(solid, tool):
    """Least metal from a tool to any outer face but the entry plane. Negative means the tool is outside."""
    faces = [f for f in solid.Faces() if not (f.geomType() == 'PLANE' and f.BoundingBox(1e-3).xlen < 1e-3
                                              and abs(f.Center().x - X0) < 1e-3)]
    if tool.cut(solid).Volume() > 1e-6:
        return -1.
    return min(tool.distance(f) for f in faces)


def radial(solid, x, y, z, r):
    """Least metal around the hole in the plane at X alone."""
    cut = cq.Face.makePlane(80, 80, (x, y, z), (1, 0, 0)).intersect(solid)
    centre = cq.Vertex.makeVertex(x, y, z)
    return min(centre.distance(w) for f in cut.Faces() for w in f.Wires()) - r


def drilled(d, depth, y, z, angle=118.):
    c = cq.Solid.makeCone(d / 2, 0., point(d, angle), (X0 + depth, y, z), (1, 0, 0))
    return stack.axial(X0, X0 + depth, d / 2, y, z).fuse(c)


def behind(solid, x, y, z):
    """Solid metal ahead of a point on the hole axis."""
    line = cq.Edge.makeLine(cq.Vector(x + 1e-3, y, z), cq.Vector(40, y, z)).intersect(solid)
    return min(line.Edges(), key=lambda e: e.BoundingBox(1e-3).xmin).Length()


def blind(digit, kind):
    shape, y, z0 = metal(digit, kind)
    out = {}
    for z in (z0, -z0):
        s = filled(shape, y, z)
        out[f'z{z:+.2f}'] = dict(
            y=y, beside_seat=min(radial(s, x, y, z, .8) for x in (X0 + .01, -.5, SEAT - .01)),
            past_seat=min(radial(s, x, y, z, .8) for x in (SEAT + .01, X0 + links.TAP_DEPTH)),
            # Shorter drills lie inside this one, so its wall and breakout test cover them all.
            deepest_drill_wall=wall(s, drilled(DRILL[1], 4.5, y, z)),
            behind_point={f'{d:.2f}': behind(s, X0 + d + point(DRILL[1]), y, z) for d in (3.2, *DEPTH, 4.5)})
    return out


def thread_cases():
    """little_pip side wall for each thread root, centred and with the axis moved toward the face."""
    shape, y, z = metal('little', 'pip')
    s = filled(shape, y, z)
    face = float(lengths('little')[1]) - links.GAP
    return {k: dict(radius=r, wall=wall(s, stack.axial(X0, X0 + FULL, r, y, z)), moved=face - y - r - SHIFT)
            for k, r in roots('M1.6x0.35').items()}


def depth_demand(full=FULL):
    """Least full-diameter drill depth each published rule or tool asks for."""
    P = THREAD['M1.6x0.35']['P']
    lead, cone = LEAD_P * P, point(DRILL[0], 140.)
    return {'tap end only, no clearance': full + lead,
            'flat-ended tap, one pitch clear (Kennametal)': full + lead + P,
            'external centre 0.80, one pitch clear, 118 deg drill': full + lead + CENTRE + P - point(DRILL[0]),
            'external centre 0.80, one pitch clear, 140 deg drill': full + lead + CENTRE + P - cone,
            'external centre 0.80, one pitch clear, no credit for the drill point': full + lead + CENTRE + P,
            'one pitch plus 1 mm (Tapmatic)': full + lead + P + 1.,
            'thread mill, tip at most one flute length ahead': full + MILL_LC}


def screws():
    """Cheek screw in the metal: length under head minus printed floor."""
    rows = {}
    for label, L, floor in (('least', 3.80, 2.00), ('nominal', 4.00, 1.80), ('deepest accepted', 4.10, 1.60),
                            ('4.10, floor 0.26 thin', 4.10, 1.54), ('4.24, rejected by the sort', 4.24, 1.54)):
        e = L - floor
        rows[label] = dict(length=L, floor=floor, engaged=e, pitches=e / .35, tip_x=X0 + e, spare_full_thread=FULL - e)
    return rows


def through():
    """Edge left at the exit face of the through taps, and room for the tap to run out."""
    L = lengths('little')[2]
    out = {}
    for name, shape, holes, z, thread in (
            ('little_dip_link', links._distal('little_dip', L), [(s * links.TIP_SCREW_X, links._tip_screw_y(L)) for s in (-1, 1)],
             -links.TONGUE_Z, 'M1.6x0.35'),
            ('thumb_ip_blade', thumb._blade(), thumb._SCREWS, thumb._BLADE_Z[0], 'M2x0.4')):
        r0 = THREAD[thread]['D'] / 2
        for x, y in holes:
            face = min((f for f in shape.Faces() if f.geomType() == 'PLANE' and abs(f.Center().z - z) < 1e-4
                        and f.normalAt().z < -.99), key=lambda f: f.distance(cq.Vertex.makeVertex(x, y + r0 + .05, z)))
            edge = face.outerWire().distance(cq.Vertex.makeVertex(x, y, z))
            lane = cq.Solid.makeCylinder(r0 * 1.1, 6., (x, y, z - .01), (0, 0, -1))
            out[f'{name} x{x:+.1f}'] = dict(thread=thread, exit_edge={k: edge - r for k, r in roots(thread).items()},
                                            runout_blocked_mm3=shape.intersect(lane).Volume())
    return out


def coating():
    """Coating that closes a P1-tapped thread below the basic pitch diameter (4x growth, half the coat grows)."""
    lo, hi = .010, THREAD['M1.6x0.35']['p1']
    return dict(growth_per_surface_um=[lo / 4 * 1e3, hi / 4 * 1e3], coating_um=[lo / 2 * 1e3, hi / 2 * 1e3])


def evaluate():
    root = HERE.parents[1]
    return dict(status='BUILD HOLD. Nominal CAD and published tool data. Nothing cut or tested.',
                sources={p: hashlib.sha256((root / p).read_bytes()).hexdigest() for p in SOURCES},
                proposed=dict(full_thread_min=FULL, drill_depth=DEPTH, drill_diameter=DRILL),
                blind={f'{d}_{k}_link': blind(d, k) for d in FINGERS for k in ('mcp', 'pip')},
                little_pip_thread=thread_cases(), depth_demand=depth_demand(), cheek_screw=screws(),
                through=through(), coating=coating())


def tidy(v):
    if isinstance(v, dict):
        return {k: tidy(x) for k, x in v.items()}
    if isinstance(v, (list, tuple)):
        return [tidy(x) for x in v]
    return round(v, 4) + 0. if isinstance(v, float) else v


if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('--figure', action='store_true')
    if ap.parse_args().figure:
        from engineering.small_taps.figure import draw
        draw(HERE / 'sections.png')
    else:
        (HERE / 'results.json').write_text(json.dumps(tidy(evaluate()), indent=1) + '\n')
