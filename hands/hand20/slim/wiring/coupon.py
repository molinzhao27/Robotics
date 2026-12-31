"""Full-size printed test of one flat joint crossing. No motor, unpowered.

python -m slim.wiring.coupon --out output/wiring-coupon      # little PIP

Print axes are (Y, -Z, -X) of the drive frame, so the motor back faces up.
The four parts print flat without supports. Pockets are for wires only.
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path

import cadquery as cq
import numpy as np

from slim.wiring import routes, shapes

JOINT = 'little_pip'
PLATE, ARM = 3., 6.
TOP = PLATE + ARM + .45           # tap face, X -10.05. The arm top is the bone face, X -9.60
ROOF = 1.20                       # wire layer plus running gap, X -11.25
BOSS_R, RING_R, SLIP = 8., 11.8, .25
WALL, ROW = .9, 3 * routes.PITCH + routes.OD + .12
STRIP = routes.CLAMP + routes.LAND
TRAVEL = 34.                      # base plate radius
POST_Y, POST_Z = 13.5, 11.6       # roof posts on the arm, outside the moving wires


def to_print(p):
    p = np.asarray(p, float)
    return np.stack((p[..., 1], -p[..., 2], -p[..., 0] - (routes.REAR + routes.TERM) + TOP), -1)


def _cyl(r, z0, z1, x=0., y=0.):
    return cq.Solid.makeCylinder(r, z1 - z0, (x, y, z0))


def _cheeks(box, dx=0.):
    """Two low walls that hold the row of four wires at one clamp."""
    (cy, cz), (t, n), half = box
    angle = np.degrees(np.arctan2(-t[1], t[0]))
    out = []
    for s in (1, -1):
        bar = cq.Workplane().box(STRIP, WALL, .7 + .2).translate((0, s * (ROW + WALL) / 2, TOP + .25))
        out.append(bar.rotate((0, 0, 0), (0, 0, 1), angle).translate((cy + dx, -cz, 0)).val())
    return out


def parts(joint=JOINT):
    first, second = routes.following(joint)
    T, r = routes._relative(joint, 0.), routes.route(joint)
    if not np.allclose(T[:3, 0], [1, 0, 0]):
        raise ValueError('Only crossings between parallel motors lie flat')
    span = T[1, 3]
    base = _cyl(TRAVEL, 0, PLATE).fuse(_cyl(BOSS_R, 0, TOP), *_cheeks(routes.out_strip(r)))
    marks = []
    for q in range(0, int(first.limits[1]) + 1, 10):
        long = 4. if q % 30 == 0 or q == first.limits[1] else 2.2
        m = cq.Workplane().box(long, .8, 1.2).translate((TRAVEL - long / 2, 0, PLATE))
        marks.append(m.rotate((0, 0, 0), (0, 0, 1), q).val())
    base = base.cut(*marks).clean()

    bar = cq.Solid.makeBox(span, 15., ARM, (0, -7.5, PLATE))
    arm = _cyl(RING_R, PLATE, PLATE + ARM).fuse(bar, _cyl(BOSS_R, PLATE, TOP, span))
    posts = [(POST_Y, s * POST_Z) for s in (1, -1)]
    ears = cq.Solid.makeBox(7., 2 * POST_Z + 6., ARM, (POST_Y - 3.5, -POST_Z - 3., PLATE))
    arm = arm.fuse(ears, *[_cyl(2.6, PLATE, TOP + ROOF, x, y) for x, y in posts],
                   *[_cyl(1.2, PLATE, TOP + ROOF + 1.4, x, y) for x, y in posts])
    pointer = cq.Workplane().polyline([(span + 7., -1.6), (TRAVEL - .5, 0), (span + 7., 1.6)]
                                      ).close().extrude(1.2).translate((0, 0, PLATE)).val()
    arm = arm.fuse(pointer).cut(_cyl(BOSS_R + SLIP, 0, 20)).fuse(*_cheeks(routes.in_strip(r), span)).clean()

    # Open frame at the outer limit of the 1.70 rear zone. Wires must never lift it.
    w = 2 * POST_Z + 6.
    roof = (cq.Workplane().box(span + 9., w, 1.6, centered=(False, True, False))
            .translate((-9., 0, 0)).edges('|Z').fillet(3.)
            .cut(cq.Workplane().pushPoints(posts).circle(1.4).extrude(5)))
    for x in np.arange(-6.5, span - 4., 6.):
        near_post = abs(x + 2.3 - POST_Y) <= 5.2
        width = 2 * POST_Z - 7. if near_post else w - 6.
        roof = roof.cut(cq.Workplane().box(4.4, width, 5).translate((x + 2.2, 0, 0)))

    # Straight channels with hard stops. Total length includes both clamped strips.
    lengths = [float(v) + 2 * STRIP for v in
               np.linalg.norm(np.diff(shapes._data()[f'{joint}.nodes'][0], axis=1), axis=2).sum(1)]
    board = cq.Workplane().box(max(lengths) + 8., 4 * 3. + 3., 3., centered=(False, True, False))
    for i, length in enumerate(lengths):
        board = board.cut(cq.Workplane().box(length, .9, 1.2, centered=(False, True, False))
                          .translate((3., (i - 1.5) * 3., 1.8)))
        # One to four dots past the stop name the wire.
        dots = [(length + 3.8 + .9 * k, (i - 1.5) * 3.) for k in range(i + 1)]
        board = board.cut(cq.Workplane(origin=(0, 0, 2.6)).pushPoints(dots).rect(.5, 1.6).extrude(1))
    return dict(base=base.Solids()[0], arm=arm.Solids()[0], roof=roof.val().Solids()[0],
                length_board=board.val().Solids()[0]), lengths


def clearances(joint=JOINT, steps=5):
    """Wire surface to the printed parts over the travel, roof in place."""
    solids, _ = parts(joint)
    roof = solids['roof'].translate((0, 0, TOP + ROOF))
    out = {}
    for q in np.linspace(*routes.following(joint)[0].limits, steps):
        x = to_print(shapes.crossing(joint, q))
        turn = lambda s: s.rotate((0, 0, 0), (0, 0, 1), float(q))
        wires = cq.Compound.makeCompound([cq.Edge.makeSpline([cq.Vector(*map(float, p)) for p in w[2:-2:2]])
                                          for w in x])
        out[float(q)] = {k: round(wires.distance(s) - routes.OD / 2, 3) for k, s in
                         (('base', solids['base']), ('arm', turn(solids['arm'])), ('roof', turn(roof)))}
    return out


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--out', type=Path, required=True)
    p.add_argument('--joint', default=JOINT)
    a = p.parse_args()
    a.out.mkdir(parents=True, exist_ok=True)
    solids, lengths = parts(a.joint)
    for name, s in solids.items():
        cq.exporters.export(cq.Workplane(s), str(a.out / f'{a.joint}_{name}.stl'), tolerance=.02)
        b = s.BoundingBox()
        print(name, 'valid', s.isValid(), f'{b.xlen:.1f} x {b.ylen:.1f} x {b.zlen:.1f}', f'{s.Volume()/1000:.2f} cm3')
    print('cut lengths', [round(v, 1) for v in lengths])
    print(json.dumps(clearances(a.joint)))
