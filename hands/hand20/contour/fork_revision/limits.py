"""Fit limits for the glove: how far the revised hard parts sit inside pure scaled Panel A, and what is left outside.

    python -m contour.fork_revision.limits --brep DIR --out fit_limits.json

DIR holds the unchanged cable parts of each finger in the DIP frame, as `<digit>__c03_<digit>_<part>.brep`.
"""
from __future__ import annotations
import argparse, json
from pathlib import Path
import cadquery as cq
import numpy as np
from . import parts as P
from .form import C, FINGERS, SPLIT, Cover, cap_end, cap_station, fork_station
from .walls import mesh

KEPT = ('tension_screw', 'side_plate')
START = 8.0                            # the DIP wheel and cheeks behind this belong to the unchanged knuckle


def points(shape, n=25000):
    m = mesh(shape, .02, .1); q = np.vstack([m.vertices, m.sample(n, seed=4)]); return q[q[:, 1] >= START]


def side_relief(d, q, need=.60):
    """Smallest smooth sideways swell, on the +X side only, that gives every kept part `need` of cover."""
    c = Cover(d); lo = 0.
    y0, sig = 14.2, 2.6
    for a in np.arange(0, 1.2, .02):
        p = q.copy(); p[:, 0] -= np.where(p[:, 0] > 0, a * np.exp(-((p[:, 1] - y0) / sig) ** 2), 0)
        if c(p).min() >= need: return dict(side='+X local (gear and tensioner side)', amplitude_mm=round(float(a), 2), centre_y_mm=y0, sigma_mm=sig, law='a*exp(-((y-y0)/sigma)^2)')
    return None


def digit(d, brep):
    c, alt = Cover(d), Cover(d, 2.18, 2.05); out = {}
    shapes = {'distal_fork': P.fork(d).val(), 'distal_tip': P.cap(d).val(), 'tip_screw': P.screw().val()}
    shapes |= {k: cq.Shape.importBrep(str(brep / f'{d}__c03_{d}_{k}.brep')) for k in KEPT}
    pts = {k: points(s) for k, s in shapes.items()}
    for k, q in pts.items():
        m = c(q); i = int(m.argmin()); out[k] = dict(cover_mm=round(float(m[i]), 3), at_xyz=q[i].round(2).tolist(), cover_other_section_mm=round(float(alt(q).min()), 3))
    ys = np.r_[np.arange(8, SPLIT, .8), SPLIT, np.linspace(SPLIT + .4, cap_end(d) - .05, 12)]; rows = []
    for y in ys:
        s = cap_station(d, float(y)); o = C.pure_panel_a_outer_station(d, float(y))
        rows.append([round(float(v), 3) for v in (y, s[0], s[1], s[3], s[4], *o)])
    return dict(L3_mm=C.DIGIT_L3[d], hard_end_y_mm=cap_end(d), cover=out, side_relief_for_0p60=side_relief(d, np.vstack([pts[k] for k in KEPT])),
                station_columns=['y', 'hard_z_dorsal', 'hard_z_palmar', 'hard_half_width', 'hard_x_offset', 'panelA_z_dorsal', 'panelA_z_palmar', 'panelA_half_width'], stations=rows)


def main():
    a = argparse.ArgumentParser(); a.add_argument('--brep', type=Path, required=True); a.add_argument('--out', type=Path, required=True); a.add_argument('--digits', nargs='*', default=FINGERS); o = a.parse_args()
    r = {d: digit(d, o.brep) for d in o.digits}
    o.out.write_text(json.dumps(dict(schema='contour.fork_revision.fit_limits.v1', frame='DIP link, canonical hand: +Y distal, +Z dorsal, +X tensioner side; index, middle, ring are X mirrored in the hand',
        cover='distance along the surface normal from the hard part to pure length-scaled Panel A, positive inside, measured from y = 8 mm to the tip',
        screw_access=dict(axis='+Z', x=0, y=P.SCREW_Y, pocket_diameter=2 * P.POCKET_R, key='1.5 mm hex', head_top_z=P.SEAT + P.HEAD_K), digits=r), indent=1))
    for d, v in r.items(): print(d, {k: x['cover_mm'] for k, x in v['cover'].items()}, v['side_relief_for_0p60'])


if __name__ == '__main__': main()
