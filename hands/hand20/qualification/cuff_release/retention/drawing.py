"""One sheet: the parts pulled apart, a section through the groove and the thumb side with both cord ends.

python -m qualification.cuff_release.retention.drawing --out sheet.png
Palm, collar and screws are the real solids. Skirt and cord are nominal, and the skirt's run to its bond is drawn, not solved.
"""
from __future__ import annotations
import argparse
from pathlib import Path
import numpy as np
import trimesh
from matplotlib import pyplot as plt
from matplotlib.patches import Rectangle
from shapely.geometry import LineString
from slim import palm as SP
from .. import collar as C, flex as F
from ..proof import INK, cut, fill
from . import layout as L

SKIRT_INK, PALM_STRIP, KNOT_INK = '#7FA66A', '#B7C98A', '#8E5AA8'
RUN = ((-3.3, 1.625), (.15, 1.625), (2., 3.35), (3.45, 3.35), (7., .8), (8.2, .8))       # Y and depth inside the 60 x 29 outline of the drawn skirt


def strip(part, n=700):
    """Drawn strip from its cord edge to the bond, with the screw openings and the thumb-side cut-back."""
    a, b = L.run(part); u, G = L.groove(); s = np.linspace(a, b, n); P = np.c_[[np.interp(s, u, G[:, i]) for i in (0, 1)]].T; t = np.gradient(P, axis=0); t /= np.linalg.norm(t, axis=1)[:, None]; out = np.c_[-t[:, 1], t[:, 0]]
    y = np.unique(np.r_[np.linspace(-3.3, 8.2, 47), 3.]); d = np.interp(y, *np.array(RUN).T); V = np.array([[(p[0] + o[0] * (L.INSET - k), h, p[1] + o[1] * (L.INSET - k)) for p, o in zip(P, out)] for h, k in zip(y, d)]).reshape(-1, 3)
    q = np.array([(i * n + j, i * n + j + 1, (i + 1) * n + j + 1, (i + 1) * n + j) for i in range(len(y) - 1) for j in range(n - 1)]); c = V[q].mean(1); keep = np.ones(len(q), bool)
    if part == 'palm':
        for x, _ in SP.CUFF_XY: keep &= ~((abs(c[:, 0] - x) < 4.5) & (c[:, 1] > C.GROOVE[1]) & (c[:, 1] < 6.))
        z = P[q[:, 0] % n, 1]; keep &= ~((c[:, 0] < -15) & (c[:, 1] > L.CUT_BACK[0]) & (z > L.CUT_BACK[1]))
    q = q[keep]; f = np.r_[q[:, :3], q[:, [0, 2, 3]]]; return V, np.r_[f, f[:, ::-1]]


def dim(a, p, q, text, off=(0, 0), at=.5, **kw):
    a.annotate('', p, q, arrowprops=dict(arrowstyle='<->', lw=1.1, color='#111', shrinkA=0, shrinkB=0), zorder=20)
    m = np.array(p) * (1 - at) + np.array(q) * at + off; a.text(*m, text, fontsize=11, zorder=21, bbox=dict(fc='white', ec='none', pad=1, alpha=.9), **{**dict(ha='center', va='center'), **kw})


def note(a, text, at, to, **kw): a.annotate(text, to, at, fontsize=11, ha=kw.pop('ha', 'center'), va='center', zorder=22, bbox=dict(fc='white', ec='none', pad=1, alpha=.9), arrowprops=dict(arrowstyle='-', lw=.9, color='#111', shrinkA=2, shrinkB=0), **kw)


def outline(m, x):
    """Outline of a mesh seen along X, only the part between two x."""
    from shapely.geometry import Polygon
    from shapely.ops import unary_union
    k = m.slice_plane((x[0], 0, 0), (1, 0, 0)).slice_plane((x[1], 0, 0), (-1, 0, 0)); q = [Polygon(t[:, 1:]) for t in k.triangles]; g = unary_union([p.buffer(1e-3) for p in q if p.area > 1e-6]); return list(getattr(g, 'geoms', [g]))


def exploded(a, m):
    """Cloth and cord moved toward the arm, the collar toward the little finger, which is the way it goes on."""
    from render import Scene, view
    w, h = 1700, 930; s = Scene(view((-.42, -.62, .66), (0, 1., 0)), 8.4, (w, h), (0, 0)); R = s.R; sheet, cord, side = np.array((0, -50., 0)), np.array((0, -73., 0)), np.array((84., 0, 0))
    s.o = np.array([s.w / 2, s.h / 2]) - np.array([1, -1]) * (R[:2] @ np.array([34., -26., 0])) * s.k
    def add(v, f, c, d=0.): s.add(np.asarray(v) + d, np.asarray(f), c)
    keep = m['palm_frame'].slice_plane((0, 14, 0), (0, -1, 0), cap=False); add(keep.vertices, keep.faces, INK['palm']); add(m['seat'].vertices, m['seat'].faces, '#9AA3A9')
    for n, c in (('back', SKIRT_INK), ('palm', PALM_STRIP)): add(*strip(n), c, sheet)
    for n in ('cord', 'end_upper', 'end_lower'): add(m[n].vertices, m[n].faces, INK['cord'], cord)
    add(m['collar'].vertices, m['collar'].faces, INK['collar'], side)
    for q in m['screws']: add(q.vertices, q.faces, INK['screw'], side + (0, 0, -16))
    a.imshow(s.image()); a.axis('off'); a.set_title('Parts pulled apart, seen from the arm. The skirt arrives with the glove, the cord goes in afterward', fontsize=13)
    at = lambda p, d=0.: tuple(s.project(np.array([p]) + d)[0, :2] / s.ss)
    def tag(t, p, d, o): q = at(p, d); note(a, t, (q[0] + o[0], q[1] + o[1]), q)
    q, e = at((36, -.3, 0)), at((52, -.3, 0)); a.annotate('', q, e, arrowprops=dict(arrowstyle='-|>', lw=2.4, color=INK['collar'], mutation_scale=22))
    tag('palm, unchanged', (-29, -18, 5.), 0., (-190, 20)); tag('cord groove', (12, -2.6, 13.), 0., (230, -60)); tag('thumb-side key slot', (-28.5, -1.5, 0), 0., (-190, 40)); tag('BACK strip', (22, 4, 14.), sheet, (190, 30)); tag('PALM strip', (27.5, 2, -7), sheet, (190, 40))
    tag('0.8 mm cord, one piece', (24, -2.6, 12), cord, (130, 75)); tag('both ends at the thumb', (-28.2, 4., -6.4), cord, (-190, 50)); tag('collar, unchanged. Goes on last,\nfrom the little-finger side', (0, 3, 14.), side, (60, -100)); tag('two existing screws,\nfrom the palm side', (16, 2.5, -30.), side, (130, 90))


def section(a, m):
    for n, c in (('palm_frame', INK['palm']), ('collar', INK['collar'])): fill(a, cut(m[n], 0, 0.), c)
    top = C.H / 2; y, d = np.array(RUN).T; a.plot(y, top - d, color=SKIRT_INK, lw=0, zorder=4); fill(a, [LineString(np.c_[y, top - d]).buffer(L.SKIRT / 2, cap_style=2)], SKIRT_INK, 5)
    fill(a, cut(m['cord'], 0, 0.), INK['cord'], 6); z = L.Z_CORD; r = L.CORD / 2; hi, lo = top - L.FACE, z - r
    for k in L.NEEDLE: a.plot([k, k], [lo - .05, hi + .1], color='#C0392B', lw=1.6, zorder=8)
    a.plot([L.NEEDLE[0], L.NEEDLE[1]], [hi + .1] * 2, color='#C0392B', lw=1.6, zorder=8); a.plot([L.NEEDLE[0], L.Y_CORD, L.NEEDLE[1]], [lo - .05] * 3, color='#C0392B', lw=1.6, zorder=8)
    a.set(xlim=(-5.4, 9), ylim=(9.3, 16.2), aspect='equal', xlabel='Y, mm (fingers to the right)', ylabel='Z, mm'); a.set_title('Section at the middle of the back, x 0', fontsize=13)
    dim(a, (C.GROOVE[0], 11.0), (C.GROOVE[1], 11.0), '1.7', (0, -.32)); dim(a, (-3.62, top - C.FLOOR_IN), (-3.62, top - C.HOLD), '1.55', (-.75, 0)); dim(a, (-.75, top - C.NECK_IN), (-.75, top - C.RIM), '0.55 slot', (1.2, .28)); dim(a, (L.Y_CORD, 15.0), (L.BOND_Y, 15.0), f'{L.BOND_Y - L.Y_CORD:.1f} free height', (0, .3))
    note(a, '0.8 cord, palm side of the raw edge', (1.1, 9.75), (L.Y_CORD, z)); note(a, 'zigzag over the cord,\nneedle rows Y -3.2 and -2.0', (-2.7, 15.65), (L.NEEDLE[0], hi)); note(a, 'one layer, 0.25', (3.4, 12.1), (2.8, top - 3.35)); note(a, 'bond to the inside\nof the glove, Y 7 to 8', (7.2, 12.3), (7.5, top - .9))


def thumb(a, m):
    """Seen from outside the thumb side."""
    fill(a, cut(m['palm_frame'], 0, -28.1), INK['palm'], 1); fill(a, outline(m['seat'], (-32.5, -27.)), '#B9C0C5', 2)
    for part, c, sg in (('back', SKIRT_INK, 1), ('palm', PALM_STRIP, -1)):
        z = L.ENDS[part][0]; e = 9.5 if sg > 0 else -14.
        pts = [(-3.3, z), (8.2, z), (8.2, e), (-3.3, e)] if sg > 0 else [(-3.3, z), (L.CUT_BACK[0], z), (L.CUT_BACK[0], L.CUT_BACK[1]), (8.2, L.CUT_BACK[1]), (8.2, e), (-3.3, e)]
        a.fill(*np.array(pts).T, fc=c, ec='#20262A', lw=.6, alpha=.85, zorder=3)
    a.plot([L.Y_CORD] * 2, [L.UPPER[0][2], 9.5], color=INK['cord'], lw=0); p = lambda W: np.array([L.spline(W).positionAt(t).toTuple() for t in np.linspace(0, 1, 90)])[:, 1:]
    for W, sg, c in ((L.UPPER, 9.5, INK['cord']), (L.LOWER, -14., '#174E78')): fill(a, [LineString([(L.Y_CORD, sg), *p(W)]).buffer(L.CORD / 2, cap_style=2)], c, 7)
    for W in L.TAILS: fill(a, [LineString(p(W)).buffer(L.CORD / 2, cap_style=2)], '#5DADE2', 10)
    a.add_patch(Rectangle((C.Y0, -14), C.Y1 - C.Y0, 23.5, fc=INK['collar'], ec=INK['collar'], lw=1.6, alpha=.22, zorder=8)); (x0, x1), (y0, y1), (z0, z1) = L.KNOT
    a.add_patch(Rectangle((y0, z0), y1 - y0, z1 - z0, fc='none', ec=KNOT_INK, lw=2, ls='--', zorder=9))
    a.set(xlim=(-10.5, 17), ylim=(-14, 9.5), aspect='equal', xlabel='Y, mm (fingers to the right)', ylabel='Z, mm (back of the hand up)'); a.set_title('Thumb side from outside. Collar shown see-through', fontsize=13)
    dim(a, (1.6, 3.65), (1.6, -4.2), '7.85', (0, 0), .22); dim(a, (y0, -9.4), (y1, -9.4), f'{y1 - y0:.1f}', (0, .75)); dim(a, (8.6, z0), (8.6, z1), f'{z1 - z0:.0f}', (.8, 0))
    note(a, f'flat knot here,\n{x1 - x0:.1f} deep', (13., -9.2), (y1, -8.4)); note(a, 'PALM strip cut back\nto z -11 from Y 3', (12.6, -12.6), (5.5, -11.)); note(a, 'collar edge\nY 3.2', (6., 7.6), (3.2, 6.)); note(a, 'metal thumb seat\nand screw block\nthe straight way', (13.2, 5.6), (6.2, -1.2)); note(a, 'both cord ends leave\nby the key slot', (-7.2, 1.9), (.2, -2.2)); note(a, 'tails trimmed to 15,\nback toward the arm', (-7.2, -11.2), (-7.5, -8.8)); note(a, 'BACK strip', (-7.6, 7.2), (-2.9, 7.)); note(a, 'PALM strip', (-7.6, -13.3), (-2.9, -13.3))


def draw(path):
    parts = {p.name: p.shape for p in SP.build()}; m = {n: F.mesh(parts[n], .04, .2) for n in ('palm_frame',)}; m['collar'] = F.mesh(C.collar()); m['screws'] = [F.mesh(s) for s in C.screws()]
    m['seat'] = trimesh.util.concatenate([F.mesh(s, .04, .2) for n, s in parts.items() if n.startswith('palm_thumb_opposition_seat') and 'insert' not in n and s.BoundingBox().ymin < 12]); m.update({n: F.mesh(s, .03) for n, s in L.solids().items() if not n.startswith('strip')})
    fig = plt.figure(figsize=(17, 16.4)); g = fig.add_gridspec(2, 2, height_ratios=(1.3, 1), width_ratios=(1.13, 1)); exploded(fig.add_subplot(g[0, :]), m); section(fig.add_subplot(g[1, 0]), m); thumb(fig.add_subplot(g[1, 1]), m)
    fig.text(.5, .012, 'Held study for Seam only, sizes in mm. Skirt and cord are nominal cloth: not sewn, fitted, worn or pulled. Not production geometry.', ha='center', fontsize=12); fig.tight_layout(rect=(0, .03, 1, 1)); fig.savefig(path, dpi=110); plt.close(fig)


if __name__ == '__main__':
    p = argparse.ArgumentParser(); p.add_argument('--out', type=Path, required=True); o = p.parse_args(); o.out.parent.mkdir(parents=True, exist_ok=True); draw(o.out); print(o.out)
