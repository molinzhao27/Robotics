"""Before and after: python -m engineering.seam_web.picture --cache DIR --out DIR   (after check.py has written both solvers there)"""
from __future__ import annotations
import argparse
from pathlib import Path
import matplotlib; matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.collections import PolyCollection
from . import check as C
from .parts import RIG, hard

EYE = (-.55, .1, -1.)


def view(ax, m, red=()):
    z = np.array(EYE) / np.linalg.norm(EYE); x = np.cross((0, 1, 0), z); x /= np.linalg.norm(x); B = np.array([x, np.cross(z, x), z]); t, n = m.triangles @ B.T, m.face_normals @ B.T
    c = (.42 + .58 * np.clip(n @ (-.4, .55, .73), 0, 1))[:, None] * (.93, .92, .9); c[list(red)] = (.85, .15, .1); i = np.flatnonzero(n[:, 2] > -.02); i = i[np.argsort(t[i, :, 2].max(1))]; c = np.clip(c[i], 0, 1)**.8
    ax.add_collection(PolyCollection(t[i][:, :, :2], facecolors=c, edgecolors=c, lw=.2)); ax.autoscale(); ax.set_aspect('equal'); ax.axis('off')


def section(ax, walls, parts, o, n, i, j, lim):
    for l, q in parts.values():
        k = abs((q - o) @ n) < .45; ax.plot(q[k, i], q[k, j], '.', ms=1.2, color='#c96a50' if l.startswith('thumb') else '#7b8794')
    for m, color in walls:
        for d in m.section(plane_origin=o, plane_normal=n).discrete: ax.plot(d[:, i], d[:, j], color=color, lw=1.1)
    ax.axis(lim); ax.set_aspect('equal'); ax.set_xlabel('XYZ'[i] + ' mm'); ax.set_ylabel('XYZ'[j] + ' mm')


def main():
    a = argparse.ArgumentParser(); a.add_argument('--cache', type=Path, required=True); a.add_argument('--out', type=Path, required=True); a.add_argument('--poses', default='pinch_index,pinch_little'); a = a.parse_args(); lay = C.S.layout(RIG); names = a.poses.split(',')
    fig, A = plt.subplots(3, 2 * len(names), figsize=(10 * len(names), 14), gridspec_kw=dict(height_ratios=(1.35, 1, 1)))
    for k, (p, solver) in enumerate((p, s) for p in names for s in ('accepted', 'web')):
        s = C.S.Shape(lay, np.load(a.out / f'{solver}_{p}.npz')['control'], C.S.thickness(RIG, lay), {}); m, own = C.net(s, 4); x = C.crossings(m); z = C.zones(lay)[own]; red = [t for u, v in x if z[u] in C.WEB and z[v] in C.WEB for t in (u, v)]
        parts = hard(a.cache, p); F = RIG.sk.frames(p); o = (F['thumb_cmc'][:3, 3] + F['thumb_mcp'][:3, 3]) / 2; walls = ((m, '#111'), (C.net(C.inner(s), 4)[0], '#2a93c9')); b = A[:, k]
        view(b[0], m, red); b[0].set_title(f"{p}, {'current solver' if solver == 'accepted' else 'new web'}", fontsize=15); section(b[1], walls, parts, o, np.array((0, 1., 0)), 0, 2, (-65, 45, -65, 22)); section(b[2], walls, parts, o, np.array((1., 0, 0)), 1, 2, (0, 125, -70, 25)); b[1].set_title(f'cut across the thumb base, Y {o[1]:.0f}'); b[2].set_title(f'cut along the hand, X {o[0]:.0f}')
    fig.suptitle('Red: web skin passing through web skin. Black outer wall, blue inner wall, orange thumb parts, grey palm parts', fontsize=14); fig.tight_layout(); fig.savefig(a.out / 'before_after.png', dpi=62)


if __name__ == '__main__': main()
