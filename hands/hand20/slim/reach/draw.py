#!/usr/bin/env python3
"""Small pose strip of the verified paths, flat silhouettes from the real meshes.

    python slim/reach/draw.py --revision links --work DIR --out strip.png
"""
from __future__ import annotations

import reach_bodies
import argparse
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.collections import PolyCollection
import numpy as np
from scipy.spatial import ConvexHull

from reach_model import Model

HERE = Path(__file__).resolve().parent
INK, PALE, THUMB, AIM = '#2B2F33', '#C9CED3', '#C8553D', '#2F6F8F'
SHOW = ('rest>contact_index', 'rest>contact_middle', 'rest>contact_ring', 'rest>contact_little', 'rest>fist')


def view(turn=38., lift=-28.):
    """Look at the palm from the thumb side, fingertips up."""
    a, b = np.radians([turn, lift])
    y = np.array([[np.cos(a), 0, -np.sin(a)], [0, 1, 0], [np.sin(a), 0, np.cos(a)]])
    x = np.array([[1, 0, 0], [0, np.cos(b), -np.sin(b)], [0, np.sin(b), np.cos(b)]])
    return x @ y @ np.diag([1., 1., -1.]) @ np.diag([-1., 1., 1.])


def outlines(m, q, R):
    """One convex outline per drive, link and palm part, back to front."""
    D, out = m.P.delta(dict(zip(m.P.JOINTS, q))), []
    for i, b in enumerate(m.bodies):
        if b['cls'] in ('tail', 'plan') or 'screw' in b['name'] or 'contacts' in b['name'] or 'insert' in b['name']:
            continue
        v = m.verts[i][::3] @ D[b['link']][:3, :3].T + D[b['link']][:3, 3]
        p = v @ R.T
        out.append((p[:, 2].mean(), p[ConvexHull(p[:, :2]).vertices, :2], b['link'].split('_')[0]))
    return sorted(out, key=lambda x: x[0])


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--root', type=Path, default=HERE.parents[1])
    p.add_argument('--revision', default='links')
    p.add_argument('--work', type=Path, required=True)
    p.add_argument('--out', type=Path, required=True)
    p.add_argument('--table', type=Path)
    a = p.parse_args()
    m = Model(a.root, a.work / 'cache' / a.revision)
    table = json.loads((a.table or a.work / a.revision / 'waypoints.json').read_text())
    checks = {r['id']: r for f in (a.work / a.revision).glob('verify-*of*.json') for r in json.loads(f.read_text())}
    rows = [x for k in SHOW for x in table['paths'] if x['id'] == k and 'waypoints' in x]
    n = max(len(r['waypoints']) for r in rows)
    fig, axes = plt.subplots(len(rows), n, figsize=(2.15 * n, 2.3 * len(rows)), squeeze=False)
    R = view()
    for line, row in zip(axes, rows):
        aim = row['id'].split('_')[-1] if 'contact_' in row['id'] else None
        for ax in line:
            ax.set_axis_off()
        for ax, w in zip(line, row['waypoints']):
            shapes = outlines(m, w['q_deg'], R)
            ax.add_collection(PolyCollection(
                [s for _, s, _ in shapes], linewidths=.35, edgecolors='white',
                facecolors=[THUMB if d == 'thumb' else AIM if d == aim else PALE if d == 'palm' else INK
                            for *_, d in shapes]))
            ax.set_xlim(-95, 95)
            ax.set_ylim(-60, 200)
            ax.set_aspect('equal')
            label = w['name'].replace('_', ' ')
            ax.set_title(f"{label}   s {w['s']:.3f}", fontsize=7.5, color=INK, pad=2)
        c = checks.get(row['id'])
        if c and c.get('forward'):
            text = 'Native pass' if c['ok'] else 'Held'
            if 'touchdown' in c:
                text += f"   ·   CAD pad gap {c['touchdown']['exact_gap_mm']:.3f} mm"
            line[0].text(-95, -76, text, fontsize=7, color=INK)
    fig.subplots_adjust(0.01, .03, .99, .97, .02, .16)
    a.out.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(a.out, dpi=150, facecolor='white')


if __name__ == '__main__':
    main()
