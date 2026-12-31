"""Shaded views of the exported trial files. CPU only, nothing is hidden or moved apart.

python -m engineering.overtravel.proof TRIAL_DIR RELEASE/assembly.step --out DIR
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np
from PIL import Image

from engineering.overtravel import check as C
from engineering.overtravel import release as R
from engineering.overtravel import rig as G
from handcad.core import place
from slim import profile as S
from slim.mockup.render import Scene, view

RED, SAND, STEEL, MOTOR, DARK = '#D0452F', '#D9BE8C', '#8EA4B8', '#D5D8DA', '#5B6266'


def paint(name, rows):
    if name.startswith('limit_'):
        return SAND if name.endswith('_cheek') else DARK if name.endswith('_screw') else RED
    m = rows[name]['material']
    return SAND if m == 'PETG' else STEEL if m[:4] in ('17-4', '7075') else DARK if 'screw' in name else MOTOR


def shot(items, direction, up, scale, size, centre):
    v = view(direction, up)
    s = Scene(v, scale, size, (v[0] @ centre, v[1] @ centre))
    for p, f, color in items:
        s.add(p, f, color)
    return np.array(s.image())


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('trial', type=Path)
    p.add_argument('step', type=Path)
    p.add_argument('--out', type=Path, required=True)
    a = p.parse_args()
    a.out.mkdir(parents=True, exist_ok=True)
    rows = {q['name']: q for q in json.loads((a.step.parent / 'manifest.json').read_text())['parts']}
    link = {n: r['link'] for n, r in rows.items()} | {x.name: x.link for x in R.additions(R.MIDDLE, ('middle_pip',))}
    old, new = (R.read_step(a.trial / f'middle_finger_{k}.step') for k in ('release', 'trial'))
    mesh = {}

    def posed(solids, q):
        D, out = S.delta(q), []
        for n, s in solids.items():
            key = n, id(s)
            if key not in mesh:
                mesh[key] = C.mesh(s, .02)
            v, f = mesh[key]
            T = D[link[n]]
            out.append((v @ T[:3, :3].T + T[:3, 3], f, paint(n, rows)))
        return out
    F = S.drive_frame('middle_pip')
    look = F[:3, :3] @ np.array([1., -.35, .8])     # from the output side and above
    mid = S.drive_frame('middle_pip')[:3, 3]
    # Whole finger, released above, trial below.
    along = F[:3, :3] @ np.array([.9, -.1, .9])
    tall = [shot(posed(s, {}), along, F[:3, 2], 9, (1300, 420), mid) for s in (old, new)]
    Image.fromarray(np.vstack(tall)).save(a.out / 'finger_release_and_trial.png')
    # PIP: straight, straight stop, bend limit, bend stop. Then the same joint unguarded.
    side = F[:3, :3] @ np.array([.95, -.2, .45])
    under = F[:3, :3] @ np.array([.95, .1, -.5])
    a1 = [shot(posed(new, {'middle_pip': q}), d, F[:3, 2], 17, (640, 520), mid)
          for q, d in ((0., side), (-3., side), (110., under), (113., under))]
    a2 = [shot(posed(old, {'middle_pip': q}), d, F[:3, 2], 17, (640, 520), mid)
          for q, d in ((0., side), (-30., side), (110., under), (126., under))]
    Image.fromarray(np.vstack([np.hstack(a1), np.hstack(a2)])).save(a.out / 'pip_trial_above_release_below.png')
    # Print rig, assembled from its STEP files.
    P = {n: R.read_step(a.trial / 'rig' / f'{n}.step')[n] for n in ('base', 'lever', 'cheek', 'bar', 'arch_push')}
    color = {'base': MOTOR, 'lever': STEEL, 'cheek': SAND, 'bar': RED, 'arch_push': RED}
    D = np.linalg.inv(F)
    tiles = []
    for q, d in ((0., (1., -.35, .7)), (-3., (1., 0., .1)), (110., (1., 0., .1)), (113., (1., .1, -.5))):
        T = D @ S.delta({G.JOINT: q})['middle_pip'] @ F
        items = [(*C.mesh(place(s, T) if n == 'lever' else s, .02), color[n]) for n, s in P.items()]
        tiles.append(shot(items, d, (0, 0, 1), 6.6 if q < 50 else 7, (900, 620), np.array([0, 0, 0. if q < 50 else -18.])))
    Image.fromarray(np.vstack([np.hstack(tiles[:2]), np.hstack(tiles[2:])])).save(a.out / 'rig.png')


if __name__ == '__main__':
    main()
