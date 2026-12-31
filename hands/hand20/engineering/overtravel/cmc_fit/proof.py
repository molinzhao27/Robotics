"""Pictures from the exported STEP files. CPU only.

python -m engineering.overtravel.cmc_fit.proof TRIAL RELEASE/assembly.step COVERS --out DIR

Labels sit beside the models. Wires and other thumb parts are left out and the captions say so.
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np
import trimesh
from PIL import Image, ImageDraw

from engineering.overtravel.cmc import common as C
from engineering.overtravel.cmc import proof as P
from engineering.overtravel.cmc_fit import clip as K
from engineering.overtravel.cmc_fit.covers import SKIN
from slim import profile as S

P.K = K                             # this process only
CLOTH = {'organic_rest': '#B05A7A', 'balanced_rest': '#4A7FA5'}


def section(bench, covers, q, x, size=(620, 470), scale=17):
    """Filled section with the inner line of both covers at rest."""
    im = P.cut(bench, q, x, size, scale)
    d = ImageDraw.Draw(im)
    for n, m in covers.items():
        sec = m.section(plane_origin=(x, 0, 0), plane_normal=(1, 0, 0))
        for line in sec.discrete if sec is not None else ():
            d.line([tuple(p) for p in line[:, 1:] * [scale, -scale] + [size[0] / 2, size[1] / 2]], fill=CLOTH[n], width=2)
    return im


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('trial', type=Path)
    p.add_argument('step', type=Path)
    p.add_argument('covers', type=Path)
    p.add_argument('--out', type=Path, required=True)
    a = p.parse_args()
    a.out.mkdir(parents=True, exist_ok=True)
    rows = {q['name']: q for q in json.loads((a.step.parent / 'manifest.json').read_text())['parts']}
    old, new = P.Bench(a.trial / 'thumb_release.step', rows), P.Bench(a.trial / 'thumb_cmc_trial.step', rows)
    covers = {}
    for n in CLOTH:
        family, pose = n.split('_', 1)
        I = np.linalg.inv(S.drive_frame(K.JOINT, pose))
        v, f = C.mesh(C.read_brep(a.covers / n / f'{SKIN[family]}.brep'), .03)
        covers[n] = trimesh.Trimesh(v @ I[:3, :3].T + I[:3, 3], f)
    q = S.pose('rest')[K.JOINT]
    top = [P.tile(section(new, covers, q, x), h, b) for x, h, b in (
        (0., 'Through the seat plate', 'Thumb at rest. Both clips hook the square plate.\nThin lines: Pearl (pink) and Seam (blue) skins at rest.'),
        (3.4, 'In front of the motor ears', 'Thumb at rest. The bow passes round the motor\nwithout touching it.'),
        (6., 'Through the horns', 'Thumb at rest. Each horn waits for one flat end\nof the CMC yoke.'))]
    body = lambda b, q: [(v, f, c) for _, v, f, c in b.posed(q)]
    view = {'back': (1, .25, .35), 'bend': (1, -.3, -.5)}
    low = [P.tile(P.shot(body(new, K.stop_angle(s)), view[s], 14, (620, 470), (0, 4, 1) if s == 'back' else (0, 2, -3)),
                  f'{w} stop: {K.stop_angle(s):.1f}°', f'Finished size, {K.PAST:.1f}° past the limit, no load.\nCovers, wires and other parts are left out.')
           for s, w in (('back', 'Back'), ('bend', 'Bend'))]
    pair = [(v + (0, 0, 2.5 if 'back' in n else -2.5), f, c) for n, v, f, c in new.posed(0.) if n.startswith('cmc_')]
    low.append(P.tile(P.shot(pair, (.8, .75, .35), 17, (620, 470), (2, 1, 0)), 'The pair and its two screws',
                      'Moved 2.5 mm apart. One M1.6x5 per clip replaces\nan M1.6x4 ear screw and only keeps the clip on.'))
    P.sheet('Thumb CMC clips, second pair', 'Cut and drawn from the exported trial STEP. CAD of unmade parts, not for use under motor power.',
            [top, low], a.out / 'cmc_fit.png')


if __name__ == '__main__':
    main()
