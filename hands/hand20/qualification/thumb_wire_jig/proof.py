"""One picture sheet: assembled, exploded, and the two photo views at four stops.

python -m qualification.thumb_wire_jig.proof --predicted predicted.npz --out DIR
"""
from __future__ import annotations

import argparse
import sys
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFont

from qualification.thumb_wire_jig import check, jig
from slim.wiring import routes, shapes

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'slim' / 'mockup'))
import render as MR  # noqa: E402

COLOR = dict(plate='#D9D4C7', fixed_post='#8DB8CB', arm='#F1ECE1', moving_post='#E6B469',
             cap_fixed='#4F6D7A', cap_moving='#4F6D7A')
WIRE = ('#C0392B', '#22313F', '#1E8449', '#7D3C98')
INK, SOFT = '#1F2A30', '#5C6870'


def font(size):
    for f in ('/System/Library/Fonts/Helvetica.ttc', '/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf'):
        try:
            return ImageFont.truetype(f, size)
        except OSError:
            pass
    return ImageFont.load_default(size)


def tube(x, r=routes.OD / 2, n=10):
    t = np.gradient(x, axis=0)
    t /= np.linalg.norm(t, axis=1)[:, None]
    u, a, rings = np.cross(t[0], (.3, .5, .8)), np.linspace(0, 2 * np.pi, n, endpoint=False), []
    for p, d in zip(x, t):
        u = u - (u @ d) * d
        u /= np.linalg.norm(u)
        rings.append(p + r * (np.outer(np.cos(a), u) + np.outer(np.sin(a), np.cross(d, u))))
    i, j = np.meshgrid(np.arange(len(x) - 1), np.arange(n), indexing='ij')
    q = np.stack([i * n + j, i * n + (j + 1) % n, (i + 1) * n + (j + 1) % n, (i + 1) * n + j], -1).reshape(-1, 4)
    return np.concatenate(rings), np.concatenate((q[:, [0, 1, 2]], q[:, [0, 2, 3]]))


def meshes(q, x=None, apart=None):
    out = []
    for name, s in {**jig.assembly(q), **jig.hardware(q)}.items():
        v, f = s.tessellate(.04, .2)
        v = np.array([p.toTuple() for p in v])
        if apart:
            v = v + apart(name)
        out.append((v, np.array(f), COLOR.get(name, '#A3A9AE')))
    if x is not None:
        out += [(*tube(jig.place(w)), c) for w, c in zip(shapes._tails(x, jig.STRIP, jig.STRIP), WIRE)]
    return out


def shot(ms, toward, up, size, scale=None, centre=None):
    R = MR.view(toward, up)
    p = np.concatenate([v @ R.T for v, _, _ in ms])[:, :2]
    lo, hi = p.min(0), p.max(0)
    s = MR.Scene(R, scale or min((np.array(size) - 24) / (hi - lo)), size,
                 (lo + hi) / 2 if centre is None else (R @ centre)[:2])
    for m in ms:
        s.add(*m)
    return s.image()


def apart(name):
    lift = dict(plate=-26., arm=-12., moving_post=8., cap_fixed=12., cap_moving=0.)
    side = jig.second(29)[:3, 2]
    if name.startswith(('screw_moving', 'nut_moving')):
        return np.array([0, 0, 24. if name[0] == 's' else -19.])
    if name.startswith(('screw_fixed', 'nut_fixed')):
        return np.array([0, 0, 14. if name[0] == 's' else -34.])
    if name == 'screw_pin':
        return np.array([0, 0, 12.])
    if name == 'nut_cap_fixed':
        return np.array([-16., 0, 0])
    if name == 'screw_cap_fixed':
        return np.array([0, 0, 22.])
    if name.endswith('cap_moving'):
        return np.array([0, 0, 8.]) + side * {'c': 9., 's': 18., 'n': -16.}[name[0]]
    return np.array([0, 0, lift.get(name, 0.)])


def sheet(predicted, out):
    data = np.load(predicted)
    W, H = 1800, 1690
    im = Image.new('RGB', (W, H), 'white')
    d = ImageDraw.Draw(im)
    text = lambda x, y, s, size=20, fill=INK: d.text((x, y), s, font=font(size), fill=fill)
    text(40, 28, 'Thumb wire jig, CMC joint', 38)
    text(40, 78, 'Unpowered PETG fixture for the Hand20 Slim. CAD only, nothing printed or tested. '
                 'Wires show the model without the two CAD limit planes.', 21, SOFT)
    im.paste(shot(meshes(29, data['closing_29']), (.45, .9, .75), (0, 0, 1), (860, 600)), (30, 125))
    im.paste(shot(meshes(29, None, apart), (.62, .8, .42), (0, 0, 1), (860, 600)), (910, 125))
    text(40, 725, 'Assembled at 29 degrees', 22)
    text(920, 725, 'Parts and M3 hardware', 22)
    w = 440
    for i, q in enumerate((9, 29, 57, 65)):
        ms, view = meshes(q, data[f'closing_{q}']), check.directions(q)
        mid = jig.second(q)[:3, 3]
        x = 10 + i * w + 10
        im.paste(shot(ms, view['A'], (1, 0, 0), (w - 10, 410), 8.4, np.array([*(mid[:2] * .55), 0])), (x, 800))
        im.paste(shot(ms, view['B'], (0, 0, 1), (w - 10, 410), 8.4, np.array([*(mid[:2] * .55), 2.])), (x, 1245))
        text(x + 12, 768, f'{q} degrees, top photo', 20)
        text(x + 12, 1215, f'{q} degrees, square to the orange face', 20)
    text(40, 1660, 'Each photo flattens the bend. Neither one, nor both, can approve a bend radius or flex life.', 20, SOFT)
    im.save(out / 'proof.png', optimize=True)


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--predicted', type=Path, required=True)
    p.add_argument('--out', type=Path, required=True)
    a = p.parse_args()
    sheet(a.predicted, a.out)
