"""One picture sheet: assembled, exploded, and the candidate wires over the travel.

python -m qualification.opposition_wire_jig.proof --predicted DIR --out DIR
"""
from __future__ import annotations

import argparse
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw

from qualification.opposition_wire_jig import check, jig
from qualification.thumb_wire_jig.proof import COLOR, INK, SOFT, WIRE, font, shot, tube
from slim.wiring import shapes

COLORS = {**COLOR, 'brace': '#B9574A'}


def meshes(q, x=None, dress='candidate', apart=None):
    out = []
    for name, s in {**jig.assembly(q, dress), **jig.hardware(q, dress)}.items():
        v, f = s.tessellate(.04, .2)
        v = np.array([p.toTuple() for p in v])
        out.append((v + apart(name) if apart else v, np.array(f), COLORS.get(name, '#A3A9AE')))
    if x is not None:
        out += [(*tube(jig.place(w)), c) for w, c in zip(shapes._tails(x, jig.STRIP, jig.STRIP), WIRE)]
    return out


def apart(name):
    z = lambda h: np.array([0., 0, h])
    side, up = jig.second(25)[:3, 2], jig.brace_frame()[0][:3, 2]
    kind, what = name[0], name.split('_', 1)[-1]
    if what.startswith('moving_') or name == 'moving_post':
        return z({'m': 6., 's': 22., 'n': -21.}[kind])
    if what.startswith('fixed_'):
        return z(14. if kind == 's' else -38.)
    if what.startswith('brace_'):
        return up * 24. if kind == 's' else np.array([0., -14, 0])
    if name == 'brace':
        return up * 10.
    if what == 'cap_fixed':
        return z(20.) if kind == 's' else np.array([-16., 0, 0])
    if what in ('moving', 'cap_moving'):
        return z(6.) + side * {'c': 9., 's': 18., 'n': -16.}[kind]
    return z(dict(plate=-28., arm=-13., cap_fixed=11., screw_pin=12.).get(name, 0.))


def sheet(folder, out):
    data = np.load(folder / 'predicted_candidate.npz')
    W, H = 1800, 1700
    im = Image.new('RGB', (W, H), 'white')
    d = ImageDraw.Draw(im)
    text = lambda x, y, s, size=20, fill=INK: d.text((x, y), s, font=font(size), fill=fill)
    text(40, 28, 'Opposition wire jig, thumb base, candidate route', 38)
    text(40, 78, 'Unpowered PETG fixture for the Hand20 Slim. CAD only, nothing printed or tested. The red bar is the palm brace. '
                 'Wires are a model, not a result.', 21, SOFT)
    im.paste(shot(meshes(25, data['closing_25']), (.62, .8, .7), (0, 0, 1), (860, 600)), (30, 120))
    im.paste(shot(meshes(25, None, 'candidate', apart), (.75, .62, .42), (0, 0, 1), (860, 600)), (910, 120))
    text(40, 725, 'Assembled at 25 degrees', 22)
    text(920, 725, 'Parts and M3 hardware', 22)
    w = 440
    for i, q in enumerate((-20, 0, 75, 85)):
        ms, view = meshes(q, data[f'closing_{q}']), check.directions(q)
        mid = jig.second(q)[:3, 3]
        x = 20 + i * w
        im.paste(shot(ms, view['A'], (1, 0, 0), (w - 10, 410), 8., np.array([*(mid[:2] * .6), 0])), (x, 805))
        im.paste(shot(ms, view['B'], (0, 0, 1), (w - 10, 410), 8., np.array([*(mid[:2] * .55), -2.])), (x, 1250))
        text(x + 8, 772, f'{q} degrees, top', 20)
        text(x + 8, 1222, f'{q} degrees, square to the orange face', 20)
    text(40, 1668, 'Each photo flattens the bend. Neither one, nor both, can approve a bend radius or flex life.', 20, SOFT)
    im.save(out / 'proof.png', optimize=True)


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--predicted', type=Path, required=True)
    p.add_argument('--out', type=Path, required=True)
    a = p.parse_args()
    sheet(a.predicted, a.out)
