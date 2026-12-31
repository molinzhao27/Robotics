"""Build errors on the six crossings, each solved on its own. Production wires are never replaced.

    python -m verification.working_envelope.tolerance thumb_cmc --out DIR     # one npz per crossing
"""
from __future__ import annotations

import argparse
from dataclasses import replace
from hashlib import sha256
from pathlib import Path

import numpy as np

from slim.architecture.motion_guard import profile_sha
from slim.wiring import shapes  # isort: skip  (must come before simulate, which imports it back)
from slim.wiring import rod, routes, simulate

CUT, TURN, LIFT = .10, 2., .10      # mm of wire length, degrees of wire heading, mm of solder height
STEP = 8.                           # degrees, the production step of all but thumb opposition
CASES = {
    'nominal': {},
    'all long': dict(trim=CUT), 'all short': dict(trim=-CUT),
    'uneven +-+-': dict(trim=CUT * np.array([1., -1., 1., -1.])),
    'uneven -+-+': dict(trim=CUT * np.array([-1., 1., -1., 1.])),
    'exit +': dict(exit=TURN), 'exit -': dict(exit=-TURN),
    'enter +': dict(enter=TURN), 'enter -': dict(enter=-TURN),
    'high joint': dict(lift=LIFT),
    # Cut target +0.10 with the same error: 0 to +0.20, never short.
    'plus cut +-+-': dict(trim=CUT * np.array([2., 0., 2., 0.])),
    'plus cut -+-+': dict(trim=CUT * np.array([0., 2., 0., 2.])),
    'plus cut exit -': dict(trim=CUT, exit=-TURN), 'plus cut exit +': dict(trim=CUT, exit=TURN),
    'plus cut, high joint': dict(trim=2 * CUT, lift=LIFT),
    # Both ends of the 0 to +0.20 window together with a tilted exit or a high joint.
    'plus end': dict(trim=2 * CUT),
    'plus end exit -': dict(trim=2 * CUT, exit=-TURN), 'plus end exit +': dict(trim=2 * CUT, exit=TURN),
    'plus zero exit -1': dict(exit=-TURN / 2), 'plus half exit -': dict(trim=CUT / 2, exit=-TURN),
    'plus uneven exit -': dict(trim=CUT * np.array([2., 0., 2., 0.]), exit=-TURN),
    'plus uneven exit - b': dict(trim=CUT * np.array([0., 2., 0., 2.]), exit=-TURN),
}


# The thumb CMC cut window, solved with errors together. `t` is the tilt at both ends, `up` the solder height.
WINDOW = (.05, .20)
MIX = {'all': (0, 0, 0, 0), 'odd long': (1, 0, 1, 0), 'even long': (0, 1, 0, 1)}


def _window():
    out = {}

    def add(cut, a, b, t, up, mix='all'):
        trim = np.where(np.array(MIX[mix], bool), WINDOW[1], cut)
        sign = lambda v: '0' if not v else '+' if v > 0 else '-'
        name = f'window {cut:+.3f} {mix}, tilt {t:g} exit {sign(a)} enter {sign(b)}, {"high" if up else "drawn"}'
        out[name] = dict(trim=trim, exit=a * t, enter=b * t, lift=LIFT if up else 0.)
    ends = [(a, b) for a in (-1, 1) for b in (-1, 1)]
    for up in (0, 1):
        for a, b in ends:
            add(.05, a, b, TURN, up)
    for a, b in ends:
        add(.125, a, b, TURN, 0)
        add(.20, a, b, TURN, 1)
    for a, b in ends[:2]:
        for mix in ('odd long', 'even long'):
            add(.05, a, b, TURN, 0, mix)
    add(.05, 0, 0, 0, 0)
    add(.125, 0, 0, 0, 0)
    for a, b in ends:
        add(.05, a, b, 1., 0)
    # One degree past the allowed tilt, to see how much is in hand. Not part of the window.
    for a, b in ((-1, -1), (1, 1)):
        add(.05, a, b, 1.5 * TURN, 0)
    return {k.replace('window', 'beyond') if 'tilt 3' in k else k: v for k, v in out.items()}


CASES |= _window()


def in_window(case):
    """True if every wire of the case is cut inside the thumb CMC window and no error is past its limit."""
    if case.startswith('beyond'):
        return False
    t = np.broadcast_to(np.asarray(CASES[case].get('trim', 0.), float), 4)
    return bool((t >= WINDOW[0] - 1e-9).all() and (t <= WINDOW[1] + 1e-9).all())


def moving_key():
    """What these shapes depend on: the wire solver, the profile, its settings and the production moving wires.

    Fixed palm and wrist wires are left out, so a palm change alone does not ask for the same solves again.
    """
    here = Path(routes.__file__).parent
    data = shapes._data()
    h = sha256(b''.join((here / f).read_bytes() for f in ('rod.py', 'routes.py')))
    h.update(repr((profile_sha(), simulate.NODES, STEP, simulate.ITERS, simulate.TOL)).encode())
    for k in sorted(k for k in data if k.endswith(('.angles', '.nodes'))):
        h.update(k.encode() + np.asarray(data[k], 'f8').tobytes())
    return h.hexdigest()[:16]


def solve(name, case):
    """Shapes of one crossing with one build error: angles, (angle, wire, node, xyz)."""
    c = CASES[case]
    r = routes.route(name)
    r = replace(r, exit=r.exit + c.get('exit', 0.), enter=r.enter + c.get('enter', 0.))
    plane = routes.WIRE_X
    routes.WIRE_X = plane - c.get('lift', 0.)
    try:
        out = routes.solve(name, r, nodes=simulate.NODES, step=STEP, trim=c.get('trim', 0.),
                           max_residual=None)['shapes']
    finally:
        routes.WIRE_X = plane
    return (np.array(list(out)), np.stack([x for x, _ in out.values()]),
            max(i['residual'] for _, i in out.values()))


def radius(x):
    return float(1 / max(np.linalg.norm(rod.curvature(s), axis=2).max() for s in x))


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('name')
    p.add_argument('--out', type=Path, required=True)
    p.add_argument('--cases', nargs='*', default=list(CASES))
    p.add_argument('--window', action='store_true', help='only the cases of the thumb CMC cut window')
    a = p.parse_args()
    a.out.mkdir(parents=True, exist_ok=True)
    for case in ([c for c in CASES if c.startswith(('window', 'beyond'))] if a.window else a.cases):
        q, x, res = solve(a.name, case)
        np.savez_compressed(a.out / f'{a.name}.{list(CASES).index(case)}.npz', moving_key=moving_key(), case=case,
                            angles=q, nodes=x, residual=res)
        print(a.name, case, f'reach {-(x[..., 0].min() - routes.OD / 2) + routes.OUTER_X:+.3f}',
              f'radius {radius(x):.2f}', f'residual {res:.1e}', flush=True)


if __name__ == '__main__':
    main()
