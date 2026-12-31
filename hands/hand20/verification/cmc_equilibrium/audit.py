"""Check a stored set of thumb_cmc shapes: is every angle at rest, stable, and on the branch the study found?

python -m verification.cmc_equilibrium.audit SHAPES.npz --study DIR [--planes]
"""
from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path

import numpy as np

from verification.cmc_equilibrium import solve as S

REST, JUMP = .02, .25      # mm. Rounding to 4 decimals moves a settled shape by well under .02


def audit(angles, nodes, planes=False, name=S.NAME):
    """Settle every stored shape again. A shape at rest stays where it is."""
    rows = []
    for q, x in zip(angles, nodes):
        y, info = S.settle(x, float(q), name, planes=planes)
        rows.append(dict(q=float(q), R_stored=S.radius(x)['R'], R_settled=info['R'], moved=S.distance(x, y),
                         past_zone=S.zone(x, float(q), name)['past_zone'], energy=info['energy'],
                         settled=info['settled'], at_rest=bool(info['settled'] and S.distance(x, y) < REST)))
    return rows


def branch(angles, nodes, reference, name=S.NAME):
    """Angles where the stored shape is not the reference shape. reference is {angle: nodes}."""
    from slim.wiring import routes
    out = {}
    for q, x in zip(angles, nodes):
        k = min(reference, key=lambda v: abs(v - q))
        y = routes.carry(reference[k], name, float(k), float(q))
        out[float(q)] = S.distance(S.resample(x, 120), S.resample(y, 120))
    return out


def verdict(rows, far):
    """Reasons to refuse a set of shapes. Coming to rest is not enough, it must also be the expected shape."""
    out = [f'{r["q"]:g} deg not at rest, moved {r["moved"]:.2f} mm' for r in rows if not r['at_rest']]
    return out + [f'{q:g} deg on another shape, {d:.2f} mm away' for q, d in far.items() if d > JUMP]


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('shapes', type=Path)
    p.add_argument('--study', type=Path, required=True)
    p.add_argument('--planes', action='store_true')
    p.add_argument('--tag', default='audit')
    a = p.parse_args()
    from verification.cmc_equilibrium.study import _sweep
    z = np.load(a.shapes)
    q, x = z[f'{S.NAME}.angles'].astype(float), z[f'{S.NAME}.nodes'].astype(float)
    rows = audit(q, x, a.planes)
    ref = {k: v[0] for k, v in _sweep(a.study, 'up' if a.planes else 'up_free', 44).items()}
    far = branch(q, x, ref)
    sha = hashlib.sha256(a.shapes.read_bytes()).hexdigest()
    print(sha, len(q), 'angles')
    for r in rows:
        r['from_study'] = far[r['q']]
        print(f"q {r['q']:6.2f} stored R {r['R_stored']:6.3f} settled {r['R_settled']:6.3f} moved {r['moved']:.3f} "
              f"past zone {r['past_zone']:+.2f} from study {r['from_study']:.2f}{'' if r['at_rest'] else '  NOT AT REST'}")
    bad = verdict(rows, far)
    print('PASS' if not bad else 'REFUSED\n  ' + '\n  '.join(bad))
    (a.study / f'{a.tag}.json').write_text(json.dumps(dict(shapes_sha256=sha, planes=a.planes, refused=bad, rows=rows), indent=1))


if __name__ == '__main__':
    main()
