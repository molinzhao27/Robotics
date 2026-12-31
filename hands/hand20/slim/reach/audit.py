"""Verify the registered full-Plate program using a single prepared CAD cache.

This entry point never solves, adopts or writes a waypoint file. A nonzero
exit includes genuine holds. Evidence from failed tests remains available.
"""
import argparse
from hashlib import sha256
import json
from pathlib import Path
import time

import reach_bodies as B
import reach
import numpy as np

HERE = Path(__file__).resolve().parent


def run(args):
    root = B.use_root(args.root)
    from reach_model import Model
    import reach_targets as T

    where = args.work / 'cache' / args.revision
    rec = json.loads((where/'bodies.json').read_text())
    key = sha256(json.dumps([B.source_hashes(root), B.LINEAR, B.ANGULAR, Path(B.__file__).read_text()],
                           sort_keys=True).encode()).hexdigest()
    if rec['key'] != key or rec['revision'] != 'full_plate' or rec['source_sha256'] != B.source_hashes(root):
        raise SystemExit('changed full-Plate CAD. Build a fresh cache')
    m = Model(root, where)
    if len(m.bodies) != 418 or m.nominal_touch != 0. or m.chord > .035:
        raise SystemExit('incomplete or imprecise full-Plate cache')
    out = args.work / args.revision
    table = reach.audit_table(m, args, out)
    knots = {w['name']: np.array(w['q_deg']) for p in table['paths'] for w in p['waypoints']}
    for d in m.P.FINGERS:
        names = ['contact_'+d, 'pregrasp_'+d+'_near', 'pregrasp_'+d]
        for name, expected in zip(names, T.covered_stages(m, d), strict=True):
            if not np.array_equal(knots[name], expected):
                raise SystemExit('unregistered approach ' + name)
        # The solver can maximize spread. The program may safely use less.
        # Measure the actual idle spreads without changing the supplied angles.
        idle = [i for i,j in enumerate(m.P.JOINTS) if j.endswith('_spread') and not j.startswith(d+'_')]
        for tag in ('', '+fan'):
            stages = [knots[name+tag] for name in names]
            for a, b in zip(stages, stages[1:]):
                if not np.array_equal(a[idle], b[idle]):
                    raise SystemExit('changing idle spreads on ' + d + tag)
                for q in np.linspace(a,b,41):
                    if min(m.P.finger_gaps(dict(zip(m.P.JOINTS, q))).values()) < T.FAN_ROOM:
                        raise SystemExit('insufficient finger strip gap on ' + d + tag)
    reach.save(out / 'geometry.json', dict(rec, code_sha256=reach.code_hash()))
    print(key, len(m.bodies), 'bodies', rec['triangles'], 'triangles', m.chord, 'mm chord', flush=True)
    result = False
    for name in args.steps:
        t = time.monotonic()
        result |= bool(getattr(reach, name)(m, args, out))
        print(name, round(time.monotonic()-t, 1), 'seconds', flush=True)
    return int(result)


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--work', type=Path, required=True)
    p.add_argument('--root', type=Path, default=HERE.parents[1])
    p.add_argument('--table', type=Path, default=HERE/'results/waypoints.json')
    p.add_argument('--steps', nargs='+', choices=('verify', 'direct', 'hinges', 'controls'),
                   default=('verify', 'direct', 'hinges', 'controls'))
    p.add_argument('--resume', action='store_true', help='reuse matching local verify rows only')
    p.set_defaults(part='1/1', revision='full_plate')
    raise SystemExit(run(p.parse_args()))
