"""Measure the mockup against the real Slim hard parts at the same stations.

`python compare_slim.py HAND20` needs a hand20 folder with slim/ and handcad/.
Straight hand, W along the hinge axis, D palm to back, both in the finger frame.
Covers are not included on either side.
"""
from __future__ import annotations

import json
import sys

import numpy as np

import cad as C
import export as E
import frames as K

BANDS = {'MCP': (0, 0., 6.), 'first bone': (0, .5, 5.), 'PIP': (1, 0., 6.), 'second bone': (1, .5, 2.),
         'DIP': (2, 0., 6.), 'pad': (2, .62, 1.5), '85% of tip': (2, .85, .6)}


def dense(v, f, step=1.):
    """Vertices plus points on the edges, so long flat facets are seen too."""
    e = np.unique(np.sort(np.r_[f[:, :2], f[:, 1:], f[:, ::2]], axis=1), axis=0)
    a, b = v[e[:, 0]], v[e[:, 1]]
    n = np.minimum(np.ceil(np.linalg.norm(b - a, axis=1) / step).astype(int), 80)
    out = [v]
    for k in np.unique(n[n > 1]):
        t = np.arange(1, k)[None, :, None] / k
        m = n == k
        out.append((a[m][:, None] * (1 - t) + b[m][:, None] * t).reshape(-1, 3))
    return np.concatenate(out)


def slim_points(root):
    sys.path.insert(0, root)
    from importlib import import_module
    pts = {}
    for name in ('fingers', 'drives'):
        for p in import_module(f'slim.{name}').build():
            digit = p.name.replace('drive_', '').split('_')[0]
            if digit in K.FINGERS and 'spread' not in p.name:
                v, f = p.shape.tessellate(.1, .4)
                pts.setdefault(digit, []).append(dense(np.array([q.toTuple() for q in v]), np.array(f)))
    return {d: np.concatenate(v) for d, v in pts.items()}


def main(root):
    F, real, out = K.frames('neutral'), slim_points(root), {}
    mock = {}
    for n, r in E.kit().items():
        d = n.split('_')[0]
        if d in K.FINGERS and not n.endswith('short'):
            T = F[r['link']]
            mock.setdefault(d, []).append(dense(r['v'], r['f']) @ T[:3, :3].T + T[:3, 3])
    for d in K.FINGERS:
        T, L = np.linalg.inv(F[f'{d}_mcp']), K.DATA['lengths'][d]
        base = np.r_[0, np.cumsum(L)[:2]]
        rows = {}
        for band, (bone, at, half) in BANDS.items():
            y = base[bone] + at * L[bone]
            rows[band] = {}
            for who, p in (('mockup', np.concatenate(mock[d])), ('slim', real[d])):
                q = p @ T[:3, :3].T + T[:3, 3]
                q = q[abs(q[:, 1] - y) <= half]
                rows[band][who] = np.round([np.ptp(q[:, 0]), np.ptp(q[:, 2])], 1).tolist() if len(q) else None
        out[d] = rows
    def side(p, joint, pick):
        p = np.concatenate(p)
        return float(pick(p[abs(p[:, 1] - F[joint][1, 3]) < 8][:, 0]))

    edge = {who: side(a, 'little_mcp', np.max) - side(b, 'index_mcp', np.min)
            for who, a, b in (('mockup', mock['little'], mock['index']), ('slim', [real['little']], [real['index']]))}
    data = dict(schema='hand20.mockup.compare.v1', source_sha256=E.source_hash(), slim=K.DATA['source'],
                stations_width_depth_mm=out, knuckle_breadth_mm={k: round(v, 1) for k, v in edge.items()})
    (K.HERE / 'data/slim_compare.json').write_text(json.dumps(data, indent=1) + '\n')
    for d, rows in out.items():
        print(d, '  '.join(f"{b} {v['mockup']} / {v['slim']}" for b, v in rows.items()))
    print(data['knuckle_breadth_mm'])


if __name__ == '__main__':
    main(sys.argv[1])
