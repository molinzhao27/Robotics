"""Read the solved wires and place them for any pose. Numbers only, no CAD."""
from __future__ import annotations

from functools import lru_cache

import numpy as np

from slim.profile import drive_frame, pose
from slim.wiring import feeds, routes
import json
from slim.wiring.simulate import SHAPES, SUMMARY, solver_meta, sources, stamp

END = routes.CLAMP + .6                            # fixed wire drawn past each free end


@lru_cache(maxsize=1)
def _data():
    data = dict(np.load(SHAPES))
    want = stamp()
    if str(data['stamp']) != want:
        raise RuntimeError('Wire shapes are stale. Run python -m slim.wiring.simulate')
    if SUMMARY.is_file():
        meta = json.loads(SUMMARY.read_text())
        if meta.get('stamp') != want or meta.get('sources') != sources() or meta.get('solver') != solver_meta():
            raise RuntimeError('Wire summary metadata is stale or invalid. Run python -m slim.wiring.simulate')
    return {k: np.asarray(v, float) for k, v in data.items() if k != 'stamp'}


def crossing(name, q):
    """Four wires in the first motor's drive frame at joint angle q."""
    angles, nodes = _data()[f'{name}.angles'], _data()[f'{name}.nodes']
    if not angles[0] - 1e-4 <= q <= angles[-1] + 1e-4:
        raise ValueError(f'{name} = {q} is outside the solved travel')
    i = int(np.clip(np.searchsorted(angles, q) - 1, 0, len(angles) - 2))
    w = (q - angles[i]) / (angles[i+1] - angles[i])
    a = routes.carry(nodes[i], name, angles[i], q)
    b = routes.carry(nodes[i+1], name, angles[i+1], q)
    return (1 - w) * a + w * b


def _tails(x, first=END, last=END):
    """Add the straight clamped ends."""
    a = x[:, :1] - first * _unit(x[:, 1] - x[:, 0])[:, None]
    b = x[:, -1:] + last * _unit(x[:, -1] - x[:, -2])[:, None]
    return np.concatenate((*([a] if first else []), x, *([b] if last else [])), axis=1)


def _unit(v):
    return v / np.linalg.norm(v, axis=-1, keepdims=True)


def world(p='neutral', tails=True):
    """name -> (4, nodes, 3) in world mm. Names are the CAD part names."""
    q, out = pose(p), {}
    end = END if tails else 0.
    for i, digit in enumerate(feeds.PORTS):
        chain = [j.name for j in routes.CHAIN[digit]]
        out[f'loom_j{i+1}'] = _data()[f'{digit}.wrist']
        out[f'loom_{chain[0]}'] = _tails(_data()[f'{digit}.feed'], 0., end)
        for a, b in zip(chain, chain[1:]):
            F = drive_frame(a, q)
            out[f'loom_{b}'] = _tails(crossing(a, q[a]), end, end) @ F[:3, :3].T + F[:3, 3]
    return out
