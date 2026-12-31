"""Read and sample verified Slim staged paths from `results/waypoints.json`.

Stdlib + NumPy only (no CadQuery or FCL required). Straight joint-space
interpolation is performed strictly between consecutive listed waypoints in the
listed order or exact reverse. Never interpolates directly between endpoints.
Not a time law and not a motor command.
"""
from __future__ import annotations

import json
from pathlib import Path
from typing import Mapping

import numpy as np

from slim import profile as P

DEFAULT_TABLE = Path(__file__).resolve().parent / 'results' / 'waypoints.json'


def load_table(path: str | Path = DEFAULT_TABLE, *, verify_endpoints: bool = True) -> dict:
    """Load and validate a `slim.reach.waypoints/1` table against `slim.profile`."""
    data = json.loads(Path(path).read_text())
    if data.get('schema') != 'slim.reach.waypoints/1':
        raise ValueError(f"Unsupported waypoint schema: {data.get('schema')!r}")
    if data.get('joints') != list(P.JOINTS):
        raise ValueError('Waypoint joint order does not match slim.profile.JOINTS')
    if verify_endpoints:
        for name, q in data.get('endpoints', {}).items():
            if '+fan' in name or name.startswith('pregrasp_'):
                continue
            profile_name = name.replace('contact_', 'pinch_')
            expected = [P.POSES[profile_name][j] for j in P.JOINTS]
            if not np.allclose(q, expected, atol=1e-6):
                raise ValueError(f'Endpoint {name!r} disagrees with slim.profile.POSES[{profile_name!r}]')
    return data


def _tag(name: str, fan: str) -> str:
    if fan == 'slim' or name == 'hero' or name.endswith('+fan'):
        return name
    if fan == 'personal':
        return f'{name}+fan'
    raise ValueError(f'Unknown fan variant: {fan!r} (expected "slim" or "personal")')


def list_paths(table: Mapping | None = None, *, fan: str | None = None) -> list[str]:
    """Return verified path IDs in table order, optionally filtered by fan variant."""
    data = load_table() if table is None else table
    out = []
    for row in data['paths']:
        if 'waypoints' not in row:
            continue
        if fan is not None and row.get('fan') != fan:
            continue
        out.append(row['id'])
    return out


def get_path(start: str, end: str, *, fan: str = 'slim', table: Mapping | None = None) -> dict:
    """Look up a verified transition `start -> end`, reversing an exact stored path if needed.

    Accepts either `contact_<finger>` or `pinch_<finger>` as pose names.
    """
    data = load_table() if table is None else table
    a = _tag(start.replace('pinch_', 'contact_'), fan)
    b = _tag(end.replace('pinch_', 'contact_'), fan)
    by_id = {row['id']: row for row in data['paths']}
    fwd_id, rev_id = f'{a}>{b}', f'{b}>{a}'
    if fwd_id in by_id:
        row = by_id[fwd_id]
        if 'waypoints' not in row:
            raise KeyError(f'Path {fwd_id!r} has no verified waypoints')
        return dict(row, reversed=False)
    if rev_id in by_id:
        row = by_id[rev_id]
        if 'waypoints' not in row:
            raise KeyError(f'Path {rev_id!r} has no verified waypoints')
        wps = [dict(s=round(1.0 - float(w['s']), 5), name=w['name'], q_deg=list(w['q_deg']))
               for w in reversed(row['waypoints'])]
        return dict(row, id=fwd_id, waypoints=wps, reversed=True)
    raise KeyError(f'No verified path between {a!r} and {b!r}')


def sample(path: Mapping, s: float, *, joints: tuple[str, ...] = P.JOINTS) -> dict[str, float]:
    """Evaluate one pose along a verified waypoint path at normalised position `s` in [0, 1]."""
    if not 0.0 <= float(s) <= 1.0:
        raise ValueError(f's = {s!r} outside [0, 1]')
    wps = path['waypoints']
    u = float(s)
    if u <= wps[0]['s']:
        return dict(zip(joints, map(float, wps[0]['q_deg']), strict=True))
    if u >= wps[-1]['s']:
        return dict(zip(joints, map(float, wps[-1]['q_deg']), strict=True))
    for w0, w1 in zip(wps, wps[1:]):
        if w0['s'] <= u <= w1['s']:
            span = w1['s'] - w0['s']
            t = 0.0 if span <= 0.0 else (u - w0['s']) / span
            q0 = np.asarray(w0['q_deg'], float)
            q1 = np.asarray(w1['q_deg'], float)
            return dict(zip(joints, map(float, q0 + t * (q1 - q0)), strict=True))
    raise RuntimeError('Waypoints are not monotonic in s')
