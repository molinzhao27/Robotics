"""Provisional motion check for a skeleton that has no audited CAD yet.

    python -m slim.architecture.motion_candidate          # JSON, exit 1 if anything is refused

Needs NumPy only. It never says "clear". A move is `refused` by the broad screen or it
`needs_mesh`, which means `motion_guard.Guard(export).check(waypoints)` still has to pass on
a fresh export of this skeleton. Nothing here reads or writes the pins or the allowlist.

Two kinds of limit are kept apart. An `axis` limit is the travel of one joint and never
changes. A `coupled` limit depends on other joints: it is a surface, not a corner, so
(MCP, PIP, DIP) = (95, 110, 80) can be refused while each of the three angles is reachable.
See motion_candidate.md for the contract.
"""
from __future__ import annotations

import json
from typing import Mapping

import numpy as np

from slim import profile as P
from slim import reach
from slim.architecture import motion_guard as G

SCHEMA = 'hand20.slim.motion_candidate/1'
INSIDE, OUTSIDE = .5, 1.    # degrees of DIP on either side of the curl surface
BEND = 'mcp', 'pip', 'dip'


def constraints(q, *, margin_mm: float = .4) -> list[dict]:
    """`profile.motion_warnings` as records, one per warning and in the same order.

    `margin` is negative by how much the rule is broken, in `unit`. Raises if the profile
    has a rule this list does not know, so a new rule cannot be dropped in silence.
    """
    q, rows = P.pose(q), []

    def add(kind, scope, joints, value, limit, margin, unit):
        rows.append(dict(kind=kind, scope=scope, joints=list(joints), value=round(float(value), 4),
                         limit=round(float(limit), 4), margin=round(float(margin), 4), unit=unit))
    for j in P.joints():
        lo, hi = j.limits
        if not lo - 1e-6 <= q[j.name] <= hi + 1e-6:
            low = q[j.name] < lo
            add('axis_limit', 'axis', [j.name], q[j.name], lo if low else hi,
                q[j.name] - lo if low else hi - q[j.name], 'deg')
    if 20. - 1e-6 <= q['thumb_opposition'] <= 70. + 1e-6 and q['thumb_cmc'] < 5. - 1e-6:
        add('thumb_cmc_floor', 'coupled', ['thumb_opposition', 'thumb_cmc'], q['thumb_cmc'], 5., q['thumb_cmc'] - 5., 'deg')
    plan = P.CONFIG['spread_plan']
    for (a, b), gap in P.finger_gaps(q).items():
        if gap < plan['min_gap']:
            add('neighbour_gap', 'coupled', [f'{a}_spread', f'{b}_spread'], gap, plan['min_gap'], gap - plan['min_gap'], 'mm')
    for f in P.FINGERS:
        cap = P._pip_cap(f, q)
        if q[f'{f}_pip'] > cap + 1e-6:
            add('pip_cap', 'coupled', [f'{f}_mcp', f'{f}_pip'], q[f'{f}_pip'], cap, cap - q[f'{f}_pip'], 'deg')
    for f, gap in P.curl_gaps(q).items():
        if gap < plan['curl_gap']:
            add('self_curl', 'coupled', [f'{f}_{k}' for k in BEND], gap, plan['curl_gap'], gap - plan['curl_gap'], 'mm')
    for pair, gap in P.drive_gaps(q).items():
        if gap < margin_mm and pair not in P._NEXT and pair not in P._NEIGHBOURS:
            add('drive_box', 'coupled', pair, gap, margin_mm, gap - margin_mm, 'mm')
    texts = P.motion_warnings(q, margin_mm=margin_mm)
    if len(texts) != len(rows):
        raise RuntimeError(f'profile gives {len(texts)} warnings, {len(rows)} are known here: {texts}')
    return [dict(row, text=text) for row, text in zip(rows, texts)]


def plate_constraints(q) -> list[dict]:
    """`motion_guard.plate_warnings` as records. The bare hand does not have this rule."""
    q = P.pose(q)
    rows = [dict(kind='plate_curl', scope='coupled', joints=[f'{f}_{k}' for k in BEND], value=round(gap, 4),
                 limit=G.PLATE_CURL_GAP, margin=round(gap - G.PLATE_CURL_GAP, 4), unit='mm')
            for f, gap in P.curl_gaps(q).items() if gap < G.PLATE_CURL_GAP]
    return [dict(row, text=text) for row, text in zip(rows, G.plate_warnings(q), strict=True)]


def _curl_ok(finger, bend) -> bool:
    """With the Plate cover on, which is the hand the audit checks."""
    q = P.pose({f'{finger}_{k}': v for k, v in zip(BEND, bend)})
    return P.curl_gaps(q)[finger] >= G.PLATE_CURL_GAP and q[f'{finger}_pip'] <= P._pip_cap(finger, q) + 1e-6


def _last(ok, start, stop) -> float:
    """Farthest value from `start`, which is ok, toward `stop` before the first refusal."""
    grid = np.linspace(start, stop, max(2, int(np.ceil(abs(stop - start))) + 1))
    for a, b in zip(grid, grid[1:]):
        if not ok(b):
            for _ in range(20):
                mid = (a + b) / 2
                a, b = (mid, b) if ok(mid) else (a, mid)
            return float(a)
    return float(stop)


def bend_ranges(q, finger: str) -> dict[str, dict]:
    """For a slider: the fixed travel of each bend joint and what self-curl leaves of it now.

    `now` holds the other two bends still. It is None if the pose itself is refused. It
    knows the curl rule only, so it is a hint for the hand on the slider, never a clearance.
    """
    q, out = P.pose(q), {}
    bend = [q[f'{finger}_{k}'] for k in BEND]
    limits = {j.name: j.limits for j in P.joints()}
    for i, k in enumerate(BEND):
        lo, hi = limits[f'{finger}_{k}']
        ok = lambda v: _curl_ok(finger, [*bend[:i], v, *bend[i + 1:]])
        inside = lo <= bend[i] <= hi and ok(bend[i])
        out[f'{finger}_{k}'] = dict(axis=[float(lo), float(hi)],
                                    now=[_last(ok, bend[i], lo), _last(ok, bend[i], hi)] if inside else None)
    return out


def limit_probes() -> list[dict]:
    """Moves that test the limits themselves, which no published path comes near.

    `axis`: each finger bend alone to both ends. `inside`: bend by bend to just inside the
    curl surface. `outside`: the same bends just past it, which must be refused.
    """
    limits, rows = {j.name: j.limits for j in P.joints()}, []

    def add(kind, finger, *bends):
        rows.append(dict(id=f"{kind}:{finger}:{'/'.join(f'{v:.4g}' for v in bends[-1])}", kind=kind,
                         waypoints=[P.pose({f'{finger}_{k}': float(v) for k, v in zip(BEND, b)}) for b in ((0., 0., 0.), *bends)]))
    for f in P.FINGERS:
        lo, hi = zip(*(limits[f'{f}_{k}'] for k in BEND))
        for i in range(3):
            for end in {lo[i], hi[i]} - {0}:
                add('axis', f, [end if k == i else 0. for k in range(3)])
        corner = lambda m: _curl_ok(f, (m, hi[1], hi[2]))
        if corner(hi[0]):                                   # the rule never bites: the corner itself is a probe
            add('inside', f, (hi[0], 0., 0.), (hi[0], hi[1], 0.), hi)
            continue
        onset = _last(corner, 0., hi[0])
        for m in (hi[0], (onset + hi[0]) / 2):
            full = _last(lambda p: _curl_ok(f, (m, p, hi[2])), 0., hi[1])    # most PIP with DIP closed
            top = _last(lambda p: _curl_ok(f, (m, p, 0.)), 0., hi[1])        # most PIP with DIP open
            for p in np.linspace(full + .01, top - .01, 4):
                d = _last(lambda x: _curl_ok(f, (m, p, x)), 0., hi[2])
                add('inside', f, (m, 0., 0.), (m, p, 0.), (m, p, max(0., d - INSIDE)))
                if d + OUTSIDE <= hi[2]:
                    add('outside', f, (m, 0., 0.), (m, p, 0.), (m, p, d + OUTSIDE))
    return rows


def published_paths(poses: Mapping | None = None) -> list[dict]:
    """The `slim.reach` moves with their own waypoints, ends moved to this skeleton's poses.

    `ends_moved` names the ends that differ from the table. Such a path is only a trial:
    `reach.load_table` rightly refuses that table until its owner solves the path again.
    """
    poses, rows = P.POSES if poses is None else poses, []
    for row in reach.load_table(verify_endpoints=False)['paths']:
        W, moved = [dict(zip(P.JOINTS, w['q_deg'])) for w in row['waypoints']], []
        for i in (0, -1):
            name = row['waypoints'][i]['name']
            named = poses.get(name.removesuffix('+fan').replace('contact_', 'pinch_'))
            if named is None:
                continue
            new = {j: W[i][j] if name.endswith('+fan') and j.endswith('_spread') else float(named[j]) for j in P.JOINTS}
            if max(abs(new[j] - W[i][j]) for j in P.JOINTS) > 1e-6:
                moved.append(name)
                W[i] = new
        rows.append(dict(id=row['id'], kind='published', waypoints=W, ends_moved=moved))
    return rows


def screen(waypoints) -> dict:
    """Broad screen along the real legs, first refusal with its records. Never says "clear"."""
    V = [np.array([P.pose(q)[j] for j in P.JOINTS]) for q in waypoints]
    if len(V) < 2:
        raise ValueError('a goal alone is not a move, give the start too')
    for i, (a, b) in enumerate(zip(V, V[1:]), 1):
        for t in G._leg_samples(a, b):
            q = dict(zip(P.JOINTS, (a + t * (b - a)).tolist()))
            rows = constraints(q) if P.motion_warnings(q) else plate_constraints(q)
            if rows:
                return dict(verdict='refused', leg=i, at=round(t, 5), constraints=rows)
    return dict(verdict='needs_mesh')


def report() -> dict:
    """Every published path and limit probe for the profile that is installed now."""
    rows = [dict({k: v for k, v in r.items() if k != 'waypoints'}, **screen(r['waypoints']))
            for r in published_paths() + limit_probes()]
    for r in rows:
        r['expected'] = 'refused' if r['kind'] == 'outside' else 'needs_mesh'
    try:
        G.allowlist()
        audit = 'same skeleton'         # says nothing about parts changed since, see motion_candidate.md
    except G.SceneError as exc:
        audit = str(exc)
    return dict(schema=SCHEMA, skeleton_sha256=G.profile_sha(), clearance_claim=None, existing_audit=audit,
                unexpected=[r['id'] for r in rows if r['verdict'] != r['expected']], moves=rows)


if __name__ == '__main__':
    result = report()
    print(json.dumps(result, indent=1))
    raise SystemExit(bool(result['unexpected']))
