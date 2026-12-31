"""Solve the crossings over their full travel and store the shapes.

python -m slim.wiring.simulate --jobs 2             # shapes.npz and summary.json
python -m slim.wiring.simulate --fixed              # palm runs only
python -m slim.wiring.simulate --sensitivity NAME   # cutting error and path checks
"""
from __future__ import annotations

import argparse
import hashlib
import json
from multiprocessing import get_context
from pathlib import Path

import numpy as np

from slim.profile import CONFIG, DIGITS, drive_frame
from slim.wiring import feeds, rod, routes, wrist_feed

HERE = Path(__file__).parent
SHAPES, SUMMARY = HERE / 'shapes.npz', HERE / 'summary.json'
NODES, STEP = 44, 8.
THUMB_OPP_STEP = 2.5
ITERS, TOL, MAX_RESIDUAL = routes.DEFAULT_ITERS, routes.DEFAULT_TOL, routes.MAX_RESIDUAL
MOVING_DTYPE = 'f8'


# --- wire211 provenance extension: algorithm hashes in stamp() and solver_meta() ---
def algorithm_hashes():
    """SHA-256 of wiring solver algorithm modules so silent code edits invalidate stamp."""
    return {
        f'{name}_sha256': hashlib.sha256((HERE / f'{name}.py').read_bytes()).hexdigest()
        for name in ('rod', 'routes', 'feeds', 'wrist_feed', 'simulate')
    }


def stamp():
    """Changes when a layout, limit or frame behind the stored wires changes."""
    clean = lambda a: (np.round(np.asarray(a, float), 3) + 0.).tolist()
    key = [[n, clean(list(vars(routes.route(n)).values())), clean(routes.following(n)[0].limits),
            clean(routes._relative(n, 0.))] for n in routes.CROSSINGS]
    key += [[d, clean(drive_frame(routes.CHAIN[d][0].name)), clean(feeds.VIA[d]),
             feeds.SLACK.get(d, 4.)] for d in DIGITS]
    key.append(clean([*feeds.ENTER['finger'], *feeds.ENTER['thumb'], *feeds.JX, feeds.SADDLE_X,
                      feeds.SADDLE_Y, feeds.SADDLE_PITCH, feeds.ROW, *np.ravel(feeds.STATIONS),
                      feeds.LEAN, routes.OD, routes.PITCH, routes.WIRE_X, routes.OUTER_X, routes.BONE_X,
                      wrist_feed.TAPE_W_NOM, wrist_feed.TAPE_Z_SOLVE, *wrist_feed.TAPE_Y_SOLVE,
                      *wrist_feed.LEGS_SOLVE, wrist_feed.NODES, wrist_feed.GAP, wrist_feed.SLOT_Z,
                      NODES, STEP, THUMB_OPP_STEP,
                      *np.ravel(routes.BRACE_EDGE), *routes.BRACE_Z, routes.BRACE_GAP]))
    key.append([routes.OBSTACLE_MODE, bool(routes.INCLUDE_OUTER_X), bool(routes.INCLUDE_BONE_X),
                bool(routes.INCLUDE_BRACE_BOX), int(ITERS), float(TOL), float(MAX_RESIDUAL), MOVING_DTYPE])
    key.append(algorithm_hashes())  # wire211: bind solver algorithm hashes
    return hashlib.sha256(json.dumps(key).encode()).hexdigest()[:16]


def run(name):
    step = THUMB_OPP_STEP if name == 'thumb_opposition' else STEP
    result = routes.solve(name, nodes=NODES, step=step, iters=ITERS, tol=TOL, max_residual=MAX_RESIDUAL)
    info = routes.measure(name, result)
    shapes = np.stack([x for x, _ in result['shapes'].values()])
    # Curvature range per wire point over the travel, the driver of strand strain.
    k = np.stack([rod.curvature(x) for x in shapes])
    size = np.linalg.norm(k, axis=3)
    info['curvature_swing'] = float((size.max(0) - size.min(0)).max())
    info['layout'] = list(vars(result['route']).values())
    return name, np.array(info['angles']), shapes, info


def _fixed(pool=None):
    field = feeds.palm_field()
    if pool is None:
        rows = [feeds.solve(d, field) for d in feeds.PORTS]
    else:
        rows = pool.starmap(feeds.solve, [(d, field) for d in feeds.PORTS], chunksize=1)
    wrist_rows = wrist_feed.solve_rows(fail_closed=True)
    merged = [(d, wrist_rows[d], feed_pair) for d, _, feed_pair in rows]
    ends = ('wrist', 'feed')
    return ({f'{d}.{k}': np.round(y, 4).astype('f4') for d, *two in merged for k, (y, _) in zip(ends, two)},
            {f'{d}.{k}': feeds.show(m) for d, *two in merged for k, (_, m) in zip(ends, two)})


def sources():
    """SHA-256 hashes of the profile, canonical skeleton, and palm geometry."""
    slim_dir = HERE.parent
    profile_path = slim_dir / 'architecture' / 'profile.json'
    palm_path = slim_dir / 'palm.py'
    return {
        'profile_sha256': hashlib.sha256(profile_path.read_bytes()).hexdigest(),
        'skeleton_sha256': hashlib.sha256(
            json.dumps(CONFIG, sort_keys=True).encode()
        ).hexdigest(),
        'palm_sha256': hashlib.sha256(palm_path.read_bytes()).hexdigest(),
    }


def solver_meta():
    return {
        'obstacle_mode': routes.OBSTACLE_MODE,
        'include_outer_x': bool(routes.INCLUDE_OUTER_X),
        'include_bone_x': bool(routes.INCLUDE_BONE_X),
        'include_brace_box': bool(routes.INCLUDE_BRACE_BOX),
        'bone_x_mm': float(routes.BONE_X),
        'nodes': int(NODES),
        'step_deg': float(STEP),
        'thumb_opp_step_deg': float(THUMB_OPP_STEP),
        'iters': int(ITERS),
        'tol': float(TOL),
        'max_residual_guard': float(MAX_RESIDUAL),
        'moving_dtype': MOVING_DTYPE,
        'moving_rounding': None,
        'algorithm_hashes': algorithm_hashes(),  # wire211: bind solver algorithm hashes
    }


def _format_crossing_info(info):
    out = {}
    for k, val in info.items():
        if k in ('residual', 'length_error'):
            out[k] = float(val)
        elif isinstance(val, list):
            out[k] = [round(v, 4) for v in val]
        else:
            out[k] = round(val, 4)
    return out


def _write(arrays, crossings, fixed):
    np.savez_compressed(SHAPES, **{**arrays, 'stamp': stamp()})
    SUMMARY.write_text(json.dumps(dict(stamp=stamp(), sources=sources(), solver=solver_meta(),
                                       wire_od=routes.OD, pitch=routes.PITCH,
                                       crossings=crossings, fixed=fixed),
                                  indent=1) + '\n')


def _solve_moving_rows(jobs=1):
    if jobs <= 1:
        return [run(n) for n in routes.CROSSINGS]
    with get_context('spawn').Pool(jobs) as pool:
        return pool.map(run, routes.CROSSINGS, chunksize=1)


def store(jobs=1):
    rows = _solve_moving_rows(jobs)
    if jobs <= 1:
        nodes, fixed = _fixed(None)
    else:
        with get_context('spawn').Pool(jobs) as pool:
            nodes, fixed = _fixed(pool)
    arrays = {f'{n}.angles': a.astype(MOVING_DTYPE) for n, a, _, _ in rows}
    arrays |= {f'{n}.nodes': s.astype(MOVING_DTYPE) for n, _, s, _ in rows}
    out = {n: _format_crossing_info(info) for n, _, _, info in rows}
    _write(arrays | nodes, out, fixed)
    return out


def store_moving(jobs=1):
    """Re-solve moving crossings only, keeping static wrist/palm arrays verbatim."""
    old = {k: v for k, v in np.load(SHAPES).items() if k != 'stamp'}
    fixed = json.loads(SUMMARY.read_text())['fixed']
    rows = _solve_moving_rows(jobs)
    arrays = {f'{n}.angles': a.astype(MOVING_DTYPE) for n, a, _, _ in rows}
    arrays |= {f'{n}.nodes': s.astype(MOVING_DTYPE) for n, _, s, _ in rows}
    out = {n: _format_crossing_info(info) for n, _, _, info in rows}
    _write(old | arrays, out, fixed)
    return out


def store_fixed(jobs=1):
    """New palm runs only. The joint crossings must be unchanged, tests confirm that."""
    old = {k: v for k, v in np.load(SHAPES).items() if k != 'stamp'}
    if jobs <= 1:
        nodes, fixed = _fixed(None)
    else:
        with get_context('spawn').Pool(jobs) as pool:
            nodes, fixed = _fixed(pool)
    _write(old | nodes, json.loads(SUMMARY.read_text())['crossings'], fixed)
    return fixed


def sensitivity(name):
    """Length errors, then a one-way sweep from one limit to the other."""
    rows = {}
    cases = {'nominal': 0., 'all +0.5': .5, 'all -0.5': -.5,
             **{f'alternate +-{e}': e * np.array([1, -1, 1, -1]) for e in (.1, .2, .5)}}
    for label, trim in cases.items():
        m = routes.measure(name, routes.solve(name, nodes=32, step=12., trim=trim))
        rows[label] = {k: round(m[k], 3) for k in
                       ('min_radius', 'at', 'wire_gap', 'residual')}
    # Start from the solved upper limit and walk to the lower one and back.
    r = routes.solve(name, nodes=32, step=12.)
    qs, L = list(r['shapes']), r['lengths']
    s, h = routes.start_strip(r['route']), L / 31
    x, last, drift = r['shapes'][qs[-1]][0], qs[-1], 0.
    for q in qs[::-1] + qs[1:]:
        x = rod.pin(routes.carry(x, name, last, q), s, routes.ends(name, q, r['route']), h)
        x, _ = rod.relax(x, h, routes.OD, routes.obstacles(name, q))
        drift = max(drift, float(np.linalg.norm(x - r['shapes'][q][0], axis=2).max()))
        last = q
    rows['largest shape change with direction'] = round(drift, 3)
    return rows


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--jobs', type=int, default=1)
    p.add_argument('--fixed', action='store_true', help='only the wires that never move')
    p.add_argument('--moving', action='store_true', help='only the moving joint crossings (preserve static wrist/palm)')
    p.add_argument('--sensitivity', nargs='*', metavar='NAME')
    a = p.parse_args()
    if a.fixed:
        print(json.dumps(store_fixed(a.jobs), indent=1))
    elif a.moving:
        for n, i in store_moving(a.jobs).items():
            print(f"{n:17s} R {i['min_radius']:5.2f} at {i['at']:6.1f}  wire gap {i['wire_gap']:+.3f}"
                  f"  obstacle {i['obstacle_gap']:+.3f}  length {i['length_error']:.2e}  res {i['residual']:.2e}")
    elif a.sensitivity is None:
        for n, i in store(a.jobs).items():
            print(f"{n:17s} R {i['min_radius']:5.2f} at {i['at']:6.1f}  wire gap {i['wire_gap']:+.3f}"
                  f"  obstacle {i['obstacle_gap']:+.3f}  length {i['length_error']:.0e}  res {i['residual']:.0e}")
    else:
        for n in a.sensitivity or routes.CROSSINGS:
            print(n, *(f'  {k}: {v}' for k, v in sensitivity(n).items()), sep='\n', flush=True)
