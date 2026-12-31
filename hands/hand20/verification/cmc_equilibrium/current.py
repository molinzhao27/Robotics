"""Check the R120 L8 B1-S3 CMC bank and distinguish stored poses from interpolated ones.

Run with python -m verification.cmc_equilibrium.current --out REPORT.json.
The command emits the measurements even when a sample fails the rest screen.
No production geometry, route, bank or release file is generated.
"""
from __future__ import annotations

import argparse
from collections import defaultdict
from hashlib import sha256
import json
from pathlib import Path

import numpy as np

from engineering.cmc_retention import model as M
from slim import profile
from slim.architecture import motion_guard as guard
from slim.reach import paths
from slim.wiring import rod, routes, shapes, simulate
from verification.cmc_equilibrium import audit, solve as S

ROOT = Path(__file__).resolve().parents[2]
SKELETON = 'f73037e5c20567623caaef7aa307417fd6bacef3d74b0de211ba2c0d6f29072e'
STAMP = '0ba8aacb2a20a409'
PINS = {
    'slim/architecture/profile.json': '065c7ac18f44363fc9144e2e4ec0b74dd28e2f8f62b390d5ad4f671f95edc6c5',
    'slim/profile.py': '85401675aad6b11430091d92f962a61e7e2d0baa33983d4d9cdffbec99c4dad1',
    'slim/palm.py': '661e74ac8016be14eecaf2ace075d9b3901c4c00dd033c3158d5e64a51bf4956',
    'slim/architecture/motion_guard.py': '0a9e0f6aac6856543f4c18e55f61b19af8159496b2817dd258590d6cd22af7a9',
    'slim/reach/paths.py': '9e005eccc2b7a051427613e03975f4cb17a105a5c1d06694d760cf165e88ab3d',
    'slim/reach/results/waypoints.json': '336cc44d7fbe7a389a02c7dca5e9532fbef9282ce88adf1fea571709bb6c78d8',
    'slim/reach/results/contacts.json': '74e453d0499a321e2645542fbc68ec689218caa57317d8991ecb775a278d0f6f',
    'slim/wiring/routes.py': 'cc4f42150e9b3781f9f9a56898d430cd09ea8ae516b93cc598b04eaae03606db',
    'slim/wiring/rod.py': '076c74ef3405347107a47e54e401cf8f8cab0dd8fdd4dc9536f1024ea54e0ef5',
    'slim/wiring/simulate.py': '3c19042a97a27af05208a7fd2f0f6c3082a01b678d1f9879bec9d08490393ad3',
    'slim/wiring/shapes.py': '4db310d2b57a1ac1778c821ed4819ce38dc29e17b776de6cb56226aebb434728',
    'slim/wiring/shapes.npz': '786f0674f5a422d8605882424c5459882338129426352686a28be55ea823e2e5',
    'slim/wiring/summary.json': '5d5bf0a7983a2b768193e43ca7cdfaa7afe4363f952027fcf12952a37cc46618',
}
LENGTHS = [53.281921730554174, 55.27112993330322, 57.29406134355889, 59.34793274228042]
ANGLES = np.arange(-15., 66., 8.)


def require(condition, message):
    if not condition:
        raise ValueError(message)


def check_sources(root=ROOT):
    for name, expected in PINS.items():
        require(sha256((root / name).read_bytes()).hexdigest() == expected, 'changed input ' + name)


def bank():
    """Bind the approved solver, four-lane ordering, clamps and actual stored positions."""
    check_sources()
    for module in (profile, guard, paths, routes, rod, shapes, simulate, M, S, audit):
        require(Path(module.__file__).resolve().is_relative_to(ROOT), 'mixed source trees')
    meta = json.loads(shapes.SUMMARY.read_text())
    thumb = profile.CONFIG['digits']['thumb']
    require(guard.profile_sha() == SKELETON and (thumb['roll'], thumb['seat_cant_deg']) == (-120, 8),
            'expected the R120 L8 profile')
    require(meta['stamp'] == simulate.stamp() == STAMP and meta['solver'] == simulate.solver_meta()
            and meta['sources'] == simulate.sources() and meta['wire_od'] == routes.OD == .63
            and routes.PITCH == .75 and routes.OBSTACLE_MODE == 'free' and not routes.INCLUDE_OUTER_X,
            'foreign solver or wire data')
    require(audit.REST == .02 and audit.JUMP == .25 and S.TOL == M.TOL == simulate.MAX_RESIDUAL == 1e-5
            and simulate.TOL == 1e-6 and np.isclose(routes.OUTER_X, -10.85)
            and routes.GAP == .4 and np.isclose(M.ZONE, 11.25), 'changed screens')
    require(M.NAME == S.NAME == 'thumb_cmc' and routes.following(S.NAME)[1].name == 'thumb_mcp'
            and tuple(routes.following(S.NAME)[0].limits) == (-15., 65.), 'wrong crossing')
    r = routes.route(S.NAME)
    require((r.exit, r.enter) == (27.507, 86.541) and r == M.RELEASED, 'wrong clamp headings')
    require(np.allclose(S.lengths(), LENGTHS, rtol=0, atol=1e-9)
            and np.allclose(M.lengths(r), LENGTHS, rtol=0, atol=1e-9), 'wrong free lengths')
    data = shapes._data()
    angles, nodes = data['thumb_cmc.angles'], data['thumb_cmc.nodes']
    require(np.array_equal(angles, ANGLES) and nodes.shape == (11, 4, 44, 3) and np.isfinite(nodes).all(),
            'wrong motion bank')
    expected = np.stack([p for p, _ in routes.strip(r.y, r.z, r.enter, -routes.OFFSETS)])
    for q, x in zip(angles, nodes, strict=True):
        transform = routes._relative(S.NAME, float(q))
        received = (x[:, -1] - transform[:3, 3]) @ transform[:3, :3]
        require(np.allclose(received, expected, rtol=0, atol=1e-9), 'T19 row reversal missing')
        require(pin_error(x, q) < 1e-9, 'wrong lane, clamp point or tangent')
        require(np.array_equal(x, S.released(float(q))), 'live crossing differs at stored angle')
    return angles, nodes


def pin_error(x, q):
    """Largest mismatch at either end or either tangent node, before any re-pinning."""
    require(x.shape == (4, 44, 3) and np.isfinite(x).all(), 'invalid CMC shape')
    r = routes.route(S.NAME)
    fixed = rod.pin(x.copy(), routes.start_strip(r), routes.ends(S.NAME, q, r), S.lengths() / (x.shape[1] - 1))
    return S.distance(x, fixed)


def commands():
    table = paths.load_table()
    require(len({m['id'] for m in table['paths']}) == len(table['paths']) == 44
            and sum(len(m['waypoints']) for m in table['paths']) == 204, 'incomplete move table')
    uses = defaultdict(set)
    for pose in profile.POSES:
        uses[profile.pose(pose)[S.NAME]].add(pose)
    index = table['joints'].index(S.NAME)
    for move in table['paths']:
        for knot in move['waypoints']:
            uses[float(knot['q_deg'][index])].add(knot['name'])
    return {q: sorted(names) for q, names in sorted(uses.items())}


def station(q, x):
    """Evaluate the stored or interpolated curve before and after relaxation."""
    mismatch = pin_error(x, q)
    require(mismatch < audit.REST, 'clamps alone displace this shape beyond the rest limit')
    obstacles = S.obstacles(q)
    require(len(obstacles) == 4 and all(isinstance(o, rod.Can) for o in obstacles), 'wrong obstacles')
    settled, info = S.settle(x, q, planes=False, tol=simulate.TOL)
    moved = S.distance(x, settled)
    # M.out_of includes the clamped nodes. S.zone excludes both tangent nodes at each end.
    before = M.row(x, info, q, M.RELEASED, S.lengths())
    after = M.row(settled, info, q, M.RELEASED, S.lengths())
    zone = before['out']
    strict = [v + routes.GAP for v in zone]
    g1 = np.concatenate([guard._moving_curve(w, tails=False) for w in shapes._tails(x)])
    g1_strict = [v + routes.GAP for v in M.out_of(g1, q)]
    reasons = []
    row = dict(q=float(q), moved=moved, residual=info['residual'], settled=info['settled'],
               at_rest=bool(info['settled'] and moved < audit.REST), pin_error_mm=mismatch,
               radius_mm=before['R'], settled_radius_mm=after['R'], lane_gap_mm=before['wire_gap'],
               settled_lane_gap_mm=after['wire_gap'], hard_gap_mm=before['hard_gap'],
               settled_hard_gap_mm=after['hard_gap'], settled_strict_excess_mm=[v + routes.GAP for v in after['out']],
               zone_excess_mm=zone, strict_excess_mm=strict, g1_sample_excess_mm=g1_strict)
    if max(*strict, *g1_strict, *row['settled_strict_excess_mm']) > 0:
        reasons.append('outside strict rear plane')
    if min(row['lane_gap_mm'], row['settled_lane_gap_mm']) < 0:
        reasons.append('jacket overlap')
    if min(row['hard_gap_mm'], row['settled_hard_gap_mm']) < 0:
        reasons.append('motor or seat contact')
    if min(row['radius_mm'], row['settled_radius_mm']) <= 5.2:
        reasons.append('failed 5.2 mm bend screen')
    row['refused'] = audit.verdict([row], {}) + [f'{q:g} deg {reason}' for reason in reasons]
    return row


def follow(angles, nodes):
    """Walk from each limit with the settled previous shape as the only warm start."""
    refs = []
    for order in (slice(None), slice(None, None, -1)):
        grid = angles[order]
        seq = S.follow(nodes[order][0], grid, float(grid[0]), planes=False, tol=simulate.TOL)
        by_q = {float(q): x for q, (x, _) in zip(grid, seq, strict=True)}
        distances = audit.branch(angles, nodes, by_q)
        failures = audit.verdict([], distances)
        failures.extend(f"{info['q']:g} deg did not settle" for _, info in seq if not info['settled'])
        refs.append(dict(start_deg=float(grid[0]), residual_max=max(info['residual'] for _, info in seq),
                         settled=sum(info['settled'] for _, info in seq),
                         from_bank_mm=[distances[float(q)] for q in angles], refused=failures))
    return refs


def measure():
    angles, nodes = bank()
    uses = commands()
    stored = [station(q, x) for q, x in zip(angles, nodes, strict=True)]
    directed = follow(angles, nodes)
    requested = [dict(station(q, S.released(q)), names=names) for q, names in uses.items()]
    midpoints = [station(float(q), S.released(float(q))) for q in (angles[:-1] + angles[1:]) / 2]
    groups = dict(stored=stored, travel=directed, commanded=requested, midpoints=midpoints)
    failures = {name: [reason for row in rows for reason in row['refused']] for name, rows in groups.items()}
    return dict(schema='hand20.cmc_equilibrium.r120l8.v1', source_sha256=PINS, wire_stamp=STAMP,
                skeleton_sha256=SKELETON, route=S.NAME, loom='loom_thumb_mcp', assigned_free_mm=LENGTHS,
                rest_mm=audit.REST, jump_mm=audit.JUMP, residual_limit=S.TOL, solver_target=simulate.TOL,
                rear_frames=['T18', 'T19'], commanded_routes=44, waypoint_occurrences=204, refused=failures, **groups,
                physical_release=False, motor_approval=False)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--out', type=Path, required=True)
    args = p.parse_args()
    if args.out.exists():
        p.error('choose a new diagnostic output file')
    report = measure()
    with args.out.open('x', encoding='utf-8') as f:
        f.write(json.dumps(report, indent=2, allow_nan=False) + '\n')
    for group, problems in report['refused'].items():
        print(group, len(report[group]), 'rows', len(problems), 'refusals', *problems)
    return 2 if any(report['refused'].values()) else 0


if __name__ == '__main__':
    raise SystemExit(main())
