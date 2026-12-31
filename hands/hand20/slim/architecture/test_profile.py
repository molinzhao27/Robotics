"""python -m pytest slim/architecture/test_profile.py  (from the HAND20 root)"""
from itertools import product

import numpy as np
import pytest

from slim import profile as P

REST_OF_FINGER = ('mcp', 'pip', 'dip')


def test_width_and_reach():
    xs = []
    lo, hi = P.drive_stack()
    for f in P.FINGERS:
        T = P.drive_frame(f'{f}_mcp')
        xs += [(T @ (x, y, 0, 1))[0] for x in (lo, hi) for y in (-8, 8)]
    assert max(xs) - min(xs) < 94
    assert P.tips()['middle'][1] == pytest.approx(198.2, abs=.1)


def test_fixed_stations():
    F = P.frames()
    for f in P.FINGERS:
        assert np.allclose(F[f'{f}_mcp'][:3, 3], P.CONFIG['digits'][f]['mcp'])
        base, mcp = F[f'{f}_spread'][:3, 3], F[f'{f}_mcp'][:3, 3]
        assert np.linalg.norm(base - mcp) == pytest.approx(24)
        assert np.allclose(P.drive_frame(f'{f}_spread')[:3, 0], (0, 0, 1))


def test_each_joint_moves_only_its_descendants():
    parent = {j.name: j.parent for j in P.joints()}
    for j in P.JOINTS:
        D = P.delta({j: 5.})
        for link in P.LINKS:
            walk = link
            while walk in parent and walk != j:
                walk = parent[walk]
            assert np.allclose(D[link], np.eye(4)) == (walk != j)


def test_every_bend_clears_at_zero_spread():
    rng = np.random.default_rng(0)
    for _ in range(1500):
        q = {}
        for f in P.FINGERS:
            for s in REST_OF_FINGER:
                lo, hi = P._BY_NAME[f'{f}_{s}'].limits
                q[f'{f}_{s}'] = rng.choice([lo, hi, rng.uniform(lo, hi)])
        assert min(P.finger_gaps(q).values()) >= P.CONFIG['spread_plan']['min_gap']


@pytest.mark.parametrize('bad', [
    {'index_spread': -15, 'middle_spread': 3, 'index_mcp': 95, 'middle_mcp': 95,
     'index_pip': 110, 'middle_pip': 110},
    {'ring_spread': -1.7, 'little_spread': -2.5},
    {'little_mcp': 95, 'little_pip': 110},
    {'little_mcp': 95, 'little_pip': 87, 'little_dip': 80},     # tip on its own spread drive
    {'little_mcp': 70, 'little_pip': 110, 'little_dip': 80}])
def test_known_conflicts_are_flagged_and_repaired(bad):
    assert P.motion_warnings(bad)
    assert not P.motion_warnings(P.feasible_pose(bad))


def test_feasible_pose_handles_random_finger_commands():
    rng = np.random.default_rng(4)
    for _ in range(300):
        q = {k: rng.choice([*P._BY_NAME[k].limits, rng.uniform(*P._BY_NAME[k].limits)])
             for k in P.JOINTS if 'thumb' not in k}
        r = P.feasible_pose(q)
        assert not P.motion_warnings(r)
        assert all(r[k] == q.get(k, 0.) or k.endswith(('spread', 'pip', 'dip')) for k in P.JOINTS)


def _curled(m, p, d):
    return {f'{f}_{s}': float(v) for f in P.FINGERS for s, v in zip(REST_OF_FINGER, (m, p, d))}


def test_dense_curl_grid():
    """Equal bends at zero spread. Only a real self-contact may be reduced."""
    need = P.CONFIG['spread_plan']['curl_gap']
    for bends in product(np.linspace(-5, 95, 9), np.linspace(0, 110, 9), np.linspace(0, 80, 5)):
        q = P.pose(_curled(*bends))
        assert min(P.finger_gaps(q).values()) >= P.CONFIG['spread_plan']['min_gap']
        r = P.feasible_pose(q)
        changed = {k for k in q if r[k] != q[k]}
        assert changed <= {f'{f}_{s}' for f in P.FINGERS for s in ('pip', 'dip')}
        assert bool(changed) == bool(P.motion_warnings(q))
        gaps = P.curl_gaps(q)
        for f in P.FINGERS:
            touched = f'{f}_pip' in changed or f'{f}_dip' in changed
            violated = gaps[f] < need or q[f'{f}_pip'] > P._pip_cap(f, q) + 1e-6
            assert touched == violated
    # The first finger bound refused this pose. Its solids are 2.4 apart.
    assert P.feasible_pose(_curled(95, 55, 40)) == P.pose(_curled(95, 55, 40))


def test_checks_never_change_a_command():
    bad = {'little_mcp': 95., 'little_pip': 110., 'little_dip': 80., 'index_spread': 2., 'middle_spread': -7.}
    keep = dict(bad)
    P.frames(bad), P.delta(bad), P.finger_gaps(bad), P.curl_gaps(bad)
    assert len(P.motion_warnings(bad)) >= 3 and bad == keep
    assert {k: P.pose(bad)[k] for k in bad} == keep


def test_real_fingers_stay_inside_the_outline():
    """Every vertex of the current finger CAD, in every direction the rule uses."""
    pytest.importorskip('cadquery')
    fingers = pytest.importorskip('slim.fingers')
    from slim import drives
    t = np.radians(np.arange(-60., 60.1, 2.))
    fan = np.column_stack((np.cos(t), -np.sin(t))).T
    solids = {}
    for p in [*fingers.build(), *drives.build()]:
        digit = next((f for f in P.FINGERS if f in p.name), None)
        if digit and p.link != 'palm' and not p.link.endswith('_spread') and 'screw' not in p.name:
            v = np.array([q.toTuple() for q in p.shape.tessellate(.1, .4)[0]])
            solids.setdefault(digit, []).append((p.link, np.c_[v, np.ones(len(v))]))
    assert solids.keys() == set(P.FINGERS)
    for digit, rows in solids.items():
        for m, p, d in product((-5, 45, 95), (0, 55, 110), (0, 40, 80)):
            q = {f'{digit}_spread': 1., f'{digit}_mcp': m, f'{digit}_pip': p, f'{digit}_dip': d}
            D, hull = P.delta(q), P._outline(digit, q) @ fan
            seen = np.vstack([(v @ D[link][:2].T) @ fan for link, v in rows])
            assert (seen.max(0) <= hull.max(0) + .02).all() and (seen.min(0) >= hull.min(0) - .02).all()


def test_finger_builder_agrees_on_self_contact():
    pytest.importorskip('cadquery')
    fingers = pytest.importorskip('slim.fingers')
    rng = np.random.default_rng(2)
    for _ in range(200):
        q = P.pose({k: rng.uniform(*P._BY_NAME[k].limits) for k in P.JOINTS if 'thumb' not in k})
        assert P.curl_gaps(q) == pytest.approx({f: fingers.base_gap(f, q) for f in P.FINGERS})


@pytest.mark.parametrize('name', P.POSES)
def test_named_poses(name):
    P.pose(name, check_limits=True)
    assert not P.motion_warnings(name)
    assert P.feasible_pose(name) == pytest.approx(P.pose(name), abs=1e-9)


def test_little_derating_and_pinch_little_limit():
    """Option C little (+4.0 mm L3) at MCP 95 asking 110/80 gives 80.216/62.607."""
    r = P.feasible_pose({'little_mcp': 95, 'little_pip': 110, 'little_dip': 80})
    assert r['little_pip'] == pytest.approx(80.2158, abs=1e-3)
    assert r['little_dip'] == pytest.approx(62.6074, abs=1e-3)
    assert not P.motion_warnings(r)
    assert 'pinch_little' in P.POSES
    assert 'hero' in P.POSES


def test_option_c_reach_and_coupled_curl_guard():
    """Option C preserves wrist-crease-to-tip reach within 0.3 mm and gates limit-cube curl."""
    personal_y = {'index': 188.37, 'middle': 198.24, 'ring': 185.26, 'little': 154.24}
    tips_n = P.tips('neutral')
    for f, target in personal_y.items():
        assert abs(tips_n[f][1] - target) <= 0.3

    # Published joint specs remain untouched; limit-cube corner is explicitly rejected.
    assert P.CONFIG['finger_limits']['mcp'] == [-5, 95]
    assert P.CONFIG['finger_limits']['pip'] == [0, 110]
    assert P.CONFIG['finger_limits']['dip'] == [0, 80]

    report = P.limit_cube_curl_report()
    for f in P.FINGERS:
        q = {f'{f}_mcp': 95.0, f'{f}_pip': 110.0, f'{f}_dip': 80.0}
        assert P.coupled_curl_warnings(q)
        assert report[f]['raw_curl_gap_mm'] < P.CONFIG['spread_plan']['curl_gap']
        assert report[f]['repaired_curl_gap_mm'] >= P.CONFIG['spread_plan']['curl_gap'] - 1e-3
        assert report[f]['repaired_pip_deg'] < 110.0


def test_thumb_cmc_floor_rule():
    """Thumb owner rule: thumb_cmc >= 5 deg whenever thumb_opposition is in [20, 70]."""
    assert P.motion_warnings({'thumb_opposition': 55.35, 'thumb_cmc': 4.84})
    assert P.motion_warnings({'thumb_opposition': 69.48, 'thumb_cmc': 4.39})
    with pytest.raises(ValueError, match='thumb_cmc'):
        P.feasible_pose({'thumb_opposition': 40.0, 'thumb_cmc': 4.9})
    assert not P.motion_warnings({'thumb_opposition': 55.0, 'thumb_cmc': 5.0})
    assert not P.motion_warnings({'thumb_opposition': 84.0, 'thumb_cmc': -9.0})
    for name in ('pinch_middle', 'pinch_ring'):
        assert P.POSES[name]['thumb_cmc'] >= 5.5


def test_primary_pinch_rejections_and_fist():
    """Check the floor, a separate drive-box conflict and the selected contact targets."""
    idle = (0.0, 15.0, 20.0, 10.0)
    bad_idx = {
        **{f'{d}_{s}': v for d in P.FINGERS for s, v in zip(('spread', 'mcp', 'pip', 'dip'), idle)},
        'index_spread': -0.05, 'index_mcp': 27.67, 'index_pip': 54.55, 'index_dip': 79.50,
        'thumb_opposition': 40.21, 'thumb_cmc': 3.75, 'thumb_mcp': 0.50, 'thumb_ip': 0.50,
    }
    w_idx = P.motion_warnings(bad_idx)
    assert any('thumb_cmc' in m for m in w_idx)
    conflict = P.motion_warnings({'thumb_opposition': 35., 'thumb_cmc': -5.})
    assert any('index_spread and thumb_mcp' in m for m in conflict)

    bad_mid = {
        **{f'{d}_{s}': v for d in P.FINGERS for s, v in zip(('spread', 'mcp', 'pip', 'dip'), idle)},
        'middle_spread': 3.26, 'middle_mcp': 34.48, 'middle_pip': 68.16, 'middle_dip': 61.23,
        'thumb_opposition': 55.30, 'thumb_cmc': 5.95, 'thumb_mcp': 0.77, 'thumb_ip': 0.67,
    }
    w_mid = P.motion_warnings(bad_mid)
    assert any('middle and ring fingers' in m for m in w_mid)

    assert P.CONFIG['poses']['fist']['index'] == [0, 53, 94, 61]
    assert P.CONFIG['poses']['fist']['thumb'] == pytest.approx([58.75359705, 59., 53.0934927, 0.], abs=1e-7)
    assert P.CONFIG['poses']['pinch'] == P.CONFIG['poses']['pinch_index']
    # The nearest screened drive to the index spread motor at pinch_index is the CMC.
    dg = P.drive_gaps('pinch_index')
    idx_tmcp = dg.get(('index_spread', 'thumb_mcp'), dg.get(('thumb_mcp', 'index_spread')))
    assert idx_tmcp == pytest.approx(20.744297454611196, abs=1e-6)
    assert dg['index_spread', 'thumb_cmc'] == pytest.approx(4.901644524792417, abs=1e-5)
    assert idx_tmcp >= 0.40


def test_pinned_profile_hash():
    import hashlib, json
    digest = hashlib.sha256(json.dumps(P.CONFIG, sort_keys=True).encode()).hexdigest()
    assert digest == 'f73037e5c20567623caaef7aa307417fd6bacef3d74b0de211ba2c0d6f29072e'


def test_screen_is_labelled_as_a_screen():
    """New names, same functions. The words must not promise a clear pose."""
    assert P.broad_screen is P.motion_warnings and P.repair_to_screen is P.feasible_pose
    assert 'NOT mean clear' in P.motion_warnings.__doc__
    assert 'NOT a clearance check' in P.feasible_pose.__doc__
