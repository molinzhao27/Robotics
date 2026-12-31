"""Checks of the checker itself, on the real meshed hand. About a minute, one thread.

    HAND20_ROOT=... REACH_WORK=... python -m pytest -q slim/reach/test_reach.py
"""
import json
import os
from pathlib import Path
import sys

import numpy as np
import pytest

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
ROOT = Path(os.environ.get('HAND20_ROOT', HERE.parents[1]))
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))
WORK = Path(os.environ.get('REACH_WORK', '/nonexistent'))
REV = os.environ.get('REACH_REVISION', 'full_plate')
TABLE = Path(os.environ.get('REACH_TABLE', HERE / 'results/waypoints.json'))
HAS_WORK = (WORK / 'cache' / REV / 'bodies.json').is_file()
NEED_WORK = pytest.mark.skipif(not HAS_WORK, reason='set REACH_WORK to a folder that holds a meshed revision')


def test_path_reader_and_shipped_table():
    """Verify the stdlib/NumPy path reader works without CadQuery or FCL."""
    from slim import profile as P
    from slim.reach import get_path, list_paths, load_table, sample

    table = load_table(TABLE, verify_endpoints=True)
    ids = list_paths(table)
    assert len(ids) == 44
    for f in P.FINGERS:
        p = get_path('rest', f'pinch_{f}', table=table)
        rev = get_path(f'pinch_{f}', 'rest', table=table)
        assert not p['reversed'] and rev['reversed']
        q_end = sample(p, 1.0)
        assert q_end == pytest.approx(P.POSES[f'pinch_{f}'], abs=1e-6)
        assert sample(rev, 0.0) == pytest.approx(q_end, abs=1e-6)
        assert sample(rev, 1.0) == pytest.approx(sample(p, 0.0), abs=1e-6)
        for u in (0.0, 0.25, 0.5, 0.75, 1.0):
            q = sample(p, u)
            assert not P.motion_warnings(q)
            assert P.feasible_pose(q) == pytest.approx(q, abs=1e-6)
    assert 'pinch_little' in P.POSES
    hero = get_path('rest', 'hero', table=table)
    assert sample(hero, 1.0) == pytest.approx(P.POSES['hero'], abs=1e-6)


def test_repaired_fist_paths_in_table():
    """Verify rest>fist and contact_index>fist lift thumb_cmc >= 40 deg before closing to fist."""
    from slim import profile as P
    from slim.reach import get_path, load_table, sample

    table = load_table(TABLE, verify_endpoints=True)
    cmc_idx = P.JOINTS.index('thumb_cmc')
    for start, fan in ((s, f) for s in ('rest', 'open', 'personal', 'contact_index', 'contact_middle')
                       for f in ('slim', 'personal')):
        p = get_path(start, 'fist', fan=fan, table=table)
        last = p['waypoints'][-2]              # the number of vias is free, the lift right before the fist is not
        assert last['name'].startswith('via') and last['q_deg'][cmc_idx] >= 40.0
        for u in np.linspace(0.0, 1.0, 21):
            q = sample(p, float(u))
            assert not P.motion_warnings(q)
            assert P.feasible_pose(q) == pytest.approx(q, abs=1e-6)


def test_pulp_inset_rule_positive_and_negative_controls():
    """Verify geometry-derived pulp inset rule (>=1.5 mm past cup mouth, >=10.5 mm) and fail-closed boundary_max_curl."""
    import reach_paths as H
    from slim.reach import get_path, load_table

    # Synthetic positive controls 3.36 and 6.57 mm beyond the cup mouth.
    assert H.pulp_contact_ok(12.14, 8.78)
    assert H.pulp_contact_ok(15.35, 8.78)
    # Reject points just inside the rim or on the DIP hinge neck.
    assert not H.pulp_contact_ok(12.38, 12.35)
    assert not H.pulp_contact_ok(9.80, 8.00)
    # Fail-closed gate: out-of-bounds boundary_max_curl is never a verified staged pose
    table = load_table(TABLE, verify_endpoints=True)
    with pytest.raises(KeyError):
        get_path('rest', 'boundary_max_curl', table=table)


@pytest.fixture(scope='module')
def m():
    if not HAS_WORK:
        pytest.skip('set REACH_WORK to a folder that holds a meshed revision')
    from reach_model import Model
    return Model(ROOT, WORK / 'cache' / REV)


@pytest.fixture(scope='module')
def table():
    if not HAS_WORK:
        pytest.skip('set REACH_WORK to a folder that holds a meshed revision')
    return json.loads(TABLE.read_text())


def random_pose(m, rng):
    lo, hi = np.array([m.J[n].limits for n in m.P.JOINTS], float).T
    return lo + rng.random(20) * (hi - lo)


@NEED_WORK
def test_cache_is_for_these_sources(m):
    import reach_bodies
    assert m.record['source_sha256'] == reach_bodies.source_hashes(ROOT)
    assert m.record['largest_deviation_mm'] <= .035


@NEED_WORK
def test_rate_bound_exceeds_real_speeds(m):
    """The motion bound must never be slower than any actual surface point."""
    rng, eps = np.random.default_rng(3), 1e-5
    for _ in range(12):
        q, dq = random_pose(m, rng), rng.normal(size=20)
        D = [m.P.delta(dict(zip(m.P.JOINTS, q + s * eps * dq))) for s in (0, 1)]
        bound = m.speed @ np.radians(abs(dq))
        for r in rng.choice(len(m.pairs), 60, replace=False):
            a, b = m.pa[r], m.pb[r]
            va, vb = (np.vstack([m.verts[i] for i in g['ids']])[::37] for g in (a, b))
            speeds = []
            # Seen from the palm, both sides together must cover the closing speed.
            root = [n for n in m.paths[a['link']] if n in m.paths[b['link']]]
            base = root[-1] if root else 'palm'
            for g, v in ((a, va), (b, vb)):
                rel = [np.linalg.inv(d[base]) @ d[g['link']] for d in D]
                p = [v @ x[:3, :3].T + x[:3, 3] for x in rel]
                speeds.append(np.linalg.norm(p[1] - p[0], axis=1).max() / eps)
            assert sum(speeds) <= bound[r] * (1 + 1e-6) + 1e-4


@NEED_WORK
def test_bracket_against_dense_samples(m):
    """The bound sits below every dense sample and within tolerance of the smallest."""
    import reach_targets as T
    from reach_model import CAP
    rng = np.random.default_rng(5)
    for a, b in (('open', 'rest'), ('personal', 'pinch_index'), ('spread', 'rest')):
        q0, q1 = T.vector(m, a), T.vector(m, b)
        f = T.finger_of(b)
        got, _ = m.minimum(q0, q1, f, tol=.05)
        for t in rng.random(60):
            for k, (d, _) in m.at(q0 + t * (q1 - q0), f).items():
                if got[k]['bound'] is not None:
                    assert got[k]['bound'] <= d + 1e-9
        for k, g in got.items():
            if g['bound'] is not None and g['gap'] < CAP:
                assert g['gap'] - g['bound'] <= .05 + 2 * m.chord + 1e-3


@NEED_WORK
def test_short_collision_between_clear_ends_is_found(m):
    import reach_targets as T
    q0, q1 = T.vector(m, 'rest'), T.vector(m, 'fist')
    ends = [min(d for d, _ in m.at(q).values()) for q in (q0, q1)]
    assert min(ends) > .4
    got, _ = m.minimum(q0, q1)
    assert got['thumb']['hit'] and got['thumb']['bound'] is None


@NEED_WORK
def test_mesh_distance_matches_exact_solids(m):
    import reach_targets as T
    for name in ('neutral', 'rest', 'fist', 'pinch_ring'):
        q = T.vector(m, name)
        for d, pair in m.at(q).values():
            if pair and not any(n.startswith('plan_') for n in pair):
                assert abs(m.exact(q, pair)['gap'] - d) <= 2 * m.chord + 1e-3


@NEED_WORK
def test_reused_motor_meshes_sit_on_their_solids(m):
    for i, b in enumerate(m.bodies):
        if 'thumb' in b['name'] and b['name'].endswith(('_stator', '_rotor', '_screw_1', '_tail')):
            box = m.shape(b['name'])[0].BoundingBox(1e-3)
            v = m.verts[i]
            assert np.allclose(v.min(0), (box.xmin, box.ymin, box.zmin), atol=.06)
            assert np.allclose(v.max(0), (box.xmax, box.ymax, box.zmax), atol=.06)


@NEED_WORK
def test_contact_is_only_allowed_for_the_named_pair(m):
    kinds = m.kinds('index')
    allowed = [p for p, k in zip(m.pairs, kinds) if k in ('target', 'touch')]
    assert allowed and all({a[0], b[0]} == {'thumb_ip', 'index_dip'} for a, b in allowed)
    assert not any(k in ('target', 'touch') for k in m.kinds())


@NEED_WORK
def test_waypoint_table(m, table):
    import reach_paths as H
    import reach_targets as T
    limits = np.array([m.J[n].limits for n in table['joints']])
    assert table['joints'] == list(m.P.JOINTS) and table['geometry_key'] == m.record['key']
    assert [p['id'] for p in table['paths']] == [f'{a}>{b}' for a, b in H.legs()]
    for p in table['paths']:
        w = p.get('waypoints')
        assert w, p['id']
        s, q = np.array([x['s'] for x in w]), np.array([x['q_deg'] for x in w])
        assert s[0] == 0 and s[-1] == 1 and (np.diff(s) > 0).all()
        assert (q >= limits[:, 0] - 1e-9).all() and (q <= limits[:, 1] + 1e-9).all()
        a, b = p['id'].split('>')
        for name, near in ((a, w[1]), (b, w[-2])):
            if name.startswith('contact_'):
                assert near['name'].startswith('pregrasp_' + T.finger_of(name))
        assert not any(m.allowed(x) for x in q)


def test_original_angle_limits_are_enforced_before_rounding():
    from slim.reach.contact_rules import on_pad
    for lateral in [-45., 45.]:
        for pitch in [-30., 80.]:
            assert on_pad(dict(lateral_deg=lateral, pitch_deg=pitch))
            assert not on_pad(dict(lateral_deg=lateral * (1 + 1.e-8), pitch_deg=pitch))
            assert not on_pad(dict(lateral_deg=lateral, pitch_deg=pitch * (1 + 1.e-8)))
    for lateral,pitch in [(53., 2.),(14.,88.),(np.nan, 30.),(22., np.inf)]:
        assert not on_pad(dict(lateral_deg=lateral,pitch_deg=pitch))


def test_location_and_hard_gates_do_not_waive_angle_checks():
    from slim.reach.contact_rules import covered_contact
    hit = dict(exact_gap_mm=.23, mesh_gap_mm=.24, hard_core_gap_mm=.5, nail_gap_mm=.5, approach_deg=45.,
               cup_y_min_mm=9., finger=dict(lateral_deg=-45., pitch_deg=80., point_mm=[-5.1,10.5,-.3]),
               thumb=dict(lateral_deg=44., pitch_deg=-30., point_mm=[1.,22.,1.4]))
    for f in ('ring', 'little'):
        def ok(row):
            verdict = covered_contact(f, row)
            return verdict['closing'] and all(verdict['on_pad'].values())
        assert ok(hit)
        for key, x in [('approach_deg',45.00001),('cup_y_min_mm',9.00001),('hard_core_gap_mm',.49999),
                       ('nail_gap_mm',.49999),('mesh_gap_mm',.250001),('exact_gap_mm',0.),
                       ('exact_gap_mm',np.nan),('mesh_gap_mm',-.1)]:
            assert not ok(hit | {key:x})
        for side in ('finger','thumb'):
            assert not ok(hit | {side: hit[side] | {'lateral_deg':45.001}})
            assert not ok(hit | {side: hit[side] | {'pitch_deg':80.001}})
        assert not ok(hit | {'finger':hit['finger'] | {'point_mm':[-6.,10.5,0.]}})
    assert not ok(hit | {'finger': hit['finger'] | {'point_mm': [-5.,10.5,-.3]}})


def test_signed_lag_inverts_under_reverse():
    from reach_paths import LAG, lagged
    start = np.arange(20, dtype=float)
    end = start + 25.
    assert LAG / (1.-LAG) == pytest.approx(.1)
    for sign in (1., -1.):
        path = lagged(start, end, LAG * sign)
        assert np.allclose(path, lagged(end,start,-LAG*sign)[::-1])
        progress = (np.array(path) - start) / (end-start)
        assert np.max(abs(progress[:, 0] - progress[:, -1])) == pytest.approx(.1)
        assert progress[1,0] == pytest.approx(0. if sign > 0 else .1)
        assert progress[1,-1] == pytest.approx(.1 if sign > 0 else 0.)


def test_area_grid_on_separated_parallel_faces():
    from slim.reach.landing import local_area
    vertices = np.array([[-.99,-.99,0.],[-.99,.99,0.],[.99,.99,0.],[.99,-.99,0.]])
    a = vertices[[[0,1,2],[0,2,3]]]
    n = np.array([0.,0.,1.])
    b = a + n * .163
    for dx in [.025,.05]:
        report = local_area(a,b,np.array([0.*n,.163*n]),n,dx)
        expected = ((2 * int(.99/dx)+1)*dx)**2
        assert report['min_gap_mm'] == pytest.approx(.163)
        assert all(p['projected_area_mm2'] == pytest.approx(expected) for p in report['patches'])


def test_two_stage_approach_and_release_are_reciprocal():
    from slim import profile as P
    from slim.reach import get_path, load_table
    table = load_table(TABLE)
    n, arrivals, exits = 0, {f:0 for f in P.FINGERS}, {f:0 for f in P.FINGERS}
    for path in table['paths']:
        start,target = path['id'].split('>')
        n += 1
        a,b = (x.removesuffix('+fan') for x in (start,target))
        rev = get_path(b,a,fan=path['fan'],table=table)
        assert rev['reversed']
        assert [w['q_deg'] for w in path['waypoints']] == [w['q_deg'] for w in rev['waypoints'][::-1]]
        for k, row, counts in [(start,path['waypoints'],exits), (target,rev['waypoints'],arrivals)]:
            if not k.startswith('contact_'):
                continue
            d = k.removesuffix('+fan').split('_')[1]
            tag = '+fan' if k.endswith('+fan') else ''
            counts[d] += 1
            contact, near, back = row[:3]
            assert [contact['name'],near['name'],back['name']] == [k,'pregrasp_'+d+'_near'+tag,'pregrasp_'+d+tag]
            for j,x,y in zip(P.JOINTS,contact['q_deg'],near['q_deg'],strict=True):
                if not j.startswith(d+'_'):
                    assert x == y
                if j.startswith((d+'_','thumb_')):
                    assert x == P.POSES['pinch_'+d][j]
    assert n == 44 and list(arrivals.values()) == [6,8,8,8] and list(exits.values()) == [4,4,2,0]


@pytest.mark.parametrize('digit', ['index', 'middle', 'ring', 'little'])
def test_refit_material_velocity_and_idle_digits(digit):
    """Check the eight columns of the gap Jacobian against independent joint perturbations."""
    from slim import profile as P
    from slim.reach.refit import differential, legal, project

    q = P.pose('pinch_'+digit)
    legal(q)
    pair = [digit+'_dip', 'thumb_ip']
    local = np.array([[-3.,12.,-4.,1.], [1.,20.,-5.,1.]])

    def points(pose):
        frames = P.frames(pose)
        return np.stack([(frames[link] @ xyz)[:3] for link,xyz in zip(pair,local,strict=True)])

    names, J, (low, high) = differential(digit, q, points(q))
    assert names == [name for name in P.JOINTS if name.startswith((digit+'_','thumb_'))]
    assert len(names) == 8
    assert ((low <= [q[j] for j in names]) & (high >= [q[j] for j in names])).all()
    step = 1.e-4
    for j in P.JOINTS:
        u,v = [points(q | {j:q[j]+s*step}) for s in (-1.,1.)]
        fd = ((v[1]-v[0])-(u[1]-u[0]))/(2*step)
        want = J[:,names.index(j)] if j in names else np.zeros(3)
        np.testing.assert_allclose(fd, want, atol=2.e-8, rtol=0.)
    for target in (0., -.1, .2500001, float('nan')):
        with pytest.raises(ValueError, match='gap request'):
            project(None,digit,q,target)
    with pytest.raises(ValueError):
        legal(q | {digit+'_mcp':float('nan')})
    with pytest.raises(ValueError):
        legal(q | {digit+'_dip':float(high[3])+1.})


def test_route_partition_does_not_relabel_or_duplicate_a_hold():
    import reach
    from shards import validated

    name = 'contact_ring+fan>contact_little+fan'
    lag = dict(out_of_step=.1, signed={'thumb_lags':{}, 'fingers_lag':{}})
    row = dict(id=name, inputs_sha256='a'*64, lag=lag, ok=False, touchdown={}, reverse_touchdown={})
    allowed = {name:row['inputs_sha256']}
    assert validated([row], allowed, full=True)[name]['ok'] is False
    for invalid in ([], [row,row], [row | {'id':'open>contact_ring'}], [row | {'inputs_sha256':'b'*64}],
                    [row | {'lag':dict(lag,signed={'thumb_lags':{}})}],
                    [{k:v for k,v in row.items() if k != 'reverse_touchdown'}]):
        with pytest.raises(ValueError):
            validated(invalid, allowed, full=True)
    paths = list(range(44))
    for n in (3,4):
        parts = [reach.split(paths,f'{i+1}/{n}') for i in range(n)]
        assert sorted(k for part in parts for k in part) == paths


@NEED_WORK
def test_native_checkpoint_roundtrip_without_resimulation(tmp_path):
    """Reassemble the real 44 rows after a prefix checkpoint. Never run a verifier here."""
    from types import SimpleNamespace
    import reach
    import shards

    source = WORK/REV
    file = source/'verify-1of1.json'
    if REV != 'full_plate' or not file.is_file():
        pytest.skip('requires the completed full Plate audit')
    rows = json.loads(file.read_text())
    assert len(rows) == 44
    (tmp_path/'cache').symlink_to((WORK/'cache').resolve(),target_is_directory=True)
    dest = tmp_path/REV/'verify-1of1.json'
    reach.save(dest, rows[:11])
    reach.save(dest.parent/'geometry.json', json.loads((source/'geometry.json').read_text()))
    a = SimpleNamespace(root=ROOT, work=tmp_path, table=TABLE, contacts=HERE/'results/contacts.json',
                        parts=4, command='prepare', part=None)
    assert shards.main(a) == 0
    a.command = 'collect'
    with pytest.raises(ValueError, match='incomplete worker'):
        shards.main(a)
    for i in range(a.parts):
        piece = tmp_path/'shards'/str(i+1)/REV/shards.part_name(i+1,a.parts)
        assert json.loads(piece.read_text()) == rows[:11][i::a.parts]
        reach.save(piece, rows[i::a.parts])
    # Even if the route ID and every verdict are retained, a different input is stale.
    last = rows[i::a.parts]
    reach.save(piece, [*last[:-1],last[-1] | {'inputs_sha256':'0'*64}])
    with pytest.raises(ValueError, match='stale route'):
        shards.main(a)
    reach.save(piece,last)
    assert shards.main(a) == int(any(not r['ok'] for r in rows))
    assert json.loads(dest.read_text()) == rows
    assert json.loads((tmp_path/'shards/initial.json').read_text()) == rows[:11]
