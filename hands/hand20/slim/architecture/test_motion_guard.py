"""Motion guard. The first half needs only NumPy. The rest needs python-fcl and

    HAND20_PLATE_EXPORT=EXPORT python -m pytest -q slim/architecture/test_motion_guard.py

where EXPORT is a current `python -m slim.build --variant mechanical` folder.
"""
import json
import os
from pathlib import Path

import numpy as np
import pytest

from slim import profile as P, reach
from slim.architecture import motion_guard as G
from slim.architecture import motion_sources

EXPORT = os.environ.get('HAND20_PLATE_EXPORT')
HERE = Path(__file__).parent


def _q(*rows):
    return dict(zip(P.JOINTS, (float(v) for r in rows for v in r), strict=True))


# Poses every angle rule accepts although solids overlap, by 3.4, 2.0 and 2.1 mm3 (mesh intersection, without FCL).
# Found by seeded search on the final-plate219 export: 60 such poses among 510 that pass the rules.
# Order index, middle, ring, little, thumb.
COLLIDERS = {
    'index tip in thumb motor': (_q((-2.4, 47, 87.1, 44), (-0.5, 41.8, 75.1, 32.6), (0.6, 22, 54.5, 56),
        (9.6, 61.7, 100.1, 52.9), (34.8, 7.7, 66.4, 70.4)),
        ('drive_thumb_ip_stator', 'index_dip_tip')),
    'index cover in thumb cover': (_q((-3.3, 57.7, 51.1, 59.8), (2.6, 37.8, 64.5, 12.9),
        (5.7, 60.6, 27.4, 50), (8.9, -1, 71.1, 12.7), (20.4, 8, 24.1, 73.7)),
        ('plate_index_dip_cup', 'plate_thumb_ip_shell')),
    'little cover in thumb motor': (_q((-4.2, 56.5, 58.9, 38.8), (3.8, 4.8, 103.9, 34.5),
        (6.4, 56.2, 72.4, 34.2), (12.6, 66.8, 93.7, 21.4), (80.8, -2, 60.8, 71.8)),
        ('drive_thumb_ip_stator', 'plate_little_dip_cup'))}


FOUND_ON = 'f9616ce1e251fa4a9aa0031e20a7f38ea7aada0e6f0078b140545b7b53d2eaab'
SAME_HAND = pytest.mark.skipif(G.profile_sha() != FOUND_ON, reason='these overlaps were measured on '
                               'another skeleton. Find new ones on the current export')


@SAME_HAND
@pytest.mark.parametrize('name', COLLIDERS)
def test_broad_screen_misses_real_collisions(name):
    """The reason this module exists. If a rule ever catches these, find new ones."""
    q, _ = COLLIDERS[name]
    assert P.motion_warnings(q) == () and P.feasible_pose(q) == pytest.approx(q) and not G.plate_warnings(q)


def test_contract_wording():
    text = (HERE / 'contract.md').read_text()
    assert 'for any command.**' not in text and 'MCP links are 17-4PH H900' in text
    assert '7075-T6 for the MCP links' not in text
    assert 'not a proof of continuous clearance' in text


def test_committed_audit_is_complete_or_refused():
    """Either the stored audit fits this checkout and covers every published move, or no move is given."""
    try:
        data = G.allowlist()
    except G.SceneError:
        table = reach.load_table(verify_endpoints=False)
        for name in reach.list_paths(table):
            with pytest.raises(ValueError):          # SceneError, or slim.reach refusing its own table
                G.staged_move(*name.split('>'))
        old = G.archived_review()
        assert not old['matches_current_cad'] and old['why_not'] and old['label'].startswith('Archived')
        return
    ids, moves = reach.list_paths(), data['moves']
    assert set(ids) == set(moves) and len(data['hinges']) == 20 and data['parts'] == len(G.pinned()['parts'])
    assert 'not a proof' in data['evidence']['wires'] and data['not_checked'] == list(G.LIMITS)
    for name in ids:
        for ends in (name.split('>'), name.split('>')[::-1]):
            if moves[name]['verdict'] == 'clear':
                assert G.staged_move(*ends)['guard']['verdict'] == 'clear'
            else:
                with pytest.raises(KeyError, match='refused'):
                    G.staged_move(*ends)


# ---- the extra curl rule of the Plate cover --------------------------------
def _curl(finger, *angles):
    """One deeply curled finger. The others lean the same way, so that neighbours stay clear."""
    fan = {f'{f}_spread': P._BY_NAME[f'{f}_spread'].limits[angles[0] > 0] for f in P.FINGERS}
    return P.pose(fan | dict(zip([f'{finger}_{k}' for k in ('spread', 'mcp', 'pip', 'dip')], map(float, angles))))


# Allowed by the bare rule. On the Option C covers (4c3d35c8) and wires (d3426053) the finger's own cup
# is inside its spread wires or closer than 0.45 to its spread tap. Spread, MCP, PIP, DIP.
TOO_FAR = {'index wires': ('index', -15, 87, 110, 80), 'ring wires': ('ring', -7, 87, 110, 80),
           'middle wires': ('middle', -7, 95, 106.5, 80), 'little tap': ('little', 16, 95, 102.5, 11),
           # curl_gap 1.7 to 1.8: allowed at the first proposed limit, 0.21 and 0.41 from the tap
           'middle tap': ('middle', -7, 92.5, 106.6, 80), 'ring tap': ('ring', 8, 95, 99.8, 80)}


@pytest.mark.parametrize('name', TOO_FAR)
def test_plate_refuses_curls_the_bare_hand_allows(name):
    q = _curl(*TOO_FAR[name])
    finger = TOO_FAR[name][0]
    assert P.motion_warnings(q) == () and P.feasible_pose(q) == pytest.approx(q)      # the bare API is unchanged
    assert len(G.plate_warnings(q)) == 1 and G.plate_warnings(q)[0].startswith(f'{finger} finger curls')
    v = [np.array([p[j] for j in P.JOINTS]) for p in (P.pose('neutral'), q)]
    for leg in (v, v[::-1], [v[1], v[1]]):
        assert 'the Plate cover needs' in G._screen_leg(*leg)
    fixed = G.plate_pose(q)
    assert not G.plate_warnings(fixed) and not P.motion_warnings(fixed)
    assert all(fixed[j] == q[j] for j in P.JOINTS if j not in (f'{finger}_pip', f'{finger}_dip'))


def test_plate_check_blocks_a_deep_curl_before_any_solid_is_asked():
    """Guard.check itself, without an export. It must stop at the rule, so nothing else is needed."""
    scene = object.__new__(G.Guard)
    scene.scene_sha256, scene.parts = 'none', {}
    for row in TOO_FAR.values():
        for legs in ([P.pose('neutral'), _curl(*row)], [P.pose('neutral'), _curl(*row), P.pose('open')]):
            r = scene.check(legs)
            assert (r.verdict, r.cause) == ('blocked', 'screen') and not r.accepted and 'Plate' in r.reasons[0]


def test_plate_rule_is_stricter_and_leaves_every_published_pose_alone():
    assert G.PLATE_CURL_GAP >= 2.2 > P.CONFIG['spread_plan']['curl_gap'] and G.NEED['rigid'] == .40
    for name in P.POSES:
        assert not G.plate_warnings(name) and G.plate_pose(name) == pytest.approx(P.feasible_pose(name))
    n = 0
    for name in reach.list_paths():
        W = [np.array(w['q_deg'], float) for w in reach.get_path(*name.split('>'))['waypoints']]
        for a, b in zip(W, W[1:]):
            n += 1
            assert not any(G.plate_warnings(dict(zip(P.JOINTS, (a + t * (b - a)).tolist()))) for t in G._leg_samples(a, b))
    assert n >= 100


# ---- a made-up audit of this checkout. Its verdicts are NOT results ---------
@pytest.fixture
def made_up(monkeypatch, tmp_path):
    """The archived files with every hash rewritten to fit this checkout, in a scratch folder."""
    pin, allow = json.loads(G.INVENTORY.read_text()), json.loads(G.ALLOWLIST.read_text())
    table = reach.load_table(verify_endpoints=False)
    pin |= dict(skeleton_sha256=G.profile_sha(), sources_sha256=motion_sources.table())
    for row in table['paths']:
        allow['moves'][row['id']]['waypoints_sha256'] = G._waypoint_sha(row)
    allow['moves']['rest>fist'] |= dict(verdict='blocked', cause='below_target', reasons=['made up'])
    allow |= dict(skeleton_sha256=G.profile_sha(), inventory_sha256=G._sha(pin),
                  method_sha256=G._method_sha(allow['scene_sha256'], pin))
    monkeypatch.setattr(G, 'INVENTORY', tmp_path / 'pin.json')
    monkeypatch.setattr(G, 'ALLOWLIST', tmp_path / 'allow.json')
    monkeypatch.setattr(reach.paths, 'load_table', lambda *a, **k: table)

    def save():
        G.INVENTORY.write_text(json.dumps(pin))
        G.ALLOWLIST.write_text(json.dumps(allow))
    save()
    return pin, allow, save


def test_a_matching_audit_is_accepted_both_ways(made_up):
    assert G.staged_move('open', 'fist')['id'] == 'open>fist'
    assert G.staged_move('fist', 'open')['reversed']
    assert G.staged_move('rest', 'pinch_index', fan='personal')['id'] == 'rest+fan>contact_index+fan'
    with pytest.raises(KeyError, match='refused, below_target'):
        G.staged_move('rest', 'fist')
    with pytest.raises(KeyError):
        G.staged_move('neutral', 'fist')
    assert G.archived_review()['matches_current_cad']


@pytest.mark.parametrize('name', [
    'slim/mechanical_digits.py', 'slim/mechanical_palm.py', 'slim/electronics.py', 'slim/tipshape.py',
    'slim/wiring/shapes.npz', 'slim/wiring/routes.py', 'slim/architecture/profile.json', 'requirements.txt#cad'])
def test_a_changed_source_refuses_every_move(made_up, name):
    """The hole this closes: same skeleton and same stored files, but other CAD, wires or poses."""
    pin, allow, save = made_up
    pin['sources_sha256'][name] = '0'                # as if the audit had seen an earlier version
    allow |= dict(inventory_sha256=G._sha(pin), method_sha256=G._method_sha(allow['scene_sha256'], pin))
    save()
    with pytest.raises(G.SceneError, match=f'1 source files changed since the audit: {name}'):
        G.staged_move('open', 'fist')
    old = G.archived_review()
    assert not old['matches_current_cad'] and name in old['why_not']
    assert all('verdict' not in m and m['archived_verdict'] for m in old['moves'].values())


def test_no_list_can_clear_a_deep_curl(made_up):
    """A list that calls such a route clear, with every hash in order, still gives no move."""
    pin, allow, save = made_up
    row = next(r for r in reach.paths.load_table()['paths'] if r['id'] == 'open>fist')
    allow['moves']['open>fist']['verdict'] = 'clear'
    save()
    assert G.staged_move('open', 'fist')
    q = _curl(*TOO_FAR['index wires'])
    row['waypoints'][1]['q_deg'] = [q[j] for j in P.JOINTS]
    allow['moves']['open>fist'] |= dict(verdict='clear', waypoints_sha256=G._waypoint_sha(row))
    save()
    for ends in (('open', 'fist'), ('fist', 'open')):
        with pytest.raises(G.SceneError, match='calls open>fist clear, but leg .* the Plate cover needs'):
            G.staged_move(*ends)
    with pytest.raises(G.SceneError, match='the Plate cover needs'):
        G.allowlist()                                # the rig and the viewer read this one
    allow['moves']['open>fist'] |= dict(verdict='blocked', cause='screen', reasons=['Plate curl'])
    save()
    with pytest.raises(KeyError, match='refused, screen'):
        G.staged_move('open', 'fist')


@pytest.mark.parametrize('change, error', [
    ('no sources', 'does not say which source files'), ('added file', 'slim/new.py'), ('skeleton', 'another skeleton'),
    ('part', 'another export'), ('gap', 'other gaps'), ('guard', 'another version'), ('no list', 'no allowlist'), ('waypoint', 'waypoints changed')])
def test_every_other_mismatch_is_refused(made_up, monkeypatch, change, error):
    pin, allow, save = made_up
    if change == 'no sources':
        del pin['sources_sha256']                    # every audit made before this check
    elif change == 'added file':
        pin['sources_sha256']['slim/new.py'] = '0'
    elif change == 'part':
        pin['parts']['index_mcp_link'][-1] = '0'
    elif change == 'skeleton':
        monkeypatch.setattr(G, 'profile_sha', lambda: '0')
    elif change == 'gap':
        monkeypatch.setitem(G.NEED, 'rigid', .5)
    elif change == 'guard':
        monkeypatch.setattr(motion_sources, 'file_sha', lambda path, real=motion_sources.file_sha:
                            '0' if path.name == 'motion_guard.py' else real(path))
    elif change == 'waypoint':
        allow['moves']['open>fist']['waypoints_sha256'] = '0'
    if change in ('no sources', 'added file'):
        allow['inventory_sha256'] = G._sha(pin)
    save()
    if change == 'no list':
        G.ALLOWLIST.unlink()
    with pytest.raises(G.SceneError, match=error):
        G.staged_move('open', 'fist')


def test_an_export_must_come_from_the_audited_sources():
    want, columns = motion_sources.table(), ('link', 'group', 'pose_mode', 'role', 'stl_sha256')
    part = dict(name='a', link='palm', group='palm', pose_mode='rigid', meta={}, stl_sha256='1')
    good = dict(schema='hand20.export.v1', profile='slim', profile_schema=P.CONFIG['schema'], variant='mechanical',
                module='all', pose='neutral', units='mm', diagnostic=False, errors=[], parts=[part],
                skeleton_sha256=G.profile_sha(), sources_sha256=want)
    scene = object.__new__(G.Guard)
    pins = G.inventory(good)
    assert len(pins['a']) == len(columns)
    scene.manifest = good
    scene._check_manifest(pins, want)
    for built, error in ((None, 'does not name its source files'), ({}, 'does not name its source files'),
                         (want | {'slim/palm.py': '0'}, 'other source files than the audit, slim/palm.py')):
        scene.manifest = good | dict(sources_sha256=built)
        with pytest.raises(G.SceneError, match=error):
            scene._check_manifest(pins, want)


def test_only_a_complete_clear_report_is_accepted():
    leg = dict(state='clear')
    assert G.Report('clear', (), (leg,)).accepted
    for r in (G.Report('clear'), G.Report('clear', ('x',), (leg,)), G.Report('unproven', (), (leg,)),
              G.Report('blocked', (), (leg,))):
        assert not r.accepted and not r.motor_approval
        with pytest.raises(ValueError):
            r.require()
    assert not G.Report('clear', (), (leg,)).motor_approval


# ---- on the exported solids -----------------------------------------------
SOLID = pytest.mark.skipif(not EXPORT, reason='set HAND20_PLATE_EXPORT to a current Plate export')


@pytest.fixture(scope='module')
def guard():
    pytest.importorskip('fcl')
    return G.Guard(EXPORT)


@SOLID
def test_scene_is_the_audited_one_and_complete(guard):
    data = G.allowlist()
    assert guard.method_sha256 == data['method_sha256'] and guard.scene_sha256 == data['scene_sha256']
    assert len(guard.parts) == data['parts'] and sum(b.loom for b in guard.bodies) == 25
    held = {n for b in guard.bodies for n in b.names}
    assert held == set(guard.parts)
    # Exactly two reasons to leave a moving pair out, and only for a motor or wire with itself.
    for a, b, why in guard.exempt:
        kinds = {a.key[1], b.key[1]}
        assert (why == 'motor inside' and kinds == {'stator', 'rotor'} and a.key[2] == b.key[2]
                or why == 'wire on its own terminal' and kinds == {'loom', 'tap'})
    moving = sum(guard.chain[a.link] != guard.chain[b.link] or bool(a.flex or b.flex)
                 for i, a in enumerate(guard.bodies) for b in guard.bodies[i + 1:])
    assert moving == len(guard.pairs) + len(guard.exempt) + sum(map(len, guard.single.values()))


@SOLID
@SAME_HAND
@pytest.mark.parametrize('name', COLLIDERS)
def test_known_colliders_are_blocked_as_contact(guard, name):
    q, pair = COLLIDERS[name]
    r = guard.check([q, q])
    assert r.verdict == 'blocked' and r.cause == 'contact' and not r.accepted
    assert set(r.legs[-1]['contact']['pair']) == set(pair)
    r = guard.check(['rest', q])
    assert r.verdict == 'blocked' and not r.accepted


@SOLID
@SAME_HAND
@pytest.mark.parametrize('name', TOO_FAR)
def test_the_solids_agree_with_the_curl_rule(guard, name):
    """The same curls with the angle rule left out. The finger's own cover, wires and tap stop them."""
    v = np.array([_curl(*TOO_FAR[name])[j] for j in P.JOINTS])
    kinds = [guard._kind(a, b, ()) for a, b in guard.pairs]
    leg = guard._leg(v, v, guard.pairs, [G.NEED[k] for k in kinds], kinds)
    assert leg['state'] == 'blocked'
    pair = (leg.get('contact') or leg['below_target'][0])['pair']
    assert all(TOO_FAR[name][0] in n for n in pair), pair


@SOLID
def test_opposition_sweep_holds_the_thumb_wires_to_the_palm(guard):
    """On final-plate219 the thumb brace of the palm stood in the way of these wires past 79 degrees."""
    held = [{n for b in pair for n in b.names} for pair in guard.single['thumb_opposition']]
    assert any({'palm_frame', 'loom_thumb_cmc'} <= names for names in held)
    assert guard.hinges()['thumb_opposition']['state'] == 'clear'


@SOLID
def test_clear_ends_do_not_clear_the_way(guard):
    """Each end passes on its own. The straight line between them does not."""
    ends = P.pose('open'), P.pose('fist')
    for q in ends:
        assert guard.check([q, q]).accepted
    r = guard.check(ends)
    assert r.verdict == 'blocked' and not r.accepted
    # The same straight line without the broad screen in front: the solids decide.
    v = [np.array([q[j] for j in P.JOINTS]) for q in ends]
    kinds = [guard._kind(a, b, ()) for a, b in guard.pairs]
    leg = guard._leg(*v, guard.pairs, [G.NEED[k] for k in kinds], kinds)
    assert leg['state'] == 'blocked' and 0 < (leg.get('contact') or leg['below_target'][0])['t'] < 1


@SOLID
def test_a_goal_alone_or_a_bad_pose_is_never_accepted(guard):
    for poses in (['fist'], 'fist', P.pose('fist'), []):
        assert guard.check(poses).verdict == 'unproven'
    for bad in ({'index_mcp': float('nan')}, {'nope': 1.}, 'nope'):
        assert guard.check(['rest', bad]).verdict == 'unproven'
    assert guard.check(['rest', {'index_mcp': 96.}]).cause == 'screen'


@SOLID
def test_pads_may_close_only_when_named(guard):
    w = [dict(zip(P.JOINTS, x['q_deg'])) for x in reach.get_path('rest', 'pinch_index')['waypoints'][-2:]]
    assert guard.check(w, goal_meets='index').accepted
    for r in (guard.check(w), guard.check(w, goal_meets='middle')):
        assert (r.verdict, r.cause) == ('blocked', 'below_target') and 'no contact found' in r.reasons[0]
        assert r.legs[-1]['below_target'][0]['gap_mm'] > 0
    assert guard.check(w[::-1], start_meets='index').accepted


@SOLID
def test_budget_end_is_unproven(guard, monkeypatch):
    monkeypatch.setattr(G, 'MAX_SAMPLES', 3)
    guard._legs.clear()
    r = guard.check([dict(zip(P.JOINTS, x['q_deg'])) for x in reach.get_path('open', 'fist')['waypoints']])
    guard._legs.clear()
    assert r.verdict == 'unproven' and not r.accepted


@SOLID
@pytest.mark.parametrize('change, error', [
    ('missing', 'missing'), ('extra', 'unknown'), ('mesh', 'differs from the manifest'), ('hash', 'changed'),
    ('link', 'changed'), ('stale', 'skeleton_sha256'), ('partial', 'diagnostic'), ('cover', 'variant')])
def test_incomplete_or_tampered_exports_are_refused(tmp_path, change, error):
    pytest.importorskip('fcl')
    m = json.loads((Path(EXPORT) / 'manifest.json').read_text())
    for name in ('stl', 'reference'):
        (tmp_path / name).symlink_to((Path(EXPORT) / name).resolve())
    row = next(p for p in m['parts'] if p['name'] == 'palm_guard_1_screw')
    if change == 'missing':
        m['parts'].remove(row)
    elif change == 'extra':
        m['parts'].append(dict(row, name='surprise'))
    elif change == 'mesh':
        # First in the list, so the refusal comes before the long load.
        first, raw = m['parts'][0], bytearray((Path(EXPORT) / m['parts'][0]['stl']).read_bytes())
        raw[100] ^= 1
        (tmp_path / 'bent.stl').write_bytes(raw)
        first['stl'] = 'bent.stl'
    elif change == 'hash':
        row['stl_sha256'] = '0'
    elif change == 'link':
        row['link'] = 'index_mcp'
    else:
        m |= dict(stale=dict(skeleton_sha256='0'), partial=dict(diagnostic=True), cover=dict(variant='mechanism'))[change]
    (tmp_path / 'manifest.json').write_text(json.dumps(m))
    with pytest.raises(G.SceneError, match=error):
        G.Guard(tmp_path)


@SOLID
def test_random_moves_against_dense_part_by_part_sampling(guard):
    """Whatever the guard clears must survive a check that shares none of its bounds."""
    import fcl
    rng, rigid = np.random.default_rng(20261230), {}
    for name, (link, tris) in guard.parts.items():
        if not name.startswith('loom_'):
            rigid[name] = link, guard._bvh(tris.reshape(-1, 3), np.arange(3 * len(tris)).reshape(-1, 3)), \
                tris.reshape(-1, 3).min(0), tris.reshape(-1, 3).max(0)
    names, parent = list(rigid), {j.name: j.parent for j in P.joints()}
    far = [(a, b) for i, a in enumerate(names) for b in names[i + 1:]
           if rigid[a][0] != rigid[b][0] and rigid[a][0] not in (parent.get(rigid[b][0]),)
           and rigid[b][0] != parent.get(rigid[a][0])]
    A, B = (np.array([names.index(p[k]) for p in far]) for k in (0, 1))
    mid = np.array([(rigid[n][2] + rigid[n][3]) / 2 for n in names])
    size = np.array([np.linalg.norm(rigid[n][3] - rigid[n][2]) / 2 for n in names])
    verdicts = {'clear': 0, 'blocked': 0, 'unproven': 0}
    for n in range(10):
        a = {j: v + rng.uniform(-6, 6) for j, v in P.pose(('rest', 'personal', 'hero')[n % 3]).items()}
        b = {j: v + rng.uniform(-14, 14) for j, v in a.items()}
        try:
            a, b = P.feasible_pose(a), P.feasible_pose(b)
        except ValueError:
            continue
        r = guard.check([a, b])
        verdicts[r.verdict] += 1
        if not r.accepted:
            continue
        for t in np.linspace(0, 1, 9):
            D = P.delta({j: a[j] + t * (b[j] - a[j]) for j in P.JOINTS})
            c = np.array([D[rigid[m][0]][:3, :3] @ x + D[rigid[m][0]][:3, 3] for m, x in zip(names, mid)])
            for m in names:
                T = D[rigid[m][0]]
                rigid[m][1].setTransform(fcl.Transform(T[:3, :3], T[:3, 3]))
            close = np.flatnonzero(np.linalg.norm(c[A] - c[B], axis=1) < size[A] + size[B] + G.NEED['rigid'])
            for i in close:
                x, y = far[i]
                gap = fcl.distance(rigid[x][1], rigid[y][1], fcl.DistanceRequest(), fcl.DistanceResult())
                assert gap >= G.NEED['rigid'], (x, y, gap, t)
    assert verdicts['clear'] >= 2, verdicts
