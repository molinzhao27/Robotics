"""Run from hand20: python -m pytest qualification/cuff_release/retention. Nominal CAD and arithmetic, no cloth behaviour."""
import copy, hashlib, json, re
import numpy as np
import pytest
from .. import check as K, collar as C
from . import check as R, entry as N, exports as E, flap as P, layout as L, opening as O

RESULTS = L.HERE / 'data' / 'results.json'


@pytest.fixture(scope='module')
def parts(): return {**R.near(), 'collar': C.collar()}


@pytest.fixture(scope='module')
def results(): return json.loads(RESULTS.read_text())


def test_both_cord_ends_pass_the_closed_collar(parts):
    assert R.least_gap(R.ends(parts)) >= .15                               # 0.8 mm cord
    assert 0 < R.least_gap(R.ends(parts, 1.)) < .1                         # 1.0 mm passes on paper only
    straight = R.ends(parts, L.CORD, R.STRAIGHT, R.STRAIGHT); assert straight['upper']['palm_thumb_opposition_seat'] < 0
    for w in (L.UPPER, L.LOWER): assert w[-1][1] > C.Y1 + 1


def test_cord_and_strips_sit_without_overlap(parts):
    assert all(v == 0 for s in R.seated(parts).values() for v in s.values())
    shifted = L.solids()['cord'].translate((0, 1.2, 0)); assert K.volume(shifted, parts['palm_frame'].intersect(C.box(-40, 40, -6, 5, -25, 25))) > 1      # control
    q = L.solids(); assert all(s.isValid() and len(s.Solids()) >= 1 for s in q.values())


def test_strips_leave_the_key_slot_and_the_knot_free(parts):
    q = L.solids(); slot = C.box(-31, -26, -3.3, 0, -3.15, 3.15); assert K.volume(q['strip_back'], slot) == K.volume(q['strip_palm'], slot) == 0
    c = R.cloth(); assert min(c['cut_back'].values()) >= 1 and c['strips']['upper']['strip_palm'] > 1 and c['strips']['lower']['strip_back'] > 1
    assert L.knot().distance(parts['collar']) >= .99


def test_collar_closes_over_cord_ends():
    assert min(v[1] for v in R.closing().values()) > .1


def test_one_layer_fits_and_a_folded_edge_does_not():
    t = R.thickness(); assert t['one_layer_mm'] < t['slot_mm'] < t['folded_edge_with_thread_mm'] and t['needle_rows_in_groove']
    assert t['bundle_mm']['0.8'] < t['groove_depth_mm'] and L.CORD > t['slot_mm']


def test_openings_reduce_the_skirt_stretch():
    s = lambda *a: L.skirt_stretch(300., *a); assert s() > 1 > s(28, 90) > s(40, 90) > s(45, 90) > .15 and s(45, 70) > s(45, 90) > s(45, 120) == 0


def cloth(slope, high=150., top=60.):
    """A made-up pattern: two equal pieces, 100 mm wide at `top`, narrower by `slope` mm for each mm toward the hem."""
    y = np.arange(0, high + .1, .5); half = 50 + slope * (y - top) / 2; q = {(p, s): dict(line=np.c_[k * half, y], y=y) for p in ('BACK', 'PALM') for s, k in (('thumb', -1), ('little', 1))}
    for p in ('BACK', 'PALM'): q[p, 'outline'] = np.r_[q[p, 'thumb']['line'], q[p, 'little']['line'][::-1]]; q[p, 'marks'] = {'M': q[p, 'thumb']['line'][160]}; q[p, 'tip'] = q[p, 'thumb']['line'][-1]
    return q


def test_the_shortest_line_of_cloth_decides():
    f = lambda slope=.5, end=60., guard=0., **k: O.Wrist(cloth(slope), end, k.pop('little', end), guard=guard, **k); w = f(); assert w.closed() == pytest.approx(200, abs=.01)
    # one mm lower the two pieces lose 1 mm and both gaps give 2 x 2 sin(v / 2) of a seam that is 1.031 mm long
    v = np.degrees(2 * np.arcsin(1 / (4 * np.hypot(1, .25)))); assert w.glove(200., v + .5) == pytest.approx(0, abs=.01) and w.glove(200., v - 8) > .3
    assert f(guard=2.5).closed() < w.closed() < f(end=70.).closed() and f(end='M', little=60.).closed() > w.closed()
    assert w.closed() < 201 and w.glove(300., 170.) == pytest.approx(50, abs=.1)          # control: a wide V does not make the closed line above it any longer


def test_a_gap_does_not_stretch():
    """Straight pieces, 200 mm round. At the hem both openings give their gaps, only the cloth brings the rest."""
    w = O.Wrist(cloth(0.), 60., 60., guard=0.); k = 2 * np.sin(np.radians(30)); far = 100 * ((300 - k * 120) / 200 - 1); assert w.deep.max() == pytest.approx(120, abs=1e-6) and far < 0 and w.glove(300., 60.) == pytest.approx(50, abs=.01)
    two, four = (O.Wrist(cloth(0.), 60., 60., strips=n, guard=0.) for n in (2, 4)); cord = L.groove()[0][-1]; free = L.BOND_Y - L.Y_CORD
    assert two.skirt(300., 60.) == pytest.approx(100 * ((300 - k * (two.bond + 2 * free)) / cord - 1)) and two.skirt(300., 60.) - four.skirt(300., 60.) == pytest.approx(100 * k * 2 * free / cord)


def test_a_line_of_cloth_goes_round_a_gap():
    """An L-shaped piece: the straight chord between the two arms crosses open air."""
    ring = np.array([(0, 0), (100, 0), (100, 20), (20, 20), (20, 100), (0, 100)], float); d = O._paths(ring, np.array([(20., 100.)]), np.array([(100., 20.)]))[0, 0]
    assert d == pytest.approx(160, abs=.5) and d > np.hypot(80, 80) + 40


def test_stored_opening_result():
    r = json.loads((L.HERE / 'data' / 'opening.json').read_text()); q = r['results']; at60 = lambda n, h: q[n][h]['glove_and_skirt_pct_at']['60']
    assert r['source_sha256'] == hashlib.sha256((L.HERE / 'opening.py').read_bytes()).hexdigest() and r['loops_mm'] == {'relaxed': 300., 'straight': 350.} and r['guard_mm'] == 2.5 and r['pattern']['kit_id'] == '3213521a2a' and r['pattern']['revision'] == 7
    assert r['pattern']['openings_end_y'] == {'E2': 72.9, 'E3': 62.4} and abs(q['as cut (E2/E3), four skirt strips']['closed_line_mm'] - r['pattern']['tool_says_above_mm']) < 1          # the sewing pattern's own tool, separate code
    assert at60('Y 45', 'relaxed')[0] < 25 < at60('Y 45', 'relaxed')[1] and q['Y 45, four skirt strips']['relaxed']['within_limits']                 # the glove passes, its skirt only with four strips
    assert q['Y 45']['straight']['closed_pct'] > 15 > q['S2.4']['straight']['closed_pct'] and min(at60('S2.4', 'straight')) > 25                    # the thumb opening alone is not enough at 60 degrees
    assert [n for n in q if q[n]['straight']['within_limits']] == ['as cut (E2/E3), four skirt strips']


def strip():
    """A flat skin 24 mm wide and 5 mm long at the thumb. Its line runs along y at x = 0, PALM on the +x side."""
    x, y = np.meshgrid(np.arange(-12, 12.1, .5), np.arange(9, 14.1, .5)); n = x.shape[1]; i = np.array([(a, a + 1, a + n, a + 1, a + n + 1, a + n) for a in range(x.size - n) if (a + 1) % n]).reshape(-1, 3)
    return dict(v=np.c_[x.ravel(), y.ravel(), 0 * x.ravel()], f=i, s=x.ravel(), y=y.ravel())


def test_flap_takes_its_own_room():
    """A flat wall with a block 0.3 mm below it from x = 6 on. The air is known."""
    import trimesh
    q = strip(); sheet = trimesh.Trimesh(q['v'] - (0, 0, .5), q['f']); b = trimesh.creation.box((10, 5, 2), trimesh.transformations.translation_matrix((11, 11.5, -1.8))); r = {'neutral': P.air(sheet, {'thumb': q}, {'block': (b.vertices, b.faces)})}
    assert P.widest(r, 'thumb', 11.) == 5.5 and P.widest(r, 'thumb', 11., off=1.) == 4.5 and P.widest(r, 'thumb', 11., -1) == 9          # a flap the other way has all the room
    assert P.left(r, 'thumb', 11., 0, 8.)[:2] == (pytest.approx(.3 - P.CLOTH, abs=.002), 'block') and P.left(r, 'thumb', 11., 0, 5.)[0] > 0 and P.left(r, 'thumb', 11., -8., 0)[0] == P.REACH - P.CLOTH
    full = lambda side, y: 5.; put = lambda **k: P.design(r, full, **k)['thumb'][0]; assert put() > 0 > put(off=1.) and put(off=1., turned=True) > 1 and P.design(r, lambda side, y: 7., off=1., shift=lambda side, y: 3.)['thumb'][0] > 0          # moving the edge away helps too
    assert P.need(P.SKIRTED[0]) == P.CLOTH + L.SKIRT and P.need(11.) == P.CLOTH


def test_cloth_is_carried_with_the_grid():
    a = np.random.default_rng(1).uniform(-20, 20, (4000, 3)); v = a[:50] + .1; assert np.allclose(P.carry(v, a, a), v) and np.allclose(P.carry(v, a, a + (1, -2, 3)), v + (1, -2, 3))


def test_stored_flap_result():
    r = json.loads((L.HERE / 'data' / 'flap.json').read_text()); o = json.loads((L.HERE / 'data' / 'opening.json').read_text()); least = lambda n, side: [r['plans'][n][d][side][0] for d in ('-1 mm', '+0 mm', '+1 mm')]
    assert r['sources'] == K.digest(P.SOURCES) and r['pattern'] == o['pattern'] and tuple(r['cells']) == K.POSES
    text = lambda q: re.sub(r'"", "\w*"', '"", ""', json.dumps(q, sort_keys=True)); assert text(P.report(r['cells'], {s: [q['as_cut_mm'] for q in v] for s, v in r['by_height'].items()})) == text({k: r[k] for k in ('by_height', 'plans', 'thumb_seam')})          # where no part is near, the pose means nothing
    for n in ('as cut', '6.4 mm from Y 3.5', '6 mm from Y 3.5', '5 mm from Y 3.5'): assert min(least(n, 'thumb')) > 0 and least(n, 'thumb')[1] > .3          # rev7 shifted thumb line clears under PALM across -1/0/+1 mm
    assert least('6.4 mm from Y 3.5', 'little')[2] < 0 < least('6 mm from Y 3.5', 'little')[2] < .1 < least('5.5 mm from Y 3.5', 'little')[2]
    assert min(least('as cut, turned', 'thumb')) > .4 and min(least('as cut, turned', 'little')) > .9
    q = r['thumb_seam']; assert min(v[0] for v in q['one_layer_only']) == 0          # bare glove touches thumb_cmc_yoke at Y 50 in hero; no lap cures rigid contact
    assert q['lap_as_cut']['+0 mm'][1][0] < 0 and min(q['lap_as_cut']['+0 mm'][i][0] for i in range(2, len(q['one_layer_only']))) > .1
    assert q['lap_turned']['+0 mm'][1][0] == -P.CLOTH          # turning the lap on the shifted thumb line puts it on thumb_cmc_yoke at Y 50


def test_only_the_cord_is_left_in_the_groove():
    t = R.thickness(); assert t['bundle_mm']['1.0'] >= t['groove_depth_mm'] > t['bundle_mm']['0.8']          # a 1.0 mm sewing line has to come out again
    a = (L.HERE.parent / 'README.md').read_text(); assert a.index('sewing line is out') < a.index('Thread the 0.8 mm cord') < a.index('nothing but the 0.8 mm cord is in the groove')


def test_changed_pattern_is_refused(tmp_path):
    f = tmp_path / 'd.json'; f.write_text('{}'); (tmp_path / 'pattern_manifest.json').write_text(json.dumps(dict(files=[dict(path='d.json', role='pattern_data', sha256='0')])))
    with pytest.raises(ValueError, match='does not match'): O.read(tmp_path)


def test_groove_line_matches_the_collar_study():
    u, P = L.groove(); assert abs(u[-1] - np.linalg.norm(np.diff(P, axis=0), axis=1).sum()) < .01 and np.allclose(P[0], P[-1])
    a, b = L.run('back'), L.run('palm'); assert 0 < a[0] < a[1] < b[0] < b[1] < u[-1]


def test_stored_result_is_from_this_source(results):
    assert results['failures'] == [] and results['mechanism_parts'] == 412
    assert results['sources'] == K.digest(R.SOURCES)


@pytest.mark.parametrize('break_it, says', [
    (lambda q: q['ends']['0.8']['upper'].update(collar=.02), 'cord ends'), (lambda q: q['seated']['cord'].update(palm=.5), 'overlap'),
    (lambda q: q['closing'].update(back_arm=[0, -.1, 'cord']), 'closing'), (lambda q: q['knot']['glove'].update(seam_neutral=.1), 'knot'),
    (lambda q: q['cloth']['cut_back'].update(knot=-1.), 'cut-back'), (lambda q: q['thickness'].update(one_layer_mm=.6), 'cloth'),
    (lambda q: q['tails']['glove'].update(seam_rest=.3), 'tails'), (lambda q: q['tails'].update(moving=[1., 'x', 'fist']), 'tails'), (lambda q: q['control_tails_forward'].update(moving=[9., 'x', 'fist']), 'tail check'),
    (lambda q: q['collar_contact']['seam_neutral'].update(depth_mm=.05), 'cuts into'), (lambda q: q['same_collar'].update(seam_rest=False), 'another collar'), (lambda q: q['inside'].clear(), 'no neutral')])
def test_every_refusal_can_fire(results, break_it, says):
    q = copy.deepcopy(results); assert R.failures(q) == []; break_it(q); assert any(says in f for f in R.failures(q))


def ring(inset, wall=1., y=(-23., 46.)):
    from .. import flex as F
    return F.mesh(C.tube(*y, inset - wall).cut(C.tube(y[0] - 1, y[1] + 1, inset)), .018, .15)


def test_touching_is_not_cutting():
    from .. import flex as F
    c = F.mesh(C.collar(), .018, .15); on, into, off = (E.contact(ring(i), c) for i in (0., .05, -.3))
    assert on['volume_mm3'] <= E.TOUCH['volume_mm3'] and on['depth_mm'] <= E.TOUCH['depth_mm']
    assert into['volume_mm3'] > 10 * E.TOUCH['volume_mm3'] and into['depth_mm'] > .03           # control: a glove 0.05 mm into the collar
    assert off['volume_mm3'] == 0 and off['gap_mm'] == pytest.approx(.3, abs=.02) and E.same_collar(c) and not E.same_collar(ring(0.))


def export(folder, **change):
    """A small made-up Pearl export."""
    from .. import flex as F
    parts = []
    for n, m in (('organic_skin', ring(-.3)), ('organic_cuff', F.mesh(C.collar(), .018, .15))):
        f = folder / f'{n}.stl'; m.export(f); parts.append(dict(name=n, stl=f.name, stl_sha256=hashlib.sha256(f.read_bytes()).hexdigest(), world_from_stl=np.eye(4).tolist()))
    (folder / 'manifest.json').write_text(json.dumps(dict(schema='hand20.export.v1', units='mm', errors=[], diagnostic=False, variant='organic', pose='neutral', parts=parts) | change)); return folder


def test_export_folder_is_read_and_measured(tmp_path):
    g = E.read(export(tmp_path)); q = E.inside(g['glove']); want = 2 * (60.6 + 29.6 - 4 * 9.8) + 2 * np.pi * 9.8
    assert (g['cover'], g['pose']) == ('pearl', 'neutral') and max(abs(np.array(q['mm']) - want)) < .3 and q['y'][0] < -22 and q['y'][-1] == 44


@pytest.mark.parametrize('change', [dict(errors=['x']), dict(diagnostic=True), dict(variant='mechanism'), dict(units='m')])
def test_unfinished_export_is_refused(tmp_path, change):
    with pytest.raises(ValueError, match='not a finished'): E.read(export(tmp_path, **change))


def test_changed_export_file_is_refused(tmp_path):
    d = export(tmp_path); f = d / 'organic_skin.stl'; f.write_bytes(f.read_bytes()[:-1] + b'\1')
    with pytest.raises(ValueError, match='does not match'): E.read(d)


def test_trimmed_tails_lie_toward_the_arm(parts):
    w = [L.spline(t) for t in L.TAILS]; assert all(abs(q.Length() - L.TAIL) < 1 for q in w) and all(t[-1][1] < C.Y0 - 3 for t in L.TAILS)
    assert min(q.distance(s) - L.CORD / 2 for q in w for s in parts.values()) > .1 and w[0].distance(w[1]) - L.CORD > .3
    for t, z in zip(L.TAILS, (-7.2, -8.6)): assert L.KNOT[1][0] < t[0][1] < L.KNOT[1][1] and L.KNOT[2][0] < z < L.KNOT[2][1]          # they start in the knot's room


def test_cord_is_cut_for_tying_not_for_the_hand():
    assert L.cord_length() == 285 and L.cord_length(0) == 165 and L.cord_length() < L.LOOP['target']          # it could not stay in while the glove goes on


def test_entry_finds_the_longest_place_on_the_way():
    from .. import flex as F
    m = lambda s: ('palm', *(lambda q: (np.asarray(q.vertices), np.asarray(q.faces)))(F.mesh(s, .1))); palm = m(C.box(-55, 25, -20, 150, -10, 10)); thumb = m(C.box(-105, -55, 60, 80, -10, 10))
    q = [N.sweep(*N.field(*N.posed(N.bodies(p), 'neutral'))) for p in (dict(palm=palm), dict(palm=palm, thumb=thumb))]
    assert q[0]['level_mm'] == pytest.approx(200, abs=.1) and q[1]['level_mm'] == pytest.approx(300, abs=.1) and q[1]['best_mm'] <= q[1]['level_mm']


def test_stored_entry_result():
    r = json.loads((L.HERE / 'data' / 'entry.json').read_text()); q = {n: v['level_mm'] for n, v in r['loops'].items()}
    assert r['sources'] == K.digest((*K.HARD, 'qualification/cuff_release/retention/entry.py')) and q['rest'] < 284.49 < L.LOOP['target'] < q['neutral'] < 337.49
    assert q['thumb across the palm 60'] < q['rest'] < q['thumb folded in at its base 20']


def test_guides_agree():
    """One procedure, one cord length, and no way on claimed for Pearl."""
    a, b = ((L.HERE.parent / 'README.md').read_text(), (L.HERE / 'README.md').read_text()); steps = a[a.index('## On and off'):a.index('## What the gloves still need')]
    assert steps.index('four fingers') < steps.index('over the thumb') < steps.index('Thread the 0.8 mm cord') < steps.index('slide it on') < steps.index('tie a flat knot') < steps.index('toward the arm') and 'Pearl has no way on yet' in steps
    for t in (a, b): assert '285 mm' in t and '330' not in t and '263 mm loop' not in t
    assert '(../README.md#on-and-off)' in b and '\n1. ' not in b and 'Pearl is not covered' in b
    assert 'do not put the glove on' in a and 'This glove does not reach it' in b and all('Y 45' in t and 'first choice' not in t for t in (a, b))
