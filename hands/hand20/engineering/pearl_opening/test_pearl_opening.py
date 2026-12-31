"""python -m pytest engineering/pearl_opening   (seconds). With HAND20_PEARL_SKIN=organic_skin.step it also rebuilds the smaller tool pair, about a minute."""
import copy, json, os, re
from pathlib import Path
import numpy as np
import pytest
import trimesh
from engineering.pearl_opening import export as E, loops as L, parts as T, skin as S

DATA = Path(__file__).parent / 'data'
REP, REV = (json.loads((DATA / f).read_text()) for f in ('results.json', 'revised_wrist.json'))
SKIN = os.environ.get('HAND20_PEARL_SKIN'); real = pytest.mark.skipif(not SKIN, reason='needs HAND20_PEARL_SKIN')


@pytest.fixture(scope='module')
def cone():
    """A plain cone as skin: inside radius 30 at the wrist, growing 0.4 mm per mm. Everything about it is known."""
    r = lambda y: 30 + .4 * y; a, b = -3.05, 80.; ring = np.array([(r(a), a), (r(a) + 1, a), (r(b) + 1, b), (r(b), b), (r(a), a)]); m = trimesh.creation.revolve(ring, sections=720); m.apply_transform(trimesh.transformations.rotation_matrix(-np.pi / 2, (1, 0, 0))); return S.Skin(m), r


def two(rep, top=(40., 40.)): return next(q for q in rep['measure']['two_cuts'] if q['top_y'] == list(top))


def test_gap_is_the_full_v_angle():
    assert L.gap(10, 180) == pytest.approx(20) and L.gap(10, 60) == pytest.approx(10) and L.gap(10, 0) == 0


def test_cone_gives_the_known_lengths(cone):
    k, r = cone
    for y in (0., 20., 40.): assert k.length(y) == pytest.approx(2 * np.pi * r(y), rel=1e-3)
    cut = float(k.below('little', 0.)); assert cut == pytest.approx((k.centre('little')) * np.hypot(1, .4), rel=5e-3)
    s = sum(float(k.below(q, 0.)) for q in E.SIDES); assert L.has(k, 0., (40., 40.), 90.) == pytest.approx(2 * np.pi * r(0) + 2 * s * np.sin(np.pi / 4), rel=2e-3)
    c = k.closed_above(40., 40.)['length']; assert .97 * 2 * np.pi * r(40) < c <= 2 * np.pi * r(40) * 1.001


def test_a_wider_v_never_beats_the_skin_above_the_cuts(cone):
    k, _ = cone; loop = 330.; a = L.above(k, (40., 40.), loop); p = [L.need(k, (40., 40.), loop, v)['pct'] for v in (30., 60., 90., 180.)]
    assert p == sorted(p, reverse=True) and p[-1] >= 100 * a - .06 and a > 0
    assert L.angle(k, (40., 40.), loop, a + .02)[0] is not None and L.angle(k, (40., 40.), 900., 0.)[0] is None


def test_deeper_cuts_need_less_stretch():
    a = [q['loops']['TARGET, string test']['stretch_above_pct'] for q in REP['measure']['two_cuts']]; assert a == sorted(a, reverse=True) and a[0] > 20


def test_stored_answer_is_the_one_in_the_readme():
    text = (DATA.parent / 'README.md').read_text(); m = REP['measure']; q = two(REP)['loops']; row = lambda n: (q[n]['stretch_above_pct'], q[n]['by_v']['90']['pct'])
    for n in ('relaxed hand, as measured in CAD', 'relaxed hand + 3 %', 'TARGET, string test', 'secondary check'): assert '| {} | {} |'.format(*(f'{v:.1f} %' for v in row(n))) in text, n
    assert f"{m['closed_lip']['stretch_pct']:.0f} %" in text and f"{m['one_cut_flat_pct']:.1f} %" in text and f"{m['closed_palm']['narrowest_skin_mm']:.1f} mm" in text and REP['skin']['sha256'][:12] in text and REV['skin']['sha256'][:12] in text


def test_no_problems_and_no_paths():
    assert REP['problems'] == [] and E.problems(REP) == [] and set(REP['parts']) == set(E.KIT) and REP['room']['mechanism_parts'] == 412
    for f in DATA.glob('*.json'): assert not re.search(r'/(Users|home|private|tmp)/', f.read_text())


@pytest.mark.parametrize('spoil, word', [
    (lambda r: r['measure']['strips']['little'].update(cut_z=2.5), 'skirt strip'),
    (lambda r: r['room']['flap']['thumb Y 40'][3].update(room_mm=.2), 'under the flap'),
    (lambda r: r['parts']['thumb_guide'].update(in_skin_mm3=5.), 'inside the skin'),
    (lambda r: r['parts']['little_block'].update(shadow_mm=170.), 'closed lip'),
    (lambda r: r['parts']['flat_guide'].update(closed=False), 'not closed'),
    (lambda r: two(r).update(uncut_above_mm=250.), 'shorter')])
def test_each_fault_is_refused(spoil, word): r = copy.deepcopy(REP); spoil(r); bad = E.problems(r); assert len(bad) == 1 and word in bad[0]


def test_thumb_cut_to_y45_would_touch_hardware_and_little_side_would_not():
    least = {n: min(q['room_mm'] for q in v) for n, v in REP['room']['flap'].items()}; assert least['thumb Y 45'] < .2 < E.ROOM < least['thumb Y 40'] and least['little Y 45'] > 1


def test_revised_wrist_changes_nothing_that_matters():
    a, b = two(REP), two(REV); assert abs(a['uncut_above_mm'] - b['uncut_above_mm']) < .5
    for s in E.SIDES: assert abs(a['cut_mm'][s] - b['cut_mm'][s]) < .5 and REV['measure']['strips'][s]['lip_depth_mm'] > 1.5
    assert E.problems(dict(measure=REV['measure'])) == []


def test_loop_bar_holds_300_and_350():
    b, c = T.loop_bar(); assert [2 * x + np.pi * (T.PEG + T.STRING) for x in c] == pytest.approx([300, 350], abs=.02) and b.isValid()


def test_flat_guide_slot_ends_in_the_hole():
    import cadquery as cq
    g = T.flat_guide(); inside = lambda x, y: g.isInside(cq.Vector(x, y, 0)); assert not inside(0, 7.5) and not inside(0, -20) and not inside(2.4, 7.5) and inside(0, 11) and inside(1, -20)


def test_flap_lies_flat_and_is_not_mirrored(cone):
    k, _ = cone
    for s in E.SIDES:
        G = T.flap(k, s); q, err = T.flat(G); assert err < 1.5 and G[20, -1, 2] > G[20, 0, 2]                                            # last column is on the back of the hand
        p = q * E.INSIDE[s] * (1, -1); u, v = p[20, -1] - p[20, 0], p[-1, 6] - p[0, 6]; page = np.sign(u[0] * v[1] - u[1] * v[0])          # on paper, Y up
        U, V = G[20, -1] - G[20, 0], G[-1, 6] - G[0, 6]; to_eye = np.array([-S.SIGN[s], 0, 0]); assert page == np.sign(np.cross(U, V) @ to_eye)      # seen from inside the glove


def test_template_scale(tmp_path, cone):
    k, _ = cone; E.template(tmp_path / 'a.svg', {s: T.flat(T.flap(k, s))[0] for s in E.SIDES}); t = (tmp_path / 'a.svg').read_text(); assert 'width="210mm" height="297mm" viewBox="0 0 210 297"' in t and 'width="50" height="50"' in t and 'RIGHT hand' in t


@real
def test_real_skin_is_only_read_and_the_little_tools_fit():
    before = Path(SKIN).read_bytes(); solid, m, ident = S.load(SKIN); k = S.Skin(m); b, g = T.tools(solid, k, 'little'); near = solid.intersect(T.box(15, 70, -12, 52, -25, 25))
    for p in (b, g): assert sum(v.Volume() for v in p.intersect(near).Solids()) < .5
    c = k.closed_above(40., 40.)['length']; assert Path(SKIN).read_bytes() == before and (ident['sha256'] != REP['skin']['sha256'] or c == pytest.approx(two(REP)['uncut_above_mm'], abs=.1))
