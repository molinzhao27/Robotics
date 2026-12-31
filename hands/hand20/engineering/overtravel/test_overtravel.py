"""Fast checks on freshly built solids. The slow evidence is in results.json."""
import json
from functools import lru_cache
from pathlib import Path

import cadquery as cq
import pytest
import trimesh

from engineering.overtravel import collect
from engineering.overtravel import export as E
from engineering.overtravel import hardware as H
from engineering.overtravel import limiter as L
from engineering.overtravel import rig as G
from slim import drives, links
from slim.architecture import stack

RESULTS = json.loads((Path(__file__).parent / 'results.json').read_text())
BENDS = ('middle_mcp', 'middle_pip', 'middle_dip')


@lru_cache(maxsize=None)
def child(joint):
    """The released metal beyond the joint, straight, in the joint's own frame."""
    digit, kind = joint.split('_')
    if kind == 'dip':
        return links._distal(joint, links.lengths(digit)[2])
    return links._metal(joint, f'{digit}_{"pip" if kind == "mcp" else "dip"}')


def overlap(shape, joint, q):
    turned = child(joint).rotate(cq.Vector(), cq.Vector(1, 0, 0), -q)
    return shape.intersect(turned).Volume()


def seat(shape, joint):
    return shape.translate(cq.Vector(0, -L.SEAT, 0))


@pytest.mark.parametrize('joint', BENDS)
def test_arch_stops_outside_the_stroke(joint):
    a, stop = seat(L.arch(joint), joint), L.stop_angle(joint, -1)
    assert a.isValid() and len(a.Solids()) == 1
    assert stop == L.LIMITS[joint][0] - L.PAST
    assert overlap(a, joint, stop + .1) == pytest.approx(0, abs=1e-6)
    assert overlap(a, joint, stop - .3) > 1e-3


@pytest.mark.parametrize('joint', BENDS)
def test_whole_stroke_is_free(joint):
    lo, hi = L.LIMITS[joint]
    a = L.arch(joint)
    assert all(overlap(a, joint, q) < 1e-9 for q in (lo, lo + 2, lo + 20, (lo + hi) / 2, hi))


@pytest.mark.parametrize('joint', BENDS)
def test_wrong_arch_is_caught(joint):
    """An arch one degree too long must collide inside the stroke."""
    wrong = L.arch(joint, past=-1.)
    assert overlap(wrong, joint, L.LIMITS[joint][0]) > 1e-3


def test_bar_stops_folding_and_leaves_the_stroke_free():
    b = L.bar()
    a = L.facets('middle_pip')[0] - 90.
    down = b.translate(cq.Vector(0, *(v * L.SEAT for v in L._rot(1., 0., a))))
    assert b.isValid() and len(b.Solids()) == 1
    assert all(overlap(b, 'middle_pip', q) < 1e-9 for q in (0, 60, 100, 110))
    assert overlap(down, 'middle_pip', 112.9) < 1e-6
    assert overlap(down, 'middle_pip', 113.3) > 1e-3


def test_cheek_only_loses_material():
    span = links._BY_NAME['middle_pip'].origin[1, 3]
    old = links._cheek('middle_mcp', 'middle_pip').translate(cq.Vector(0, -span, 0))
    new = L.trial_cheek()
    assert new.cut(old).Volume() < 1e-6 and 10 < old.Volume() - new.Volume() < 20
    assert new.intersect(L.bar()).Volume() < 1e-9


@lru_cache(maxsize=1)
def rig():
    """The print rig, cut from the released parts as this source builds them."""
    release = [*links.phalanx('middle_mcp', 'middle_pip'), *links.phalanx('middle_pip', 'middle_dip'),
               *drives.build()]
    return G.parts({p.name: p.shape for p in release})


PRINTED = ('base', 'lever', 'cheek', 'bar', 'arch_fit', 'arch_push', 'check_back', 'check_bend')


@pytest.mark.parametrize('name', PRINTED)
def test_rig_part_prints(name, tmp_path):
    """One piece from the first layer, no slot under a nozzle width, nothing started in air."""
    assert set(rig()) == set(PRINTED)
    r = E.printable(G.flat(name, rig()[name]), tmp_path / f'{name}.stl')
    assert r['watertight'] and r['bed_pieces'] == 1 and r['air_starts'] == 0, r
    assert r['thin_slot_mm2'] == 0, r
    if name.startswith('arch'):
        assert r['level_over_air_mm2'] == 0, r


def test_stock_screws_fit_the_rig_as_sliced():
    saved = json.loads((Path(__file__).parent / 'hardware.json').read_text())
    now = json.loads(json.dumps(H.study(rig())))
    assert now == {k: saved[k] for k in now}
    assert saved['stl_sha256'] == {n: RESULTS['files'][f'rig/{n}']['stl_sha256'] for n in PRINTED}
    # The short screw never fills the nut. The long one does at both ends of its tolerance.
    assert now['pivot']['M3x12']['long']['past_nut_mm'] < 0
    assert min(v['past_nut_mm'] for v in now['pivot']['M3x16'].values()) >= 2 * H.M3['pitch']
    g = now['pivot_gaps']
    assert min(v for k, v in g.items() if k.startswith('tail')) > 5 and min(g['head_to'].values()) > 1
    assert not any(g['overlap_mm3'].values())
    assert now['cheek']['M1.6x4']['full_circle_mm'] == 0 and now['cheek']['M1.6x6']['full_circle_mm'] >= .9
    assert now['cheek']['M1.6x6']['to_hole_end_mm'] > 1 and min(now['cheek_wall_mm'].values()) > 1


def test_socket_heads_fit_without_drilling():
    h = json.loads((Path(__file__).parent / 'hardware.json').read_text())['m16_heads']
    assert h['largest_head_mm'] == [3.14, 1.6]
    assert min(v for k in h['room_after_shrink_mm'].values() for v in k.values()) >= .2
    # The first cheek had no room for them once printed.
    assert 2 * links.CHEEK_THROAT_R - H.SHRINK < H.HEADS['ISO 4762 plain'][0]
    assert all(b['iso_4762_least'] > b['head_2.40'] for b in h['bearing_mm2'].values())
    assert min(v for k in h['gap_mm'].values() for v in k.values()) > 3
    assert min(h['key_gap_mm'].values()) > .5
    assert h['lever']['least_gap_mm'] - h['lever']['between_steps_mm'] > 3


def test_rig_cheek_keeps_the_faces_that_matter():
    """Only the screw pockets open, and only the empty wire lane is filled."""
    span = links._BY_NAME['middle_pip'].origin[1, 3]
    hand = L.trial_cheek(G.JOINT, links._cheek('middle_mcp', 'middle_pip').translate(cq.Vector(0, -span, 0)))
    new = rig()['cheek']
    y, z = H.cheek_yz()
    r, e = G.HEAD_R + 1e-3, L.NEAR_EAR
    zone = stack.axial(-14., G.SEAT_BACK + .1, r, *e)
    for s in (-1, 1):
        zone = zone.fuse(stack.axial(-14., H.CHEEK_HEAD + 1e-3, r, y, s * z),
                         links._box(-14., H.CHEEK_HEAD + 1e-3, y - r, y + r, *sorted((s * z, s * 12.))))
    assert hand.cut(new).cut(zone).Volume() < 1e-4
    lane = links._box(-9.501, -7.749, y - 2.7, y + 2.7, -3.151, 3.151)
    assert new.cut(hand).cut(lane).Volume() < 1e-4
    # The dovetail and the floor under the heads are the hand's own.
    foot = L._foot(G.JOINT, L.SLOT + .8)
    assert abs(new.intersect(foot).Volume() - hand.intersect(foot).Volume()) < 1e-6
    assert new.intersect(rig()['bar']).Volume() < 1e-9


def test_layer_check_sees_the_old_faults():
    """The first rig had a loose motor plug, 0.05 of air round it, and 0.20 slots."""
    def look(solid):
        v, f = E.C.mesh(solid, .01)
        return E.layers(trimesh.Trimesh(v, f))
    plate = cq.Workplane().box(30, 30, 2, centered=(True, True, False))
    ring = plate.cut(cq.Workplane().circle(8.05).circle(8.).extrude(2.)).val()
    slit = plate.cut(cq.Workplane().box(.2, 9., 2, centered=(True, True, False))).val()
    assert look(ring)['bed_pieces'] == 2 and look(ring)['thin_slot_mm2'] > 2
    assert look(slit)['bed_pieces'] == 1 and look(slit)['thin_slot_mm2'] > 1.5
    assert look(plate.val()) == {'thin_slot_mm2': 0., 'bed_pieces': 1, 'air_starts': 0}


def test_rig_filling_stays_off_the_working_faces():
    base, lever = rig()['base'], rig()['lever']
    # The thicker plug ends inside the seat. Ahead of the ears the barrel is still 16.00.
    tube = stack.axial(L.EAR_FRONT + .01, 9.4, 8.3).cut(stack.axial(L.EAR_FRONT, 9.45, L.BARREL + 1e-3))
    assert base.intersect(tube).Volume() < 1e-6
    # The outer half of both cheek screw holes keeps the released 1.60 bore.
    y, z = links._cheek_fixings('middle_mcp', 'middle_pip')
    y -= links._BY_NAME['middle_pip'].origin[1, 3]
    for side in (-1, 1):
        half = stack.axial(-1.7, 1.4, .79, y, side * z).intersect(
            links._box(-2, 2, -40, -12, *sorted((side * 5.45, side * 9.))))
        assert half.Volume() > 2 and base.intersect(half).Volume() < 1e-6
    # The cheek still lies flat.
    assert base.BoundingBox().xmin == pytest.approx(G.SEAT_BACK, abs=1e-6)
    assert base.intersect(rig()['cheek']).Volume() < 1e-6
    turned = lambda q: lever.rotate(cq.Vector(), cq.Vector(1, 0, 0), -q)
    assert all(base.intersect(turned(q)).Volume() < 1e-6 for q in (-20, -3, 0, 45, 90, 113))
    for name in ('arch_fit', 'arch_push'):
        a = seat(rig()[name], G.JOINT)
        assert a.intersect(turned(-2.9)).Volume() < 1e-6 < 1e-3 < a.intersect(turned(-3.3)).Volume()
    a = L.facets(G.JOINT)[0] - 90.
    down = rig()['bar'].translate(cq.Vector(0, *(v * L.SEAT for v in L._rot(1., 0., a))))
    assert down.intersect(turned(112.9)).Volume() < 1e-6 < 1e-3 < down.intersect(turned(113.3)).Volume()


def test_results_belong_to_these_sources():
    assert RESULTS['sources_sha256'] == {n: collect.digest(n) for n in collect.SOURCES}


def test_recorded_evidence():
    for joint, r in RESULTS['bench'].items():
        lo, hi = r['limits_deg']
        assert r['without']['back'] is None, joint
        assert r['as_drawn']['back']['angle_deg'] < lo - 2
        assert r['seated']['back']['angle_deg'] == pytest.approx(lo - L.PAST, abs=.02)
        assert r['running_gap_mm']['gap'] > .15
        if joint.endswith('_pip'):
            assert r['seated']['bend']['angle_deg'] == pytest.approx(hi + L.PAST, abs=.02)
            assert r['without']['bend']['angle_deg'] > hi + 10
    assert len(RESULTS['bench']) == 12
    assert not RESULTS['rest']['overlaps']
    assert all(c['added_mm3'] == 0 for c in RESULTS['rest']['cheeks'].values())
    assert len(RESULTS['poses']) == 12
    assert all(p['nearest_other_link_mm'] > .15 and p['nearest_wire_mm'] > 3 for p in RESULTS['poses'].values())
    # Mesh error of the fabric is 0.05.
    assert min(g for cover in RESULTS['skin'].values() for g in cover.values()) > -.05
    assert RESULTS['files']['hand_trial.step']['parts'] == 416
    assert not any(RESULTS['rig']['overlap_mm3'].values())
