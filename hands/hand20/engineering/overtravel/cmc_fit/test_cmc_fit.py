"""Fast checks on freshly built solids. The slow evidence is in results.json."""
import json
from functools import lru_cache
from pathlib import Path

import cadquery as cq
import numpy as np
import pytest

from engineering.overtravel.cmc.common import sha
from engineering.overtravel.cmc_fit import clip as K
from engineering.overtravel.cmc_fit import collect
from slim import thumb
from slim.architecture import stack

RESULTS = json.loads((Path(__file__).parent / 'results.json').read_text())
DIRECTION = {'back': -1, 'bend': 1}


@lru_cache(maxsize=None)
def yoke():
    """The released thumb_cmc_yoke, straight, in the joint's own frame."""
    return thumb._cmc()


def overlap(shape, q):
    return shape.intersect(yoke().rotate(cq.Vector(), cq.Vector(1, 0, 0), -q)).Volume()


def home(side, **k):
    """The clip pushed onto both plate edges."""
    return K.clip(side, **k).translate(cq.Vector(0, -K.SEAT, -K.SIGN[side] * K.SEAT))


@pytest.mark.parametrize('side', K.SIDES)
def test_stop_angle_and_free_stroke(side):
    s, stop = home(side), K.stop_angle(side)
    assert s.isValid() and len(s.Solids()) == 1
    assert overlap(s, stop - .1 * DIRECTION[side]) == pytest.approx(0, abs=1e-6)
    assert overlap(s, stop + .3 * DIRECTION[side]) > 1e-3
    assert all(overlap(K.clip(side), q) < 1e-9 for q in (K.LO, -5, 10, 30, 50, K.HI))


@pytest.mark.parametrize('side', K.SIDES)
def test_unfitted_clip_is_caught_inside_the_stroke(side):
    """With STOCK still on, the clip must stop the joint early, so fitting cannot be skipped unseen."""
    raw = home(side, past=K.PAST - np.degrees(K.STOCK / K.ARM))
    assert overlap(raw, K.limit(side)) > 1e-3


@pytest.mark.parametrize('side', K.SIDES)
def test_slides_on_past_ears_and_heads(side):
    """Straight on from the dorsal or palmar side, with the three other ear screws in."""
    plate = stack.seat()
    # The ears of the released motor model are round, 1.5, but cut flat at 8.00.
    square = cq.Workplane().box(20, 16, 16).val()
    post = [stack.axial(.75, 2.25, 1.5, y, z).intersect(square) for y, z in stack.EAR_YZ]
    barrel = stack.axial(-9., 7., K.BARREL)
    screws = [q for i, q in enumerate(stack.ear_screws(), 1) if f'{K.JOINT}_ear_screw_{i}' != K.replaced(side)]
    for t in (0., .5, 1., 2., 3.5, 5., 8., 12., 18.):
        c = K.clip(side).translate(cq.Vector(0, 0, K.SIGN[side] * t))
        assert all(c.intersect(o).Volume() < 1e-6 for o in (plate, barrel, *post, *screws)), t


def test_pair_shares_the_plate_and_keeps_off_its_screws():
    a, b = (K.clip(s) for s in K.SIDES)
    assert a.distance(b) > .5
    assert all(K.clip(s).distance(K.pin(s)) > .1 for s in K.SIDES)
    assert {K.replaced(s) for s in K.SIDES} == {'thumb_cmc_ear_screw_2', 'thumb_cmc_ear_screw_3'}
    # An M1.6x5 may be 0.24 long and must still not reach the bottom of its hole.
    assert K.HOLE_X > stack.SEAT_BACK + 5.24 + .2


def test_results_belong_to_these_sources():
    assert RESULTS['sources_sha256'] == {n: sha(collect.HERE / n) for n in collect.SOURCES}


def test_recorded_fit():
    b = RESULTS['bench']
    for s in K.SIDES:
        assert b[f'{s}_clip']['seated']['past_limit_deg'] == pytest.approx(K.PAST, abs=.02)
        assert b['too_long_clip_touches'][s]['past_limit_deg'] < 0
    assert not any(v['overlap_mm3'] for v in RESULTS['rest'].values())
    assert len(RESULTS['poses']['named']) == 12
    assert all(p['gap_mm'] > .15 and p['wire_mm'] > 1 for p in RESULTS['poses']['named'].values())
    assert RESULTS['fit']['back']['path']['65']['smallest_gap_mm'] > 0
    assert RESULTS['fit']['bend']['path']['-15']['smallest_gap_mm'] > 0
    assert min(g for d in RESULTS['wire_room'].values() for g in d.values()) > 3
    assert len(RESULTS['covers']) == 10
    assert all(r[s]['inside'] and r[s]['gap_mm'] > .25 for r in RESULTS['covers'].values() for s in K.SIDES)
    assert RESULTS['files']['hand_cmc_trial.step']['parts'] == 414


def test_recorded_no_go():
    """The reasons this pair is not a release. If one of these changes, rewrite the README."""
    q = RESULTS['budget']
    for walls in ('walls', 'free'):
        r = q['bend']['solver_wire_radius_mm'][walls]
        assert r['at_0.90_Nm'] < r['at_0.35_Nm'] < r['at_limit']
    assert q['bend']['solver_wire_radius_mm']['walls']['at_0.35_Nm'] < 5.36
    assert q['bend']['of_which_released_yokes_deg']['at_0.90_Nm'] > .7
    for s in K.SIDES:
        r = RESULTS[f'strength_{s}']['0.9']
        assert r['balance_error'] < 1e-5 and r['deepest_overlap_mm'] < 1e-6 and r['left_to_motor_mm'] > .05
        # The face ends at 7.00. The solve starts 0.05 off the plate, worth up to 1% of arm.
        assert r['push_N'] > .99 * 900 / K.CHILD_Z
