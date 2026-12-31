"""Fast checks on freshly built solids. The slow evidence is in results.json."""
import json
from functools import lru_cache
from pathlib import Path

import cadquery as cq
import pytest

from engineering.overtravel.cmc import clip as K
from engineering.overtravel.cmc import collect
from engineering.overtravel.cmc.common import sha
from slim import thumb

RESULTS = json.loads((Path(__file__).parent / 'results.json').read_text())
DIRECTION = {'back': -1, 'bend': 1}


@lru_cache(maxsize=None)
def yoke():
    """The released thumb_cmc_yoke, straight, in the joint's own frame."""
    return thumb._cmc()


def overlap(shape, q):
    return shape.intersect(yoke().rotate(cq.Vector(), cq.Vector(1, 0, 0), -q)).Volume()


def home(side):
    """The clip pushed onto both plate edges."""
    return K.clip(side).translate(cq.Vector(0, -K.SEAT, -K.SIGN[side] * K.SEAT))


@pytest.mark.parametrize('side', K.SIDES)
def test_clip_stops_outside_the_stroke(side):
    s, stop = home(side), K.stop_angle(side)
    assert s.isValid() and len(s.Solids()) == 1
    assert overlap(s, stop - .1 * DIRECTION[side]) == pytest.approx(0, abs=1e-6)
    assert overlap(s, stop + .3 * DIRECTION[side]) > 1e-3


@pytest.mark.parametrize('side', K.SIDES)
def test_whole_stroke_is_free(side):
    assert all(overlap(K.clip(side), q) < 1e-9 for q in (K.LO, -5, 10, 30, 50, K.HI))


@pytest.mark.parametrize('side', K.SIDES)
def test_too_long_clip_is_caught(side):
    assert overlap(K.clip(side, -1.), K.limit(side)) > 1e-3


def test_clips_do_not_touch_each_other_or_their_screws():
    a, b = (K.clip(s) for s in K.SIDES)
    assert a.distance(b) > .5
    assert all(K.clip(s).distance(K.pin(s)) > .1 for s in K.SIDES)
    assert {K.replaced(s) for s in K.SIDES} == {'thumb_cmc_ear_screw_1', 'thumb_cmc_ear_screw_4'}


def test_results_belong_to_these_sources():
    assert RESULTS['sources_sha256'] == {n: sha(collect.HERE / n) for n in collect.SOURCES}


def test_recorded_evidence():
    b = RESULTS['bench']
    assert b['released'] == {'back': None, 'bend': None}
    for side in K.SIDES:
        assert b[f'{side}_clip']['seated']['angle_deg'] == pytest.approx(K.stop_angle(side), abs=.02)
        assert b[f'{side}_clip']['as_drawn']['past_limit_deg'] > 1.5
        assert b[f'{side}_clip']['other_direction'] is None
        assert b['too_long_clip_touches'][side]['past_limit_deg'] < 0
        assert RESULTS['bounds'][side]['first_touch_past_limit_deg']['worst'] > 0
        s = RESULTS[f'strength_{side}']
        assert s['balance_error'] < 1e-4 and s['first_yield_Nm'] > .9 and s['left_to_motor_mm'] > .03
    assert b['running_gap_mm']['gap'] > .15
    assert not any(v['overlap_mm3'] for v in RESULTS['rest'].values())
    assert len(RESULTS['poses']['named']) == 12
    assert all(p['gap_mm'] > .15 and p['wire_mm'] > 1 for p in RESULTS['poses']['named'].values())
    assert not RESULTS['poses']['thumb_range']['under_0.1']
    assert RESULTS['fit']['back']['path']['65']['smallest_gap_mm'] > .04
    assert RESULTS['fit']['bend']['path']['-15']['smallest_gap_mm'] > .04
    # Known miss: the bend clip stands proud of the solved Pearl rest fabric.
    gaps = {(c, s): v['radial_gap_mm'] for c, d in RESULTS['fabric'].items() if isinstance(d, dict) for s, v in d.items()}
    assert min(gaps, key=gaps.get) == ('Pearl rest', 'bend') and min(gaps.values()) > -.25
    assert min(v for k, v in gaps.items() if k != ('Pearl rest', 'bend')) > 0
    assert RESULTS['files']['hand_cmc_trial.step']['parts'] == 414
