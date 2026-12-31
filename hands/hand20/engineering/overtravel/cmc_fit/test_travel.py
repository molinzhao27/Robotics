"""Fast checks of the lower bend limit study. Snapshot and picture evidence is in travel.json."""
import json
from pathlib import Path

import cadquery as cq
import pytest

from engineering.overtravel.cmc_fit import clip as K
from engineering.overtravel.cmc_fit import travel as T
from slim import thumb

R = json.loads((Path(T.__file__).parent / 'travel.json').read_text())
RECORDED = json.loads((Path(T.__file__).parent / 'results.json').read_text())


def test_record_matches_todays_poses_paths_and_grasps():
    assert R['named_deg'] == T.poses() and len(R['named_deg']) == 14
    assert R['paths_deg'] == T.staged() and len(R['paths_deg']) == 44
    assert R['stored_grasps_deg'] == T.grasps()


def test_what_sixty_degrees_refuses():
    r = R['refused']['60']
    assert not r['named'] and not r['paths'] and not r['pickup_closed']
    assert r['pickup_open'] == ['sphere', 'card']
    assert max(q for _, q in R['paths_deg'].values()) == 55         # no room at all at a 55 limit
    assert R['refused']['50']['paths'] and not R['refused']['55']['paths']


def test_a_limit_is_refused_not_clamped():
    from slim import profile as S
    with pytest.raises(ValueError):
        S.pose({K.JOINT: K.HI + .1}, check_limits=True)


def test_reserve_adds_up():
    sight = T.sighting()
    for v in T.LIMITS:
        r = T.reserve(v, sight, RECORDED)
        assert r == R['reserve'][f'{v:g}']
        assert r['left_mm'] == pytest.approx(r['to_65_mm'] - sum(r['used_mm'].values()), abs=.002)
    assert R['reserve']['60']['left_mm'] > 0 > R['reserve']['61.5']['left_mm']


def test_bend_clip_drawn_for_sixty():
    """Same clip, longer end face. Free to 60, met just after. Nothing else about it is checked."""
    c = K.clip('bend', past=60 - K.HI + K.PAST).translate(cq.Vector(0, -K.SEAT, K.SEAT))
    hit = lambda q: c.intersect(thumb._cmc().rotate(cq.Vector(), cq.Vector(1, 0, 0), -q)).Volume()
    assert c.isValid() and len(c.Solids()) == 1
    assert all(hit(q) < 1e-9 for q in (-15, 0, 30, 60, 60.7)) and hit(61.2) > 1e-3


def test_flats_are_in_view():
    assert all(v == 1 for q in R['flats_seen'].values() for v in q.values())
