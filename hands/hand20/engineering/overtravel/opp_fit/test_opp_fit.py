"""Fast checks of the opposition cap study. The slow evidence is in results.json."""
import json
from pathlib import Path

import pytest

from engineering.overtravel.cmc.common import sha
from engineering.overtravel.opp_fit import stop, study, wires
from slim import profile as S

R = json.loads((Path(study.__file__).parent / 'results.json').read_text())
CASES = [(n, k, r) for n, p in R['pickups'].items() for k, r in p['free']['cases'].items()]


def test_record_matches_todays_code_poses_paths_and_grasps():
    assert R['sources_sha256'] == {n: sha(study.HERE / n) for n in study.SOURCES}
    assert R['named_deg'] == study.poses() and len(R['named_deg']) == 14
    assert R['paths_deg'] == study.staged() and len(R['paths_deg']) == 44
    assert R['stored_grasps_deg'] == study.grasps()


def test_profile_travel_is_unchanged():
    assert (stop.LO, stop.HI) == (-20, 85)
    assert R['wires']['released']['route'] == vars(wires.ROUTES['released'])


def test_what_each_cap_refuses():
    for c in study.CAPS:
        assert R['refused'][f'{c:g}'] == study.refused(c, R['named_deg'], R['paths_deg'], R['stored_grasps_deg'])
    for c in ('85', '80', '77.5'):
        assert not any(R['refused'][c].values())
    assert R['refused']['75']['named'] == {'pinch_little': .23} and len(R['refused']['75']['paths']) == 8
    assert set(R['refused']['70']['named']) == {'pinch_ring', 'pinch_little'}


def test_cap_changes_no_pickup():
    assert len(CASES) == 54 and all(r['same_verdict_as_stored'] and r['lift_change_mm'] == 0 for *_, r in CASES)
    for n, k, r in CASES:
        c = R['pickups'][n]['capped']['cases'][k]
        assert R['pickups'][n]['capped']['cap_deg'] == 77.5
        if k != 'unpowered':
            assert c == r and r['opposition_deg'][1] < 20
        assert (c['class'], c['retained']) == (r['class'], r['retained'])


def test_existing_pickup_misses_stay_recorded():
    clean = lambda n, s: [r['class'].startswith('clean') for m, _, r in CASES if m == n and r['split'] == s]
    for n in ('ball180', 'ball183'):
        assert (sum(clean(n, 'training')), len(clean(n, 'training'))) == (4, 7)
        assert (sum(clean(n, 'held_out')), len(clean(n, 'held_out'))) == (3, 6)
        assert max(r['cmc_most_deg'] for m, _, r in CASES if m == n) < 60
    assert all(clean('card170', 'training')) and all(clean('card170', 'held_out'))
    assert min(r['cmc_most_deg'] for m, _, r in CASES if m == 'card170') > 60       # not a CMC 60 result


def test_unpowered_thumb_falls_past_a_software_cap():
    for n in ('ball180', 'ball183'):
        assert R['pickups'][n]['free']['cases']['unpowered']['opposition_deg'][1] > 85


def test_full_travel_failures_stay_recorded():
    a, limit = R['full_travel_audit'], R['wires']['released']['height_limit_mm']
    over = {k: {float(q) for q, r in v.items() if max(r['height_mm']) > limit} for k, v in a.items()}
    assert over['released'] == {-20, 65, 75, 77.5, 80, 82.5, 85}
    assert over['refined'] == {-20, 82.5, 85}
    assert {float(q) for q, r in a['released'].items() if r['other_shape_mm'] > .1} == {77.5, 80, 82.5}


def test_highest_peak_without_a_second_shape():
    worst = lambda w, cap: max(R['wires'][w]['back_from'][cap].values())
    assert R['wires']['fine']['nodes'] == 87
    assert worst('fine', '80') < .001 and worst('released', '77.5') < .001
    assert worst('fine', '81.25') > .4 and worst('fine', '82.5') > .4
    assert worst('snap', '83') < .001 and worst('snap', '84') > .3                  # coarse wire gives a later angle
    assert all(max(v.values()) < .001 for v in R['wires']['refined']['back_from'].values())


def test_pad_meets_where_drawn():
    s = R['stop']
    t = s['touch_deg']
    hit = lambda shape, q: stop.turn(stop.yoke(), q).intersect(shape).Volume()
    p, h = stop.pad(t), stop.hook(t)
    assert all(hit(p, q) < 1e-6 and hit(h, q) < 1e-6 for q in (stop.LO, 0, 40, 75.23, 77.5, t - .1))
    assert hit(p, t + .3) > 1e-3 and hit(h, t + .3) < 1e-6
    assert t < s['meets_metal_without_pad_deg'] < stop.HI
    assert s['solids'] == [1, 1]
    assert min(g[0] for k in s['moving'].values() for g in k.values()) > .5


@pytest.mark.parametrize('cap', (80., 77.5))
def test_budget_adds_up(cap):
    b = study.budget(cap, R['servo_droop_deg'])
    assert b == R['budget'][f'{cap:g}']
    assert b['pad_met_first'] < b['pad_drawn_at'] < b['pad_met_last'] < b['at_rated'] < b['at_peak'] < stop.HI
    assert b['pad_met_last'] > 80                                                   # neither stop alone keeps the wires below 80


def test_only_the_lower_cap_stays_below_the_wire_angle_in_normal_use():
    assert R['budget']['77.5']['highest_in_normal_use'] < 80 < R['budget']['80']['highest_in_normal_use']


def test_loads():
    assert study.loads() == R['loads']
    assert S._BY_NAME[stop.J].limits[1] == 85
