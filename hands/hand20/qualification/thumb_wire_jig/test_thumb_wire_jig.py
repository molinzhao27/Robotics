"""Quick guards. The full checks are in check.py, their last results in results.json."""
import hashlib
import json
from pathlib import Path

import numpy as np
import pytest

from qualification.thumb_wire_jig import check, export, jig
from slim.profile import CONFIG, drive_frame
from slim.wiring import coupon, routes, shapes, simulate

R = json.loads((Path(__file__).parent / 'results.json').read_text())


def test_results_belong_to_this_source_and_p58():
    m = R['manifest']
    assert m['source_sha256'] == export.source_hash()
    assert m['wire_stamp'] == simulate.stamp()
    assert m['skeleton_sha256'] == hashlib.sha256(json.dumps(CONFIG, sort_keys=True).encode()).hexdigest()
    assert m['skeleton_sha256'].startswith('7961ee5f7b87')


def test_old_coupon_cannot_do_this_joint():
    with pytest.raises(ValueError, match='parallel'):
        coupon.parts(jig.JOINT)


@pytest.mark.parametrize('q', sorted(jig.STOPS))
def test_clamps_sit_on_the_released_wire_ends(q):
    world = shapes.world({jig.JOINT: q, 'thumb_opposition': 23.})['loom_thumb_mcp']
    T = np.linalg.inv(drive_frame(jig.JOINT, {jig.JOINT: q, 'thumb_opposition': 23.}))
    x = jig.place(world @ T[:3, :3].T + T[:3, 3])
    for side, F, i, inner in (('fixed', np.eye(4), 0, 1), ('moving', jig.second(q), -1, -2)):
        C = F @ jig.clamp_frame(side)
        for w in range(4):
            free, tail = ((x[w, k] - C[:3, 3]) @ C[:3, :3] for k in (inner, i))
            y = -jig.wire_one_side(side) * routes.OFFSETS[w]
            assert free == pytest.approx([0, y, 10.365], abs=.01)
            assert tail == pytest.approx([2.6, y, 10.365], abs=.02)


def test_motor_axes_are_seventy_degrees_apart_and_the_arm_turns_the_right_way():
    assert np.degrees(np.arccos(jig.second(0)[2, 2])) == pytest.approx(70., abs=.01)
    for q in jig.STOPS:
        assert jig.second(q) == pytest.approx(jig.turn(q) @ jig.second(0), abs=1e-9)


def test_pin_holes_line_up_only_at_their_own_angle():
    for q, ring in jig.STOPS.items():
        for p, other in jig.STOPS.items():
            if p != q and other == ring:          # next hole on the ring is well past the pin
                assert 2 * jig.RINGS[ring] * np.sin(np.radians(abs(p - q)) / 2) > 2 * jig.HOLE


def test_solids_and_cut_lengths():
    s = jig.solids()
    assert set(s) == set(jig.BUILD) and all(v.isValid() for v in s.values())
    free, cut = jig.lengths()
    assert cut - free == pytest.approx([6.4] * 4)
    assert cut.tolist() == pytest.approx(R['manifest']['cut_length_mm'], abs=.01)


def test_nothing_overlaps_at_29():
    every = {**jig.assembly(29), **jig.hardware(29)}
    assert check._overlaps(every, every) == {}


def test_recorded_checks():
    assert R['motion'] == {'overlaps': {}, 'ways_off': [], 'blocked_when_fitting': {}}
    assert all(v['parts'] == 412 and v['worst_wire_end_offset_mm'] < .03 for v in R['endpoints'].values())
    assert all(p['step_ok'] and p['stl_watertight'] for p in R['parts'].values())
    assert R['manifest']['plate']['inside_bed']
    for v in R['views'].values():
        for side in 'AB':
            assert v[side]['tight_spot_seen'] and v[side]['tightest_wire_seen'] >= .9
