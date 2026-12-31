"""Quick guards. The full checks are in check.py, their last results in results.json."""
import hashlib
import json
from pathlib import Path

import cadquery as cq
import numpy as np
import pytest

from qualification.opposition_wire_jig import check, export, jig, printcheck
from qualification.thumb_wire_jig.export import mesh
from slim.profile import CONFIG, drive_frame
from slim.wiring import coupon, routes, shapes

R = json.loads((Path(__file__).parent / 'results.json').read_text())


def test_results_belong_to_this_source_and_p58():
    m = R['manifest']
    assert m['source_sha256'] == export.source_hash()
    assert m['brace_and_taps'] == export.inputs()
    assert m['profile_sha256'] == '3fdec0ce035cdc95303b262168bad637825900c30dd35bb3f21c62804488e161'
    assert m['skeleton_sha256'] == hashlib.sha256(json.dumps(CONFIG, sort_keys=True).encode()).hexdigest()
    assert m['skeleton_sha256'] == '7961ee5f7b875663d47a39857923bca81b5372099cf9186e1db341f5da328f18'


def test_old_coupon_cannot_do_this_joint():
    with pytest.raises(ValueError, match='parallel'):
        coupon.parts(jig.JOINT)


def test_routes():
    assert list(vars(jig.CANDIDATE).values()) == [5.85, 3.93, -.09, -3.92, 4.78, -67.77, 4., -.02]
    assert R['candidate']['frames']['stored_route']['layout'] == list(vars(jig.CANDIDATE).values())
    # The hand holds one of the two. Any third route needs a new jig.
    assert routes.route(jig.JOINT) in jig.ROUTES.values()


@pytest.mark.parametrize('q', sorted(jig.STOPS))
def test_clamps_sit_on_the_wire_ends_of_the_hand(q):
    dress = next(d for d, r in jig.ROUTES.items() if r == routes.route(jig.JOINT))
    world = shapes.world({jig.JOINT: q})['loom_thumb_cmc']
    T = np.linalg.inv(drive_frame(jig.JOINT, {jig.JOINT: q}))
    x = jig.place(world @ T[:3, :3].T + T[:3, 3])
    for side, F, i, inner in (('fixed', np.eye(4), 0, 1), ('moving', jig.second(q), -1, -2)):
        C = F @ jig.clamp_frame(side, dress)
        for w in range(4):
            free, tail = ((x[w, k] - C[:3, 3]) @ C[:3, :3] for k in (inner, i))
            y = -jig.wire_one_side(side, dress) * routes.OFFSETS[w]
            assert free == pytest.approx([0, y, 10.365], abs=.01)
            assert tail == pytest.approx([shapes.END, y, 10.365], abs=.01)


def test_motor_axes_are_square_and_the_arm_turns_the_right_way():
    for q in jig.STOPS:
        assert jig.second(q)[2, 2] == pytest.approx(0, abs=1e-6)
        assert jig.second(q) == pytest.approx(jig.arm_turn(q) @ jig.second(0), abs=1e-9)


def test_travel_covers_the_joint_and_pin_holes_do_not_mix():
    assert min(jig.STOPS) == -20 and max(jig.STOPS) == 85
    for q, ring in jig.STOPS.items():
        for p, other in jig.STOPS.items():
            if p != q and other == ring:          # next hole on the ring is well past the pin
                assert 2 * jig.RINGS[ring] * np.sin(np.radians(abs(p - q)) / 2) > 2 * jig.HOLE


def test_both_ends_turned_from_the_old_route():
    for side, turned in (('fixed', 10.), ('moving', 30.)):
        x, y = (jig.clamp_frame(side, d)[:3, 0] for d in jig.ROUTES)
        assert np.degrees(np.arccos(x @ y)) == pytest.approx(turned, abs=1e-5)
    free, cut = jig.lengths()
    assert free.tolist() == pytest.approx([34.374, 34.605, 34.958, 35.459], abs=.001)
    assert cut - free == pytest.approx([6.4] * 4)
    assert cut.tolist() == pytest.approx(R['manifest']['routes']['candidate']['cut_length_mm'], abs=.01)


def test_gauges():
    assert jig.LIMIT == pytest.approx(1.2) and jig.FLAG == .55
    for side, name in (('fixed', 'fixed_post'), ('moving', 'moving_post')):
        back = np.linalg.inv(jig.clamp_frame(side))
        post = jig.solids()[name].moved(jig.matrix(back))
        for k, h in enumerate((1.2, 1.6, 2.0)):
            for y in (4.8, -4.8):                 # just above each step, on both sides of the cap
                p = cq.Vertex.makeVertex(1.6 + 2.2 * k, y, jig.TOP + h + .1)
                assert post.distance(p) == pytest.approx(.1, abs=1e-6)
    brace = jig.solids()['brace']
    at = lambda s, t: brace.distance(cq.Vertex.makeVertex(s, t, 2.))
    assert at(12., .3) == pytest.approx(.3, abs=1e-6)       # real edge between the tabs
    for a, b in jig.FLAG_S:
        assert at((a + b) / 2, .75) == pytest.approx(.2, abs=1e-6)


def test_solids():
    s = jig.solids()
    assert set(s) == set(jig.BUILD) and all(v.isValid() for v in s.values())


def test_nothing_overlaps_at_85():
    every = {**jig.assembly(85), **jig.hardware(85)}
    assert check._overlaps(every, every) == {}


def test_legacy_is_on_hold_and_off_the_plate():
    assert R['manifest']['routes']['legacy']['on_hold'] and not R['manifest']['routes']['candidate']['on_hold']
    assert set(R['legacy_parts']) == set(jig.ROUTED) and not any('legacy' in n for n in export.BED)
    assert len(export.BED) == sum(jig.COUNT.values())


def test_recorded_checks():
    for dress in jig.ROUTES:
        m = dict(R[dress]['motion'])
        assert m.pop('pin_play_deg') <= .5
        assert m == {'overlaps': {}, 'ways_off': [], 'blocked_when_fitting': {}, 'pins_wrong': []}
        f = R[dress]['frames']
        assert f['brace_edge']['parts'] == 412
        assert max(f['brace_edge']['jig_to_source_mm'], f['brace_edge']['palm_frame_to_source_mm']) < .01
        for q in check.ANGLES:
            assert f[f'{q:g}']['worst_end_offset_mm'] < .01 and f[f'{q:g}']['worst_heading_error_deg'] < .05
    assert R['candidate']['frames']['jig_model_to_stored_wires_mm']['closing']['worst'] < .01
    for group in ('parts', 'legacy_parts'):
        assert all(p['step_ok'] and p['stl_watertight'] for p in R[group].values())
    assert R['manifest']['plate']['inside_bed'] and R['manifest']['plate']['smallest_gap_mm'] > 10
    a = R['manifest']['assembly']
    assert a['solids'] == a['solids_read_back']
    # The square photo always shows the tightest spot.
    assert all(v['B']['tight_spot_seen'] and v['B']['tightest_wire_seen'] >= .9 for v in R['views'].values())


def test_the_candidate_is_not_recorded_as_meeting_the_limit():
    """0.63 mm wire stays over 1.20 mm at the fixed motor, so nobody may read these results as a pass."""
    high = {n: r['stands_out'][0] for n, r in R['limit'].items()}
    assert min(high['candidate -20'], high['candidate 85']) > jig.LIMIT
    assert max(high['wire_050 -20'], high['wire_050 85']) < jig.LIMIT


def test_every_part_prints_without_support():
    """From the imitation toolpaths. A real slice still has to confirm it."""
    assert set(R['print']) == set(jig.BUILD)
    for name, r in R['print'].items():
        assert r['bodies'] == 1, name
        assert not (r['floating'] or r['uncovered'] or r['closed_holes'] or r['reaches']), name
        assert all(s['reach_mm'] < 1 for s in r['shape_steps']), name


def test_the_print_check_still_catches_a_flat_nut_roof():
    block = jig._box(0, 14, 0, 14, 0, 12).cut(jig._box(4, 9.7, -1, 10, 3, 7))
    good = jig._box(0, 14, 0, 14, 0, 12).cut(
        jig._slot(-1, 10, 7).rotate((0, 0, 0), (0, 0, 1), 90).translate((6.85, 0, 0)))
    bad, fine = (printcheck.audit(mesh(s), 'block') for s in (block, good))
    assert bad['reaches'] and bad['shape_steps'][0]['reach_mm'] > 2.5
    assert not fine['reaches'] and not fine['closed_holes']


def test_nuts_go_in_bear_on_a_roof_and_screws_take_a_key():
    a = R['access']
    assert len(a['nut_path_overlap_mm3']) == 8 and max(a['nut_path_overlap_mm3'].values()) < .001
    assert min(a['nut_bears_mm3'].values()) > .5 and a['keys_blocked'] == {}


def test_the_middle_of_an_eight_is_solid():
    plate = jig.solids()['plate']
    x = 63.4 - 3.4 - .9 - 1.7                     # middle of the 8 in 80
    for y in (-.85, .85):
        p = jig.turn(-80)[:3, :3] @ [x, y, 0] + [0, 0, jig.ARM_LOW - .3]
        assert plate.isInside(cq.Vector(*p))


def test_new_data_never_comes_out_approved(tmp_path):
    jig.solids()
    try:
        dress = jig.variant(trim=.5, pin_hole=3.2)
        assert jig.lengths('candidate')[1] - jig.lengths(dress)[1] == pytest.approx([.5] * 4)
        m = export.export(tmp_path, dress, 'test')
        assert m['approved'] is False and m['status'].startswith('Variant, not approved')
        assert (tmp_path / 'NOT_APPROVED.txt').exists() and not (tmp_path / export.HOLD).exists()
    finally:
        for d in (jig.ROUTES, jig.TRIM, jig.STEPS):
            d.pop('variant', None)
        jig.PIN_HOLE = jig.HOLE
        jig.solids.cache_clear()
        jig.lengths.cache_clear()
    assert R['manifest']['approved'] is False and R['manifest']['pin_hole_mm'] == 3.4
