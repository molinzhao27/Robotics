"""Focused Option C (rack197) board-on plug-passage regression tests.

Verifies straight-ray DF57H (PLUG_MAX) and DF57AH (PLUG_AH_MAX) swept passages
against actual Option C palm (guard off) + interposer board + J1..J10 solids,
fail-closed negative control for the old -0.18 Y-lean ring ray, and the Y = -25
wrist duct width constraint for 2-tier arm-side plugs.
"""
from __future__ import annotations

import cadquery as cq
import pytest

from slim import palm
from slim.wiring import check, feeds


def test_option_c_closed_palm_plug_paths_clear_board_on():
    assert palm.SLOT_Y == pytest.approx(39.25, abs=1e-3)
    assert tuple(palm.GUARD_XY[3]) == (30.0, 27.5)

    for plug in (feeds.PLUG_MAX, feeds.PLUG_AH_MAX):
        gaps = check.plug_gaps(plug=plug)
        assert set(gaps) == {'middle', 'ring', 'little'}
        for digit, (dist, blocker) in gaps.items():
            assert dist > 0.30, f'{digit} ({plug[:2]}): {dist} mm vs {blocker}'
        assert gaps['ring'][0] >= 1.20, gaps['ring']
        assert gaps['middle'][0] >= 0.70, gaps['middle']
        assert gaps['little'][0] >= 0.50, gaps['little']


def test_option_c_all_five_digits_board_on_clear():
    all_paths = {**check.PLUG_PATHS, **check.OPEN_PLUG_PATHS}
    assert set(all_paths) == {'index', 'middle', 'ring', 'little', 'thumb'}
    for plug in (feeds.PLUG_MAX, feeds.PLUG_AH_MAX):
        gaps = check.plug_gaps(plug=plug, paths=all_paths)
        for digit, (dist, blocker) in gaps.items():
            assert dist > 0.30, f'{digit} ({plug[:2]}): {dist} mm vs {blocker}'
        assert gaps['index'][0] >= 1.30, gaps['index']
        assert gaps['thumb'][0] >= 2.00, gaps['thumb']


def test_old_ring_lean_fails_closed_against_board():
    """Negative control: old -0.18 Y-lean ring ray hits wrist_interposer/J8 at SLOT_Y=39.25."""
    bad = check.plug_gaps(
        plug=feeds.PLUG_MAX,
        paths={'ring': (7.85, 43.42 - 3.75, 3.05, -0.24, -0.18)},
    )
    assert bad['ring'][0] == 0.0
    assert bad['ring'][1] in {'wrist_interposer', 'interposer_j8', 'interposer_j9'}


def test_wrist_duct_width_confirms_arm_side_plugs_extend_outside_y_minus_25():
    """Verify actual palm_frame duct at Y=-25 is narrower than 3x side-by-side DF57 plugs."""
    pframe = next(p.shape for p in palm.build() if p.name == 'palm_frame')
    # Probe horizontal span inside the wrist duct at Y = -25..-22, Z = 0.
    # 3x PLUG_MAX (6.05 mm) = 18.15 mm wide must collide with the 17.6 mm duct walls.
    three_plugs = cq.Solid.makeBox(3 * feeds.PLUG_MAX[0], 3.0, feeds.PLUG_MAX[1],
                                   (-1.5 * feeds.PLUG_MAX[0], -25.0, -0.5 * feeds.PLUG_MAX[1]))
    assert pframe.intersect(three_plugs).Volume() > 0.5
    # Single plug (6.05 mm) passes cleanly through the duct center.
    one_plug = cq.Solid.makeBox(feeds.PLUG_MAX[0], 3.0, feeds.PLUG_MAX[1],
                                (-0.5 * feeds.PLUG_MAX[0], -25.0, -0.5 * feeds.PLUG_MAX[1]))
    assert pframe.intersect(one_plug).Volume() == pytest.approx(0.0, abs=1e-6)
