"""R120 L8 carrier, four contact endpoints and independent Round OK inspection."""
from __future__ import annotations

import numpy as np
import pytest

from slim import profile as P
from slim.architecture import motion_guard
from tools.white_finish.role_map import ALL_WARM_WHITE


def test_thumb_seat_is_fixed_before_roll_and_after_the_real_cmc_joint():
    assert len(P.JOINTS) == 20
    assert P.JOINTS[-4:] == ('thumb_opposition', 'thumb_cmc', 'thumb_mcp', 'thumb_ip')
    assert P.CONFIG['digits']['thumb']['seat_cant_deg'] == 8
    assert P.CONFIG['digits']['thumb']['roll'] == -120
    assert P.CONFIG['thumb_limits'] == dict(opposition=[-20, 85], cmc=[-15, 65], mcp=[0, 75], ip=[0, 80])
    assert P.lengths('thumb') == (24.378, 30.815, 28.396)
    np.testing.assert_allclose(P.landmarks()['thumb'], [
        [-34., 21., -4.],
        [-52.046928935, 37.186603531, -13.396926208],
        [-68.453219654, 54.933608560, -16.585079487],
        [-89.191584102, 77.366702332, -20.615063215],
        [-108.301971799, 98.038781863, -24.328690277],
    ], rtol=0., atol=1e-8)
    # Parallel MCP/IP stators in neutral. A reversed roll gives the same arm
    # centres in this pose, so the directed output axis needs its own check.
    for joint in ('thumb_mcp', 'thumb_ip'):
        np.testing.assert_allclose(P.drive_frame(joint)[:3, 0],
                                   [-.212703951521, -.021142407284, .976887929919], rtol=0., atol=1e-10)
    for cmc in (-15., 0., 65.):
        q = {'thumb_cmc': cmc}
        np.testing.assert_allclose(P.drive_frame('thumb_cmc', q), P.drive_frame('thumb_cmc'))
        rel = np.linalg.inv(P.frames(q)['thumb_cmc']) @ P.drive_frame('thumb_mcp', q)
        ang = np.radians(-8.)
        np.testing.assert_allclose(rel[:3, 3], 24.378 * np.array([0., np.cos(ang), np.sin(ang)]), atol=1e-10)


@pytest.mark.parametrize('name,digit,thumb_end,finger_end', [
    ('open', 'index', [-85.9348540, 110.9029231, -21.9836524], [-48.8760483, 187.2639337, .63]),
    ('pinch_index', 'index', [-33.4109752, 82.0473344, -78.9393559], [-33.4004527, 82.5920934, -75.6456420]),
    ('pinch_middle', 'middle', [-12.7973063, 94.8607741, -81.3213493], [-7.2581755, 92.8747360, -79.7796127]),
    ('pinch_ring', 'ring', [9.3373549, 85.1794838, -81.1323304], [15.8691074, 84.5668960, -78.0751390]),
    ('pinch_little', 'little', [35.3151382, 58.5924127, -74.3795206], [40.2982057, 60.8900407, -73.9315800]),
])
def test_pose_registration(name, digit, thumb_end, finger_end):
    q = P.pose(name, check_limits=True)
    assert not P.motion_warnings(q) and not motion_guard.plate_warnings(q)
    for d, expected in [('thumb', thumb_end), (digit, finger_end)]:
        np.testing.assert_allclose(P.tips(q)[d], expected, atol=1e-6, rtol=0.)


def test_round_ok_remains_an_independent_viewer_pose():
    assert len(P.POSES) == 12 and 'round_ok' not in P.POSES
    assert P.pose('pinch') == P.pose('pinch_index')
    values = [-5.595518129467412, 52.91036591225443, 61.05070823306899, 30.3158649698889,
              *([0., 15., 20., 10.] * 3),
              26.016600709447886, 57.00156151710367, 33.820777960036196, 34.7753331801629]
    q = P.pose(dict(zip(P.JOINTS, values, strict=True)), check_limits=True)
    assert q not in P.POSES.values()
    assert not P.motion_warnings(q) and not motion_guard.plate_warnings(q)
    np.testing.assert_allclose(P.tips(q)['thumb'], [-31.6097174, 82.6329113, -78.1246353], atol=1e-6, rtol=0.)
    np.testing.assert_allclose(P.tips(q)['index'], [-33.5240942, 83.6685484, -75.5932330], atol=1e-6, rtol=0.)


def test_cmc_carrier_and_warm_white_survive_reposing():
    from slim import thumb

    parts = {p.name: p for p in thumb.build()}
    carrier = parts['thumb_cmc_yoke']
    assert carrier.shape.isValid() and len(carrier.shape.Solids()) == 1
    assert carrier.shape.Volume(1e-6) == pytest.approx(1504.486852724, abs=.001)
    assert carrier.material == '17-4PH H900 stainless steel'
    assert carrier.process == 'machine'
    assert 'Mask' in carrier.meta['finish']
    assert len(set(parts) & ALL_WARM_WHITE) == 6
    for n, part in parts.items():
        if n in ALL_WARM_WHITE:
            assert part.color == '#E6E5E0'
        else:
            assert part.process == 'buy' and part.color == thumb.STEEL
    moved = carrier.posed('open')
    assert moved.meta == carrier.meta and moved.color == carrier.color
    expected = P.delta('open')['thumb_cmc'] @ np.r_[carrier.shape.Center().toTuple(), 1.]
    np.testing.assert_allclose(moved.shape.Center().toTuple(), expected[:3], rtol=0., atol=1e-6)
