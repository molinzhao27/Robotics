"""Run with python -m pytest tests/test_skeleton.py from the HAND20 directory."""
import numpy as np
import pytest

from handcad.skeleton import (
    CONFIG, DIGITS, FINGERS, JOINTS, LINKS, POSES, coupled_warnings, delta, drive_frame, drive_gaps,
    drive_stack, frames, joints, landmarks, lengths, motion_warnings, pose, sweep, tips,
)


def test_topology_and_motor_centres():
    assert len(set(JOINTS)) == 20
    assert LINKS == ('palm', *JOINTS)
    assert all(q == 0 for q in pose().values())
    F = frames()
    seen = {'palm'}
    for i, j in enumerate(joints()):
        assert j.name == j.child == JOINTS[i]
        assert j.digit == DIGITS[i // 4]
        assert j.parent == ('palm' if i % 4 == 0 else JOINTS[i - 1])
        assert j.parent in seen and j.child not in seen
        seen.add(j.child)
        np.testing.assert_allclose(F[j.parent] @ j.origin, F[j.child], atol=1e-10)
        np.testing.assert_allclose(drive_frame(j.name)[:3, 3], F[j.child][:3, 3], atol=1e-10)
    for d in FINGERS:
        np.testing.assert_allclose(F[d + '_mcp'][:3, 3], CONFIG['digits'][d]['mcp'])
    np.testing.assert_allclose(F['thumb_opposition'][:3, 3], [-34, 21, -6])
    np.testing.assert_allclose(F['thumb_cmc'][:3, 3], [-49.42690263, 39.38506663, -29])


@pytest.mark.parametrize('name', tuple(POSES))
def test_rigid_link_frames_and_drive_axis(name):
    q = pose(name, check_limits=True)
    F, D = frames(q), delta(q)
    N = frames()
    for link in LINKS:
        np.testing.assert_allclose(D[link] @ N[link], F[link], atol=1e-10)
        R = F[link][:3, :3]
        np.testing.assert_allclose(R.T @ R, np.eye(3), atol=1e-10)
        assert np.linalg.det(R) == pytest.approx(1)
    for j in joints():
        fixed = drive_frame(j.name, q)
        np.testing.assert_allclose(fixed, D[j.parent] @ drive_frame(j.name), atol=1e-10)
        axis = F[j.child][:3, :3] @ j.axis
        sign = 1 if j.name == 'thumb_opposition' else -1
        np.testing.assert_allclose(axis, sign * fixed[:3, 0], atol=1e-10)
        rotor = D[j.child] @ drive_frame(j.name)
        a = np.deg2rad(sign * q[j.name])
        c, s = np.cos(a), np.sin(a)
        rx = [[1, 0, 0, 0], [0, c, -s, 0], [0, s, c, 0], [0, 0, 0, 1]]
        np.testing.assert_allclose(rotor, fixed @ rx, atol=1e-10)
    for d, points in landmarks(name).items():
        np.testing.assert_allclose(np.linalg.norm(np.diff(points[1:], axis=0), axis=1),
                                   lengths(d), atol=1e-10)


def test_each_coordinate_moves_its_own_subtree_only():
    N = frames()
    for i, key in enumerate(JOINTS):
        q = {key: 5.}
        F = frames(q)
        changed = {k for k in LINKS if not np.allclose(F[k], N[k])}
        assert changed == set(JOINTS[i:4*(i//4+1)])
        np.testing.assert_allclose(drive_frame(key, q), drive_frame(key), atol=1e-10)
        assert np.linalg.norm(tips(q)[DIGITS[i//4]] - tips()[DIGITS[i//4]]) > 1
    assert tips({'index_spread': 1})['index'][0] > tips()['index'][0]
    assert tips({'index_mcp': 1})['index'][2] < tips()['index'][2]
    assert tips({'thumb_opposition': 30})['thumb'][0] > tips()['thumb'][0]


def test_fingertip_reference_and_grasp_targets():
    assert tips()['middle'][1] == pytest.approx(198.247)
    for name in ('spread', 'rest'):
        for digit, actual in tips(name).items():
            err = actual - CONFIG['reference'][name + '_tips'][digit]
            assert np.linalg.norm(err) < (2.8 if name == 'spread' else 6.7)
            if name == 'rest':
                assert np.linalg.norm(err[1:]) < .6
    pinch = tips('pinch')
    assert 3.5 < np.linalg.norm(pinch['index'] - pinch['thumb']) < 4.5
    fist = landmarks('fist')
    assert fist['thumb'][-1, 0] > fist['middle'][-1, 0]
    assert fist['thumb'][-1, 2] < min(fist[d][:, 2].min() for d in FINGERS) - 15


def test_personal_straight_reach_and_coupled_warning():
    baseline = CONFIG['reference']['straight_tips']
    errors = [np.linalg.norm(x - baseline[d]) for d, x in tips('personal').items()]
    np.testing.assert_allclose(errors, [.693, .313, .849, 1.741, .002], atol=.00051)
    assert pose('neutral') != pose('personal')
    assert motion_warnings('personal') == (
        'ring_spread and little_spread converge by 0.652 degrees',)
    for start in ('neutral', 'rest'):
        gaps = [min(drive_gaps(q).values()) for q in sweep(start, 'personal', 31)]
        assert min(gaps) == pytest.approx(.64716173, abs=1e-6)


def test_motor_sweep_sampled_separating_axes():
    # Includes the full 16 mm ear square, provisional tail space and screw heads.
    # Excludes seats, beams, moving cable loops and covers.
    paths = [('neutral', p) for p in ('spread', 'rest', 'pinch', 'fist')]
    paths.extend([('rest', 'pinch'), ('rest', 'fist'), ('pinch', 'fist')])
    for start, end in paths:
        samples = list(sweep(start, end, steps=31))
        assert samples[0] == pose(start) and samples[-1] == pose(end)
        for i, q in enumerate(samples):
            gaps = drive_gaps(q)
            assert len(gaps) == 190
            assert min(gaps.values()) > .95, (start, end, i, min(gaps.values()))
            assert not motion_warnings(q)
    # Simultaneous inward spread can collide even inside the per-axis limits.
    bad = pose({'index_spread': 12, 'middle_spread': -12}, check_limits=True)
    assert min(drive_gaps(bad).values()) <= 0
    warnings = motion_warnings(bad)
    assert any('index_spread' in w and 'middle_spread' in w for w in warnings)
    assert any('box' in w for w in warnings)
    assert motion_warnings({'index_spread': 0.5})
    assert not motion_warnings({'index_spread': -0.5})
    assert drive_gaps()[('index_mcp', 'middle_mcp')] == pytest.approx(1.05)


def test_flat_tail_and_screw_head_reservation():
    tail = CONFIG['interface']['flat_tail']
    assert drive_stack() == (-12.7, 13.25)
    stack = drive_stack(tail_depth=tail['shoe_depth'] + tail['thickness'],
                        head_height=tail['nominal_head_height'])
    assert stack == pytest.approx((-11.55, 13.15))
    loop = drive_stack(tail_depth=tail['nominal_loop_projection'],
                       head_height=tail['nominal_head_height'])
    assert loop == pytest.approx((-12.05, 13.15))
    for value in (-1, float('nan'), float('inf')):
        with pytest.raises(ValueError):
            drive_stack(tail_depth=value)


def test_invalid_inputs_and_pose_copy():
    p = pose('rest')
    p['index_spread'] = 35
    assert pose('rest')['index_spread'] != 35
    with pytest.raises(ValueError):
        pose(p, check_limits=True)
    with pytest.raises(KeyError):
        pose({'index_abduction': 1})
    with pytest.raises(ValueError):
        pose({'thumb_ip': float('nan')})
    with pytest.raises(ValueError):
        list(sweep('rest', 'pinch', 1))


def test_baseline_coupled_collision_guards_and_diagnostics():
    for name in POSES:
        assert not coupled_warnings(name)
        assert pose(name, check_limits=True) == POSES[name]

    # Little finger: MCP + PIP <= 180 deg.
    for safe in ({'little_mcp': 70, 'little_pip': 110}, {'little_mcp': 90, 'little_pip': 90},
                 {'little_mcp': 95, 'little_pip': 85, 'little_dip': 80}):
        assert not coupled_warnings(safe)
        pose(safe, check_limits=True)
    for bad in ({'little_mcp': 95, 'little_pip': 110, 'little_dip': 80},
                {'little_mcp': 90, 'little_pip': 90.1}):
        with pytest.raises(ValueError, match='little_mcp \\+ little_pip'):
            pose(bad, check_limits=True)
        assert len(coupled_warnings(bad)) == 1
        assert any('little_mcp + little_pip' in w for w in motion_warnings(bad))
        # Raw diagnostic transforms and explicit check_coupled=False remain available.
        assert pose(bad)['little_pip'] == bad['little_pip']
        assert pose(bad, check_limits=True, check_coupled=False)['little_mcp'] == bad['little_mcp']
        assert 'little_dip' in frames(bad) and 'little_dip' in delta(bad)

    # Thumb: CMC >= 0 deg whenever opposition > 15 deg.
    for safe in ({'thumb_opposition': 15, 'thumb_cmc': -15},
                 {'thumb_opposition': 0, 'thumb_cmc': -15},
                 {'thumb_opposition': 15.1, 'thumb_cmc': 0},
                 {'thumb_opposition': 85, 'thumb_cmc': 0}):
        assert not coupled_warnings(safe)
        pose(safe, check_limits=True)
    for bad in ({'thumb_opposition': 15.1, 'thumb_cmc': -0.1},
                {'thumb_opposition': 30, 'thumb_cmc': -15},
                {'thumb_opposition': 85, 'thumb_cmc': -5, 'thumb_mcp': 75, 'thumb_ip': 80}):
        with pytest.raises(ValueError, match='thumb_cmc'):
            pose(bad, check_limits=True)
        assert len(coupled_warnings(bad)) == 1
        assert any('thumb_cmc' in w for w in motion_warnings(bad))
        assert pose(bad)['thumb_cmc'] == bad['thumb_cmc']
        assert pose(bad, check_limits=True, check_coupled=False)['thumb_opposition'] == bad['thumb_opposition']
        assert 'thumb_ip' in frames(bad) and 'thumb_ip' in delta(bad)

    # Existing wire convergence rule stays active alongside coupled diagnostics.
    both = {'index_spread': 0.5, 'little_mcp': 95, 'little_pip': 110}
    warnings = motion_warnings(both)
    assert any('index_spread and middle_spread converge' in w for w in warnings)
    assert any('little_mcp + little_pip' in w for w in warnings)

    # Non-convex thumb sweep crossing opposition > 15 with CMC < 0 is rejected.
    with pytest.raises(ValueError, match='thumb_cmc'):
        list(sweep({'thumb_opposition': 0, 'thumb_cmc': -15},
                   {'thumb_opposition': 30, 'thumb_cmc': 5}, steps=11))
    # Two-stage path through (15, 0) stays valid.
    assert len(list(sweep({'thumb_opposition': 0, 'thumb_cmc': -15},
                          {'thumb_opposition': 15, 'thumb_cmc': 0}, steps=5))) == 5
    assert len(list(sweep({'thumb_opposition': 15, 'thumb_cmc': 0},
                          {'thumb_opposition': 30, 'thumb_cmc': 5}, steps=5))) == 5


def test_cadquery_world_geometry_and_metadata():
    import cadquery as cq
    from handcad.core import Part, place

    local = cq.Workplane('XY').box(2, 3, 4).translate((0, 7, 0))
    for j in joints():
        world = place(local, frames()[j.name])
        part = Part('fixture_' + j.name, j.name, world, 'aluminium', 'machine',
                    '#112233', 'transmission', {'joint': j.name})
        moved = part.posed('fist')
        assert moved.shape.isValid() and moved.shape.Volume() == pytest.approx(24)
        target = (frames('fist')[j.name] @ [0, 7, 0, 1])[:3]
        np.testing.assert_allclose(moved.shape.Center().toTuple(), target, atol=1e-8)
    many = cq.Workplane('XY').pushPoints([(0, 0), (2, 0)]).circle(.3).extrude(2, combine=False)
    assert len(place(many, np.eye(4)).Solids()) == 2
    with pytest.raises(ValueError):
        place(local, np.diag([1, 1, -1, 1]))
    with pytest.raises(ValueError):
        Part('wrong', 'wrist', local, 'metal', 'buy', '#123456', 'drive')


def test_tip_proximity_does_not_imply_opposing_flat_pads():
    import cadquery as cq
    from handcad.core import face_approach, place

    # Outward -Z face of an illustrative pad in the distal link frame.
    # Substitute the actual neutral exterior faces when each skin is built.
    def pad(digit):
        block = cq.Workplane().box(8, 6, 1).translate((0, lengths(digit)[2] - 6, -6))
        return place(block.faces('<Z').val(), frames()[digit + ('_ip' if digit == 'thumb' else '_dip')])

    index, thumb = pad('index'), pad('thumb')
    result = face_approach(index, 'index_dip', thumb, 'thumb_ip', 'pinch')
    assert result['angle_deg'] == pytest.approx(79.144205, abs=1e-5)
    assert result['on_boundary'] and result['distance_mm'] > 4.
    # Analytic facing flats give opposite normals and a positive gap both ways.
    top = cq.Workplane().box(2, 2, 2).faces('>Z').val()
    bottom = cq.Workplane().box(2, 2, 2).translate((0, 0, 3)).faces('<Z').val()
    check = face_approach(top, 'palm', bottom, 'palm')
    assert check['distance_mm'] == pytest.approx(1)
    assert check['angle_deg'] == pytest.approx(180)
    assert check['facing_mm'] == pytest.approx([1., 1.])
