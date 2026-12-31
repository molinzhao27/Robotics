"""Slim wires: stored solution, joint travel, clearances and CAD records."""
import json

import numpy as np
import pytest

from slim.profile import CONFIG, POSES
from slim.wiring import check, feeds, rod, routes, shapes
from slim.wiring.simulate import SUMMARY, solver_meta, sources, stamp

R = routes.OD / 2
TAP_R = 7.80


def test_stored_wires_match_current_frames_and_layout():
    summary = json.loads(SUMMARY.read_text())
    assert summary['stamp'] == stamp() == str(np.load(shapes.SHAPES)['stamp'])
    assert summary['sources'] == sources()
    assert summary['solver'] == solver_meta()
    assert summary['solver']['obstacle_mode'] == 'free'
    assert summary['solver']['include_outer_x'] is False
    assert summary['solver']['iters'] == 4000
    assert summary['solver']['tol'] == pytest.approx(1e-6)
    assert summary['solver']['moving_dtype'] == 'f8'
    assert set(summary['crossings']) == set(routes.CROSSINGS) and len(routes.CROSSINGS) == 15
    pip_routes = {d: routes.route(f'{d}_pip') for d in ('index', 'middle', 'ring', 'little')}
    assert len(set(pip_routes.values())) == 4 and all(r != routes.LAYOUT['pip'] for r in pip_routes.values())


def test_no_fake_outer_x_or_brace_walls_in_default_obstacles():
    assert routes.OBSTACLE_MODE == 'free'
    assert routes.INCLUDE_OUTER_X is False
    assert routes.INCLUDE_BRACE_BOX is False
    for name in routes.CROSSINGS:
        obs = routes.obstacles(name, 0.0)
        assert not any(isinstance(o, rod.Box) for o in obs), f'synthetic brace box active on {name}'
        for o in obs:
            if isinstance(o, rod.Wall):
                assert np.allclose(o.normal, (-1.0, 0.0, 0.0)), f'unexpected wall {o.normal} on {name}'
                assert o.offset == pytest.approx(-routes.BONE_X)


def test_stored_arrays_are_unrounded_float64_and_converged():
    raw = np.load(shapes.SHAPES)
    summary = json.loads(SUMMARY.read_text())
    for name in routes.CROSSINGS:
        assert raw[f'{name}.angles'].dtype == np.float64
        assert raw[f'{name}.nodes'].dtype == np.float64
        info = summary['crossings'][name]
        assert info['residual'] <= routes.DEFAULT_TOL, f'{name} residual {info["residual"]}'
        assert info['length_error'] < 1e-4, f'{name} length_error {info["length_error"]}'
        assert info['wire_gap'] > -1e-3, f'{name} wire_gap {info["wire_gap"]}'
        assert info['obstacle_gap'] > -1e-3, f'{name} obstacle_gap {info["obstacle_gap"]}'


def test_stale_shapes_and_provenance_fail_closed(monkeypatch):
    base_stamp = stamp()
    for attr, val in (('INCLUDE_OUTER_X', True), ('INCLUDE_BRACE_BOX', True), ('BONE_X', routes.BONE_X - 0.1)):
        monkeypatch.setattr(routes, attr, val)
        assert stamp() != base_stamp, f'{attr} not coupled to stamp()'
        monkeypatch.undo()
    monkeypatch.setattr(routes, 'INCLUDE_OUTER_X', True)
    assert stamp() != base_stamp
    shapes._data.cache_clear()
    try:
        with pytest.raises(RuntimeError, match='stale'):
            shapes._data()
    finally:
        monkeypatch.undo()
        shapes._data.cache_clear()
    # Convergence guard fails closed when residual exceeds max_residual.
    with pytest.raises(RuntimeError, match='failed convergence'):
        routes.solve('index_spread', nodes=28, step=30.0, iters=1, tol=1e-6, max_residual=1e-12)


def test_solver_reproduces_a_circular_arc():
    # Ends and length of a quarter circle, radius 10. Equal curvature is optimal.
    n = 40
    a = np.linspace(0, np.pi / 2, n)
    arc = np.stack((0 * a, 10 * np.sin(a), 10 * np.cos(a)), 1)
    step = np.linalg.norm(arc[1] - arc[0])
    # A tiny out-of-plane and in-plane bump must relax away.
    x = arc[None].copy()
    x[0, 2:-2] += .3 * np.sin(np.linspace(0, np.pi, n - 4))[:, None] * [1, .5, .5]
    y, info = rod.relax(x, np.array([step]), .1)
    assert info['residual'] < 1e-3
    assert abs(y[0] - arc).max() < .01
    assert 1 / np.linalg.norm(rod.curvature(y), axis=2) == pytest.approx(np.full((1, n - 2), 10), rel=.01)


def test_wire_gradient_matches_finite_difference():
    rng = np.random.default_rng(0)
    x = np.cumsum(np.full((1, 2, 9, 3), [.02, .7, .05]), axis=2) + rng.normal(size=(1, 2, 9, 3)) * .03
    x[0, 1, :, 2] += .45                                # inside the 0.63 contact distance
    walls = [rod.Wall((0, 0, 1), .2), rod.Can(np.eye(4), -1, 1, 3.)]
    h = np.full((1, 2), .7)
    _, g, _ = rod._assemble(x, h, routes.OD, walls)
    probe = np.zeros_like(x)
    probe[0, 1, 4, 1] = 1e-6
    up, down = (rod._assemble(x + s * probe, h, routes.OD, walls)[0][0] for s in (1, -1))
    assert g.reshape(2, 5, 3)[1, 2, 1] == pytest.approx((up - down) / 2e-6, rel=1e-3)


@pytest.mark.parametrize('name', routes.CROSSINGS)
def test_stored_shapes_over_travel(name):
    first, _ = routes.following(name)
    r, data = routes.route(name), shapes._data()
    angles, X = data[f'{name}.angles'], data[f'{name}.nodes']
    assert angles[0] == pytest.approx(first.limits[0]) and angles[-1] == pytest.approx(first.limits[1])
    assert np.diff(angles).max() < 8.1
    length = np.linalg.norm(np.diff(X, axis=2), axis=3).sum(2)
    assert np.ptp(length, axis=0).max() < .02           # wires do not stretch
    for q, x in zip(angles, X):
        for (p, t), a in zip(routes.start_strip(r), x):
            assert np.allclose(a[0], p, atol=1e-3)
        for (p, t), a in zip(routes.ends(name, q, r), x):
            assert np.allclose(a[-1], p, atol=2e-3)
        assert rod.spacing(x) > routes.OD - .01         # touching at most
        for wall in routes.obstacles(name, q):
            assert wall.gap(x[:, 2:-2].reshape(-1, 3))[0].min() > R - .01
    radius = 1 / np.linalg.norm(np.stack([rod.curvature(x) for x in X]), axis=3).max()
    # Kinematic fit floor only (not a dynamic flex-life approval); never loosen.
    floor = {'thumb_opposition': 5.3, 'thumb_cmc': 5.2}.get(name, 6.9)
    assert radius > floor, f'{name} min_radius={radius:.4f} mm <= floor {floor:.2f} mm'


@pytest.mark.parametrize('name', ['little_pip', 'thumb_opposition'])
def test_interpolated_pose_keeps_length_and_gap(name):
    lo, hi = routes.following(name)[0].limits
    want = np.linalg.norm(np.diff(shapes._data()[f'{name}.nodes'][0], axis=1), axis=2).sum(1)
    for q in np.linspace(lo, hi, 23):
        x = shapes.crossing(name, q)
        assert np.linalg.norm(np.diff(x, axis=1), axis=2).sum(1) == pytest.approx(want, abs=.15)   # 8 degree blend
        assert rod.spacing(x) > routes.OD - .03
    with pytest.raises(ValueError):
        shapes.crossing(name, hi + 1)


def test_wires_stay_inside_the_rear_zone():
    """Design-target check against OUTER_X (-10.85 mm), independent of solver walls.

    In free-wire mode without fake OUTER_X walls, any protrusion past OUTER_X is
    reported explicitly and fails closed rather than being suppressed or loosened.
    """
    I = CONFIG['interface']
    assert routes.OUTER_X == pytest.approx(I['rear_keepout_x'][0] + I['tail']['running_gap'])
    protrusions = []
    for name in routes.CROSSINGS:
        worst = (float('inf'), None, float('inf'), float('inf'))
        for q in shapes._data()[f'{name}.angles']:
            x = shapes.crossing(name, float(np.clip(q, *routes.following(name)[0].limits)))
            gp = float(x[..., 0].min() - R - routes.OUTER_X)
            T = routes._relative(name, float(q))
            gc = float(((x - T[:3, 3]) @ T[:3, 0]).min() - R - routes.OUTER_X)
            m = min(gp, gc)
            if m < worst[0]:
                worst = (m, float(q), gp, gc)
        if worst[0] <= -0.01:
            protrusions.append(
                f'{name}: {worst[0]:+.4f} mm (parent={worst[2]:+.4f}, child={worst[3]:+.4f} @ {worst[1]:.1f} deg)'
            )
    assert not protrusions, (
        f'{len(protrusions)}/{len(routes.CROSSINGS)} crossings protrude past OUTER_X={routes.OUTER_X:.2f} mm:\n  '
        + '\n  '.join(protrusions)
    )


def test_tap_strips_stay_inside_motor_back_radius():
    """All tap clamp/solder strips must remain inside the motor-back TAP_R=7.80 mm circle."""
    worst_r, worst_tag = 0.0, ''
    for name in routes.CROSSINGS:
        r = routes.route(name)
        for end_name, box in (('out', routes.out_strip(r)), ('in', routes.in_strip(r))):
            rmax = float(np.linalg.norm(routes.corners(box), axis=1).max())
            if rmax > worst_r:
                worst_r, worst_tag = rmax, f'{name}:{end_name}'
            assert rmax <= TAP_R, f'{name}:{end_name} corner R={rmax:.3f} mm > TAP_R={TAP_R:.2f} mm'
    assert TAP_R - worst_r >= 0.15, f'worst tap margin {TAP_R - worst_r:.3f} mm ({worst_tag}) < 0.15 mm'


def test_tap_rows_share_a_motor_back_without_overlap():
    for digit in feeds.PORTS:
        chain = [j.name for j in routes.CHAIN[digit]]
        rows = [(feeds.base_box(digit), routes.out_strip(routes.route(chain[0])))]
        rows += [(routes.in_strip(routes.route(a)), routes.out_strip(routes.route(b)))
                 for a, b in zip(chain, chain[1:3])]
        assert min(routes.box_gap(*r) for r in rows) > .3


def test_polyline_gap_distinguishes_segment_interior_from_samples():
    a = np.array([[[-.14975, 0, 0], [.44925, 0, 0]]])
    b = np.array([[[0, -.14975, .64], [0, .44925, .64]]])
    assert check.polyline_gap(a, b) == pytest.approx(.01, abs=1e-12)
    assert check.lines_gap(a, b) > .04  # historical sampling misses the segment interior
    assert check.polyline_gap(b, a) == pytest.approx(.01, abs=1e-12)
    assert check.polyline_gap(a[:, ::-1], b) == pytest.approx(.01, abs=1e-12)


@pytest.mark.parametrize('a,b,want', [
    ([[0, 0, 0], [1, 0, 0]], [[.5, 1, 0], [2, 1, 0]], .37),
    ([[0, 0, 0], [0, 0, 0]], [[1, 0, 0], [2, 0, 0]], .37),
    ([[0, 0, 0], [1, 0, 0]], [[2, 0, 0], [2, 2, 0]], .37),
])
def test_polyline_gap_parallel_degenerate_and_endpoint(a,b,want):
    assert check.polyline_gap(np.array([a]), np.array([b])) == pytest.approx(want, abs=1e-12)


def test_polyline_gap_keeps_strands_separate():
    a = np.array([[[0, 0, 0], [0, 1, 0]], [[10, 0, 0], [10, 1, 0]]])
    b = np.array([[[5, 0, 0], [5, 1, 0]]])
    assert check.polyline_gap(a, b) == pytest.approx(4.37, abs=1e-12)


@pytest.mark.parametrize('digit', feeds.PORTS)
def test_bundles_of_one_digit_stay_apart(digit):
    assert min(v[0] for v in check.digit_gaps(digit, steps=5).values()) > .35


@pytest.mark.parametrize('pose', list(POSES))
def test_bundles_of_different_digits_stay_apart(pose):
    assert check.cross_digit(pose)[0] > .15


def test_loads_reach_and_hook_poses_stay_apart():
    from slim.loads import statics
    for name in ('reach', 'hook'):
        assert check.cross_digit(statics.POSES[name])[0] > .15


def test_board_matches_the_palm():
    palm = pytest.importorskip('slim.palm')
    from slim import electronics as e
    assert set(e.BOARD_XY) == set(palm.BOARD_XY) and e.BOARD_Z == palm.BOARD_Z
