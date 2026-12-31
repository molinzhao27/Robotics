"""Production R120 L8 CMC registration, rest, branch and motion checks."""
import numpy as np
import pytest

from slim import profile
from slim.reach import paths
from slim.wiring import rod, routes, shapes
from verification.cmc_equilibrium import audit, current, layout, solve as S

Q = 65.


@pytest.fixture(scope='module')
def bank():
    return current.bank()


def test_changed_profile_fails_registration(tmp_path):
    name = 'slim/architecture/profile.json'
    wrong = tmp_path / name
    wrong.parent.mkdir(parents=True)
    wrong.write_bytes((current.ROOT / name).read_bytes() + b'\n')
    with pytest.raises(ValueError, match='changed input slim/architecture/profile.json'):
        current.check_sources(tmp_path)


def test_every_registered_shape_is_settled_and_inside_both_planes(bank):
    angles, nodes = bank
    rows = audit.audit(angles, nodes)
    assert len(rows) == 11 and audit.verdict(rows, {}) == []
    for q, x in zip(angles, nodes, strict=True):
        row = current.station(q, x)
        assert not row['refused'], row
        assert row['residual'] <= 1e-6 and row['moved'] < .02
        for key in ('strict_excess_mm', 'g1_sample_excess_mm', 'settled_strict_excess_mm'):
            assert max(row[key]) == pytest.approx(-.17, abs=1e-9)
        assert row['lane_gap_mm'] > 0 and row['hard_gap_mm'] > 0
        assert row['radius_mm'] > 5.2


def test_control_unfinished_solve_is_refused(bank):
    """Five iterations after a 16 degree turn must not be sufficient."""
    _, nodes = bank
    q, r = Q - 16., routes.route(S.NAME)
    h = S.lengths() / 43
    x = rod.pin(routes.carry(nodes[-1], S.NAME, Q, q), routes.start_strip(r), routes.ends(S.NAME, q, r), h)
    x, info = rod.relax(x, h, S.OD, S.obstacles(q, planes=False), 5, S.TOL)
    assert info['residual'] > 100 * S.TOL
    [row] = audit.audit([q], [x])
    assert row['settled'] and not row['at_rest']
    assert any('not at rest' in v for v in audit.verdict([row], {}))


def test_settled_wire_against_wrong_reference_is_refused(bank):
    """A mismatched warm start is a control, not evidence of a second R120 branch."""
    angles, nodes = bank
    x = nodes[-1]
    [row] = audit.audit([Q], [x])
    assert row['at_rest'] and audit.verdict([row], {}) == []
    r = routes.route(S.NAME)
    wrong = routes.carry(nodes[0], S.NAME, float(angles[0]), Q)
    rod.pin(wrong, routes.start_strip(r), routes.ends(S.NAME, Q, r), S.lengths() / 43)
    assert current.pin_error(wrong, Q) < 1e-9
    far = audit.branch([Q], [x], {Q: wrong})
    assert far[Q] > .25 and any('another shape' in v for v in audit.verdict([row], far))


def test_optional_walls_do_not_support_this_span(bank):
    _, nodes = bank
    assert [type(w) for w in S.obstacles(Q)] == [rod.Can] * 4
    assert [type(w) for w in S.obstacles(Q, planes=True)] == [rod.Can] * 4 + [rod.Wall] * 2
    x = nodes[-1]
    assert S.zone(x, Q)['past_plane'] < 0
    held, info = S.settle(x, Q, planes=True)
    assert info['settled'] and S.distance(x, held) < audit.REST
    assert S.zone(held, Q)['past_plane'] < 0


def test_registered_commands_use_the_live_loom(bank):
    uses = current.commands()
    assert len(uses) == 13
    near = {n for names in uses.values() for n in names if n.startswith('pregrasp_') and '_near' in n}
    assert near == {f'pregrasp_{d}_near{f}' for d in ('index', 'middle', 'ring', 'little') for f in ('', '+fan')}
    for q in uses:
        row = current.station(q, S.released(q))
        assert not row['refused'], row
    table = paths.load_table()
    for move in table['paths']:
        for knot in move['waypoints']:
            pose = dict(zip(table['joints'], knot['q_deg'], strict=True))
            frame = profile.drive_frame(S.NAME, pose)
            world = shapes.world(pose, tails=False)['loom_thumb_mcp']
            local = (world - frame[:3, 3]) @ frame[:3, :3]
            np.testing.assert_allclose(local, S.released(pose[S.NAME]), rtol=0, atol=1e-10)


def test_blend_failing_rest_cannot_be_used_as_settled_data(bank):
    # These are interpolation probes. Each one must still trigger the same refusal.
    for q in (-11., -3., 5.):
        row = current.station(q, S.released(q))
        assert row['settled'] and row['moved'] >= audit.REST and not row['at_rest']
        assert any('not at rest' in reason for reason in row['refused'])


def test_trial_layouts_respect_the_other_clamps():
    assert layout.inside(layout.BASE)
    after = routes.route('thumb_mcp')                                # the next loom leaves the same motor back
    points = [p - (routes.CLAMP + routes.LAND) * t for p, t in routes.start_strip(after)]
    _, y, z = np.mean(points, axis=0)
    on_top = layout.replace(layout.BASE, y=float(y), z=float(z), enter=after.exit)
    assert layout.clamps(on_top)[1] == pytest.approx(-S.OD, abs=.01)
    assert not layout.inside(on_top)

