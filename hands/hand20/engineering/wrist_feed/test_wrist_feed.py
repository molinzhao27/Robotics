"""Fast checks of the stored study route. The slow hand cases are in check.py."""
import json

import numpy as np
import pytest

pytest.importorskip('cadquery')
from engineering.wrist_feed import check, route  # noqa: E402
from slim.wiring import rod  # noqa: E402

X, OLD = route.load(), route.production()
RESULTS = json.loads(check.OUT.read_text())


def worst(x):
    return float(route.ratio(min(check.arcs(x).min(), route.radius(x).min())))


def test_ends_and_plug_order_are_the_released_ones():
    assert np.allclose(X[:, 0], OLD[:, 0], atol=1e-3) and np.allclose(X[:, -1], OLD[:, -1], atol=1e-3)
    for a, b in ((0, 1), (-2, -1)):
        d = X[:, b] - X[:, a]
        assert np.allclose(d / np.linalg.norm(d, axis=1)[:, None], route.Y, atol=1e-3)


def test_bend_goal_holds_and_would_fail_the_released_route():
    assert worst(X) > 1.5 * route.GOAL
    assert worst(OLD) < route.GOAL
    # Largest jacket the contact accepts, so any thinner lead bends less for its size.
    assert route.OD == .63


def test_route_is_a_settled_shape_not_a_drawn_one():
    y, info = route.relax(X, route.lengths(X), route.walls(), 30)
    assert info['residual'] < .5 and np.abs(y - X).max() < .05


def test_wires_clear_each_other_and_the_printed_palm():
    from slim import electronics, palm
    parts = {p.name: p.shape for p in palm.build() if p.name in ('palm_frame', 'palm_guard')}
    assert rod.spacing(X) > route.OD
    tape, knot = check.lashing()
    assert tape.isValid()
    for q in (0, 3, 8, 11, 16, 19):                 # outer wires of the low rows and of J3
        w = electronics.wire(X[q])
        assert w.isValid()
        assert min(w.distance(s) for s in parts.values()) > .30, q
        assert w.distance(knot) > 1.
    assert min(tape.distance(s) for s in parts.values()) > .10
    assert knot.distance(parts['palm_frame']) > .5


def test_layers_match_the_threading_order():
    """D6 threads J1, J5, J2, J4 and then J3, so a later row may only cross on top."""
    order = [1, 5, 2, 4, 3]
    found = check.layers(X)
    assert found and all(order.index(up) > order.index(low) for up, low in found)


def test_saved_results_describe_this_route():
    s = check.summary(X)
    assert RESULTS['cad']['study'] == s
    exports = RESULTS['cad']['exports']
    assert exports['core']['parts'] == 412 and len(exports) == 4
    assert all(e['overlaps'] == [] for e in exports.values())
    assert all(c['meets_goal'] for c in RESULTS['hand'].values())
    # The study keeps its failures. They set the two rules in the README.
    assert not all(c['meets_goal'] for c in RESULTS['limits'].values())
