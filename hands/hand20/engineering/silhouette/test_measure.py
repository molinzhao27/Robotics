"""Known shapes in, known sizes out."""
import json
from pathlib import Path

import numpy as np
import pytest

import measure as m

HERE = Path(__file__).parent
R, LONG = 9., (45., 27., 25.)


def tube(a, b, x, rx, rz, n=180):
    """Closed elliptic tube along Y."""
    t = np.linspace(0, 2 * np.pi, n + 1)
    p, q = (np.c_[x + rx * np.cos(t), np.full(n + 1, y), rz * np.sin(t)] for y in (a, b))
    ends = [np.stack([np.tile([x, y, 0.], (n, 1)), c[:-1], c[1:]], 1) for y, c in ((a, p), (b, q))]
    return np.concatenate([np.stack([p[:-1], p[1:], q[1:]], 1),
                           np.stack([p[:-1], q[1:], q[:-1]], 1), *ends])


def hand(rx=R, pitch=24.):
    joints, fingers = {}, {}
    for i, f in enumerate(m.FINGERS):
        x = pitch * i
        joints[f] = np.array([[x, y, 0.] for y in (90, 90 + LONG[0], 90 + sum(LONG[:2]))])
        fingers[f] = tube(80, 90 + sum(LONG), x, rx, 8.)
    axes = {f: np.array([1., 0, 0]) for f in m.FINGERS}
    return m.Hand('tubes', joints, axes, fingers, tube(0, 81, 1.5 * pitch, 45., 15.))


def test_known_tubes():
    r = m.measure(hand())
    f = r['fingers']['middle']
    assert f['length'] == pytest.approx(sum(LONG), abs=.01)
    for w, d in f['band'].values():
        assert (w, d) == pytest.approx((18, 16), abs=.02)
    assert f['swell']['PIP'] == pytest.approx(0, abs=.01)
    assert r['palm']['breadth_mcp'] == pytest.approx(72 + 18, abs=.02)
    assert r['palm']['gaps']['ring-little']['PIP'] == pytest.approx(6, abs=.02)
    assert r['palm']['levels']['25'] == pytest.approx([90, 30], abs=.05)


def test_rotated_hand_measures_the_same_finger():
    h, a = hand(), np.radians(12)
    Q = np.array([[np.cos(a), np.sin(a), 0], [-np.sin(a), np.cos(a), 0], [0, 0, 1]])
    turned = m.Hand('t', {k: v @ Q.T for k, v in h.joints.items()}, {k: Q @ v for k, v in h.axes.items()},
                    {k: v @ Q.T for k, v in h.fingers.items()}, h.palm @ Q.T)
    assert m.finger(turned, 'index')['band'] == m.finger(h, 'index')['band']


@pytest.mark.parametrize('tier', ['slim', 'elegant'])
def test_targets_agree_with_themselves(tier):
    """Widths at their limits must still satisfy the slenderness and swell limits."""
    s = json.loads((HERE / 'targets.json').read_text())['tiers'][tier]
    length = {'index': 95.915, 'middle': 103.487, 'ring': 95.124, 'little': 75.197}
    for f, b in s['fingers_max'].items():
        w = {k: v[0] for k, v in b.items()}
        assert length[f] / np.mean([w[k] for k in m.BANDS if k != 'tip85']) >= s['slender_min'][f]
        for j, p, q in (('PIP', 'shaft1', 'shaft2'), ('DIP', 'shaft2', 'pad')):
            assert w[j] - (w[p] + w[q]) / 2 <= s['swell_max'][j] + 1e-9


def test_fat_hand_fails_and_says_where():
    s = json.loads((HERE / 'targets.json').read_text())['tiers']['slim']
    bad = {x['what']: x['over'] for x in m.compare(m.measure(hand(13.5, 27.)), s) if not x['ok']}
    assert bad['middle shaft1 W'] == pytest.approx(5.5, abs=.05)
    assert 'breadth at MCP axes' in bad
