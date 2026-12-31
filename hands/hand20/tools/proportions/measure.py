"""Numbers for one registered hand. Width is along the hinge axis, depth is palm to back, both in mm."""
from __future__ import annotations

import json
from pathlib import Path

import numpy as np

from .hand import DIGITS, FINGERS, Digit, Hand
from .sections import Cuts, stations

ROOT = Path(__file__).resolve().parents[2]
TARGETS = ROOT / 'engineering/silhouette/targets.json'
WINDOW = (.35, .65)             # share of the last bone that the fingertip pad target covers
LIP_FROM = 7.                   # mm past the last joint where the approved fingertip line starts to apply


def pad_targets(tier='slim'):
    t = json.loads(TARGETS.read_text())['tiers'][tier]['fingers_max']
    return {f: tuple(t[f]['pad']) for f in FINGERS}


def approved(digit, s=None):
    """Approved fingertip line: distance past the last joint, dorsal, palmar and half width."""
    from contour.tip import curves
    L = curves.DIGIT_L3[digit]
    s = np.linspace(0, L, 400) if s is None else np.asarray(s, float)
    return np.column_stack([s, *curves.pure_panel_a_outer_station(digit, s)])


def taut(s, r):
    """Smallest outline without a hollow that still clears r: what a stretched knit does on its own."""
    hull = []
    for p in zip(s, r):
        while len(hull) > 1 and (hull[-1][0] - hull[-2][0]) * (p[1] - hull[-2][1]) >= (hull[-1][1] - hull[-2][1]) * (p[0] - hull[-2][0]):
            hull.pop()
        hull.append(p)
    return np.interp(s, *np.array(hull).T)


def off_line(P, line):
    """Signed distance of points to a polyline, positive to its left."""
    a, d = line[:-1], np.diff(line, axis=0)
    t = np.clip(((P[:, None] - a) * d).sum(2) / (d ** 2).sum(1), 0, 1)
    v = P[:, None] - a - t[..., None] * d
    k = np.hypot(v[..., 0], v[..., 1])
    i = k.argmin(1)
    n = np.arange(len(P))
    side = d[i, 0] * v[n, i, 1] - d[i, 1] * v[n, i, 0]
    return k[n, i] * np.sign(side)


def _r(v, n=2):
    return None if v is None else round(float(v), n)


def digit(hand: Hand, d: str) -> dict:
    g, c = hand.rig[d], Cuts(hand, d)
    base = g.lengths[:2].sum()
    P = c.profile()
    out = {'bones': g.lengths.round(2).tolist(), 'surface_end_from_first_joint': _r(c.end()), 'stations': {}}
    for k, s in stations(g).items():
        r = c.at(s)
        out['stations'][k] = None if r is None else {
            'at': _r(s), 'width': None if r.joined else _r(r.width), 'depth': None if r.joined else _r(r.depth),
            'left': _r(r.left), 'right': _r(r.right), 'top': _r(r.top), 'bottom': _r(r.bottom), 'joined': r.joined}
    out['profile'] = P.round(3).tolist()
    free = P[P[:, 5] == 0]
    a, b = (base + w * g.lengths[2] for w in WINDOW)
    cuts = [(s, c.at(s)) for s in np.linspace(a, b, 25)]
    w = np.array([(s, r.left, r.right, r.top, r.bottom) for s, r in cuts if r])
    W, D = w[:, 1] + w[:, 2], w[:, 3] + w[:, 4]
    out['pad'] = {'widest': _r(W.max()), 'widest_at_share': _r((w[W.argmax(), 0] - base) / g.lengths[2]),
                  'narrowest': _r(W.min()), 'deepest': _r(D.max())}
    # First place past the last joint from which the finger stays inside the target.
    if d in FINGERS:
        cap = pad_targets()[d][0]
        t = free[free[:, 0] >= base]
        wide = t[(t[:, 1] + t[:, 2]) > cap, 0]
        out['pad'] |= {'target': cap, 'over': _r(W.max() - cap),
                       'meets_target_from_share': _r(((wide.max() if len(wide) else base) - base) / g.lengths[2])}
    out |= limits(hand, d, (a, b), W.max())
    if hand.covered and d in FINGERS:
        skin = Cuts(hand, d, hand.cover).profile(base)
        out['cover_profile'] = skin.round(3).tolist()
        k = skin[(skin[:, 0] >= a) & (skin[:, 0] <= b)]
        out['pad']['cover_only'] = _r((k[:, 1] + k[:, 2]).max())            # differs where a motor stands wider than the cap
        out['lip'] = lip(skin[skin[:, 0] >= base + LIP_FROM], base, d)
    n = nail(hand, d)
    if n:
        r = c.at(n['middle'])
        out['nail'] = {k: _r(v) for k, v in n.items()} | {'finger_width_there': _r(r.width), 'share_of_finger': _r(n['width'] / r.width)}
    return out


def limits(hand, d, window, widest) -> dict:
    """What the hard parts alone need across the pad window, before any skin.

    Sideways reach only. A round skin also has to clear corners, so the real minimum can be larger, never smaller.
    """
    h, g = Cuts(hand, d, ~hand.cover), hand.rig[d]
    base = g.lengths[:2].sum()
    P = h.profile(base, .25)
    if not len(P):
        return {}
    s = P[:, 0]
    T = taut(s, P[:, 1]) + taut(s, P[:, 2])
    m = (s >= window[0]) & (s <= window[1])
    out = {'widest_cut': _r((P[m, 1] + P[m, 2]).max()), 'taut_outline': _r(T[m].max())}
    wall = _wall(hand, d, window) if hand.covered else None
    if wall is not None:
        out |= {'side_wall': wall, 'least_with_wall': _r(T[m].max() + 2 * wall),
                'room_left_in_cover': _r(widest - T[m].max() - 2 * wall)}
        if d in FINGERS:
            big = s[T + 2 * wall > pad_targets()[d][0]]
            out['target_possible_from_share'] = _r(((big.max() if len(big) else base) - base) / g.lengths[2])
    return {'hard': out}


def _wall(hand, d, window):
    """Median side wall of a continuous skin, from the outer loop to the next one inside it. None if it has gaps."""
    c, got = Cuts(hand, d, hand.cover & (hand.nail < 0)), []
    for s in np.linspace(*window, 9):
        B = c.loops(s)
        B = B[(B[:, 0] < -3) & (B[:, 1] > 3) & (B[:, 1] - B[:, 0] < 32) & (B[:, 2] < 0) & (B[:, 3] > 0)]
        if len(B) < 2:
            return None
        B = B[np.argsort(B[:, 0] - B[:, 1])]
        got += [B[1, 0] - B[0, 0], B[0, 1] - B[1, 1]]
    return _r(np.median(got))


def lip(P, base, d) -> dict:
    """Side line of the fingertip against the approved curve. Positive is outside it."""
    m = P[:, 5] == 0
    s, A = P[m, 0] - base, approved(d)
    top = off_line(np.column_stack([s, P[m, 3]]), A[:, [0, 1]])
    low = -off_line(np.column_stack([s, -P[m, 4]]), A[:, [0, 2]])
    w = (P[m, 1] + P[m, 2]) - 2 * np.interp(s, A[:, 0], A[:, 3])
    f = lambda v: {'mean': _r(v.mean()), 'most': _r(v[np.abs(v).argmax()])}
    return {'from': _r(s.min()), 'palm_side': f(low), 'nail_side': f(top), 'width': f(w[s < A[-1, 0] - 2])}


def nail(hand, d):
    t = hand.tri[hand.nail == DIGITS.index(d)]
    if not len(t):
        return None
    g = hand.rig[d]
    q = t.reshape(-1, 3) - g.points[0]
    x, s = q @ g.a, q @ g.u
    return {'width': np.ptp(x), 'length': np.ptp(s), 'middle': (s.max() + s.min()) / 2}


def across(hand, y):
    """Whole-hand cut square to the wrist line at height y, the loop around the middle ray only."""
    t = hand.tri[(hand.tri[:, :, 1].min(1) < y) & (hand.tri[:, :, 1].max(1) > y)]
    if not len(t):
        return None
    line = np.array([[0., 0, 0], [0, 1, 0], [0, 2, 0], [0, 3, 0]])
    one = Hand('cut', hand.family, {'middle': Digit(line, np.array([1., 0, 0]), np.array([0, 0, 1.]))}, t,
               np.zeros(len(t), bool), np.full(len(t), -1))
    c = Cuts(one, 'middle', reach=80., span=(-400, 400))
    B = c.loops(y)
    B = B[(B[:, 1] > -60) & (B[:, 0] < 60)]
    return {'width': _r(B[:, 1].max() - B[:, 0].min()), 'depth': _r(B[:, 3].max() - B[:, 2].min()),
            'x': [_r(B[:, 0].min()), _r(B[:, 1].max())]}


def measure(hand: Hand) -> dict:
    y = hand.tri[:, :, 1]
    r = {'name': hand.name, 'family': hand.family, 'covered': hand.covered, 'source': hand.source, 'registration': hand.fit,
         'digits': {d: digit(hand, d) for d in DIGITS},
         'length': {'wrist_to_middle_tip': _r(Cuts(hand, 'middle').end() * hand.rig['middle'].u[1] + hand.rig['middle'].points[0, 1]),
                    'beyond_wrist': _r(max(0., -y.min()))},
         'wrist_cut': across(hand, 0.),
         'knuckle_cut': across(hand, float(np.mean([hand.rig[f].points[0, 1] for f in ('index', 'little')])))}
    m = [hand.rig[f].points[0, 0] for f in ('index', 'little')]
    r['knuckle_centres'] = _r(m[1] - m[0])
    return r
