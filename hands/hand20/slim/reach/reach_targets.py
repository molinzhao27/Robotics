"""Named endpoints, personal fan variants and solved pad contacts."""
from __future__ import annotations

import json
from pathlib import Path

import numpy as np
from scipy.optimize import least_squares

SQUASH = .5                       # mm overlap past nominal touch when using 2 mm finger surrogate
BACKOFF = 8.                      # mm the pads open for the pregrasp waypoint
FAN_ROOM = .56                    # mm by the plan-view finger rule, which asks for 0.50
PAD_BACK = 6.                     # pad centre this far behind the skin tip
_DATA = json.loads((Path(__file__).parent / 'personal_targets.json').read_text())


def vector(m, name):
    return np.array([m.P.POSES[name][j] for j in m.P.JOINTS])


def legacy(m, finger):
    """Pre-revision 2 guesses, used only for refitting and negative controls."""
    poses = json.loads((Path(__file__).parent / 'legacy_pinches.json').read_text())
    return np.array([x for d in m.P.DIGITS for x in poses[f'pinch_{finger}'][d]], float)


def finger_of(name):
    return name.removesuffix('+fan').split('_')[1] if name.startswith(('pinch_', 'contact_', 'pregrasp_')) else None


def fan(m, name):
    """Per finger spread that reproduces the Personal fan for this pose, in Slim angles."""
    key = 'spread' if name == 'open' else 'rest'
    own = m.P.CONFIG['digits']
    return {f: _DATA['fan'][key][f] - own[f]['fan'] for f in m.P.FINGERS}


def with_fan(m, name, q, personal):
    """A whole-hand pose, limited by the pose rules, optionally at the Personal fan."""
    q = np.array(q)
    if personal and name != 'personal':
        for f, a in fan(m, name).items():
            q[m.P.JOINTS.index(f'{f}_spread')] = np.clip(a, *m.J[f'{f}_spread'].limits)
    return m.limit(q)


def pinch_with_fan(m, finger, contact, pre, near=None):
    """Contact and pregrasp with one shared Personal fan on the three idle fingers.

    feasible_pose would scale the pinching finger too, and scaling both poses on
    their own lets neighbours close in between them. So one factor is chosen that
    holds `FAN_ROOM` over the whole closing leg.
    """
    stages = [np.array(contact), np.array(pre)]
    if near is not None:
        stages.insert(1, np.array(near))
    want = {m.P.JOINTS.index(f'{f}_spread'): v for f, v in fan(m, 'rest').items() if f != finger}
    for s in np.linspace(1., 0., 41):
        for q in stages:
            for i, v in want.items():
                q[i] = np.round(s * np.clip(v, *m.J[m.P.JOINTS[i]].limits), 2)
        line = [a + t * (b - a) for a, b in zip(stages, stages[1:]) for t in np.linspace(0., 1., 41)]
        if (min(min(m.P.finger_gaps(dict(zip(m.P.JOINTS, q))).values()) for q in line) >= FAN_ROOM
                and not any(m.allowed(q) for q in line)):
            return tuple(stages)
    raise ValueError(f'{finger}: no allowed fan for this pinch')


def pads(m, q, finger):
    """Pad centres and outward pad normals of finger and thumb in world axes."""
    F = m.P.frames(dict(zip(m.P.JOINTS, q)))
    if m.nominal_touch == 0.0:
        Tf, Tt = F[f'{finger}_dip'], F['thumb_ip']
        Lf = m.P.lengths(finger)[2]
        pf = (Tf @ (0., Lf - 4.5, -3.4, 1.))[:3]
        nf = Tf[:3, :3] @ np.array([0., .40, -1.]) / np.hypot(.40, 1.)
        pt = (Tt @ (0., 21.0, -5.2, 1.))[:3]
        nt = Tt[:3, :3] @ np.array([0., .20, -1.]) / np.hypot(.20, 1.)
        return [(pf, nf), (pt, nt)]
    out = []
    for d, link in ((finger, f'{finger}_dip'), ('thumb', 'thumb_ip')):
        T, z = F[link], -4. if d == 'thumb' else -3.5
        out.append(((T @ (0, m.P.lengths(d)[2] - PAD_BACK, z, 1))[:3],
                    T[:3, :3] @ np.array([0., .35, -1.]) / np.hypot(.35, 1.)))
    return out


def meet_gap(m, q, finger, cap=40.):
    """Pad to finger tip if the pad is modelled, otherwise tip core to tip core."""
    r = m.at(q, finger, cap=cap, only=('touch', 'target'))
    return r.get('touch', r['target'])[0]


def covered_stages(m, finger):
    """Use the registered active pose with its two solved approach stages, without rounding."""
    path = Path(__file__).parent / 'results' / 'contacts.json'
    doc = json.loads(path.read_text())
    name = 'pinch_' + finger
    if doc['geometry'] != m.record['key'] or doc['units'] != 'degrees':
        raise ValueError('stale covered contacts')
    q, near, pre = (np.array([x for d in m.P.DIGITS for x in doc[k][name][d]], float)
                    for k in ('poses', 'near', 'pregrasp'))
    if not np.array_equal(q, vector(m, name)):
        raise ValueError('changed active pinch ' + name)
    for p in (q, near, pre):
        if p.shape != (20,) or not np.isfinite(p).all() or m.allowed(p):
            raise ValueError('invalid covered contact ' + name)
    if any(q[i] != near[i] for i, j in enumerate(m.P.JOINTS) if not j.startswith(finger + '_')):
        raise ValueError('changed final approach ' + name)
    end_mm, near_mm, pre_mm = (meet_gap(m, p, finger) for p in (q, near, pre))
    if not (0. < end_mm <= .25 and .4 < near_mm < pre_mm and abs(pre_mm-end_mm-BACKOFF) <= .06):
        raise ValueError('covered pad gap or backoff changed ' + name)
    return q, near, pre


def contact(m, finger):
    """Read the covered contact or estimate the surrogate contact for bare links."""
    if m.nominal_touch == 0.0:
        q, _, pre = covered_stages(m, finger)
        return q, pre
    q0 = legacy(m, finger)
    names = [*(f'{finger}_{s}' for s in ('spread', 'mcp', 'pip', 'dip')),
             *(f'thumb_{s}' for s in ('opposition', 'cmc', 'mcp', 'ip'))]
    idx = [m.P.JOINTS.index(n) for n in names]
    lo, hi = np.array([m.J[n].limits for n in names], float).T
    lo[1:], hi[1:] = lo[1:] + .5, hi[1:] - .5
    if finger in ('index', 'middle', 'ring'):
        lo[5] = 5.5
    start = np.clip(q0[idx], lo + 1e-3, hi - 1e-3)
    want = m.nominal_touch - SQUASH

    def limits(q, x):
        """Penalties that keep a fit inside the published pose rules."""
        p = dict(zip(m.P.JOINTS, q))
        box = min(g for k, g in m.P.drive_gaps(p).items()
                  if k not in m.P._NEXT and k not in m.P._NEIGHBOURS)
        strip = m.finger_margin(p)
        # Thumb owner's rule: CMC >= 5 deg while opposition is in [20, 70];
        # hold >= 5.5 deg across [18, 72] for a +0.5 deg margin.
        lift = max(0., 5.5 - x[5]) if 18. <= x[4] <= 72. else 0.
        return np.r_[20 * max(0., .62 - strip), 5 * max(0., 1.2 - box), 20. * lift]

    def fit(distance, x0):
        def res(x):
            q = q0.copy()
            q[idx] = x
            (a, na), (b, nb) = pads(m, q, finger)
            d = np.linalg.norm(b - a)
            line = (b - a) / max(d, 1e-6)
            reg = (x - q0[idx]) / 25.
            w_n = 1.2
            return np.r_[(d - distance) * 5, w_n * (line - na), w_n * (line + nb),
                         reg, limits(q, x)]
        x = least_squares(res, x0, bounds=(lo, hi)).x
        q = q0.copy()
        q[idx] = x
        return q, x

    x, near, far = start, 1., 24.
    for _ in range(14):
        d = (near + far) / 2
        q, x = fit(d, x)
        near, far = (d, far) if meet_gap(m, q, finger) < want else (near, d)
    q = np.round(q, 2)
    # Back off along the measured contact normal, not along the pad centre line.
    r = m.at(q, finger, cap=40., only=('touch', 'target'))
    pair = r.get('touch', r['target'])[1]
    e = m.exact(q, pair[::-1] if pair[0].startswith('thumb') else pair)
    normal = e['points'][1] - e['points'][0]
    (a, _), (b, _) = pads(m, q, finger)
    want = b - a + BACKOFF * normal / max(np.linalg.norm(normal), 1e-6)

    def back(x):
        p = q.copy()
        p[idx] = x
        (a, _), (b, _) = pads(m, p, finger)
        return np.r_[(b - a - want) * 2, (x - q[idx]) / 10., limits(p, x)]
    pre = q.copy()
    pre[idx] = least_squares(back, np.clip(q[idx], lo + 1e-3, hi - 1e-3), bounds=(lo, hi)).x
    pre = np.round(pre, 2)
    for label, v in (('contact', q), ('pregrasp', pre)):
        if m.allowed(v):
            raise ValueError(f'{label}_{finger}: {m.allowed(v)}')
    return q, pre
