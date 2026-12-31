"""Leg list, direct checks, waypoint search and pad approach measurements."""
from __future__ import annotations

import numpy as np

import reach_targets as T
from slim.reach.contact_rules import ANGLE, CORE, PULP_INSET_MM, PULP_MIN_Y_MM, covered_contact, on_pad, pulp_contact_ok
from slim.architecture import motion_guard as guard

NEED = .40                      # mm, contract running clearance, on the whole-leg bound
MARGIN = 1.5                    # mm the waypoint search tries for before saving travel
LAG = 1 / 11                    # thumb/finger out-of-step parameter (lag/(1-lag) = 10%)

def lagged(q0, q1, lag):
    """Same leg with fingers and thumb out of step by lag / (1 - lag) of the leg."""
    ts = sorted({0., abs(lag), 1. - abs(lag), 1.})
    def at(t):
        u = np.array([np.clip((t - lag) / (1 - abs(lag)) if lag > 0 else t / (1 - abs(lag)), 0, 1)] * 16
                     + [np.clip((t + lag) / (1 - abs(lag)) if lag < 0 else t / (1 - abs(lag)), 0, 1)] * 4)
        return q0 + u * (q1 - q0)
    return [at(t) for t in ts]


def lag_clear(m, points, lag=LAG):
    """True when every leg stays strictly clear under +-lag thumb/finger skew."""
    for p, q in zip(points, points[1:]):
        for s in (-lag, lag):
            L = lagged(p, q, s)
            for u, v in zip(L, L[1:]):
                r, _ = m.minimum(u, v, None, tol=.05, only=('thumb', 'palm'))
                if any(g['hit'] or g['gap'] <= 0. for g in r.values()):
                    return False
    return True


def endpoints(m):
    """Every named pose this study may start or stop at, in both fan variants."""
    base = {n: T.vector(m, n) for n in ('open', 'personal', 'rest', 'fist')}
    for f in m.P.FINGERS:
        if m.nominal_touch == 0.:
            base[f'contact_{f}'], base[f'pregrasp_{f}_near'], base[f'pregrasp_{f}'] = T.covered_stages(m, f)
        else:
            base[f'contact_{f}'], base[f'pregrasp_{f}'] = T.contact(m, f)
    base['hero'] = T.vector(m, 'hero')
    out = {k: T.with_fan(m, k, q, False) for k, q in base.items()}
    out |= {f'{k}+fan': T.with_fan(m, k, base[k], True) for k in ('open', 'personal', 'rest', 'fist')}
    for f in m.P.FINGERS:
        names = [f'contact_{f}', f'pregrasp_{f}']
        if m.nominal_touch == 0.:
            names.insert(1, f'pregrasp_{f}_near')
        fan = T.pinch_with_fan(m, f, base[names[0]], base[names[-1]], base.get(f'pregrasp_{f}_near'))
        out.update((n+'+fan', q) for n, q in zip(names, fan, strict=True))
    return out


def tags(a, b):
    """The hero pose is a fixed picture, so it has no Personal fan variant."""
    return ('',) if 'hero' in (a, b) else ('', '+fan')


def legs(tagged=True):
    goals = [f'contact_{f}' for f in ('index', 'middle', 'ring', 'little')]
    rows = [(s, g) for s in ('open', 'personal', 'rest') for g in (*goals, 'fist')]
    rows += list(zip(goals, goals[1:]))                 # neighbouring pinches
    rows += [('contact_index', 'fist'), ('contact_middle', 'fist'), ('open', 'rest')]
    rows += [('open', 'hero'), ('rest', 'hero')]
    return [(a + t, b + t) for a, b in rows for t in tags(a, b)] if tagged else rows


def leg_check(m, q0, q1, meet, tol=.02):
    """One straight leg. `meet` lists the fingers whose tip the thumb tip may touch."""
    # Hard cores of every allowed pair still count, only soft pad contact is allowed.
    result, nodes = m.minimum(q0, q1, meet, tol=tol)
    bad = []
    for k, need in dict(fingers=NEED, thumb=NEED, palm=NEED, target=CORE).items():
        if k in result and (result[k]['bound'] is None or result[k]['bound'] < need):
            bad.append(k)
    if 'touch' in result:
        if m.nominal_touch == 0.0:
            # The registered unloaded endpoints have a gap. Require it on the whole leg.
            if result['touch']['hit'] or not (result['touch']['bound'] or 0.) > 0.:
                bad.append('touch')
        elif (result['touch']['bound'] or 0.) < m.nominal_touch - T.SQUASH - .10:
            bad.append('touch')
    return dict(gaps=result, nodes=nodes, bad=bad)


def limit_check(m, q0, q1, samples=41):
    """First sampled command that a published rule would change. Sampled plus exact opp=20/70 crossings."""
    q0, q1 = np.asarray(q0, float), np.asarray(q1, float)
    ts = list(np.linspace(0., 1., max(samples, 1 + int(np.ceil(abs(q1 - q0).max())))))
    o0, o1 = q0[16], q1[16]
    if abs(o1 - o0) > 1e-9:
        for edge in (20., 70.):
            t = (edge - o0) / (o1 - o0)
            if 0. < t < 1.:
                ts.append(float(t))
    for t in sorted(set(ts)):
        q = q0 + t * (q1 - q0)
        why = m.allowed(q)
        if not why and m.revision == 'full_plate':
            why = ', '.join(guard.plate_warnings(dict(zip(m.P.JOINTS, q.tolist()))))
        if why:
            return dict(t=round(float(t), 4), why=why)
    return None


def path_check(m, points, a, b, tol=.02, samples=41):
    """All legs of a path. Pinch contact is allowed only on the leg that ends in it."""
    rows = []
    for i, (q0, q1) in enumerate(zip(points, points[1:])):
        ends = (a, i == 0), (b, i == len(points) - 2)
        meet = [T.finger_of(n) for n, on in ends if on and n.startswith('contact_')]
        key = tuple(q0), tuple(q1), tuple(meet), tol, samples
        if key not in m.legs:
            m.legs[key] = dict(leg_check(m, q0, q1, meet, tol), limiter=limit_check(m, q0, q1, samples))
        rows.append(m.legs[key])
    ok = all(not r['bad'] and r['limiter'] is None for r in rows)
    return dict(ok=ok, legs=rows)


def summary(check):
    """Closest measured witness and independent worst lower bound over all legs."""
    out = {}
    for i, r in enumerate(check['legs']):
        for k, g in r['gaps'].items():
            worst = out.get(k)
            if worst is None:
                out[k] = dict(g, leg=i, bound_leg=i)
                continue
            lower = (g['bound'] if g['bound'] is not None else -1.) < (
                worst['bound'] if worst['bound'] is not None else -1.)
            item = dict(g, leg=i) if g['gap'] < worst['gap'] else worst.copy()
            item.update(bound=g['bound'] if lower else worst['bound'],
                        bound_leg=i if lower else worst['bound_leg'],
                        hit=bool(g['hit'] or worst['hit']))
            out[k] = item
    return out


# ---- waypoint search ------------------------------------------------------
def travel(points):
    """Degrees of the slowest joint, summed over legs."""
    return float(sum(abs(np.subtract(b, a)).max() for a, b in zip(points, points[1:])))


def coarse(m, q0, q1, want, step=6.):
    """Quick sampled screen of one free leg. Returns shortfall in mm, 0 when it looks clear."""
    n = max(3, int(np.ceil(abs(np.subtract(q1, q0)).max() / step)) + 1)
    lack = 0.
    for t in np.random.default_rng(0).permutation(np.linspace(0., 1., n)):
        q = q0 + t * (q1 - q0)
        r = m.at(q, cap=2.)
        gap = max(want[k] - r[k][0] for k in want if k in r)
        if gap > .4:
            return np.inf
        lack = max(lack, gap)
    return lack


def vias(m, a, b):
    """Short menu of staged moves, sorted by travel. Fingers and thumb may split up."""
    lo, hi = np.array([m.J[f'thumb_{s}'].limits for s in ('opposition', 'cmc', 'mcp', 'ip')], float).T
    out = []
    lifts = (None, 12., 25., 40., 55., 65.)
    for lift in lifts:
        for s in (0., .5, 1.):                        # opposition between the endpoints
            for bend in (0., 1.):                     # tip bends of the start or the goal
                v = a[16:] + s * (b[16:] - a[16:])
                v[2:] = a[18:] + bend * (b[18:] - a[18:])
                if lift is not None:
                    v[1] = lift
                v = np.clip(v, lo, hi)
                early, late, mid = (np.r_[f, v].round(2) for f in (a[:16], b[:16], (a[:16] + b[:16]) / 2))
                out += [[early], [late], [mid], [early, late]]
                if lift is not None:                  # lift, cross, then lower
                    up = np.array(a)
                    up[17] = v[1]
                    out += [[up, late], [np.r_[b[:16], up[16:]], late]]
    unique = {np.concatenate(p).tobytes(): p for p in out}
    return sorted(unique.values(), key=lambda p: (travel([a, *p, b]), len(p)))


def connect(m, a, b, hints=(), log=None):
    """Free path between two poses: straight if it verifies, else the shortest verified vias."""
    ends = [m.at(q) for q in (a, b)]
    aim = lambda margin: {k: max(NEED + .05, min(margin, *(r[k][0] - .1 for r in ends)))
                          for k in ('fingers', 'thumb', 'palm')}
    menu, legal, last = None, {}, None

    def ok(p):
        """A via must pass the pose rules unchanged, clamping it could move other joints."""
        k = p.tobytes()
        if k not in legal:
            legal[k] = not m.allowed(p)
        return legal[k]

    for margin in (MARGIN, .8, NEED + .1):
        want = aim(margin)
        if want == last:
            continue
        last = want
        if menu is None:
            menu = [[], *hints, *vias(m, a, b)]
        cache = {}
        for path in menu:
            points = [a, *path, b]
            if not all(map(ok, path)):
                continue
            for p, q in zip(points, points[1:]):
                key = p.tobytes() + q.tobytes()
                if key not in cache:
                    cache[key] = coarse(m, p, q, want) or (np.inf if limit_check(m, p, q, 13) else 0.)
                if cache[key] > 0:
                    break
            else:
                check = path_check(m, points, 'free', 'free', tol=.05)
                if check['ok'] and lag_clear(m, points):
                    return path, margin
    return None, None


def assemble(m, E, a, b, hints=()):
    """Full path. Every pinch is entered and left through its own pregrasp."""
    tag = '+fan' if a.endswith('+fan') else ''
    head = [(a, E[a])]
    tail = [(b, E[b])]
    if a.startswith('contact_'):
        if m.nominal_touch == 0.:
            mid = f'pregrasp_{T.finger_of(a)}_near{tag}'
            head.append((mid, E[mid]))
        head.append((f'pregrasp_{T.finger_of(a)}{tag}', E[f'pregrasp_{T.finger_of(a)}{tag}']))
    if b.startswith('contact_'):
        if m.nominal_touch == 0.:
            mid = f'pregrasp_{T.finger_of(b)}_near{tag}'
            tail.insert(0, (mid, E[mid]))
        tail.insert(0, (f'pregrasp_{T.finger_of(b)}{tag}', E[f'pregrasp_{T.finger_of(b)}{tag}']))
    path, margin = connect(m, head[-1][1], tail[0][1], hints)
    if path is None:
        return None, None
    return [*head, *((f'via{i}', p) for i, p in enumerate(path, 1)), *tail], margin


# ---- pad approach ---------------------------------------------------------
def touchdown(m, q0, q1, finger):
    """Measured pinch contact on a closing leg, with exact CAD normal and slip/approach angle.

    On `covered` (`m.nominal_touch == 0.0`), both `plate_{finger}_dip_cup` and `thumb_ip_pad`
    are modeled solids, so contact is evaluated at the solved kissing endpoint (`t = 1.0`)
    along with explicit nail and hard-core clearances.
    On `links` (`m.nominal_touch == 2.0`), refines first nominal touch at `gap == 2.0 mm`
    and checks the 0.5 mm nominal overlap at `t = 1.0`.
    """
    q0, q1 = np.asarray(q0), np.asarray(q1)
    at = lambda t: q0 + t * (q1 - q0)
    if m.nominal_touch == 0.0:
        q = q1
        r = m.at(q, finger, cap=40., only=('touch', 'target'))
        d, pair = r['touch']
        if pair[0].startswith('thumb'):
            pair = pair[::-1]
        if pair != (f'plate_{finger}_dip_cup', 'thumb_ip_pad'):
            raise ValueError(f'Unexpected surface at covered contact: {pair}')
        e = m.exact(q, pair)
        hi = 1.0
        a, b = e['points']
        dist = float(np.linalg.norm(b - a))
        if dist < 1e-6:
            # Degenerate zero-gap touch; back off slightly along closing leg for surface normal.
            e_n = m.exact(at(0.99), pair)
            a_n, b_n = e_n['points']
            n = (b_n - a_n) / np.linalg.norm(b_n - a_n)
        else:
            n = (b - a) / dist
        nail_pairs = [
            (f'plate_{finger}_dip_nail', 'thumb_ip_pad'),
            (f'plate_{finger}_dip_cup', 'plate_thumb_ip_nail'),
            (f'plate_{finger}_dip_nail', 'plate_thumb_ip_nail'),
            (f'plate_{finger}_dip_cup', 'plate_thumb_ip_shell'),
        ]
        nail_gap = min(m.exact(q, p)['gap'] for p in nail_pairs)
        core_gap = m.exact(q, (f'{finger}_dip_tip', 'thumb_ip_tip'))['gap']
    else:
        ts = np.linspace(0., 1., 41)
        hit = next((i for i, t in enumerate(ts) if T.meet_gap(m, at(t), finger) <= m.nominal_touch), None)
        if hit is None:
            return dict(touch=None, end_gap=round(T.meet_gap(m, q1, finger) - m.nominal_touch, 3))
        if hit == 0:
            return dict(touch=0., note='already touching at the start of the leg')
        lo, hi = ts[hit - 1], ts[hit]
        for _ in range(22):
            t = (lo + hi) / 2
            lo, hi = (lo, t) if T.meet_gap(m, at(t), finger) <= m.nominal_touch else (t, hi)
        q = at(hi)
        r = m.at(q, finger, cap=40., only=('touch', 'target'))
        d, pair = r.get('touch', r['target'])
        if pair[0].startswith('thumb'):
            pair = pair[::-1]
        if m.revision == 'links' and pair != (f'{finger}_dip_tip', 'thumb_ip_pad'):
            raise ValueError(f'Unexpected surface at contact: {pair}')
        lo, hi = ts[hit - 1], ts[hit]
        exact = lambda t: m.exact(at(t), pair)
        if not exact(lo)['gap'] > m.nominal_touch >= exact(hi)['gap']:
            raise ValueError(f'{finger}: CAD does not bracket nominal touch')
        for _ in range(12):
            t = (lo + hi) / 2
            lo, hi = (lo, t) if exact(t)['gap'] <= m.nominal_touch else (t, hi)
        q, e = at(hi), exact(hi)
        d = T.meet_gap(m, q, finger)
        a, b = e['points']
        n = (b - a) / np.linalg.norm(b - a)
        nail_gap, core_gap = None, m.exact(q1, (f'{finger}_dip_tip', 'thumb_ip_tip'))['gap']
    F = m.P.frames(dict(zip(m.P.JOINTS, q)))

    def side(link, v):
        x, y, z = F[link][:3, :3].T @ v
        return dict(lateral_deg=float(np.degrees(np.arctan2(x, np.hypot(y, z)))),
                    pitch_deg=float(np.degrees(np.arctan2(y, -z))))
    eps = 1e-4
    t0, t1 = max(0., hi - eps), min(1., hi + eps)
    D0, D1 = (m.P.delta(dict(zip(m.P.JOINTS, at(t)))) for t in (t0, t1))
    D = m.P.delta(dict(zip(m.P.JOINTS, q)))

    def velocity(link, x):
        h = np.linalg.inv(D[link]) @ (*x, 1.)
        return ((D1[link] - D0[link]) @ h)[:3] / (t1 - t0)
    v = velocity('thumb_ip', b) - velocity(f'{finger}_dip', a)
    local = lambda link, x: (np.linalg.inv(F[link]) @ (*x, 1.))[:3].tolist()
    if not np.isfinite(v).all() or np.linalg.norm(v) <= 1e-10:
        return dict(touch=float(hi), closing=False, on_pad=dict(finger=False, thumb=False),
                    reason='no approach velocity')
    approach = float(np.degrees(np.arccos(np.clip(-v @ n / np.linalg.norm(v), -1, 1))))
    out = dict(touch=float(hi), exact_gap_mm=float(e['gap']), mesh_gap_mm=float(d),
               nominal_mm=m.nominal_touch, pair=list(pair),
               normal_finger_to_thumb=n.tolist(), world_point_mm=b.tolist(),
               world_witness_mm=[a.tolist(), b.tolist()],
               finger=side(f'{finger}_dip', n) | dict(point_mm=local(f'{finger}_dip', a)),
               thumb=side('thumb_ip', -n) | dict(point_mm=local('thumb_ip', b)),
               approach_deg=approach, hard_core_gap_mm=float(core_gap))
    if m.nominal_touch == 0.0:
        lateral_opp = (finger == 'little')
        out['contact_mode'] = 'lateral_opposition' if lateral_opp else 'palmar_pinch'
        out['nail_gap_mm'] = float(nail_gap)
        out['end_overlap_mm'] = 0.0
        cup_idx = next(i for i, b in enumerate(m.bodies) if b['name'] == f'plate_{finger}_dip_cup')
        F0 = m.neutral[f'{finger}_dip']
        cup_y_min = float(((m.verts[cup_idx] - F0[:3, 3]) @ F0[:3, :3])[:, 1].min())
        pulp_inset = float(out['finger']['point_mm'][1]) - cup_y_min
        out.update(cup_y_min_mm=cup_y_min, pulp_inset_mm=pulp_inset)
        return out | covered_contact(finger, out)
    else:
        out['end_overlap_mm'] = round(m.nominal_touch - exact(1.)['gap'], 4)
        out['closing'] = (
            out['approach_deg'] <= ANGLE
            and abs(out['end_overlap_mm'] - T.SQUASH) < .05
            and out['finger']['point_mm'][1] > 13.65
            and all(out[k]['point_mm'][2] < 0 for k in ('finger', 'thumb'))
        )
    out['on_pad'] = dict(finger=on_pad(out['finger']), thumb=on_pad(out['thumb']))
    return out
