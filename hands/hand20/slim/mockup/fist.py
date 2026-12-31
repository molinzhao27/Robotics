"""Hand-posed near-fist for the passive fit hand, thumb outside the fingers.

`python fist.py` checks it and writes data/fist.json, `--draw` makes
guide/fist.png. These are manual positions for a person turning printed joints
on the passive fit hand. They are not commands for the 20-motor Slim CAD, whose
links, tips, covers and coupled limits differ.
"""
from __future__ import annotations

import argparse
import json
import sys

import numpy as np

import check as Q
import export as E
import frames as K

THUMB = ('thumb_opposition', 'thumb_cmc', 'thumb_mcp', 'thumb_ip')
CURL = {f'{f}_{s}': v for f in K.FINGERS for s, v in (('mcp', 90.), ('pip', 105.), ('dip', 60.))}
CURL.update(little_mcp=80., little_pip=95., little_dip=55.)
# Opposition, CMC, MCP, IP. The thumb starts straight out at the side (0, 0, 0, 0).
STEPS = [('Curl the fingers, thumb out', {**CURL, **dict(zip(THUMB, (0., 0., 0., 0.)))}),
         ('Swing the thumb forward', {**CURL, **dict(zip(THUMB, (0., 60., 0., 0.)))}),
         ('Fold it over the fingers', {**CURL, **dict(zip(THUMB, (0., 60., 65., 50.)))})]
OUT = K.HERE / 'data/fist.json'


def split_kit(kind):
    parts = Q.with_tips(kind)
    thumb = {n: v for n, v in parts.items() if n.startswith('thumb')}
    return parts, thumb, {n: v for n, v in parts.items() if n not in thumb}


def lerp(a, b, t):
    return {k: a.get(k, 0.) * (1 - t) + b.get(k, 0.) * t for k in {*a, *b}}


def gap(T, W, limit=6.):
    """Smallest thumb distance to anything it is not mounted on."""
    best = limit, ''
    for a, (_, x) in T.items():
        for b, (_, y) in W.items():
            if (a == 'thumb_1_base' and b in ('palm', 'wrist')) or Q.boxgap(x, y) > best[0]:
                continue
            d = x.min_gap(y, best[0])
            if d < best[0]:
                best = float(d), f'{a} x {b}'
    return best


def curl_paths(parts):
    """All fingers together, and one finger at a time in either direction."""
    out = {}
    grow = np.linspace(0, 1, 31)
    out['together'] = [lerp({}, CURL, t) for t in grow]
    for label, order in (('index first', K.FINGERS), ('little first', K.FINGERS[::-1])):
        done, path = {}, []
        for f in order:
            mine = {k: v for k, v in CURL.items() if k.startswith(f)}
            path += [{**done, **lerp({}, mine, t)} for t in grow]
            done.update(mine)
        out[label] = path
    return {k: next((dict(step=i, hits=h) for i, q in enumerate(p) if (h := Q.test(q, parts))), 'clear')
            for k, p in out.items()}


def thumb_path(thumb, rest):
    """Conservative advancement. Each step is shorter than the gap allows, so
    the straight joint path between samples is covered as well."""
    W, out = Q.world(CURL, rest), []
    L = K.DATA['lengths']['thumb']
    far = [L[0] + L[1] + L[2] + 26., L[0] + L[1] + L[2], L[1] + L[2], L[2]]
    for (_, a), (name, b) in zip(STEPS, STEPS[1:]):
        # No thumb point is further than this from any moving thumb axis.
        speed = sum(np.radians(abs(b[j] - a[j])) * (r + 14.) for j, r in zip(THUMB, far))
        t, least, where, n, own = 0., 9., '', 0, {}
        while True:
            q = {j: a[j] + (b[j] - a[j]) * t for j in THUMB}
            T = Q.world(q, thumb)
            g, pair = gap(T, W)
            own.update(Q.test(q, thumb))
            n += 1
            if g < least:
                least, where = g, pair
            if t >= 1 or g < .05:
                break
            t = min(1., t + .9 * g / speed)
        out.append(dict(step=name, samples=n, reached_percent=round(100 * t), least_gap_mm=round(least, 2),
                        between=where, own_thumb_hits=own))
    return out


def sloppy(parts, spread=5., n=200):
    """The same route with every bend up to `spread` degrees off, as a hand would."""
    rng, touched, pairs = np.random.default_rng(7), 0, {}
    for _ in range(n):
        i, t = rng.integers(2), rng.uniform()
        q = lerp(STEPS[i][1], STEPS[i + 1][1], t)
        for j in q:
            lo, hi = K.JOINTS[j]['limits']
            q[j] = float(np.clip(q[j] + rng.uniform(-spread, spread), lo, hi))
        h = Q.test(q, parts)
        touched += bool(h)
        for p in h:
            pairs[p] = pairs.get(p, 0) + 1
    return dict(error_deg=spread, trials=n, touching=touched, pairs=dict(sorted(pairs.items(), key=lambda x: -x[1])[:4]))


def settle(thumb, rest):
    """Close the last thumb joint until it touches the fingers or hits its 75 deg stop."""
    W, q = Q.world(CURL, rest), {j: STEPS[-1][1][j] for j in THUMB}
    for mcp in np.arange(q['thumb_mcp'], 75.01, .5):
        g, pair = gap(Q.world({**q, 'thumb_mcp': float(mcp)}, thumb), W)
        if g < .1:
            break
    return dict(thumb_mcp_deg=float(mcp), gap_mm=round(g, 2), touches=pair if g < .1 else '')


def near_fist_metrics(kind, parts, thumb, rest):
    """Quantify why the final pose is a genuine near-fist (not a tight fleshy fist)."""
    q = STEPS[-1][1]
    W = Q.world(q, parts)
    tip_suffix = 'tip' if kind == 'full' else 'short'
    palm = W['palm'][1]
    tip_to_palm = {}
    for f in K.FINGERS:
        tip = W[f'{f}_4_{tip_suffix}'][1]
        tip_to_palm[f] = round(float(tip.min_gap(palm, 40.)), 2)
    T = {n: W[n] for n in thumb}
    fingers_only = {n: W[n] for n in rest if n not in ('palm', 'wrist')}
    thumb_to_fingers, thumb_pair = gap(T, fingers_only, limit=20.)
    return dict(tip_to_palm_gap_mm=tip_to_palm,
                thumb_to_fingers_gap_mm=round(thumb_to_fingers, 2),
                thumb_to_fingers_pair=thumb_pair)


def pull_back(thumb, rest):
    """Smallest base-joint angle that keeps the straight thumb off a flat hand."""
    W, out = Q.world({}, rest), {}
    for opp in range(-20, 86, 5):
        for cmc in np.arange(-15, 15.1, 2.5):
            T = Q.world(dict(thumb_opposition=float(opp), thumb_cmc=float(cmc)), thumb)
            if sum(Q.overlap(x[1], y[1]) for x in T.values() for y in W.values()) < Q.EPS:
                break
        out[opp] = float(cmc)
    return out


def pinches(parts):
    """Gap left at each named pinch (full and short tips), and extra thumb IP bend to close."""
    short_parts = Q.with_tips('short')
    out = {}
    for f in K.FINGERS:
        q = dict(K.POSES[f'pinch_{f}'])
        far = lambda a: (lambda W: W[f'{f}_4_tip'][1].min_gap(W['thumb_4_tip'][1], 12.))(
            Q.world({**q, 'thumb_ip': q.get('thumb_ip', 0.) + a}, {n: parts[n] for n in (f'{f}_4_tip', 'thumb_4_tip')}))
        W_short = Q.world(q, {n: short_parts[n] for n in (f'{f}_4_short', 'thumb_4_short')})
        short_gap = round(float(W_short[f'{f}_4_short'][1].min_gap(W_short['thumb_4_short'][1], 12.)), 2)
        row = dict(gap_mm=round(far(0.), 2), short_gap_mm=short_gap, closes_with_extra_ip_deg=None)
        for a in np.arange(0, 41, 1.):
            if far(float(a)) < .1:
                row['closes_with_extra_ip_deg'] = float(a)
                row['other_hits'] = {k: v for k, v in Q.test({**q, 'thumb_ip': q.get('thumb_ip', 0.) + a}, parts).items()
                                     if k != f'{f}_4_tip x thumb_4_tip'}
                break
        out[f] = row
    return out


def reach_summary():
    """Articulated fingertip reach (wrist crease to tip, mm) across key poses."""
    out = {}
    for pose_name in ('neutral', 'personal', 'spread', 'rest', 'hero'):
        F = K.frames(pose_name)
        row = {}
        for d in K.DIGITS:
            last = 'thumb_ip' if d == 'thumb' else f'{d}_dip'
            L = K.DATA['lengths'][d][2]
            p_full = (F[last] @ (0, L, 0, 1))[:3]
            p_short = (F[last] @ (0, L - K.DATA['tip_allowance'], 0, 1))[:3]
            row[d] = dict(y_mm=round(float(p_full[1]), 2),
                          norm_mm=round(float(np.linalg.norm(p_full)), 2),
                          short_y_mm=round(float(p_short[1]), 2))
        out[pose_name] = row
    return out


def study():
    out = dict(schema='hand20.mockup.fist.v1', source_sha256=E.source_hash(),
               profile_sha256=K.DATA['source']['sha256'],
               skeleton_sha256=K.DATA['source']['skeleton_sha256'],
               kind='Hand posing of the printed fit hand. Not motor commands.',
               waypoints=[dict(step=n, pose=q) for n, q in STEPS])
    for kind in ('full', 'short'):
        parts, thumb, rest = split_kit(kind)
        W = Q.world(STEPS[-1][1], parts)
        out[kind] = dict(final_hits=Q.hits(W), closest_mm=Q.closest(W),
                         near_fist=near_fist_metrics(kind, parts, thumb, rest),
                         curl=curl_paths(parts), thumb=thumb_path(thumb, rest),
                         settle=settle(thumb, rest), sloppy=sloppy(parts))
    parts, thumb, rest = split_kit('full')
    out['reach_mm'] = reach_summary()
    out['least_cmc_deg_by_opposition'] = pull_back(thumb, rest)
    out['pinch'] = pinches(parts)
    margin = {j: round(min(v - K.JOINTS[j]['limits'][0], K.JOINTS[j]['limits'][1] - v), 1)
              for j, v in STEPS[-1][1].items()}
    out['least_margin_to_limit_deg'] = min(margin.values())
    return out


def draw():
    """Three small views, numpy only."""
    import guide as G
    import render as R
    ims, turn = [], R.view((-.62, .12, -.78), (0, 1, 0))
    for i, (name, q) in enumerate(STEPS, 1):
        s, F = G.Shot(turn, (330, 380), 2.15), K.frames(q)
        for n, r in E.kit().items():
            if not (n.endswith('short') or n in ('stand', 'gauge')):
                s.part(n, F[r['link']])
        ims.append(s.finish(f'{i}. {name}'))
    G.row(ims, G.OUT / 'fist.png')


if __name__ == '__main__':
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--draw', action='store_true')
    if ap.parse_args().draw:
        draw()
        sys.exit()
    result = study()
    OUT.write_text(json.dumps(result, indent=1) + '\n')
    print(json.dumps({k: v for k, v in result.items() if k != 'waypoints'}, indent=None))
