"""Checks for the study. python -m qualification.cuff_release.retention.check --cache DIR --out report.json --export DIR [--export DIR ...]

The cache holds mechanism.pkl from the collar's own check. Each export is a finished `slim.build` folder. When gloves change, give the
new folders and --out data/results.json: wrist girths, knot space and collar contact all follow from them.
"""
from __future__ import annotations
import argparse, json
from pathlib import Path
import numpy as np
import trimesh
from slim import palm as SP
from .. import check as K, collar as C, fit, flex as F
from . import exports as E, layout as L

SOURCES = ('slim/palm.py', 'slim/profile.py', 'slim/architecture/profile.json', 'qualification/cuff_release/collar.py', 'qualification/cuff_release/fit.py', 'qualification/cuff_release/flex.py', 'qualification/cuff_release/retention/layout.py', 'qualification/cuff_release/retention/exports.py')
FLAP = .6                                                                        # the thumb flap may lie between the glove and knot or tails: 0.5 mm of cloth and a little more. The flap itself: flap.py
FORWARD = tuple(((-30.4, 5.5, z), (-34., 12., z - 1), (-38., 18., z - 2)) for z in (-7.2, -8.6))              # tails left pointing at the fingers, as a control
STRAIGHT = ((-27.9, -2.6, -2.6), (-27.9, 0., -2.6), (-27.9, 8., -2.6))         # an end led straight to the fingers, as a control


def near(): return {p.name: p.shape for p in SP.build() if p.shape.BoundingBox().ymin < 12 and p.shape.BoundingBox().xmin < -20}


def ends(parts, cord=L.CORD, upper=L.UPPER, lower=L.LOWER):
    """Exact gaps of the two free ends, from their centre lines."""
    w = dict(upper=L.spline(upper), lower=L.spline(lower)); out = {}
    for n, q in w.items(): out[n] = {k: round(v - cord / 2, 3) for k, v in sorted(((k, q.distance(s)) for k, s in parts.items()), key=lambda t: t[1])[:3]}
    return dict(**out, between=round(w['upper'].distance(w['lower']) - cord, 3))


def cloth():
    """Gaps from the free cord ends to the strips in the groove, and from the knot's room and the ends to the palm strip's cut-back corner."""
    q = L.solids(); w = dict(upper=L.spline(L.UPPER), lower=L.spline(L.LOWER)); y, z = L.CUT_BACK; flap = C.box(-31., -20., y, 28., -14.5, z)
    return dict(strips={n: {s: round(v.distance(q[s]) - L.CORD / 2, 3) for s in ('strip_back', 'strip_palm')} for n, v in w.items()}, cut_back={**{n: round(v.distance(flap) - L.CORD / 2, 3) for n, v in w.items()}, 'knot': round(L.knot().distance(flap), 3)})


def least_gap(q): return min(q['between'], *(min(q[n].values()) for n in ('upper', 'lower')))


def seated(parts):
    """Overlap of the laid-in cord and strips with palm and collar, mm3."""
    palm = parts['palm_frame'].intersect(C.box(-40, 40, -6, 5, -25, 25)); c = parts['collar']; q = L.solids()
    return {n: dict(palm=K.volume(q[n], palm), collar=K.volume(q[n], c)) for n in ('cord', 'strip_back', 'strip_palm')}      # the free ends: exact gaps in ends()


def closing():
    """Collar arms against the cord ends already in place, with the way on from the collar's own check."""
    e = {}
    for n in ('end_upper', 'end_lower', 'cord'): m = F.mesh(L.solids()[n], .03); e[n] = (m.vertices, m.faces)
    w = fit.Solids(e, (-30, 99)); m, u, P, S = F.model(); back = F.on_back(m.vertices); s = fit.slide(w, steps=range(60, 0, -4))[0]; rows = []
    for lift, push in ((14, 0), (10, 0), (7, 0), (5, .4), (4, .6), (3, .7), (2, .9), (1, 1.), (0, 0)):         # pushes found by the collar check
        Q, th, _ = fit._at(lift, push, u, P, S); rows.append((lift, *w.least(fit.side(F.carry(m, P, Q, th), back))))
    palm = []
    for f in (.45, .3, .2, .1, .05, .02, 0):
        Q, th, _ = F.bend(u, P, S, ((0, 0), (0, -f))); palm.append((f, *w.least(fit.side(F.carry(m, P, Q, th), ~back))))
    return dict(slide=min(s['rows'], key=lambda r: r[1]), back_arm=min(rows, key=lambda r: r[1]), palm_arm=min(palm, key=lambda r: r[1]))


def knot(mech, gloves):
    from slim import profile
    m = F.mesh(L.knot(), .1); c = F.mesh(C.collar(), .03); w = fit.Solids({**{n: (v, f) for n, (l, v, f) in mech.items() if l == 'palm'}, 'collar': (c.vertices, c.faces)}, (0, 40)); F0, move = profile.frames('neutral'), {}
    for pose in profile.POSES:
        T, now = profile.frames(pose), {}
        for n, (link, v, f) in mech.items():
            if link == 'palm': continue
            M = T[link] @ np.linalg.inv(F0[link]); q = v @ M[:3, :3].T + M[:3, 3]
            if (q.min(0) < (-15, 25, 10)).all() and (q.max(0) > (-50, -10, -30)).all(): now[n] = (q, f)
        if now: move[pose] = fit.Solids(now, (0, 99)).least(m)
    return dict(fixed=w.least(m), moving=move, glove={n: fit.Solids({'g': g}, (0, 999)).least(m)[0] for n, g in gloves.items()})


def tails(parts, mech, gloves, paths=L.TAILS):
    """Gaps of the two trimmed tails to fixed parts, each other, moving parts in every named pose and the closed glove."""
    from slim import profile
    w = [L.spline(p) for p in paths]; r = L.CORD / 2; m = trimesh.util.concatenate([F.mesh(L.tube(q, L.CORD), .03) for q in w]); F0, move = profile.frames('neutral'), []
    for pose in profile.POSES:
        T, now = profile.frames(pose), {}
        for n, (link, v, f) in mech.items():
            if link == 'palm': continue
            M = T[link] @ np.linalg.inv(F0[link]); q = v @ M[:3, :3].T + M[:3, 3]
            if (q.min(0) < (-10, 35, 15)).all() and (q.max(0) > (-55, -25, -35)).all(): now[n] = (q, f)
        if now: move.append((*fit.Solids(now, (-99, 99)).least(m), pose))
    d, n = min((q.distance(s) - r, k) for q in w for k, s in parts.items())
    return dict(length_mm=[round(q.Length(), 1) for q in w], fixed=[round(d, 3), n], between_mm=round(w[0].distance(w[1]) - L.CORD, 3), moving=min(move) if move else None, glove={k: fit.Solids({'g': g}, (-999, 999)).least(m)[0] for k, g in gloves.items()})


def thickness():
    """What has to pass the slot and fit the groove."""
    fold = 2 * L.SKIRT; return dict(slot_mm=round(L.SLOT, 2), groove_depth_mm=round(L.CHANNEL, 2), groove_width_mm=round(C.GROOVE[1] - C.GROOVE[0], 2), one_layer_mm=L.SKIRT, folded_edge_with_thread_mm=round(fold + 2 * L.THREAD, 2), empty_edge_with_thread_mm=round(L.SKIRT + 2 * L.THREAD, 2),
        bundle_mm={str(d): round(d + L.SKIRT + 2 * L.THREAD, 2) for d in (.8, 1.)}, needle_rows_in_groove=bool(C.GROOVE[0] < L.NEEDLE[0] < L.Y_CORD - L.CORD / 2 and L.Y_CORD + L.CORD / 2 < L.NEEDLE[1] < C.GROOVE[1]))


def skirt():
    """Stretch of the skirt's cord edge for the string loop, closed and with both openings spread to a V of each angle. The glove's own cloth: opening.py."""
    loop = L.LOOP['target']; return dict(closed=L.skirt_stretch(loop), **{f'end_y_{t:g}': {f'v_{v}': L.skirt_stretch(loop, t, v) for v in (60, 70, 90, 120)} for t in (28., 40., L.OPEN_Y)})


def hold():
    """The collar study's pull estimate with this thinner bundle and the shorter length of supported edge. For planning a test only."""
    old = K.retention(); a = (L.BUNDLE * (1 - K.ESCAPE['squash']) - L.SLOT) / old['allowed_movement_mm']; b = sum(q - p for p, q in map(L.run, L.ENDS)) / old['groove_length_mm']
    return dict(supported_edge_mm=round(b * old['groove_length_mm'], 1), pull_N=[round(v * a * b, 1) for v in old['petg']['pull_N']], collar_study_pull_N=old['petg']['pull_N'])


def failures(q):
    bad = []
    if least_gap(q['ends']['0.8']) < .1: bad.append('cord ends do not pass with 0.1 mm')
    if any(v > 1e-3 for s in q['seated'].values() for v in s.values()): bad.append('overlap')
    if min(q['cloth']['cut_back'].values()) < .5 or min(q['cloth']['strips']['upper']['strip_palm'], q['cloth']['strips']['lower']['strip_back']) < .5: bad.append('palm strip cut-back or a strip end is too close to a cord end or the knot')
    if min(q['closing'][n][1] for n in q['closing']) <= 0: bad.append('collar hits the cord while closing')
    if least_gap(q['control_straight_end']) > 0: bad.append('the end check cannot fail')
    k = q['knot']
    if k['fixed'][0] < .5 or min(v[0] for v in k['moving'].values()) < 5 or any(v < FLAP for v in k['glove'].values()): bad.append('no room for the knot')
    t = q['tails']
    if t['fixed'][0] < .1 or t['between_mm'] < .1 or t['moving'][0] < 5 or any(v < FLAP for v in t['glove'].values()): bad.append('no room for the trimmed tails')
    if q['control_tails_forward']['moving'][0] > 2: bad.append('the tail check cannot fail')
    t = q['thickness']
    if not t['needle_rows_in_groove'] or t['bundle_mm']['0.8'] >= t['groove_depth_mm'] or t['one_layer_mm'] >= t['slot_mm']: bad.append('cloth does not fit the groove')
    if any(v['volume_mm3'] > E.TOUCH['volume_mm3'] or v['depth_mm'] > E.TOUCH['depth_mm'] for v in q['collar_contact'].values()): bad.append('glove cuts into the collar')
    if not all(q['same_collar'].values()): bad.append('an export has another collar')
    if not q['inside']: bad.append('no neutral export for the girths')
    return bad


def main():
    a = argparse.ArgumentParser(); a.add_argument('--cache', required=True); a.add_argument('--out', type=Path, required=True); a.add_argument('--export', action='append', required=True); o = a.parse_args()
    parts = {**near(), 'collar': C.collar()}; mech = K.mechanism(o.cache); gloves = [E.read(d) for d in o.export]; name = lambda g: f"{g['cover']}_{g['pose']}"; tight = {name(g): (g['glove'].vertices, g['glove'].faces) for g in gloves}; inside = {g['cover']: E.inside(g['glove']) for g in gloves if g['pose'] == 'neutral'}
    q = dict(mechanism_parts=len(mech), ends={str(d): ends(parts, d) for d in (.8, 1.)}, control_straight_end=ends(parts, L.CORD, STRAIGHT, STRAIGHT), seated=seated(parts), cloth=cloth(), closing=closing(), knot=knot(mech, tight), tails=tails(parts, mech, tight), control_tails_forward=tails(parts, mech, {}, FORWARD), thickness=thickness(), collar_contact={name(g): E.contact(g['glove'], g['collar']) for g in gloves}, same_collar={name(g): E.same_collar(g['collar']) for g in gloves}, inside=inside, skirt_edge_stretch=skirt(), hold=hold(),
             cord_mm=dict(cut_length=L.cord_length(), end_for_tying=L.END, tail_after_trimming=L.TAIL, to_the_knot=round(L.cord_length(0) - L.run('palm')[1] + L.run('back')[0], 1), in_groove=round(L.run('palm')[1] - L.run('back')[0], 1), turns_deg=round(float(np.degrees(L.turning(L.UPPER) + L.turning(L.LOWER))) + 360)), strips_mm={n: round(L.run(n)[1] - L.run(n)[0], 1) for n in L.ENDS})
    bad = failures(q); r = dict(schema='cuff_release.retention.v2', status='STUDY. CAD and arithmetic only. Not sewn, printed, worn or pulled.', failures=bad, sources=K.digest(SOURCES), exports={name(g): g['ident'] for g in gloves}, **q)
    o.out.parent.mkdir(parents=True, exist_ok=True); o.out.write_text(json.dumps(r, indent=1, default=float) + '\n'); print(o.out, 'PASS' if not bad else bad); raise SystemExit(bool(bad))


if __name__ == '__main__': main()
