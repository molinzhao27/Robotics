"""Room under the cloth beside both wrist openings and the thumb-side seam: flap, skirt, collar, cord ends, wires and moving parts in one stack.

    python -m qualification.cuff_release.retention.flap --cache DIR --pattern KIT --out data/flap.json [--poses neutral,rest]

The place of the cloth comes from the flat sewing pattern: points beside the opening or seam, with their distance from it, plus under PALM and minus
under BACK. The glove solver's own grid carries each point into every pose. There the air from the glove's inner wall to the nearest part is measured
in small patches, with the wires in the shape they have in that pose. A flap needs its own thickness of that air. Nominal CAD: cloth is not
squeezed, pulled or shifted, and the figures are no tolerance.
"""
from __future__ import annotations
import argparse, json, time
from pathlib import Path
import numpy as np
import shapely
import trimesh
from scipy.spatial import cKDTree
from . import layout as L, opening as O
from .. import check as K, collar as C, fit, flex as F

SOURCES = tuple(f'qualification/cuff_release/{n}.py' for n in ('collar', 'fit', 'retention/layout', 'retention/opening', 'retention/flap'))
CLOTH = .5                                             # mm, one more layer of glove cloth
RINGS = (0., 1., 2., 3., 4., 5., 5.5, 6., 6.5, 7., 7.5, 8., 9.)      # distances from the opening, on both sides of it
HEIGHTS = (-22., -13., -4., 0., 3.5, 6., 8.5, 11., 13.5, 16., 20., 25., 30., 35., 40., 45.)      # heights Y along the openings
LAP = (45., 50., 53., 56., 59., 62., 66., 72., 78.)                  # the same along the sewn thumb-side seam, up to mark S2.4
SKIRTED = (3.5, 8.5)                                   # where the skirt lies on the palm or is bonded, so that flap and skirt share the air
EDGE = .35                                             # mm, longest edge on the measured wall
REACH = 2.5                                            # mm, parts farther from the cloth are not listed
SAME = 1.1                                             # mm, wall this close to the outer skin is the wall under it


def places(folder):
    """The skin beside each opening and seam: a neutral world mesh with height, signed distance from the line and the line's own height there."""
    pat, ident = O.read(folder); d = Path(folder); m = json.loads((d / 'pattern_manifest.json').read_text()); net = np.load(d / next(q['path'] for q in m['files'] if q['role'] == 'skin_to_cloth_net'), allow_pickle=False); out = {}
    for side in O.SEAMS:
        V, Fs, S, H, n = [], [], [], [], 0
        for part, sign in (('PALM', 1), ('BACK', -1)):
            k = list(net['names']).index(part); f = net['faces'][net['panel'] == k]; ids, g = np.unique(f, return_inverse=True); g = g.reshape(-1, 3); U = net['flat'][net['flat_start'][k]:net['flat_start'][k + 1]]; q = pat[part, side]; u = O._walk(q['line']); top = u <= q['sewn_from'] + (60 if side == 'thumb' else 0)
            line = shapely.LineString(q['line'][top]); w = shapely.distance(shapely.points(U), line); s = shapely.line_locate_point(line, shapely.points(U)); g = g[(w < RINGS[-1] + 5)[g].any(1)]; V.append(net['hand'][ids]); Fs.append(g + n); S.append(sign * w); H.append(np.interp(s, u[top], q['y'][top])); n += len(ids)
        V, f = np.concatenate(V), np.concatenate(Fs); used, f = np.unique(f, return_inverse=True); out[side] = dict(v=V[used], f=f.reshape(-1, 3), s=np.concatenate(S)[used], y=np.concatenate(H)[used])
    return out, ident


def cut(folder, y):
    """Width of the flap of BACK as cut, beside heights y of each opening."""
    pat, _ = O.read(folder); d = Path(folder); m = json.loads((d / 'pattern_manifest.json').read_text()); p = shapely.Polygon(json.loads((d / next(q['path'] for q in m['files'] if q['role'] == 'pattern_data')).read_text())['pieces']['BACK']['cut']); out = {}
    for side in O.SEAMS:
        q = pat['BACK', side]; u = O._walk(q['line']); own = []
        for h in y:
            c = u[int(np.argmax(q['y'] >= h))]; a = O._at(q['line'], [c])[0]; t = np.subtract(*O._at(q['line'], [c + 2, max(c - 2, 0)])); n = np.array([t[1], -t[0]]) / np.linalg.norm(t); w = []
            for g in (n, -n):
                r = shapely.LineString([a + g * .05, a + g * 15]).intersection(p); w.append(max((k.length + .05 for k in getattr(r, 'geoms', [r]) if k.distance(shapely.Point(a + g * .05)) < .05), default=0.))
            own.append(round(min(w), 2))
        out[side] = own
    return out


def inner(glove, top=60.):
    """Inner wall of a glove. Without its hem the skin falls into two sheets, the inner one has less area."""
    m = glove.submesh([np.flatnonzero(glove.triangles[:, :, 1].min(1) > float(glove.vertices[:, 1].min()) + .05)], append=True)
    two = sorted(trimesh.graph.connected_components(m.face_adjacency, nodes=np.arange(len(m.faces))), key=lambda c: -m.area_faces[c].sum())[:2]
    a, b = (float(m.area_faces[c].sum()) for c in two)
    if len(two) < 2 or b < .8 * a: raise ValueError('no separate inner wall found')
    w = m.submesh([two[1]], append=True); return w.submesh([np.flatnonzero(w.triangles[:, :, 1].min(1) < top)], append=True)


def grid(pose):
    """Points of the outer skin on the solver's own grid. The same row is the same place of the cloth in every pose."""
    from handcad import balanced_shape as B
    from slim.balanced import RIG
    s = B.fit(RIG, pose); S, _, _ = s.layout.cage.sampler(B.FINE); return S @ s.control


def carry(v, a, b):
    """Neutral skin points v moved like the grid points near them, from grid a to grid b."""
    d, i = cKDTree(a).query(v, k=6); w = 1 / (d + .05) ** 2; w /= w.sum(1, keepdims=True); return v + ((b - a)[i] * w[..., None]).sum(1)


def rigid(cache):
    """Everything except the wires and taps, by link, with collar, knot room and tails on the palm."""
    mesh = lambda s, e: (lambda m: (np.asarray(m.vertices), np.asarray(m.faces)))(F.mesh(s, e)); out = {n: q for n, q in K.mechanism(cache).items() if not n.startswith(('loom', 'tap'))}
    return out | {n: ('palm', *mesh(s, e)) for n, s, e in (('collar', C.collar(), .03), ('knot', L.knot(), .1), *((f'tail_{i}', L.tube(L.spline(t), L.CORD), .03) for i, t in enumerate(L.TAILS)))}


def world(parts, pose):
    """All parts as they stand in a pose. Wires are rebuilt for it, they do not move as one piece."""
    from slim import electronics, profile
    A, T, out = profile.frames('neutral'), profile.frames(pose), {}
    for n, (link, v, f) in parts.items(): M = T[link] @ np.linalg.inv(A[link]); out[n] = (np.asarray(v) @ M[:3, :3].T + M[:3, 3], np.asarray(f))
    for p in electronics.build(pose):
        if p.name.startswith(('loom', 'tap')): v, f = p.shape.tessellate(.02, .2); out[p.name] = (np.array([q.toTuple() for q in v]), np.array(f))
    return out


def air(sheet, skin, parts):
    """Least air from the inner wall to any part, for every side, height and distance from the line: [side, y, s from, s to, mm, part]."""
    rows, box = [], {n: (v.min(0), v.max(0)) for n, (v, _) in parts.items()}
    for side, q in skin.items():
        lo, hi = q['v'].min(0) - SAME, q['v'].max(0) + SAME; t = sheet.triangles; m = sheet.submesh([np.flatnonzero((t.min(1) < hi).all(1) & (t.max(1) > lo).all(1))], append=True); m = trimesh.Trimesh(*trimesh.remesh.subdivide_to_size(m.vertices, m.faces, EDGE, max_iter=14), process=False)
        c = m.triangles_center; near = np.flatnonzero(cKDTree(q['v']).query(c)[0] < 6); s, y = np.full(len(c), np.nan), np.full(len(c), np.nan); p, d, i = trimesh.proximity.closest_point(trimesh.Trimesh(q['v'], q['f'], process=False), c[near]); ok = d < SAME; f = q['f'][i[ok]]; b = trimesh.triangles.points_to_barycentric(q['v'][f], p[ok]); s[near[ok]], y[near[ok]] = (b * q['s'][f]).sum(1), (b * q['y'][f]).sum(1)
        around = fit.Solids({n: parts[n] for n in parts if (box[n][0] < hi + REACH).all() and (box[n][1] > lo - REACH).all()}, (-999, 999)); steps = HEIGHTS + (LAP[1:] if side == 'thumb' else ())
        for y0, y1 in zip(steps, steps[1:]):
            for a, e in zip(RINGS, RINGS[1:]):
                for sign in (1, -1):
                    k = np.flatnonzero((y >= y0) & (y < y1) & (s * sign >= a) & (s * sign < e))
                    if not len(k): continue
                    t = m.triangles[k]; l, h = t.min((0, 1)) - REACH, t.max((0, 1)) + REACH; names = [n for n in around.b if (box[n][0] < h).all() and (box[n][1] > l).all()]
                    v, n = min(((v, n) for n, v in around.clearance(m.submesh([k], append=True), names).items()), default=(REACH, '')); rows.append((side, y0, *((a, e) if sign > 0 else (-e, -a)), round(min(float(v), REACH), 3), n if v < REACH else ''))
    return rows


def need(y): return CLOTH + (L.SKIRT if SKIRTED[0] <= y < SKIRTED[1] else 0.)


def left(poses, side, y, a, b):
    """Air left at one height once a layer from a to b, signed distances from the line, has taken its place: (mm, part, pose)."""
    q = [(r[4], r[5], p) for p, rows in poses.items() for r in rows if r[0] == side and r[1] == y and r[2] < b - 1e-6 and r[3] > a + 1e-6]; v, n, p = min(q, default=(REACH, '', '')); return round(v - need(y), 3), n, p


def widest(poses, side, y, sign=1, off=0.):
    """Widest flap at one height that still has its own room when it lies `off` mm too far in. sign -1: a flap of PALM under BACK."""
    ok = 0.
    for w in RINGS[1:]:
        if left(poses, side, y, *sorted((0., sign * w)))[0] < 0: break
        ok = w
    return round(max(ok - off, 0.), 2)


def bias(side, y): return 1. if side == 'thumb' and 25. <= y < 66. else 0.        # mm toward BACK, proposed for the thumb-side opening and seam


def design(poses, width, off=0., turned=False, shift=lambda side, y: 0.):
    """Least air left by side for a flap `width(side, y)` mm wide. `off`: the whole joint lies that far toward PALM. `turned`: PALM continues under BACK
    instead of BACK under PALM. `shift`: how far the edge on top is moved toward BACK."""
    span = lambda side, y: (off - shift(side, y) - (width(side, y) if turned else 0), off - shift(side, y) + (0 if turned else width(side, y))); return {side: min((*left(poses, side, y, *span(side, y)), y) for y in HEIGHTS[:-1]) for side in O.SEAMS}


def report(poses, as_cut):
    cutw = lambda side, y: as_cut[side][HEIGHTS.index(y)]; high = lambda w: lambda side, y: 8. if y < 3.5 else w; still = lambda side, y: 0.
    plans = {'as cut': (cutw, False, still), **{f'{w:g} mm from Y 3.5': (high(w), False, still) for w in (6.4, 6., 5.5, 5.)}, 'as cut, turned': (cutw, True, still), 'as cut, turned, thumb edge 1 mm toward BACK from Y 25': (cutw, True, bias), '8 mm, turned, thumb edge 1 mm toward BACK from Y 25': (high(8.), True, bias)}
    out = dict(by_height={side: [dict(y=[y, y1], as_cut_mm=cutw(side, y), widest_mm=widest(poses, side, y), widest_turned_mm=widest(poses, side, y, -1), left_mm={f'{w:g}': left(poses, side, y, 0, w)[0] for w in RINGS[5:]}, turned_left_mm={f'{w:g}': left(poses, side, y, -w, 0)[0] for w in RINGS[5:]}, at_7=left(poses, side, y, 0, 7.)[1:]) for y, y1 in zip(HEIGHTS, HEIGHTS[1:])] for side in O.SEAMS})
    out['plans'] = {n: {f'{d:+g} mm': {s: list(v) for s, v in design(poses, w, d, t, m).items()} for d in (-1., 0., 1.)} for n, (w, t, m) in plans.items()}
    lap = lambda a, b, m=still: {f'{d:+g} mm': [list(left(poses, 'thumb', y, a + d - m('thumb', y), b + d - m('thumb', y))) for y in LAP[:-1]] for d in (-1., 0., 1.)}
    out['thumb_seam'] = dict(y=LAP, one_layer_only=[min(((r[4], r[5], p) for p, q in poses.items() for r in q if r[0] == 'thumb' and r[1] == y and -2 <= r[2] < 5), default=(REACH, '', '')) for y in LAP[:-1]], lap_as_cut=lap(0, 2), lap_turned=lap(-2, 0), lap_turned_edge_1_mm_toward_back_to_y_66=lap(-2, 0, bias)); return out


def main():
    a = argparse.ArgumentParser(); a.add_argument('--cache', required=True); a.add_argument('--pattern', required=True); a.add_argument('--out', type=Path, required=True); a.add_argument('--poses', default=','.join(K.POSES)); o = a.parse_args(); t = time.time()
    where, ident = places(o.pattern); parts, start, poses, covers = rigid(o.cache), grid('neutral'), {}, {}
    for p in o.poses.split(','):
        g = F.mesh(K.cover('seam', o.cache, p), .018, .15); now = start if p == 'neutral' else grid(p); poses[p] = air(inner(g, 110.), {s: q | dict(v=carry(q['v'], start, now)) for s, q in where.items()}, world(parts, p)); covers[p] = round(float(g.area), 1); print(p, len(poses[p]), f'{time.time() - t:.0f} s', flush=True)
    r = dict(schema='cuff_release.flap.v2', status='Nominal CAD. Cloth is not squeezed or shifted. No tolerance, nothing sewn.', sources=K.digest(SOURCES), pattern=ident, glove_area_mm2=covers, cloth_mm=CLOTH, **report(poses, cut(o.pattern, HEIGHTS[:-1])), cells={p: [r for r in q if r[5]] for p, q in poses.items()})
    o.out.write_text(json.dumps(r) + '\n'); [print(n, v) for n, v in r['plans'].items()]; [print(n, v) for n, v in r['thumb_seam'].items()]


if __name__ == '__main__': main()
