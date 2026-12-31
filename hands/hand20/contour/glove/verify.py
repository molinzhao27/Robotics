"""Check an exported cover from its files alone. The field is only used to pick which samples are close.

    python -m contour.glove.verify <combined.glb> <pose> [--hand <399-part source.glb>] [--json out.json]
"""
from __future__ import annotations
import argparse, json, sys
import numpy as np
import trimesh
from scipy.spatial import cKDTree
from contour.glove import cover, crossing, field as fd, glb, hardware as hw, measure, nails, sections as sc
from contour.glove.export import SHELL
from contour.glove.surface import normals
from contour.layout import frames as fr
from contour.tip import curves as tip

COVER = 'contour_cover_', 'contour_nail_'
CURVE_LIMIT, NAIL_PROUD = .15, .14                     # mm
CONFIRM = 60
CURVE_FROM = 7.                                        # mm past DIP: below this the hard DIP wheel sets the section


def solidity(v, f):
    """Closed, 2-manifold, consistently wound, one body, no zero-area facet. Uses exact file positions."""
    u, i = np.unique(v, axis=0, return_inverse=True); g = i.ravel()[f]; e = np.concatenate([g[:, [0, 1]], g[:, [1, 2]], g[:, [2, 0]]]).astype(np.int64); n = len(u); a, b = e[:, 0]*n+e[:, 1], e[:, 1]*n+e[:, 0]
    ua, ca = np.unique(a, return_counts=True); t = v[f]; ar = np.linalg.norm(np.cross(t[:, 1]-t[:, 0], t[:, 2]-t[:, 0]), axis=1)/2
    s = cover.solid(v, f)
    return dict(triangles=len(f), open_edges=int((~np.isin(ua, b)).sum()), nonmanifold_edges=int((ca > 1).sum()), degenerate_facets=int((ar < 1e-9).sum()), bodies=len(s.decompose()), genus=int(s.genus()), volume_mm3=round(float(s.volume()), 2))


def solid_ok(r): return r['open_edges'] == r['nonmanifold_edges'] == r['degenerate_facets'] == 0 and r['bodies'] == 1 and r['volume_mm3'] > 0


def medial(v, f, N, inv):
    """Section of a mesh with the digit's own centre plane, in the DIP frame (y, z segments)."""
    q = (v-N.M[:3, 3])@inv.T; near = (np.abs(q[f, 0]).min(1) < 4) & (q[f, 1].max(1) > 2) & (q[f, 1].min(1) < 30) & (np.abs(q[f, 2]).max(1) < 14)
    q = q.copy(); q[:, 0] -= N.x0(np.clip(q[:, 1], 0, None))-N.shift; s = trimesh.intersections.mesh_plane(trimesh.Trimesh(q, f[near], process=False), [1, 0, 0], [0, 0, 0]); return s[..., 1:]


def to_segments(p, s):
    a, b = s[:, 0][None], s[:, 1][None]; d = b-a; t = np.clip(((p[:, None]-a)*d).sum(-1)/np.maximum((d*d).sum(-1), 1e-18), 0, 1); return np.linalg.norm(p[:, None]-a-t[..., None]*d, axis=-1).min(1)


def curves(M, F, z_shift=0.):
    """Approved Panel A lines, scaled along the finger only, against the reimported skin and nail sections."""
    out = {}
    for d in fr.FINGERS:
        N = nails.Nail(F, d); inv = np.linalg.inv(N.M[:3, :3]); L = fr.lengths(d)[2]; y = L*np.sin(np.linspace(np.arcsin(CURVE_FROM/L), np.pi/2, 400)); zd, zp, _ = tip.pure_panel_a_outer_station(d, y)
        skin = medial(*M[SHELL], N, inv); plate = medial(*M[f'contour_nail_{d}'], N, inv); g = N.c['sulcus']+.15
        bare = (y < N.y0-g) | (y > N.y1+g); black = np.r_[np.c_[y, zp+z_shift], np.c_[y, zd+z_shift][bare]]; e = to_segments(black, skin)
        t = np.gradient(np.c_[y, zd], axis=0); t /= np.linalg.norm(t, axis=1, keepdims=True)+1e-12; blue = np.c_[y, zd+z_shift]+NAIL_PROUD*np.c_[-t[:, 1], t[:, 0]]; k = (y > N.y0+.6) & (y < N.y1-.6); b = to_segments(blue[k], plate)
        top = plate.reshape(-1, 2); top = top[top[:, 1] > 3]
        out[d] = dict(black_max_mm=round(float(e.max()), 3), black_rms_mm=round(float(np.sqrt((e**2).mean())), 3), black_worst_y_mm=round(float(black[e.argmax(), 0]), 2), nail_max_mm=round(float(b.max()), 3), nail_rms_mm=round(float(np.sqrt((b**2).mean())), 3), reach_mm=round(float(skin[..., 0].max()), 3), target_reach_mm=L, nail_y_mm=[round(float(top[:, 0].min()), 2), round(float(top[:, 0].max()), 2)])
    return out


def split(v, f, F):
    """Faces that look outward, and faces that look at the hand."""
    c = v[f].mean(1); t = v[f]; n = np.cross(t[:, 1]-t[:, 0], t[:, 2]-t[:, 0]); n /= np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-20); e = .02
    s = np.zeros(len(c))
    for i in range(3): d = np.eye(3)[i]*e; s += n[:, i]*(F(c+d)-F(c-d))/(2*e)
    g = F(c); return (s > .35) & (g > -.36), (s < -.35) & (g < -.32)


def walls(v, f, F):
    """Smallest wall (inner vertex to outward skin) and smallest air gap between facing outward skins."""
    o, i = split(v, f, F); above = v[:, 1] > cover_y()+2; vo = np.unique(f[o]); vo = vo[above[vo]]; vi = np.unique(f[i]); vi = np.setdiff1d(vi[above[vi]], vo); under = np.max([nails.Nail(F, d).inside(v[vi]) for d in fr.DIGITS], 0) > .2; vi = vi[F(v[vi]) < np.where(under, -.45, -.32)]      # pocket walls are not the hand side
    S = measure.Surface(v, f[o]); d = np.abs(S(v[vi])); n = normals(v, f[o]); T = cKDTree(v[vo]); P = T.query_pairs(1.2, output_type='ndarray') if len(vo) < 4e5 else np.empty((0, 2), int); a, b = vo[P[:, 0]], vo[P[:, 1]]
    p = F.parts(v[a])[5] if len(a) else np.array([])                              # the notch between two fingers closes at the web by design
    k = (p > 6) & ((n[a]*n[b]).sum(1) < -.8) & (((v[b]-v[a])*n[a]).sum(1) > 0); g = np.linalg.norm(v[a[k]]-v[b[k]], axis=1) if len(a) else np.array([]); q = g.argmin() if len(g) else 0
    return dict(wall_min_mm=round(float(d.min()), 3), wall_p1_mm=round(float(np.percentile(d, 1)), 3), wall_median_mm=round(float(np.median(d)), 3), wall_min_at=v[vi[d.argmin()]].round(2).tolist(),
        finger_air_gap_min_mm=round(float(g.min()), 3) if len(g) else None, finger_air_gap_at=v[a[k][q]].round(2).tolist() if len(g) else None)


def cover_y(): return sc.shape()['wall']['cuff_y']


def clearance(M, F, hand, shift=(0, 0, 0)):
    """Every hard part against the closed shell body and the nails: smallest gap, and whether anything is outside."""
    names, V, Fa, I = hand; P, J = hw.sample(V, Fa, I); P = P+np.asarray(shift, float); k = P[:, 1] > cover_y()+1; P, J = P[k], J[k]; g = F(P); near = g > -2.2
    S = measure.Surface(*M[SHELL]); d = np.full(len(P), 2.); d[near] = np.minimum(S(P[near]), 2.); out = {}
    q = np.flatnonzero(d < 0); q = q[np.argsort(d[q])][:CONFIRM]                     # every negative is confirmed by ray counting; past the cap it stays negative
    if len(q): hit = measure.inside_by_rays(*M[SHELL], P[q]); d[q[~hit]] *= -1
    for d0 in fr.DIGITS: q = np.flatnonzero(near); e = measure.Surface(*M[f'contour_nail_{d0}'])(P[q]); d[q] = np.minimum(d[q], e)
    o = np.lexsort((d, J)); j = J[o]; first = o[np.r_[True, np.diff(j) > 0]]; ex = np.lexsort((-g, J)); exposed = ex[np.r_[True, np.diff(J[ex]) > 0]]
    for a, b in zip(first, exposed): out[str(names[J[a]])] = dict(gap_mm=round(float(d[a]), 3), at=P[a].round(2).tolist(), covered=bool(g[b] < 0), most_exposed=P[b].round(2).tolist())
    return out, sorted({str(n) for n in names}-set(out))


def enclosed(M, pts):
    """Independent ray check: from each point, rays to both sides, front, back and fingertip end must all meet the cover."""
    s = trimesh.Trimesh(*M[SHELL], process=False).simplify_quadric_decimation(face_count=60000) if len(M[SHELL][1]) > 60000 else trimesh.Trimesh(*M[SHELL], process=False)
    D = np.array([[1., .03, .02], [-1, .02, .03], [.02, .03, 1], [.03, .02, -1], [.02, 1, .03]]); r = np.ones(len(pts), bool)
    for u in D: r &= s.ray.intersects_any(pts, np.repeat(u[None], len(pts), 0))
    return r


def run(path, pose, hand=None):
    M = glb.meshes(path); C = {n: M.pop(n) for n in list(M) if n.startswith(COVER)}; F = fd.Field(pose); names = sorted(M); o = np.cumsum([0]+[len(M[n][0]) for n in names])
    H = names, np.concatenate([M[n][0] for n in names]), np.concatenate([M[n][1]+o[i] for i, n in enumerate(names)]), np.concatenate([np.full(len(M[n][1]), i) for i, n in enumerate(names)])
    r = dict(pose=pose, hard_parts=len(names), solids={n: solidity(*m) for n, m in C.items()}, curves=curves(C, F), walls=walls(*C[SHELL], F)); S0 = cover.solid(*C[SHELL]); r['nail_in_knit_mm3'] = {n: round(float((S0 ^ cover.solid(*m)).volume()), 5) for n, m in C.items() if n != SHELL}; gap, out = clearance(C, F, H); r['parts_outside_cuff_only'] = out
    t = sorted(gap.items(), key=lambda q: q[1]['gap_mm']); r['tightest'] = [dict(part=n, **q) for n, q in t[:12]]; r['min_gap_mm'] = t[0][1]['gap_mm']; r['uncovered'] = [n for n, q in gap.items() if not q['covered']]; r['gap_by_part_mm'] = {n: q['gap_mm'] for n, q in sorted(gap.items())}
    e = enclosed(C, np.array([q['most_exposed'] for q in gap.values()])); r['ray_open'] = [n for n, k in zip(gap, e) if not k]
    if hand: S = glb.meshes(hand); r['hand_unchanged'] = sorted(S) == names and all(np.array_equal(S[n][0], M[n][0]) and np.array_equal(S[n][1], M[n][1]) for n in names)
    c2, _ = clearance(C, F, H, (0, 0, 1.)); r['control_hand_raised_1mm'] = dict(min_gap_mm=min(q['gap_mm'] for q in c2.values()), rejected=min(q['gap_mm'] for q in c2.values()) <= 0)
    r['crossing'] = {n: crossing.report(*m) for n, m in C.items()}; w = crossing.control(*C[SHELL]); k3 = crossing.report(*w); s3 = solidity(*w)
    r['control_corner_through_wall'] = dict(crossing_pairs=k3['crossing_pairs'], deepest_mm=k3['deepest_mm'], passes_solidity=solid_ok(s3), rejected=k3['crossing_pairs'] > 0)
    k2 = curves(C, F, .5); r['control_curve_raised_half_mm'] = dict(max_mm=max(q['black_max_mm'] for q in k2.values()), rejected=any(q['black_max_mm'] > CURVE_LIMIT for q in k2.values()))
    r['checks'] = dict(no_self_crossing=not any(q['crossing_pairs'] for q in r['crossing'].values()), closed_solids=all(map(solid_ok, r['solids'].values())), genus_zero=all(s['genus'] == 0 for s in r['solids'].values()), nails_clear_of_knit=max(r['nail_in_knit_mm3'].values()) < 1e-3, hard_parts_399=len(names) == 399, hand_unchanged=r.get('hand_unchanged'), hard_parts_clear=r['min_gap_mm'] > 0, hard_parts_covered=not r['uncovered'],
        curves_within_limit=all(max(q['black_max_mm'], q['nail_max_mm']) <= CURVE_LIMIT for q in r['curves'].values()), fingers_apart=(r['walls']['finger_air_gap_min_mm'] or 9) > .1, controls_rejected=r['control_corner_through_wall']['rejected'] and r['control_hand_raised_1mm']['rejected'] and r['control_curve_raised_half_mm']['rejected'])
    return r


if __name__ == '__main__':
    p = argparse.ArgumentParser(); p.add_argument('glb'); p.add_argument('pose'); p.add_argument('--hand'); p.add_argument('--json'); a = p.parse_args(); r = run(a.glb, a.pose, a.hand)
    if a.json: open(a.json, 'w').write(json.dumps(r, indent=1)+'\n')
    print(json.dumps({k: r[k] for k in ('pose', 'checks', 'solids', 'curves', 'walls', 'nail_in_knit_mm3', 'min_gap_mm', 'uncovered', 'ray_open', 'parts_outside_cuff_only', 'control_hand_raised_1mm', 'control_curve_raised_half_mm', 'control_corner_through_wall')})); print({n: (q['crossing_pairs'], q['folds'], q['sharpest_folds'][:3]) for n, q in r['crossing'].items()}); print([(t['part'], t['gap_mm'], t['at']) for t in r['tightest']]); sys.exit(any(v is False for v in r['checks'].values()))
