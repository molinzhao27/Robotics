"""Check an exported kit against the original glove STL, without using the code that made it.

    python -m qualification.seam_pattern.verify KIT_DIR --glove-stl balanced_glove.stl --nail-dir DIR --rest-stl REST/balanced_glove.stl

Reads the JSON, the net, the SVG, the DXF and the PDFs. Every number is measured again here.
Nothing in this file imports `seams`, `flatten`, `pattern` or `render`.
"""
from __future__ import annotations

import argparse
import hashlib
import heapq
import json
import re
import sys
from pathlib import Path

import numpy as np
import trimesh
from scipy.sparse import csr_matrix
from scipy.sparse.csgraph import dijkstra
from scipy.spatial import ConvexHull, cKDTree
from shapely import LineString, Point, Polygon, STRtree, box, contains_properly, linestrings, prepare

LIMITS = dict(skin_gap_mm=.05, area_missing_pct=.1, piece_area_pct=5., mark_mm=2., walk_mm=2., join_pct=3., curve_pct=3., print_mm=.05,
              lap_mm=1.5, lap_to_nail_mm=.3, relief_stop_mm=.6, relief_apart_mm=1.4, lap_misfit_pct=20., uncut_band_pct=30., snip_opens_mm=3., undeclared_ease_pct=3.5, ease_pct=8.,
              junction_mm=.5, flap_mm=6., flap_high_mm=7., slit_lap_mm=2.5, relaxed_pct=0., above_opening_pct=15., opening_60deg_pct=25., margin_mm=6.35, worn_long_pct=2., relief_mouths_mm=2.5, bar_mm=2.5, cord_end_mm=55., lap_wire_mm=1., cord_joint_mm=.2)
STRAIGHT_LOOP = 350.             # mm, the loop when the thumb stands straight out: 333 to 338 on the bare hand by two methods, plus 3 %, rounded up
LOOP_ALLOWANCE = 1.03
WIDE_FLAP_TO = 45.               # Y on the hand. Above it the thumb opening runs beside loose wires, where only the lap of a sewn seam has room
LEAST_LOOP = 300.                # mm, relaxed unpowered hand, over the whole thumb and not only its base: 289.4 plus 3 %, rounded up. A larger measured loop counts instead


def _skin(path):
    """Outer wall of the glove: of the triangles left after the hem ring goes, the group a ray from outside hits first."""
    m = trimesh.load_mesh(str(path), process=True)
    y = m.triangles[:, :, 1]
    ring = y.max(1) < y.min() + .05
    f = m.faces[~ring]
    lab = trimesh.graph.connected_component_labels(trimesh.graph.face_adjacency(f), node_count=len(f))
    top = m.vertices[f].mean(1)[:, 2].argmax()               # highest point of the back of the hand is on the outside
    return trimesh.Trimesh(m.vertices, f[lab == lab[top]], process=False)


def _nearest(X, F, tree, q, k=24):
    """Closest triangle, weights in it and distance. Doubtful points are searched again much wider."""
    i = tree.query(q, k=min(k, len(F)))[1]
    n, k = i.shape
    T = X[F[i.ravel()]]
    if T.shape[2] == 2:
        T, q = np.dstack([T, np.zeros(T.shape[:2])]), np.c_[q, np.zeros(len(q))]
    Q = np.repeat(q, k, axis=0)
    c = trimesh.triangles.closest_point(T, Q)
    d = np.linalg.norm(c - Q, axis=1).reshape(n, k)
    j = d.argmin(1) + np.arange(n) * k
    f, b, d = F[i.ravel()[j]], np.nan_to_num(trimesh.triangles.points_to_barycentric(T[j], c[j]), nan=1 / 3), d.ravel()[j]
    far = d > .005
    if k == 24 and far.any():
        f[far], b[far], d[far] = _nearest(X, F, tree, q[far][:, :X.shape[1]], 400)
    return f, b, d


def _along(line, s):
    """Points at distances s along an open polyline."""
    d = np.r_[0, np.cumsum(np.linalg.norm(np.diff(line, axis=0), axis=1))]
    return np.stack([np.interp(s, d, c) for c in line.T], axis=1)


def _edge(piece, name):
    """One seam cut out of the printed stitch line, in the piece's own direction."""
    P = np.array(piece['stitch'])
    P = np.vstack([P, P[:1]])
    d = np.r_[0, np.cumsum(np.linalg.norm(np.diff(P, axis=0), axis=1))]
    a, b = piece['edges'][name]
    b = min(b, d[-1])
    return _along(P, np.r_[a, d[(d > a + 1e-6) & (d < b - 1e-6)], b])


def _out(line):
    """Unit vector to the right of a line, smoothed over 3 mm: outward for a piece listed with its cloth on the left."""
    k = np.hanning(9)[1:-1]
    p = np.vstack([np.repeat(line[:1], 3, 0), line, np.repeat(line[-1:], 3, 0)])
    t = np.gradient(np.stack([np.convolve(c, k / k.sum(), 'valid') for c in p.T], axis=1), axis=0)
    return np.c_[t[:, 1], -t[:, 0]] / np.maximum(np.linalg.norm(t, axis=1, keepdims=True), 1e-9)


def _lap_widths(line, cut):
    """Cloth outside a stitch edge, measured straight out from it to the cutting line."""
    ring, n = LineString([*cut, cut[0]]), _out(line)
    w = []
    for q, d in zip(line, n):
        hit = ring.intersection(LineString([q - .1 * d, q + 14. * d]))
        w.append(max(hit.distance(Point(q - .1 * d)) - .1, 0.) if not hit.is_empty else 0.)
    return np.array(w)


def _round_length(V, F, X, y):
    """Length in X (flat or on the hand) of the line at height y through triangles F."""
    h = V[F][:, :, 1] - y
    F, h = F[(h.min(1) < 0) & (h.max(1) > 0)], h[(h.min(1) < 0) & (h.max(1) > 0)]
    alone = np.where((h > 0).sum(1) == 1, h.argmax(1), h.argmin(1))
    r, ends = np.arange(len(F)), []
    for step in (1, 2):
        o = (alone + step) % 3
        a, b = h[r, alone], h[r, o]
        ends.append(X[F[r, alone]] + (a / (a - b))[:, None] * (X[F[r, o]] - X[F[r, alone]]))
    return float(np.linalg.norm(ends[0] - ends[1], axis=1).sum())


def _len(p):
    return float(np.linalg.norm(np.diff(p, axis=0), axis=1).sum())


def _match(A, B):
    """Largest distance between two drawings of one outline after the best turn and shift. No scaling, no mirroring."""
    A, B = np.asarray(A, float), np.asarray(B, float)
    if len(A) != len(B):
        return 1e9
    return float(np.linalg.norm(_onto(A, B)(A) - B, axis=1).max())


def _onto(A, B):
    """The turn and shift that lays outline A on outline B."""
    a, b = A - A.mean(0), B - B.mean(0)
    H = a.T @ b
    t = np.arctan2(H[0, 1] - H[1, 0], H[0, 0] + H[1, 1])
    R = np.array([[np.cos(t), np.sin(t)], [-np.sin(t), np.cos(t)]])
    return lambda x: (np.asarray(x, float) - A.mean(0)) @ R + B.mean(0)


def _kit_number(data):
    """Worked out again from the pieces, so a sheet of another kit, or a changed piece, shows."""
    text = json.dumps([[n, p['cut'], p['holes'], p['relief'], p['stitch'], p.get('cord')] for n, p in data['pieces'].items()])
    return hashlib.sha256(text.encode()).hexdigest()[:10]


def _black(doc):
    """Closed and open black lines of each PDF page, in mm with Y up."""
    out = []
    for page in doc:
        shut, open_ = [], []
        for g in page.get_drawings():
            if not g['color'] or max(g['color']) > .05:
                continue
            q = [i for i in g['items'] if i[0] == 'l']
            if q:
                pts = np.array([[i[1].x, -i[1].y] for i in q] + [[q[-1][2].x, -q[-1][2].y]]) * 25.4 / 72
            else:
                r = g['rect']
                pts = np.array([[r.x0, -r.y1], [r.x1, -r.y1], [r.x1, -r.y0], [r.x0, -r.y0]]) * 25.4 / 72
            if len(q) <= 2 and q and np.linalg.norm(pts[0] - pts[-1]) > .1:
                open_.append(pts)
            else:
                shut.append(pts[:-1] if np.linalg.norm(pts[0] - pts[-1]) < .002 else pts)
        out.append((shut, open_))
    return out


def _same_cuts(one, two):
    """Largest distance between two sets of cut lines, piece by piece, with the relief cuts and holes that belong to each.

    Both are lists of sheets, each (closed lines, open lines). A piece may lie elsewhere, but it may not be scaled, mirrored or changed.
    """
    def pieces(sheets):
        out = []
        for shut, open_ in sheets:
            P = [Polygon(q) for q in shut]
            for i, (q, p) in enumerate(zip(shut, P)):
                if any(j != i and o.contains(p.representative_point()) and o.area > p.area for j, o in enumerate(P)):
                    continue                                 # a hole, not a piece
                own = [r for r, o in zip(shut, P) if o.area < p.area and p.contains(o.representative_point())]
                out.append((q, sorted([*own, *(r for r in open_ if p.buffer(.05).contains(LineString(r)))], key=len)))
        return out
    A, B = pieces(one), pieces(two)
    if len(A) != len(B):
        return 1e9
    worst, free = 0., list(range(len(B)))
    for q, inner in A:
        if not free:
            return 1e9
        j = min(free, key=lambda j: _match(q, B[j][0]))
        free.remove(j)
        worst = max(worst, _match(q, B[j][0]))
        if worst > 1. or len(inner) != len(B[j][1]):
            return 1e9
        move, rest = _onto(q, B[j][0]), list(B[j][1])
        for r in inner:                                      # each inner line needs a partner in the same place
            far = [max(LineString(move(r)).hausdorff_distance(LineString(x)), 1e9 * (len(r) != len(x))) for x in rest]
            worst = max(worst, min(far))
            rest.pop(int(np.argmin(far)))
    return float(worst)


def loop_over_thumb(stl, pose='rest', along=3., turns=range(-64, 65, 8), tilts=range(-54, 55, 9)):
    """Shortest closed line of cloth that can travel over the whole thumb, from its tip to the wrist openings, fingers and palm inside.

    At each station along the thumb a flat loop may turn and tilt. Between stations it may only move to a neighbouring
    turn and tilt, so the answer is the tightest place on the easiest way, not the least loop at one chosen place.
    Returns that length, its distance from the thumb tip and the least loop at every station.
    """
    from slim import profile
    m, T, L = _skin(stl), profile.frames(pose), profile.lengths('thumb')
    _, first, inv = np.unique(np.round(m.vertices / .8).astype(int), axis=0, return_index=True, return_inverse=True)      # 0.8 mm is fine enough for a girth
    inv = inv.ravel()
    V = np.stack([np.bincount(inv, c) for c in m.vertices.T], axis=1) / np.bincount(inv)[:, None]
    E = np.unique(np.sort(inv[m.edges_unique], axis=1), axis=0)
    E = E[E[:, 0] != E[:, 1]]
    base, end = T['thumb_mcp'], T['thumb_ip']
    way = np.array([end[:3, 3] + end[:3, 1] * (L[2] - 1.), end[:3, 3], base[:3, 3], base[:3, 3] + [4., -14., 0.]])
    at = np.arange(0., _len(way) + .1, along)
    far = T['little_mcp'][0, 3] - 2.                          # the loop holds the whole hand, not the thumb alone
    G = np.full((len(at), len(turns), len(tilts)), np.inf)
    for i, c in enumerate(_along(way, at)):
        for j, a in enumerate(np.radians(turns)):
            for k, t in enumerate(np.radians(tilts)):
                n = np.array([np.sin(a) * np.cos(t), np.cos(a) * np.cos(t), np.sin(t)])
                h = (V - c) @ n
                p, q = h[E[:, 0]], h[E[:, 1]]
                hit = p * q < 0
                w = (p[hit] / (p[hit] - q[hit]))[:, None]
                x = V[E[hit, 0]] * (1 - w) + V[E[hit, 1]] * w
                if len(x) > 20 and x[:, 0].max() > far:
                    u = np.cross(n, [0., 0., 1.])
                    u /= np.linalg.norm(u)
                    G[i, j, k] = ConvexHull(np.c_[x @ u, x @ np.cross(n, u)]).area
    best, heap = np.full(G.shape, np.inf), []
    for j, k in np.ndindex(G.shape[1:]):
        best[0, j, k] = G[0, j, k]
        heapq.heappush(heap, (G[0, j, k], 0, j, k, 0))
    while heap:
        c, i, j, k, worst = heapq.heappop(heap)
        if c > best[i, j, k]:
            continue
        if i == len(at) - 1:
            return float(c), float(at[worst]), {round(float(s), 1): round(float(g.min()), 1) for s, g in zip(at, G)}
        for d in np.ndindex(3, 3, 3):
            q = (i + d[0] - 1, j + d[1] - 1, k + d[2] - 1)
            if all(0 <= x < y for x, y in zip(q, G.shape)) and max(c, G[q]) < best[q] - 1e-9:
                best[q] = max(c, G[q])
                heapq.heappush(heap, (best[q], *q, q[0] if G[q] > c else worst))
    raise ValueError('No loop can travel over this thumb')


def verify(kit_dir, glove_stl, nail_dir=None, data=None, net=None, samples=30000, prints=True, rest_stl=None) -> dict:
    """Measured values and a list of failures. `data` and `net` replace the files, for planted faults."""
    kit_dir = Path(kit_dir)
    if data is None:
        data = json.loads(next(kit_dir.glob('*_data.json')).read_text())
    if net is None:
        with np.load(next(kit_dir.glob('*_net.npz'))) as z:
            net = {k: z[k] for k in z.files}
    bad, out = [], {}

    def gate(name, value, ok):
        out[name] = value
        if not ok:
            bad.append(f'{name}: {value}')

    L = LIMITS
    skin = _skin(glove_stl)
    gate('stl_is_the_one_named', data['source_stl_sha256'] == hashlib.sha256(Path(glove_stl).read_bytes()).hexdigest(), data['source_stl_sha256'] == hashlib.sha256(Path(glove_stl).read_bytes()).hexdigest())
    V, F, lab = net['hand'], net['faces'], net['panel']
    names = [str(n) for n in net['names']]

    # 1. The net is the whole skin, once.
    m = trimesh.Trimesh(V, F, process=False)
    e = np.sort(F[:, [0, 1, 1, 2, 2, 0]].reshape(-1, 2), axis=1)
    _, count = np.unique(e, axis=0, return_counts=True)
    gate('edges_shared_by_more_than_two_triangles', int((count > 2).sum()), not (count > 2).any())
    gate('net_is_one_sheet_like_the_skin', [int(m.euler_number), int(skin.euler_number)], m.euler_number == skin.euler_number == 1)
    miss = 100 * abs(m.area / skin.area - 1)
    gate('net_area_against_skin_pct', round(miss, 4), miss < L['area_missing_pct'])
    p, _ = trimesh.sample.sample_surface(skin, samples, seed=3)
    tree = cKDTree(V[F].mean(1))
    f, b, d = _nearest(V, F, tree, p)
    gate('skin_point_farthest_from_a_piece_mm', round(float(d.max()), 4), d.max() < L['skin_gap_mm'])
    gate('triangles_without_a_piece', int(((lab < 0) | (lab >= len(names))).sum()), bool(((lab >= 0) & (lab < len(names))).all()))

    # 2. Each piece lies flat once: no fold, no overlap, and the printed stitch line is its edge.
    panel, wanted = {}, {}
    ease = data['ease_circumferential'] * data['ease_axial']
    for k, n in enumerate(names):
        t = lab == k
        ids, g = np.unique(F[t], return_inverse=True)
        g = g.reshape(-1, 3)
        U = net['flat'][net['flat_start'][k]:net['flat_start'][k + 1]]
        panel[n] = dict(V=V[ids], F=g, U=U, tree=cKDTree(U[g].mean(1)))
        a, c = U[g[:, 1]] - U[g[:, 0]], U[g[:, 2]] - U[g[:, 0]]
        area = (a[:, 0] * c[:, 1] - a[:, 1] * c[:, 0]) / 2
        wanted[n] = 100 * (Polygon(data['pieces'][n]['stitch']).area / (trimesh.triangles.area(V[ids][g]).sum() * ease) - 1)
        P = Polygon(data['pieces'][n]['stitch'])
        gate(f'{n}: folded area mm2', round(float(-area[area < 0].sum()), 4), -area[area < 0].sum() < .05)
        gate(f'{n}: printed area against net pct', round(100 * (P.area / area.sum() - 1), 3), P.is_valid and abs(P.area / area.sum() - 1) < .01)
        cut = Polygon(data['pieces'][n]['cut'])
        gate(f'{n}: cutting line leaves cloth outside the stitch line', bool(cut.buffer(.05).contains(P)), cut.is_valid and cut.buffer(.05).contains(P))
    gate('piece_area_against_eased_skin_pct', {n: round(v, 2) for n, v in wanted.items()}, max(abs(v) for v in wanted.values()) < L['piece_area_pct'])

    def lift(n, q):
        P = panel[n]
        f, b, d = _nearest(P['U'], P['F'], P['tree'], np.asarray(q, float))
        return np.einsum('ij,ijk->ik', b, P['V'][f]), d

    # 3. Seams: walk both printed edges between the same marks and compare the points of the hand under them.
    walk, joins, curve, marks, worn = {}, {}, {}, 0., []
    pairs, segments, line3 = {}, [], {}
    for a, b, direction, _ in data['seam_graph']['joins'] + data['seam_graph'].get('flaps', []):
        (pa, sa), (pb, sb) = a.split('.'), b.split('.')
        A, B = _edge(data['pieces'][pa], sa), _edge(data['pieces'][pb], sb)
        B = B[::-1] if direction == 'start-end' else B
        stops = []
        for line, pc in ((A, pa), (B, pb)):
            q = {k: np.array(xy) for k, xy, _ in data['pieces'][pc]['marks'] if k.split('.')[0] == sa}
            at = {}
            for k, x in q.items():
                g = LineString(line).project(Point(x))
                at[k] = g
                if np.linalg.norm(_along(line, [g])[0] - x) > .3:
                    bad.append(f'mark {k} on {pc} is off its seam')
            stops.append(at)
        if set(stops[0]) != set(stops[1]) or not stops[0]:
            bad.append(f'{sa}: the two pieces do not carry the same marks')
            continue
        order = sorted(stops[0], key=stops[0].get)
        if order != sorted(stops[1], key=stops[1].get):
            bad.append(f'{sa}: marks run in opposite order')
        ka, kb = ([0., *(s[k] for k in order), _len(l)] for s, l in zip(stops, (A, B)))
        pairs[sa] = (pa, A, ka, pb, B, kb)
        for i, (x, y) in enumerate(zip(np.diff(ka), np.diff(kb))):
            segments.append((sa, ['end', *order, 'end'][i:i + 2], pa if x > y else pb, abs(x - y), 100 * abs(x - y) / min(x, y)))
        u = np.linspace(0, len(order) + 1, 40 * (len(order) + 1) + 1)
        P3, Q3 = (lift(n, _along(l, np.interp(u, np.arange(len(k)), k)))[0] for n, l, k in ((pa, A, ka), (pb, B, kb)))
        gap = np.linalg.norm(P3 - Q3, axis=1)
        walk[sa] = round(float(gap.max()), 2)
        marks = max(marks, float(gap[40:-1:40].max()))
        joins[sa] = round(100 * abs(_len(A) - _len(B)) / min(_len(A), _len(B)), 2)
        mid = (P3 + Q3) / 2
        t = np.gradient(mid, axis=0)
        off = trimesh.proximity.closest_point(skin, mid)[1]      # exact: the STL can have triangles far longer than a search by their centres reaches
        if off.max() > .5:
            bad.append(f'{sa}: seam leaves the skin by {off.max():.2f} mm')
        steps = np.linalg.norm(np.diff(mid, axis=0), axis=1)
        for i in range(len(order) + 1):                      # an edge longer than the hand under it stays loose when worn
            for pc, k in ((pa, ka), (pb, kb)):
                worn.append((round(float(100 * ((k[i + 1] - k[i]) / steps[40 * i:40 * i + 40].sum() - 1)), 1), f'{pc} {sa} {["end", *order, "end"][i]} to {["end", *order, "end"][i + 1]}'))
        s = _len(mid)
        line3[sa] = (np.array([_len(A), _len(B)]), s)
    gate('seam_points_apart_on_the_hand_mm', walk, max(walk.values()) < L['walk_mm'])
    gate('marks_apart_on_the_hand_mm', round(marks, 2), marks < L['mark_mm'])
    sewn = {j[0].split('.')[1] for j in data['seam_graph']['joins']}
    # Only what is sewn can take up a difference, so the limits hold for each sewn seam alone. An opening is not sewn and evens out nothing.
    gate('sewn_edges_differ_pct', {k: v for k, v in joins.items() if k in sewn}, max(v for k, v in joins.items() if k in sewn) < L['join_pct'])
    worn = max((w for w in worn if w[1].split()[1] in sewn), default=(99., 'no seam'))
    gate('edge_longer_than_the_hand_when_worn_pct', list(worn), worn[0] < L['worn_long_pct'])
    alone = {k: (l, s) for k, (l, s) in line3.items() if k in sewn}
    for k in [k for k in line3 if k[0] == 'E' and 'S' + k[1:] in line3]:
        (a, s), (b, t) = line3.pop(k), line3['S' + k[1:]]
        line3['S' + k[1:]] = (a + b, s + t)
    joins = {k: round(float(100 * abs(l[0] - l[1]) / min(l)), 2) for k, (l, _) in line3.items()}
    for k, (l, s) in [*line3.items(), *((f'{k} sewn part', v) for k, v in alone.items() if k in line3 and v[1] != line3[k][1])]:
        lo, hi = s * data['ease_circumferential'], s * data['ease_axial']      # all round and all along the digit
        curve[k] = [round(100 * (x / (hi if x > hi else min(max(x, lo), hi)) - 1), 2) for x in l.tolist()]
    gate('joined_edges_differ_pct', joins, max(joins.values()) < L['join_pct'])
    gate('edge_outside_its_eased_curve_pct', curve, max(abs(x) for v in curve.values() for x in v) < L['curve_pct'])

    # 4. Right hand, printed face outside.
    up = {n: np.cross(p['V'][p['F'][:, 1]] - p['V'][p['F'][:, 0]], p['V'][p['F'][:, 2]] - p['V'][p['F'][:, 0]]).sum(0) for n, p in panel.items()}
    c = trimesh.Trimesh(skin.vertices, skin.faces, process=False)
    out_ok = c.face_normals[c.triangles_center[:, 2].argmax(), 2] > 0
    for n, sign in (('BACK', 1), ('PALM', -1)):
        P = panel[n]
        thumb = P['U'][P['V'][:, 0].argmin(), 0] < P['U'][P['V'][:, 0].argmax(), 0]       # the thumb is at -X on a right hand
        ok = bool(out_ok and up[n][2] * sign > 0 and thumb == (sign > 0))
        gate(f'{n}: right hand seen from outside', ok, ok)

    # 5. Nails sit on one layer of BACK.
    if nail_dir:
        from slim import profile
        frames = profile.frames('neutral')
        P = panel['BACK']
        t3 = cKDTree(P['V'][P['F']].mean(1))
        edge = LineString(np.vstack([data['pieces']['BACK']['stitch'], data['pieces']['BACK']['stitch'][:1]]))
        inside = Polygon(data['pieces']['BACK']['stitch'])
        room, nails = {}, {}
        for f in sorted(Path(nail_dir).glob('balanced_*_nail.stl')):
            d = f.stem.split('_')[1]
            T = frames[f'{d}_{"ip" if d == "thumb" else "dip"}']
            q = trimesh.load_mesh(str(f)).vertices @ T[:3, :3].T + T[:3, 3]
            g, b, dist = _nearest(P['V'], P['F'], t3, q)
            on = np.einsum('ij,ijk->ik', b, P['U'][g])[dist < 1.2]
            hull = Polygon(on).convex_hull if len(on) < 4 else Polygon(np.array(trimesh.points.PointCloud(np.c_[on, np.zeros(len(on))]).vertices)[:, :2]).convex_hull
            nails[d] = hull
            room[d] = round(float(hull.distance(edge)) if inside.contains(hull) else -1., 2)
        gate('nail_to_nearest_stitch_mm', room, len(room) == 5 and min(room.values()) > .5)

    else:
        nails = {d: Polygon(q) for d, q in data['pieces']['BACK']['nails'].items()}

    _sewing(data, pairs, segments, nails, lift, gate)
    _entry(data, net, names, pairs, lift, gate, rest_stl)
    _wires(data, pairs, lift, gate)

    # 9. What is printed is what was checked.
    if prints:
        cuts = {n: np.array(q['cut']) for n, q in data['pieces'].items()}
        number = f'Kit {_kit_number(data)}'
        gate('kit_number', [data.get('kit_id'), number], number == f'Kit {data.get("kit_id")}')
        table, pdfs = None, sorted(kit_dir.glob('*.pdf'))
        gate('dxf_files_beside_the_pdfs', len(list(kit_dir.glob('*.dxf'))), len(list(kit_dir.glob('*.dxf'))) == bool(pdfs))
        for f in kit_dir.glob('*.dxf'):
            import ezdxf
            dxf = ezdxf.readfile(str(f))
            lines = {n: [(np.array([q[:2] for q in e.get_points()]), e.closed) for e in dxf.modelspace().query(f'LWPOLYLINE[layer=="{n}"]')] for n in ('CUT', 'RELIEF')}
            table = [([q for q, shut in lines['CUT'] if shut], [q for q, _ in lines['RELIEF']])]
            gate(f'{f.name}: drawn in mm', int(dxf.header.get('$INSUNITS', 0)), dxf.header.get('$INSUNITS') == 4)
            gate(f'{f.name}: carries the kit number', *[any(e.dxf.text == number for e in dxf.modelspace().query('TEXT'))] * 2)
            worst = {n: round(min((_match(q, d) for d in table[0][0]), default=1e9), 4) for n, q in cuts.items()}
            gate(f'{f.name}: worst outline error mm', max(worst.values()), max(worst.values()) < L['print_mm'])
        for f in sorted(kit_dir.glob('*.svg')):
            text = f.read_text()
            gate(f'{f.name}: carries the kit number', *[f'>{number}<' in text] * 2)
            head = re.search(r'width="([\d.]+)mm" height="([\d.]+)mm" viewBox="0 0 ([\d.]+) ([\d.]+)"', text)
            gate(f'{f.name}: 1 unit is 1 mm', bool(head and head[1] == head[3] and head[2] == head[4]), bool(head and head[1] == head[3] and head[2] == head[4]))
            drawn = [np.array([[float(v) for v in xy.split()] for xy in d.split('L')]) * [1, -1] for d in re.findall(r'<path d="M([^"Z]+)Z" class="cut"', text)]
            worst = {n: round(min((_match(q, d) for d in drawn), default=1e9), 4) for n, q in cuts.items()}
            gate(f'{f.name}: worst outline error mm', max(worst.values()), max(worst.values()) < L['print_mm'])
        for f in sorted(kit_dir.glob('*.pdf')):
            import pymupdf
            with pymupdf.open(str(f)) as doc:
                _ink(f.name, doc, data, gate)
                _sheets(f.name, doc, data, number, gate)
                if table:
                    apart = _same_cuts(table, _black(doc))
                    gate(f'{f.name}: cut lines against the DXF mm', round(apart, 4), apart < L['print_mm'])
                drawn, squares = [], []
                for page in doc:
                    for g in page.get_drawings():
                        pts = [i[1] for i in g['items'] if i[0] == 'l']
                        q = np.array([[p.x, -p.y] for p in pts]) * 25.4 / 72 if pts else None
                        if q is None and g['items'][0][0] in ('re', 'qu'):
                            r = g['rect']
                            q = np.array([[r.x0, -r.y1], [r.x1, -r.y1], [r.x1, -r.y0], [r.x0, -r.y0]]) * 25.4 / 72
                        if q is not None and len(q) >= 4:
                            drawn.append(q)
                            if len(q) == 4 and any(abs(np.ptp(q[:, 0]) - s) < .02 and abs(np.ptp(q[:, 1]) - s) < .02 for s in (50, 40, 30)):
                                squares.append(1)
                worst = {}
                for n, q in cuts.items():
                    fits = [_match(q, x) for d in drawn for x in ([d] if len(d) == len(q) else [d[:-1]] if len(d) == len(q) + 1 else [])]
                    worst[n] = round(min(fits, default=1e9), 4)
                gate(f'{f.name}: worst outline error mm', max(worst.values()), max(worst.values()) < L['print_mm'])
                gate(f'{f.name}: pages with a scale square', len(squares), len(squares) == doc.page_count - 1)
    return dict(passed=not bad, failures=bad, limits=L, measured=out)


def _sewing(data, pairs, segments, nails, lift, gate):
    """6. Can each lap be sewn, does it lie flat, is it clear of the nails. 7. Local easing and junctions."""
    L, P = LIMITS, data['pieces']
    points = {n: [(k, kind, np.array(q)) for k, kind, q, _ in p.get('points', [])] for n, p in P.items()}
    least, double, nail, misfit, band, stops, opens = {}, {}, {}, {}, {}, [], 0.
    for s, (pa, A, ka, pb, B, kb) in pairs.items():
        u = np.linspace(0, len(ka) - 1, int(max(_len(A), _len(B)) / .5) + 1)
        a, b = _along(A, np.interp(u, np.arange(len(ka)), ka)), _along(B, np.interp(u, np.arange(len(kb)), kb))
        wa, wb = _lap_widths(a, P[pa]['cut']), _lap_widths(b[::-1], P[pb]['cut'])[::-1]
        turn = [q for n, line in ((pa, a), (pb, b)) for _, kind, q in points[n] if kind == 'switch' and np.linalg.norm(line - q, axis=1).min() < .3]
        at = np.r_[0, np.cumsum(np.linalg.norm(np.diff(a, axis=0), axis=1))]
        ok = (at > 1.) & (at < at[-1] - 1.) & np.all([np.linalg.norm(a - q, axis=1) > 1. for q in turn[:1]] or [at > -1], axis=0)
        least[s] = round(float(np.maximum(wa, wb)[ok].min()), 2)
        double[s] = round(float(np.minimum(wa, wb)[ok].max()), 2)
        if pa == 'BACK' and (wb > .1).any():                 # cloth of the other piece that lies under BACK
            d = min(((N.distance(Point(q)) - w, t) for t, N in nails.items() for q, w in zip(a, wb) if w > .1), default=(99., ''))
            nail[s] = round(float(d[0]), 2)
        for n, line, other, w in ((pa, a, b, wa), (pb, b[::-1], a[::-1], wb[::-1])):
            on = np.flatnonzero(w > .5)
            if len(on) < 8 or s[0] == 'E':
                continue
            q, o, w = line[on[0]:on[-1] + 1], other[on[0]:on[-1] + 1], w[on[0]:on[-1] + 1]
            smooth = lambda x: np.stack([np.convolve(np.pad(c, 3, mode='edge'), np.ones(7) / 7, 'valid') for c in x.T], axis=1)
            seg = lambda x, v: np.linalg.norm(np.diff(smooth(x) + np.reshape(v, (-1, 1)) * _out(x), axis=0), axis=1)
            own, upper = seg(q, w), seg(o, w)
            notch, snip, deep = np.zeros(len(own)), np.zeros(len(own)), 1.
            for kind, c in P[n].get('relief', []):
                c = np.array(c)
                i = np.linalg.norm(q - c[1], axis=1).argmin()
                if np.linalg.norm(q[i] - c[1]) > 2.:
                    continue
                deep = float(LineString(q).distance(Point(c[1])))
                stops.append(deep)
                if kind == 'notch':
                    notch[min(i, len(own) - 1)] += np.linalg.norm(c[0] - c[2])
                else:
                    snip[min(i, len(own) - 1)] += 1
            k = min(24, len(own))                            # any 12 mm of the lap
            run = lambda x: np.convolve(x, np.ones(k), 'valid')
            long = run(own - notch - upper) / run(upper)
            short = (run(upper - own) - L['snip_opens_mm'] * run(snip)) / run(own)
            misfit[f'{n}.{s}'] = [round(100 * float(short.max()), 1), round(100 * float(long.max()), 1)]
            near = seg(o, deep), seg(q, deep)
            band[f'{n}.{s}'] = round(100 * float((run(near[0]) / run(near[1])).max() - 1), 1)
            if snip.any():
                opens = max(opens, float((upper - own).sum() / snip.sum()))
    gate('least_lap_mm', least, min(least.values()) >= L['lap_mm'])
    gate('laps_on_both_pieces_mm', double, max(double.values()) < .1)
    gate('lap_edge_to_nail_mm', nail, not nail or min(nail.values()) > L['lap_to_nail_mm'])
    gate('lap_edge_short_and_long_after_relief_pct', misfit, max(max(v) for v in misfit.values()) < L['lap_misfit_pct'])
    gate('stretch_of_uncut_band_pct', band, max(band.values()) < L['uncut_band_pct'])
    gate('relief_cuts_stop_before_stitch_mm', [len(stops), round(min(stops, default=0.), 2)], bool(stops) and min(stops) > L['relief_stop_mm'])
    apart = min((np.linalg.norm(np.subtract(a[1][1], b[1][1])) for p in P.values() for i, a in enumerate(p.get('relief', [])) for b in p['relief'][i + 1:]), default=99.)
    gate('relief_cuts_least_distance_apart_mm', round(float(apart), 2), apart > L['relief_apart_mm'])
    mouths = []                                              # cloth left between two cuts at the outer edge, where it can curl or fray
    for n, p in P.items():
        ring = LineString([*p['cut'], p['cut'][0]])
        cuts = sorted(sorted(ring.project(Point(c[i])) for i in ((0, 2) if k == 'notch' else (0, 0))) for k, c in p.get('relief', []))
        cuts = [c if c[1] - c[0] < ring.length / 2 else c[::-1] for c in cuts]
        mouths += [((b[0] - a[1]) % ring.length, n) for a, b in zip(cuts, cuts[1:] + cuts[:1]) if len(cuts) > 1]
    mouths = min(mouths, default=(99., ''))
    gate('cloth_between_relief_cuts_at_the_edge_mm', [round(float(mouths[0]), 2), mouths[1]], mouths[0] >= L['relief_mouths_mm'])
    gate('one_snip_opens_mm', round(opens, 2), opens < L['snip_opens_mm'])
    loose = [f'{n}: {k}' for n, p in P.items() for k, c in p.get('relief', [])
             if max(LineString([*p['cut'], p['cut'][0]]).distance(Point(c[i])) for i in ((0, 2) if k == 'notch' else (0,))) > .05
             or not Polygon(p['cut']).contains(Point(c[1])) or Polygon(p['stitch']).contains(Point(c[1]))]
    gate('relief_cuts_not_from_edge_into_lap', loose, not loose)
    gate('PALM_is_cut_on_its_stitch_line_pct', round(100 * (1 - _overlap(P['PALM'])), 2), _overlap(P['PALM']) > .999)

    told = {(e['seam'], *e['between']): e for e in data['ease']}
    wrong, worst = [], (0., '')
    for s, (x, y), longer, mm, pct in segments:
        if s[0] == 'E':
            continue
        worst = max(worst, (round(float(pct), 1), f'{s} {x} to {y}, {longer} longer by {mm:.2f} mm'))
        e = told.pop((s, x, y), None)
        if e and (e['longer'] != longer or abs(e['by_mm'] - mm) > .15):
            wrong.append(f'{s} {x} to {y}: told {e["longer"]} +{e["by_mm"]}, is {longer} +{mm:.2f}')
        if not e and pct > L['undeclared_ease_pct'] and mm > .45:
            wrong.append(f'{s} {x} to {y}: {longer} is {mm:.2f} mm longer and the pattern does not say so')
    gate('most_easing_between_two_marks', list(worst), worst[0] < L['ease_pct'])
    gate('easing_not_as_printed', wrong + [f'{k} is not a seam part' for k in told], not wrong and not told)

    ends = {(n, s): (_edge(p, s)[0], _edge(p, s)[-1]) for n, p in P.items() for s in p['edges']}
    meet, bad = {}, []
    for n in points:
        for k, kind, q in points[n]:
            h = lift(n, [q])[0][0]
            near = next((i for i, g in enumerate(meet.get((k, kind), [])) if np.linalg.norm(g[0][2] - h) < 3.), None)      # a web has a back and a palm end
            if near is None:
                meet.setdefault((k, kind), []).append([(n, q, h)])
            else:
                meet[k, kind][near].append((n, q, h))
    for k, kind, group in ((k, kind, g) for (k, kind), groups in meet.items() for g in groups):
        spread = max(np.linalg.norm(x[2] - y[2]) for x in group for y in group)
        want = dict(web=3, tip=3, switch=2, stop=2).get(kind)
        if len({g[0] for g in group}) != want or spread > L['junction_mm']:
            bad.append(f'{k}: on {len(group)} pieces, {spread:.2f} mm apart on the hand')
        for n, q, _ in group:
            strip = n.startswith('FOURCHETTE')
            mine = {s for (m, s), e in ends.items() if m == n and min(np.linalg.norm(q - e[0]), np.linalg.norm(q - e[1])) < .1}
            seams = dict(web={k} if strip else set(), tip={f'B{k[4:]}', f'P{k[4:]}'} if strip else {('B' if n == 'BACK' else 'P') + k[4:]}, stop={k[5:]}).get(kind, set())
            if kind != 'switch' and (len(mine) < 2 or not seams <= mine):
                bad.append(f'{k} on {n} is not where its pieces meet')
            if kind == 'web' and not strip and not {s for s in mine if s[0] == ('B' if n == 'BACK' else 'P')} == {f'{"B" if n == "BACK" else "P"}{2 * int(k[1:]) - i}' for i in (0, 1)}:
                bad.append(f'{k} on {n} is not at the bottom of its slit')
    count = {t: sum(len(g) for (_, kind), g in meet.items() if kind == t) for t in ('web', 'tip', 'switch', 'stop')}
    gate('junctions_marked', count, count == dict(web=8, tip=8, switch=6, stop=2))
    gate('junction_faults', bad, not bad)


def _wires(data, pairs, lift, gate):
    """The lower edge of each seam and slit between BACK and PALM, against the loose wires under the glove in the neutral pose.

    Measured from the outside of the skin to the surface of a wire, so two layers of 0.5 mm cloth need 1 mm there."""
    from slim.wiring import routes, shapes
    try:
        lines = shapes.world('neutral')
    except (RuntimeError, OSError) as why:
        return gate('lap_to_loose_wires_least_mm', str(why), False)
    a, b = (np.vstack([x[:, k].reshape(-1, 3) for x in lines.values()]) for k in (slice(None, -1), slice(1, None)))
    out = {}
    for s, (pa, A, ka, pb, B, kb) in pairs.items():
        if {pa, pb} != {'BACK', 'PALM'}:
            continue
        if pa == 'PALM':
            A, ka, B, kb = B, kb, A, ka
        u = np.linspace(0, len(ka) - 1, int(max(_len(A), _len(B))) + 2)[1:-1]
        x, y = (_along(l, np.interp(u, np.arange(len(k)), k)) for l, k in ((A, ka), (B, kb)))
        cloth = [Polygon(data['pieces'][n]['stitch']) for n in ('BACK', 'PALM')]
        nx, ny = (n if np.mean([not c.contains(Point(q)) for q in p + .5 * n]) > .5 else -n for p, n, c in ((x, _out(x), cloth[0]), (y, _out(y), cloth[1])))
        ring, w = LineString([*data['pieces']['BACK']['cut'], data['pieces']['BACK']['cut'][0]]), []
        for q, d in zip(x, nx):
            hit = ring.intersection(LineString([q + .05 * d, q + 14. * d]))
            w.append(0. if hit.is_empty else hit.distance(Point(q)))
        q = np.vstack([y[k] - ny[k] * d for k, r in enumerate(w) for d in np.linspace(0., r, int(r / .4) + 2)])
        p, off = lift('PALM', q)
        p = p[off < .1]
        near = (a > p.min(0) - 5).all(1) & (a < p.max(0) + 5).all(1)
        least = 5.
        for i, j in zip(a[near], b[near]):
            t = np.clip((p - i) @ (j - i) / max((j - i) @ (j - i), 1e-12), 0, 1)
            least = min(least, float(np.linalg.norm(p - i - t[:, None] * (j - i), axis=1).min()) - routes.OD / 2)
        out[s] = round(least, 2)
    held = {s: v for s, v in out.items() if s[1:] in ('2', '3') and s[0] in 'SE'}
    gate('lap_to_loose_wires_least_mm', held, len(held) == 4 and min(held.values()) >= LIMITS['lap_wire_mm'])
    # Along the fingers the wires already touch the bare glove in the CAD. No seam line can cure that, so these are told and not judged.
    gate('lap_to_loose_wires_on_the_fingers_mm', {s: v for s, v in out.items() if s not in held}, True)


def _overlap(p):
    """Share of the cloth of a piece, above its hem turn, that lies inside its stitch line."""
    hem = _edge(p, 'HEM')
    strip = Polygon([*hem, *(hem + 40. * _out(hem))[::-1]]).buffer(1.)
    c, q = Polygon(p['cut']).difference(strip), Polygon(p['stitch']).difference(strip)
    return q.area / c.area


def _on_the_cloth(outline, A, B):
    """Length of the shortest way on a flat piece from each point of A to each of B. It is straight, or bends at hollow corners of the outline."""
    whole = Polygon(outline)
    c = np.array(whole.simplify(.05).exterior.coords)[:-1]
    before, after = c - np.roll(c, 1, axis=0), np.roll(c, -1, axis=0) - c
    left = 1 if Polygon(c).exterior.is_ccw else -1
    c = c[(before[:, 0] * after[:, 1] - before[:, 1] * after[:, 0]) * left < 0]
    room = whole.buffer(.1)
    prepare(room)
    stops = [A, c, B]
    n, link = np.cumsum([0, len(A), len(c), len(B)]), []
    for i, j in ((0, 1), (1, 1), (1, 2), (0, 2)):
        a, b = (g.ravel() for g in np.meshgrid(np.arange(len(stops[i])), np.arange(len(stops[j])), indexing='ij'))
        if i == j:
            a, b = a[a < b], b[a < b]
        ok = contains_properly(room, linestrings(np.stack([stops[i][a], stops[j][b]], axis=1)))
        link.append(np.c_[a[ok] + n[i], b[ok] + n[j], np.linalg.norm(stops[i][a[ok]] - stops[j][b[ok]], axis=1)])
    a, b, d = np.vstack(link).T
    return dijkstra(csr_matrix((d + 1e-9, (a.astype(int), b.astype(int))), (n[-1],) * 2), directed=False, indices=np.arange(len(A)))[:, n[2]:]


def _entry(data, net, names, pairs, lift, gate, rest_stl=None):
    """8. The wrist: openings that are really open, how far the cloth must stretch, flaps and skirt."""
    L, P, G = LIMITS, data['pieces'], data['seam_graph']
    sewn = {x.split('.')[1] for j in G['joins'] for x in j[:2]}
    open_ = [s for s in pairs if f'BACK.{s}' in G['open'] and f'PALM.{s}' in G['open'] and s not in sewn]
    gate('wrist_openings', open_, len(open_) == 2)
    if len(open_) != 2:
        return
    from slim import profile
    T = profile.frames('neutral')['thumb_ip']
    tip = T[:3, 3] + T[:3, 1] * profile.lengths('thumb')[2]
    slits, tops, flap, narrow, high = [], {}, {}, {}, {}
    for s in open_:
        def walk(n):                                         # the same points of the hand on both pieces, 1 mm apart
            pa, A, ka, pb, B, kb = pairs[n]
            u = np.linspace(0, len(ka) - 1, int(max(_len(A), _len(B))) + 2)
            x, y = (_along(l, np.interp(u, np.arange(len(k)), k)) for l, k in ((A, ka), (B, kb)))
            return (x, y) if pa == 'BACK' else (y, x)
        x, y = walk(s)
        h = lift('BACK', x)[0]
        if h[0, 1] > h[-1, 1]:
            x, y, h = x[::-1], y[::-1], h[::-1]
        for n in pairs:                                      # the sewn seam that goes on from its end
            if n not in open_ and {pairs[n][0], pairs[n][3]} == {'BACK', 'PALM'}:
                i, j = walk(n)
                k = [np.linalg.norm(e - x[-1]) + np.linalg.norm(f - y[-1]) for e, f in ((i[0], j[0]), (i[-1], j[-1]))]
                if min(k) < .2:
                    i, j = (i, j) if k[0] < k[1] else (i[::-1], j[::-1])
                    break
        else:
            raise ValueError(f'No seam goes on from the end of {s}')
        run = np.r_[0, np.cumsum(np.linalg.norm(np.diff(x, axis=0), axis=1))]
        end = int(np.argmax(run >= run[-1] - L['bar_mm']))   # the bar at the top may use up this much, so the count starts below it
        tops[s] = float(h[:end + 1, 1].max())
        x, y = np.vstack([x, i[1:]]), np.vstack([y, j[1:]])
        far = lift('BACK', x)[0]
        last = int(np.linalg.norm(far - tip, axis=1).argmin()) if np.linalg.norm(far - tip, axis=1).min() < 12. else len(x) - 1      # beyond it a line no longer holds the thumb
        slits.append((x[:last + 1], y[:last + 1], end))
        q = _along(pairs[s][1], np.arange(2., _len(pairs[s][1]) - 2., .5)) if pairs[s][0] == 'BACK' else _along(pairs[s][4], np.arange(2., _len(pairs[s][4]) - 2., .5))
        w, on = _lap_widths(q, P['BACK']['cut']), lift('BACK', q)[0]
        low = on[:, 1] < WIDE_FLAP_TO
        low = low | (on[:, 0] > 0)                           # the little-finger side has no wires: wide all the way
        flap[s] = [round(float(w[low].min()), 2), round(float(np.median(w[low])), 2)]
        if not low.all():
            narrow[s] = round(float(w[~low].min()), 2)
        ring, up = LineString([*P['BACK']['cut'], P['BACK']['cut'][0]]), LineString(q[on[:, 1] > 6.])     # above the collar, as distance from the opening
        A = LineString(q)
        rim = [Point(v) for v in _along(np.array(ring.coords), np.arange(0., ring.length, .5))]
        near = [(A.distance(v), A.project(v)) for v in rim if up.distance(v) < 14.]
        lo, hi = sorted(A.project(Point(up.coords[i])) for i in (0, -1))
        high[s] = round(float(max(d for d, v in near if lo < v < hi)), 2)
    gate('flap_width_least_and_median_mm', flap, min(v[0] for v in flap.values()) >= L['flap_mm'])
    gate('flap_width_above_the_collar_most_mm', high, max(high.values()) <= L['flap_high_mm'])       # wider, it lies in the thumb yoke and on the palm
    gate('lap_of_the_narrow_part_of_an_opening_least_mm', narrow, min(narrow.values(), default=9.) >= L['slit_lap_mm'])
    # Closed lines of cloth over BACK and PALM, always on the cloth. Across an opening they also have the gap that a V of the given angle gives there.
    (x1, y1, t1), (x2, y2, t2) = slits
    cloth = _on_the_cloth(P['BACK']['stitch'], x1, x2) + _on_the_cloth(P['PALM']['stitch'], y1, y2)
    deep = [np.where(np.arange(len(x)) < t, (np.linalg.norm(x - x[t], axis=1) + np.linalg.norm(y - y[t], axis=1)) / 2, 0.) for x, y, t in slits]
    above, shut = float(cloth[t1:, t2:].min()), float(cloth.min())
    gap = deep[0][:, None] + deep[1][None]                   # a 60 degree V opens as wide as it is deep. The gap does not stretch: the cloth brings the rest
    at60 = lambda loop: round(float(100 * ((loop - gap) / cloth - 1).max()), 1)
    top = min(tops.values())
    loop, told = LEAST_LOOP, data['entry']
    if rest_stl:
        long, where, stations = loop_over_thumb(rest_stl)
        gate('loop_over_the_whole_thumb_at_rest_mm', dict(loop=round(long, 1), with_allowance=round(long * LOOP_ALLOWANCE, 1), tightest_mm_from_thumb_tip=round(where, 1), least_at_each_station=stations), True)
        loop = max(loop, long * LOOP_ALLOWANCE)
    else:
        gate('loop_over_the_whole_thumb_at_rest_mm', 'not measured: give --rest-stl', True)
    pose, says = max(told['must_pass_mm'].items(), key=lambda g: g[1])
    gate('loop_designed_for_mm', [pose, says], says >= loop - .5)
    need = lambda have: round(float(100 * (max(loop, says) / have - 1)), 1)
    gate('opening_top_less_the_bar_y_mm', round(top, 1), top > 15.)                                         # above the bonded band of the skirt
    gate('stretch_above_openings_pct', need(above), need(above) <= L['relaxed_pct'])                       # the openings let the relaxed hand in, not the elastic
    gate('stretch_openings_spread_60_deg_pct', at60(max(loop, says)), at60(max(loop, says)) <= L['relaxed_pct'])
    a, b = told['stretch_above_openings_pct'][pose], told['stretch_with_openings_spread_deg_pct']['60'][pose]
    gate('entry_stretch_told_minus_measured_pct', [round(float(a - need(above)), 1), round(float(b - at60(max(loop, says))), 1)], abs(a - need(above)) < 1. and abs(b - at60(max(loop, says))) < 1.)
    second = told.get('second_check', {})                    # the thumb straight out: here the cloth may stretch, within the limits
    mine = [round(float(100 * (STRAIGHT_LOOP / above - 1)), 1), at60(STRAIGHT_LOOP)]
    gate('straight_thumb_stretch_above_and_at_60_deg_pct', mine, mine[0] < L['above_opening_pct'] and mine[1] < L['opening_60deg_pct'])
    said = [second.get('stretch_above_openings_pct', 1e9), second.get('stretch_with_openings_spread_deg_pct', {}).get('60', 1e9)]
    gate('straight_hand_told_as_measured', [second.get('loop_mm'), *said], second.get('loop_mm', 0.) >= STRAIGHT_LOOP and max(abs(a - b) for a, b in zip(said, mine)) < 1.)
    gate('stretch_if_wrist_were_closed_pct', need(shut), True)
    # The skirt: two halves that nothing joins, a seam for the cord on each, and a cord long enough to thread and tie.
    s, room = data['skirt'], {}
    for n in ('SKIRT_BACK', 'SKIRT_PALM'):
        q = [np.array(x) for x in P[n].get('cord', [])]
        room[n] = [round(sum(map(_len, q)), 1), round(float(np.ptp(np.array(P[n]['cut'])[:, 0])), 1)]
    gate('cord_seam_and_whole_edge_of_each_skirt_half_mm', room, all(0 < a < b for a, b in room.values()))
    gate('skirt_half_longer_than_half_the_wrist', [n for n, v in room.items() if v[1] > s['cord_round_wrist_mm'] * .55], all(v[1] <= s['cord_round_wrist_mm'] * .55 for v in room.values()))
    told = [k for k in ('pull_threads', 'cord_cut_mm', 'cord_round_wrist_mm', 'cord_to_knot_mm', 'tail_after_tying_mm', 'sew_over_mm', 'cord_mm') if not s.get(k)]
    gate('cord_numbers_missing', told, not told)               # as in kits before revision 3
    if told:
        return
    gate('pull_threads_one_for_each_half', s['pull_threads'], s['pull_threads'] == 2)
    end = (s['cord_cut_mm'] - s['cord_round_wrist_mm'] - s['cord_to_knot_mm']) / 2
    gate('cord_left_to_tie_at_each_end_mm', round(end, 1), end >= L['cord_end_mm'])
    gate('room_for_cord_and_its_joint_mm', round(s['sew_over_mm'] - s['cord_mm'], 2), s['sew_over_mm'] - s['cord_mm'] >= L['cord_joint_mm'] - 1e-9)


def _sheets(name, doc, data, number, gate):
    """Every page belongs to this kit and has its four corner crosses, at the printed distance. The words agree with the data."""
    k, wrong, page_text = 25.4 / 72, [], []
    for i, page in enumerate(doc, 1):
        text = ' '.join(page.get_text().split())
        page_text.append(text)
        if f'{number},' not in text:
            wrong.append(f'page {i} is not from {number}')
        said = re.search(r'Corner crosses ([\d.]+) x ([\d.]+) mm apart', text)
        W, H = page.rect.width * k, page.rect.height * k
        bars = [g['rect'] for g in page.get_drawings() if g['color'] and max(g['color']) > .05 and len(g['items']) == 1 and g['items'][0][0] == 'l' and abs(max(g['rect'].width, g['rect'].height) * k - 4.) < .01]
        mid = [np.array([(r.x0 + r.x1) / 2, (r.y0 + r.y1) / 2]) * k for r in bars if min(r.width, r.height) < .01]
        at = sorted({tuple(np.round(a, 2)) for n, a in enumerate(mid) for b in mid[n + 1:] if np.linalg.norm(a - b) < .01 and min(a[0], W - a[0]) < 12. and min(a[1], H - a[1]) < 12.})
        size = np.ptp(np.array(at), axis=0) if at else np.zeros(2)
        if len(at) != 4 or not said or np.abs(size - [float(said[1]), float(said[2])]).max() > .06:
            wrong.append(f'page {i}: {len(at)} corner crosses, {size.round(2).tolist()} mm apart')
    gate(f'{name}: pages of another kit or without corner crosses', wrong, not wrong)
    loop = max(data['entry']['must_pass_mm'].values())
    need = [f'into a {np.ceil(loop):.0f} mm loop', 'Four fingers into their sleeves FIRST', 'TOWARD THE ARM', 'BEFORE the collar', 'stays OUT until the glove is on']
    need += [f'Cord length: {data["skirt"].get("cord_cut_mm") or 0:.0f} mm.', 'Each half gets its OWN pull thread', f'Trim both tails to {data["skirt"].get("tail_after_tying_mm") or 0:.0f} mm', 'draw the cord OUT']
    need += [f'Try a {STRAIGHT_LOOP:.0f} mm loop', 'do not bend or force it', 'Lace both openings shut', 'smooth card']
    lost = [n for n in need if n not in page_text[-1]]
    gate(f'{name}: words missing from the last page', lost, not lost)


def _ink(name, doc, data, gate):
    """Black is for cutting only, every relief cut is printed, and all ink stays off the unprintable margin."""
    k, black, room, crossed = 25.4 / 72, 0, 99., []
    cuts = sorted(_len(np.array(c)) for p in data['pieces'].values() for _, c in p.get('relief', []))
    drawn = []
    for i, page in enumerate(doc):
        W, H = page.rect.width, page.rect.height
        lines = []
        for g in page.get_drawings():
            r, w = g['rect'], (g['width'] or 0) / 2
            room = min(room, k * (min(r.x0, r.y0, W - r.x1, H - r.y1) - w))
            is_square = len(g['items']) <= 4 and g['color'] and max(g['color']) > .05 and min(r.width, r.height) * k > 25.
            if is_square or g['color'] and max(g['color']) < .05:
                lines += [LineString([q[1], q[2]]) for q in g['items'] if q[0] == 'l' and q[1] != q[2]]
                lines += [LineString([q[1].tl, q[1].tr, q[1].br, q[1].bl, q[1].tl]) for q in g['items'] if q[0] == 're']
            if g['color'] and max(g['color']) < .05:
                black += 1
                if not g['closePath'] and g['items'][0][0] == 'l' and len(g['items']) <= 2:
                    drawn.append(sum(abs(q[1] - q[2]) for q in g['items']) * k)
        for b in page.get_text('blocks'):
            room = min(room, k * min(b[0], b[1], W - b[2], H - b[3]))
        words = []                                              # each text from its baseline to the top of its capitals
        for t in page.get_text('dict')['blocks']:
            for row in t.get('lines', []):
                along = np.array(row['dir'])
                up = np.array([along[1], -along[0]])
                for q in row['spans']:
                    if q['text'].strip():
                        x0, y0, x1, y1 = q['bbox']
                        o, n = np.array(q['origin']), abs(along) @ [x1 - x0, y1 - y0]
                        words.append((q['text'], Polygon([o, o + along * n, o + along * n + up * .7 * q['size'], o + up * .7 * q['size']])))
        tree = STRtree(lines)
        crossed += [f'page {i + 1}: {t}' for t, b in words if lines and len(tree.query(b, predicate='intersects'))]
        crossed += [f'page {i + 1}: {t} on {u}' for j, (t, b) in enumerate(words) for u, c in words[j + 1:] if b.intersects(c)]
    want = sum(1 + len(p['holes']) + len(p.get('relief', [])) for p in data['pieces'].values())
    gate(f'{name}: black lines that are not cuts', black - want, black == want)
    same = len(drawn) == len(cuts) and np.allclose(sorted(drawn), cuts, atol=.02)
    gate(f'{name}: relief cuts printed as in the data', len(drawn), same)
    gate(f'{name}: text on a cut line, the square or other text', crossed, not crossed)
    gate(f'{name}: least margin of any ink mm', round(room, 2), room >= LIMITS['margin_mm'])


def main(argv=None) -> int:
    a = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    a.add_argument('kit')
    a.add_argument('--glove-stl', required=True)
    a.add_argument('--nail-dir')
    a.add_argument('--rest-stl', help='the same glove in the rest pose, to measure the loop that must pass over the thumb')
    a.add_argument('--out')
    a = a.parse_args(argv)
    r = verify(a.kit, a.glove_stl, a.nail_dir, rest_stl=a.rest_stl)
    text = json.dumps(r, indent=1)
    if a.out:
        Path(a.out).write_text(text + '\n')
    print(text)
    return 0 if r['passed'] else 1


if __name__ == '__main__':
    sys.exit(main())
