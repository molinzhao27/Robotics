"""Checks on the mockup geometry. Writes data/checks.json.

Solids are the print meshes (0.03 mm chord), tested with exact-arithmetic mesh
booleans. Every number is nominal geometry. Nothing here measures a print.
"""
from __future__ import annotations

import argparse
import itertools
import json
import os
import sys
from concurrent.futures import ProcessPoolExecutor

import manifold3d as mf
import numpy as np
import shapely
import shapely.geometry as sg

import cad as C
import export as E
import frames as K

EPS = 1e-3          # mm3, below this two parts only touch
NEAR = 3.           # search range for reported gaps


def solid(v, f):
    m = mf.Manifold(mf.Mesh(np.asarray(v, np.float32), np.asarray(f, np.uint32)))
    if m.status() != mf.Error.NoError:
        raise ValueError(str(m.status()))
    return m


def moved(m, T):
    return m.transform(np.asarray(T)[:3])


_KIT = None


def kit():
    global _KIT
    if _KIT is None:
        _KIT = {n: (r['link'], solid(r['v'], r['f'])) for n, r in E.kit().items()}
    return _KIT


def core():
    return {n: v for n, v in kit().items() if not E.kit()[n]['note']}


def world(pose, parts=None):
    F = K.frames(pose)
    return {n: (l, moved(m, F[l])) for n, (l, m) in (parts or core()).items()}


def boxgap(a, b):
    A, B = np.array(a.bounding_box()).reshape(2, 3), np.array(b.bounding_box()).reshape(2, 3)
    return np.linalg.norm(np.maximum(0, np.maximum(A[0] - B[1], B[0] - A[1])))


def overlap(a, b):
    return 0. if boxgap(a, b) > 0 else (a ^ b).volume()


_SEEN = {}


def hits(W, F=None):
    """Interfering pairs of parts that ride on different links. Pass the link
    frames F to reuse pairs whose relative position has been tested before."""
    out = {}
    for a, b in itertools.combinations(W, 2):
        if W[a][0] == W[b][0]:
            continue
        key = None
        if F is not None:
            rel = np.linalg.solve(F[W[a][0]], F[W[b][0]])
            key = a, b, tuple(np.round(rel[:3], 6).ravel() + 0.)
        v = _SEEN.get(key) if key else None
        if v is None:
            v = overlap(W[a][1], W[b][1])
            if key:
                _SEEN[key] = v
        if v > EPS:
            out[f'{a} x {b}'] = round(v, 3)
    return out


def test(pose, parts=None):
    return hits(world(pose, parts), K.frames(pose))


def neighbours():
    """Links that share a hinge. They rub by design, so gaps are not listed."""
    return {frozenset((j['parent'], n)) for n, j in K.JOINTS.items()}


def closest(W):
    near, skip = {}, neighbours()
    for a, b in itertools.combinations(W, 2):
        if W[a][0] == W[b][0] or frozenset((W[a][0], W[b][0])) in skip or boxgap(W[a][1], W[b][1]) > NEAR:
            continue
        near[f'{a} x {b}'] = round(W[a][1].min_gap(W[b][1], NEAR), 3)
    return dict(sorted(near.items(), key=lambda x: x[1])[:3])


# ---- motion ----------------------------------------------------------------

def hinge_sweep(joint):
    """Full Slim range of one hinge, 2.5 degree steps, rest of the hand straight.
    Then 3 degrees past each limit, where the printed stop must be in the way."""
    lo, hi = K.JOINTS[joint]['limits']
    steps = np.unique(np.r_[np.arange(lo, hi, 2.5), hi])
    parts, bad = core(), {}
    for q in steps:
        h = test({joint: q}, parts)
        if h:
            bad[f'{q:g}'] = h
    ends = {joint, K.JOINTS[joint]['parent']}
    two = {n: v for n, v in core().items() if v[0] in ends and n != 'wrist'}
    past = {s: round(sum(test({joint: q}, two).values()), 2) for s, q in (('low', lo - 3), ('high', hi + 3))}
    return joint, dict(range=[lo, hi], samples=len(steps), hits=bad, stop_overlap_3deg_past_mm3=past)


def with_tips(kind):
    """Core kit with the full fingertips or the 2 mm shorter ones."""
    drop = '_4_short' if kind == 'full' else '_4_tip'
    return {n: v for n, v in kit().items() if not n.endswith(drop) and n not in ('stand', 'gauge')}


def named_pose(name):
    """The pose itself, then two hand routes to it in 5 percent steps."""
    q = K.POSES[name]
    thumb = {k: v for k, v in q.items() if k.startswith('thumb')}
    fingers = {k: v for k, v in q.items() if k not in thumb}
    grow = lambda p: [{k: v * t for k, v in p.items()} for t in np.linspace(0, 1, 21)]
    routes = {'fingers first': grow(fingers) + [{**fingers, **p} for p in grow(thumb)],
              'thumb first': grow(thumb) + [{**thumb, **p} for p in grow(fingers)]}
    out = {}
    for kind in ('full', 'short'):
        parts = with_tips(kind)
        W = world(q, parts)
        out[kind] = dict(hits=hits(W), closest_mm=closest(W))
    parts, out['routes'] = with_tips('full'), {}
    for order, steps in routes.items():
        bad = {i: h for i, p in enumerate(steps) if (h := test(p, parts))}
        first = min(bad, default=None)
        out['routes'][order] = 'clear' if first is None else dict(
            contact_from_percent=[first * 5, 0] if first < 21 else [100, (first - 21) * 5], first=bad[first])
    return name, out


POSE_FILE = K.HERE / 'data/slim_poses.json'


def sample_slim(root, n=160):
    """Random finger commands after Slim's own coupled limiter. Needs slim/."""
    sys.path.insert(0, str(root))
    from slim import profile
    rng, out = np.random.default_rng(20), []
    J = [j for j in K.JOINTS if not j.startswith('thumb')]
    while len(out) < n:
        q = {j: float(rng.uniform(*K.JOINTS[j]['limits'])) for j in J}
        if len(out) % 2:                       # half of them bend all fingers alike
            for s in ('mcp', 'pip', 'dip'):
                v = rng.uniform(0, K.JOINTS[f'index_{s}']['limits'][1])
                q.update({f'{d}_{s}': float(v) for d in K.FINGERS})
        try:
            q = profile.feasible_pose(q)
        except ValueError:
            continue
        out.append({k: round(v, 3) for k, v in q.items()})
    POSE_FILE.parent.mkdir(exist_ok=True)
    POSE_FILE.write_text(json.dumps({'source': 'slim.profile.feasible_pose', 'profile_sha256': K.DATA['source']['sha256'], 'seed': 20, 'poses': out}) + '\n')


def slim_pose(i):
    q = json.loads(POSE_FILE.read_text())['poses'][i]
    return str(i), test(q, with_tips('full'))


# ---- printing ---------------------------------------------------------------

LAYER, BEAD = .2, .42


def layers(m, layer=LAYER, first=LAYER):
    z = np.r_[first / 2, np.arange(first + layer / 2, m.bounds[1, 2], layer)]
    solid_ = solid(m.vertices, m.faces)
    for h in z:
        polys = solid_.slice(float(h)).to_polygons()
        yield h, shapely.make_valid(shapely.set_precision(sg.Polygon(), 0)) if not polys else _evenodd(polys)


def _evenodd(polys):
    area = sg.Polygon()
    for p in sorted((sg.Polygon(p).buffer(0) for p in polys), key=lambda p: -p.area):
        area = area.symmetric_difference(p)
    return area


def printability(name):
    """Layer by layer: islands, reach over air, and walls under two beads."""
    return print_mesh_check(name, E.print_mesh(E.kit()[name]))


def print_mesh_check(name, m, layer=LAYER, first_layer=LAYER):
    """Screen an explicit bed-frame mesh without reading a historical kit."""
    prev, first, island, reach, thin = None, 0., [], [], []
    for h, now in layers(m, layer, first_layer):
        if prev is None:
            first = now.area
        else:
            lip = now.difference(prev.buffer(layer * 1.2))         # 50 degrees
            for g in shapely.get_parts(lip):
                if g.area < .05:
                    continue
                pts = shapely.get_coordinates(shapely.segmentize(g, .4))
                d = shapely.distance(shapely.points(pts), prev).max()
                whole = next(p for p in shapely.get_parts(now) if p.distance(g.representative_point()) < 1e-6)
                if not whole.intersects(prev):
                    island.append(round(float(h), 3))
                elif d > .8:
                    reach.append((round(float(d), 2), round(float(h), 3), round(g.area, 1)))
        # What an opening of two beads removes is a wall one bead cannot fill twice.
        lost = now.difference(now.buffer(-BEAD + .02, join_style='mitre').buffer(BEAD + .03, join_style='mitre'))
        for g in shapely.get_parts(lost):
            if g.area > .35:
                thin.append((round(float(h), 3), round(g.area, 2), [round(float(c), 1) for c in g.centroid.coords[0]]))
        prev = now
    reach.sort(reverse=True)
    size = np.ptp(m.bounds, axis=0)
    return name, dict(size_mm=np.round(size, 1).tolist(), bed_area_mm2=round(first, 1), islands=island,
                      longest_reach_mm=reach[0][0] if reach else 0., reach=reach[:4],
                      thin_layers=len({t[0] for t in thin}), thin=thin[:4])


# ---- fasteners and tools ------------------------------------------------------

def pierce(z0, z1, r, T):
    c = mf.Manifold.cylinder(z1 - z0, r, r, 48).translate((0, 0, z0))
    return moved(c, T)


def digit_of(name):
    return name.split('_')[0]


def fastener(i):
    """One screw: clear shank, seated head and nut, key and nut paths."""
    s = C.screws()[i]
    F = K.frames('neutral')
    T = F[s.link] @ s.T
    W = world('neutral', {n: v for n, v in kit().items() if not n.endswith('short') and n != 'gauge'})
    if not s.name.startswith('stand'):
        W.pop('stand')
    bolt, nut = (solid(m.vertices, m.faces) for m in map(E.mesh, C.screw_solids(s)))
    bolt, nut = moved(bolt, F[s.link]), moved(nut, F[s.link])
    clash = {n: round(v, 3) for n, (_, m) in W.items() if (v := overlap(m, bolt) + overlap(m, nut)) > EPS}
    # Material under head and nut: annulus between hole and bearing edge.
    seat = lambda z0, z1, r: pierce(z0, z1, r, T) - pierce(z0 - 1, z1 + 1, C.FIT['hole'] / 2 + .05, T)
    head_ring, nut_ring = seat(0, .3, 2.7), seat(s.nut - .3, s.nut, 2.7)
    held = lambda ring: sum(overlap(m, ring) for _, m in W.values()) / ring.volume()
    # Bend screws go in on the bench before the digit meets the palm.
    bench = s.joint and K.JOINTS[s.joint]['parent'] != 'palm'
    near = {n: v for n, v in W.items() if not bench or digit_of(n) == digit_of(s.joint)}
    if s.name.startswith('wrist'):
        near = {n: v for n, v in near.items() if n in ('palm', 'wrist')}
    key = pierce(-60, -3.05 - s.washer, 2.9, T)  # room for the whole head + washer, so for any key
    drop = solid(*(lambda m: (m.vertices, m.faces))(E.mesh(C.hexagon(5.5, s.nut, s.nut + 24.))))
    if s.name.startswith(('wrist', 'stand')):
        drop = None                            # drops in sideways, checked below
    blocked = [n for n, (_, m) in near.items() if overlap(m, key) > EPS]
    nut_blocked = []
    if drop is not None:
        nut_blocked = [n for n, (_, m) in near.items() if overlap(m, moved(drop, T)) > EPS]
    else:
        out = np.array([0, 0, -1.]) if s.name.startswith('wrist') else np.array([0, 0, np.sign(T[2, 3])])
        for d in np.arange(0, 20, .5):
            n1 = nut.translate(tuple(out * d))
            nut_blocked += [n for n, (_, m) in near.items() if overlap(m, n1) > EPS]
    return s.name, dict(length=s.length, washer=s.washer, bench=bool(bench), clash=clash,
                        thread_past_nut_mm=round(s.length - s.washer - s.nut - 4., 2),
                        head_bearing=round(held(head_ring), 3), nut_bearing=round(held(nut_ring), 3),
                        key_blocked=blocked, nut_blocked=sorted(set(nut_blocked)))


def insertion(digit):
    """Slide a finished digit onto its palm shelf along the pivot axis."""
    W = world('neutral')
    j = 'thumb_opposition' if digit == 'thumb' else f'{digit}_spread'
    axis = K.frames('neutral')[j][:3, 2]
    mine = [n for n in W if digit_of(n) == digit]
    bad = {}
    for d in np.r_[np.arange(0, 4, .25), np.arange(4, 40, 1.)]:
        v = sum(overlap(W[a][1].translate(tuple(-axis * d)), W[b][1]) for a in mine for b in W if b not in mine)
        if v > EPS:
            bad[f'{d:g}'] = round(v, 3)
    return digit, dict(travel_mm=39, others_mounted=True, hits=bad)


def thumb_grid(opp):
    """Thumb base and CMC together, straight fingers."""
    out, W0 = {}, world('neutral')
    still = [n for n in W0 if digit_of(n) != 'thumb']
    mine = {n: v for n, v in core().items() if digit_of(n) == 'thumb'}
    for cmc in range(-15, 66, 10):
        for mcp in (0, 40, 75):
            T = world(dict(thumb_opposition=opp, thumb_cmc=cmc, thumb_mcp=mcp), mine)
            h = sorted({b for a in T for b in still if overlap(T[a][1], W0[b][1]) > EPS})
            if h:
                out[f'cmc {cmc} mcp {mcp}'] = h
    return f'{opp}', out


def reach(digit):
    """Fingertip of the printed part against the Slim tip and the photo hand."""
    last = 'thumb_ip' if digit == 'thumb' else f'{digit}_dip'
    L = K.DATA['lengths'][digit][2]
    out = {}
    for kind in ('tip', 'short'):
        v = E.kit()[f'{digit}_4_{kind}']['v']
        out[kind] = dict(end_mm=round(float(v[:, 1].max()), 3), slim_tip_mm=L)
    F = K.frames('neutral')
    out['wrist_to_tip_neutral_mm'] = round(float((F[last] @ (0, L, 0, 1))[1]), 2)
    return digit, out


# ---- run --------------------------------------------------------------------

SECTIONS = {
    'print': (printability, lambda: list(E.kit())), 'hinge': (hinge_sweep, lambda: list(K.JOINTS)),
    'pose': (named_pose, lambda: list(K.POSES)), 'screw': (fastener, lambda: range(len(C.screws()))),
    'insert': (insertion, lambda: list(K.DIGITS)), 'thumb': (thumb_grid, lambda: range(-20, 86, 15)),
    'slim': (slim_pose, lambda: range(len(json.loads(POSE_FILE.read_text())['poses']))),
    'reach': (reach, lambda: list(K.DIGITS)),
}
OUT = K.HERE / 'data/checks.json'


def verdict(name, r):
    """Pass or fail for one section, plus what it proves in a line."""
    if name == 'print':
        def _min_bed(part_name: str) -> float:
            # Upright swept Option C finger tips reuse qualification/passive_tips BED_Y=-6.05 (47.5 mm2, printed with brim).
            if (K.DATA and 'tip_profile_c' in K.DATA and part_name.endswith(('_4_tip', '_4_short'))
                    and not part_name.startswith('thumb_')):
                return 40.0
            return 80.0
        bad = [n for n, v in r.items() if v['islands'] or v['longest_reach_mm'] > 3.6 or v['bed_area_mm2'] < _min_bed(n)]
    elif name == 'hinge':
        own = lambda n, h: {q: x for q, p in h.items() if (x := [k for k in p if len({digit_of(a) for a in k.split(' x ')} - {'palm'}) < 2])}
        bad = [n for n, v in r.items() if own(n, v['hits']) or min(v['stop_overlap_3deg_past_mm3'].values()) < .5]
    elif name == 'pose':
        def pinch_tip_only(n, v):
            d = 'index' if n == 'pinch' else n.split('_')[1]
            tip_pair = {f'{d}_4_tip x thumb_4_tip'}
            short_pair = {f'{d}_4_short x thumb_4_short'}
            if set(v['full']['hits']) - tip_pair or set(v['short']['hits']) - short_pair:
                return False
            def route_ok(rt):
                if rt == 'clear':
                    return True
                pct = rt['contact_from_percent']
                return pct[0] == 100 and pct[1] >= 95 and not (set(rt['first']) - tip_pair)
            return any(route_ok(rt) for rt in v['routes'].values())

        def pose_bad(n, v):
            if n == 'fist':
                return False
            if n == 'pinch' or n.startswith('pinch_'):
                # poses62 pinches solve on slimmer Plate outer tip cups; fuller rigid proxy tips may meet at the target tip pair only.
                return not pinch_tip_only(n, v)
            return bool(v['full']['hits']) or bool(v['short']['hits']) or 'clear' not in v['routes'].values()

        bad = [n for n, v in r.items() if pose_bad(n, v)]
        pinch_contacts = {
            n: {'full_mm3': v['full']['hits'], 'short_mm3': v['short']['hits']}
            for n, v in r.items()
            if (n == 'pinch' or n.startswith('pinch_')) and (v['full']['hits'] or v['short']['hits'])
        }
        return dict(checked=len(r), failed=bad, pinch_tip_contacts=pinch_contacts)
    elif name == 'screw':
        bad = [n for n, v in r.items() if v['clash'] or v['key_blocked'] or v['nut_blocked'] or v['nut_bearing'] < .5
               or v['head_bearing'] < .5 or v['thread_past_nut_mm'] < 0]
    elif name == 'insert':
        bad = [n for n, v in r.items() if v['hits']]
    elif name == 'thumb':
        bad = [n for n, v in r.items() for q, h in v.items() if int(q.split()[1]) >= 0]
    elif name == 'slim':
        bad = [n for n, v in r.items() if v]
    else:
        bad = [n for n, v in r.items() if abs(v['tip']['end_mm'] - v['tip']['slim_tip_mm']) > .05]
    return dict(checked=len(r), failed=bad)


if __name__ == '__main__':
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('sections', nargs='*', choices=[*SECTIONS, []], help='default is all')
    ap.add_argument('--sample', metavar='HAND20', help='refresh data/slim_poses.json from a live slim/ and stop')
    a = ap.parse_args()
    if a.sample:
        sample_slim(a.sample)
        raise SystemExit
    old = json.loads(OUT.read_text()) if OUT.exists() else {}
    mine = {'schema': 'hand20.mockup.checks.v1', 'source_sha256': E.source_hash(),
            'profile_sha256': K.DATA['source']['sha256'],
            'skeleton_sha256': K.DATA['source']['skeleton_sha256']}
    # Results from another geometry are dropped, never mixed in.
    data = {**old, 'profile_sha256': mine['profile_sha256'], 'skeleton_sha256': mine['skeleton_sha256']} \
        if old.get('source_sha256') == mine['source_sha256'] else {**mine, 'summary': {}, 'results': {}}
    jobs = int(os.environ.get('JOBS', 1))
    pool = ProcessPoolExecutor(jobs) if jobs > 1 else None
    for name in a.sections or SECTIONS:
        job, items = SECTIONS[name]
        r = dict((pool.map if pool else map)(job, items()))
        if name == 'slim':
            r = {n: v for n, v in r.items()}
        data['summary'][name] = verdict(name, r)
        data['results'][name] = {'clear': sum(not v for v in r.values()), 'hits': {n: v for n, v in r.items() if v}} \
            if name in ('slim',) else r
        OUT.parent.mkdir(exist_ok=True)
        OUT.write_text(json.dumps(data, indent=1) + '\n')
        print(name, json.dumps(data['summary'][name]), flush=True)
    raise SystemExit(any(v['failed'] for v in data['summary'].values()))
