"""Independent checks. Each job reopens exported files; none reuse the shapes that made them.

    python -m contour.fork_revision.verify step neutral:little --base STEP_DIR --out OUT   # exact solids, whole hand
    python -m contour.fork_revision.verify glb fist --base GLB_DIR --out OUT        # distances, whole hand, one pose
    python -m contour.fork_revision.verify sweep little --base GLB_DIR --out OUT    # DIP bend 0..80 degrees

Writes check_<job>_<name>.json and exits 1 on failure. `glb` and `sweep` need python-fcl.
"""
from __future__ import annotations
import argparse, json, sys
from pathlib import Path
import cadquery as cq
import numpy as np
import trimesh
from .build import SWAP, TO_GLTF, placement
from .form import F, FINGERS, M
from . import parts as P

MATES = {frozenset((f'metal_{d}_{a}', f'metal_{d}_{b}')) for d in FINGERS for a, b in (('distal_fork', 'distal_tip'), ('distal_tip', 'tip_screw'), ('distal_fork', 'tip_screw'))}
FROM_GLTF = np.linalg.inv(TO_GLTF)
RUNNING = .02                           # a clearance may not shrink by more than this unless it stays above AIR
AIR = .30


def bounds(s): b = s.BoundingBox(); return np.array([[b.xmin, b.ymin, b.zmin], [b.xmax, b.ymax, b.zmax]])
def near(a, b, g): return bool(np.all(a[0] - g <= b[1]) and np.all(b[0] - g <= a[1]))
def common(a, b): return abs(float(a.intersect(b).Volume()))


def step(which, base, out):
    """`which` is pose:finger. The four fingers together also cover every unchanged part once."""
    from contour.tip_fit.assemble_step import read_xcaf_named_colored_shapes as read
    pose, d = which.split(':'); k0 = FINGERS.index(d); mine = [n for n in SWAP if SWAP[n][0] == d]
    new = {n: s for n, s, _ in read(out / 'step' / f'contour_fork_revision_{pose}_complete399.step')}
    old = {n: s for n, s, _ in read(base / f'contour_fitted_{pose}_complete399.step')}; r = dict(count=len(new), overlaps=[], mates={}, bad=[])
    share = sorted(set(new) - set(SWAP))[k0::4]; r['unchanged_checked'] = len(share)
    for n in share + mine:
        if n in mine or len(new[n].Faces()) < 400:                       # gears and motors are compared, not re-validated
            if not new[n].isValid(): r['bad'].append(f'{n} invalid')
        if n in SWAP: continue
        if len(new[n].Faces()) != len(old[n].Faces()) or len(new[n].Vertices()) != len(old[n].Vertices()): r['bad'].append(f'{n} changed')
        p, q = (np.sort(np.array([v.toTuple() for v in s.Vertices()] or [[0, 0, 0]]), 0) for s in (new[n], old[n]))
        if p.shape == q.shape and np.abs(p - q).max() > 1e-3: r['bad'].append(f'{n} moved')
    B = {n: bounds(s) for n, s in new.items()}; done = set()
    for a in mine:
        for b in new:
            k = frozenset((a, b))
            if a == b or k in done or not near(B[a], B[b], .01): continue
            done.add(k); v = common(new[a], new[b])
            if k in MATES: r['mates'][' | '.join(sorted(k))] = dict(overlap_mm3=round(v, 6), gap_mm=round(new[a].distance(new[b]), 6)); continue
            if v > 1e-4: was = common(old[a], old[b]); r['overlaps'].append(dict(pair=sorted(k), new_mm3=round(v, 5), before_mm3=round(was, 5)))
    key = P.driver().val()
    if F.CONFIG['digits'][d]['side'] < 0: key = key.mirror('YZ')
    T = placement(d, pose) @ np.linalg.inv(F.embed(d)); from contour.tip_fit.assemble_step import _rigid_trsf
    key = cq.Shape(key.wrapped.Moved(_rigid_trsf(T))); kb = bounds(key)
    r['key_path_blocked_by'] = [n for n in new if near(kb, B[n], 0) and common(key, new[n]) > 1e-4]
    fail = r['bad'] + r['key_path_blocked_by'] + [o for o in r['overlaps'] if o['new_mm3'] > o['before_mm3'] + 1e-3] + [k for k, m in r['mates'].items() if m['overlap_mm3'] > 1e-4]
    seat = [m['gap_mm'] for k, m in r['mates'].items() if 'tip_screw' in k and 'distal_tip' in k]
    if len(r['mates']) != 3 or max(seat) > 1e-4: fail.append('head not seated')
    # controls: the same test must notice a cap set 0.05 mm low, and a 4 mm screw in the 3 mm hole
    cap, fork = P.cap(d).val(), P.fork(d).val(); long = P.cyl('Z', .79, P.SEAT - 4, P.SEAT, (0, P.SCREW_Y, 0)).val()
    r['controls'] = dict(cap_low_0p05_mm3=round(common(cap.translate(cq.Vector(0, 0, -.05)), fork), 4), screw_4mm_mm3=round(common(long, fork), 4))
    if min(r['controls'].values()) < 1e-3: fail.append('control missed')
    r['pairs_checked'] = len(done); return r, fail if len(new) == 399 else fail + ['count']


def load(path):
    s = trimesh.load(path, force='scene'); o = {}
    for n in s.graph.nodes_geometry:
        T, g = s.graph[n]; m = s.geometry[g]; T = FROM_GLTF @ T; o[n] = (np.asarray(m.vertices, float) @ T[:3, :3].T + T[:3, 3], np.asarray(m.faces))
    return o


def bvh(v, f):
    import fcl
    b = fcl.BVHModel(); b.beginModel(len(v), len(f)); b.addSubModel(v, f); b.endModel(); return b


def gap(a, b, T=None):
    import fcl
    A = fcl.CollisionObject(a, fcl.Transform()); B = fcl.CollisionObject(b, fcl.Transform() if T is None else fcl.Transform(T[:3, :3], T[:3, 3]))
    if fcl.collide(A, B, fcl.CollisionRequest(), fcl.CollisionResult()): return 0.
    return float(fcl.distance(A, B, fcl.DistanceRequest(), fcl.DistanceResult()))


def glb(pose, base, out):
    new, old = load(out / 'glb' / f'contour_fork_revision_{pose}.glb'), load(base / f'contour_fitted_{pose}.glb'); fail = []
    same = max(float(np.abs(new[n][0] - old[n][0]).max()) for n in new if n not in SWAP)
    if len(new) != 399 or same > 1e-3: fail.append(f'count {len(new)}, moved {same}')
    for n in SWAP:
        m = trimesh.Trimesh(*new[n])
        if not m.is_watertight or m.volume <= 0: fail.append(f'{n} open or inside out')
    models = {}; rows = []
    def model(tag, src, n): return models.setdefault((tag, n), bvh(*src[n]))
    box = {n: np.array([v.min(0), v.max(0)]) for n, (v, _) in new.items()}
    for a in SWAP:
        for b in new:
            if a == b or frozenset((a, b)) in MATES or (b in SWAP and b < a) or not near(box[a], box[b], 1.0): continue
            g = gap(model('n', new, a), model('n', new, b)); w = gap(model('o', old, a), model('o', old, b))
            rows.append(dict(pair=[a, b], gap_mm=round(g, 3), before_mm=round(w, 3)))
            if g < w - RUNNING and g < AIR: fail.append(rows[-1])
    changed = [r for r in rows if abs(r['gap_mm'] - r['before_mm']) > .005]
    tips = {d: float((new[f'metal_{d}_distal_tip'][0] @ np.linalg.inv(placement(d, pose))[:3, :3].T + np.linalg.inv(placement(d, pose))[:3, 3])[:, 1].max()) for d in FINGERS}
    return dict(count=len(new), unchanged_max_move_mm=same, pairs=len(rows), hard_end_y_mm={k: round(v, 3) for k, v in tips.items()}, changed_pairs=changed, touching_before_and_after=[r['pair'] for r in rows if r['gap_mm'] == 0 == r['before_mm']]), fail


def sweep(d, base, out):
    """Bend the DIP from 0 to 80 degrees against every part of the hand's middle link."""
    new, old = load(out / 'glb' / 'contour_fork_revision_neutral.glb'), load(base / 'contour_fitted_neutral.glb'); T0 = F.frames()[f'{d}_dip']; rows, fail = {}, []
    fixed = [n for n in (f'metal_{d}_middle_body', f'metal_{d}_pip_cap', f'metal_{d}_proximal_body', f'metal_{d}_pip_bearing') if n in new]; A = {n: bvh(*new[n]) for n in fixed}
    for tag, src in (('new', new), ('before', old)):
        B = {n: bvh(*src[f'metal_{d}_{n}']) for n in P.PARTS}
        for q in np.arange(0, 80.1, 5):
            X = T0 @ F.T(axis=(-1, 0, 0), angle=q) @ np.linalg.inv(T0)
            for n in P.PARTS:
                for f in fixed: k = f'{n} | {f}'; g = gap(A[f], B[n], X); e = rows.setdefault(k, {}); e[tag] = min(e.get(tag, (9e9, 0)), (round(g, 3), float(q)))
    for k, v in rows.items():
        if v['new'][0] < min(v['before'][0] - RUNNING, AIR): fail.append((k, v))
    return dict(min_gap_mm_at_deg=rows), fail


def main():
    a = argparse.ArgumentParser(); a.add_argument('job', choices=('step', 'glb', 'sweep')); a.add_argument('which'); a.add_argument('--base', type=Path, required=True); a.add_argument('--out', type=Path, required=True); o = a.parse_args()
    r, fail = dict(step=step, glb=glb, sweep=sweep)[o.job](o.which, o.base, o.out); r['failures'] = fail; r['pass'] = not fail
    (o.out / f'check_{o.job}_{o.which.replace(":", "_")}.json').write_text(json.dumps(r, indent=1, default=str)); print(o.job, o.which, 'PASS' if not fail else 'FAIL', json.dumps(r, default=str)[:1500]); sys.exit(bool(fail))


if __name__ == '__main__': main()
