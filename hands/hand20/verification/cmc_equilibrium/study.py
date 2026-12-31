"""Run one bounded piece of the study. Each piece writes its own files, so nothing long runs at once.

python -m verification.cmc_equilibrium.study sweep  --nodes 44 --path up --out DIR
"""
from __future__ import annotations

import argparse
import json
import time
from pathlib import Path

import numpy as np

from slim.wiring import routes
from verification.cmc_equilibrium import solve as S

LO, HI = routes.following(S.NAME)[0].limits


def sweep(a):
    """Continue through the travel. A run that meets its time limit resumes from its last angle."""
    path = a.out / f'sweep_{a.path}{"_free" if a.free else ""}_{a.nodes}_{a.step:g}.npz'
    grid = np.linspace(LO, HI, int(round((HI - LO) / a.step)) + 1)
    grid = grid[::-1] if a.path == 'down' else grid
    X, rows = [], []
    if path.exists():
        z = np.load(path)
        X = list(z['x'])
        rows = [{**r, **S.radius(x), **S.zone(x, r['q'])} for x, r in zip(X, json.loads(str(z['rows'])))]
    t0 = time.time()
    if not X:
        x, info = S.settle(S.released(grid[0], a.nodes), grid[0], planes=not a.free)
        X, rows = [x], [info]
    while len(X) < len(grid) and time.time() - t0 < a.seconds:
        i = len(X)
        [(x, info)] = S.follow(X[-1], [grid[i]], grid[i-1], planes=not a.free)
        X.append(x)
        rows.append(info)
    np.savez_compressed(path, x=np.stack(X), rows=json.dumps(rows))
    print(path.name, f'{len(X)}/{len(grid)}', f'{time.time() - t0:.0f} s', 'settled', sum(r['settled'] for r in rows))
    for r in rows:
        print(f"{r['q']:6.2f} R {r['R']:6.3f} w{r['wire']} at {r['along']:.2f} E {r['energy']:.5f} res {r['residual']:.0e} slid {r['slid']:.2f} past zone {r['past_zone']:+.3f} iters<= {r['budget']}")


def _sweep(out, path, nodes, step=2.5):
    z = np.load(out / f'sweep_{path}_{nodes}_{step:g}.npz')
    return {round(r['q'], 3): (x, {**r, **S.radius(x), **S.zone(x, r['q'])}) for x, r in zip(z['x'], json.loads(str(z['rows'])))}


def parts(a):
    """Build modules once and keep their solids, so clearance runs do not rebuild the hand."""
    import cadquery as cq
    from slim import assembly
    for module in a.modules:
        folder = a.out / 'parts' / (module if a.pose == 'neutral' else f'{module}@{a.pose}')
        if (folder / 'index.json').exists():
            continue
        folder.mkdir(parents=True, exist_ok=True)
        t0, index = time.time(), []
        variant = module if module in assembly.SKINS else 'mechanism'
        for k, c in enumerate(assembly.components(variant, a.pose, [module])):
            shape = c.part.shape
            shape.exportBrep(str(folder / f'{k}.brep'))
            index.append(dict(name=c.part.name, link=c.part.link, posed=c.posed_world, file=f'{k}.brep'))
        (folder / 'index.json').write_text(json.dumps(index))
        print(folder.name, len(index), f'{time.time() - t0:.0f} s', flush=True)


def export(a):
    """Tightest exported arc of each shape, with a named copy of slim/electronics.py. Read only."""
    import hashlib
    import importlib.util
    from slim.wiring import shapes
    spec = importlib.util.spec_from_file_location('candidate_electronics', a.electronics)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    sha = hashlib.sha256(a.electronics.read_bytes()).hexdigest()
    print(sha)
    rows = []
    for q in a.angles:
        for kind in a.kinds:
            x, row = _shape(a, kind, q), dict(q=q, kind=kind)
            row['nodes'] = S.radius(x)['R']
            for step in (2.6, 1.3, .65):
                row[f'{step:g}'] = float(min(e.radius() for w in shapes._tails(x) for e in
                                             module.wire_path(w, moving=True, step=step)[0].Edges() if e.geomType() == 'CIRCLE'))
            rows.append(row)
            print(f"q {q:6.2f} {kind:8s} nodes {row['nodes']:.3f} | export at step 2.6 {row['2.6']:.3f}, 1.3 {row['1.3']:.3f}, 0.65 {row['0.65']:.3f}", flush=True)
    (a.out / 'export.json').write_text(json.dumps(dict(electronics_sha256=sha, rows=rows), indent=1))


def between(a):
    """Shapes the hand uses between stored angles are blends. How far are they from the settled shape?"""
    from slim.wiring import shapes
    z = np.load(a.shapes)
    A, X = z[f'{S.NAME}.angles'].astype(float), z[f'{S.NAME}.nodes'].astype(float)
    rows = []
    for i in range(len(A) - 1):
        q = (A[i] + A[i+1]) / 2
        x = .5 * routes.carry(X[i], S.NAME, A[i], q) + .5 * routes.carry(X[i+1], S.NAME, A[i+1], q)
        y, info = S.settle(x, q, planes=False)
        L = np.linalg.norm(np.diff(x, axis=1), axis=2).sum(1)
        rows.append(dict(q=q, off=S.distance(x, y), R_blend=S.radius(x)['R'], R_settled=info['R'], settled=info['settled'],
                         length_error=float(np.abs(L / S.lengths() - 1).max()), past_zone_blend=S.zone(x, q)['past_zone'], past_zone=info['past_zone']))
        print({k: round(v, 4) if isinstance(v, float) else v for k, v in rows[-1].items()}, flush=True)
    (a.out / f'between_{a.tag}.json').write_text(json.dumps(rows, indent=1))


def summary(a):
    """One small table of every sweep, plus the change in bending each wire point sees over the travel."""
    rows = []
    for f in sorted(a.out.glob('sweep_*.npz')):
        path, nodes = f.stem.split('_', 1)[1].rsplit('_', 2)[:2]
        s = _sweep(a.out, path, int(nodes), a.step)
        k = np.stack([S.rod.curvature(x) for x, _ in s.values()])
        rows.append(dict(sweep=path, nodes=int(nodes), angles=len(s), settled=sum(r['settled'] for _, r in s.values()),
                         R_min=min(r['R'] for _, r in s.values()), at=min(s, key=lambda q: s[q][1]['R']),
                         past_zone_max=max(r['past_zone'] for _, r in s.values()), past_zone_min=min(r['past_zone'] for _, r in s.values()),
                         bend_change=float(max(np.linalg.norm(k[i] - k[j], axis=2).max() for i in range(len(k)) for j in range(i)))))
        print({n: round(v, 3) if isinstance(v, float) else v for n, v in rows[-1].items()})
    pairs = []
    for tail in ('', '_free'):
        for u, v in ((('up', 44), ('down', 44)), (('up', 66), ('down', 66)), (('up', 88), ('down', 88)), (('up', 44), ('up', 88))):
            if all((a.out / f'sweep_{p}{tail}_{n}_{a.step:g}.npz').exists() for p, n in (u, v)):
                p, q = (_sweep(a.out, w + tail, n, a.step) for w, n in (u, v))
                d = {k: S.distance(S.resample(p[k][0], 200), S.resample(q[k][0], 200)) for k in p.keys() & q.keys()}
                e = max(abs(p[k][1]['energy'] / q[k][1]['energy'] - 1) for k in d)
                pairs.append(dict(planes=not tail, a=f'{u[0]} {u[1]}', b=f'{v[0]} {v[1]}', angles=len(d), largest=max(d.values()), at=max(d, key=d.get), energy=e))
                print({n: round(w, 4) if isinstance(w, float) else w for n, w in pairs[-1].items()})
    (a.out / 'summary.json').write_text(json.dumps(dict(sweeps=rows, pairs=pairs), indent=1))


def past(a):
    """Continue past both joint limits, as if the joint overran. Wire lengths stay as cut."""
    rows, tail = [], '' if not a.free else '_free'
    for path, end, sign in (('up', HI, 1), ('down', LO, -1)):
        x, info = _sweep(a.out, path + tail, a.nodes)[end]
        rows.append(info)
        for (y, i) in S.follow(x, [end + sign * v for v in (1., 2., 3.2)], end, planes=not a.free):
            rows.append(i)
    for r in rows:
        print(f"q {r['q']:6.1f} R {r['R']:.3f} inner {(r['R'] - S.OD / 2) / S.OD:.2f} OD past zone {r['past_zone']:+.2f} settled {r['settled']}")
    (a.out / f'past{tail}.json').write_text(json.dumps(rows, indent=1))


def _hardware(out, modules):
    import cadquery as cq
    got = []
    for m in modules:
        for r in json.loads((out / 'parts' / m / 'index.json').read_text()):
            got.append((r['name'], r['link'], cq.Shape.importBrep(str(out / 'parts' / m / r['file']))))
    return got


def _shape(a, kind, q):
    """Released, settled, settled without the limit planes (free), or its second resting shape (other)."""
    if kind == 'released':
        return S.released(q)
    path, nodes = dict(settled=('up', a.nodes), free=('up_free', a.nodes), other=('down_free', 88))[kind]
    sweep_ = _sweep(a.out, path, nodes)
    k = min(sweep_, key=lambda v: abs(v - q))
    x, info = S.settle(routes.carry(sweep_[k][0], S.NAME, k, q), q, planes=kind == 'settled')
    assert info['settled'], (kind, q)
    return x


def fit(a):
    """Clearance of the CMC wires to the real solids and to the other bundles, wire surface to surface."""
    from OCP.BRepExtrema import BRepExtrema_DistShapeShape
    from slim.loads import statics
    from slim.profile import delta, drive_frame, pose
    from slim.wiring import check, shapes
    from handcad.core import place

    t0, solids = time.time(), _hardware(a.out, a.modules)
    child = routes.following(S.NAME)[1].name
    jobs = [(p, p) for p in a.poses] if a.poses else [(f'q{q:g}', {S.NAME: q}) for q in a.angles]
    path, rows = a.out / f'fit_{a.tag}.json', []
    for label, p in jobs:
        p = statics.POSES.get(p, p) if isinstance(p, str) else p
        full, D = pose(p), delta(p)
        F, q = drive_frame(S.NAME, full), float(full[S.NAME])
        others = {n: x for n, x in shapes.world(p).items() if n != f'loom_{child}'}
        moved = [(n, place(s, D[k])) for n, k, s in solids]
        boxes = [s.BoundingBox() for _, s in moved]
        for kind in a.kinds:
            local = _shape(a, kind, q)
            x = shapes._tails(local) @ F[:3, :3].T + F[:3, 3]
            wire, near = check._curves(x), 2.5
            lo, hi = x.min((0, 1)) - near, x.max((0, 1)) + near
            gaps = []
            for (n, s), b in zip(moved, boxes):
                if (np.array([b.xmin, b.ymin, b.zmin]) < hi).all() and (np.array([b.xmax, b.ymax, b.zmax]) > lo).all():
                    gaps.append((round(BRepExtrema_DistShapeShape(wire.wrapped, s.wrapped).Value() - S.OD / 2, 3), n))
            gaps.sort()
            loom = min((round(check.lines_gap(x, y), 3), n) for n, y in others.items())
            rows.append(dict(case=label, q=q, kind=kind, R=S.radius(local)['R'], past_zone=S.zone(local, q)['past_zone'], parts=gaps[:5], loom=loom))
            path.write_text(json.dumps(rows, indent=1))
            print(f"{label:13s} q {q:6.2f} {kind:8s} R {rows[-1]['R']:6.3f} past zone {rows[-1]['past_zone']:+.2f} loom {loom[0]:.2f} {loom[1]} | "
                  + ', '.join(f'{n} {g:.2f}' for g, n in gaps[:4]), flush=True)
    print(f'{time.time() - t0:.0f} s')


def covers(a):
    """Gap from the CMC wires to an exported cover mesh at one pose. Surface points 0.3 mm apart or closer."""
    import trimesh
    from scipy.spatial import cKDTree
    from slim.profile import drive_frame, pose
    from slim.wiring import check, shapes
    turn = np.array([[1000., 0, 0, 0], [0, 0, -1000., 0], [0, 1000., 0, 0], [0, 0, 0, 1]])
    full = pose(a.pose)
    F, q = drive_frame(S.NAME, full), full[S.NAME]
    wires = {k: check._dense(shapes._tails(_shape(a, k, q)) @ F[:3, :3].T + F[:3, 3], .2) for k in a.kinds}
    centre = np.concatenate(list(wires.values()))
    lo, hi = centre.min(0) - 12, centre.max(0) + 12
    scene, rows = trimesh.load(a.glb, force='scene'), []
    prefix = tuple(a.prefix)
    for name in scene.graph.nodes_geometry:
        if not name.startswith(prefix):
            continue
        T, g = scene.graph[name]
        m = scene.geometry[g].copy()
        m.apply_transform(turn @ T)
        tri = m.triangles
        tri = tri[((tri.max(1) > lo) & (tri.min(1) < hi)).all(1)]
        if not len(tri):
            continue
        v, f = trimesh.remesh.subdivide_to_size(tri.reshape(-1, 3), np.arange(3 * len(tri)).reshape(-1, 3), .3, max_iter=12)
        tree = cKDTree(v)
        rows.append(dict(part=name, **{k: round(float(tree.query(w)[0].min() - S.OD / 2), 2) for k, w in wires.items()}))
    rows.sort(key=lambda r: min(r[k] for k in a.kinds))
    (a.out / f'covers_{a.tag}.json').write_text(json.dumps(dict(pose=a.pose, q=q, rows=rows), indent=1))
    print(a.tag, a.pose, f'q {q:g}')
    for r in rows[:5]:
        print('  ', r)


def cross(a):
    """Start every grid from the settled shapes of the other grids, at one angle."""
    q, rows, X, tail = a.angle, [], [], '_free' if a.free else ''
    for n in a.grids:
        for m in a.grids:
            for path in ('up', 'down'):
                x, _ = _sweep(a.out, path + tail, m)[q]
                x, info = S.settle(x if m == n else S.resample(x, n), q, planes=not a.free)
                X.append(S.resample(x, 200))
                rows.append(dict(nodes=n, seed=f'{path} {m}', **info))
                print(f"{n} nodes from {path:4s} {m}: R {info['R']:.3f} w{info['wire']} E {info['energy']:.5f} res {info['residual']:.0e}", flush=True)
    D = [[round(S.distance(x, y), 3) for y in X] for x in X]
    (a.out / f'cross{tail}_{q:g}.json').write_text(json.dumps(dict(rows=rows, distance=D), indent=1))
    print('distance between shapes, mm')
    for r in D:
        print(' '.join(f'{v:5.2f}' for v in r))


def starts(a):
    """Random smooth bows of the whole bundle, settled at one angle and grouped by shape."""
    q, n, t0 = a.angle, a.nodes, time.time()
    rng = np.random.default_rng(int(1000 + q) * 100 + n)
    planes, tail = not a.free, '_free' if a.free else ''
    x0, info = S.settle(_sweep(a.out, 'up' + tail, n)[q][0], q, planes=planes)
    groups, tried, lost = [[x0, info, 1]], 0, 0
    while tried < a.count and time.time() - t0 < a.seconds:
        tried += 1
        x, info = S.settle(S.bump(x0, rng, a.size), q, limit=3000, planes=planes)
        if not info['settled']:
            lost += 1
            continue
        for g in groups:
            if S.distance(x, g[0]) < .02:
                g[2] += 1
                break
        else:
            groups.append([x, info, 1])
    groups.sort(key=lambda g: g[1]['energy'])
    rows = [dict(**i, hits=c, from_sweep=S.distance(x, x0))
            for x, i, c in groups]
    np.savez_compressed(a.out / f'starts{tail}_{q:g}_{n}.npz', x=np.stack([g[0] for g in groups]),
                        rows=json.dumps(dict(tried=tried, unsettled=lost, size=a.size, groups=rows)))
    print(f'q {q:g} nodes {n}{tail} bow {a.size} mm: tried {tried}, unsettled {lost}, distinct {len(groups)}, {time.time() - t0:.0f} s')
    for r in rows:
        print(f"  E {r['energy']:.5f} R {r['R']:.3f} hits {r['hits']} {r['from_sweep']:.2f} mm from sweep")


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('piece', choices=('sweep', 'cross', 'starts', 'parts', 'fit', 'export', 'covers', 'between', 'summary', 'past'))
    p.add_argument('--nodes', type=int, default=44)
    p.add_argument('--step', type=float, default=2.5)
    p.add_argument('--path', choices=('up', 'down'), default='up')
    p.add_argument('--modules', nargs='*', default=['thumb', 'palm', 'drives', 'fingers'])
    p.add_argument('--pose', default='neutral')
    p.add_argument('--poses', nargs='*', default=[])
    p.add_argument('--angles', type=float, nargs='*', default=[-15, 0, 15, 30, 45, 55, 65])
    p.add_argument('--kinds', nargs='*', default=['released', 'settled', 'free'])
    p.add_argument('--electronics', type=Path)
    p.add_argument('--shapes', type=Path)
    p.add_argument('--glb', type=Path)
    p.add_argument('--prefix', nargs='*', default=[''])
    p.add_argument('--tag', default='travel')
    p.add_argument('--free', action='store_true', help='leave out the two rear limit planes')
    p.add_argument('--angle', type=float, default=65.)
    p.add_argument('--grids', type=int, nargs='*', default=[44, 66, 88])
    p.add_argument('--count', type=int, default=24)
    p.add_argument('--size', type=float, default=1.5)
    p.add_argument('--seconds', type=float, default=50)
    p.add_argument('--out', type=Path, required=True)
    a = p.parse_args()
    a.out.mkdir(parents=True, exist_ok=True)
    globals()[a.piece](a)
