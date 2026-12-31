"""Settle one wire case with no phantom planes, then measure it against real parts and covers.

    python -m engineering.cmc_retention.check parts DIR           # once: thumb, motors and palm solids
    python -m engineering.cmc_retention.check sweep DIR CASE ...
    python -m engineering.cmc_retention.check fit DIR CASE ...
    python -m engineering.cmc_retention.check clamps DIR CASE ...

Covers come from `covers build DIR/covers family:pose`. Gaps are jacket surface to part, mm.
Parts are triangle meshes, off by up to .02 mm, and wires are sampled every .17 mm.
"""
from __future__ import annotations

import argparse
from dataclasses import replace
import json
from pathlib import Path

import numpy as np

from engineering.cmc_retention import keeper, model as M
from slim import profile as P
from slim.wiring import routes

THIN = keeper.Bridge(under=10.80, roof=.10, near=6.1)     # only this one clears the Seam cloth
CASES = {                                                 # added cut length per wire, keeper
    'as_cut': (0., None), 'as_cut_plus50': (.5, None), 'as_cut_thin_keeper': (0., THIN),
    'short50': (-.5, None), 'short50_plus10': (-.4, None), 'short50_minus10': (-.6, None),
    'short50_alt': ((-.4, -.6, -.4, -.6), None), 'short50_alt_other': ((-.6, -.4, -.6, -.4), None),
}
COVERS = [('seam', p) for p in ('open', 'neutral', 'pinch_index', 'rest', 'personal')]
COVERS += [('pearl', p) for p in ('open', 'neutral', 'rest', 'personal')]
MODULES = ('drives', 'thumb', 'palm')
UP = (25., 35., 45., 55., 65.)


def down():
    named = {round(P.pose(p)['thumb_cmc'], 3) for _, p in COVERS}
    return sorted({25., 15., -10., -15., *named}, reverse=True)


def sweep(folder, case):
    trim, bridge = CASES[case]
    trim = np.array(trim) if np.ndim(trim) else trim
    extra = keeper.obstacles(bridge) if bridge else ()
    start = None
    if bridge:      # wires are dressed under the keeper before it goes on
        start = M.sweep(trim=trim, path=[25.], planes=True)[0][25.][0]
    s, L = M.sweep(trim=trim, path=down(), extra=extra, start=start)
    s |= M.sweep(trim=trim, path=UP, extra=extra, start=start)[0]
    q = sorted(s)
    np.savez(folder / f'case_{case}.npz', q=q, x=np.stack([s[k][0] for k in q]), L=L,
             rows=json.dumps([s[k][1] for k in q]))
    print(case, L.round(2), M.brief(s), flush=True)


def parts(folder):
    from slim import assembly
    out = folder / 'parts'
    out.mkdir(parents=True, exist_ok=True)
    index = []
    for module in MODULES:
        for k, c in enumerate(assembly.components('mechanism', 'neutral', [module])):
            if 'thumb' in c.part.name or c.part.name in ('palm_frame', 'palm_guard'):
                file = f'{module}_{k}.brep'
                c.part.shape.exportBrep(str(out / file))
                index.append(dict(name=c.part.name, link=c.part.link, file=file))
    (out / 'index.json').write_text(json.dumps(index))


def mesh(shape, tol=.02):
    import trimesh
    v, t = shape.tessellate(tol, .15)
    m = trimesh.Trimesh([p.toTuple() for p in v], t)
    m.merge_vertices()
    return m


def dense(x, n=200):
    f, u = np.linspace(0, 1, n), np.linspace(0, 1, x.shape[1])
    return np.stack([np.stack([np.interp(f, u, w[:, k]) for k in range(3)], 1) for w in x])


def tails(r, arriving):
    """Clamped and soldered centre lines on one motor back, in that motor's frame."""
    k = np.linspace(0, routes.CLAMP + routes.LAND, 40)[:, None]
    ends = routes.strip(r.y, r.z, r.enter) if arriving else routes.start_strip(r)
    return np.concatenate([p + (k if arriving else -k) * t for p, t in ends])


def nearest(m, p):
    """Signed gap from points to a closed mesh, negative inside. Skips meshes over 5 mm away."""
    import trimesh
    if (p.min(0) > m.bounds[1] + 5).any() or (p.max(0) < m.bounds[0] - 5).any():
        return np.inf
    d = trimesh.proximity.closest_point(m, p)[1]
    near = d < 1.
    if near.any() and m.is_watertight:
        d[near] *= np.where(m.contains(p[near]), -1, 1)
    return float(d.min())


def fit(folder, case):
    import cadquery as cq
    from scipy.spatial import cKDTree
    z = np.load(folder / f'case_{case}.npz')
    shapes = {round(float(q), 3): dense(x) for q, x in zip(z['q'], z['x'])}
    neutral, best = P.pose('neutral'), {}

    def keep(name, gap, q):
        if gap < best.get(name, (np.inf,))[0]:
            best[name] = round(float(gap), 3), q
    solids = [(r, mesh(cq.Shape.importBrep(str(folder / 'parts' / r['file']))))
              for r in json.loads((folder / 'parts/index.json').read_text())]
    stored = np.load(routes.__file__.replace('routes.py', 'shapes.npz'))
    for q, x in shapes.items():
        pose = {**neutral, 'thumb_cmc': q}
        F, W = P.drive_frame('thumb_cmc', pose), P.delta(pose)
        p = x.reshape(-1, 3)
        world = p @ F[:3, :3].T + F[:3, 3]
        for r, m in solids:
            D = W[r['link']]
            keep(r['name'], nearest(m, (world - D[:3, 3]) @ D[:3, :3]) - M.OD / 2, q)
        T = routes._relative(M.NAME, q)
        far = (p - T[:3, 3]) @ T[:3, :3]
        tree = cKDTree(p)
        keep('leaving tails on MCP back', cKDTree(tails(routes.route('thumb_mcp'), False)).query(far)[0].min() - M.OD, q)
        keep('arriving tails on CMC back', cKDTree(tails(routes.route('thumb_opposition'), True)).query(p)[0].min() - M.OD, q)
        for a, y in zip(stored['thumb_mcp.angles'], stored['thumb_mcp.nodes']):
            y = dense(y).reshape(-1, 3) @ T[:3, :3].T + T[:3, 3]
            keep('wires over thumb MCP', tree.query(y)[0].min() - M.OD, q)
        for a, y in zip(stored['thumb_opposition.angles'], stored['thumb_opposition.nodes']):
            s = {**neutral, 'thumb_opposition': float(a)}
            G = np.linalg.inv(P.drive_frame('thumb_cmc', s)) @ P.drive_frame('thumb_opposition', s)
            y = dense(y).reshape(-1, 3) @ G[:3, :3].T + G[:3, 3]
            keep('wires over thumb opposition', tree.query(y)[0].min() - M.OD, q)
    covers = {}
    for family, name in COVERS:
        pose = P.pose(name)
        F = P.drive_frame('thumb_cmc', pose)
        p = shapes[round(pose['thumb_cmc'], 3)].reshape(-1, 3) @ F[:3, :3].T + F[:3, 3]
        m = mesh(cq.Shape.importBrep(str(folder / 'covers' / f'{family}_{name}' / 'skin.brep')))
        covers[f'{family} {name}'] = round(nearest(m, p) - M.OD / 2, 3)
    hardware = dict(sorted(best.items(), key=lambda t: t[1][0])[:9])
    (folder / f'fit_{case}.json').write_text(json.dumps(dict(hardware=best, covers=covers), indent=1))
    print(case, '\n  covers', covers, '\n  hardware (gap, CMC angle)', hardware, flush=True)


def clamps(folder, case):
    """Free wires to the other row's clamp cap on each motor back. `turned` is the arriving
    row at -67.77, the opposition route proposed on 30 December 2026."""
    from scipy.spatial import cKDTree
    from slim import electronics
    z = np.load(folder / f'case_{case}.npz')
    arrive = routes.route('thumb_opposition')
    turned = replace(arrive, enter=-67.77)
    cap = lambda box, inward: mesh(electronics._clamp(box, inward))
    caps = {'leaving cap on MCP back': cap(routes.out_strip(routes.route('thumb_mcp')), -1),
            'arriving cap on CMC back': cap(routes.in_strip(arrive), 1),
            'turned cap on CMC back': cap(routes.in_strip(turned), 1)}
    row = {k: (np.inf, 0) for k in (*caps, 'turned tails')}
    for q, x in zip(z['q'], z['x']):
        p = dense(x).reshape(-1, 3)
        T = routes._relative(M.NAME, float(q))
        far = (p - T[:3, 3]) @ T[:3, :3]
        got = {k: nearest(m, far if 'MCP' in k else p) - M.OD / 2 for k, m in caps.items()}
        got['turned tails'] = cKDTree(tails(turned, True)).query(p)[0].min() - M.OD
        for k, v in got.items():
            row[k] = min(row[k], (round(float(v), 3), round(float(q), 2)))
    (folder / f'clamps_{case}.json').write_text(json.dumps(row, indent=1))
    print(case, row, flush=True)


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('step', choices=('parts', 'sweep', 'fit', 'clamps'))
    p.add_argument('folder', type=Path)
    p.add_argument('cases', nargs='*', choices=[*CASES, []])
    a = p.parse_args()
    if a.step == 'parts':
        parts(a.folder)
    for c in a.cases:
        dict(sweep=sweep, fit=fit, clamps=clamps)[a.step](a.folder, c)
