"""One bounded job: mesh a root, solve six unit wrenches, keep what matters.

python -m engineering.fea.study solve --variant base --h 0.10 --out OUT
python -m engineering.fea.study contact --h 0.15 --force 10 --preload 150 --out OUT

Every fingertip case is a superposition of the unit solutions, see report.py.
"""
from __future__ import annotations

import argparse
import json
import time
from math import hypot
from pathlib import Path

import numpy as np

from slim.architecture import stack as S
from engineering.fea import fem, geometry as G, loads as L

HERE = Path(__file__).parent
MATERIALS = json.loads((HERE/'materials.json').read_text())
VARIANTS = {'drawn': G.DRAWN, 'base': G.BASE, 'soft': G.SOFT, 'free': G.FREE,
            'thick': G.THICK, 'narrow': G.NARROW}
FLANGE_T = 2.40                         # J1506 rotor flange thickness
E_304, NU_304 = 193000., .29
K_FLANGE = E_304/FLANGE_T               # N/mm3, flange as an elastic bed
HEAD_R = 1.2
SCREW_K = 193000.*1.27/2.                # N/mm, M1.6 stress area over about 2 mm
UNITS = np.vstack([np.column_stack([np.eye(3), np.zeros((3, 3))]),
                   np.column_stack([np.zeros((3, 3)), 100*np.eye(3)])])   # N, then 100 N mm


def size(v, h):
    """Fine at both inside corners on the loaded side, coarse elsewhere."""
    x0, rl, ra = v.neck_back, max(v.land_fillet, .05), max(v.arm_fillet, .05)
    screws, web, R, inner = S.ROTOR_YZ, max(.3, 2.5*h), S.ROOT_R, G.INNER

    def f(x, y, z):         # plain floats, Gmsh calls this very often
        r = hypot(y, z)
        ring = hypot(max(x0 - rl - x, x - x0, 0.), max(R - r, r - R - rl, 0.))
        arm = hypot(max(x0 - ra - x, x - x0, 0.), max(inner - ra - y, y - inner, 0.))
        hole = min(hypot(y - a, z - b) for a, b in screws)
        return min(h + .35*ring + .25*max(0., 3. - y), 1.3*h + .35*arm,
                   web + .3*max(0., hole - 1.4), web + .3*max(0., y - inner))
    return f


def meshed(name, h):
    """Mesh once per variant and size. The cache is scratch, never published."""
    import os
    import tempfile
    cache = Path(os.environ.get('ROOT_FEA_CACHE', tempfile.gettempdir()))
    file = cache/f'root_{name}_{int(round(h*1000)):03d}.npz'
    if file.exists():
        with np.load(file) as z:
            return fem.Mesh(z['xyz'], z['tet'], z['tri'], json.loads(str(z['quality'])))
    v = VARIANTS[name]
    m = fem.mesh(G.contract(v), size(v, h), threads=int(os.environ.get('OMP_NUM_THREADS', 1)))
    cache.mkdir(parents=True, exist_ok=True)
    np.savez(file, xyz=m.xyz, tet=m.tet, tri=m.tri, quality=json.dumps(m.quality))
    return m


def picks(v):
    land = lambda p: (abs(p[:, 0] - S.ROOT_BACK) < 1e-5) & (np.hypot(p[:, 1], p[:, 2]) < S.ROOT_R)
    seat = lambda p: (abs(p[:, 0] - (S.FRONT - S.CBORE_DEPTH)) < 1e-5) & (
        np.min([np.hypot(p[:, 1] - a, p[:, 2] - b) for a, b in S.ROTOR_YZ], axis=0) < HEAD_R)
    end = lambda p: abs(p[:, 1] - v.end) < 1e-5
    return land, seat, end


def regions(xyz, v):
    """Named node sets. Artefact zones are reported, never used as strength."""
    x, r, y = xyz[:, 0], np.hypot(xyz[:, 1], xyz[:, 2]), xyz[:, 1]
    tol = .02
    land = (x < min(9.62, v.neck_back - v.land_fillet - tol)) & (r < S.ROOT_R + tol)
    lf, af = max(v.land_fillet, .12), max(v.arm_fillet, .12)
    fl = ~land & (x < v.neck_back + tol) & (r > S.ROOT_R - tol) & (r < S.ROOT_R + lf + tol) & (y > 0)
    fa = (x > v.neck_back - af - tol) & (x < v.neck_back + tol) & (y > G.INNER - af - tol) & (y < G.INNER + tol)
    hole = np.min([np.hypot(xyz[:, 1] - a, xyz[:, 2] - b) for a, b in S.ROTOR_YZ], axis=0) < S.CBORE_R + tol
    front = (x > S.FRONT - tol) & (y > 5.8) & (y < 8.6) & ~hole
    return {'land_fillet': fl & ~fa, 'arm_fillet': fa, 'screw_recess': hole & ~land,
            'neck_front': front, 'contact_edge_artefact': land,
            'load_face_artefact': y > v.end - 1.}


def solve(name, h, material='17-4PH H900', bed=1., out=None, save=False):
    t0, v = time.time(), VARIANTS[name]
    mat = MATERIALS['materials'][material]
    D = fem.elasticity(mat['E_MPa'], mat['nu'])
    m = meshed(name, h)
    land, _, end = (fem.Patch.pick(m, p) if i != 1 else None for i, p in enumerate(picks(v)))
    t1 = time.time()
    K, volume = fem.stiffness(m, D)
    kt = 1/(2*(1 + NU_304))
    bed_k = bed*K_FLANGE*np.array([1, kt, kt])
    A = K + land.springs(bed_k)
    c = np.array([S.FRONT - (S.FRONT - G.STEP)/2, v.end, 0.])
    F = np.column_stack([end.wrench(w[:3], w[3:], c) for w in UNITS])
    fac = fem.Factor(A)
    u, res = fac.solve(F)
    fac.close()
    reg = regions(m.xyz, v)
    keep = np.unique(np.concatenate([np.flatnonzero(reg[k]) for k in
                                     ('land_fillet', 'arm_fillet', 'screw_recess', 'neck_front')]))
    keep = np.union1d(keep, np.unique(m.tri[:, :3]))
    sig, scatter, motion, balance = [], [], [], []
    for i in range(6):
        s, d = fem.stress(m, D, u[:, i])
        sig.append(s[keep])
        scatter.append(d[keep])
        motion.append(np.concatenate(end.rigid(u[:, i], c)))
        q = -land.displacement(u[:, i])*bed_k
        got = np.concatenate([land.w @ q, (land.w[:, None]*np.cross(land.x - c, q)).sum(0)])
        balance.append(got + UNITS[i])
    peak_bed = land.displacement(u[:, 0])[:, 0]*bed*K_FLANGE
    info = {'variant': v.record(), 'h_fillet_mm': h, 'material': material, 'bed_factor': bed,
            'nodes': len(m.xyz), 'dofs': m.dofs, 'tets': len(m.tet), **m.quality,
            'cad_volume_mm3': G.contract(v).Volume(), 'mesh_volume_mm3': volume,
            'relative_residual_max': float(res.max()),
            'reaction_error_max': float(np.abs(balance/np.array([1]*3 + [100]*3)).max()),
            'land_area_mm2': float(land.area), 'land_pull_peak_MPa_per_N': float(peak_bed.max()),
            'mesh_s': round(t1 - t0, 1), 'total_s': round(time.time() - t0, 1)}
    if out:
        out = Path(out)
        out.mkdir(parents=True, exist_ok=True)
        tag = f'{name}_{int(round(h*1000)):03d}_{"s" if mat["E_MPa"] > 1e5 else "a"}_{bed:g}'
        np.savez_compressed(out/f'{tag}.npz', xyz=m.xyz[keep], sig=np.array(sig, 'f4'),
                            scatter=np.array(scatter, 'f4'), motion=motion, c=c,
                            u=np.array([u[:, i].reshape(-1, 3)[keep] for i in range(6)], 'f4'),
                            tri=np.searchsorted(keep, m.tri[:, :3]),
                            **{f'r_{k}': r[keep] for k, r in reg.items()})
        (out/f'{tag}.json').write_text(json.dumps(info, indent=1))
    return info


def contact(h, force, preload, name='base', joint='middle_spread', direction='press', limit=25, out=None):
    """Unbonded land: compression only, five elastic screws, optional preload.

    Friction is ignored, so the screws carry all shear. A bounding model for a
    loose or lightly clamped joint.
    """
    t0, v = time.time(), VARIANTS[name]
    mat = MATERIALS['materials']['17-4PH H900']
    D = fem.elasticity(mat['E_MPa'], mat['nu'])
    m = meshed(name, h)
    land, seat, end = (fem.Patch.pick(m, p) for p in picks(v))
    K, _ = fem.stiffness(m, D)
    p, n = L.tip_in_drive(joint, direction)
    f_load = end.wrench(force*n, (0, 0, 0), p)
    which = np.argmin([np.hypot(seat.x[:, 1] - a, seat.x[:, 2] - b) for a, b in S.ROTOR_YZ], axis=0)
    area = np.bincount(which, seat.w, 5)
    ks = (SCREW_K/area)[which][:, None]*np.ones(3)
    t = np.zeros((len(seat.w), 3))
    t[:, 0] = -preload/area[which]
    f = f_load + seat.traction(t)
    closed, held = np.ones(len(land.w), bool), np.ones(5, bool)
    for step in range(1, limit + 1):
        sub = land.subset(closed)
        k = ks*np.column_stack([held[which], np.ones((len(which), 2))])
        fac = fem.Factor(K + seat.springs(k) + sub.springs((K_FLANGE, 0, 0)))
        u, res = fac.solve(f)
        fac.close()
        u = u.ravel()
        new = land.displacement(u)[:, 0] < 0
        pull = np.bincount(which, seat.w*seat.displacement(u)[:, 0]*ks[:, 0], 5) + preload
        hold = pull > 0 if preload == 0 else held       # a loose head cannot push
        flips = int((new != closed).sum() + (hold != held).sum())
        if not flips:
            break
        closed, held = new, hold
    s, _ = fem.stress(m, D, u)
    vm, reg = fem.von_mises(s), regions(m.xyz, v)
    pull = np.where(held, pull, 0.)
    press = -land.displacement(u)[:, 0]*K_FLANGE*closed
    total = land.w @ press - pull.sum() + force*n[0]
    info = {'model': 'compression-only land, elastic screws', 'joint': joint, 'direction': direction,
            'force_N': force, 'preload_N_each': preload, 'h_fillet_mm': h, 'dofs': m.dofs,
            'iterations': step, 'converged': flips == 0, 'relative_residual': float(res.max()),
            'axial_balance_N': float(total), 'screw_tension_N': pull.round(1).tolist(),
            'land_closed_fraction': float(land.w[closed].sum()/land.area),
            'tip_mm': end.rigid(u, p)[0].round(4).tolist(),
            'peak_vm_MPa': {k: float(vm[r].max()) for k, r in reg.items() if r.any()},
            'peak_at_xyz': {k: m.xyz[r][vm[r].argmax()].round(2).tolist() for k, r in reg.items() if r.any()},
            'total_s': round(time.time() - t0, 1)}
    if out:
        Path(out).mkdir(parents=True, exist_ok=True)
        (Path(out)/f'contact_{name}_{force:g}_{preload:g}_{int(round(h*1000)):03d}.json').write_text(json.dumps(info, indent=1))
    return info


if __name__ == '__main__':
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('what', choices=('solve', 'contact'))
    cli.add_argument('--variant', default='base', choices=VARIANTS)
    cli.add_argument('--h', type=float, default=.15)
    cli.add_argument('--material', default='17-4PH H900')
    cli.add_argument('--bed', type=float, default=1.)
    cli.add_argument('--force', type=float, default=10.)
    cli.add_argument('--preload', type=float, default=0.)
    cli.add_argument('--out')
    a = cli.parse_args()
    print(json.dumps(solve(a.variant, a.h, a.material, a.bed, a.out) if a.what == 'solve' else
                     contact(a.h, a.force, a.preload, a.variant, out=a.out), indent=1))
