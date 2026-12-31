"""Slim thumb yokes: section scan and whole-link FEA, straight thumb.

python -m engineering.fea.thumb sections --out OUT
python -m engineering.fea.thumb solve --h 0.45 --out OUT
"""
from __future__ import annotations

import argparse
import hashlib
import json
import time
from pathlib import Path

import cadquery as cq
import numpy as np

from slim import profile as P, thumb as T
from slim.architecture import stack as S
from engineering.fea import fem, loads as L, study

LINKS = {'thumb_opposition': ('thumb_cmc', T._opposition), 'thumb_cmc': ('thumb_mcp', T._cmc),
         'thumb_mcp': ('thumb_ip', T._mcp)}
MATERIAL = {'thumb_opposition': '7075-T651', 'thumb_cmc': '17-4PH H900', 'thumb_mcp': '7075-T651'}


def tip(joint, d):
    """Straight-thumb tip and unit force, drive frame of `joint`. d is in the last link."""
    inv = np.linalg.inv(P.drive_frame(joint))
    p = inv[:3, :3] @ P.tips()['thumb'] + inv[:3, 3]
    n = inv[:3, :3] @ P.frames()['thumb_ip'][:3, :3] @ np.asarray(d, float)
    return p, n/np.linalg.norm(n)


def directions(n=300):
    k = np.arange(n) + .5
    z, a = 1 - k/n, np.pi*(1 + 5**.5)*k
    r = np.sqrt(1 - z*z)
    return np.vstack([np.column_stack([r*np.cos(a), r*np.sin(a), z]), np.eye(3)])


def cut(shape, y, t=.02):
    """Area, centroid and points of the section at Y, from a thin slab."""
    slab = shape.intersect(cq.Solid.makeBox(80, t, 80, (-40, y - t/2, -40)))
    solids = slab.Solids()
    if not solids:
        return None
    pts, w, corners = [], [], []
    for s in solids:
        for f in s.Faces():
            if abs(f.normalAt().y) > .99 and f.Center().y > y:
                v, tri = f.tessellate(.01, .1)
                corners += [(q.x, q.z) for q in v]
                X = np.array([(q.x, q.z) for q in v])[np.array(tri)]
                e, g = X[:, 1] - X[:, 0], X[:, 2] - X[:, 0]
                a = abs(e[:, 0]*g[:, 1] - e[:, 1]*g[:, 0])/2
                pts.append((X + np.roll(X, 1, 1))/2)            # edge midpoints, exact to degree 2
                w.append(np.repeat(a[:, None]/3, 3, 1))
    X, w = np.concatenate(pts).reshape(-1, 2), np.concatenate(w).ravel()
    c = w @ X/w.sum()
    r = X - c
    I = np.einsum('p,pi,pj', w, r, r)
    return {'pieces': len(solids), 'area': float(w.sum()), 'c': c, 'I': I, 'corners': np.array(corners) - c}


def bending(sec, joint, y, force):
    """Largest beam stress over tip directions. Section taken as connected."""
    best = (0, None)
    for d in directions():
        p, n = tip(joint, d)
        f = force*n
        M = np.cross(p - np.array([sec['c'][0], y, sec['c'][1]]), f)
        # sigma = g.r with integral(sigma z) = Mx and integral(sigma x) = -Mz
        g = np.linalg.solve(sec['I'], [-M[2], M[0]])
        s = abs(sec['corners'] @ g + f[1]/sec['area']).max()
        best = max(best, (float(s), d.round(2).tolist()), key=lambda q: q[0])
    return best


def sections():
    out = {'thumb.py_sha256': hashlib.sha256(Path(T.__file__).read_bytes()).hexdigest(), 'force_N': 2.}
    for joint, (target, make) in LINKS.items():
        body = make()
        end = (np.linalg.inv(P.drive_frame(joint)) @ P.drive_frame(target))[1, 3]
        rows = []
        for y in np.arange(6.75, end - 8., .25):
            s = cut(body, y)
            if s:
                stress, d = bending(s, joint, y, 2.)
                rows.append({'y': round(float(y), 2), 'pieces': s['pieces'], 'area_mm2': round(s['area'], 2),
                             'bending_MPa': round(stress, 1), 'worst_direction': d})
        out[joint] = rows
    return out


def solve(joint, h, force=2.):
    t0, (target, make), material = time.time(), LINKS[joint], MATERIAL[joint]
    mat = study.MATERIALS['materials'][material]
    D = fem.elasticity(mat['E_MPa'], mat['nu'])
    F = np.linalg.inv(P.drive_frame(joint)) @ P.drive_frame(target)
    inv, body = np.linalg.inv(F), make()
    m = fem.mesh(body, lambda x, y, z: h + .12*max(0., 6. - y) + .12*max(0., y - 14.), h_max=1.3)

    def ears(p):
        q = p @ inv[:3, :3].T + inv[:3, 3]
        near = np.min([np.hypot(q[:, 1] - a, q[:, 2] - b) for a, b in S.EAR_YZ], axis=0) < 1.6
        return (abs(q[:, 0] - S.SEAT_FRONT) < 1e-5) & near

    land = fem.Patch.pick(m, lambda p: (abs(p[:, 0] - S.ROOT_BACK) < 1e-5) & (np.hypot(p[:, 1], p[:, 2]) < S.ROOT_R))
    seat = fem.Patch.pick(m, ears)
    p, _ = tip(joint, (1, 0, 0))
    K, volume = fem.stiffness(m, D)
    ear_k = 193000/1.5
    kt = 1/(2*(1 + study.NU_304))
    bed_k = study.K_FLANGE*np.array([1., kt, kt])
    A = K + land.springs(bed_k) + seat.springs(ear_k)
    A = fem.with_body(A, *seat.rigid_body(ear_k, p))
    F = np.zeros((m.dofs + 6, 3))
    F[-6:-3] = np.eye(3)
    fac = fem.Factor(A)
    u, res = fac.solve(F)
    fac.close()
    u = u[:-6]
    react = np.array([land.w @ (-land.displacement(u[:, i])*bed_k) for i in range(3)])
    balance = float(np.abs(react + np.eye(3)).max())
    sig = np.array([fem.stress(m, D, u[:, i])[0] for i in range(3)])
    y, r = m.xyz[:, 1], np.hypot(m.xyz[:, 1], m.xyz[:, 2])
    zones = {'neck, Y 6.7 to 9': (y > 6.7) & (y < 9), 'knee, Y 9 to 14': (y >= 9) & (y < 14),
             'seat, Y > 14': y >= 14}
    rows = {}
    for name, on in zones.items():
        s = sig[:, on]
        best = max(((fem.von_mises(np.tensordot(force*tip(joint, d)[1], s, (0, 0))), d) for d in directions(120)),
                   key=lambda q: q[0].max())
        i = best[0].argmax()
        rows[name] = {'peak_vm_MPa': float(best[0].max()), 'p99_5_vm_MPa': float(np.percentile(best[0], 99.5)),
                      'at_xyz': m.xyz[on][i].round(2).tolist(), 'direction': best[1].round(2).tolist()}
    return {'joint': joint, 'thumb_py_sha256': hashlib.sha256(Path(T.__file__).read_bytes()).hexdigest(), 'h_mm': h, 'material': material, 'force_N': force, 'dofs': m.dofs, **m.quality,
            'relative_residual': float(res.max()), 'force_balance_error': balance, 'cad_volume_mm3': body.Volume(), 'mesh_volume_mm3': volume,
            'zones': rows, 'total_s': round(time.time() - t0, 1)}


if __name__ == '__main__':
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('what', choices=('sections', 'solve'))
    cli.add_argument('--joint', default='thumb_opposition', choices=LINKS)
    cli.add_argument('--h', type=float, default=.45)
    cli.add_argument('--out', type=Path, default=Path('.'))
    a = cli.parse_args()
    a.out.mkdir(parents=True, exist_ok=True)
    r = sections() if a.what == 'sections' else solve(a.joint, a.h)
    name = 'thumb_sections' if a.what == 'sections' else f'{a.joint}_{int(a.h*1000)}'
    (a.out/f'{name}.json').write_text(json.dumps(r, indent=1))
    print(json.dumps(r, indent=None if a.what == 'sections' else 1))
