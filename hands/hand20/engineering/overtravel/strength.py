"""Load screen for the arch and the wedge. Linear elastic, nominal sizes, not a rating.

python -m engineering.overtravel.strength --out strength.json

The arch is meshed as a structured block between its two flat ends, with the
10-node elements of engineering/fea/fem.py. Both ends only push. The child face
turns as one rigid plane about the joint axis until it carries the torque.
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np
import scipy.sparse as sp
from scipy.optimize import nnls
from scipy.sparse.linalg import splu

from engineering.fea import fem
from engineering.overtravel import limiter as L

STEEL = (197000., .272)
PETG, PETG_YIELD = (1900., .38), 35.     # assumed for a good print, loaded in the layer plane
RATED, PEAK = .35, .90              # N m, published for the J1506, not measured
# Peak neck stress per N mm of sideways bending, from engineering/fea results.
NECK_X = 10.575
NECK = {'mcp': (459. / (7. * (49.956 + 27.344 + 24.187 - 8.)), '17-4PH H900', 1103.),
        'pip': (325.7 / (10. * (27.344 + 24.187 - 8.)), '7075-T651', 372.),
        'dip': (325.7 / (10. * (27.344 + 24.187 - 8.)), '7075-T651', 372.)}


def block(joint, nx=5, ns=36, nt=2, inner=L.INNER, past=L.PAST, proud=0.):
    """Structured tetrahedra on the arch, ear hole and rear notch left out."""
    x0, x1 = L.EAR_FRONT, L.ARCH_END[L.kind(joint)]
    X = np.unique(np.r_[np.linspace(x0, max(x0 + 1e-6, L.LAND_X[L.kind(joint)]), nx + 1),
                        np.linspace(L.LAND_X[L.kind(joint)], x1, nx + 1)].round(9))
    X = np.sort(np.r_[X, (X[1:] + X[:-1]) / 2])
    o, n, u = L.far_face(joint, past)
    low = L.land_top(joint, x1, past) - L.LAND_TALL
    foot, back = 4.6 if L.kind(joint) == 'mcp' else 3.6, L.PARENT_Y + L.SEAT
    s = np.linspace(0, 1, 2 * ns + 1)
    t = np.linspace(0, 1, 2 * nt + 1)
    end = 4 / (2 * ns)                      # the two solid ends, on element edges
    P = np.zeros((len(X), len(s), len(t), 3))
    fine = np.linspace(0, 180, 1801)
    for i, x in enumerate(X):
        r = L.contour(joint, x, fine) + proud
        y, z = r * np.cos(np.radians(fine)), r * np.sin(np.radians(fine))
        side = (y - o[0]) * n[0] + (z - o[1]) * n[1]
        good = np.flatnonzero((side <= 0) & (y >= back))
        a, b = fine[good[0]], fine[good[-1]]
        ang = a + (b - a) * s
        rr = np.interp(ang, fine, r)
        top = np.column_stack([rr * np.cos(np.radians(ang)), rr * np.sin(np.radians(ang))])
        top[0] = [o[0] + u[0] * ((top[0, 1] - o[1]) / u[1]), top[0, 1]]
        top[-1, 0] = back
        # Lower line: up the far face, round the barrel arc, down to the parent face.
        lo = np.array([o[0] + low * u[0], o[1] + low * u[1]])
        a0 = np.degrees(np.arctan2(lo[1] - .4, L.SHIFT + np.sqrt(inner**2 - (lo[1] - .4)**2)))
        a1 = 180 - np.degrees(np.arcsin(foot / inner))
        w = np.clip((s - end) / (1 - 2 * end), 0, 1)
        arc = np.radians(a0 + (a1 - a0) * w)
        d = L.SHIFT * (np.cos(arc) > 0)
        ri = d * np.cos(arc) + np.sqrt(inner**2 - (d * np.sin(arc))**2)
        bot = ri[:, None] * np.column_stack([np.cos(arc), np.sin(arc)])
        k = s < end - 1e-9
        bot[k] = lo + (bot[~k][0] - lo) * (s[k] / end)[:, None]
        k = s > 1 - end + 1e-9
        bot[k] = bot[~k][-1] + (np.array([back, foot]) - bot[~k][-1]) * ((s[k] - 1 + end) / end)[:, None]
        P[i, :, :, 0] = x
        P[i, :, :, 1:] = bot[:, None] + (top - bot)[:, None] * t[None, :, None]
    # Step the far face back where it must not touch.
    ids = np.arange(P[..., 0].size).reshape(P.shape[:3])
    tets, c = [], [(0, 0, 0), (2, 0, 0), (2, 2, 0), (0, 2, 0), (0, 0, 2), (2, 0, 2), (2, 2, 2), (0, 2, 2)]
    split = ((0, 1, 2, 6), (0, 2, 3, 6), (0, 3, 7, 6), (0, 7, 4, 6), (0, 4, 5, 6), (0, 5, 1, 6))
    for i in range(0, len(X) - 1, 2):
        for j in range(0, 2 * ns, 2):
            for k in range(0, 2 * nt, 2):
                for q in split:
                    v = [np.array(c[a]) + (i, j, k) for a in q]
                    mid = [(v[a] + v[b]) // 2 for a, b in fem.EDGES]
                    tets.append([ids[tuple(p)] for p in (*v, *mid)])
    tet, xyz = np.array(tets), P.reshape(-1, 3)
    e = xyz[tet[:, 1:4]] - xyz[tet[:, :1]]
    if np.linalg.det(e).mean() < 0:
        tet = tet[:, [0, 2, 1, 3, 6, 5, 4, 7, 9, 8]]
    faces = {}
    for f, m in (((0, 1, 2), (4, 5, 6)), ((0, 1, 3), (4, 9, 7)), ((0, 2, 3), (6, 8, 7)), ((1, 2, 3), (5, 8, 9))):
        for row in tet[:, [*f, *m]]:
            faces.setdefault(tuple(sorted(row[:3])), []).append(row)
    tri = np.array([v[0] for v in faces.values() if len(v) == 1])
    return fem.Mesh(xyz, tet, tri), (o, n, u, back)


def parent_face(joint, x, z):
    """True where the rounded end of the parent link really has a flat face."""
    half, top, r = (6.5, 6.6, 1.8) if L.kind(joint) == 'mcp' else (6.0, 7.1, 3.2)
    dx, dz = np.maximum(x - (half - r), 0), np.maximum(z - (top - r), 0)
    return np.hypot(dx, dz) <= r


class Arch:
    """One factored arch. Contact is a small push-only problem on the end nodes."""

    def __init__(self, joint, material=STEEL, **k):
        self.joint, self.kd = joint, L.kind(joint)
        m, (o, n, u, back) = block(joint, **k)
        self.m = m
        self.D = fem.elasticity(*material)
        K, self.volume = fem.stiffness(m, self.D)
        K = K + sp.triu(K, 1).T
        x = m.xyz
        ends = np.unique(m.tri)
        plane = (x[:, 1] - o[0]) * n[0] + (x[:, 2] - o[1]) * n[1]
        self.near = ends[(abs(x[ends, 1] - back) < 1e-6) & parent_face(joint, x[ends, 0], x[ends, 2])]
        high = (x[:, 1] - o[0]) * u[0] + (x[:, 2] - o[1]) * u[1]
        floor = L.land_top(joint, L.LAND_X[self.kd]) - L.LAND_TALL
        self.far = ends[(abs(plane[ends]) < 1e-6) & (x[ends, 0] > L.LAND_X[self.kd] - 1e-6)
                        & (high[ends] > floor)]
        self.away = (abs(x[:, 1] - back) > .8) & (abs(plane) > .8)
        # A hair of ground stiffness removes the free motions. The parent face
        # holds the part sideways, which stands for friction and its screw.
        ground = np.full(m.dofs, 1e-5)
        for axis in (0, 2):
            ground[3 * self.near + axis] += 2e4
        self.ground = ground
        self.lu = splu((K + sp.diags(ground)).tocsc(), permc_spec='MMD_AT_PLUS_A',
                       options={'SymmetricMode': True})
        nc, nf = len(self.near), len(self.far)
        B = np.zeros((m.dofs, nc + nf))         # unit pushes onto the arch
        B[3 * self.near + 1, np.arange(nc)] = 1.
        for i in (0, 1):
            B[3 * self.far + 1 + i, nc + np.arange(nf)] = -n[i]
        self.B, self.U = B, self.lu.solve(B)
        self.C = B.T @ self.U
        self.lever = np.r_[np.zeros(nc), x[self.far, 2] * n[0] - x[self.far, 1] * n[1]]

    def load(self, torque=PEAK):
        """Smallest-energy push-only forces that carry the torque."""
        n, m = len(self.lever), self.m
        soft = 1e-7 * np.trace(self.C) / n
        R = np.linalg.cholesky(self.C + soft * np.eye(n)).T
        w = 1e3 * np.abs(R).max() / self.lever.max()
        A = np.vstack([R, w * self.lever])
        f, _ = nnls(A, np.r_[np.zeros(n), w * torque * 1000.], maxiter=20000)
        v = self.U @ f
        gap = self.C @ f                        # equals the turn times the lever where touching
        nc = len(self.near)
        far, near = f[nc:], f[:nc]
        turn = (gap[nc:] @ far) / (self.lever[nc:] @ far)
        x, F = m.xyz, far.sum()
        s, scatter = fem.stress(m, self.D, v)
        vm = fem.von_mises(s)
        i = np.flatnonzero(self.away)[np.argmax(vm[self.away])]
        at = far @ x[self.far] / F
        grip = (v * self.ground).reshape(-1, 3).sum(0)
        r = np.hypot(x[:, 1], x[:, 2])
        d = v.reshape(-1, 3)
        lift = (d[:, 1] * x[:, 1] + d[:, 2] * x[:, 2]) / r
        crown = abs(x[:, 1]) < 4.
        per, alloy, strong = NECK[self.kd]
        bend = F * (NECK_X - at[0])
        return {
            'torque_Nm': torque, 'dofs': m.dofs, 'volume_mm3': round(self.volume, 2),
            'torque_error': round(abs(self.lever @ f / (torque * 1000.) - 1), 6),
            'balance_error': round(abs(near.sum() / (F * -self.B[3 * self.far[0] + 1, nc]) - 1), 5),
            'push_N': round(F, 1), 'push_at_xyz': np.round(at, 2).tolist(),
            'parent_at_xyz': np.round(near @ x[self.near] / near.sum(), 2).tolist(),
            'sideways_over_push': round(float(np.hypot(grip[0], grip[2]) / near.sum()), 3),
            'peak_mises_MPa': round(float(vm[i]), 1), 'peak_at': np.round(x[i], 2).tolist(),
            'scatter_MPa': round(float(scatter[i]), 1), 'turn_deg': round(float(np.degrees(turn)), 3),
            'crown_outward_mm': round(float(lift[crown].max()), 3),
            'left_to_motor_mm': round(float((r + lift).min() - L.BARREL), 3),
            'child_neck': {'alloy': alloy, 'sideways_bending_Nmm': round(bend, 1),
                           'scaled_peak_MPa': round(bend * per, 1), 'yield_MPa': strong}}


def capacity(row, strong):
    """Torque at which the first local point reaches yield, by scaling."""
    arch = row['torque_Nm'] * strong / row['peak_mises_MPa']
    neck = row['torque_Nm'] * row['child_neck']['yield_MPa'] / row['child_neck']['scaled_peak_MPa']
    return round(arch, 2), round(neck, 2)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--out', type=Path, required=True)
    p.add_argument('--joints', nargs='*', default=['middle_mcp', 'middle_pip', 'middle_dip'])
    p.add_argument('--extra', type=Path, help='also write a finer mesh and the printed arches')
    a = p.parse_args()
    out = {}
    if a.extra:
        keep = ('torque_Nm', 'dofs', 'peak_mises_MPa', 'turn_deg', 'left_to_motor_mm')
        cases = {f'{j} finer mesh': (Arch(j, nx=6, ns=48, nt=3), PEAK) for j in a.joints}
        cases['printed arch_fit'] = Arch('middle_pip', PETG), .02
        cases['printed arch_push'] = Arch('middle_pip', PETG, proud=3.), .2
        more = {k: {q: c.load(t)[q] for q in keep} for k, (c, t) in cases.items()}
        for k in ('printed arch_fit', 'printed arch_push'):
            more[k]['first_yield_Nm'] = round(more[k]['torque_Nm'] * PETG_YIELD / more[k]['peak_mises_MPa'], 3)
        a.extra.write_text(json.dumps(more, indent=1) + '\n')
        print(json.dumps(more))
    for j in a.joints:
        r = Arch(j).load()
        r['first_yield_Nm'] = dict(zip(('arch_H900', 'child_neck'), capacity(r, 1103.)))
        out[j] = r
        print(j, json.dumps(r), flush=True)
    a.out.write_text(json.dumps(out, indent=1) + '\n')


if __name__ == '__main__':
    main()
