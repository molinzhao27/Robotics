"""Load screen for one clip together with the two released yokes. Linear, not a rating.

python -m engineering.overtravel.cmc_fit.strength YOKES --side bend [--size .65] --out strength_bend.json

YOKES holds `thumb_opposition_yoke.brep` and `thumb_cmc_yoke.brep` of the release, world mm.

Three elastic bodies on the lattice mesh of the first study:
* the clip, 17-4PH H900
* the seat end of the opposition yoke, 7075-T6, which the clip hooks
* the CMC yoke, 17-4PH H900, held where it is screwed to the rotor
The plate may only push on the clip, on two edges and on two faces that start `PLAY` away,
so the tilt of the clip in its groove is part of the answer. The stop push also returns
through the motor bearing and the four motor ears to the same plate. Both halves cancel.
No friction, bolt preload or motor contact. The motor itself is rigid here, and it is not:
its bearing play and the ears add turn that nobody has measured.
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path

import cadquery as cq
import numpy as np
import scipy.sparse as sp
import trimesh
from scipy.optimize import nnls
from scipy.sparse.linalg import splu
from scipy.spatial import cKDTree

from engineering.fea import fem
from engineering.overtravel.cmc import common as C
from engineering.overtravel.cmc.strength import H900, H900_YIELD, PEAK, RATED
from engineering.overtravel.cmc.strength import lattice as whole_lattice
from engineering.overtravel.cmc_fit import clip as K
from handcad.core import place
from slim import profile as S
from slim.architecture import stack

T6, T6_YIELD = (71700., .33), 503.  # typical 7075-T6, the stock certificate decides
SOFT = 1e-7                         # mm/N at each contact node, only keeps the matrix regular
CUT = -11.                          # Y in the parent. The arm behind it sees no net load
SEAT_H, CHILD_H = (lambda h: h if h > .55 else 1.2 * h), (lambda h: max(1.3 * h, .85))    # mesh of the yokes
PLATE = 'near edge', 'far edge', 'rear lip', 'front lip'


def lattice(shape, h, some=1000):
    """The first study's mesher. Its distance queries go in pieces, which saves gigabytes."""
    near, sign = trimesh.proximity.closest_point, trimesh.proximity.signed_distance
    cut = lambda p: [p[i:i + some] for i in range(0, len(p), some)]
    trimesh.proximity.signed_distance = lambda m, p: np.concatenate([sign(m, q) for q in cut(p)])
    trimesh.proximity.closest_point = lambda m, p: tuple(np.concatenate(v) for v in zip(*(near(m, q) for q in cut(p))))
    try:
        return whole_lattice(shape, h)
    finally:
        trimesh.proximity.closest_point, trimesh.proximity.signed_distance = near, sign


def dissect(x, tet) -> np.ndarray:
    """Node order that halves the part again and again, cut nodes last. Keeps the factor small."""
    n = len(x)
    i, j = np.repeat(tet, tet.shape[1], 1).ravel(), np.tile(tet, tet.shape[1]).ravel()
    near = sp.csr_matrix((np.ones(len(i), np.int8), (i, j)), shape=(n, n))
    side = np.zeros(n, bool)

    def order(k):
        if len(k) < 60:
            return [k]
        axis = np.ptp(x[k], axis=0).argmax()
        left = x[k, axis] <= np.median(x[k, axis])
        a, b = k[left], k[~left]
        if not len(b):
            return [k]
        side[a] = True
        cut = np.diff(near[b].indptr) > 0
        cut &= np.array(near[b] @ side.astype(np.int32)).ravel() > 0
        side[a] = False
        return order(a) + (order(b[~cut]) if (~cut).any() else []) + [b[cut]]
    return np.concatenate(order(np.arange(n)))


class Body:
    """A meshed part, its stiffness and the motion caused by unit loads."""

    def __init__(self, shape, material, h, held=None):
        self.m, _ = lattice(shape, h)
        self.x, self.D = self.m.xyz, fem.elasticity(*material)
        A, volume = fem.stiffness(self.m, self.D)
        self.volume_ratio = volume / shape.Volume()
        self.skin, self.corner = np.unique(self.m.tri), np.unique(self.m.tri[:, :3])
        self.tree = cKDTree(self.x[self.skin])
        fixed = self.six() if held is None else np.add.outer(3 * np.flatnonzero(held(self.x)), range(3)).ravel()
        order = np.add.outer(3 * dissect(self.x, self.m.tet), range(3)).ravel()
        self.free = order[~np.isin(order, fixed)]
        A = (A + sp.triu(A, 1).T).tocsr()[self.free][:, self.free].tocsc()
        self.lu = splu(A, permc_spec='NATURAL', diag_pivot_thresh=0., options={'SymmetricMode': True})

    def six(self):
        """Six freedoms at three far nodes. They carry nothing when the loads balance."""
        x = self.x
        a = int(np.argmin(x[:, 0] + x[:, 1]))
        b = int(np.argmax(np.linalg.norm(x - x[a], axis=1)))
        line = (x[b] - x[a]) / np.linalg.norm(x[b] - x[a])
        c = int(np.argmax(np.linalg.norm(np.cross(x - x[a], line), axis=1)))
        q, n = np.argsort(-abs(line)), np.cross(line, x[c] - x[a])
        return [3 * a, 3 * a + 1, 3 * a + 2, 3 * b + q[1], 3 * b + q[2], 3 * c + int(np.argmax(abs(n)))]

    def answer(self, B) -> np.ndarray:
        """Motion under each load column and the compliance between them. Frees the factor."""
        self.B = sp.csc_matrix(B)
        U, C = np.zeros(B.shape, np.float32), np.zeros((B.shape[1],) * 2)
        loaded = np.flatnonzero(np.diff(self.B.indptr))
        for i in range(0, len(loaded), 48):
            k = loaded[i:i + 48]
            u = np.zeros((len(B), len(k)))
            u[self.free] = self.lu.solve(B[np.ix_(self.free, k)])
            C[:, k], U[:, k] = self.B.T @ u, u      # compliance in full precision, motion kept short
        self.U, self.lu = U, None
        return (C + C.T) / 2

    def spread(self, at, nodes=None) -> np.ndarray:
        """Nodal loads for unit forces along x, y, z at a point, without a stray moment."""
        k = self.skin[self.tree.query(at, 12)[1]] if nodes is None else nodes
        r = self.x[k] - at
        A = np.vstack([np.tile(np.eye(3), len(k)),
                       np.hstack([np.array([[0, -c, b], [c, 0, -a], [-b, a, 0]]) for a, b, c in r])])
        F = np.zeros((self.m.dofs, 3))
        F[np.add.outer(3 * k, range(3)).ravel()] = np.linalg.pinv(A)[:, :3]
        return F

    def stress(self, u, loaded, reach=.6) -> dict:
        s, scatter = fem.stress(self.m, self.D, u)
        vm = fem.von_mises(s)
        away = cKDTree(loaded).query(self.x)[0] > reach        # not under a contact
        i = np.flatnonzero(away)[np.argmax(vm[away])]
        return {'peak_mises_MPa': round(float(vm[i]), 1), 'peak_at': self.x[i].round(2).tolist(),
                'scatter_MPa': round(float(scatter[i]), 1), 'p99_mises_MPa': round(float(np.percentile(vm[away], 99)), 1),
                'dofs': self.m.dofs, 'volume_ratio': round(self.volume_ratio, 4)}


def ears(force, at) -> np.ndarray:
    """Force of each motor ear on the plate: a rigid pattern in shear and bending."""
    r = np.array([[0., y, z] for y, z in stack.EAR_YZ])
    M = np.cross(at - [K.SEAT_X[1], 0, 0], force)
    f = np.tile(force / 4., (4, 1)) + np.cross([M[0], 0, 0], r) / (r[:, 1:]**2).sum()
    f[:, 0] += M[1] * r[:, 2] / (r[:, 2]**2).sum() - M[2] * r[:, 1] / (r[:, 1]**2).sum()
    return f


def contact(C, R, lever, gap, moment):
    """Forces f >= 0, rigid motion a and turn t with no node pushed into its neighbour.

    C f + R a is the motion of each node away from its neighbour, less the horn's
    neighbour moving by lever * t. Least energy with the exact balance: the balance
    is a penalty that is corrected until it holds, so f is a true free-body answer.
    """
    k = len(C)
    L = np.linalg.cholesky(C + SOFT * np.eye(k)).T
    E = np.vstack([R.T / abs(R).max(0)[:, None], lever / lever.max()])
    goal = np.r_[np.zeros(6), moment / lever.max()]
    w = 30 * abs(L).max()
    A, top, add = np.vstack([L, w * E]), -np.linalg.solve(L.T, gap), np.zeros(7)
    for rounds in range(1, 61):
        f = nnls(A, np.r_[top, w * (goal + add)], maxiter=50 * k)[0]
        miss = goal - E @ f
        add += miss
        if abs(miss).max() < 1e-7 * f.sum():
            break
    else:
        raise RuntimeError('The plate cannot hold this push: no set of contacts balances it')
    # The multipliers of the balance are the rigid motion and the turn.
    a, t = -w * w * add[:6] / abs(R).max(0), w * w * add[6] / lever.max()
    return f, a, t, C @ f + SOFT * f + R @ a - lever * t + gap, rounds


def touching(side, body, play):
    """Contact nodes of the clip: index, push direction of the neighbour, gap and name."""
    e, eps = K.FLAT + K.SEAT, 1e-3
    o, n, u = K.land(side)
    X, y, z = body.x[body.corner].T
    inside = (X > K.SEAT_X[0] - K.PLAY - eps) & (X < K.SEAT_X[1] + K.PLAY + eps)
    up, off = ((y - o[0]) * v[0] + (z - o[1]) * v[1] for v in (u, n))
    on_plate = (np.maximum(abs(y), abs(z)) < K.FLAT) & (np.hypot(y, z) > stack.BORE_R) & (np.hypot(y, z) < K.CORNER)
    rows = {'near edge': ((abs(z - e) < eps) & (abs(y) < 6.8) & inside, (0, 0, 1), 0.),
            'far edge': ((abs(y - e) < eps) & (abs(z) < 6.8) & inside, (0, 1, 0), 0.),
            'rear lip': ((abs(X - K.SEAT_X[0] + K.PLAY) < eps) & on_plate, (-1, 0, 0), play),
            'front lip': ((abs(X - K.SEAT_X[1] - K.PLAY) < eps) & on_plate, (1, 0, 0), play),
            'horn': ((abs(off) < eps) & (up > K.CHILD_Z - K.STRIP - eps) & (up < K.CHILD_Z) & (X > 4.60), (0, *n), 0.)}
    count = {k: int(a.sum()) for k, (a, _, _) in rows.items()}
    return (np.concatenate([body.corner[a] for a, _, _ in rows.values()]),
            np.vstack([np.tile(np.asarray(w, float), (count[k], 1)) for k, (_, w, _) in rows.items()]),
            np.concatenate([[g] * count[k] for k, (_, _, g) in rows.items()]),
            np.concatenate([[k] * count[k] for k in rows]))


def normal_loads(body, node, way):
    B = np.zeros((body.m.dofs, len(node)))
    for a in range(3):
        B[3 * node + a, np.arange(len(node))] = way[:, a]
    return B


def solve(yokes: Path, side: str, h: float, torques=(PEAK, RATED), play: float = K.PLAY) -> dict:
    """Clip in the mirrored frame. Loads on the yokes are turned back to the real one."""
    I = np.linalg.inv(S.drive_frame(K.JOINT))
    real = np.array([1., 1., K.SIGN[side]])
    clip = Body(K.mirrored(side), H900, h)
    node, way, gap, name = touching(side, clip, play)
    at, horn, k = clip.x[node], name == 'horn', len(node)
    Bc = normal_loads(clip, node, way)
    parts = {'clip': clip.answer(Bc)}
    del Bc

    seat = place(C.read_brep(yokes / 'thumb_opposition_yoke.brep'), I)
    seat = Body(seat.intersect(cq.Workplane().box(40, 40, 40).translate((0, CUT + 20, 0)).val()).Solids()[0], T6, SEAT_H(h))
    ring = []
    for y, z in stack.EAR_YZ:
        q = seat.x[seat.skin]
        near = (abs(q[:, 0] - K.SEAT_X[1]) < 1e-3) & (np.hypot(q[:, 1] - y, q[:, 2] - z) < 1.55)
        ring.append(seat.spread(np.array([K.SEAT_X[1], y, z]), seat.skin[near]))
    Bp = np.zeros((seat.m.dofs, k))
    for j in range(k):
        p, w = at[j] * real, -way[j] * real                    # the clip pushes back
        Bp[:, j] = sum(R @ f for R, f in zip(ring, ears(w, p))) if horn[j] else seat.spread(p) @ w
    parts['opposition_yoke'] = seat.answer(Bp)
    del Bp

    q = K.stop_angle(side)
    child = place(C.read_brep(yokes / 'thumb_cmc_yoke.brep'), I)
    child = child.intersect(cq.Workplane().box(40, 40, 40).translate((0, 15.5 - 20, 0)).val()).Solids()[0]
    # Held on the clamped ring round each rotor screw.
    clamp = lambda x: (x[:, 0] < stack.ROOT_BACK + 1e-3) & (np.min([np.hypot(x[:, 1] - y, x[:, 2] - z) for y, z in stack.ROTOR_YZ], axis=0) < 1.6)
    child = Body(child, H900, CHILD_H(h), clamp)
    back = lambda p: np.column_stack([p[:, 0], *K.rot(p[:, 1], p[:, 2], q)])        # bending is minus X
    Bh = np.zeros((child.m.dofs, k))
    for j in np.flatnonzero(horn):
        p, w = back((at[j] * real)[None])[0], back((-way[j] * real)[None])[0]
        Bh[:, j] = child.spread(p) @ w
    parts['cmc_yoke'] = child.answer(Bh)
    del Bh
    total = sum(parts.values())
    R = np.hstack([way, np.cross(at, way)])
    lever = np.where(horn, abs(at[:, 1] * way[:, 2] - at[:, 2] * way[:, 1]), 0.)

    def at_torque(torque):
        f, rigid, turn, g, rounds = contact(total, R, lever, gap, torque * 1000)
        push, deg = f[horn].sum(), lambda e: round(float(np.degrees(e / (torque * 1000))), 3)
        used = f > 1e-6 * f.max()
        d = (clip.U @ f).reshape(-1, 3) + rigid[:3] + np.cross(rigid[3:], clip.x)
        r0, r1 = (np.hypot(v[:, 1], v[:, 2]) for v in (clip.x, clip.x + d))
        front = (clip.x[:, 0] > K.FRONT[0] - 1e-3) & (r0 < K.INNER + .02)
        centre = f[horn] @ at[horn] / push
        E = ears(-(f[horn] @ way[horn]) * real, centre * real)
        shear, pull = np.hypot(E[:, 1], E[:, 2]), abs(E[:, 0])
        halo = np.array([[K.SEAT_X[1], y + 1.2 * np.cos(t), z + 1.2 * np.sin(t)] for y, z in stack.EAR_YZ for t in np.arange(0, 6.3, .5)])
        out = {'torque_Nm': torque, 'mesh_mm': {'clip': h, 'opposition_yoke': round(SEAT_H(h), 2), 'cmc_yoke': round(CHILD_H(h), 2)}, 'groove_play_mm': play, 'contact_nodes': k, 'rounds': rounds,
               'push_N': round(float(push), 1), 'arm_mm': round(torque * 1000 / push, 2), 'push_at': centre.round(2).tolist(),
               'balance_error': float(f'{np.linalg.norm(R.T @ f) / push:.1e}'), 'deepest_overlap_mm': float(f'{-min(g.min(), 0):.1e}'),
               'turn_deg': round(float(np.degrees(turn)), 3),
               'turn_from_deg': {**{n: deg(f @ c @ f) for n, c in parts.items()}, 'groove_play': deg(f @ gap)},
               'clip': clip.stress(clip.U @ f, at[used]),
               'opposition_yoke': seat.stress(seat.U @ f, np.vstack([at[used & ~horn] * real, halo])),
               'cmc_yoke': child.stress(child.U @ f, back(at[used & horn] * real)),
               'left_to_motor_mm': round(float(r1[front].min()) - K.BARREL, 3), 'moves_outward_mm': round(float((r1 - r0).max()), 3),
               'reactions': {n: {'N': round(float(f[name == n].sum()), 1),
                                 'at': (f[name == n] @ at[name == n] / max(f[name == n].sum(), 1e-9)).round(2).tolist()} for n in PLATE},
               'ear_screws': {'yz': np.round(stack.EAR_YZ, 2).tolist(), 'shear_N': shear.round(1).tolist(), 'axial_N': E[:, 0].round(1).tolist(),
                              # Preload that keeps every ear from sliding, on friction alone.
                              'preload_to_hold_N': {f'{mu}': round(float((shear / mu + pull).max())) for mu in (.12, .2)}}}
        out['yield_Nm'] = {n: round(torque * y / out[n]['peak_mises_MPa'], 2)
                           for n, y in (('clip', H900_YIELD), ('opposition_yoke', T6_YIELD), ('cmc_yoke', H900_YIELD))}
        return out

    return {f'{t:g}': at_torque(t) for t in torques}


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('yokes', type=Path)
    p.add_argument('--side', choices=K.SIDES, required=True)
    p.add_argument('--size', type=float, default=.65, help='clip mesh, mm')
    p.add_argument('--torque', type=float, nargs='+', default=[PEAK, RATED], help='one mesh, several loads')
    p.add_argument('--play', type=float, default=K.PLAY)
    p.add_argument('--out', type=Path)
    a = p.parse_args()
    r = solve(a.yokes, a.side, a.size, a.torque, a.play)
    if a.out:
        a.out.write_text(json.dumps(r, indent=1) + '\n')
    print(json.dumps(r))


if __name__ == '__main__':
    main()
