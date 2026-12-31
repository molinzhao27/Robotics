"""How far the guard gives when pressed. Small linear solid model on cubes, calculation only.

    python -m tools.working_protection.strength
"""
from __future__ import annotations

import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.linalg import cg
from scipy.sparse import diags

from . import cmc_guard as C

E, NU, H = 71000., .33, .4      # MPa for 7075 aluminium, handbook value. Cube edge in mm


def inside(p):
    """The guard's shape rule at points, the same numbers as `cmc_guard.build`."""
    x, y, z = p.T
    r, a = np.hypot(y, z), np.degrees(np.arctan2(z, y))
    turn = lambda lo, hi: ((a - lo) % 360) <= hi - lo
    top, foot = C.UNDER - C.THICK, C.SEAT_X - C.FOOT
    roof = (x >= top) & (x <= C.UNDER)
    s = roof & ((r <= C.ROOF) | (turn(*C.WING[:2]) & (r <= C.WING[2])))
    ring = (r >= C.INNER) & (r <= C.OUTER)
    for post, base in C.POSTS.values():
        s |= roof & turn(*post) & (r >= 6) & (r <= C.OUTER)
        s |= ring & turn(*post) & (x >= top) & (x <= C.SEAT_X)
        s |= ring & turn(*base) & (x >= foot) & (x <= C.SEAT_X)
    for h in C.SCREWS.values():
        d = np.hypot(y - C.PCD_R * np.cos(np.radians(h)), z - C.PCD_R * np.sin(np.radians(h)))
        s &= ~((d < C.DRIVER_D / 2) & (x < foot)) & ~((d < C.BORE / 2) & (x >= foot))
    return s & ~((x >= foot) & (y < C.NOTCH_Y) & (z > C.NOTCH_Z))       # the small roof bevel is left out


def _cube():
    """Stiffness of one cube, and strain at its centre."""
    lam, mu = E * NU / (1 + NU) / (1 - 2 * NU), E / 2 / (1 + NU)
    D = np.diag([2 * mu] * 3 + [mu] * 3)
    D[:3, :3] += lam
    n = np.array([[i, j, k] for i in (-1, 1) for j in (-1, 1) for k in (-1, 1)], float)

    def B(s):
        g = np.stack([n[:, a] / 8 * np.prod([1 + n[:, b] * s[b] for b in range(3) if b != a], axis=0)
                      for a in range(3)], 1) * 2 / H
        out = np.zeros((6, 24))
        for i, (x, y, z) in enumerate(g):
            out[:, 3 * i:3 * i + 3] = [[x, 0, 0], [0, y, 0], [0, 0, z], [y, x, 0], [0, z, y], [z, 0, x]]
        return out
    q = 1 / 3 ** .5
    K = sum(B(s * q).T @ D @ B(s * q) for s in n) * (H / 2) ** 3
    return K, D @ B(np.zeros(3)), ((n + 1) / 2).astype(int)


def press(heading, radius, newtons=10., patch=2.5):
    """Push toward the hand on a round patch of the roof. Screw heads hold the feet."""
    lo = np.array([C.UNDER - C.THICK, -14., -14.])
    size = np.ceil((np.array([C.SEAT_X, 14., 14.]) - lo) / H).astype(int)
    cells = np.argwhere(np.ones(size, bool))
    cells = cells[inside(lo + (cells + .5) * H)]
    K, S, corner = _cube()
    grid = cells[:, None] + corner
    key = grid @ [1, 1000, 1000000]
    ids, conn = np.unique(key, return_inverse=True)
    conn = conn.reshape(-1, 8)
    xyz = lo + np.stack([ids % 1000, ids // 1000 % 1000, ids // 1000000], 1) * H
    dof = (conn[:, :, None] * 3 + np.arange(3)).reshape(-1, 24)
    A = coo_matrix((np.tile(K.ravel(), len(dof)), (np.repeat(dof, 24, 1).ravel(), np.tile(dof, (1, 24)).ravel()))).tocsr()
    held = np.zeros(len(xyz), bool)
    for h in C.SCREWS.values():
        c = C.PCD_R * np.array([np.cos(np.radians(h)), np.sin(np.radians(h))])
        held |= (np.hypot(*(xyz[:, 1:] - c).T) <= C.HEAD_D / 2 + H) & (xyz[:, 0] > C.SEAT_X - C.FOOT - H / 2)
    at = radius * np.array([np.cos(np.radians(heading)), np.sin(np.radians(heading))])
    push = (np.hypot(*(xyz[:, 1:] - at).T) <= patch) & (abs(xyz[:, 0] - lo[0]) < H / 4)
    f = np.zeros(3 * len(xyz))
    f[np.flatnonzero(push) * 3] = newtons / push.sum()
    # The rim of the yoke carries the feet where they press on it and lets go where they lift.
    rim = (xyz[:, 0] > C.SEAT_X - H / 4) & (abs(xyz[:, 1]) <= C.RIM) & (abs(xyz[:, 2]) <= C.RIM) & ~held
    u = np.zeros_like(f)
    for _ in range(12):
        free = np.repeat(~held, 3)
        free[np.flatnonzero(rim) * 3] = False
        K1 = A[free][:, free]
        part, bad = cg(K1, f[free], x0=u[free], rtol=1e-6, maxiter=20000, M=diags(1 / K1.diagonal()))
        if bad:
            raise RuntimeError('the solve did not converge')
        u[:] = 0.
        u[free] = part
        lift = rim & ((A @ u)[::3] > 1e-6)      # the rim would have to pull
        if not lift.any():
            break
        rim &= ~lift
    else:
        raise RuntimeError('the rim contact did not settle')
    s = u[dof] @ S.T
    von = np.sqrt(((s[:, 0] - s[:, 1]) ** 2 + (s[:, 1] - s[:, 2]) ** 2 + (s[:, 2] - s[:, 0]) ** 2) / 2
                  + 3 * (s[:, 3:] ** 2).sum(1))
    under = xyz[:, 0] < C.UNDER + H / 2
    return dict(newtons=newtons, rim_points=int(rim.sum()), sinks_mm=round(float(u[::3][under].max()), 3), stress_mpa=round(float(von.max()), 1))


def main():
    for label, spot in {'middle of the roof': (0., 0.), 'over the wires': (-50., 8.), 'edge of the wing': (-50., 11.)}.items():
        print(label, press(*spot))


if __name__ == '__main__':
    main()
