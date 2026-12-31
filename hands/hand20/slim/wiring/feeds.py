"""Wires that never move: arm to board, and board to the five base motors.

World millimetres, on the slim-palm v1.0 datums. Drops are solved around a
distance field sampled from the real palm solids, 0.4 grid. Exact clearances
come from slim.wiring.check.
"""
from __future__ import annotations

import numpy as np

from slim.profile import DIGITS, FINGERS, drive_frame
from slim.wiring import rod, routes
from slim.wiring.routes import LANE, OD, PITCH, REAR, TERM, Route

SHIFT = np.array([3., 0., -7.])                     # frozen board move from baseline
BOARD = ((-20., 9., 3.), (26., 39., 4.2))
PORTS = ('thumb', *FINGERS)                         # J1..J5 toward the arm, J6..J10 to the digits
JX = tuple(8. * i - 16 + SHIFT[0] for i in range(5))
JZ = 12.2 + SHIFT[2]                                # wire centre at the header
JY = (9.5, 38.5)
PIN = 1.2                                           # header pitch
SADDLE_Y, SADDLE_Z, SADDLE_PITCH = 2.3, 3.0 + OD / 2 + .1, 3.7
ARM = -25.
ROW = 1.05                                         # row spread in the duct over PITCH
LEAN = 15.                                         # aims each row at its header
SADDLE_X = SHIFT[0]
# y, x, z of the middle wire, and row pitch
STATIONS = (
    (-25., 0., 0., 2.9),
    (-20., 0., .3, 2.9),
    (-12., 1.2, 1.9, 3.15),
    (-5., 2.6, 3.5, 3.30),
    (0.0, 3.0, 3.5, 3.45),
)
GUARD_Z = 8.8
SLACK = {'thumb': 3.5}                              # spare length to lift and seat a plug, else 4
PLUG = (5.9, 1.2, 4.6)                            # DF57H-4S-1.2C nominal, Hirose EDC3-343901-00
PLUG_MAX = (6.05, 1.35, 4.8)                      # DF57H-4S-1.2C max (+0.15/+0.15/+0.20)
PLUG_AH_MAX = (6.05, 1.55, 4.8)                   # DF57AH-4S-1.2C max (+0.15/+0.15/+0.20)
# Free end of the arriving wires on each base motor back, drive-local.
ENTER = {'finger': (-6.4, 2.6, 0.), 'thumb': (-3.62, 5.5, -90.5)}
VIA = {
    'index': [(-4.0, 41.2, -0.3), (-18.2, 43.6, -8.0), (-24.6, 48.7, -10.9)],
    'middle': [(3.7, 40.4, 1.0), (-5.4, 45.1, -8.8), (-10.8, 47.4, -10.2)],
    'ring': [(13.8, 41.8, -0.7), (12.1, 44.35, -10.7), (9.0, 50.65, -9.7)],
    'little': [(30.5, 39.5, 2.0), (27.5, 37.5, -6.0), (31.0, 36.5, -15.0)],
    'thumb': [(-16.3, 46.4, 6.3), (-21.1, 49.2, 6.5), (-25.0, 46.0, 6.9), (-26.5, 35.0, 4.4)],
}


def base_strip(digit, offsets=routes.OFFSETS):
    y, z, deg = ENTER['thumb' if digit == 'thumb' else 'finger']
    F = drive_frame(routes.CHAIN[digit][0].name)
    return [(F[:3, :3] @ p + F[:3, 3], F[:3, :3] @ t) for p, t in routes.strip(y, z, deg, offsets)]


def base_box(digit):
    y, z, deg = ENTER['thumb' if digit == 'thumb' else 'finger']
    return routes.strip_box((y, z), deg, 1)


def _smooth(points, n):
    """Catmull-Rom through the points, uniform in length."""
    p = np.asarray(points, float)
    p = np.vstack((2*p[0] - p[1], p, 2*p[-1] - p[-2]))
    out = []
    for a, b, c, d in zip(p, p[1:], p[2:], p[3:]):
        t = np.linspace(0, 1, 40)[:, None]
        out.append(.5 * (2*b + (c-a)*t + (2*a-5*b+4*c-d)*t**2 + (3*b-a-3*c+d)*t**3))
    q = np.vstack(out)
    u = np.r_[0, np.linalg.norm(np.diff(q, axis=0), axis=1).cumsum()]
    g = np.linspace(0, u[-1], n)
    return np.stack([np.interp(g, u, q[:, k]) for k in range(3)], 1)


def palm_field(margin=.75, step=.4, lo=(-48., 30., -18.), hi=(52., 76., 11.)):
    """Signed distance to the palm solids around the loom drops. About 30 s.

    The margin covers the sampling error, up to 0.45, so real gaps stay open.
    """
    from scipy.ndimage import distance_transform_edt
    from slim import palm
    lo = np.array(lo)
    n = np.ceil((np.array(hi) - lo) / step).astype(int) + 1
    # Small offsets keep vertical rays off mesh edges.
    X, Y, Z = (lo[k] + step * np.arange(n[k]) + d for k, d in enumerate((1.1e-4, 1.3e-4, 0)))
    full = np.zeros(n, bool)
    for part in palm.build():
        V, F = part.shape.tessellate(.05, .3)
        T = np.array([v.toTuple() for v in V])[np.array(F)]
        hits = {}
        for a, b, c in T:
            det = (b[0]-a[0]) * (c[1]-a[1]) - (b[1]-a[1]) * (c[0]-a[0])
            if abs(det) < 1e-10:
                continue
            i0, i1 = np.searchsorted(X, [min(a[0], b[0], c[0]), max(a[0], b[0], c[0])])
            j0, j1 = np.searchsorted(Y, [min(a[1], b[1], c[1]), max(a[1], b[1], c[1])])
            if i0 == i1 or j0 == j1:
                continue
            x, y = np.meshgrid(X[i0:i1], Y[j0:j1], indexing='ij')
            u = ((x-a[0]) * (c[1]-a[1]) - (y-a[1]) * (c[0]-a[0])) / det
            v = ((b[0]-a[0]) * (y-a[1]) - (b[1]-a[1]) * (x-a[0])) / det
            z = a[2] + u * (b[2]-a[2]) + v * (c[2]-a[2])
            for i, j in zip(*np.nonzero((u >= 0) & (v >= 0) & (u + v <= 1))):
                hits.setdefault((i0 + i, j0 + j), []).append(z[i, j])
        for (i, j), z in hits.items():
            z = np.sort(z)
            for a, b in zip(z[::2], z[1::2]):
                full[i, j, (Z >= a) & (Z <= b)] = True
    d = distance_transform_edt(~full) - distance_transform_edt(full)
    return rod.Field((d - np.sign(d) / 2) * step, lo, step, margin)


def palm_obstacles(digit, field):
    E = np.eye(4)
    out = [field, rod.Box(E, *BOARD), rod.Wall((0, 0, -1), -GUARD_Z)]
    out += [rod.Box(E, (x - 3.7, 32.5, 4.2), (x + 3.7, 38.4, 7.2)) for x in JX]
    for d in DIGITS:
        F = drive_frame(routes.CHAIN[d][0].name)
        out += [rod.Can(F, -(REAR + TERM), 9.45, 8.)]
    if digit != 'thumb':
        # Stay above the palm skin near the motor.
        F = drive_frame(routes.CHAIN[digit][0].name)
        n = F[:3, 0]
        out.append(rod.Wall(tuple(n), float(n @ F[:3, 3]) - (REAR + TERM + LANE)))
    return out


def finger_feed(digit, field, nodes=40, slack=None):
    """Header to base motor. Lengths follow the relaxed centre wire."""
    i = PORTS.index(digit)
    offs = routes.OFFSETS
    slack = SLACK.get(digit, 4.) if slack is None else slack
    start = [(np.array([JX[i] + o / PITCH * PIN, JY[1], JZ]), np.array([0, 1., 0])) for o in offs]
    end = base_strip(digit)
    # Keep the row order that needs the smaller twist.
    mid_s = (start[1][0] + start[2][0]) / 2
    mid_e = (end[1][0] + end[2][0]) / 2
    lead = lambda p, t: p + 3 * t
    centre = _smooth([mid_s, lead(mid_s, start[0][1]), *VIA[digit],
                      mid_e - 3 * end[0][1], mid_e], nodes)
    walls = palm_obstacles(digit, field)
    # A slightly short target length pulls the seed taut around the obstacles.
    L = np.linalg.norm(np.diff(centre, axis=0), axis=1).sum()
    best = None
    for scale in (1., .94, .88, .82, .76):
        h = np.array([L * scale / (nodes - 1)])
        x = rod.pin(centre[None].copy(), [(mid_s, start[0][1])], [(mid_e, end[0][1])], h)
        x, info = rod.relax(x, h, OD, walls, 150, 1e-5)
        real = np.linalg.norm(np.diff(x[0], axis=0), axis=1).sum()
        if real > L * scale * 1.0015:
            break
        R = 1 / np.linalg.norm(rod.curvature(x), axis=2).max()
        if best is None or R > best[0]:
            best = R, x[0], L * scale
        centre = x[0]
    trials = []
    for flip in (1, -1):
        s, e = start, end[::flip]
        y, twist = routes.nest(best[1], s, e, offs)
        y[:, :2] = [(p, p) for p, _ in s]
        lengths = np.linalg.norm(np.diff(y, axis=1), axis=2).sum(1) + slack
        h = lengths / (nodes - 1)
        y, info = rod.relax(rod.pin(y, s, e, h), h, OD, walls, 350, 1e-5)
        R = 1 / np.linalg.norm(rod.curvature(y), axis=2).max()
        trials.append((info['residual'] < .05, info['residual'] < .5, R, -info['residual'], y, lengths, flip, info, twist))
    _, _, R, _, y, lengths, flip, info, twist = max(trials, key=lambda t: (t[0], t[1], t[2], t[3]))
    return y, dict(lengths=lengths.tolist(), min_radius=float(R), wire_gap=rod.spacing(y) - OD,
                   obstacle_gap=float(min(w.gap(y[:, 2:-2].reshape(-1, 3))[0].min() for w in walls) - OD/2),
                   residual=info['residual'], row_flipped=flip < 0, twist=twist)


def wrist_feed(i, nodes=60):
    """Arm face to header, held under the saddle band at SADDLE_Y."""
    offs, k = routes.OFFSETS * ROW, i - 2
    # The rows lean toward their header under the band, which opens up the fan.
    x0 = SADDLE_X + SADDLE_PITCH * k
    a = np.arctan2(JX[i] - x0, LEAN)
    lean, side = np.array([np.sin(a), np.cos(a), 0]), np.array([np.cos(a), -np.sin(a), 0])
    out = []
    for o in offs:
        pts = [(pitch * k + x + o, y, z) for y, x, z, pitch in STATIONS]
        c = np.array([x0, SADDLE_Y, SADDLE_Z]) + o * side
        pts.append(c)
        out.append(pts)
    # Fixed smooth part up to the band, then a free fan of four rods.
    head = np.stack([_smooth(p, 40) for p in out])
    # Alternate rows ride high and low in the duct, where five do not fit side by side.
    head[..., 2] += (.55 if k % 2 else -.55) * np.clip((-6 - head[..., 1]) / 6, 0, 1)
    s = [(np.array([x0, SADDLE_Y, SADDLE_Z]) + o * side, lean) for o in offs]
    e = [(np.array([JX[i] + o / (ROW * PITCH) * PIN, JY[0], JZ]), np.array([0, 1., 0])) for o in offs]
    n, walls = 24, [rod.Wall((0, 0, 1), 3.0)]
    best = None
    for slack in (.02, .1, .2, .35, .5, .8, 1.2):
        L = np.array([np.linalg.norm(b[0] - a[0]) for a, b in zip(s, e)]) + slack
        h = L / (n - 1)
        x = np.stack([rod.seed(a, b, l, n) for a, b, l in zip(s, e, L)])
        x, info = rod.relax(rod.pin(x, s, e, h), h, OD, walls, 200)
        R = 1 / np.linalg.norm(rod.curvature(x), axis=2).max()
        if info['residual'] < .5 and rod.spacing(x) > OD - .02 and (best is None or R > best[0]):
            best = R, x, L
    R, x, L = best
    y = np.concatenate((head[:, :-1], x), axis=1)
    return y, dict(lengths=(np.linalg.norm(np.diff(y, axis=1), axis=2).sum(1)).tolist(),
                   min_radius=float(R), wire_gap=rod.spacing(y) - OD)


def solve(digit, field):
    return digit, wrist_feed(PORTS.index(digit)), finger_feed(digit, field)


def show(m):
    return {k: (round(v, 2) if isinstance(v, float) else [round(a, 1) for a in v]
                if isinstance(v, list) else v) for k, v in m.items()}
