"""Where every loose wire starts and ends, per joint crossing (drive-local mm).

A crossing runs from the tap on one motor back to the tap on the next motor
back. The first motor sits on the parent of the joint, the next one on its
child. The wires leave near the joint axis and point to the middle of the
travel, so each side only sees half the joint angle.
"""
from __future__ import annotations

from dataclasses import dataclass
from functools import lru_cache

import numpy as np

from slim.profile import CONFIG, DIGITS, drive_frame, joints
from slim.wiring import rod

I = CONFIG['interface']
REAR = -I['rear_keepout_x'][1]                     # 9.55, motor back
TERM = I['tail']['termination']                    # 0.50, assumed
LANE = I['tail']['wire_od_max']                    # 0.80, wire layer
GAP = I['tail']['running_gap']                     # 0.40, never used by the solver
OD = 0.63                                          # largest 28 AWG jacket considered
PITCH = 0.75
WIRES = 4
OFFSETS = (np.arange(WIRES) - (WIRES - 1) / 2) * PITCH
WIRE_X = -(REAR + TERM + OD / 2)                   # clamped wire centre plane
OUTER_X = -(REAR + TERM + LANE)                    # design target plane (not an active solver wall)
BONE_X = -9.60                                     # link cheek face, slim-links v0.1
CLAMP, LAND = 2.0, 1.2                             # static strip behind each free end
BRACE_EDGE, BRACE_Z = ((-18.6, 31.), (-37., 50.)), (-6.4, -2.4)   # world, from slim.palm _gussets
BRACE_GAP = .55                                    # reference gap constant (not an active solver wall)
OBSTACLE_MODE = 'free'
INCLUDE_OUTER_X = False
INCLUDE_BONE_X = True
INCLUDE_BRACE_BOX = False
DEFAULT_ITERS = 4000
DEFAULT_TOL = 1e-6
MAX_RESIDUAL = 1e-5


@dataclass(frozen=True)
class Route:
    """exit/enter are headings in degrees from local +Y toward local +Z."""
    exit: float
    back: float      # wires start this far before the axis
    side: float      # and this far off it, toward heading + 90 degrees
    y: float         # free end on the next motor back
    z: float
    enter: float
    slack: float     # wire length over its largest straight distance, middle of the row
    skew: float = 0. # extra slack per mm of offset across the row


# One tap layout per joint type, shared by all four fingers.
LAYOUT = {
    'spread': Route(46.6, 2.91, 0.06, -4.2, -5.5, 32.84, 1.16, 0.3),
    'mcp': Route(-11.0, 4.0, -1.01, -3.9, -4.65, -25.0, 2.50, 1.88),
    'pip': Route(-22.326, 4.124, -0.736, -0.524, -4.156, -47.319, 2.71, 1.739),
    'index_pip': Route(-21.817, 3.921, -0.968, -1.468, -4.298, -44.425, 2.787, 1.814),
    'middle_pip': Route(-20.992, 4.05, -0.77, -2.562, -4.339, -40.889, 2.591, 1.799),
    'ring_pip': Route(-22.232, 4.05, -0.719, -2.146, -4.258, -44.679, 2.693, 1.79),
    'little_pip': Route(-21.0, 4.05, -0.78, -0.35, -4.0, -66.0, 4.4, 1.84),
    'thumb_opposition': Route(5.85, 0.50, -0.09, -3.92, 4.78, -67.77, 4.00, -0.02),
    # B1-S3 exits at the rim, forward of the CMC axis. Preserve all four wire identities.
    'thumb_cmc': Route(27.507, -7.232, 0.684, -0.520, -7.331, 86.541, 20.239, 1.317),
    'thumb_mcp': Route(-18.5, 2.95, 0.45, -4.2, -3.3, -29.47, 2.15, 1.55),
}
CHAIN = {d: [j for j in joints() if j.digit == d] for d in DIGITS}
CROSSINGS = tuple(j.name for d in DIGITS for j in CHAIN[d][:3])


def following(name):
    chain = next(c for c in CHAIN.values() if name in [j.name for j in c])
    i = [j.name for j in chain].index(name)
    return chain[i], chain[i + 1]


def route(name) -> Route:
    return LAYOUT.get(name) or LAYOUT[name.split('_')[1]]


def heading(deg):
    a = np.radians(deg)
    return np.array([0., np.cos(a), np.sin(a)])


def strip(y, z, deg, offsets=OFFSETS):
    """Four clamped wire ends in one motor-back plane: points and tangents."""
    t = heading(deg)
    n = np.array([0., -t[2], t[1]])
    return [(np.array([WIRE_X, y, z]) + o * n, t) for o in offsets]


def start_strip(r: Route, offsets=OFFSETS):
    t = heading(r.exit)
    n = np.array([0., -t[2], t[1]])
    p = -r.back * t + r.side * n
    return strip(p[1], p[2], r.exit, offsets)


@lru_cache(maxsize=4096)
def _relative(name, q):
    a, b = following(name)
    return np.linalg.inv(drive_frame(a.name, {name: q})) @ drive_frame(b.name, {name: q})


def ends(name, q, r: Route, offsets=OFFSETS):
    """Clamped far ends in the first motor's drive frame at joint angle q."""
    # T19 receives B1-S3 in the opposite physical row direction. Offsets still
    # identify wires at T18, in supply, return, line 1, line 2 order.
    if name == 'thumb_cmc':
        offsets = -np.asarray(offsets)
    T = _relative(name, float(q))
    return [(T[:3, :3] @ p + T[:3, 3], T[:3, :3] @ t)
            for p, t in strip(r.y, r.z, r.enter, offsets)]


def _brace():
    """Thumb brace of slim.palm, outer edge, grown by BRACE_GAP. World frame."""
    a, b = (np.array([*p, 0.]) for p in BRACE_EDGE)
    F = np.eye(4)
    F[:3, 0] = (b - a) / np.linalg.norm(b - a)
    F[:3, 1] = np.cross((0, 0, 1), F[:3, 0])
    F[:3, 3] = a
    g = BRACE_GAP
    return F, (0., -6., BRACE_Z[0] - g), (np.linalg.norm(b - a) + g, g, BRACE_Z[1] + g)


def obstacles(name, q, include_outer_x=INCLUDE_OUTER_X, include_bone_x=INCLUDE_BONE_X,
              include_brace_box=INCLUDE_BRACE_BOX):
    """Both motors with taps, both seats, the bone face, and optional legacy walls."""
    T, E = _relative(name, float(q)), np.eye(4)
    f = lambda v: tuple(T[:3, :3] @ np.asarray(v, float))
    out = [rod.Can(F, -(REAR + TERM), 9.45, 8.) for F in (E, T)]
    out += [rod.Can(F, -1.75, .75, I['seat_radius']) for F in (E, T)]
    if include_outer_x:
        n = f((1, 0, 0))
        out += [rod.Wall((1, 0, 0), OUTER_X), rod.Wall(n, float(np.dot(n, T[:3, 3])) + OUTER_X)]
    if include_bone_x and np.allclose(T[:3, 0], [1, 0, 0]):
        out.append(rod.Wall((-1, 0, 0), -BONE_X))
    if include_brace_box and name == 'thumb_opposition':
        # Legacy synthetic palm-brace box; disabled in free-wire mode.
        F, lo, hi = _brace()
        out.append(rod.Box(np.linalg.inv(drive_frame(name)) @ F, lo, hi))
    return out


def carry(x, name, before, after):
    """Warm start: turn each node about the joint by its share of the step."""
    D = _relative(name, float(after)) @ np.linalg.inv(_relative(name, float(before)))
    axis = np.array([D[2, 1] - D[1, 2], D[0, 2] - D[2, 0], D[1, 0] - D[0, 1]]) / 2
    size = np.linalg.norm(axis)
    if size < 1e-12:
        return x.copy()
    axis /= size
    angle = np.arctan2(size, (np.trace(D[:3, :3]) - 1) / 2) * np.linspace(0, 1, x.shape[-2])
    # The joint axis runs through the first motor's origin.
    c, s = np.cos(angle)[:, None], np.sin(angle)[:, None]
    return x * c + np.cross(axis, x) * s + (x @ axis)[..., None] * axis * (1 - c)


def wire_length(name, r: Route, offset=0.):
    lo, hi = following(name)[0].limits
    p = start_strip(r, [offset])[0][0]
    return max(np.linalg.norm(ends(name, q, r, [offset])[0][0] - p)
               for q in np.linspace(lo, hi, 15)) + max(.02, r.slack + r.skew * offset)


def sweep_angles(name, step=8.):
    lo, hi = following(name)[0].limits
    mid = (lo + hi) / 2
    n = max(2, int(np.ceil((hi - mid) / step)) + 1)
    return mid, np.linspace(mid, hi, n), np.linspace(mid, lo, n)


def solve_single(name, r: Route, offset=0., nodes=28, step=12., iters=60, tol=1e-4):
    """One wire over the full travel. Quick screen used for tuning."""
    L = wire_length(name, r, offset)
    h = np.array([L / (nodes - 1)])
    s = start_strip(r, [offset])
    out, first = {}, None
    for branch in sweep_angles(name, step)[1:]:
        x, last = first, branch[0]
        for q in branch:
            e = ends(name, q, r, [offset])
            if x is None:
                x = rod.seed(s[0], e[0], L, nodes)[None]
            x, last = rod.pin(carry(x, name, last, q), s, e, h), q
            x, info = rod.relax(x, h, OD, obstacles(name, q), iters, tol)
            if first is None:
                first = x.copy()
            out[float(q)] = x, info
    return L, out


def nest(centre, s0, e0, offsets=OFFSETS):
    """Offset one solved wire sideways into a layer of parallel wires."""
    t = np.gradient(centre, axis=0)
    t /= np.linalg.norm(t, axis=1)[:, None]
    # Sideways direction, carried from the first clamp to the last.
    a = np.cross([-1., 0, 0], s0[0][1])
    a = a if (s0[1][0] - s0[0][0]) @ a > 0 else -a
    b = e0[1][0] - e0[0][0]
    b /= np.linalg.norm(b)
    side = np.empty_like(centre)
    side[0] = a
    for i in range(1, len(t)):
        v = side[i-1] - (side[i-1] @ t[i]) * t[i]
        side[i] = v / np.linalg.norm(v)
    # Spread the leftover twist evenly along the run.
    err = np.arctan2(np.cross(side[-1], b) @ t[-1], side[-1] @ b)
    for i, w in enumerate(np.linspace(0, err, len(t))):
        v = side[i]
        side[i] = v * np.cos(w) + np.cross(t[i], v) * np.sin(w)
    return np.stack([centre + o * side for o in offsets]), float(np.degrees(err))


def solve(name, r: Route | None = None, nodes=44, step=8., iters=DEFAULT_ITERS,
          tol=DEFAULT_TOL, trim=0., max_residual=MAX_RESIDUAL):
    """Four wires together. They start as a nested layer at mid travel.

    trim adds a cutting error to every length, or one per wire.
    """
    r = r or route(name)
    mid, up, down = sweep_angles(name, step)
    L0, single = solve_single(name, r, 0., nodes, step=1e3)
    centre = single[float(mid)][0][0]
    s, e = start_strip(r), ends(name, mid, r)
    x0, twist = nest(centre, s, e)
    L = np.array([wire_length(name, r, o) for o in OFFSETS]) + trim
    # Uniform nodes per wire. The relaxation then takes up the length difference.
    for w in range(WIRES):
        u = np.r_[0, np.linalg.norm(np.diff(x0[w], axis=0), axis=1).cumsum()]
        g = np.linspace(0, u[-1], nodes)
        x0[w] = np.stack([np.interp(g, u, x0[w][:, k]) for k in range(3)], 1)
    h = L / (nodes - 1)
    out, first = {}, None
    for branch in (up, down):
        x, last = x0 if first is None else first, mid
        for q in branch:
            x, last = rod.pin(carry(x, name, last, q), s, ends(name, q, r), h), q
            x, info = rod.relax(x, h, OD, obstacles(name, q), iters, tol)
            if max_residual is not None and info['residual'] > max_residual:
                raise RuntimeError(
                    f'{name} @ {float(q):.3f} deg failed convergence: '
                    f'residual={info["residual"]:.3e} > {max_residual:.3e} (iters={iters}, tol={tol:.1e})'
                )
            if first is None:
                first = x.copy()
            out[float(q)] = x, info
    return dict(route=r, lengths=L, twist=twist, shapes=dict(sorted(out.items())))


def measure(name, result):
    """Checks for one solved crossing. Radii in mm, curvature change in 1/mm."""
    L = result['lengths']
    qs = list(result['shapes'])
    X = np.stack([result['shapes'][q][0] for q in qs])            # pose, wire, node, xyz
    k = np.stack([rod.curvature(x) for x in X])
    radius = 1 / np.linalg.norm(k, axis=3).max(axis=(1, 2))
    strain = max(np.abs(np.linalg.norm(np.diff(x, axis=1), axis=2).sum(1) / L - 1).max()
                 for x in X)
    clear = []
    for q, x in zip(qs, X):
        p = x[:, 2:-2].reshape(-1, 3)
        clear.append(min(w.gap(p)[0].min() - OD / 2 for w in obstacles(name, q)))
    return dict(
        angles=qs, min_radius=float(radius.min()), at=float(qs[int(radius.argmin())]),
        radius_mid=float(radius[len(qs) // 2]),
        wire_gap=float(min(rod.spacing(x) for x in X) - OD), obstacle_gap=float(min(clear)),
        length_error=float(strain), residual=max(i['residual'] for _, i in result['shapes'].values()),
        lengths=[float(v) for v in L], outward_x=float(X[..., 0].min()))


def strip_box(p, deg, inward):
    """Clamp and solder strip on a motor back: centre, axes and half sizes in Y, Z.

    inward is +1 for an arriving strip, -1 for a leaving one, which lies behind
    its free end.
    """
    t = heading(deg)[1:]
    n = np.array([-t[1], t[0]])
    half = np.array([(CLAMP + LAND) / 2, 1.5 * PITCH + OD / 2])
    return np.asarray(p, float) + inward * half[0] * t, np.stack((t, n)), half


def in_strip(r: Route):
    return strip_box((r.y, r.z), r.enter, 1)


def out_strip(r: Route):
    return strip_box(start_strip(r, [0.])[0][0][1:], r.exit, -1)


def corners(box):
    c, a, h = box
    return np.array([c + (np.array([i, j]) * h) @ a for i, j in ((1, 1), (-1, 1), (-1, -1), (1, -1))])


def box_gap(a, b):
    """Separating-axis lower bound between two strips. Negative means overlap."""
    A, B = corners(a), corners(b)
    best = -np.inf
    for ax in (*a[1], *b[1]):
        p, q = A @ ax, B @ ax
        best = max(best, q.min() - p.max(), p.min() - q.max())
    return float(best)


def point_gap(points, box):
    """Distance from Y, Z points to a strip, zero inside."""
    c, a, h = box
    d = np.abs((points - c) @ a.T) - h
    return np.hypot(np.maximum(d[:, 0], 0), np.maximum(d[:, 1], 0))


def neighbours(name):
    """Names of the crossing arriving on the first motor and leaving the second."""
    chain = next(c for c in CHAIN.values() if name in [j.name for j in c])
    names = [j.name for j in chain]
    i = names.index(name)
    return (names[i-1] if i else None), (names[i+1] if i < 2 else None)
