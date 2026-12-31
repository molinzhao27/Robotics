"""HAND20 Slim skeleton, load it instead of handcad.skeleton.

Same names, frames and signs as handcad.skeleton, so a builder ported to Slim
changes its imports and its interface numbers, not its conventions. The
baseline module is never patched. Lengths in mm, joint angles in degrees.

The thumb base leans by `tilt`. A fixed rise at the CMC carries the rolled MCP seat.
Each finger base carries a fixed `fan` yaw, so zero
spread is already the relaxed hand. Joint limits alone allow collisions, so
`motion_warnings` (also `broad_screen`) rejects obviously bad poses and
`feasible_pose` (also `repair_to_screen`) changes a pose until that screen is
quiet. Both are a broad screen. Neither proves that a pose, or the way to it, is
clear. For that use `slim.architecture.motion_guard`. `Part` poses with these frames. Never pose a Slim part
with handcad.core.Part.
"""
from __future__ import annotations

import json
from collections.abc import Iterator, Mapping
from dataclasses import dataclass, replace
from math import cos, isfinite, radians, sin
from pathlib import Path

import numpy as np

CONFIG = json.loads((Path(__file__).parent / 'architecture' / 'profile.json').read_text())
FINGERS = ('index', 'middle', 'ring', 'little')
DIGITS = (*FINGERS, 'thumb')
Pose = str | Mapping[str, float]
_X, _Y, _Z = (1., 0., 0.), (0., 1., 0.), (0., 0., 1.)


@dataclass(frozen=True, eq=False)
class Joint:
    name: str
    digit: str
    parent: str
    child: str
    origin: np.ndarray
    axis: tuple[float, float, float]
    limits: tuple[float, float]


def lengths(digit: str) -> tuple[float, float, float]:
    """First bend to second bend, to third bend, to finished skin tip."""
    return tuple(CONFIG['digits'][digit]['lengths'])


def _transform(offset=(0., 0., 0.), axis=_X, angle=0.) -> np.ndarray:
    T = np.eye(4)
    if angle:
        x, y, z = axis
        K = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
        a = radians(angle)
        T[:3, :3] += sin(a) * K + (1. - cos(a)) * (K @ K)
    T[:3, 3] = offset
    return T


def thumb_seat_lift() -> np.ndarray:
    """Fixed CMC carrier rotation in its output frame, before the MCP offset and roll."""
    return _transform(axis=_X, angle=-CONFIG["digits"]["thumb"]["seat_cant_deg"])


def _chain(digit: str) -> Iterator[Joint]:
    a, b, _ = lengths(digit)
    d = CONFIG['digits'][digit]
    if digit == 'thumb':
        names = ('opposition', 'cmc', 'mcp', 'ip')
        limits = CONFIG['thumb_limits']
        # Tilt leans the output toward the thumb side, about the first ray.
        base = _transform(d['opposition'], _Z, d['yaw']) @ _transform(axis=_Y, angle=d['tilt'])
        first, roll = _transform(d['cmc_offset']), d['roll']
    else:
        names = ('spread', 'mcp', 'pip', 'dip')
        limits = {**CONFIG['finger_limits'],
                  'spread': CONFIG['finger_limits']['spread'][digit]}
        # Positive fan leans toward the little finger, like positive spread.
        first, roll = _transform((0., CONFIG['spread_offset'], 0.)), 0.
        base = _transform(axis=_Z, angle=-d['fan'])
        base[:3, 3] = d['mcp'] - base[:3, :3] @ first[:3, 3]
    origins = [base, first, _transform((0, a, 0), _Y, roll), _transform((0, b, 0))]
    if digit == 'thumb':
        # Permanent palmar rise of the one-piece CMC carrier. Keep the motor's actual zero.
        origins[2] = thumb_seat_lift() @ origins[2]
    parent = 'palm'
    for i, (suffix, origin) in enumerate(zip(names, origins, strict=True)):
        origin.flags.writeable = False
        name = f'{digit}_{suffix}'
        yield Joint(name, digit, parent, name, origin,
                    (0., 0., -1.) if i == 0 else (-1., 0., 0.), tuple(limits[suffix]))
        parent = name


_BY_NAME = {j.name: j for d in DIGITS for j in _chain(d)}
JOINTS = tuple(_BY_NAME)
LINKS = ('palm', *JOINTS)


def joints() -> tuple[Joint, ...]:
    """Topological order, four independent revolutes per digit."""
    return tuple(_BY_NAME.values())


POSES = {name: dict(zip(JOINTS, (float(q) for d in DIGITS for q in v[d]), strict=True))
         for name, v in {'neutral': {d: [0] * 4 for d in DIGITS}, **CONFIG['poses']}.items()}


def pose(p: Pose = 'neutral', *, check_limits: bool = False) -> dict[str, float]:
    """Expand a named pose or sparse mapping. Never silently clamps."""
    if isinstance(p, str):
        p = POSES[p]
    unknown = set(p).difference(JOINTS)
    if unknown:
        raise KeyError(f'Unknown joints {sorted(unknown)}')
    q = {name: float(p.get(name, 0.)) for name in JOINTS}
    for name, value in q.items():
        lo, hi = _BY_NAME[name].limits
        if not isfinite(value):
            raise ValueError(f'{name} must be finite')
        if check_limits and not lo <= value <= hi:
            raise ValueError(f'{name} = {value} outside [{lo}, {hi}] degrees')
    return q


def frames(p: Pose = 'neutral') -> dict[str, np.ndarray]:
    """T_world,link after rotation, including the fixed palm."""
    q, F = pose(p), {'palm': np.eye(4)}
    for j in joints():
        F[j.child] = F[j.parent] @ j.origin @ _transform(axis=j.axis, angle=q[j.name])
    return F


_NEUTRAL_INV = {link: np.linalg.inv(t) for link, t in frames().items()}


def delta(p: Pose = 'neutral') -> dict[str, np.ndarray]:
    """Rigid displacement for shapes already in neutral world space."""
    return {name: t @ _NEUTRAL_INV[name] for name, t in frames(p).items()}


def drive_frame(joint_name: str, p: Pose = 'neutral') -> np.ndarray:
    """Stator frame. +X points to the rotor, +Y along the zero arm."""
    j = _BY_NAME[joint_name]
    clock = 0. if j.parent != 'palm' else 90. if j.digit == 'thumb' else -90.
    return frames(p)[j.parent] @ j.origin @ _transform(axis=_Y, angle=clock)


def drive_stack() -> tuple[float, float]:
    """Local X extent of everything on one drive axis, covers excluded."""
    I = CONFIG['interface']
    return I['rear_keepout_x'][0], I['head_limit_x']


def landmarks(p: Pose = 'neutral') -> dict[str, np.ndarray]:
    """Rows per digit are the base, three bend axes and outer skin tip."""
    F = frames(p)
    return {d: np.vstack([*(F[n][:3, 3] for n in JOINTS[4*i:4*i+4]),
                          (F[JOINTS[4*i+3]] @ (0, lengths(d)[2], 0, 1))[:3]])
            for i, d in enumerate(DIGITS)}


def tips(p: Pose = 'neutral') -> dict[str, np.ndarray]:
    return {d: rows[-1] for d, rows in landmarks(p).items()}


def sweep(start: Pose, end: Pose, steps: int = 11) -> Iterator[dict[str, float]]:
    """Inclusive samples of a joint-space segment, with limits checked."""
    if steps < 2:
        raise ValueError('Use at least two samples including the endpoints')
    a, b = pose(start, check_limits=True), pose(end, check_limits=True)
    for i in range(steps):
        t = i / (steps - 1)
        yield {k: (1. - t) * a[k] + t * b[k] for k in JOINTS}


def _side_view(digit: str, q: Mapping[str, float]) -> np.ndarray:
    """Points (Y, Z) in the spread frame: MCP, PIP, DIP, then tip core disc."""
    a, b, c = lengths(digit)
    turn = -np.radians(np.cumsum([q[f'{digit}_{s}'] for s in ('mcp', 'pip', 'dip')]))
    step = np.column_stack((np.cos(turn), np.sin(turn)))
    step *= np.array([a, b, c - CONFIG['interface']['tip_allowance'] - 6.6])[:, None]
    return np.vstack([(0., 0.), np.cumsum(step, 0)]) + (CONFIG['spread_offset'], 0.)


# Disc radii that hold the hard finger seen along a bend axis, corners included.
# The seat plates and ears reach further, but only near the middle of the stack.
_HINGE_R, _BONE_R, _TIP_R, _TIP_HALF_X, _SEAT_HALF_X = 8.15, 9.35, 7.18, 7., 2.3
_ROOT_END = 8.65, 6.7           # square corners of the last metal root


def _outline(digit: str, q: Mapping[str, float]) -> np.ndarray:
    """World XY corners that hold the finger and its spread barrel, from +Z.

    A finger bends inside its own flat slab, so its plan is a few rectangles:
    the drive stacks at full width, the longer but narrow band of the motor
    seats, the tip core and the spread barrel.
    """
    view, (lo, hi) = _side_view(digit, q), drive_stack()
    y, along = view[:, 0], (view[3] - view[2]) / np.linalg.norm(view[3] - view[2])
    root = y[2] + _ROOT_END[0] * along[0] + _ROOT_END[1] * abs(along[1]) * np.array([-1, 1])
    seat, near, far = CONFIG['interface']['seat_radius'], y[:3].min(), y[:3].max()
    bands = [(lo, hi, near - _HINGE_R, far + _HINGE_R),
             (-_SEAT_HALF_X, _SEAT_HALF_X, near - seat, far + seat),
             (lo, hi, *root), (-_TIP_HALF_X, _TIP_HALF_X, y[3] - _TIP_R, y[3] + _TIP_R),
             (-_HINGE_R, _HINGE_R, -_HINGE_R, _HINGE_R)]
    T = frames(q)[f'{digit}_spread']
    rows = [(x, v) for x0, x1, y0, y1 in bands for x in (x0, x1) for v in (y0, y1)]
    return np.array(rows) @ T[:2, :2].T + T[:2, 3]


def _pip_cap(digit: str, q: Mapping[str, float]) -> float:
    start, slope = CONFIG['finger_limits']['pip_derate'].get(digit, (0., 0.))
    return CONFIG['finger_limits']['pip'][1] - slope * max(0., q[f'{digit}_mcp'] - start)


def finger_gaps(p: Pose = 'neutral') -> dict[tuple[str, str], float]:
    """Guaranteed hard separation in mm between neighbouring fingers.

    The widest straight gap over a fan of directions, so the true gap is never
    smaller. Motors, metal, cheeks, tip cores and the reserved wire tail are
    inside. Covers, soft tips and the thumb are not.
    """
    q = pose(p)
    sides = [_outline(f, q) for f in FINGERS]
    t = np.radians(np.arange(-60., 60.1, .5))
    fan = np.column_stack((np.cos(t), -np.sin(t)))
    return {(a, b): float(((B @ fan.T).min(0) - (A @ fan.T).max(0)).max())
            for a, b, A, B in zip(FINGERS, FINGERS[1:], sides, sides[1:])}


def curl_gaps(p: Pose = 'neutral') -> dict[str, float]:
    """Hard separation in mm from each finger's own PIP, DIP and tip to its spread drive."""
    q, I, result = pose(p), CONFIG['interface'], {}
    lo, hi = drive_stack()
    seat = I['seat_radius']
    column = ((I['motor_diameter'] / 2, lo, hi), (seat, I['seat_x'][0] - .5, I['stator_ear_x'][1]))
    for f in FINGERS:
        _, pip, dip, end = _side_view(f, q)
        c = np.array([pip, (pip + dip) / 2, dip, *(dip + t * (end - dip) for t in (.55, .8, 1.))])
        r = np.array([seat, _BONE_R, seat] + [_TIP_R] * 3)
        result[f] = float(min(
            (np.hypot(np.maximum(0., abs(c[:, 0]) - y),
                      np.maximum(0., np.maximum(z0 - c[:, 1], c[:, 1] - z1))) - r).min()
            for y, z0, z1 in column))
    return result


def feasible_spread(p: Pose, steps: int = 40) -> dict[str, float]:
    """Shrink all four spread angles toward the fan until neighbours clear.

    Returns the largest sampled fraction whose whole path from zero keeps
    `spread_plan.min_gap` at the commanded bends. Bends are never changed.
    Raises if those bends are not clear at zero spread.
    """
    q, need = pose(p, check_limits=True), CONFIG['spread_plan']['min_gap']
    best = None
    for i in range(steps + 1):
        trial = {k: v * (i / steps) if k.endswith('_spread') else v for k, v in q.items()}
        if min(finger_gaps(trial).values()) < need:
            break
        best = trial
    if best is None:
        raise ValueError('These bends do not clear at zero spread')
    return best


_NEUTRAL_DRIVES = tuple(drive_frame(key) for key in JOINTS)


def drive_gaps(p: Pose = 'neutral', *, stack: tuple[float, float] | None = None,
               radius: float | None = None) -> dict[tuple[str, str], float]:
    """Separating-axis bound in mm for boxes around all 190 module pairs.

    Positive is a true lower bound for barrel, ears, root and tail. Seats,
    links, wires and covers need solid checks.
    """
    D = delta(p)
    M = np.array([D[j.parent] @ m for j, m in zip(joints(), _NEUTRAL_DRIVES)])
    lo, hi = drive_stack() if stack is None else stack
    radius = CONFIG['interface']['motor_diameter'] / 2 if radius is None else radius
    axes = M[:, :3, :3]
    centres = M[:, :3, 3] + axes[:, :, 0] * ((hi + lo) / 2)
    half = np.array([(hi - lo) / 2, radius, radius])
    i, k = np.triu_indices(len(axes), 1)
    rows = axes.transpose(0, 2, 1)
    a, b = rows[i], rows[k]
    cross = np.cross(a[:, :, None, :], b[:, None, :, :]).reshape(-1, 9, 3)
    test = np.concatenate((a, b, cross), axis=1)
    norms = np.linalg.norm(test, axis=-1)
    flat = norms < 1e-10
    test /= np.where(flat, 1., norms)[:, :, None]
    distance = abs((test * (centres[i] - centres[k])[:, None, :]).sum(axis=2))
    extent = (abs(test @ axes[i]) + abs(test @ axes[k])) @ half
    gaps = np.where(flat, -np.inf, distance - extent).max(axis=1)
    return {(JOINTS[m], JOINTS[n]): float(g) for m, n, g in zip(i, k, gaps)}


_NEXT = {(j.parent, j.name) for j in _BY_NAME.values()}


def coupled_curl_warnings(p: Pose = 'neutral') -> tuple[str, ...]:
    """Explicit coupled (MCP, PIP, DIP) self-curl guard for all four fingers.

    Checks both the linear `_pip_cap` derate and the exact `curl_gaps` floor
    against each finger's own spread drive. Published per-joint limits are NOT
    altered; the full limit-cube corner `(MCP=95, PIP=110, DIP=80)` is NOT
    assumed clear and is rejected here whenever a finger's coupled curl enters
    `curl_gap < spread_plan.curl_gap`.
    """
    q, flags = pose(p), []
    for f in FINGERS:
        if q[f'{f}_pip'] > _pip_cap(f, q) + 1e-6:
            flags.append(f"{f}_pip = {q[f'{f}_pip']:g} is over {_pip_cap(f, q):g} at this MCP angle")
    for f, gap in curl_gaps(q).items():
        if gap < CONFIG['spread_plan']['curl_gap']:
            flags.append(f'{f} finger curls to {gap:.2f} mm from its own spread drive')
    return tuple(flags)


def limit_cube_curl_report() -> dict[str, dict[str, float]]:
    """Report raw self-curl clearance and coupled repair at each finger's limit-cube corner.

    Separates the theoretical per-joint limit cube `(MCP_max, PIP_max, DIP_max)`
    from the named pose table so arbitrary limit-cube corners are never implied
    clear when longer distal links require coupled `(PIP, DIP)` backoff.
    """
    m_hi = CONFIG['finger_limits']['mcp'][1]
    p_hi = CONFIG['finger_limits']['pip'][1]
    d_hi = CONFIG['finger_limits']['dip'][1]
    out: dict[str, dict[str, float]] = {}
    for f in FINGERS:
        q = {f'{f}_mcp': float(m_hi), f'{f}_pip': float(p_hi), f'{f}_dip': float(d_hi)}
        repaired = feasible_pose(q)
        out[f] = {
            'raw_curl_gap_mm': float(curl_gaps(q)[f]),
            'repaired_pip_deg': float(repaired[f'{f}_pip']),
            'repaired_dip_deg': float(repaired[f'{f}_dip']),
            'repaired_curl_gap_mm': float(curl_gaps(repaired)[f]),
        }
    return out


def motion_warnings(p: Pose, *, margin_mm: float = .4) -> tuple[str, ...]:
    """Broad screen: reasons to reject a pose. Empty does NOT mean clear.

    Cheap enough for previews and solvers. Solids can still collide in a pose
    without warnings, most often thumb against finger. Use
    `slim.architecture.motion_guard` for a move that must be clear.

    Covers joint limits, neighbouring fingers, the coupled self-curl guard
    (`coupled_curl_warnings`), the thumb CMC floor (CMC >= 5 deg while
    opposition is in 20..70 deg) and all 190 drive boxes. Thumb links, palm,
    skins, loose wires and the way to the pose are not covered. The pose itself
    is never changed.
    """
    q, flags = pose(p), []
    for name, value in q.items():
        lo, hi = _BY_NAME[name].limits
        if not lo - 1e-6 <= value <= hi + 1e-6:
            flags.append(f'{name} = {value:g} is outside {lo:g} to {hi:g}')
    if 20. - 1e-6 <= q['thumb_opposition'] <= 70. + 1e-6 and q['thumb_cmc'] < 5. - 1e-6:
        flags.append(
            f"thumb_cmc = {q['thumb_cmc']:g} is below 5 while "
            f"thumb_opposition = {q['thumb_opposition']:g} is in 20 to 70"
        )
    for (a, b), gap in finger_gaps(q).items():
        if gap < CONFIG['spread_plan']['min_gap']:
            flags.append(f'{a} and {b} fingers have a strip gap of {gap:.2f} mm')
    flags.extend(coupled_curl_warnings(q))
    for pair, gap in drive_gaps(q).items():
        if gap < margin_mm and pair not in _NEXT and pair not in _NEIGHBOURS:
            flags.append(f'{pair[0]} and {pair[1]} drives have a box gap of {gap:.2f} mm')
    return tuple(flags)


# Neighbouring fingers are judged by finger_gaps, which also covers the links.
_NEIGHBOURS = {(a, b) for a in JOINTS for b in JOINTS
               if (a.split('_')[0], b.split('_')[0]) in set(zip(FINGERS, FINGERS[1:]))}


def feasible_pose(p: Pose) -> dict[str, float]:
    """Repair a pose until the broad screen is quiet. NOT a clearance check.

    Never send the result to a motor or call it clear: `motion_warnings` does
    not see thumb links, palm, covers or wires. Returns a pose, never a path.

    Clamps to the joint limits, opens PIP and DIP together until the finger
    clears its own spread drive, then shrinks all spreads until neighbours
    clear. A clear pose comes back unchanged. Raises if a conflict remains,
    which includes the thumb, because no rule here moves it.
    """
    q, need = pose(p), CONFIG['spread_plan']['curl_gap']
    for name in q:
        lo, hi = _BY_NAME[name].limits
        q[name] = min(max(q[name], lo), hi)
    for f in FINGERS:
        q[f'{f}_pip'] = min(q[f'{f}_pip'], _pip_cap(f, q))
    for f, gap in curl_gaps(q).items():
        if gap >= need:
            continue
        bend, low, high = {f'{f}_{s}': q[f'{f}_{s}'] for s in ('pip', 'dip')}, 0., 1.
        for _ in range(18):
            middle = (low + high) / 2
            trial = q | {k: v * middle for k, v in bend.items()}
            low, high = (middle, high) if curl_gaps(trial)[f] >= need else (low, middle)
        q |= {k: v * low for k, v in bend.items()}
    q = feasible_spread(q)
    flags = motion_warnings(q)
    if flags:
        raise ValueError('; '.join(flags))
    return q


# Names that say what the two functions are. The older names stay for callers.
broad_screen, repair_to_screen = motion_warnings, feasible_pose


def __getattr__(name):
    """`Part` needs CadQuery, so the numbers stay importable without it."""
    if name != 'Part':
        raise AttributeError(name)
    from handcad.core import Part as Base, place
    from tools.white_finish.role_map import ALL_WARM_WHITE, STRUCTURAL_WARM_WHITE

    @dataclass(frozen=True, eq=False)
    class Part(Base):
        """handcad Part record whose posed() uses the Slim frames."""

        def __post_init__(self) -> None:
            super().__post_init__()
            # The five contacts and the forty named structures use the index cup finish.
            # This changes display color only. Retain material, process and drive hardware.
            if self.name in ALL_WARM_WHITE:
                object.__setattr__(self, "color", "#E6E5E0")
            if self.name in STRUCTURAL_WARM_WHITE:
                finish = "Warm white. Mask mating faces, bearing surfaces, seats, holes and threads."
                object.__setattr__(self, "meta", {**self.meta, "finish": finish})

        def posed(self, p: Pose) -> 'Part':
            return replace(self, shape=place(self.shape, delta(p)[self.link]))

    globals()['Part'] = Part
    return Part
