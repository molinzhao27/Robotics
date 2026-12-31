"""Rigid kinematics for HAND20. Lengths in mm, joint angles in degrees.

T_AB maps columns from frame B to frame A. Joint.origin is T_parent,joint
at zero angle. The rotation follows that transform. The motor body belongs
to the parent and the adapter belongs to the child.
"""
from __future__ import annotations

import json
from collections.abc import Iterator, Mapping
from dataclasses import dataclass
from math import cos, isfinite, radians, sin
from pathlib import Path

import numpy as np

CONFIG = json.loads((Path(__file__).resolve().parents[1] / 'config' / 'skeleton.json').read_text())
FINGERS = ('index', 'middle', 'ring', 'little')
DIGITS = (*FINGERS, 'thumb')
Pose = str | Mapping[str, float]
Vector = tuple[float, float, float]
_X = (1., 0., 0.)
_Y = (0., 1., 0.)
_Z = (0., 0., 1.)

# Baseline coupled hard-collision guards (fit-review v2.0). Kept out of
# config/skeleton.json to preserve its published hash and named poses.
LITTLE_MCP_PIP_MAX_DEG = 180.
THUMB_OPPOSITION_CMC_GUARD_DEG = 15.
THUMB_CMC_MIN_ABOVE_OPPOSITION_DEG = 0.
_COUPLED_EPS = 1e-9


@dataclass(frozen=True, eq=False)
class Joint:
    name: str
    digit: str
    parent: str
    child: str
    origin: np.ndarray
    axis: Vector
    limits: tuple[float, float]


def lengths(digit: str) -> tuple[float, float, float]:
    """From first bend to second bend, third bend and finished skin tip."""
    return tuple(CONFIG['digits'][digit]['lengths'])


def _transform(offset=(0., 0., 0.), axis=_X, angle=0.) -> np.ndarray:
    """Rigid transform, with offset expressed in the parent frame."""
    T = np.eye(4)
    if angle:
        x, y, z = axis
        K = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
        a = radians(angle)
        T[:3, :3] += sin(a) * K + (1. - cos(a)) * (K @ K)
    T[:3, 3] = offset
    return T


def _chain(digit: str) -> Iterator[Joint]:
    a, b, _ = lengths(digit)
    d = CONFIG['digits'][digit]
    if digit == 'thumb':
        names = ('opposition', 'cmc', 'mcp', 'ip')
        limits = CONFIG['thumb_limits']
        base = _transform(d['opposition'], _Z, d['yaw'])
        first = _transform(d['cmc_offset'])
        roll = d['roll']
    else:
        names = ('spread', 'mcp', 'pip', 'dip')
        limits = CONFIG['finger_limits']
        station = (0., CONFIG['spread_offset'], 0.)
        base = _transform(np.subtract(d['mcp'], station))
        first = _transform(station)
        roll = 0.
    origins = [base, first, _transform((0, a, 0), _Y, roll), _transform((0, b, 0))]
    parent = 'palm'
    for i, (suffix, origin) in enumerate(zip(names, origins, strict=True)):
        origin.flags.writeable = False
        axis = (0., 0., -1.) if i == 0 else (-1., 0., 0.)
        name = f'{digit}_{suffix}'
        yield Joint(name, digit, parent, name, origin, axis, tuple(limits[suffix]))
        parent = name


_BY_NAME = {j.name: j for d in DIGITS for j in _chain(d)}
JOINTS = tuple(_BY_NAME)
LINKS = ('palm', *JOINTS)


def joints() -> tuple[Joint, ...]:
    """Topological order, four independent revolutes per digit."""
    return tuple(_BY_NAME.values())


def _named_poses() -> dict[str, dict[str, float]]:
    result = {}
    for name, values in CONFIG['poses'].items():
        if set(values) != set(DIGITS) or any(len(v) != 4 for v in values.values()):
            raise ValueError(f'{name} needs four angles per digit')
        angles = (float(q) for d in DIGITS for q in values[d])
        result[name] = dict(zip(JOINTS, angles, strict=True))
    return result


POSES = _named_poses()


def coupled_warnings(p: Pose) -> tuple[str, ...]:
    """Baseline coupled hard-collision guards from fit-review v2.0."""
    q = pose(p)
    flags = []
    total = q['little_mcp'] + q['little_pip']
    if total > LITTLE_MCP_PIP_MAX_DEG + _COUPLED_EPS:
        flags.append(
            f'little_mcp + little_pip = {total:.3f} exceeds '
            f'{LITTLE_MCP_PIP_MAX_DEG:g} degrees'
        )
    if (q['thumb_opposition'] > THUMB_OPPOSITION_CMC_GUARD_DEG + _COUPLED_EPS
            and q['thumb_cmc'] < THUMB_CMC_MIN_ABOVE_OPPOSITION_DEG - _COUPLED_EPS):
        flags.append(
            f'thumb_cmc = {q["thumb_cmc"]:.3f} below '
            f'{THUMB_CMC_MIN_ABOVE_OPPOSITION_DEG:g} degrees with '
            f'thumb_opposition = {q["thumb_opposition"]:.3f} > '
            f'{THUMB_OPPOSITION_CMC_GUARD_DEG:g} degrees'
        )
    return tuple(flags)


def pose(p: Pose = 'neutral', *, check_limits: bool = False,
         check_coupled: bool | None = None) -> dict[str, float]:
    """Expand a named pose or sparse angle mapping. Never silently clamp.

    With check_limits=True, individual joint bounds and the baseline coupled
    collision guards are enforced unless check_coupled=False is passed for
    diagnostic inspection of negative poses. Default check_limits=False
    retains raw diagnostic transformations.
    """
    if isinstance(p, str):
        p = POSES[p]
    if not isinstance(p, Mapping):
        raise TypeError('Expected a pose name or a mapping of joint names to degrees')
    unknown = set(p).difference(JOINTS)
    if unknown:
        raise KeyError(f'Unknown joints {sorted(unknown)}')
    q = {name: float(p.get(name, 0.)) for name in JOINTS}
    for name, value in q.items():
        if not isfinite(value):
            raise ValueError(f'{name} must be finite')
        if check_limits:
            lo, hi = _BY_NAME[name].limits
            if not lo <= value <= hi:
                raise ValueError(f'{name} = {value} outside [{lo}, {hi}] degrees')
    if check_limits if check_coupled is None else check_coupled:
        errors = coupled_warnings(q)
        if errors:
            raise ValueError('; '.join(errors))
    return q


def frames(p: Pose = 'neutral') -> dict[str, np.ndarray]:
    """T_world,link after applying the given joint angles, including fixed palm."""
    q = pose(p)
    F = {'palm': np.eye(4)}
    for j in joints():
        F[j.child] = F[j.parent] @ j.origin @ _transform(axis=j.axis, angle=q[j.name])
    return F


_NEUTRAL_INV = {link: np.linalg.inv(t) for link, t in frames().items()}


def delta(p: Pose = 'neutral') -> dict[str, np.ndarray]:
    """Rigid displacement for shapes that already occupy neutral world space."""
    return {name: t @ _NEUTRAL_INV[name] for name, t in frames(p).items()}


def drive_frame(joint_name: str, p: Pose = 'neutral') -> np.ndarray:
    """Stator frame. Positive drive X points to the rotor, Y along the zero arm."""
    j = _BY_NAME[joint_name]
    clock = 0.
    if j.parent == 'palm':
        clock = 90. if j.digit == 'thumb' else -90.
    return frames(p)[j.parent] @ j.origin @ _transform(axis=_Y, angle=clock)


def drive_stack(*, tail_depth: float | None = None,
                head_height: float | None = None) -> tuple[float, float]:
    """Local X envelope in mm. Defaults include the conservative reservations.

    tail_depth starts at the back of the motor. head_height starts at the
    outside of the metal arm. Overrides screen alternatives without altering
    any part placement or implying the resulting harness can be installed.
    """
    I = CONFIG['interface']
    if any(x is not None and (not isfinite(x) or x < 0) for x in (tail_depth, head_height)):
        raise ValueError('Tail depth and screw head height must be finite and non-negative')
    lo = I['rear_keepout_x'][0] if tail_depth is None else -I['motor_length'] / 2 - tail_depth
    hi = I['head_limit_x'] if head_height is None else I['arm_x'][1] + head_height
    return lo, hi


def tips(p: Pose = 'neutral') -> dict[str, np.ndarray]:
    """Outer skin tip landmarks, not hard cap or pad centres."""
    F = frames(p)
    return {digit: (F[JOINTS[4*i+3]] @ (0, lengths(digit)[2], 0, 1))[:3]
            for i, digit in enumerate(DIGITS)}


def landmarks(p: Pose = 'neutral') -> dict[str, np.ndarray]:
    """Rows per digit are the base, three bend axes and outer tip in world mm."""
    F, T = frames(p), tips(p)
    return {d: np.vstack([*(F[n][:3, 3] for n in JOINTS[4*i:4*i+4]), T[d]])
            for i, d in enumerate(DIGITS)}


def sweep(start: Pose, end: Pose, steps: int = 11) -> Iterator[dict[str, float]]:
    """Inclusive samples of a joint-space segment, with limits checked."""
    if not isinstance(steps, int) or steps < 2:
        raise ValueError('Use at least two samples including the endpoints')
    a, b = pose(start, check_limits=True), pose(end, check_limits=True)
    for i in range(steps):
        t = i / (steps - 1)
        yield pose({k: (1. - t) * a[k] + t * b[k] for k in JOINTS}, check_limits=True)


_NEUTRAL_DRIVES = tuple(drive_frame(key) for key in JOINTS)


def drive_gaps(p: Pose = 'neutral', *, tail_depth: float | None = None,
               head_height: float | None = None) -> dict[tuple[str, str], float]:
    """Conservative box checks in mm for every pair of module stations.

    Positive values lower-bound separation. A nonpositive value flags possible
    overlap. Seats, arms, free cables and shells require separate solid checks.
    """
    D = delta(p)
    matrices = np.array([D[j.parent] @ m for j, m in zip(joints(), _NEUTRAL_DRIVES)])
    lo, hi = drive_stack(tail_depth=tail_depth, head_height=head_height)
    radius = CONFIG['interface']['motor_diameter'] / 2
    # Six face normals and nine edge cross products give the separating axes.
    axes = matrices[:, :3, :3]
    centres = matrices[:, :3, 3] + axes[:, :, 0] * ((hi + lo) / 2)
    half = np.array([(hi - lo) / 2, radius, radius])
    i, k = np.triu_indices(len(axes), 1)
    rows = axes.transpose(0, 2, 1)
    a, b = rows[i], rows[k]
    cross = np.cross(a[:, :, None, :], b[:, None, :, :]).reshape(-1, 9, 3)
    candidates = np.concatenate((a, b, cross), axis=1)
    norms = np.linalg.norm(candidates, axis=-1)
    parallel = norms < 1e-10
    candidates /= np.where(parallel, 1., norms)[:, :, None]
    distance = abs((candidates * (centres[i] - centres[k])[:, None, :]).sum(axis=2))
    extent = (abs(candidates @ axes[i]) + abs(candidates @ axes[k])) @ half
    gaps = np.where(parallel, -np.inf, distance - extent).max(axis=1)
    return {(JOINTS[m], JOINTS[n]): float(g) for m, n, g in zip(i, k, gaps)}


def motion_warnings(p: Pose, *, margin_mm: float = .4) -> tuple[str, ...]:
    """Preview flags only. A clear sample does not establish safe travel."""
    if not isfinite(margin_mm) or margin_mm < 0:
        raise ValueError('Check margin must be finite and non-negative')
    q = pose(p, check_limits=True, check_coupled=False)
    flags = []
    for a, b in zip(FINGERS, FINGERS[1:]):
        left, right = a + '_spread', b + '_spread'
        difference = q[left] - q[right]
        if difference > CONFIG['screening']['convergence_warning_deg']:
            flags.append(f'{left} and {right} converge by {difference:.3f} degrees')
    flags.extend(coupled_warnings(q))
    for (a, b), gap in drive_gaps(q).items():
        if gap <= margin_mm:
            flags.append(f'{a} and {b} have a box separation bound of {gap:.3f} mm')
    return tuple(flags)
