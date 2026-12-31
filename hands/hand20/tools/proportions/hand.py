"""Load a straight-pose hand export and prove it is in the right place and at the right size before measuring it.

World mm: right hand, wrist crease Y=0, +X little finger, +Y fingertips, +Z back of the hand.
Slim exports come as a `hand20.export.v1` manifest, Contour exports as a GLB in glTF metres.
"""
from __future__ import annotations

import hashlib
import json
from dataclasses import dataclass, field
from functools import cached_property
from pathlib import Path

import numpy as np

FINGERS = ('index', 'middle', 'ring', 'little')
DIGITS = (*FINGERS, 'thumb')
COVER_GROUPS = ('mechanical', 'balanced', 'organic')
CONTOUR_COVER = ('contour_cover', 'contour_nail')

# Accepted distance between where the model says a finger is and where the mesh is.
SCALE_TOL, SHIFT_TOL, TURN_TOL, RMS_TOL = .006, .6, .35, .6     # ratio, mm, degrees, mm
TIP_TOL = .5                                        # mm, fingertip end against the joint model


class NotRegistered(ValueError):
    """The mesh is at the wrong size, in the wrong place, mirrored, bent or from another revision."""


@dataclass
class Digit:
    """Three straight bones: joint centres and skin tip, with sideways (a) and dorsal (d) directions."""
    points: np.ndarray                              # (4,3)
    a: np.ndarray
    d: np.ndarray

    @property
    def lengths(self):
        return np.linalg.norm(np.diff(self.points, axis=0), axis=1)

    @property
    def u(self):
        v = self.points[3] - self.points[0]
        return v / np.linalg.norm(v)


@dataclass
class Hand:
    name: str
    family: str                                     # slim or contour, which joint model it follows
    rig: dict[str, Digit]
    tri: np.ndarray                                 # (n,3,3) mm
    cover: np.ndarray                               # (n,) bool, True for skins and nails
    nail: np.ndarray                                # (n,) int, digit index or -1
    source: dict = field(default_factory=dict)
    fit: dict = field(default_factory=dict)

    @cached_property
    def size(self):
        """Longest reach of each triangle from its first corner, so far ones can be skipped cheaply."""
        return np.sqrt(((self.tri[:, 1:] - self.tri[:, :1]) ** 2).sum(2).max(1))

    @property
    def covered(self):
        return bool(self.cover.any())


# ---------------------------------------------------------------- joint models

def rig(family: str, pose='neutral') -> dict[str, Digit]:
    """Joint model from the repository, never from the export being checked."""
    if family == 'slim':
        from slim import profile as P
        F, tips = P.frames(pose), P.tips(pose)
        names = {d: P.JOINTS[4 * i + 1:4 * i + 4] for i, d in enumerate(DIGITS)}
    elif family == 'contour':
        from contour.layout import frames as C
        q = None if pose == 'neutral' else pose
        F, tips = C.frames(q), C.tips(q)
        names = {d: [f'{d}_{s}' for s in C.SUFFIX[d][1:]] for d in DIGITS}
    else:
        raise ValueError(f'Unknown family {family}')
    return {d: Digit(np.array([*(F[n][:3, 3] for n in names[d]), tips[d]]),
                     F[names[d][2]][:3, 0], F[names[d][2]][:3, 2]) for d in DIGITS}


def hard_inset(family, finger) -> float:
    """How far a bare fingertip stops short of the skin tip, mm."""
    if family == 'slim':
        from slim.tipshape import FINGER_ALLOWANCE
        return FINGER_ALLOWANCE
    from contour.tip.curves import DIGIT_PARAMS
    return DIGIT_PARAMS[finger]['distal_inset']


def slim_profile_sha() -> str:
    """The hash exports store as `skeleton_sha256`: profile.json with sorted keys."""
    from slim import profile as P
    return hashlib.sha256(json.dumps(P.CONFIG, sort_keys=True).encode()).hexdigest()


# ---------------------------------------------------------------- files

def read_stl(path: Path, sha=None) -> np.ndarray:
    raw = Path(path).read_bytes()
    if sha and hashlib.sha256(raw).hexdigest() != sha:
        raise NotRegistered(f'{path.name} is not the file its manifest lists')
    n = int.from_bytes(raw[80:84], 'little')
    if len(raw) != 84 + 50 * n:
        raise ValueError(f'{path.name} is not a plain binary STL')
    row = np.dtype([('n', '<f4', 3), ('v', '<f4', (3, 3)), ('a', '<u2')])
    return np.frombuffer(raw, row, n, 84)['v'].astype(float)


def _nail(name):
    return next((i for i, d in enumerate(DIGITS) if 'nail' in name and d in name), -1)


def _manifest(path: Path, profile_sha):
    m = json.loads(path.read_text())
    if m.get('schema') != 'hand20.export.v1' or m.get('units') != 'mm':
        raise NotRegistered(f'{path} is not a hand20.export.v1 manifest in mm')
    if m['skeleton_sha256'] != profile_sha:
        raise NotRegistered(f"Export was built from profile {m['skeleton_sha256'][:12]}, this source is {profile_sha[:12]}")
    if any(abs(v) > 1e-6 for v in m['joint_degrees'].values()):
        raise NotRegistered(f"Pose {m['pose']} is bent. Export the neutral pose")
    if m.get('errors'):
        raise NotRegistered(f"Export lists errors: {m['errors'][:2]}")
    tri, cover, nail = [], [], []
    for p in m['parts']:
        T = np.array(p['world_from_stl'])
        t = read_stl(path.parent / p['stl'], p.get('stl_sha256')) @ T[:3, :3].T + T[:3, 3]
        off = np.abs(np.array([t.min((0, 1)), t.max((0, 1))]) - p['bounds_mm']).max()
        if off > .02:
            raise NotRegistered(f"{p['name']} is {off:.2f} mm away from the bounds in its manifest")
        c = p['group'] in COVER_GROUPS
        tri.append(t)
        cover.append(np.full(len(t), c))
        nail.append(np.full(len(t), _nail(p['name']) if c else -1))
    return m, np.concatenate(tri), np.concatenate(cover), np.concatenate(nail)


def load_slim(name, path, hardware=None) -> Hand:
    """`hardware` is a bare manifest to put inside a cover-only export."""
    sha = slim_profile_sha()
    m, tri, cover, nail = _manifest(Path(path), sha)
    src = {'variant': m['variant'], 'pose': m['pose'], 'parts': len(m['parts']), 'profile': sha[:12]}
    if cover.all():
        if hardware is None:
            raise ValueError(f'{name} has a cover but no hand inside. Give the bare export with --hardware')
        h, t, c, n = _manifest(Path(hardware), sha)
        if c.any():
            raise ValueError('--hardware must be a bare export')
        tri, cover, nail = np.concatenate([tri, t]), np.r_[cover, c], np.r_[nail, n]
        src['hardware_parts'] = len(h['parts'])
    return Hand(name, 'slim', rig('slim'), tri, cover, nail, src)


def load_contour(name, path) -> Hand:
    from contour.glove import glb
    M = glb.meshes(path)
    tri = [v[f] for v, f in M.values()]
    is_cover = [k.startswith(CONTOUR_COVER) for k in M]
    cover = np.concatenate([np.full(len(t), c) for t, c in zip(tri, is_cover)])
    nail = np.concatenate([np.full(len(t), _nail(k) if c else -1) for t, k, c in zip(tri, M, is_cover)])
    return Hand(name, 'contour', rig('contour'), np.concatenate(tri), cover, nail,
                {'variant': 'contour', 'pose': 'neutral', 'parts': len(M)})


def load(name, path, hardware=None) -> Hand:
    path = Path(path)
    hand = load_contour(name, path) if path.suffix == '.glb' else load_slim(name, path, hardware)
    return check(hand)


# ---------------------------------------------------------------- registration

def similarity(A, B):
    """Best scale, turn (degrees) and leftover taking plan points A onto B. A mirror image leaves a large leftover."""
    a, b = A.mean(0), B.mean(0)
    p, q = (A - a) @ [1, 1j], (B - b) @ [1, 1j]
    k = (np.conj(p) * q).sum() / (abs(p) ** 2).sum()
    return abs(k), np.degrees(np.angle(k)), np.sqrt((abs(q - k * p) ** 2).mean())


def check(hand: Hand) -> Hand:
    """Compare finger centre lines and tip ends in the mesh with the joint model. Raises NotRegistered."""
    from .sections import Cuts
    reach = float(hand.tri[:, :, 1].max())
    if not 150 < reach < 250:                                       # metres, inches or centimetres end here
        raise NotRegistered(f'{hand.name}: highest point is {reach:.4g} mm above the wrist, so the units are wrong')
    want, got, ends, high = [], [], {}, []
    for f in FINGERS:
        c, g = Cuts(hand, f, hand.cover if hand.covered else None), hand.rig[f]
        L1, L2, L3 = g.lengths
        end = c.end()
        ends[f] = round(float(end - (L1 + L2 + L3)), 3) if np.isfinite(end) else None
        seen = 0
        for s in (.5 * L1, L1, L1 + L2, L1 + L2 + .65 * L3):        # cuts where the hand is close to symmetric
            r = c.at(s)
            if r is None or r.joined:
                continue                                            # open hinge, or webbed to a neighbour
            p = g.points[0] + g.u * s
            seen += 1
            want.append(p)
            got.append(p + g.a * (r.right - r.left) / 2)
        if seen < 2:
            raise NotRegistered(f'{hand.name}: no separate {f} finger where the joint model has one')
        r = c.at(L1 + L2) or Cuts(hand, f).at(L1 + L2)              # the last joint is round about its axis
        high.append((r.top - r.bottom) / 2 if r else np.inf)
        if not np.isfinite(end):
            raise NotRegistered(f'{hand.name}: nothing where the joint model has the {f} finger')
        tip = 0. if hand.covered else -hard_inset(hand.family, f)
        want.append(g.points[3])
        got.append(g.points[3] + g.u * (end - L1 - L2 - L3 - tip))
        if abs(ends[f] - tip) > TIP_TOL:
            raise NotRegistered(f'{hand.name}: {f} tip ends {ends[f] - tip:+.2f} mm from where the joint model puts it')
    want, got = np.array(want)[:, :2], np.array(got)[:, :2]
    k, turn, rms = similarity(want, got)
    shift = [*(got - want).mean(0), np.mean(high)]
    tilt = np.ptp(high)
    hand.fit = {'scale': round(float(k), 5), 'turn_deg': round(float(turn), 3), 'rms_mm': round(float(rms), 3),
                'shift_mm': [round(float(v), 3) for v in shift], 'height_spread_mm': round(float(tilt), 3),
                'tip_end_minus_model_mm': ends}
    if abs(k - 1) > SCALE_TOL:
        raise NotRegistered(f'{hand.name}: size is {k:.4f} of the model')
    if abs(turn) > TURN_TOL or max(map(abs, shift)) > SHIFT_TOL or tilt > SHIFT_TOL or rms > RMS_TOL:
        raise NotRegistered(f'{hand.name}: turned {turn:.2f} deg, shifted {np.round(shift, 2).tolist()} mm, uneven {tilt:.2f} mm, leftover {rms:.2f} mm')
    return hand
