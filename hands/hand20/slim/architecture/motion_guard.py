"""Fail-closed clearance check of a whole Slim move, on the exported 446-part Plate hand.

`slim.profile.motion_warnings` and `feasible_pose` are a broad screen. They miss
thumb links, palm, covers, wires and the way to a pose, so an empty answer from
them never means a pose is clear. This module answers the larger question:

    from slim.architecture import motion_guard as G
    row = G.staged_move('rest', 'pinch_index')       # published list, NumPy only
    report = G.Guard(export_dir).check(['rest', q])  # any move, needs python-fcl
    report.accepted                                  # True only for a clear verdict

A move is a list of poses joined by straight joint-space legs. Each leg is split
until every pair of parts keeps its target gap over every interval (`clear`), a
sample breaks it (`blocked`), or the budget ends (`unproven`). A blocked report
says whether parts touch (`contact`) or only come too close (`below_target`).

The two kinds of evidence differ, see EVIDENCE. Between samples a rigid gap
cannot shrink faster than joint speed times distance from the axis, which is a
bound. Wires also change shape. Their speed is measured on sampled shapes and
multiplied by 1.25, which is an estimate and NOT a proof of continuous clearance.

This is nominal geometry. It is never an approval to drive motors. See LIMITS.
"""
from __future__ import annotations

from collections.abc import Mapping, Sequence
from dataclasses import asdict, dataclass, field
from functools import lru_cache
from hashlib import sha256
import json
from pathlib import Path

import numpy as np

from slim import profile as P
from slim.architecture import motion_sources

HERE = Path(__file__).resolve().parent
INVENTORY, ALLOWLIST = HERE / 'motion_inventory.json', HERE / 'motion_allowlist.json'
ALLOW_SCHEMA, PIN_SCHEMA = 'hand20.slim.motion_allowlist.v1', 'hand20.slim.motion_inventory.v1'
ENGINE = 1          # raise when the method changes, so stored results are not reused

# Required gaps in mm, after both mesh allowances are taken off.
NEED = {'rigid': .40,       # parts that move against each other through two or more joints
        'hinge': .20,       # neighbours on one joint, drawn at 0.40
        'loom': .10,        # wires against anything the same way
        'loom_hinge': .02,  # wires across their own joint. Not touching, not a running clearance
        'pads': 0.}         # a thumb pad and the fingertip it is told to meet
MESH = .025         # mm the true surface may stand proud of its mesh, per side. The pinned
                    # inventory holds a larger number for each part that measured worse
LOOM_MESH = .015    # the same for moving wire tubes built here, largest measured 0.010
FEED_MESH = .06     # and for wires fixed in the palm, largest measured 0.056
RATE_MARGIN = 1.25  # on the wire speed, which is measured on the solved shapes
MAX_SAMPLES = 4000  # per leg
SCREEN_STEP = 1.    # degrees between samples of the broad screen
PLATE_CURL_GAP = 2.2    # mm of `profile.curl_gaps` each finger keeps with the Plate cover on. The bare
                    # hand keeps `spread_plan.curl_gap`, 0.55. The profile measures to the hard tip. Its
                    # soft cup and nail reach further: at 0.55 they enter the finger's own spread wires
                    # and rear tap. At 2.2 they stay 0.76 off the tap and 0.82 off the wires, nominal and
                    # sampled. 1.7 left 0.21 at the middle tap, under the 0.40 of NEED

EVIDENCE = {
    'rigid': 'Bounded between samples from joint rates, on the exported meshes. The mesh allowance is '
             'sampled against the CAD.',
    'wires': 'Sampled estimate, not a proof of continuous clearance. Solved shapes, and a wire speed '
             f'measured every 0.5 degrees times {RATE_MARGIN}.',
    'screen': 'Broad pose rules sampled every degree at most, not bounded between samples.',
}
LIMITS = (
    'Nominal rigid solids. No tolerance, bending, play, wear or thermal change.',
    'Joints are assumed to move in step along straight joint-space legs from the stated start.',
    'Parts on the same link are not checked against each other. That is an assembly check.',
    'Motor insides are not checked: rotor, contacts and rotor screws against their own stator.',
    'Wires use the solved quasi-static shapes. No sag, vibration, snagging or connector plugs.',
    'Wire clearance between samples is an estimate from a measured wire speed, not a proof.',
    'Pads are undeformed. No contact force, grip or squash.',
    'Finger strip, curl, Plate curl, CMC and drive-box rules are sampled along a leg, not proven between samples.',
    'Only the Plate cover. The Seam and Pearl skins are not covered.',
    'No speed, torque, control error, stops or emergency behaviour. Not a motor approval.',
)


class SceneError(ValueError):
    """The exported hand cannot be trusted for this check."""


def _sha(data) -> str:
    raw = data if isinstance(data, bytes) else json.dumps(data, sort_keys=True).encode()
    return sha256(raw).hexdigest()


def profile_sha() -> str:
    """The value every export records as `skeleton_sha256`."""
    return _sha(P.CONFIG)


# ---- the Plate curl rule, on top of the bare one ---------------------------
def plate_warnings(p) -> tuple[str, ...]:
    """Fingers curled further than the Plate cover allows. Empty does NOT mean clear.

    An extra rule for the covered hand. Use it next to `profile.motion_warnings`, which stays the
    rule of the bare hand. Joint limits are the same with and without the cover.
    """
    return tuple(f'{f} finger curls to {gap:.2f} mm from its own spread drive, the Plate cover needs {PLATE_CURL_GAP:g}'
                 for f, gap in P.curl_gaps(p).items() if not gap >= PLATE_CURL_GAP)


def plate_pose(p) -> dict[str, float]:
    """`profile.feasible_pose` with the Plate curl rule. NOT a clearance check, never a path."""
    q = P.pose(p)
    for j in P.joints():
        q[j.name] = min(max(q[j.name], j.limits[0]), j.limits[1])
    for f in P.FINGERS:
        q[f'{f}_pip'] = min(q[f'{f}_pip'], P._pip_cap(f, q))
        if P.curl_gaps(q)[f] >= PLATE_CURL_GAP:
            continue
        bend, low, high = {k: q[k] for k in (f'{f}_pip', f'{f}_dip')}, 0., 1.
        for _ in range(18):
            middle = (low + high) / 2
            ok = P.curl_gaps(q | {k: v * middle for k, v in bend.items()})[f] >= PLATE_CURL_GAP
            low, high = (middle, high) if ok else (low, middle)
        q |= {k: v * low for k, v in bend.items()}
    q = P.feasible_pose(q)
    flags = plate_warnings(q)
    if flags:
        raise ValueError('; '.join(flags))
    return q


def _leg_samples(a, b) -> list[float]:
    """Ends, crossings of the CMC zone and a 1 degree grid."""
    n = max(2, int(np.ceil(abs(b - a).max() / SCREEN_STEP)) + 1)
    ts, k = set(np.linspace(0., 1., n).tolist()), P.JOINTS.index('thumb_opposition')
    if abs(b[k] - a[k]) > 1e-9:
        ts |= {float(t) for t in ((e - a[k]) / (b[k] - a[k]) for e in (20., 70.)) if 0. < t < 1.}
    return sorted(ts)


@lru_cache(maxsize=512)
def _plate_refusal(waypoints: tuple) -> str:
    """Why the Plate curl rule refuses these waypoints and the legs between them, or nothing."""
    V = [np.array(w, float) for w in waypoints]
    for i, (a, b) in enumerate(zip(V, V[1:]), 1):
        for t in _leg_samples(a, b):
            flags = plate_warnings(dict(zip(P.JOINTS, (a + t * (b - a)).tolist())))
            if flags:
                return f'leg {i} at {t:.3f}: {flags[0]}'
    return ''


# ---- published staged moves, no CAD and no FCL ----------------------------
def _waypoint_sha(row) -> str:
    return _sha([[round(float(v), 6) for v in w['q_deg']] for w in row['waypoints']])


def _names(names) -> str:
    return ', '.join(names[:6]) + (f' and {len(names) - 6} more' if len(names) > 6 else '')


def _method_sha(scene: str, pin: Mapping) -> str:
    """Names one scene, its source files, the gaps and this file. Results are never mixed across it."""
    return _sha([ENGINE, scene, NEED, pin['mesh_allowance_mm'], pin['sources_sha256'], MESH, LOOM_MESH, FEED_MESH,
                 RATE_MARGIN, motion_sources.file_sha(Path(__file__))])


def pinned() -> dict:
    """Every part of the one export that was audited, with its mesh hash and allowance.

    Raises unless the skeleton and every file behind the solids, poses and wires are the
    audited ones. See `motion_sources`.
    """
    data = json.loads(INVENTORY.read_text())
    if data.get('schema') != PIN_SCHEMA:
        raise SceneError(f"unsupported inventory {data.get('schema')!r}")
    if data['skeleton_sha256'] != profile_sha():
        raise SceneError('inventory was pinned for another skeleton, pin and audit again')
    if not data.get('sources_sha256'):
        raise SceneError('inventory does not say which source files it was built from, so nothing shows that it '
                         'fits this CAD. Export, pin and audit again')
    stale = motion_sources.changed(data['sources_sha256'])
    if stale:
        raise SceneError(f'{len(stale)} source files changed since the audit: {_names(stale)}. '
                         'Export, pin and audit again')
    return data


def allowlist() -> dict:
    """The committed list. Raises if it was made for another skeleton, CAD source, export or method."""
    try:
        data = json.loads(ALLOWLIST.read_text())
    except OSError as exc:
        raise SceneError('no allowlist, run the audit') from exc
    if data.get('schema') != ALLOW_SCHEMA:
        raise SceneError(f"unsupported allowlist {data.get('schema')!r}")
    if data['skeleton_sha256'] != profile_sha():
        raise SceneError('allowlist was made for another skeleton, run the audit again')
    pin = pinned()
    if data['inventory_sha256'] != _sha(pin):
        raise SceneError('allowlist was made for another export, run the audit again')
    if data.get('method_sha256') != _method_sha(data.get('scene_sha256'), pin):
        raise SceneError('allowlist was made with other gaps or another version of motion_guard.py, run the audit again')
    # Every reader of the list is covered here, also one that never calls staged_move.
    from slim.reach import paths
    for row in paths.load_table(verify_endpoints=False)['paths']:
        entry = data['moves'].get(row['id'])
        if entry and entry['verdict'] == 'clear' and entry['waypoints_sha256'] == _waypoint_sha(row):
            why = _plate_refusal(tuple(tuple(w['q_deg']) for w in row['waypoints']))
            if why:
                raise SceneError(f"allowlist calls {row['id']} clear, but {why}")
    return data


def archived_review() -> dict:
    """The stored review as history, for display. NEVER a clearance, whatever it says.

    It works when `allowlist()` refuses. Results are under `archived_verdict`, so code that
    looks for a `verdict` cannot mistake them for a current one.
    """
    data, why = json.loads(ALLOWLIST.read_text()), None
    try:
        allowlist()
    except SceneError as exc:
        why = str(exc)
    return dict(
        label='Archived review. Says nothing about the current CAD.' if why else
              'Copy of the current review. Use staged_move for an answer.',
        matches_current_cad=why is None, why_not=why, skeleton_sha256=data['skeleton_sha256'],
        inventory_sha256=data['inventory_sha256'], parts=data['parts'],
        moves={k: {f'archived_{f}': m[f] for f in ('verdict', 'cause', 'reasons', 'waypoints_sha256')}
               for k, m in data['moves'].items()})


def staged_move(start: str, end: str, *, fan: str = 'slim') -> dict:
    """A `slim.reach` path, only if this module checked those exact waypoints.

    Raises KeyError for a move that is not listed or was refused, and SceneError when the CAD,
    wires, poses, method or waypoints changed since the audit. Never falls back to a straight
    line between two named poses.
    """
    from slim import reach
    row, listed = reach.get_path(start, end, fan=fan), allowlist()['moves']
    stored = '>'.join(reversed(row['id'].split('>'))) if row['reversed'] else row['id']
    forward = dict(row, waypoints=row['waypoints'][::-1]) if row['reversed'] else row
    entry = listed.get(stored)
    if entry is None:
        raise KeyError(f"{row['id']} is not on the checked list")
    if entry['verdict'] != 'clear':
        raise KeyError(f"{row['id']} was checked and refused, {entry['cause']}: {'; '.join(entry['reasons'])}")
    if entry['waypoints_sha256'] != _waypoint_sha(forward):
        raise SceneError(f"{row['id']}: waypoints changed since they were checked")
    return dict(row, guard=entry)


# ---- scene ----------------------------------------------------------------
def _stl(path: Path, want: str) -> np.ndarray:
    """Triangles of a binary STL whose bytes match the manifest."""
    raw = path.read_bytes()
    if _sha(raw) != want:
        raise SceneError(f'{path.name}: file differs from the manifest')
    n = int.from_bytes(raw[80:84], 'little')
    if n == 0 or len(raw) != 84 + 50 * n:
        raise SceneError(f'{path.name}: not a complete binary STL')
    rows = np.frombuffer(raw, np.dtype([('v', '<f4', (4, 3)), ('a', '<u2')]), n, 84)
    return rows['v'][:, 1:].astype(float)


def inventory(manifest: Mapping) -> dict:
    return {p['name']: [p['link'], p['group'], p['pose_mode'], p['meta'].get('role'), p['stl_sha256']]
            for p in manifest['parts']}


def _cluster(name, meta, group):
    """Parts moved and exempted together. Everything else on a link is 'body'."""
    joint = next((j for j in P.JOINTS if f'{j}_' in f'{name}_'), None)
    if group == 'drive':
        return ('rotor' if name.endswith('_rotor') else 'stator'), joint   # contacts sit in the stator
    if '_rotor_screw_' in name:
        return 'rotor', joint
    if meta.get('role') == 'rear tap':
        return 'tap', joint
    if group == 'electronics':
        return 'wrist', None
    if name == 'thumb_ip_pad' or name.endswith('_dip_cup'):
        return 'pad', joint
    return 'body', None


def _smooth(x, step=.6):
    """The cubic through the solved nodes, as `slim.electronics` draws it."""
    from scipy.interpolate import CubicSpline
    u = np.r_[0., np.linalg.norm(np.diff(x, axis=0), axis=1).cumsum()]
    return CubicSpline(u, x)(np.linspace(0., u[-1], int(u[-1] / step) + 2))


def _moving_curve(points, *, tails=True, sag=.002):
    """Sample electronics._moving_arcs with its G1 midpoints and straight clamps.

    Input always includes the two extra tail points. The default chords stay
    within 0.002 mm of the arcs. A free-span query ends at the two strip edges.
    No CAD import is needed to calculate a moving wire in the motion guard.
    """
    pts = np.asarray(points, float)
    x = pts[1:-1]
    delta = np.diff(x, axis=0)
    lengths = np.linalg.norm(delta, axis=1)
    if len(lengths) < 2 or not np.all(lengths > 0.) or not sag > 0.:
        raise SceneError('invalid moving wire segments or sampling tolerance')
    tangents = delta / lengths[:, None]
    m = .5 * (x[:-1] + x[1:])
    a, b = m[:-1], m[1:]
    ta, tb = tangents[:-1], tangents[1:]
    v = b - a

    def dot(u, w):
        return np.einsum('ij,ij->i', u, w)

    # The CAD uses one tangent arc for equal chords up to its 2.6 mm step.
    # Otherwise construct two arcs sharing an internal tangent.
    split = ((np.abs(np.diff(lengths)) > 1.e-4 * np.maximum(lengths[:-1], lengths[1:]))
             | (np.linalg.norm(v, axis=1) > 2.6))
    k = 2. * (1. - dot(ta, tb))
    h, vv = dot(v, ta + tb), dot(v, v)
    d = vv / (h + np.sqrt(np.maximum(0., h*h + k*vv)))
    ca, cb = a + d[:, None] * ta, b - d[:, None] * tb
    mid, tm = .5 * (ca + cb), cb - ca
    size = np.linalg.norm(tm, axis=1)
    tm = np.divide(tm, size[:, None], out=ta.copy(), where=size[:, None] > 1.e-12)
    keep = np.column_stack((np.ones_like(split), split))
    start = np.stack((a, mid), axis=1)[keep]
    tangent = np.stack((ta, tm), axis=1)[keep]
    end = np.stack((np.where(split[:, None], mid, b), b), axis=1)[keep]

    # A tangent circle has R=|chord|²/(2*off). The CAD substitutes a line
    # below 1e-5 mm of offset. R*(1-cos(angle/2)) <= R*angle²/8 bounds sag.
    chord = end - start
    along = dot(chord, tangent)
    normal = chord - along[:, None] * tangent
    off = np.linalg.norm(normal, axis=1)
    arc = off >= 1.e-5
    radius = np.divide(dot(chord, chord), 2.*off, out=np.zeros_like(off), where=arc)
    normal /= np.where(arc, off, 1.)[:, None]
    angle = 2. * np.arctan2(off, along)
    count = np.maximum(1, np.ceil(angle * np.sqrt(radius / (8.*sag))).astype(int))
    i = np.repeat(np.arange(len(count)), count)
    phi = angle[i] * (np.arange(len(i)) - (np.cumsum(count) - count)[i]) / count[i]
    path = (start[i] + (radius[i] * np.sin(phi))[:, None] * tangent[i]
            + (2. * radius[i] * np.sin(.5*phi)**2)[:, None] * normal[i])
    limits = pts if tails else x
    return np.concatenate((limits[:1], path, m[-1:], limits[-1:]))


def _tube(lines, radius, sides=12):
    """Closed tubes around wire centrelines. The polygon encloses the round wire."""
    r, turn = radius / np.cos(np.pi / sides), np.linspace(0, 2 * np.pi, sides, endpoint=False)
    k, V, F, base = np.arange(sides), [], [], 0
    for x in lines:
        t = np.gradient(x, axis=0)
        t /= np.linalg.norm(t, axis=1)[:, None]
        # One reference direction per wire, away from every tangent, so rings do not twist.
        ref = np.linalg.svd(t, full_matrices=True)[2][-1]
        u = ref - (t @ ref)[:, None] * t
        size = np.linalg.norm(u, axis=1)
        if size.min() < .05:
            raise SceneError('a wire bends through every direction, the tube would twist')
        u /= size[:, None]
        V.append((x[:, None] + r * (np.cos(turn)[None, :, None] * u[:, None]
                                    + np.sin(turn)[None, :, None] * np.cross(t, u)[:, None])).reshape(-1, 3))
        n = len(x)
        i = (np.arange(n - 1)[:, None] * sides + k).ravel() + base
        j = (np.arange(n - 1)[:, None] * sides + (k + 1) % sides).ravel() + base
        F += [np.c_[i, j, i + sides], np.c_[j, j + sides, i + sides]]
        F += [np.c_[np.zeros(sides - 2, int), k[1:-1], k[2:]] + base + e for e in (0, (n - 1) * sides)]
        base += n * sides
    return np.concatenate(V), np.concatenate(F)


@dataclass
class _Body:
    key: tuple                  # (link, cluster, joint)
    names: list
    tris: np.ndarray | None     # neutral world, None for a loom
    owner: np.ndarray | None
    flex: str | None = None     # joint that also changes the shape
    rate: float = 0.            # mm per degree of that change
    skin: float = MESH
    reach: float = 0.
    centre: np.ndarray = None
    half: np.ndarray = None
    obj: object = None
    shown: float | None = None

    @property
    def link(self):
        return self.key[0]

    @property
    def loom(self):
        return self.key[1] == 'loom'


@dataclass(frozen=True)
class Report:
    """`verdict` is clear, blocked or unproven. Only clear is accepted.

    `cause` of a blocked move is contact (exported meshes touch), below_target
    (apart, but closer than required), inside, or screen (a broad pose rule).
    """
    verdict: str
    reasons: tuple = ()
    legs: tuple = ()
    meets: tuple = ()
    cause: str | None = None
    evidence: Mapping = field(default_factory=lambda: dict(EVIDENCE))
    required_gap_mm: Mapping = field(default_factory=lambda: dict(NEED))
    scene_sha256: str | None = None
    skeleton_sha256: str = field(default_factory=profile_sha)
    parts_checked: int = 0
    not_checked: tuple = LIMITS
    motor_approval: bool = False

    @property
    def accepted(self) -> bool:
        return self.verdict == 'clear' and bool(self.legs) and not self.reasons

    def require(self) -> 'Report':
        if not self.accepted:
            raise ValueError(f"move {self.verdict}: {'; '.join(self.reasons) or 'nothing was checked'}")
        return self

    def as_dict(self) -> dict:
        return dict(asdict(self), accepted=self.accepted)


class Guard:
    """Loads one neutral Plate export and checks moves against it. Reuse the object."""

    def __init__(self, export: str | Path):
        try:
            import fcl
        except ImportError as exc:
            raise SceneError('python-fcl is missing, so no move can be checked') from exc
        self.fcl = fcl
        self.root = Path(export)
        try:
            self.manifest = json.loads((self.root / 'manifest.json').read_text())
        except (OSError, ValueError) as exc:
            raise SceneError(f'no readable export manifest in {self.root}') from exc
        pin = self._pin = pinned()
        self._allow = pin['mesh_allowance_mm']
        self._check_manifest(pin['parts'], pin['sources_sha256'])
        self.chain = {'palm': ()}
        self.J = {j.name: j for j in P.joints()}
        for n, j in self.J.items():
            self.chain[n] = (*self.chain[j.parent], n)
        self._load()
        self._pairs()
        self._hinges, self._rates, self._legs = None, {}, {}

    # ---- input checks -----------------------------------------------------
    def _check_manifest(self, expected, sources):
        m = self.manifest
        want = dict(schema='hand20.export.v1', profile='slim', profile_schema=P.CONFIG['schema'],
                    variant='mechanical', module='all', pose='neutral', units='mm', diagnostic=False,
                    errors=[], skeleton_sha256=profile_sha())
        bad = [f'{k} is {m.get(k)!r}' for k, v in want.items() if m.get(k) != v]
        if bad:
            raise SceneError('unusable export: ' + ', '.join(bad))
        built = m.get('sources_sha256')
        if not built:
            raise SceneError('unusable export: it does not name its source files, or one changed during the build')
        other = sorted(k for k in {*built, *sources} if built.get(k) != sources.get(k))
        if other:
            raise SceneError(f'unusable export: built from other source files than the audit, {_names(other)}')
        got = inventory(m)
        if len(got) != len(m['parts']):
            raise SceneError('export repeats a part name')
        missing, extra = sorted(set(expected) - set(got)), sorted(set(got) - set(expected))
        moved = sorted(k for k in set(got) & set(expected) if list(got[k]) != list(expected[k]))
        for label, names in (('missing', missing), ('unknown', extra), ('changed', moved)):
            if names:
                raise SceneError(f"{len(names)} parts {label}: {', '.join(names[:6])}")

    def _load(self):
        from slim.wiring import routes, shapes
        self._shapes, self._od = shapes, routes.OD
        groups, digest, self._tubes = {}, [], {}
        neutral = P.frames()
        self.parts = {}
        for p in self.manifest['parts']:
            T = np.array(p['world_from_stl'], float)
            digest.append([p['name'], p['link'], p['stl_sha256'], np.round(T, 9).tolist()])
            tris = _stl(self.root / p['stl'], p['stl_sha256']) @ T[:3, :3].T + T[:3, 3]
            if p['pose_mode'] == 'rigid' and not np.allclose(T, neutral[p['link']], atol=1e-6):
                raise SceneError(f"{p['name']}: not placed on its neutral link frame")
            self.parts[p['name']] = p['link'], tris
            if p['meta'].get('role') != 'loom':
                groups.setdefault((p['link'], *_cluster(p['name'], p['meta'], p['group'])), []).append(p['name'])
        self.bodies = []
        for key, names in groups.items():
            tris = [self.parts[n][1] for n in names]
            owner = np.repeat(np.arange(len(names)), [len(t) for t in tris])
            skin = max(MESH, *(self._allow.get(n, 0.) for n in names))
            self.bodies.append(self._rigid(_Body(key, names, np.concatenate(tris), owner, skin=skin)))
        lines = shapes.world()
        looms = {p['name'] for p in self.manifest['parts'] if p['meta'].get('role') == 'loom'}
        if set(lines) != looms:
            raise SceneError('solved wire shapes and exported looms differ')
        for name in sorted(looms):
            self._loom_fits(name, lines[name])
            self.bodies.append(self._loom(name))
        digest.append(_sha(Path(shapes.SHAPES).read_bytes()))
        self.scene_sha256 = _sha([profile_sha(), digest])
        self.method_sha256 = _method_sha(self.scene_sha256, self._pin)

    def _loom_fits(self, name, lines):
        """The numbers used for motion must describe the exported neutral loom."""
        v = self.parts[name][1].reshape(-1, 3)
        to = name.removeprefix('loom_')
        path = _moving_curve if to in self.J and self.J[to].parent != 'palm' else _smooth
        v, lines = v[::max(1, len(v) // 400)], [path(w) for w in lines]
        a = np.concatenate([w[:-1] for w in lines])
        d = np.concatenate([np.diff(w, axis=0) for w in lines])
        s = np.clip(((v[:, None] - a) * d).sum(2) / (d * d).sum(1), 0, 1)
        off = np.linalg.norm(v[:, None] - a - s[..., None] * d, axis=2).min(1).max()
        if off > self._od / 2 + self._loom_skin(name):
            raise SceneError(f'{name}: exported wires stand {off:.3f} mm from the solved centreline')

    # ---- bodies -----------------------------------------------------------
    def _bvh(self, v, f):
        m = self.fcl.BVHModel()
        m.beginModel(len(v), len(f))
        m.addSubModel(v, f)
        m.endModel()
        return self.fcl.CollisionObject(m, self.fcl.Transform())

    def _box(self, b, v):
        T = P.frames()[b.link]
        local = (v - T[:3, 3]) @ T[:3, :3]
        lo, hi = local.min(0), local.max(0)
        b.centre, b.half = T[:3, :3] @ ((lo + hi) / 2) + T[:3, 3], (hi - lo) / 2
        return float(np.linalg.norm(local, axis=1).max())

    def _rigid(self, b):
        v = b.tris.reshape(-1, 3)
        b.reach = self._box(b, v)
        b.obj = self._bvh(v, np.arange(len(v)).reshape(-1, 3))
        return b

    def _loom_skin(self, name):
        to = name.removeprefix('loom_')
        return LOOM_MESH if to in self.J and self.J[to].parent != 'palm' else FEED_MESH

    def _loom_lines(self, b, angle):
        """Wire centrelines in neutral world space of the link that carries them."""
        if not b.flex:
            return self._shapes.world()[b.names[0]]
        F, end = P.drive_frame(b.flex), self._shapes.END
        return self._shapes._tails(self._shapes.crossing(b.flex, angle), end, end) @ F[:3, :3].T + F[:3, 3]

    def _loom(self, name):
        """A crossing is carried by the parent link and shaped by one joint."""
        to = name.removeprefix('loom_')
        parent = self.J[to].parent if to in self.J else 'palm'
        flex = parent if parent != 'palm' else None
        link = self.J[flex].parent if flex else 'palm'
        b = _Body((link, 'loom', to), [name], None, None, flex, skin=self._loom_skin(name))
        if flex:
            lo, hi = self.J[flex].limits
            grid = np.linspace(lo, hi, int(np.ceil((hi - lo) / .5)) + 1)
            runs = [self._loom_lines(b, float(a)) for a in grid]
            step = max(np.linalg.norm(y - x, axis=2).max() for x, y in zip(runs, runs[1:]))
            b.rate = RATE_MARGIN * float(step) / (grid[1] - grid[0])
        else:
            runs = [self._loom_lines(b, 0.)]
        # One box around every shape the wires take, so most pairs need no wire mesh.
        b.reach = self._box(b, np.concatenate([x.reshape(-1, 3) for x in runs])) + self._od
        b.half = b.half + self._od
        self._shape_loom(b, 0.)
        return b

    def _shape_loom(self, b, angle):
        if b.shown == angle:
            return
        key = b.names[0], angle
        if key not in self._tubes:
            if len(self._tubes) > 3000:
                self._tubes.clear()
            path = _moving_curve if b.flex else _smooth
            v, f = _tube([path(w) for w in self._loom_lines(b, angle)], self._od / 2)
            self._tubes[key] = self._bvh(v, f), np.zeros(len(f), int)
        (b.obj, b.owner), b.shown = self._tubes[key], angle

    # ---- pairs ------------------------------------------------------------
    @staticmethod
    def _exempt(a, b):
        """Pairs that touch by design. Nothing else may be left out."""
        for (_, ka, ja), (_, kb, jb) in ((a.key, b.key), (b.key, a.key)):
            if ka == 'stator' and kb == 'rotor' and ja == jb:
                return 'motor inside'
            if ka == 'loom' and kb == 'tap' and ja in P.JOINTS and jb in (ja, P._BY_NAME[ja].parent):
                return 'wire on its own terminal'
        return None

    def _depends(self, b):
        return set(self.chain[b.link]) | ({b.flex} if b.flex else set())

    def _pairs(self):
        self.pairs, self.single, self.exempt = [], {}, []
        for i, a in enumerate(self.bodies):
            for b in self.bodies[i + 1:]:
                common = set(self.chain[a.link]) & set(self.chain[b.link])
                free = (self._depends(a) | self._depends(b)) - common
                if not free:
                    continue                      # never move against each other
                why = self._exempt(a, b)
                if why:
                    self.exempt.append((a, b, why))
                elif len(free) == 1:
                    self.single.setdefault(free.pop(), []).append((a, b))
                else:
                    self.pairs.append((a, b))

    def _kind(self, a, b, meet):
        if a.loom or b.loom:
            return 'loom'
        if a.key[1] == b.key[1] == 'pad' and {a.key[2], b.key[2]} in [{'thumb_ip', f'{f}_dip'} for f in meet]:
            return 'pads'
        return 'rigid'

    def _speeds(self, pairs):
        for a, b in pairs:
            if (id(a), id(b)) not in self._rates:
                self._rates[id(a), id(b)] = self._speed(a, b)
        return np.array([self._rates[id(a), id(b)] for a, b in pairs])

    def _speed(self, a, b):
        """Largest closing speed in mm per degree of each joint."""
        out = np.zeros(len(P.JOINTS))
        for x, y in ((a, b), (b, a)):
            names = self.chain[x.link]
            for i, n in enumerate(names):
                if n not in self.chain[y.link]:
                    arm = sum(float(np.linalg.norm(self.J[m].origin[:3, 3])) for m in names[i + 1:])
                    out[P.JOINTS.index(n)] += np.radians(arm + x.reach)
            if x.flex:
                out[P.JOINTS.index(x.flex)] += x.rate
        return out

    # ---- one straight leg -------------------------------------------------
    def _place(self, D, q, bodies):
        for b in bodies:
            if b.flex:
                self._shape_loom(b, q[b.flex])
            T = D[b.link]
            b.obj.setTransform(self.fcl.Transform(T[:3, :3], T[:3, 3]))

    def _boxes(self, D, pairs):
        """Separating-axis lower bound of every pair of oriented boxes."""
        made, side = {}, []
        for b in {id(b): b for p in pairs for b in p}.values():
            T = D[b.link]
            made[id(b)] = T[:3, :3] @ b.centre + T[:3, 3], T[:3, :3] @ P._NEUTRAL_INV[b.link][:3, :3].T, b.half
        for k in (0, 1):
            side.append([np.array(v) for v in zip(*(made[id(p[k])] for p in pairs))])
        (ca, A, ha), (cb, B, hb) = side
        a, b = A.transpose(0, 2, 1), B.transpose(0, 2, 1)
        N = np.concatenate((a, b, np.cross(a[:, :, None], b[:, None]).reshape(-1, 9, 3)), 1)
        size = np.linalg.norm(N, axis=2)
        flat = size < 1e-6
        N = N / np.where(flat, 1., size)[..., None]
        d = abs(np.einsum('nki,ni->nk', N, ca - cb))
        d -= np.einsum('nkj,nj->nk', abs(N @ A), ha) + np.einsum('nkj,nj->nk', abs(N @ B), hb)
        return np.where(flat, -np.inf, d).max(1)

    def _gap(self, a, b):
        r = self.fcl.DistanceResult()
        d = self.fcl.distance(a.obj, b.obj, self.fcl.DistanceRequest(), r)
        return max(0., float(d)), (a.names[a.owner[r.b1]], b.names[b.owner[r.b2]])

    def _leg(self, q0, q1, pairs, need, kinds):
        """Hold every pair to `need` over the closed leg, or say what stopped it.

        A pair that comes too close is followed on, down to contact, so that a
        touch later in the leg is not reported as a mere shortfall.
        """
        q0, q1 = np.asarray(q0, float), np.asarray(q1, float)
        need, rate = np.array(need, float), self._speeds(pairs) @ abs(q1 - q0)
        skin = np.array([a.skin + b.skin for a, b in pairs])
        tight, close, count = {}, {}, 0

        def sample(t, idx, h):
            nonlocal count
            count += 1
            q = dict(zip(P.JOINTS, (q0 + t * (q1 - q0)).tolist()))
            D = P.delta(q)
            low = self._boxes(D, [pairs[i] for i in idx]) - skin[idx] - rate[idx] * h
            near, keep = np.flatnonzero(low <= need[idx]), []
            self._place(D, q, {id(b): b for k in near for b in pairs[idx[k]]}.values())
            for k in near:
                i = idx[k]
                d, names = self._gap(*pairs[i])
                kind = kinds[i]
                row = dict(gap_mm=round(d, 4), pair=names, t=round(float(t), 5))
                if kind not in tight or d < tight[kind]['gap_mm']:
                    tight[kind] = row
                if d <= 0.:
                    return None, dict(row, kind=kind)
                if d - skin[i] < need[i]:
                    if i not in close:
                        close[i] = dict(row, kind=kind, target_mm=float(need[i]), mesh_allowance_mm=round(skin[i], 4))
                        need[i] = skin[i] = 0.
                if i in close and d < close[i]['gap_mm']:
                    close[i].update(row)
                if d - skin[i] - rate[i] * h <= need[i] and h > 0.:
                    keep.append(i)
            return np.array(keep, int), None

        def result(state, cause=None, **more):
            rows = sorted(close.values(), key=lambda r: r['gap_mm'])[:6]
            return dict(state=state, cause=cause, below_target=rows, tight=tight, samples=count, **more)

        every, left = np.arange(len(pairs)), None
        queue = [(1., 1., every), (0., 0., every), (0., 1., every)]    # both ends, then the leg
        while queue:
            a, b, idx = queue.pop(0)
            keep, hit = sample((a + b) / 2, idx, (b - a) / 2)
            if hit:
                return result('blocked', 'contact', contact=hit)
            if len(keep):
                if count >= MAX_SAMPLES:
                    left = [[pairs[i][0].names[0], pairs[i][1].names[0]] for i in keep[:4]]
                    break
                queue += [(a, (a + b) / 2, keep), ((a + b) / 2, b, keep)]
        if close:                                     # contact later in the leg is open if `left` is set
            return result('blocked', 'below_target', left=left)
        return result('unproven', left=left) if left else result('clear')

    def sweep_hinge(self, joint) -> dict:
        """Pairs that depend on this joint alone, checked over its full travel."""
        pairs, q = self.single[joint], [P.pose({joint: v}) for v in self.J[joint].limits]
        kinds = ['loom_hinge' if a.loom or b.loom else 'hinge' for a, b in pairs]
        return self._leg(*([p[j] for j in P.JOINTS] for p in q), pairs, np.array([NEED[k] for k in kinds]), kinds)

    def hinges(self) -> dict:
        """All twenty sweeps, from the committed audit when scene and method are the same."""
        if self._hinges is None:
            try:
                stored = allowlist()
            except SceneError:
                stored = {}
            if stored.get('method_sha256') == self.method_sha256 and set(stored['hinges']) == set(self.single):
                self._hinges = stored['hinges']
            else:
                self._hinges = {j: self.sweep_hinge(j) for j in self.single}
        return self._hinges

    # ---- start pose -------------------------------------------------------
    def _swallowed(self, q):
        """A part wholly inside another has a positive surface gap. Look for one."""
        D, boxes = P.delta(q), {}
        for b in self.bodies:
            if not b.loom:
                T = D[b.link]
                for n in b.names:
                    v = self.parts[n][1] @ T[:3, :3].T + T[:3, 3]
                    boxes[n] = v.reshape(-1, 3).min(0), v.reshape(-1, 3).max(0), v, b
        names = list(boxes)
        lo, hi = (np.array([boxes[n][k] for n in names]) for k in (0, 1))
        nested = ((lo[:, None] >= lo[None]) & (hi[:, None] <= hi[None])).all(2)
        ray = np.array([.36, .48, .8])
        for i, k in zip(*np.nonzero(nested)):
            (_, _, inner, a), (_, _, outer, b) = boxes[names[i]], boxes[names[k]]
            if a.link == b.link or self._exempt(a, b):
                continue
            p, (x, y, z) = inner[0, 0], outer.transpose(1, 0, 2)
            e, f = y - x, z - x
            h = np.cross(ray, f)
            det = (e * h).sum(1)
            ok = abs(det) > 1e-12
            inv = np.where(ok, 1 / np.where(ok, det, 1.), 0.)
            s = p - x
            u, c = (s * h).sum(1) * inv, np.cross(s, e)
            w, far = c @ ray * inv, (f * c).sum(1) * inv
            if (ok & (u >= 0) & (w >= 0) & (u + w <= 1) & (far > 0)).sum() % 2:
                return names[i], names[k]
        return None

    # ---- public check -----------------------------------------------------
    def check(self, poses: Sequence, *, start_meets: str | None = None, goal_meets: str | None = None) -> Report:
        """Check the straight legs through `poses`, first to last.

        The first pose is where the hand really is. The last one is the goal.
        `goal_meets` names the finger whose soft tip closes on the thumb pad on
        the last leg, `start_meets` the one that leaves it on the first. Those
        two pads may come closer than the running gap but still not touch.
        A clear result also holds for the exact reverse: the gaps depend on the
        pose, not on the direction.
        """
        meets = start_meets, goal_meets
        base = dict(scene_sha256=self.scene_sha256, parts_checked=len(self.parts), meets=meets)
        if set(meets) - {None, *P.FINGERS}:
            raise ValueError(f'unknown fingers in {meets!r}')
        if isinstance(poses, (str, Mapping)) or len(poses) < 2:
            return Report('unproven', ('a goal alone is not enough, give the start and any poses between',), **base)
        try:
            Q = [P.pose(p) for p in poses]
        except (KeyError, TypeError, ValueError) as exc:
            return Report('unproven', (f'bad pose: {exc}',), **base)
        V = [np.array([q[j] for j in P.JOINTS]) for q in Q]
        for i, (a, b) in enumerate(zip(V, V[1:]), 1):
            why = _screen_leg(a, b)
            if why:
                return Report('blocked', (f'leg {i}: {why}',), cause='screen', **base)
        for joint, row in self.hinges().items():
            if row['state'] != 'clear':
                return Report(row['state'], (f'{joint} travel: {_text(row)}',), cause=row['cause'], **base)
        inside = self._swallowed(Q[0])
        if inside:
            return Report('blocked', (f'start: {inside[0]} is inside {inside[1]}',), cause='inside', **base)
        legs = []
        for i, (a, b) in enumerate(zip(V, V[1:]), 1):
            meet = {start_meets if i == 1 else None, goal_meets if i == len(V) - 1 else None} - {None}
            kinds = [self._kind(x, y, meet) for x, y in self.pairs]
            key = a.tobytes(), b.tobytes(), tuple(sorted(meet))
            if key not in self._legs:
                self._legs[key] = self._leg(a, b, self.pairs, np.array([NEED[k] for k in kinds]), kinds)
            legs.append(self._legs[key])
            if legs[-1]['state'] != 'clear':
                return Report(legs[-1]['state'], (f'leg {i}: {_text(legs[-1])}',), tuple(legs),
                              cause=legs[-1]['cause'], **base)
        return Report('clear', (), tuple(legs), **base)


def _text(row) -> str:
    if row['cause'] == 'contact':
        c = row['contact']
        return f"{c['pair'][0]} and {c['pair'][1]} touch at {c['t']:.3f} of the way"
    if row['cause'] == 'below_target':
        c = row['below_target'][0]
        end = 'later contact is not excluded' if row['left'] else 'no contact found'
        return (f"{c['pair'][0]} and {c['pair'][1]} come to {c['gap_mm']} mm at {c['t']:.3f} of the way, "
                f"target {c['target_mm']} plus mesh allowance {c['mesh_allowance_mm']}, {end}")
    return f"sample budget ended with {row['left']} open"


def _screen_leg(a, b) -> str:
    """Broad pose rules and the Plate curl rule along a leg."""
    for t in _leg_samples(a, b):
        q = dict(zip(P.JOINTS, (a + t * (b - a)).tolist()))
        flags = P.motion_warnings(q) or plate_warnings(q)
        if flags:
            return f'broad screen at {t:.3f}: {flags[0]}'
    return ''
