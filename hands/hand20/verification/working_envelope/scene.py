"""The bare working hand as posable solids: 412 mechanism parts and the four soft fingertip cups.

Loads two frozen neutral exports and refuses them unless they were built from the CAD, wires and
profile in this checkout. Nothing is rebuilt here.
"""
from __future__ import annotations

import json
from hashlib import sha256
from pathlib import Path

import fcl
import numpy as np

from slim import profile as P
from slim.architecture import motion_guard as G
from slim.architecture import motion_sources
from slim.wiring import routes, shapes, simulate
from tools.working_hand import core as working_hand

CUPS = tuple(f'plate_{f}_dip_cup' for f in P.FINGERS)
SCREWS = {f'palm_guard_{i}_screw' for i in range(1, 5)}     # M2x6 on the bare hand, M2x8 under the Plate shield
SIX = ('index_spread', 'middle_spread', 'ring_spread', 'little_spread', 'thumb_opposition', 'thumb_cmc')
R = routes.OD / 2
CURL = G.PLATE_CURL_GAP                                     # 2.2, the cups need it


class StaleInput(ValueError):
    """An input does not belong to this checkout."""


def _manifest(root: Path) -> dict:
    return json.loads((root / 'manifest.json').read_text())


def sources(core: Path, plate: Path, work: Path | None = None) -> dict:
    """Checks both exports against the live files and returns every hash a result depends on.

    `tools.working_hand` then proves the pair the way it does before it builds the 416-part hand, so the parts
    used here are the ones that hand is made of. With `work`, that built hand is read back as well.
    """
    a, b = _manifest(core), _manifest(plate)
    stale = motion_sources.changed(b.get('sources_sha256') or {})
    if stale:
        raise StaleInput(f'{len(stale)} CAD source files differ from the Plate export: {stale[:5]}')
    for label, m, variant, count in (('mechanism', a, 'mechanism', 412), ('Plate', b, 'mechanical', 443)):
        if m['skeleton_sha256'] != G.profile_sha() or m['variant'] != variant or len(m['parts']) != count \
                or m['pose'] != 'neutral' or m['errors'] or m['diagnostic']:
            raise StaleInput(f'the {label} export is not the live neutral one with {count} parts')
    pa, pb = ({p['name']: p['stl_sha256'] for p in m['parts']} for m in (a, b))
    other = {n for n in pa if pb.get(n) != pa[n]}
    if other != SCREWS:
        raise StaleInput(f'bare parts differ between the exports: {sorted(other ^ SCREWS)[:5]}')
    table = b['sources_sha256']
    digest = [sha256((r / 'manifest.json').read_bytes()).hexdigest() for r in (core, plate)]
    parents = working_hand.load_parents(core, digest[0], plate, digest[1])
    want = parents.expected
    mine = pa | {c: pb[c] for c in CUPS}
    if mine != {n: r['stl_sha256'] for n, r in want.items()}:
        raise StaleInput('these parts are not the ones of the 416-part working hand')
    built = working_hand.verify(work, parents)['manifest_sha256'] if work else None
    return dict(core_manifest_sha256=digest[0], plate_manifest_sha256=digest[1], working_manifest_sha256=built,
                profile_sha256=G.profile_sha(), wire_stamp=simulate.stamp(),
                wire_shapes_sha256=table['slim/wiring/shapes.npz'],
                cad_sources_sha256=sha256(json.dumps(table, sort_keys=True).encode()).hexdigest(),
                parts_sha256=sha256(json.dumps(sorted([*pa.items(), *((c, pb[c]) for c in CUPS)])).encode()).hexdigest())


def bvh(v, f):
    m = fcl.BVHModel()
    m.beginModel(len(v), len(f))
    m.addSubModel(np.asarray(v, float), np.asarray(f))
    m.endModel()
    return m


def gap(a, b) -> float:
    """Distance between two placed objects, 0 when they touch."""
    return max(0., float(fcl.distance(a, b, fcl.DistanceRequest(), fcl.DistanceResult())))


class Hand:
    """Rigid bodies grouped by link and kind, wires as centrelines."""

    def __init__(self, core, plate, work=None):
        core, plate = Path(core), Path(plate)
        self.inputs = sources(core, plate, work)
        rows = [(core, p) for p in _manifest(core)['parts']]
        rows += [(plate, p) for p in _manifest(plate)['parts'] if p['name'] in CUPS]
        groups, self.count = {}, len(rows)
        for root, p in rows:
            T = np.array(p['world_from_stl'], float)
            tris = G._stl(root / p['stl'], p['stl_sha256'])
            if p['meta'].get('role') == 'loom':
                continue
            key = p['link'], *G._cluster(p['name'], p['meta'], p['group'])
            groups.setdefault(key, []).append((p['name'], tris @ T[:3, :3].T + T[:3, 3]))
        self.bodies = {}
        for (link, kind, joint), parts in groups.items():
            tris = np.concatenate([t for _, t in parts])
            v = tris.reshape(-1, 3)
            self.bodies[link, kind, joint] = dict(
                names=[n for n, _ in parts], owner=np.repeat(np.arange(len(parts)), [len(t) for _, t in parts]),
                points=v, model=bvh(v, np.arange(len(v)).reshape(-1, 3)))
        self.chain = {'palm': ()}
        for j in P.joints():
            self.chain[j.name] = (*self.chain[j.parent], j.name)

    def place(self, key, D):
        T = D[key[0]]
        return fcl.CollisionObject(self.bodies[key]['model'], fcl.Transform(T[:3, :3], T[:3, 3]))

    def nearest(self, obj, key, D):
        """Gap to one body and the name of the part that sets it."""
        r = fcl.DistanceResult()
        d = max(0., float(fcl.distance(obj, self.place(key, D), fcl.DistanceRequest(), r)))
        return d, self.bodies[key]['names'][self.bodies[key]['owner'][r.b2]]


def frame(name, q=None):
    """Drive frame of a crossing's first motor in the world."""
    return P.drive_frame(name, q or 'neutral')


def loom_of(name) -> str:
    return 'loom_' + routes.following(name)[1].name


def nodes_at(name, angle, table=None):
    """Solved wire points at an angle. `table` holds a build-error case, else the production wires."""
    if table is None:
        return shapes.crossing(name, angle)
    q, x = table
    i = int(np.clip(np.searchsorted(q, angle) - 1, 0, len(q) - 2))
    w = (angle - q[i]) / (q[i + 1] - q[i])
    return (1 - w) * routes.carry(x[i], name, q[i], angle) + w * routes.carry(x[i + 1], name, q[i + 1], angle)


def local(name, angle, tails=False, table=None):
    """Four moving CAD centrelines in drive coordinates, optionally clipped to free spans."""
    w = shapes._tails(nodes_at(name, angle, table))
    paths = [G._moving_curve(line, tails=tails, sag=.0005) for line in w]
    # Keep every G1 chord endpoint. The distance BVH needs an equal number of
    # points per wire, so subdivide the longest chords without cutting corners.
    sizes = [np.linalg.norm(np.diff(p, axis=0), axis=1) for p in paths]
    counts = [np.maximum(1, np.ceil(s / .4).astype(int)) for s in sizes]
    n = max(120, *(sum(c) for c in counts))
    return np.stack([_subdivide(p, s, c, n) for p, s, c in zip(paths, sizes, counts)])


def _subdivide(w, lengths, count, n):
    for _ in range(n - count.sum()):
        count[np.argmax(lengths / count)] += 1
    i = np.repeat(np.arange(len(count)), count)
    f = (np.arange(n) - (np.cumsum(count) - count)[i]) / count[i]
    return np.vstack((w[i] + f[:, None] * (w[i+1] - w[i]), w[-1]))


def behind(x) -> np.ndarray:
    """How far each jacket reaches past the 10.85 design plane of the first motor. Positive is past it."""
    return routes.OUTER_X - (x[..., 0] - R)


def angles(name, step=2.5):
    lo, hi = P._BY_NAME[name].limits
    return np.unique(np.r_[np.linspace(lo, hi, int(np.ceil((hi - lo) / step)) + 1), 0.])


def allowed(q) -> bool:
    """Poses the working hand may be asked for: the broad screen and the cup curl rule. Full joint travel."""
    return not P.motion_warnings(q) and not G.plate_warnings(q)
