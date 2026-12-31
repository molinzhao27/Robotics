"""Full joint paths of the Slim thumb, not only endpoints.

FCL on 0.02 mm meshes finds the closest sample of a dense grid, then OCC
measures the exact solids there. Motors and wire tails ride on the link that
carries them. Fingers are slim.fingers, the palm is the contract's plain box. Run as a script to print the tables in docs/thumb.md,
`python slim/tests/test_thumb_motion.py [hinges|chains|poses|palm|safe|floor]`.
"""
from __future__ import annotations

from functools import lru_cache
from itertools import product

import cadquery as cq
import numpy as np
import pytest

from handcad.core import place
from slim import drives, thumb
from slim.architecture import reference, stack
from slim.profile import JOINTS, POSES, delta, drive_frame, joints, pose

fcl = pytest.importorskip('fcl')
CHAIN = ('palm', *(n for n in JOINTS if n.startswith('thumb_')))
LIMITS = {j.name: j.limits for j in joints()}
MOVING_GAP = .40
HINGES = [(CHAIN[i], CHAIN[i + 1], 1.) for i in range(4)]
CHAINS = [*((CHAIN[i], CHAIN[i + 2], 5.) for i in range(3)),
          *((CHAIN[i], CHAIN[i + 3], 10.) for i in range(2))]
SOFT = 'thumb_ip_pad'
# CMC angle held while the thumb crosses. A closed fist needs the tip carried over it.
LIFT = {'fist': 55.}


@lru_cache(maxsize=1)
def bodies() -> dict[str, dict]:
    """Neutral world solids by link. The palm is only the base motor and seat."""
    out = {link: {} for link in CHAIN}
    for p in thumb.build():
        out[p.link][p.name] = p.shape
    stator = drives.local_shapes()['stator']
    for j in joints():
        if j.digit == 'thumb':
            out[j.parent][f'drive_{j.name}_stator'] = place(stator, drive_frame(j.name))
            out[j.parent][f'{j.name}_tail'] = place(stack.tail_keepout(), drive_frame(j.name))
    base = drive_frame('thumb_opposition')
    out['palm']['base_seat'] = place(stack.seat(), base)
    for i, s in enumerate(stack.ear_screws(), 1):
        out['palm'][f'base_ear_screw_{i}'] = place(s, base)
    return out


@lru_cache(maxsize=1)
def others() -> dict[str, dict]:
    """Slim fingers (plain reference links until they exist) and the palm box."""
    try:
        from slim import fingers
        real = {p.name: (p.link, p.shape) for p in fingers.build()}
    except ImportError:
        real = {}
    out: dict[str, dict] = {}
    for name, (link, shape) in reference.assembly().items():
        # Reference motors, tails and base seats stay, its links and screws give way.
        body = name.endswith(('_link', '_screws'))
        if not name.startswith('thumb_') and not (real and body):
            out.setdefault(link, {})[name] = shape
    for name, (link, shape) in real.items():
        out.setdefault(link, {})[name] = shape
    out['palm']['palm_box'] = cq.Solid.makeBox(62., 48., 20.5, (-20., 2., -10.5))
    return out


@lru_cache(maxsize=None)
def _mesh(shape_id: int, shape) -> tuple[np.ndarray, np.ndarray]:
    v, f = shape.tessellate(.02, .15)
    return np.array([p.toTuple() for p in v]), np.array(f)


class Body:
    """Several solids on one link, merged into a single collision tree."""

    def __init__(self, solids: dict):
        self.solids, verts, faces, self.owner, n = solids, [], [], [], 0
        for name, shape in solids.items():
            v, f = _mesh(id(shape), shape)
            verts.append(v)
            faces.append(f + n)
            self.owner += [name] * len(f)
            n += len(v)
        self.model = fcl.BVHModel()
        self.model.beginModel(n, len(self.owner))
        self.model.addSubModel(np.vstack(verts), np.vstack(faces))
        self.model.endModel()
        self.object = fcl.CollisionObject(self.model)

    def move(self, T):
        self.object.setTransform(fcl.Transform(T[:3, :3], T[:3, 3]))


def between(a: Body, b: Body) -> tuple[float, tuple[str, str] | None]:
    hit = fcl.CollisionResult()
    if fcl.collide(a.object, b.object, fcl.CollisionRequest(num_max_contacts=1,
                                                         enable_contact=True), hit):
        c = hit.contacts[0]
        return -1., (a.owner[c.b1], b.owner[c.b2])
    r = fcl.DistanceResult()
    d = fcl.distance(a.object, b.object, fcl.DistanceRequest(), r)
    return d, (a.owner[r.b1], b.owner[r.b2])


@lru_cache(maxsize=None)
def _split(link: str, child: str | None, own: bool):
    """Drop or isolate the coaxial motor and root pair of one hinge."""
    motor, root = f'drive_{child}_stator', (f'{child}_yoke', f'{child}_blade')
    a, b = bodies()[link], bodies()[child]
    if own:
        return [(Body({motor: a[motor]}), Body({n: s for n, s in b.items() if n in root}))]
    rest = {n: s for n, s in a.items() if n != motor}
    return [(Body(rest), Body(b)),
            (Body({motor: a[motor]}), Body({n: s for n, s in b.items() if n not in root}))]


def scan(a: str, b: str, step: float, *, own=False):
    """Every angle combination of the joints between two links."""
    move = CHAIN[CHAIN.index(a) + 1:CHAIN.index(b) + 1]
    pairs = (_split(a, b, own) if len(move) == 1 else [(Body(bodies()[a]), Body(bodies()[b]))])
    grids = [np.unique(np.append(np.arange(LIMITS[j][0], LIMITS[j][1], step), LIMITS[j][1]))
             for j in move]
    best = (np.inf, None, None)
    for q in product(*grids):
        p = dict(zip(move, map(float, q)))
        D = delta(p)
        for x, y in pairs:
            x.move(D[a])
            y.move(D[b])
            d, names = between(x, y)
            if d < best[0]:
                best = d, names, p
    return best


def exact(a: str, b: str, pair, at) -> float:
    D = delta(at)
    return place(bodies()[a][pair[0]], D[a]).distance(place(bodies()[b][pair[1]], D[b]))


@lru_cache(maxsize=1)
def _hand():
    """Hard thumb, soft pad and everything they could meet."""
    hard = {link: Body({n: s for n, s in bodies()[link].items() if n != SOFT}) for link in CHAIN[1:]}
    pad = {'thumb_ip': Body({SOFT: bodies()['thumb_ip'][SOFT]})}
    return hard, pad, {link: Body(s) for link, s in others().items()}


def to_hand(q, *, soft=False, only_palm=False):
    hard, pad, rest = _hand()
    D, best = delta(q), (np.inf, None)
    for la, a in (pad if soft else hard).items():
        a.move(D[la])
        for lb, b in rest.items():
            if only_palm and lb != 'palm':
                continue
            b.move(D[lb])
            best = min(best, between(a, b), key=lambda r: r[0])
    return best


def path(name: str, steps: int = 41):
    """Straight joint path from neutral. The worst sample and where it is."""
    end = pose(name)
    return min(((*to_hand({k: v * t for k, v in end.items()}), float(t))
                for t in np.linspace(0, 1, steps)), key=lambda r: r[0])


def safe_path(name: str, steps: int = 25):
    """Fingers first, then thumb: lift CMC, oppose, bend, and settle CMC last."""
    end = pose(name)
    opp, cmc, mcp, ip = CHAIN[1:]
    q = {k: 0. for k in end}
    legs = [{k: v for k, v in end.items() if not k.startswith('thumb_')},
            {cmc: max(LIFT.get(name, 12.), end[cmc])}, {opp: end[opp]}, {mcp: end[mcp], ip: end[ip]},
            {cmc: end[cmc]}]
    best = (np.inf, None, None)
    for i, leg in enumerate(legs):
        start = dict(q)
        for t in np.linspace(0, 1, steps):
            q.update({k: (1 - t) * start[k] + t * v for k, v in leg.items()})
            best = min(best, (*to_hand(q), (i, float(t))), key=lambda r: r[0])
    return best


def cmc_floor(opposition: float) -> float:
    """Lowest CMC angle that clears the palm side for any MCP and IP angle."""
    for c in np.arange(20., LIMITS['thumb_cmc'][0] - 1, -2.5):
        for m, i in product((0., 25., 50., 75.), (0., 40., 80.)):
            q = dict(zip(CHAIN[1:], (opposition, float(c), m, i)))
            if to_hand(q, only_palm=True)[0] < MOVING_GAP:
                return float(c) + 2.5
    return LIMITS['thumb_cmc'][0]


@pytest.mark.parametrize('a, b, step', [*HINGES, *CHAINS])
def test_whole_range_is_clear(a, b, step):
    gap, pair, where = scan(a, b, step)
    assert gap > 0, (pair, where)
    assert exact(a, b, pair, where) >= MOVING_GAP - .02, (gap, pair, where)


@pytest.mark.parametrize('i', range(4))
def test_root_clears_its_own_motor(i):
    """0.41 at the shared Ø13.14 land, 0.40 where the base yoke passes the ears."""
    gap, pair, where = scan(CHAIN[i], CHAIN[i + 1], 5., own=True)
    assert gap > 0, (pair, where)
    assert exact(CHAIN[i], CHAIN[i + 1], pair, where) >= .40 - 1e-6


@pytest.mark.parametrize('name', [n for n in POSES if n not in ('neutral', 'pinch')])
def test_hard_thumb_clears_reference_hand_at_named_poses(name):
    gap, pair = to_hand(pose(name))
    assert gap >= .30, pair


@pytest.mark.parametrize('name', ['fist', 'pinch_index', 'pinch_middle', 'pinch_ring', 'pinch_little'])
def test_ordered_path_from_neutral_is_clear(name):
    gap, pair, where = safe_path(name)
    assert gap >= .30, (pair, where)


def main(what):
    if 'safe' in what:
        for name in POSES:
            print('safe path', name, *safe_path(name), sep=' | ', flush=True)
    if 'floor' in what:
        for o in np.arange(-20., 86., 5.):
            print('cmc floor', o, cmc_floor(float(o)), sep=' | ', flush=True)
    if 'hinges' in what:
        for a, b, step in HINGES:
            for own in (False, True):
                gap, names, at = scan(a, b, step, own=own)
                print('hinge', a, b, 'own' if own else 'all', f'{gap:.3f}', names, at, sep=' | ', flush=True)
    if 'chains' in what:
        for a, b, step in CHAINS:
            gap, names, at = scan(a, b, step)
            print('chain', a, b, step, f'{gap:.3f}', names, at, sep=' | ', flush=True)
    if 'poses' in what:
        for name in POSES:
            h, s, p = to_hand(pose(name)), to_hand(pose(name), soft=True), path(name)
            print('pose', name, f'hard {h[0]:.2f}', h[1], f'pad {s[0]:.2f}', s[1],
                  f'path {p[0]:.2f}', p[1], f't={p[2]:.3f}', sep=' | ', flush=True)
    if 'palm' in what:
        rows = []
        for q in product(*(np.unique(np.append(np.arange(*LIMITS[j], s), LIMITS[j][1]))
                           for j, s in zip(CHAIN[1:], (10., 10., 15., 20.)))):
            at = dict(zip(CHAIN[1:], map(float, q)))
            rows.append((*to_hand(at, only_palm=True), q))
        bad = [r for r in rows if r[0] < MOVING_GAP]
        print('palm grid', len(rows), 'blocked', len(bad), sep=' | ')
        for o in sorted({r[2][0] for r in bad}):
            hit = [r for r in bad if r[2][0] == o]
            print('  opposition', o, 'count', len(hit), 'least cmc', min(r[2][1] for r in hit),
                  'least mcp at that', min(r[2][2] for r in hit), {r[1] for r in hit if r[1]}.__len__(), flush=True)
        print('  pairs', sorted({(a.rsplit('_', 1)[0], b) for _, (a, b), _ in bad})[:20])


if __name__ == '__main__':
    import sys
    main(sys.argv[1:] or ('hinges', 'chains', 'poses', 'palm'))
