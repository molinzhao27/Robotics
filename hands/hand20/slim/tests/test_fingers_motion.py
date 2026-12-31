"""Moving clearances between real finger, motor and seat solids, as fine meshes.

Needs manifold3d. Triangles deviate by up to 0.02, so gaps carry about 0.04.
The exact 0.40 running gap is checked on the B-reps in test_fingers.py.
"""
from itertools import combinations, product

import numpy as np
import pytest

from handcad.core import place
from slim import drives, fingers, profile
from slim.architecture import stack
from slim.profile import CONFIG, FINGERS, delta, drive_frame, finger_gaps, frames, joints, pose

m3 = pytest.importorskip('manifold3d')
BY = {j.name: j for j in joints()}
MIN_GAP, CURL_GAP = CONFIG['spread_plan']['min_gap'], CONFIG['spread_plan']['curl_gap']
REST = {'rest': ((1.4, 18, 29, 12), (1.4, 22, 31, 14), (1.4, 23, 32, 13), (1.4, 21, 35, 18)),
        'pinch': ((0, 28, 56, 55), (0, 23, 29, 12), (1, 30, 40, 16), (3, 36, 45, 23)),
        'fist': ((0, 59, 94, 61), (0, 72, 96, 62), (0, 76, 90, 55), (0, 72, 85, 50)),
        'spread': ((-5.82, 0, 0, 0), (.37, 0, 0, 0), (5.52, 0, 0, 0), (10.43, 0, 0, 0)),
        'personal': ((0, 0, 0, 0),) * 4,
        'photo_fan': ((-8, 0, 0, 0), (-2, 0, 0, 0), (2.2, 0, 0, 0), (6.9, 0, 0, 0))}


def command(rows):
    return {f'{d}_{s}': v for d, row in zip(FINGERS, rows)
            for s, v in zip(('spread', 'mcp', 'pip', 'dip'), row)}


def mesh(shape):
    v, t = shape.tessellate(.02, .2)
    v, t = np.array([p.toTuple() for p in v]), np.array(t)
    for grid in (1e-6, 1e-5, 1e-4, 1e-3):
        # Weld seams that OCCT tessellates once for each adjoining face.
        _, first, back = np.unique(np.round(v / grid).astype(np.int64), axis=0,
                                   return_index=True, return_inverse=True)
        w = back.ravel()[t]
        w = w[(w[:, 0] != w[:, 1]) & (w[:, 1] != w[:, 2]) & (w[:, 0] != w[:, 2])]
        try:
            solid = m3.Manifold(m3.Mesh64(v[first], w.astype(np.uint64)))
        except Exception:
            continue
        if abs(solid.volume() / shape.Volume() - 1.) < .02:
            return solid
    raise ValueError('Shape did not give a closed mesh')


@pytest.fixture(scope='module')
def bodies():
    out = []
    for p in fingers.build() + drives.build():
        digit = p.name.removeprefix('drive_').split('_')[0]
        if digit in FINGERS and 'contacts' not in p.name:
            out.append((p.name, digit, p.link, mesh(p.shape)))
    for d in FINGERS:
        for s in ('spread', 'mcp', 'pip', 'dip'):
            j = f'{d}_{s}'
            out.append((f'{j}_tail', d, BY[j].parent, mesh(place(stack.tail_keepout(), drive_frame(j)))))
        j = f'{d}_spread'
        out.append((f'{j}_seat', d, 'palm', mesh(place(stack.seat(), drive_frame(j)))))
    return out


def scan(rows, q, near=.6, moving=True, across=None):
    D = delta(q)
    T = [m.transform(D[link][:3]) for _, _, link, m in rows]
    B = np.array([t.bounding_box() for t in T])
    out = []
    for i, k in combinations(range(len(rows)), 2):
        a, b = rows[i], rows[k]
        if (moving and a[2] == b[2]) or (across is not None and (a[1] != b[1]) != across):
            continue
        if (B[i, :3] > B[k, 3:] + near).any() or (B[k, :3] > B[i, 3:] + near).any():
            continue
        gap = T[i].min_gap(T[k], near)
        if gap < near:
            out.append((gap, (T[i] ^ T[k]).volume() if gap < 1e-4 else 0., a[0], b[0]))
    return sorted(out)


def rotor_contact(row):
    """A rotor turns inside its own stator, 0.05 apart by the vendor drawing."""
    a, b = sorted(row[2:])
    return a.endswith('_rotor') and b == a.replace('_rotor', '_stator') or (
        b.endswith('_rotor') and a == b.replace('_rotor', '_stator'))


def test_neutral_solids_only_touch(bodies):
    bad = [r for r in scan(bodies, 'neutral', .001, moving=False) if r[1] > .05]
    assert not bad, bad


@pytest.mark.parametrize('digit', FINGERS)
def test_own_range(bodies, digit):
    rows = [b for b in bodies if b[1] == digit]
    poses = [{f'{digit}_{s}': float(a)} for s, n in (('spread', 3), ('mcp', 6), ('pip', 12), ('dip', 9))
             for a in np.linspace(*BY[f'{digit}_{s}'].limits, n)]
    poses += [{f'{digit}_mcp': m, f'{digit}_pip': p, f'{digit}_dip': t}
              for m, p, t in ((95, 110, 80), (80, 110, 80), (50, 110, 80), (-5, 110, 80), (95, 60, 80))]
    seen = [r for q in poses for r in scan(rows, fingers.feasible(q)) if not rotor_contact(r)]
    print(digit, seen and min(seen))
    assert not seen or min(seen)[0] > .35, min(seen)


@pytest.mark.parametrize('name', REST)
def test_named_poses_between_fingers(bodies, name):
    q = fingers.feasible(command(REST[name]))
    seen = scan(bodies, q, 1.5, across=True)
    print(name, seen[:1])
    assert not seen or seen[0][0] >= min(finger_gaps(q).values()) - .05


@pytest.mark.parametrize('seed', range(4))
def test_random_commands_obey_the_bound(bodies, seed):
    rng = np.random.default_rng(seed)
    low = 9.
    for _ in range(6):
        q = fingers.feasible({j.name: rng.uniform(*j.limits) for j in joints() if j.digit in FINGERS})
        pose(q, check_limits=True)
        seen = [r for r in scan(bodies, q, .8) if not rotor_contact(r)]
        low = min(low, seen[0][0] if seen else 9.)
        between = scan(bodies, q, .8, across=True)
        assert not between or between[0][0] >= min(finger_gaps(q).values()) - .04
        assert not [r for r in seen if r[1] > .02], seen[0]
    print(seed, low)
    assert low > .35


def test_feasible_leaves_good_poses_alone():
    for name in ('rest', 'pinch', 'fist', 'spread', 'photo_fan'):
        q = pose(command(REST[name]))
        assert fingers.feasible(q) == pytest.approx(q), name
    little = fingers.feasible({'little_mcp': 95, 'little_pip': 110, 'little_dip': 80})
    assert little['little_pip'] < 95
    # Straight-back tips are only 14 wide, so this hook clears at zero spread.
    hook = pose(command([(0, 95, 55, 40)] * 4))
    assert fingers.feasible(hook) == pytest.approx(hook)


def test_one_motion_rule():
    """`fingers` forwards to the profile and holds no limits of its own."""
    rng = np.random.default_rng(9)
    for _ in range(20):
        q = {j.name: rng.uniform(*j.limits) for j in joints() if j.digit in FINGERS}
        assert fingers.feasible(q) == profile.feasible_pose(q)
        assert not profile.motion_warnings(fingers.feasible(q))
    for name in profile.POSES:
        assert fingers.feasible(name) == pose(name), name


def test_bounding_discs_hold_the_solids():
    """Every point beyond the PIP axis is inside the discs of `curl_gaps`."""
    seat = CONFIG['interface']['seat_radius']
    for digit in FINGERS:
        _, pip, dip, end = profile._side_view(digit, pose())
        centres = np.array([pip, (pip + dip) / 2, dip, *(dip + t * (end - dip) for t in (.55, .8, 1.))])
        radii = np.array([seat, profile._BONE_R, seat] + [profile._TIP_R] * 3)
        for p in fingers.build():
            if p.process == 'buy' or p.link not in (f'{digit}_pip', f'{digit}_dip'):
                continue
            v, _ = place(p.shape, np.linalg.inv(frames()[f'{digit}_spread'])).tessellate(.02, .3)
            v = np.array([x.toTuple() for x in v])
            out = (np.hypot(*(v[:, None, 1:] - centres[None]).transpose(2, 0, 1)) - radii).min(axis=1)
            assert out.max() < .002, (p.name, out.max(), v[out.argmax()])


@pytest.mark.parametrize('digit', FINGERS)
def test_plan_outline_holds_everything_but_the_spread_seat(bodies, digit):
    """Adds yoke, motors, seats and wire tails to the architecture check.

    The palm-side spread seat sticks out by 0.84. See the seat test below.
    """
    t = np.radians(np.arange(-60., 60.1, 2.))
    fan = np.column_stack((np.cos(t), -np.sin(t))).T
    rows = [(n, link, np.asarray(m.to_mesh64().vert_properties)[:, :3])
            for n, d, link, m in bodies if d == digit]
    assert any(n.endswith('_yoke') for n, *_ in rows) and any(n.endswith('_mcp_tail') for n, *_ in rows)
    for s, m, p, d in product((-3., 1.), (-5, 45, 95), (0, 55, 110), (0, 40, 80)):
        q = dict(zip((f'{digit}_{k}' for k in ('spread', 'mcp', 'pip', 'dip')), (s, m, p, d)))
        D, hull = delta(q), profile._outline(digit, q) @ fan
        for name, link, v in rows:
            w = (v @ D[link][:2, :3].T + D[link][:2, 3]) @ fan
            out = max((w.max(0) - hull.max(0)).max(), (hull.min(0) - w.min(0)).max())
            assert out < (.85 if name.endswith('_spread_seat') else .01), (name, out, q)


@pytest.mark.parametrize('seed', range(4))
def test_solids_at_the_neighbour_limit(bodies, seed):
    """Spreads pushed until the rule reads exactly 0.50, finer than its own steps."""
    rng, found, low = np.random.default_rng(40 + seed), 0, 9.
    while found < 6:
        raw = {j.name: float(rng.choice([*j.limits, rng.uniform(*j.limits)]))
               for j in joints() if j.digit in FINGERS}
        q, a, b = fingers.feasible(raw), 0., 1.
        for _ in range(16):
            m = (a + b) / 2
            trial = q | {k: v * m for k, v in raw.items() if k.endswith('_spread')}
            a, b = (m, b) if min(finger_gaps(trial).values()) >= MIN_GAP else (a, m)
        if a > .99:
            continue
        found += 1
        q |= {k: v * a for k, v in raw.items() if k.endswith('_spread')}
        assert min(finger_gaps(q).values()) == pytest.approx(MIN_GAP, abs=.01)
        seen = scan(bodies, q, 1.5, across=True)
        low = min(low, seen[0][0] if seen else 9.)
    print(seed, low)
    assert low >= MIN_GAP - .04


def test_neighbours_stay_far_from_a_spread_seat(bodies):
    """The plan outline of the little finger crosses the ring seat here, but at another height."""
    for ring, little in (((-7, 66.9, 86.3, 52.5), (-3, 91.2, 66.9, 73.7)),
                         ((-7, -5, 110, 16.7), (-3, 85.3, 70.8, 53.7)),
                         ((-6.6, 71, 66.9, 79.2), (-3, 95, 102.5, 0))):
        q = command([(-13, 80, 80, 60), (-7, 90, 90, 60), ring, little])
        assert not profile.motion_warnings(q)
        seen = [r for r in scan(bodies, q, 3., across=True) if '_spread_seat' in r[2] + r[3]]
        assert not seen or seen[0][0] > 2., seen[0]


def test_little_end_of_travel(bodies):
    """Real solids against the palm-side drive, its seat and tail, from the bound."""
    rows = [b for b in bodies if b[1] == 'little']
    for m in (60, 65, 70, 75, 80, 85, 90, 95):
        for p, t in ((110, 80), (110, 0), (110, 40), (87, 80)):
            q = fingers.feasible({'little_mcp': m, 'little_pip': p, 'little_dip': t})
            seen = [r for r in scan(rows, q, .8) if 'spread' in r[2] + r[3]
                    and ('pip_' in r[2] + r[3] or 'dip_' in r[2] + r[3])]
            assert not seen or seen[0][0] >= CURL_GAP - .02, (m, p, t, seen[0])


def test_hook_grip_at_zero_spread(bodies):
    seen = scan(bodies, command([(0, 95, 55, 40)] * 4), 1.5, across=True)
    assert seen[0][0] >= .55, seen[0]


def _layer_midpoints(lo: float, hi: float, layer: float) -> list[float]:
    """Full-layer midpoints in [lo + layer/2, hi - layer/2] with stable float count.

    - Exact N * layer spans include the Nth layer center (hi - layer/2).
    - Non-divisible spans append hi - layer/2 as an explicit final full-depth
      witness so no top-layer wall is skipped while excluding vanishing <layer/2
      dome-apex tangent caps.
    """
    span = float(hi) - float(lo)
    if span <= layer:
        return [0.5 * (float(lo) + float(hi))]
    n_full = int(np.floor(span / layer + 1e-9))
    zs = [float(lo) + (k + 0.5) * layer for k in range(n_full)]
    top_witness = float(hi) - 0.5 * layer
    if top_witness - zs[-1] > 1e-6:
        zs.append(top_witness)
    return zs


def _thin_wall_worst(solid, layer: float = .2):
    """Worst single lost sliver (area mm^2, z_rel mm) across full-layer midpoints."""
    lo, hi = solid.bounding_box()[2], solid.bounding_box()[5]
    worst = (0., 0.)
    for z in _layer_midpoints(lo, hi, layer):
        section = solid.slice(float(z))
        wide = section.offset(-.205, m3.JoinType.Round).offset(.215, m3.JoinType.Round)
        # One lost sliver counts, not the sum. A dropped wall is one long piece.
        for piece in (section - wide).offset(-.02, m3.JoinType.Miter).decompose():
            worst = max(worst, (piece.area(), round(float(z - lo), 2)))
    return worst


def _thin_wall_worst_trimesh(shape, layer: float = .2):
    """Same 0.42 bead check via trimesh/shapely for shapes with seam edges."""
    import trimesh
    from shapely.geometry import Polygon

    v, f = shape.tessellate(.02, .2)
    tm = trimesh.Trimesh([q.toTuple() for q in v], f, process=True)
    lo, hi = float(tm.bounds[0, 2]), float(tm.bounds[1, 2])
    worst = (0., 0.)
    for z in _layer_midpoints(lo, hi, layer):
        sec = tm.section(plane_origin=[0., 0., float(z)], plane_normal=[0., 0., 1.])
        if sec is None:
            continue
        polys = [Polygon(c[:, :2]).buffer(0) for c in sec.discrete if len(c) >= 3]
        section = Polygon()
        for g in sorted((p for p in polys if not p.is_empty and p.area > 1e-4),
                        key=lambda p: p.area, reverse=True):
            section = section.symmetric_difference(g)
        section = section.buffer(0)
        if section.is_empty:
            continue
        wide = section.buffer(-.205, quad_segs=16).buffer(.215, quad_segs=16)
        diff = section.difference(wide).buffer(-.02, join_style=2)
        for piece in getattr(diff, 'geoms', [diff]):
            if not piece.is_empty:
                worst = max(worst, (float(piece.area), round(float(z - lo), 2)))
    return worst


@pytest.mark.parametrize('layer', (0.20, 0.16))
def test_layer_midpoints_boundary_cases(layer):
    """Exact N*layer, partial remainder, and +/-1e-12 float drift all include hi - layer/2."""
    # Exact multiple: N full layers, last center == hi - layer/2 (no duplicate, not dropped).
    lo = 12.3
    hi_exact = lo + 10 * layer
    zs_exact = _layer_midpoints(lo, hi_exact, layer)
    assert len(zs_exact) == 10
    assert zs_exact[0] == pytest.approx(lo + layer / 2, abs=1e-12)
    assert zs_exact[-1] == pytest.approx(hi_exact - layer / 2, abs=1e-12)

    # Marginal float drift around exact multiple (+/- 1e-12).
    for eps in (-1e-12, 1e-12):
        zs_eps = _layer_midpoints(lo, hi_exact + eps, layer)
        assert len(zs_eps) == 10
        assert zs_eps[-1] == pytest.approx(hi_exact - layer / 2, abs=1e-9)

    # Partial remainder (like index_dip_tip 10.310 mm): includes explicit hi - layer/2 witness.
    hi_part = lo + 10.310
    zs_part = _layer_midpoints(lo, hi_part, layer)
    assert zs_part[-1] == pytest.approx(hi_part - layer / 2, abs=1e-12)
    assert zs_part[-1] > zs_part[-2]
    assert all(lo + layer / 2 - 1e-12 <= z <= hi_part - layer / 2 + 1e-12 for z in zs_part)


@pytest.mark.parametrize('kind', ('cheek', 'tip'))
def test_prints_have_no_wall_under_one_bead(kind):
    """0.42 bead at 0.20 mm regression and 0.16 mm Kobra X target layers."""
    from slim import thumb

    thin = []
    parts = [p for p in fingers.build() if p.name.endswith(f'_{kind}')]
    if kind == 'tip':
        parts += [p for p in thumb.build() if p.name == 'thumb_ip_tip']
    for p in parts:
        shape = place(p.shape, np.linalg.inv(drive_frame(p.meta['joint'])))
        # Local -X or +Y becomes up.
        turn = ((0, 1, 0), 90) if kind == 'cheek' else ((1, 0, 0), 90)
        rotated = shape.rotate((0, 0, 0), *turn)
        try:
            solid = mesh(rotated)
        except ValueError:
            solid = None
        for layer in (0.20, 0.16):
            worst = _thin_wall_worst(solid, layer) if solid is not None else _thin_wall_worst_trimesh(rotated, layer)
            print(p.name, f'L{layer:.2f}', 'worst', worst)
            if worst[0] >= .1:
                thin.append((p.name, layer, worst))
    assert not thin


@pytest.mark.parametrize('layer', (0.20, 0.16))
def test_thin_wall_detector_catches_real_sub_bead_walls(layer):
    """Matched negative controls: full-layer midpoints + top witness catch real <0.42 mm walls."""
    import cadquery as cq

    idx = next(p for p in fingers.build() if p.name == 'index_dip_tip')
    rotated = place(idx.shape, np.linalg.inv(drive_frame(idx.meta['joint']))).rotate((0, 0, 0), (1, 0, 0), 90)
    b = rotated.BoundingBox()

    # Positive control: intact index_dip_tip clears all full-layer midpoints & final witness.
    assert _thin_wall_worst(mesh(rotated), layer)[0] < .1

    # Negative control 1: real 0.30 mm mid-height wall carved into the side of index_dip_tip.
    cut_mid = cq.Solid.makeBox(2.5, 4.0, 2.0, (b.xmax - 2.8, -2.0, b.zmin + 3.0))
    bad_mid = rotated.cut(cut_mid)
    assert _thin_wall_worst(mesh(bad_mid), layer)[0] >= .1

    # Negative control 2: real 0.30 mm x 4.0 mm x 0.60 mm fin on the top crown.
    top_fin = cq.Solid.makeBox(4.0, 0.30, 0.60, (-2.0, -2.81, b.zmax - 0.15))
    bad_top = rotated.fuse(top_fin)
    assert _thin_wall_worst(mesh(bad_top), layer)[0] >= .1
