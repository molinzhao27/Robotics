"""Option C proximal base shift (-3.50/-3.50/-3.75/-4.00 mm) palm BRep checks.

Injects Option C finger MCP Y shifts in memory only (without modifying
profile.json) so palm CAD integrity, guard screw relocation (30.0, 27.5),
wire-window pullback (SLOT_Y=39.25), little-finger -4.0 mm clearance, and
0.42 mm printability are verified independently of profile integration.
"""
from __future__ import annotations

import copy
from contextlib import contextmanager
from itertools import combinations

import cadquery as cq
import numpy as np
import pytest

from handcad.core import place
from slim import drives as dmod
from slim import palm
from slim import profile as sp
from slim.architecture import stack

OPTION_C_DY = {
    'index': -3.50,
    'middle': -3.50,
    'ring': -3.75,
    'little': -4.00,
}

# Baseline MCP Y values from slim/architecture/profile.json (thumb fixed).
BASELINE_MCP_Y = {
    'index': 92.55,
    'middle': 94.76,
    'ring': 90.24,
    'little': 79.40,
}


def _overlap(a: cq.Shape, b: cq.Shape) -> float:
    A, B = a.BoundingBox(), b.BoundingBox()
    if any(getattr(A, k + 'max') <= getattr(B, k + 'min')
           or getattr(B, k + 'max') <= getattr(A, k + 'min') for k in 'xyz'):
        return 0.0
    return sum(s.Volume() for s in a.intersect(b).Solids())


def _box(cx: float, cy: float, z0: float, w: float, h: float, d: float) -> cq.Shape:
    return cq.Workplane().box(w, h, d, centered=(True, True, False)).translate((cx, cy, z0)).val()


@contextmanager
def _option_c_profile():
    """Temporarily inject Option C proximal finger MCP Y shifts in memory."""
    orig_cfg = copy.deepcopy(sp.CONFIG)
    orig_by_name = dict(sp._BY_NAME)
    try:
        cfg = copy.deepcopy(orig_cfg)
        for finger, dy in OPTION_C_DY.items():
            cfg['digits'][finger]['mcp'][1] = round(BASELINE_MCP_Y[finger] + dy, 2)
        sp.CONFIG.clear()
        sp.CONFIG.update(cfg)
        sp._BY_NAME.clear()
        sp._BY_NAME.update({j.name: j for d in sp.DIGITS for j in sp._chain(d)})
        yield
    finally:
        sp.CONFIG.clear()
        sp.CONFIG.update(orig_cfg)
        sp._BY_NAME.clear()
        sp._BY_NAME.update(orig_by_name)


@pytest.fixture(scope='module')
def optc():
    with _option_c_profile():
        parts = {p.name: p for p in palm.build()}
        s_loc = dmod.local_shapes()
        drives = {j: [place(s_loc[k], sp.drive_frame(j)) for k in ('stator', 'rotor')]
                  for j in palm.BASES}
        tails = {j: place(stack.tail_keepout(), sp.drive_frame(j)) for j in palm.BASES}
        fixings = palm.fixings()
        gxy = palm.guard_xy()
        sy = palm.slot_y()
        dy = palm._finger_dy()
        mod_tools = {j: palm._module_tools(j) for j in palm.BASES}
        frames = {j: sp.drive_frame(j).copy() for j in palm.BASES}
        yield {
            'parts': parts,
            'drives': drives,
            'tails': tails,
            'fixings': fixings,
            'guard_xy': gxy,
            'slot_y': sy,
            'finger_dy': dy,
            'mod_tools': mod_tools,
            'frames': frames,
        }


def test_option_c_datums_and_solids(optc):
    assert optc['finger_dy'] == {
        'index_spread': -3.5,
        'middle_spread': -3.5,
        'ring_spread': -3.75,
        'little_spread': -4.0,
    }
    assert optc['guard_xy'] == ((-22.0, 3.2), (23.0, 3.2), (-21.0, 44.0), (30.0, 27.5))
    assert optc['slot_y'] == pytest.approx(39.25, abs=1e-4)
    parts = optc['parts']
    assert len(parts) == 75
    assert all(p.shape.isValid() and len(p.shape.Solids()) == 1 for p in parts.values())


def test_option_c_zero_fixed_overlaps_and_106_contacts(optc):
    parts = optc['parts']
    solids = {n: q.shape for n, q in parts.items()}
    solids['cuff'] = palm.cuff_tongue()
    solids['board'] = _box(palm.BOARD_X, 24, palm.BOARD_Z, 46, 30, palm.BOARD_T).cut(
        *[palm._cyl(x, y, 0, 9, 1.2) for x, y in palm.BOARD_XY])
    for x in range(-16, 17, 8):
        for y in (12.5, 35.5):
            solids[f'plug{x}{y}'] = _box(x + palm.BOARD_X, y, 4.2, 7.4, 6, 3)
    for j, pair in optc['drives'].items():
        solids[f'{j}_stator'] = pair[0]
        solids[f'{j}_rotor'] = pair[1]
        solids[f'{j}_tail'] = optc['tails'][j]

    hits = {(a, b): round(_overlap(solids[a], solids[b]), 3)
            for a, b in combinations(solids, 2) if _overlap(solids[a], solids[b]) > 1e-3}
    assert not hits, hits

    expected = set()
    for f in optc['fixings']:
        ins = f'palm_{f.name}_insert'
        expected.add(frozenset(('palm_frame', ins)))
        if f.length:
            expected.add(frozenset((ins, f'palm_{f.name}_screw')))
    expected.add(frozenset(('palm_frame', 'palm_guard')))
    for i in range(1, 5):
        washer = f'palm_board_insulator_{i}'
        expected.add(frozenset((washer, 'palm_frame')))
        expected.add(frozenset((washer, f'palm_board_{i}_insert')))
        expected.add(frozenset(('palm_guard', f'palm_guard_{i}_insert')))
        expected.add(frozenset(('palm_guard', f'palm_guard_{i}_screw')))
    for j in palm.BASES:
        seat = f'palm_{j}_seat'
        expected.add(frozenset(('palm_frame', seat)))
        for i in range(1, 5):
            expected.add(frozenset((seat, f'{j}_ear_screw_{i}')))
        for i in (1, 2):
            expected.add(frozenset((seat, f'{seat}_{i}_insert')))
            expected.add(frozenset((seat, f'{seat}_{i}_screw')))
    assert len(expected) == 106

    actual = set()
    for a, b in combinations(sorted(parts), 2):
        sa, sb = parts[a].shape, parts[b].shape
        A, B = sa.BoundingBox(), sb.BoundingBox()
        if any(getattr(A, k + 'max') + .01 < getattr(B, k + 'min')
               or getattr(B, k + 'max') + .01 < getattr(A, k + 'min') for k in 'xyz'):
            continue
        if sa.distance(sb) <= 1e-4:
            assert _overlap(sa, sb) < 1e-6, (a, b)
            actual.add(frozenset((a, b)))
    assert actual == expected


def test_option_c_guard_walls_inserts_and_little_clearance(optc):
    frame = optc['parts']['palm_frame'].shape
    guard = optc['parts']['palm_guard'].shape
    top = palm.GUARD_Z + palm.GUARD_T
    for x, y in optc['guard_xy']:
        boss = palm._cyl(x, y, palm.GUARD_LAND + .1, palm.GUARD_Z - .1, 2.85).cut(
            palm._cyl(x, y, palm.GUARD_LAND, palm.GUARD_Z, 1.25))
        rim = palm._cyl(x, y, top - .15, top - .08, 2.40).cut(
            palm._cyl(x, y, top - .20, top, 1.95))
        tower = palm._cyl(x, y, palm.GUARD_LAND - 3.5, palm.GUARD_LAND - .3, 2.88).cut(
            palm._cyl(x, y, palm.GUARD_LAND - 4., palm.GUARD_LAND, 1.62))
        assert _overlap(boss, guard) > .99 * boss.Volume(), (x, y)
        assert _overlap(rim, guard) > .99 * rim.Volume(), (x, y)
        assert _overlap(tower, frame) > .99 * tower.Volume(), (x, y)

    for f in optc['fixings']:
        r, depth = (1.6, 4.) if f.kind == 'M2' else (2., 5.7)
        ring = f.locate(palm._cyl(0, 0, -depth, -.3, r + 1.2).cut(palm._cyl(0, 0, -9., 1., r)))
        assert _overlap(ring, frame) > .985 * ring.Volume(), f.name

    # Explicit little-finger (-4.0 mm) clearances to relocated guard_4 tower & board.
    g4 = palm._cyl(*optc['guard_xy'][3], palm.FLOOR[0], palm.GUARD_LAND, 2.9)
    l_seat = optc['parts']['palm_little_spread_seat'].shape
    board = _box(palm.BOARD_X, 24, palm.BOARD_Z, 46, 30, palm.BOARD_T)
    assert g4.distance(l_seat) >= 2.5
    assert min(g4.distance(t) for t in optc['mod_tools']['little_spread']) >= 2.3
    assert g4.distance(board) >= 1.0
    assert frame.distance(board) >= .499


def test_option_c_openings_and_driver_lanes(optc):
    frame = optc['parts']['palm_frame'].shape
    guard = optc['parts']['palm_guard'].shape
    seats = [q.shape for n, q in optc['parts'].items() if n.endswith('_seat')]
    motors = [s for pair in optc['drives'].values() for s in pair]

    for f in optc['fixings']:
        if not f.length:
            continue
        lane = f.locate(palm._cyl(0, 0, f.grip + 1.4, 60, 2.))
        for solid in (frame, *seats, *motors, *([guard] if f.name.startswith('guard') else [])):
            assert _overlap(lane, solid) < 1e-3, f.name

    for finger, x, y, turn in (
        ('index', -42., 39.75, 140),
        ('middle', -7., 43.0, 0),
        ('ring', 9.5, 41.25, 0),
        ('little', 26., 37.5, 97),
    ):
        plug = (cq.Workplane().box(8., 3.6, 21.).rotate((0, 0, 0), (0, 0, 1), turn)
                .translate((x, y, -1.5)).val())
        for n in ('palm_frame', *(f'palm_{j}_seat' for j in palm.BASES)):
            assert _overlap(plug, optc['parts'][n].shape) < 1e-3, (finger, n)

    for name, start, end in (
        ('index', (-31.7, 42.5), (-31.7, 56.5)),
        ('middle', (-8.7, 42.5), (-8.4, 58.5)),
        ('ring', (14.1, 42.25), (14.8, 54.25)),
    ):
        tail = float((optc['frames'][f'{name}_spread'] @ (stack.REAR, 0, 0, 1))[2])
        d = np.subtract(end, start)
        lane = (cq.Workplane('XY').box(4.4, np.hypot(*d), 1.7, centered=(True, False, False))
                .rotate((0, 0, 0), (0, 0, 1), np.degrees(np.arctan2(-d[0], d[1])))
                .translate((*start, tail - 1.7)).val())
        assert _overlap(lane, frame) < 1e-3, name

    idx_cross = _box(-17, 42.0, -10.4, 14, 1.6, 3.)
    assert _overlap(idx_cross, frame) < 1e-3


def test_option_c_printability_one_bead(optc):
    trimesh = pytest.importorskip('trimesh')
    shapely = pytest.importorskip('shapely')
    bead, first, layer = .42, .20, .16

    for pname, flip, max_hits in (('palm_frame', False, 1), ('palm_guard', True, 0)):
        v, f_idx = optc['parts'][pname].shape.tessellate(.02, .15)
        mesh = trimesh.Trimesh([p.toTuple() for p in v], f_idx)
        (_, _, low), (_, _, high) = mesh.bounds
        zs = ([high - first / 2, *np.arange(high - first - layer / 2, low, -layer)]
              if flip else np.arange(low + first + layer / 2, high, layer))
        found = []
        for z in zs:
            s = mesh.section(plane_origin=(0, 0, z), plane_normal=(0, 0, 1))
            if s is None:
                continue
            flat, _ = s.to_2D(to_2D=trimesh.transformations.translation_matrix((0, 0, -z)))
            poly = shapely.union_all(flat.polygons_full)
            thin = poly.difference(poly.buffer(-bead / 2, quad_segs=8).buffer(bead / 2 + .005, quad_segs=8))
            found += [(round(float(z), 2), round(g.area, 2))
                      for g in getattr(thin, 'geoms', [thin]) if g.area > .12]
        assert len(found) <= max_hits and all(a < .4 for _, a in found), (pname, found)


def test_option_c_thumb_brace_clears_loom_thumb_cmc_through_85_deg(optc):
    """Regression: real 3D swept loom_thumb_cmc (all 4 conductors, incl. wire 4) clears palm_frame through 85 deg.

    Uses the canonical stamp-validated `shapes.crossing('thumb_opposition', q)` and real
    3D swept `electronics.wire(..., moving=True)` solids (no phantom brace box) to verify:
      1. Relieved Y=50 brace clears all 4 swept conductors by >= 0.50 mm across -20..85 deg
         (closely sampling 74.22 deg and 78..85 deg in 1 deg steps).
      2. Negative control: old Option C brace shifted to Y=46.5 clashes (< 0 mm) at 85 deg.
    """
    from OCP.BRepExtrema import BRepExtrema_DistShapeShape
    from slim import electronics
    from slim.wiring import shapes as wshapes

    f_opp = optc['frames']['thumb_opposition']

    def swept_wires(q_deg: float):
        local = wshapes._tails(wshapes.crossing('thumb_opposition', q_deg))
        world = local @ f_opp[:3, :3].T + f_opp[:3, 3]
        return [electronics.wire(w, moving=True) for w in world]

    def min_gap_3d(shape, q_deg: float) -> tuple[float, int]:
        gaps = []
        for idx, ws in enumerate(swept_wires(q_deg)):
            if _overlap(ws, shape) > 1e-6:
                gaps.append((-1.0, idx))
            else:
                gaps.append((float(BRepExtrema_DistShapeShape(ws.wrapped, shape.wrapped).Value()), idx))
        return min(gaps, key=lambda t: t[0])

    frame = optc['parts']['palm_frame'].shape
    for q in (-20.0, 0.0, 40.0, 74.22, 78.0, 79.0, 80.0, 81.0, 82.0, 83.0, 84.0, 85.0):
        gap, widx = min_gap_3d(frame, q)
        assert gap >= 0.50, f'loom_thumb_cmc wire {widx+1} clears palm_frame by only {gap:.4f} mm at opp={q} deg'

    # Negative control: old Y=46.5 shifted brace must fail (clash) at 85 deg.
    old_brace = palm._slab(
        [(-18.6, 31.), (-15.4, 38.), (-18.5, 44.5), (-25.5, 46.5), (-37., 46.5)],
        -6.4, -2.4, 1.2,
    )
    assert min_gap_3d(old_brace, 85.0)[0] < 0.0

