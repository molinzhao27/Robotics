"""Slim palm: solids, mating datums, fixed clearance and assembly paths.

Exact OCC checks against the purchased drive shape. Motion checks are in
test_palm_motion.py so both files can run side by side.
"""
from functools import lru_cache
from itertools import combinations

import cadquery as cq
import numpy as np
import pytest

from handcad.core import place
from slim import palm
from slim.architecture import stack
from slim.profile import Part, drive_frame


@lru_cache(maxsize=1)
def parts():
    return {p.name: p for p in palm.build()}


def box(cx, cy, z0, w, h, d):
    return cq.Workplane().box(w, h, d, centered=(True, True, False)).translate((cx, cy, z0)).val()


@lru_cache(maxsize=1)
def drives():
    from slim import drives as d
    s = d.local_shapes()
    return {j: [place(s[k], drive_frame(j)) for k in ('stator', 'rotor')] for j in palm.BASES}


@lru_cache(maxsize=None)
def frame_near(joint):
    """Frame material within reach of one drive module. Same surfaces, cheaper cuts."""
    x, y = drive_frame(joint)[:2, 3]
    return parts()['palm_frame'].shape.intersect(box(x, y, -45, 50, 50, 90))


def overlap(a, b):
    A, B = a.BoundingBox(), b.BoundingBox()
    if any(getattr(A, k+'max') <= getattr(B, k+'min') or getattr(B, k+'max') <= getattr(A, k+'min')
           for k in 'xyz'):
        return 0.
    return sum(s.Volume() for s in a.intersect(b).Solids())


def test_records():
    p = parts()
    assert all(type(q) is Part and q.link == q.group == 'palm' for q in p.values())
    assert all(q.shape.isValid() and len(q.shape.Solids()) == 1 for q in p.values())
    screws = [f'{j}_ear_screw_{i}' for j in palm.BASES for i in range(1, 5)]
    assert len(screws) == 20 and set(screws) <= set(p)
    assert sum(n.endswith('_seat') for n in p) == 5


def test_ear_screws_sit_on_station():
    for joint in palm.BASES:
        inv = np.linalg.inv(drive_frame(joint))
        for i, (y, z) in enumerate(stack.EAR_YZ, 1):
            b = place(parts()[f'{joint}_ear_screw_{i}'].shape, inv).BoundingBox()
            assert np.allclose([(b.ymin+b.ymax)/2, (b.zmin+b.zmax)/2], [y, z], atol=.01)
            assert np.allclose([b.xmin, b.xmax], [stack.SEAT_BACK - .5, stack.SEAT_BACK + 4], atol=.01)


def test_envelope():
    """The slim claim itself: hard depth and width, not appearance."""
    f, g = (parts()[n].shape for n in ('palm_frame', 'palm_guard'))
    mid = f.fuse(g).intersect(box(0, 21, -40, 200, 26, 80)).BoundingBox()
    assert mid.zmax - mid.zmin <= 21.8
    b = f.BoundingBox()
    assert b.xmin >= -40.7 and b.xmax <= 46.9
    assert np.allclose([b.ymin, b.zmin, b.zmax], [-25, -15.5, 15.5], atol=.02)


def interposer():
    solids = {}
    solids['board'] = box(palm.BOARD_X, 24, palm.BOARD_Z, 46, 30, palm.BOARD_T).cut(
        *[palm._cyl(x, y, 0, 9, 1.2) for x, y in palm.BOARD_XY])
    solids |= {f'plug{x}{y}': box(x + palm.BOARD_X, y, 4.2, 7.4, 6, 3)
               for x in range(-16, 17, 8) for y in (12.5, 35.5)}
    return solids


def test_fixed_parts_do_not_overlap():
    solids = {n: q.shape for n, q in parts().items()}
    solids['cuff'] = palm.cuff_tongue()
    solids.update(interposer())
    for j, pair in drives().items():
        solids |= {f'{j}_stator': pair[0], f'{j}_rotor': pair[1],
                   f'{j}_tail': place(stack.tail_keepout(), drive_frame(j))}
    hits = {}
    for a, b in combinations(solids, 2):
        v = overlap(solids[a], solids[b])
        if v > 1e-3:
            hits[a, b] = round(v, 3)
    assert not hits, hits


def test_reviewed_contacts():
    """The 32 s0.2 review pairs plus 4 guard cones must touch without common solid."""
    pairs = []
    for i in range(1, 5):
        washer = f'palm_board_insulator_{i}'
        pairs += [(washer, 'palm_frame'), (washer, f'palm_board_{i}_insert'),
                  ('palm_guard', f'palm_guard_{i}_insert'),
                  ('palm_guard', f'palm_guard_{i}_screw')]
    for joint in palm.BASES:
        seat = f'palm_{joint}_seat'
        pairs += [(seat, f'{seat}_{i}_{kind}') for i in (1, 2) for kind in ('insert', 'screw')]
    assert len(set(pairs)) == 36
    for a, b in pairs:
        x, y = parts()[a].shape, parts()[b].shape
        assert x.distance(y) < 1e-6 and overlap(x, y) < 1e-6, (a, b)


def test_all_nominal_contacts_classified():
    """Every zero-volume contact among all 75 palm parts has an explicit mate class."""
    p = parts()
    expected = {}
    def mate(a, b, kind):
        expected[frozenset((a, b))] = kind

    for f in palm.fixings():
        ins = f'palm_{f.name}_insert'
        mate('palm_frame', ins, 'insert_pocket')
        if f.length:
            mate(ins, f'palm_{f.name}_screw', 'insert_thread')
    mate('palm_frame', 'palm_guard', 'guard_land')
    for i in range(1, 5):
        washer = f'palm_board_insulator_{i}'
        mate(washer, 'palm_frame', 'board_washer_land')
        mate(washer, f'palm_board_{i}_insert', 'board_washer_insert')
        mate('palm_guard', f'palm_guard_{i}_insert', 'guard_insert_land')
        mate('palm_guard', f'palm_guard_{i}_screw', 'guard_countersink_cone')
    for joint in palm.BASES:
        seat = f'palm_{joint}_seat'
        mate('palm_frame', seat, 'base_land')
        for i in range(1, 5):
            mate(seat, f'{joint}_ear_screw_{i}', 'ear_seat_clamp')
        for i in (1, 2):
            mate(seat, f'{seat}_{i}_insert', 'base_seat_insert')
            mate(seat, f'{seat}_{i}_screw', 'base_seat_clamp')
    assert len(expected) == 106

    actual = set()
    for a, b in combinations(sorted(p), 2):
        sa, sb = p[a].shape, p[b].shape
        A, B = sa.BoundingBox(), sb.BoundingBox()
        if any(getattr(A, k+'max') + .01 < getattr(B, k+'min')
               or getattr(B, k+'max') + .01 < getattr(A, k+'min') for k in 'xyz'):
            continue
        if sa.distance(sb) <= 1e-4:
            assert overlap(sa, sb) < 1e-6, (a, b)
            actual.add(frozenset((a, b)))
    assert actual == set(expected), (
        f'unclassified={actual - set(expected)} missing={set(expected) - actual}'
    )


def test_guard_heads_seat_below_surface():
    guard = parts()['palm_guard'].shape
    for i in range(1, 5):
        screw = parts()[f'palm_guard_{i}_screw'].shape
        assert screw.distance(guard) < 1e-6 and overlap(screw, guard) < 1e-6
        assert screw.BoundingBox().zmax == pytest.approx(palm.GUARD_Z + palm.GUARD_T - .1)


def test_guard_towers_and_countersink_rims():
    """Guard boss walls (1.70), tower walls (1.30), and top countersink rims."""
    frame, guard = parts()['palm_frame'].shape, parts()['palm_guard'].shape
    top = palm.GUARD_Z + palm.GUARD_T
    for x, y in palm.GUARD_XY:
        # 1.70 mm radial wall around the Ø2.4 bore in the guard boss.
        boss_ring = palm._cyl(x, y, palm.GUARD_LAND + .1, palm.GUARD_Z - .1, 2.85).cut(
            palm._cyl(x, y, palm.GUARD_LAND, palm.GUARD_Z, 1.25))
        assert overlap(boss_ring, guard) > .99 * boss_ring.Volume(), (x, y)
        # First printed layer (+Z down, 0.20 first layer -> z = top - 0.10, csk r = 1.90):
        # at least 0.50 mm (> one 0.42 mm bead) around every countersink rim.
        rim = palm._cyl(x, y, top - .15, top - .08, 2.40).cut(
            palm._cyl(x, y, top - .20, top, 1.95))
        assert overlap(rim, guard) > .99 * rim.Volume(), (x, y)
        # Frame tower carries 1.30 mm radial wall around the M2 insert (r = 1.60).
        tower = palm._cyl(x, y, palm.GUARD_LAND - 3.5, palm.GUARD_LAND - .3, 2.88).cut(
            palm._cyl(x, y, palm.GUARD_LAND - 4., palm.GUARD_LAND, 1.62))
        assert overlap(tower, frame) > .99 * tower.Volume(), (x, y)


def test_tie_slot_and_saddle_roof():
    """Pointed 52 deg tie slot keeps >= 1.45 mm saddle roof and opens cleanly."""
    width, height, z0 = palm.TIE
    apex = z0 + height + 1.28 * width / 2
    assert palm.SADDLE_Z - apex >= 1.45
    assert z0 > palm.FLOOR[1] + 5.
    # Solid saddle roof above the apex across the tie bay.
    roof = box(palm.BOARD_X, 2.5, apex + .1, 18., 3., palm.SADDLE_Z - apex - .2)
    assert overlap(roof, parts()['palm_frame'].shape) > .99 * roof.Volume()


def cartridge_sweep(joint):
    """Exact volume swept by motor, seat and ear screws leaving along +X."""
    flat = max(palm.seat().faces('<X').Faces(), key=lambda f: f.Area())
    plate = cq.Solid.extrudeLinear(flat.outerWire(), [], (30, 0, 0))
    swept = [plate, stack.axial(stack.REAR, 30, 8.), *(
        stack.axial(stack.SEAT_BACK - .5, 30, 1.2, y, z) for y, z in stack.EAR_YZ)]
    return [place(s, drive_frame(joint)) for s in swept]


@pytest.mark.parametrize('joint', palm.BASES)
def test_module_goes_in_straight(joint):
    """Every base module lifts out alone, with its neighbours still fitted."""
    fixed = [frame_near(joint), *interposer().values()]
    for j in palm.BASES:
        if j != joint:
            fixed += [*drives()[j], parts()[f'palm_{j}_seat'].shape]
    for s in cartridge_sweep(joint):
        for f in fixed:
            assert overlap(s, f) < 1e-3, joint


def test_driver_lanes():
    """Ø4 straight driver over every M2 head, guard off for the inner ones."""
    frame, guard = parts()['palm_frame'].shape, parts()['palm_guard'].shape
    seats = [q.shape for n, q in parts().items() if n.endswith('_seat')]
    motors = [s for pair in drives().values() for s in pair]
    for f in palm.fixings():
        if not f.length:
            continue
        lane = f.locate(palm._cyl(0, 0, f.grip + 1.4, 60, 2.))
        for solid in (frame, *seats, *motors, *([guard] if f.name.startswith('guard') else [])):
            assert overlap(lane, solid) < 1e-3, f.name


@pytest.mark.parametrize('name, start, end, w, h', [
    ('index', (-31.7, 46.), (-31.7, 60.), 4.4, 1.7),
    ('middle', (-8.7, 46.), (-8.4, 62.), 4.4, 1.7),
    ('ring', (14.1, 46.), (14.8, 58.), 4.4, 1.7)])
def test_loom_passes_under_pad(name, start, end, w, h):
    dy = palm._finger_dy()[f'{name}_spread']
    start = (start[0], start[1] + dy)
    end = (end[0], end[1] + dy)
    tail = float((drive_frame(f'{name}_spread') @ (stack.REAR, 0, 0, 1))[2])
    d = np.subtract(end, start)
    lane = (cq.Workplane('XY').box(w, np.hypot(*d), h, centered=(True, False, False))
            .rotate((0, 0, 0), (0, 0, 1), np.degrees(np.arctan2(-d[0], d[1])))
            .translate((*start, tail - h)).val())
    assert overlap(lane, parts()['palm_frame'].shape) < 1e-3


@pytest.mark.parametrize('joint', palm.BASES)
def test_seat_screws_clamp_metal_only(joint):
    """Heads bear fully on the seat and keep 0.35 mm from every printed wall."""
    frame, seat = frame_near(joint), parts()[f'palm_{joint}_seat'].shape
    for f in palm.fixings():
        if f.name.startswith(f'{joint}_seat'):
            bearing = f.locate(palm._cyl(0, 0, f.grip - .1, f.grip, 1.9).cut(
                palm._cyl(0, 0, 0, 9., 1.2)))
            assert overlap(bearing, seat) == pytest.approx(bearing.Volume(), rel=1e-4), f.name
            head = f.locate(palm._cyl(0, 0, f.grip, f.grip + 1.3, 1.9))
            assert frame.distance(head) > .35, (f.name, frame.distance(head))


def test_insert_walls():
    """At least 1.2 mm of print around every insert pocket."""
    frame = parts()['palm_frame'].shape
    for f in palm.fixings():
        r, depth = (1.6, 4.) if f.kind == 'M2' else (2., 5.7)
        ring = palm._cyl(0, 0, -depth, -.3, r + 1.2).cut(palm._cyl(0, 0, -9., 1., r))
        ring = f.locate(ring)
        assert overlap(ring, frame) > .985*ring.Volume(), f.name


def test_guard_and_board_posts_clear_the_thumb():
    thumb = [*drives()[palm.THUMB], parts()[f'palm_{palm.THUMB}_seat'].shape,
             place(stack.tail_keepout(), drive_frame(palm.THUMB))]
    names = [n for n in parts() if n.startswith(('palm_guard', 'palm_board_1_', 'palm_board_2_'))]
    assert len(names) == 13
    for n in names:
        gap = min(parts()[n].shape.distance(t) for t in thumb)
        assert gap > .5, (n, gap)


@pytest.mark.parametrize('joint', palm.BASES)
def test_ear_screws_stay_reachable(joint):
    """Four Ø3 blade lanes behind the ears, 40 mm long, guard and board off."""
    frame = frame_near(joint)
    for y, z in stack.EAR_YZ:
        lane = place(stack.axial(-42.5, stack.SEAT_BACK - .6, 1.5, y, z), drive_frame(joint))
        assert overlap(lane, frame) < 1e-3, (joint, y, z)


@pytest.mark.parametrize('finger, x, y, turn', [
    ('index', -42., 43.25, 140), ('middle', -7., 46.5, 0), ('ring', 9.5, 45., 0), ('little', 26., 39., 97)])
def test_loom_plug_passes(finger, x, y, turn):
    """Board owner's 7.4 x 3.0 envelope, 0.3 spare per side, guard off."""
    dy = palm._finger_dy()[f'{finger}_spread']
    # Little-finger bay sits between fixed board_4 (23, 29) and _little_tie(); cap shift at -1.5 mm.
    y_pass = y + (max(-1.5, dy) if finger == 'little' else dy)
    plug = (cq.Workplane().box(8., 3.6, 21.).rotate((0, 0, 0), (0, 0, 1), turn)
            .translate((x, y_pass, -1.5)).val())
    for n in ('palm_frame', *(f'palm_{j}_seat' for j in palm.BASES)):
        assert overlap(plug, parts()[n].shape) < 1e-3, n


def test_cable_tie_can_be_threaded():
    """2.5 x 1 tie straight through below the rest, then up on both sides."""
    frame = parts()['palm_frame'].shape
    x = palm.BOARD_X
    run = cq.Workplane().box(27., 2.5, 1.).translate((x, 2.5, -1.5)).val()
    rise = [cq.Workplane().box(1.6, 2.5, 8.).translate((x + s*12.4, 2.5, 2.)).val() for s in (-1, 1)]
    assert all(overlap(b, frame) < 1e-3 for b in (run, *rise))


def test_board_posts_and_cuff_have_air():
    """Interposer owner asked for 0.5 mm at the board edge, 0.5 below it."""
    board = box(palm.BOARD_X, 24, palm.BOARD_Z, 46, 30, palm.BOARD_T)
    frame = parts()['palm_frame'].shape
    assert frame.distance(board) >= .499
    cuff = palm.cuff_tongue()
    assert frame.distance(cuff) < .01                        # the two screw lands touch
    pads = [box(x, palm.CUFF_XY[0][1] + .5, -14, 8.6, 11, 1.5) for x, _ in palm.CUFF_XY]
    rim = cuff.cut(*pads)  # Include the rear edge at the wrist shoulder.
    assert frame.distance(rim) >= .35 - 1e-6
    assert parts()[f'palm_{palm.THUMB}_seat'].shape.distance(rim) > .35


def test_index_loom_can_cross_below_the_rib():
    dy = palm._finger_dy()['index_spread']
    lane = box(-17, 45.5 + dy, -10.4, 14, 1.6, 3.)
    assert overlap(lane, parts()['palm_frame'].shape) < 1e-3
