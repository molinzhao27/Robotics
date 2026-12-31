"""Known answers for the two geometric tests, and negative controls."""
import cadquery as cq
import numpy as np
import pytest

from pathlib import Path

import handcad
from handcad.core import Part
from verification.assembly.model import Hand, Item, Lane, _tessellate, placed
from verification.assembly.sweep import first_face, free_radius, insertion, solid_spans


def item(name, shape):
    part = Part(name, "palm", shape, "steel", "buy", "#000000", "palm", {})
    return Item(part, _tessellate([part])[0])


UP = Lane(np.zeros(3), np.array([0., 0., 1.]), 1.2, 4.)


@pytest.mark.parametrize("offset, expected", [(9.6, 1.6), (12., 4.), (8., 0.), (0., 0.)])
def test_free_radius_beside_a_can(offset, expected):
    can = item("can", cq.Solid.makeCylinder(8., 20., (offset, 0, 5)))
    rows = free_radius(UP, np.eye(4), placed([can]), .05, 40.)
    assert rows[0][0] == pytest.approx(expected, abs=.04)


def test_free_radius_ignores_parts_outside_the_blade():
    low = item("low", cq.Solid.makeBox(20, 20, 5, (-10, -10, -5)))
    high = item("high", cq.Solid.makeBox(20, 20, 5, (-10, -10, 41)))
    assert free_radius(UP, np.eye(4), placed([low, high]), .05, 40.) == []


def test_large_face_across_the_axis_is_a_hit():
    wall = item("wall", cq.Solid.makeBox(60, 60, 1, (-30, -30, 20)))
    assert free_radius(UP, np.eye(4), placed([wall]), .05, 40.)[0][0] == 0


def test_insertion_through_a_bore_and_against_a_lip():
    plate = cq.Workplane().box(30, 30, 3).faces(">Z").workplane().hole(16.4).val()
    pin = item("pin", cq.Solid.makeCylinder(8., 20., (0, 0, -10)))
    flanged = item("flanged", pin.shape.fuse(cq.Solid.makeCylinder(10., 2., (0, 0, -8))))
    scene = placed([item("plate", plate)])
    gaps = {}
    assert insertion(placed([pin]), scene, [0, 0, 1], 30., gaps=gaps) == {}
    assert gaps["pin", "plate"][0] == pytest.approx(.2, abs=.04)
    assert ("flanged", "plate") in insertion(placed([flanged]), scene, [0, 0, 1], 30.)
    assert insertion(placed([flanged]), scene, [0, 0, -1], 30.) == {}


def test_screw_axis_points_to_the_head():
    from handcad import mounts, palm
    for screw, tip, head in ((mounts._ear_screw(), 2.25, -2.25), (mounts._button(14.), -14., 1.1)):
        lane = item("a_screw_1", screw).lane
        assert lane.top[0] == pytest.approx(head)
        assert lane.length == pytest.approx(abs(tip - head))
        assert np.sign(lane.out[0]) == np.sign(head)
    assert item("b_screw", palm._screw(6., False)).lane.out[2] == 1


def test_countersunk_screw_with_a_wide_recess():
    body = (cq.Solid.makeCylinder(1., 6., (0, 0, -6)).fuse(cq.Solid.makeCone(1., 1.9, .9, (0, 0, -.9)))
            .cut(cq.Solid.makeCylinder(.85, .7, (0, 0, -.6))).clean())
    lane = item("flat_screw_1", body).lane
    assert lane.out[2] == 1 and lane.top[2] == pytest.approx(0)
    assert (lane.head, lane.shank) == pytest.approx((1.9, 1.), abs=.01)


def test_thread_line_sees_the_tap_but_not_the_clearance_hole():
    plate = item("plate", cq.Workplane().box(20, 20, 3).faces(">Z").workplane().hole(2.3).val())
    nut = item("nut", cq.Workplane("XY", origin=(0, 0, -4)).box(20, 20, 5).faces(">Z").workplane().hole(2.).val())
    at = Lane(np.array([0., 0., 5.]), np.array([0., 0., 1.]), 1.9, 9.)
    assert solid_spans(plate, np.eye(4), at, 1.05, 0.) == []
    assert np.allclose(solid_spans(nut, np.eye(4), at, 1.05, 0.), [(-11.5, -6.5)])


def test_designs_use_their_own_frames():
    """The same joint names sit elsewhere in Slim. A mix-up must not pass."""
    pytest.importorskip("slim")
    root = Path(handcad.__file__).resolve().parents[1]
    hands = {d: Hand(root, design=d, modules=("drives",)) for d in ("baseline", "slim")}
    seen = {}
    for name, hand in hands.items():
        assert hand.sk.__name__ == {"baseline": "handcad.skeleton", "slim": "slim.profile"}[name]
        F = hand.sk.drive_frame("index_mcp")
        low, high = hand.items["drive_index_mcp_stator"].box
        assert ((low < F[:3, 3]) & (F[:3, 3] < high)).all()
        seen[name] = F[:3, 3]
    assert hands["slim"].rev != hands["baseline"].rev
    assert np.linalg.norm(seen["slim"] - seen["baseline"]) > 5


def test_first_face_ahead_of_a_tip():
    wall = item("wall", cq.Solid.makeBox(1, 4, 4, (2, 0, 0))).mesh
    ahead = first_face(wall, [(1, 1), (3, 2), (5, 1), (-1, 1)], 1.6, 3.)
    assert ahead == pytest.approx([2, 2, np.inf, np.inf])
    assert first_face(wall, [(1, 1)], 2.1, 3.)[0] == pytest.approx(2)      # already overlapping


def test_driver_actual_diameter_negative_controls():
    """Enforce real driver shaft diameters (Wera 2054 1.3 hex Ø3.0, Wiha T4 Ø2.5)."""
    from verification.assembly.plan import check_lane, driver_spec

    # M1.6 T4 screw (head Ø2.4, shank Ø1.6)
    m16_shape = cq.Solid.makeCylinder(.8, 4., (0, 0, -4)).fuse(cq.Solid.makeCylinder(1.2, .5, (0, 0, 0)))
    m16 = item("cheek_screw_1", m16_shape)
    assert driver_spec(m16)["tool_radius"] == pytest.approx(1.25)

    def sleeve(bore_d):
        s = cq.Workplane().box(20, 20, 20).faces(">Z").workplane().hole(bore_d).val().translate((0, 0, 10))
        return placed([item("sleeve", s)])

    # Negative control: Ø2.4 bore fits the M1.6 head, but BLOCKS a Ø2.5 Wiha T4 blade.
    assert check_lane(m16, np.eye(4), sleeve(2.4))["status"] == "blocked"
    # Slim printed Ø2.8 recess is snug/tight for Ø2.5 blade (0.15/side < 0.25 reserve).
    assert check_lane(m16, np.eye(4), sleeve(2.8))["status"] == "tight"
    assert check_lane(m16, np.eye(4), sleeve(3.2))["status"] == "ok"

    # M2 1.3 mm hex screw (shank Ø2.0, narrow head Ø2.4 to isolate driver shaft Ø3.0)
    m2_shape = cq.Solid.makeCylinder(1.0, 5., (0, 0, -5)).fuse(cq.Solid.makeCylinder(1.2, 1.1, (0, 0, 0)))
    m2 = item("tip_screw_1", m2_shape)
    assert driver_spec(m2)["tool_radius"] == pytest.approx(1.50)
    # Negative control: Ø2.6 bore (passes a fake Ø2.0 shaft assumption) MUST FAIL for Wera 2054 Ø3.0.
    assert check_lane(m2, np.eye(4), sleeve(2.6))["status"] == "blocked"
    assert check_lane(m2, np.eye(4), sleeve(3.6))["status"] == "ok"


def test_df57h_max_plug_slot_negative_controls():
    """Max-size DF57H-4S-1.2C (6.05 x 4.80 x 1.35) + 3.0 wire exit: 2D and 3D negative controls."""
    from verification.assembly.slots import DF57H_MAX, MARGIN, _bar, _fits, _raster, plug_item

    def plate_with_slot(w, h):
        body = cq.Solid.makeBox(30, 30, 6, (-15, -15, -3)).cut(
            cq.Solid.makeBox(w, h, 10, (-w / 2, -h / 2, -5)))
        return item("plate", body)

    # Positive control: 7.0 x 2.2 slot fits df57h_nose (6.65 x 1.95) and 3D plug+wire sweep.
    good = plate_with_slot(7.0, 2.2)
    _, _, free = _raster(good.solids, (-10, -10), (10, 10), -5, 5)
    assert _fits(free, _bar(DF57H_MAX[0] + 2 * MARGIN, DF57H_MAX[2] + 2 * MARGIN, 0)).any()
    mover = plug_item(0, 0, -10, 0)
    assert insertion(placed([mover]), placed([good]), [0, 0, 1], 20.) == {}

    # Negative control 1: 5.9 x 1.5 slot (fits nominal 5.9 x 1.2) MUST FAIL max DF57H (6.05 x 1.35).
    nominal_only = plate_with_slot(5.9, 1.5)
    _, _, free_bad = _raster(nominal_only.solids, (-10, -10), (10, 10), -5, 5)
    assert not _fits(free_bad, _bar(DF57H_MAX[0], DF57H_MAX[2], 0)).any()

    # Negative control 2: 7.0 x 2.2 slot with a blocking shelf above MUST FAIL 3D sweep.
    shelf = item("shelf", cq.Solid.makeBox(20, 20, 1.5, (-10, -10, 5)))
    assert ("df57h_plug", "shelf") in insertion(placed([mover]), placed([good, shelf]), [0, 0, 1], 20.)


def test_fixed_wire_static_clip_and_guard_header_negative_controls():
    """Fixed wire clipping a wall and guard covering a header must both fail."""
    from verification.assembly.sweep import HIT

    wall = item("palm_frame", cq.Solid.makeBox(10, 10, 10, (0, 0, 0)))
    clipping_wire = item("loom_j5", cq.Solid.makeCylinder(.315, 8., (0.15, 5, 5), (0, 1, 0)))
    clear_wire = item("loom_j2", cq.Solid.makeCylinder(.315, 8., (-0.82, 5, 5), (0, 1, 0)))
    assert sum((a ^ b).volume() for a in clipping_wire.solids for b in wall.solids) > HIT
    assert sum((a ^ b).volume() for a in clear_wire.solids for b in wall.solids) == 0.
    assert min(a.min_gap(b, 2.) for a in clear_wire.solids for b in wall.solids) == pytest.approx(.5, abs=.05)

    # Guard plate at Z=8.8 blocks vertical lever unmating above a header at Z=7.2.
    guard = item("palm_guard", cq.Solid.makeBox(40, 40, 1.4, (-20, 0, 8.8)))
    hdr_lane = Lane(np.array([0., 34.5, 7.2]), np.array([0., 0., 1.]), 0., 0.)
    assert free_radius(hdr_lane, np.eye(4), placed([guard]), .1, 30.)[0][0] == 0.
    assert free_radius(hdr_lane, np.eye(4), [], .1, 30.) == []


def test_little_turning_clearance_and_duct_negative_controls():
    """Turning a max DF57H plug inside a narrow slot or low board-Z must fail; high Z clears."""
    from verification.assembly.slots import turning_clearance

    # Narrow 4.6 mm X slot wall (below 4.80 plug length) + board slab ending at X=-1.5, Z=3.0..4.2
    slot_walls = [
        item("left_wall", cq.Solid.makeBox(4, 20, 12, (-6.3, -10, -10))),
        item("right_wall", cq.Solid.makeBox(4, 20, 12, (2.3, -10, -10))),
        item("board", cq.Solid.makeBox(20, 20, 1.2, (-21.5, -10, 3.0))),
    ]
    # Negative control 1: pitching 0..90 deg mid-slot (Z=-4) MUST FAIL (negative clip volume).
    g_mid, _ = turning_clearance(0.0, 0.0, -4.0, 90.0, slot_walls)
    assert g_mid < 0
    # Negative control 2: pitching at board height (Z=4.0) MUST FAIL against board edge.
    g_low, _ = turning_clearance(0.0, 0.0, 4.0, 90.0, slot_walls)
    assert g_low < 0
    # Positive control: pitching above board (Z=7.5, guard off) CLEARS with positive gap.
    g_high, _ = turning_clearance(0.0, 0.0, 7.5, 90.0, slot_walls)
    assert g_high > 0.5


def test_pilot_recess_blade_vs_bit_holder_distinction():
    """Ø3.04 cheek / Ø3.00 tip throats pass Ø2.5 precision blade (incl. 0.20 shrink) but block Ø4.0 holder."""
    from verification.assembly.plan import check_lane

    m16_shape = cq.Solid.makeCylinder(.8, 4., (0, 0, -4)).fuse(cq.Solid.makeCylinder(1.2, .5, (0, 0, 0)))
    m16 = item("cheek_screw_1", m16_shape)

    def sleeve(bore_d):
        s = cq.Workplane().box(20, 20, 10).faces(">Z").workplane().hole(bore_d).val().translate((0, 0, 5))
        return placed([item("sleeve", s)])

    # Ø3.04 nominal cheek throat passes Ø2.5 blade (r >= 1.50)
    res_304 = check_lane(m16, np.eye(4), sleeve(3.04))
    assert res_304["status"] == "ok" and res_304["free_radius"] >= 1.50
    # Post-shrink Ø2.80 (from Ø3.00 tip - 0.20 PETG shrink) still clears Ø2.5 blade (tight, NOT blocked)
    res_shrunk = check_lane(m16, np.eye(4), sleeve(2.80))
    assert res_shrunk["status"] == "tight" and res_shrunk["free_radius"] > 1.25
    # Negative control: Ø4.0 bit holder (r = 2.0) is BLOCKED in Ø3.04 throat
    assert res_304["free_radius"] < 2.0


def test_mesh_isolated_from_prior_cached_tessellation():
    """Defensive copy in model._mesh prevents cached OCCT triangulation corruption (cheek61)."""
    pytest.importorskip("slim")
    from slim import drives
    from types import SimpleNamespace

    # Mutate cached stator triangulation at a finer tolerance (reproduces cheek61 contamination)
    shapes = drives.local_shapes()
    shapes["stator"].tessellate(0.02, 0.2)

    # Now tessellate contacts before stator through verification.assembly.model._tessellate
    c_part = SimpleNamespace(name="drive_c", link="palm", shape=shapes["contacts"], group="drive", meta={})
    s_part = SimpleNamespace(name="drive_s", link="palm", shape=shapes["stator"], group="drive", meta={})
    meshes = _tessellate([c_part, s_part])
    stator_item = Item(s_part, meshes[1])
    assert len(stator_item.solids) == 1
    assert stator_item.solids[0].volume() > 3000.0


def test_slots_drops_shift_parametrically_with_slot_y():
    """Option C SLOT_Y=39.25 shifts D5 drop probe points by -3.75 mm without masking solids."""
    from verification.assembly.slots import DROPS, _drops_for_edge
    assert _drops_for_edge(43.0) == DROPS
    c_drops = _drops_for_edge(39.25)
    for digit, (x, y) in DROPS.items():
        assert c_drops[digit][0] == pytest.approx(x)
        assert c_drops[digit][1] == pytest.approx(y - 3.75)


def test_guard_screws_s8_412_416_vs_s8p_443_and_wrong_length_negative_controls():
    """Prove all 4 guard screws (S8 M2x6 in 412/416 vs S8p M2x8 in 443 Plate) with zero same-body omission."""
    pytest.importorskip("slim")
    from slim import mechanical_palm, palm
    from verification.assembly.plan import check_lane, length_tolerance
    from verification.assembly.sweep import HIT

    palm_parts = {p.name: p for p in palm.build()}
    shield_part = next(p for p in mechanical_palm.build_palm() if p.name == "plate_shield")
    s8p_parts = mechanical_palm.replacements()

    pf = Item(palm_parts["palm_frame"], _tessellate([palm_parts["palm_frame"]])[0])
    pg = Item(palm_parts["palm_guard"], _tessellate([palm_parts["palm_guard"]])[0])
    sh = Item(shield_part, _tessellate([shield_part])[0])
    angles = np.radians(np.arange(8) * 45 + 11.0)

    for idx in range(1, 5):
        sname = f"palm_guard_{idx}_screw"
        iname = f"palm_guard_{idx}_insert"
        ins = Item(palm_parts[iname], _tessellate([palm_parts[iname]])[0])
        s8 = Item(palm_parts[sname], _tessellate([palm_parts[sname]])[0])
        s8p = Item(s8p_parts[sname], _tessellate([s8p_parts[sname]])[0])

        # S8 M2x6 (bare 412 & working 416): 4.0 mm engaged, +1.00/+0.76 mm past tip, T6 ok, zero clip
        r_s8 = check_lane(s8, np.eye(4), placed([pf, pg, ins, s8]))
        assert r_s8["status"] == "ok" and r_s8["free_radius"] >= 1.90
        for body in (pf, pg):
            assert sum((a ^ b).volume() for a in s8.solids for b in body.solids) <= HIT

        # S8p M2x8 (Plate 443 w/ plate_shield): 4.0 mm engaged, +1.00/+0.71 mm past tip, T6 ok, zero clip
        r_s8p = check_lane(s8p, np.eye(4), placed([pf, pg, sh, ins, s8p]))
        assert r_s8p["status"] == "ok" and r_s8p["free_radius"] >= 1.90
        for body in (pf, pg, sh):
            assert sum((a ^ b).volume() for a in s8p.solids for b in body.solids) <= HIT

        def _metrics(lane, length):
            r = lane.shank
            bot = -length
            eng = sum(
                max(0.0, min(z1, 0.0) - max(z0, bot))
                for a in angles
                for z0, z1 in solid_spans(ins, np.eye(4), lane, (r + 0.05) * np.cos(a), (r + 0.05) * np.sin(a))
            ) / 8.0
            room = 6.0
            for q in (0.0, 0.6 * r):
                for a in angles[::2]:
                    for z0, z1 in solid_spans(pf, np.eye(4), lane, q * np.cos(a), q * np.sin(a)):
                        if z1 > bot - 6.0 and z0 < bot + 0.3:
                            room = min(room, bot - z1)
            return eng, room, room - length_tolerance(length)

        eng8, room8, room8_long = _metrics(s8.lane, 6.0)
        assert eng8 == pytest.approx(4.0, abs=0.05)
        assert room8 == pytest.approx(1.0, abs=0.05) and room8_long >= 0.70

        eng8p, room8p, room8p_long = _metrics(s8p.lane, 8.0)
        assert eng8p == pytest.approx(4.0, abs=0.05)
        assert room8p == pytest.approx(1.0, abs=0.05) and room8p_long >= 0.65

        # Negative control 1: M2x8 in bare 412 / working 416 bottoms 1.0 mm past blind pocket floor
        _, room_bad_long, _ = _metrics(s8.lane, 8.0)
        assert room_bad_long < -0.9

        # Negative control 2: M2x6 in Plate 443 with plate_shield drops engagement to ~2.1 mm
        eng_bad_short, _, _ = _metrics(s8p.lane, 6.0)
        assert eng_bad_short == pytest.approx(2.1, abs=0.1)
