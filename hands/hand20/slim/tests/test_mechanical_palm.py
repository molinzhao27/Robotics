"""Plate palm and shield: seating, retention, fitting path, screws and access.

Nominal CAD only. Nothing here is a physical fit, strength or torque test.
"""
from __future__ import annotations

import sys
from pathlib import Path

import cadquery as cq
import manifold3d as m3
import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))

from handcad.core import place  # noqa: E402
from slim import assembly, mechanical_palm as cover, palm  # noqa: E402
from slim.profile import FINGERS, drive_frame, feasible_pose, delta  # noqa: E402

TOUCH = 0.02   # mm3, coincident seats leave no more than this


def cyl(x, y, z0, z1, r):
    return cq.Solid.makeCylinder(r, z1 - z0, (x, y, z0))


def hit(a, b):
    return a.intersect(b).Volume()


def mesh(shape):
    """Manifold copy for the many-step motion checks, within 0.01 of the solid."""
    verts, faces = shape.tessellate(0.01, 0.15)
    keys, index = np.unique(np.round([v.toTuple() for v in verts], 5), axis=0, return_inverse=True)
    tris = index.reshape(-1)[np.array(faces)]
    tris = tris[(tris[:, 0] != tris[:, 1]) & (tris[:, 1] != tris[:, 2]) & (tris[:, 0] != tris[:, 2])]
    out = m3.Manifold(m3.Mesh64(vert_properties=keys, tri_verts=tris.astype(np.uint64)))
    assert out.status() == m3.Error.NoError and not out.is_empty()
    return out


def moved(shape, x=0.0, y=0.0, z=0.0):
    return shape.translate((x, y, z))


@pytest.fixture(scope="module")
def plate():
    return {p.name: p.shape for p in cover.build_palm()}


@pytest.fixture(scope="module")
def bare():
    return {p.name: p.shape for p in palm.build()}


@pytest.fixture(scope="module")
def long_screws():
    return {n: p.shape for n, p in cover.replacements().items()}


def test_solids_and_bounds(plate):
    assert set(plate) == {"plate_shield", "plate_palm", "plate_palm_grip"}
    for name, shape in plate.items():
        assert shape.isValid() and len(shape.Solids()) == 1, name
        assert shape.BoundingBox().ymin >= 0.3, f"{name} reaches the wrist ring"
    assert plate["plate_shield"].BoundingBox().zmax < 13.0
    assert plate["plate_shield"].Volume() < 9000


def test_meshes_follow_the_crown(plate):
    """Regression: the mesher left 420 mm2 facets that sagged 0.26 under the surface."""
    for name, shape in plate.items():
        verts, faces = shape.tessellate(0.018, 0.15)       # the exporter's first setting
        p = np.array([v.toTuple() for v in verts])[np.array(faces)]
        volume = np.einsum("ij,ij->i", p[:, 0], np.cross(p[:, 1], p[:, 2])).sum() / 6
        assert volume == pytest.approx(shape.Volume(1e-6), rel=0.005), name


def test_nothing_overlaps_the_palm(plate, bare, long_screws):
    fixed = {n: s for n, s in bare.items() if n not in long_screws} | long_screws
    for name, shape in plate.items():
        for other, solid in fixed.items():
            assert hit(shape, solid) < TOUCH, (name, other)
    assert hit(plate["plate_palm"], plate["plate_palm_grip"]) < TOUCH


# --- shield -----------------------------------------------------------------

def test_shield_eyes_are_flush_and_fully_supported(plate):
    """Regression: two seats were 56 percent open and the heads stood proud."""
    shield = plate["plate_shield"]
    for x, y in palm.GUARD_XY:
        assert 0.0 <= cover.crown(x, y) - cover.EYE_Z <= 0.05
        # Full ring of plate outside the head, from the guard to just under the rim.
        ring = cyl(x, y, cover.GUARD_TOP, cover.EYE_Z - 0.85, 2.7).cut(cyl(x, y, 0, 20, 1.2))
        assert hit(ring, shield) > 0.99 * ring.Volume(), (x, y)
        # The countersink itself, moved 0.4 down, must be solid plate all the way round.
        cone = cq.Solid.makeCone(2.0, 1.2, 0.8, (x, y, cover.EYE_Z - 0.4), (0, 0, -1))
        cone = cone.cut(cover._eye(x, y))
        assert hit(cone, shield) > 0.99 * cone.Volume(), (x, y)
        # One 0.42 bead all round the rim from the first 0.12 layer down.
        level = cover.EYE_Z - 0.12
        rim = cyl(x, y, level - 0.05, level, 2.0 - 0.12 + 0.42).cut(cyl(x, y, 0, 20, 1.89))
        assert hit(rim, shield) > 0.99 * rim.Volume(), (x, y)


def test_shield_bears_on_the_guard(plate, bare):
    """Push down 0.05: the contact volume gives the real seat area."""
    guard, shield = bare["palm_guard"], plate["plate_shield"]
    area = hit(moved(shield, z=-0.05), guard) / 0.05
    assert area > 2000
    for x, y in palm.GUARD_XY:
        ring = cyl(x, y, cover.GUARD_TOP - 0.05, cover.GUARD_TOP, 2.9)
        assert hit(moved(shield, z=-0.05).intersect(ring), guard) / 0.05 > 8.0, (x, y)


def test_shield_is_held_by_the_heads(plate, bare, long_screws):
    shield = plate["plate_shield"]
    for name, screw in long_screws.items():
        assert hit(moved(shield, z=0.3), screw) > 0.5, name
    # Negative control: the bare M2x6 heads sit below the shield and hold nothing.
    for name in long_screws:
        assert hit(moved(shield, z=0.3), bare[name]) == 0.0, name


def test_long_screw_engagement_and_wrong_screw(bare):
    head = cover.EYE_Z - palm.GUARD_RECESS
    floor = palm.GUARD_LAND - 5.1                        # blind end of the printed pocket
    insert = palm.GUARD_LAND - 4.0
    for tol in (-0.29, 0.0, 0.29):                       # ISO length range for 8 mm
        tip = head - cover.SHIELD_SCREW - tol
        assert tip >= floor + 0.5
        assert palm.GUARD_LAND - max(tip, insert) >= 3.7
    # Same thread position as the bare hand's screw.
    bare_head = palm.GUARD_Z + palm.GUARD_T - palm.GUARD_RECESS
    assert head - cover.SHIELD_SCREW == pytest.approx(bare_head - 6.0)
    # Wrong combinations: M2x8 on the bare guard bottoms, M2x6 with the shield barely bites.
    assert bare_head - cover.SHIELD_SCREW < floor - 0.9
    assert palm.GUARD_LAND - (head - 6.0) < 2.2


def test_long_screws_touch_only_thread_and_seats(bare, long_screws):
    for name, screw in long_screws.items():
        assert hit(screw, bare["palm_frame"]) < TOUCH
        assert hit(screw, bare["palm_guard"]) < TOUCH
        assert hit(screw, bare[name.replace("_screw", "_insert")]) < TOUCH


def test_shield_keeps_clear_of_the_spread_axes(plate):
    for finger in FINGERS:
        x, y = map(float, drive_frame(f"{finger}_spread")[:2, 3])
        assert hit(plate["plate_shield"], cyl(x, y, 0, 30, 9.0)) == 0.0, finger
        assert hit(plate["plate_shield"], cyl(x, y, 0, 30, 9.8)) > 0.0, finger


def _kinks(shape, z, limit=8.0):
    """Plan points where neighbouring outline edges at height z meet at more than `limit` degrees."""
    cut = shape.intersect(cq.Solid.makeBox(200, 200, 0.02, (-100, -60, z)))
    face = max((f for f in cut.Faces() if abs(f.normalAt().z) > 0.99), key=lambda f: f.Area())
    ends = [(i, np.array(e.positionAt(t).toTuple()[:2]), np.array((e.tangentAt(t) * s).toTuple()[:2]))
            for i, e in enumerate(face.outerWire().Edges()) for t, s in ((0, 1), (1, -1))]
    return [tuple(p.round(1).tolist()) for k, (i, p, d) in enumerate(ends) for j, q, e in ends[k + 1:]
            if i != j and np.linalg.norm(p - q) < 1e-3 and np.degrees(np.arccos(np.clip(-d @ e, -1, 1))) > limit]


def test_shield_outline_has_no_sharp_corner(plate):
    """Regression: with shorter finger bases the little finger corner fell below a fixed line and stayed a spike."""
    shield = plate["plate_shield"]
    assert _kinks(shield, cover.GUARD_TOP + 0.2) == []
    # Negative control: the same outline with one square cut is seen.
    assert _kinks(shield.cut(cq.Solid.makeBox(60, 80, 20, (35.0, -5.0, 5.0))), cover.GUARD_TOP + 0.2)


def test_panel_lips_clear_the_finger_seats(plate, bare):
    """The panel is pushed HOOK_SLIDE past its place when fitting. Keep some air to the seat lands there."""
    lips = moved(plate["plate_palm"], y=cover.HOOK_SLIDE).intersect(cq.Solid.makeBox(80, 30, 8, (-40, palm.SLOT_Y - 1, -9.4)))
    pads = bare["palm_frame"].intersect(cq.Solid.makeBox(80, 30, 4, (-40, palm.SLOT_Y + 2.5, -9.4)))
    ahead = mesh(moved(lips, y=0.35)) ^ mesh(pads)
    assert ahead.volume() < 0.02


def test_drivers_reach_every_screw(plate):
    for x, y in palm.GUARD_XY:
        assert hit(plate["plate_shield"], cyl(x, y, cover.EYE_Z, 60, 1.94)) == 0.0
    for x, y in palm.CUFF_XY:
        for name in ("plate_palm", "plate_palm_grip"):
            assert hit(plate[name], cyl(x, y, -60, cover.HEAD_Z, 1.85)) == 0.0


# --- palmar panel and grip --------------------------------------------------

def test_cuff_screws_clamp_the_panel(plate, bare):
    """Regression: the panel used to stop short of the screws it claimed."""
    panel = plate["plate_palm"]
    for i, (x, y) in enumerate(palm.CUFF_XY, 1):
        assert hit(moved(panel, z=-0.1), bare[f"palm_cuff_{i}_screw"]) / 0.1 > 3.0
        assert hit(moved(panel, z=0.1), bare["palm_frame"]) > 1.0
        # The tab is exactly the 1.60 grip the existing M2x6 is modelled with.
        tab = cyl(x, y, palm.CUFF_LAND - palm.CUFF_PAD, palm.CUFF_LAND, 2.0).cut(cyl(x, y, -30, 0, 1.2))
        assert hit(tab, panel) > 0.99 * tab.Volume()
        assert cover.palmar(x, y) <= palm.CUFF_LAND - palm.CUFF_PAD - 1.1, "head stands proud"


def _blocked(shape, frame, step=0.5):
    """Directions in which the frame alone stops a rigid panel within `step`."""
    axes = {"-z": (0, 0, -1), "+z": (0, 0, 1), "-y": (0, -1, 0), "+y": (0, 1, 0)}
    return {k for k, d in axes.items() if hit(moved(shape, *[step * v for v in d]), frame) > 0.3}


def test_lips_hold_the_distal_end(plate, bare):
    panel, frame = plate["plate_palm"], bare["palm_frame"]
    assert _blocked(panel, frame) == {"-z", "+z", "-y"}       # +y is the fitting slide, the screws close it
    for x0, x1 in cover.HOOK_X:
        near = cq.Solid.makeBox(x1 - x0, 8, 8, (x0, palm.SLOT_Y - 3, -12))
        assert hit(moved(panel, z=-0.5).intersect(near), frame) > 1.0
    for i in (1, 2):
        assert hit(moved(panel, y=0.8), bare[f"palm_cuff_{i}_screw"]) > 0.3
    # Negative control: without the lips nothing in the frame stops the panel dropping off.
    flat = panel.cut(cq.Solid.makeBox(80, 80, 20, (-40, -10, cover.PANEL_TOP)))
    assert "-z" not in _blocked(flat, frame)


def test_panel_bears_on_the_floor(plate, bare):
    """Total float at the lips is small and the lands meet the floor first."""
    assert cover.LAND_GAP + cover.LIP_GAP <= 0.21
    pressed = moved(plate["plate_palm"], z=cover.LAND_GAP + 0.05)
    assert hit(pressed, bare["palm_frame"]) / 0.05 > 200


def test_panel_fitting_path(plate, bare):
    """Rise distal of the seat, then slide toward the wrist, with the cuff screws out."""
    unit = [mesh(plate["plate_palm"]), mesh(plate["plate_palm_grip"])]
    frame = mesh(bare["palm_frame"])
    path = [(0, cover.HOOK_SLIDE, -z) for z in np.linspace(8, 0, 17)]
    path += [(0, y, 0) for y in np.linspace(cover.HOOK_SLIDE, 0, 9)]
    for step in path:
        for shape in unit:
            assert (shape.translate(step) ^ frame).volume() < 0.05, step
    # Negative control: straight up without the slide, the lips hit the floor edge.
    assert (unit[0].translate((0, 0, -1.5)) ^ frame).volume() > 1.0


def test_panel_prints_distal_edge_down(plate):
    """No level ledge starts in mid air, apart from the grip window's own arch."""
    for face in plate["plate_palm"].Faces():
        if face.geomType() != "PLANE" or face.normalAt().y < 0.75:
            continue
        on_foot = abs(face.Center().y - cover.PANEL_END) < 0.01
        assert on_foot or face.Area() < 1.0, face.Center().toTuple()
    foot = cq.Solid.makeBox(80, 0.05, 20, (-40, cover.PANEL_END - 0.05, -20))
    assert hit(foot, plate["plate_palm"]) / 0.05 > 65


def test_grip_is_captive_both_ways(plate, bare):
    """Regression: the old studs had no heads and pulled straight out."""
    grip = plate["plate_palm_grip"]
    assert hit(moved(grip, z=-0.6), plate["plate_palm"]) > 5.0
    assert hit(moved(grip, z=0.3), bare["palm_frame"]) > 5.0
    core = grip.intersect(cover._oval(0.05, -30, 0))           # flange removed
    assert hit(moved(core, z=-0.6), plate["plate_palm"]) < TOUCH


def test_thumb_folds_past_the_panel(plate):
    """The closest case found in the joint grid: full opposition over the distal corner."""
    from slim import thumb
    move = delta(feasible_pose({"thumb_opposition": 85.0, "thumb_cmc": -15.0}))
    yoke = next(p for p in thumb.build() if p.name == "thumb_mcp_yoke")
    assert place(yoke.shape, move[yoke.link]).distance(plate["plate_palm"]) > 0.5


# --- variant swap -----------------------------------------------------------

def test_only_the_plate_variant_swaps_guard_screws(monkeypatch):
    from slim import mechanical
    # The finger covers play no part in the swap and take a minute to build.
    monkeypatch.setattr(mechanical, "build_digit", lambda name: [])
    cache = {}
    names = [f"palm_guard_{i}_screw" for i in range(1, 5)]

    def skus(variant, modules):
        got = {p.name: p for p in assembly.collect(variant, modules, cache=cache)}
        return len(got), {got[n].meta["sku"] for n in names if n in got}

    before = skus("mechanism", ["palm"])
    count, plate = skus("mechanical", ["palm", "mechanical"])
    assert plate == {cover.SHIELD_SKU}
    assert count == 75 + 3
    assert skus("mechanism", ["palm"]) == before == (75, {"ISO 14581 M2x6"})
    for other in set(assembly.VARIANTS) - {"mechanism", "mechanical"}:
        assert skus(other, ["palm"]) == before, other
    # Without the palm module there is nothing to swap, so no stray screws appear.
    parts = {}
    assembly._swap_fasteners(parts, cover)
    assert parts == {}
