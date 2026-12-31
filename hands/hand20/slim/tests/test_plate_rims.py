"""Upright rims of the knuckle petal and the index, ring and little PIP backs.

A layer is checked the way the Kobra X toolpath audit does it: boundary material that a
round bead cannot reach is a missed region. This is geometry only and no slicer result.
"""
from __future__ import annotations

import cadquery as cq
import manifold3d as m3
import numpy as np
import pytest
import trimesh
from shapely.geometry import Polygon

from slim import mechanical_digits as digits
from slim.mechanical_sweep import CAN_R, TAPE
from slim.architecture import stack
from slim.tests.test_mechanical import DRIVE_STACK_W, DRIVE_ZONE, _crown_errors

LAYER, FIRST = 0.12, 0.20
MIN_BEAD = 0.26          # Arachne minimum width, 65% of a 0.4 nozzle
LINE = 0.42              # an ordinary line
# Width that finds the same thin spots as the Kobra X toolpaths of print-review140.
REVIEWED = {"spread": 0.50, "index_pip": 0.42}
PETAL = "spread"
SPAN = {j: float(digits._BY_NAME[j.replace("_pip", "_dip")].origin[1, 3]) for j in digits.RIMMED}
SPAN[PETAL] = float(digits.CONFIG["spread_offset"])
# Bed frame from local frame: petal distal end down, panels +X flank down.
DOWN = {PETAL: ((1, 0, 0), (0, 0, 1), (0, -1, 0)), **dict.fromkeys(digits.RIMMED, ((0, 0, 1), (0, 1, 0), (-1, 0, 0)))}
# First layer, regions an ordinary line misses, and the largest of them.
LIMITS = {PETAL: (8.0, 0, 0.0), "index_pip": (16.0, 1, 0.06), "ring_pip": (16.0, 9, 0.20), "little_pip": (9.0, 6, 0.20)}


@pytest.fixture(scope="module", params=[PETAL, *digits.RIMMED])
def part(request):
    name = request.param
    if name == PETAL:
        return name, digits._spread_bridge_shape()
    return name, digits._rimmed_panel(name, name.replace("_pip", "_dip"))[0]


def _mesh(shape, chord=0.018, angle=0.15):
    # A copy, because a stored mesh loosens every later bounding box of the same solid.
    v, f = shape.copy(mesh=False).tessellate(chord, angle)
    return trimesh.Trimesh(np.array([p.toTuple() for p in v]), np.array(f), process=True)


def _layers(mesh, turn):
    points = mesh.vertices @ np.array(turn, float).T
    points = points - points.min(0)
    body = m3.Manifold(m3.Mesh64(vert_properties=points, tri_verts=mesh.faces.astype(np.uint64)))
    assert body.status() == m3.Error.NoError
    top = FIRST
    while top <= points[:, 2].max():
        out = Polygon()
        for ring in body.slice(top - (FIRST if top == FIRST else LAYER) / 2).to_polygons():
            out = out.symmetric_difference(Polygon(ring).buffer(0))
        yield round(top, 2), out
        top += LAYER


def _missed(area, bead):
    reached = area.buffer(-bead / 2).buffer(bead / 2)
    left = (area.buffer(-0.06) - area.buffer(-0.45)) - reached.buffer(0.06)
    return [p.area for p in getattr(left, "geoms", [left]) if p.area > 0.03 and p.buffer(-0.04).area > 0.02]


def test_only_the_named_panels_changed():
    assert digits.RIMMED == ("index_pip", "ring_pip", "little_pip")


def test_missed_region_check_sees_a_feather():
    wedge = Polygon([(0, 0), (6, 0), (6, 1.6)])       # 15 degrees
    assert _missed(wedge, LINE)
    # The minimum width only finds long thin strips, so LINE is the check that counts.
    assert _missed(Polygon([(0, 0), (6, 0), (6, 0.24), (0, 0.24)]), MIN_BEAD)
    assert not _missed(wedge.buffer(1.0), LINE)


def test_rims_print_without_feathers(part):
    name, shape = part
    layers = list(_layers(_mesh(shape), DOWN[name]))
    bed, count, largest = LIMITS[name]
    assert layers[0][1].area >= bed
    assert not [z for z, area in layers if _missed(area, MIN_BEAD)]
    missed = [a for _, area in layers for a in _missed(area, LINE)]
    assert len(missed) <= count and max(missed, default=0.0) <= largest
    # Every island rests on the layer below, so nothing starts in air.
    for (_, below), (z, area) in zip(layers, layers[1:]):
        for island in getattr(area, "geoms", [area]):
            assert island.area < 0.01 or island.intersection(below).area > 0.02, f"{name}: island at Z {z}"


def test_edges_the_slicer_dropped_now_hold_a_line(part):
    """Petal flare, and the index -X edge and can edges, at the bed heights of print-review140."""
    name, shape = part
    if name not in REVIEWED:
        pytest.skip("its toolpaths were complete")
    spots = {PETAL: ((20.4, 21.2),), "index_pip": ((5.6, 6.1), (16.6, 17.2), (19.6, 20.0))}[name]
    seen = 0
    for z, area in _layers(_mesh(shape), DOWN[name]):
        if any(low <= z <= high for low, high in spots):
            seen += 1
            assert not _missed(area, REVIEWED[name] + 0.04), f"{name}: Z {z}"
    assert seen >= 6


def test_solid_and_meshes_are_closed(part):
    name, shape = part
    assert shape.isValid() and len(shape.Solids()) == 1
    for chord, angle in ((0.05, 0.25), (0.018, 0.15)):
        mesh = _mesh(shape, chord, angle)
        assert mesh.is_volume and mesh.body_count == 1, (name, chord)
    assert mesh.volume == pytest.approx(shape.Volume(1e-6), rel=0.005)


def test_bond_lands_keep_their_tape_gap_and_area(part):
    """The can lands were 40 (petal) and 51 mm2 (panels) before the rims, the rotor land 99."""
    name, shape = part
    mesh = _mesh(shape)
    p = mesh.triangles
    can = np.hypot(p[..., 1] - SPAN[name], p[..., 2])
    flat = stack.FRONT + TAPE if name == PETAL else digits.links.TOP + TAPE
    area = lambda hit: float(mesh.area_faces[hit.all(1)].sum())
    on_can = area(np.abs(can - (CAN_R + TAPE)) < 0.02)
    assert can[(np.abs(p[..., 0]) < 7.0)].min() > CAN_R + TAPE - 0.02
    assert on_can > (44.0 if name == PETAL else 50.0), on_can
    if name == PETAL:
        assert area(np.abs(p[..., 2] - flat) < 0.01) > 95.0


def _foot(mesh, span):
    """How far a panel hangs below its own rim at stations near the free end."""
    rim = digits.curve(*digits._can_rim(span, span + digits.SEAT_FAR - 0.5))
    return [float(rim(y)) - mesh.section((0, 1, 0), (0, y, 0)).vertices[:, 2].min() for y in span + np.array(FOOT_AT)]


FOOT_AT = (3.8, 4.2, 4.6, 5.0, 5.4)


def test_nothing_hangs_below_the_free_end(part):
    """A land and the cut round the ear screws once stood 0.3 to 0.8 below the rim beside the screw head."""
    name, shape = part
    if name == PETAL:
        pytest.skip("the petal ends on a different rim")
    mesh = _mesh(shape)
    assert max(_foot(mesh, SPAN[name])) < 0.10
    foot = trimesh.creation.box(bounds=((3.0, SPAN[name] + 4.0, 6.9), (4.0, SPAN[name] + 5.0, 8.0)))
    assert max(_foot(trimesh.util.concatenate(mesh, foot), SPAN[name])) > 0.3      # negative control


def test_panels_stay_inside_the_old_envelope(part):
    name, shape = part
    box = shape.BoundingBox()
    if name == PETAL:
        assert box.xmax < 8.0 and box.zmax <= 12.66 and box.ymax <= 29.41
        return
    assert box.xmax - box.xmin < 20.4 < DRIVE_STACK_W
    assert box.xmax <= 11.20 and box.zmin >= -3.70
    assert not _crown_errors(shape, name, SPAN[name] - DRIVE_ZONE, SPAN[name])


# --- Long index panel with the same rims (option) ---------------------------------------------

LONG_SPAN = float(digits._BY_NAME["index_pip"].origin[1, 3])


@pytest.fixture(scope="module")
def long_panel():
    assert digits.RIMMED_MCP == ("index_mcp",)
    return digits._rimmed_panel("index_mcp", "index_pip")[0]


def test_long_panel_prints_without_feathers(long_panel):
    """The cut lips of `_back_panel` missed 25 regions up to 1.93 mm2 and one layer below the least bead.

    The rounded head still starts as an island over the can, as before, so the bed support stays.
    """
    layers = list(_layers(_mesh(long_panel), DOWN["index_pip"]))
    assert layers[0][1].area > 90.0
    assert not [z for z, area in layers if _missed(area, MIN_BEAD)]
    missed = [a for _, area in layers for a in _missed(area, LINE)]
    assert len(missed) <= 8 and max(missed, default=0.0) <= 0.50


def test_long_panel_keeps_its_land_width_and_height(long_panel):
    mesh = _mesh(long_panel)
    p = mesh.triangles
    can = np.hypot(p[..., 1] - LONG_SPAN, p[..., 2])
    assert can[np.abs(p[..., 0]) < 7.0].min() > CAN_R + TAPE - 0.02
    assert float(mesh.area_faces[(np.abs(can - (CAN_R + TAPE)) < 0.02).all(1)].sum()) > 51.3      # `_back_panel`
    box = long_panel.BoundingBox()
    assert box.xmin >= -9.35 and box.xmax <= 11.06 and box.ymax <= 52.33 and box.zmin >= -1.22
    assert not _crown_errors(long_panel, "index_mcp", LONG_SPAN - DRIVE_ZONE, LONG_SPAN)
    assert long_panel.isValid() and len(long_panel.Solids()) == 1 and mesh.is_volume and mesh.body_count == 1


def test_bracket_does_not_break_through_the_long_mouth(long_panel):
    """The flare of the link once cut a 0.85 notch into the crest at the +X mouth corner."""
    solid = long_panel
    wall = [cq.Solid.makeBox(0.02, 0.02, 3.0, (x, 10.2, 7.0)).intersect(solid).Volume() / 0.0004 for x in (8.4, 8.8, 9.2)]
    assert min(wall) > 0.25, wall
