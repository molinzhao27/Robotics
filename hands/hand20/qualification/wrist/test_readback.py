"""Independent readback of the exported files. Does not import fixture.py.

Expected numbers are typed in here from the hand contract and the README, so a
wrong constant in the builder cannot pass by agreeing with itself.

    python -m pytest -q test_readback.py
"""
import json
from pathlib import Path

import cadquery as cq
import numpy as np
import pytest
import trimesh

HERE = Path(__file__).resolve().parent
HOLES = np.array([(-18, -8), (-18, 8), (18, -8), (18, 8)], float)
DENSITY = 1.23e-3   # g/mm3, solid PETG


@pytest.fixture(scope="module")
def step():
    return {n: cq.importers.importStep(str(HERE/f"step/WF1_{n}.step")) for n in ("stand", "gauge")}


@pytest.fixture(scope="module")
def stl():
    return {n: trimesh.load(HERE/f"stl/WF1_{n}.stl") for n in ("stand", "gauge")}


def circles(mesh, axis, level, up):
    """Centres and mean diameters of closed holes in one plane section."""
    normal = np.eye(3)[axis]
    path = mesh.section(plane_origin=normal*level, plane_normal=normal)
    keep = [i for i in range(3) if i != axis]
    out = []
    for loop in path.discrete:
        p = loop[:-1, keep]
        c = (p.min(0)+p.max(0))/2
        r = np.linalg.norm(p-c, axis=1)
        if np.ptp(r) < .06 and r.mean() < 5:
            out.append((*c, 2*r.mean()))
    return np.array(sorted(out))


def test_step_solids(step):
    for body in step.values():
        assert body.val().isValid() and len(body.solids().vals()) == 1
    b = step["stand"].val().BoundingBox()
    assert np.allclose([b.xmin, b.xmax, b.ymin, b.ymax, b.zmin, b.zmax],
                       [-84, 84, -95, -25, -30, 15.5], atol=1e-3)
    b = step["gauge"].val().BoundingBox()
    assert np.allclose([b.xlen, b.ylen, b.zlen, b.ymax], [60, 2, 31, -25], atol=1e-3)


def test_stl_matches_step(step, stl):
    for name, mesh in stl.items():
        assert mesh.is_watertight and mesh.is_winding_consistent and mesh.body_count == 1
        volume = step[name].val().Volume()
        assert abs(mesh.volume-volume)/volume < 2e-3


def test_stand_wrist_holes(stl):
    # Print frame: x same, print y = hand y + 60, print z = hand z + 30.
    found = circles(stl["stand"], 1, (-25-4)+60, 2)
    assert len(found) == 4
    assert np.allclose(found[:, :2] - [0, 30], HOLES, atol=.02)
    assert np.allclose(found[:, 2], 3.6, atol=.04)


def test_gauge_wrist_holes(stl):
    found = circles(stl["gauge"], 2, 1.0, 1)
    xz = np.array(sorted(map(tuple, np.abs(found[:, :2]).round(2))))
    assert len(found) == 4 and np.allclose(xz, [18, 8], atol=.02)


def test_deck_thickness(stl):
    """Shoot along the screw direction beside one hole, through the deck."""
    at = np.array([[22., 20., 30+8.]])
    hits, _, _ = stl["stand"].ray.intersects_location(at, [[0, 1, 0]])
    y = np.sort(hits[:, 1])
    assert np.allclose(y[-2:], [-33.5+60, -25+60], atol=.02)


def test_sits_flat_on_the_bench(step):
    feet = [f for f in step["stand"].faces("<Y").vals() if f.geomType() == "PLANE"]
    boxes = [f.BoundingBox() for f in feet]
    assert all(abs(b.ymin+95) < 1e-6 and abs(b.ymax+95) < 1e-6 for b in boxes)
    assert min(b.xmin for b in boxes) < -80 and max(b.xmax for b in boxes) > 80


@pytest.mark.parametrize("name,contact", [("stand", 2000), ("gauge", 1000)])
def test_prints_without_support(stl, name, contact):
    mesh = stl[name]
    size = mesh.extents
    assert abs(mesh.bounds[0, 2]) < 1e-6 and size[0] < 230 and size[1] < 230 and size[2] < 250
    z, n = mesh.triangles_center[:, 2], mesh.face_normals[:, 2]
    bed = (z < 1e-4) & (n < -.999)
    assert mesh.area_faces[bed].sum() > contact
    # Steeper than 45 degrees and off the bed: only short hole and lettering roofs.
    steep = np.flatnonzero((n < -np.cos(np.radians(44))) & (z > .01))
    if len(steep) == 0:
        return
    patch = mesh.submesh([steep], append=True)
    for island in patch.split(only_watertight=False):
        assert min(island.extents[0], island.extents[1]) < 7.1
        assert island.extents[0] < 4.5, "a bridge or roof spans more than 4.5"


def test_dimensions_file():
    d = json.loads((HERE/"dimensions.json").read_text())
    assert np.allclose(sorted(map(tuple, d["arm_xz"])), HOLES)
    assert d["arm_face_y"] == -25 and d["arm_face"][:2] == [60, 31]
    assert 5.7 <= d["wrist_screw"]["nominal_reach"] <= 7.9


def test_solid_mass_is_reported(step):
    grams = step["stand"].val().Volume()*DENSITY
    assert 120 < grams < 160
