"""Slim palm frame as printed: palm side down, 0.42 beads, 0.16 layers.

Geometry only. It finds what a slicer would drop, it is not a slice.
"""
from functools import lru_cache

import numpy as np
import pytest

from slim import palm

trimesh = pytest.importorskip('trimesh')
shapely = pytest.importorskip('shapely')
BEAD, FIRST, LAYER = .42, .20, .16


@lru_cache(maxsize=1)
def frame():
    shape = palm._frame(palm.fixings())
    v, f = shape.tessellate(.02, .15)
    return shape, trimesh.Trimesh([p.toTuple() for p in v], f)


@lru_cache(maxsize=1)
def guard():
    shape = palm._guard()
    v, f = shape.tessellate(.02, .15)
    return shape, trimesh.Trimesh([p.toTuple() for p in v], f)


def section(z, mesh=None):
    mesh = frame()[1] if mesh is None else mesh
    s = mesh.section(plane_origin=(0, 0, z), plane_normal=(0, 0, 1))
    if s is None:
        return shapely.Polygon()
    flat, _ = s.to_2D(to_2D=trimesh.transformations.translation_matrix((0, 0, -z)))
    return shapely.union_all(flat.polygons_full)


def test_bed_contact():
    bottom = frame()[1].bounds[0][2]          # OCC pads boxes around spline faces
    assert bottom == pytest.approx(-15.5, abs=.01)       # level with the arm face, not below
    assert section(bottom + FIRST/2).area > 500


def test_arm_face_is_unchanged():
    shape, _ = frame()
    face = min(shape.Faces(), key=lambda f: f.Center().y)
    b = face.BoundingBox()
    assert np.allclose([b.xmin, b.xmax, b.ymin, b.zmin, b.zmax], [-30, 30, -25, -15.5, 15.5], atol=.01)
    assert face.outerWire().Length() == pytest.approx(2*(46 + 17) + 2*np.pi*7, abs=.02)


def test_no_wall_under_one_bead():
    (_, _, low), (_, _, high) = frame()[1].bounds
    found = []
    for z in np.arange(low + FIRST + LAYER/2, high, LAYER):
        P = section(z)
        thin = P.difference(P.buffer(-BEAD/2, quad_segs=8).buffer(BEAD/2 + .005, quad_segs=8))
        found += [(round(float(z), 2), round(g.area, 2), g.centroid.coords[0])
                  for g in getattr(thin, 'geoms', [thin]) if g.area > .12]
    # One layer at the upper edge of the thumb land, which is dressed flat anyway.
    assert len(found) <= 1 and all(a < .4 for _, a, _ in found), found


def test_guard_no_wall_under_one_bead():
    """Guard prints +Z down. Every layer keeps >= 1 bead around all countersinks."""
    _, mesh = guard()
    (_, _, low), (_, _, high) = mesh.bounds
    assert high == pytest.approx(palm.GUARD_Z + palm.GUARD_T, abs=.01)
    zs = [high - FIRST/2, *np.arange(high - FIRST - LAYER/2, low, -LAYER)]
    found = []
    for z in zs:
        P = section(z, mesh)
        thin = P.difference(P.buffer(-BEAD/2, quad_segs=8).buffer(BEAD/2 + .005, quad_segs=8))
        found += [(round(float(z), 2), round(g.area, 2), g.centroid.coords[0])
                  for g in getattr(thin, 'geoms', [thin]) if g.area > .12]
    assert not found, found
