"""Geometry in mm. Input is link-local. Output transforms map STL vertices to the bed."""

from dataclasses import dataclass
from itertools import combinations

import manifold3d as mf
import numpy as np
import trimesh
from shapely import MultiPoint, Point

BED, MARGIN, GAP = 260.0, 12.0, 14.0
SPAN = BED - 2 * MARGIN
FIRST, LAYER = 0.2, 0.16
AXES = {s + a: k * v for a, v in zip("xyz", np.eye(3)) for k, s in [(-1, "-"), (1, "+")]}


@dataclass
class Item:
    mesh: trimesh.Trimesh
    matrix: np.ndarray
    info: dict


def choose(mesh, down):
    """Test the six axes and normals of large triangles, rewarding flat contact."""
    normals, areas = mesh.face_normals, mesh.area_faces
    choices = [AXES[down]] if down else list(AXES.values())
    if not down:
        for n in normals[np.argsort(-areas)[:32]]:
            if all(n @ other < 0.999999 for other in choices):
                choices.append(n)
    best = None
    for n in choices:
        t = trimesh.geometry.align_vectors(n, [0, 0, -1])
        vertices = mesh.vertices @ t[:3, :3].T
        w, d, h = np.ptp(vertices, axis=0)
        if max(w, d) > SPAN or h > BED:
            continue
        t[:3, 3] = -vertices.min(axis=0)
        z = vertices[:, 2] + t[2, 3]
        foot = (z[mesh.faces] < 0.002).all(axis=1)
        contact = areas[foot].sum()
        cosine = normals @ n
        risk = (cosine > np.sqrt(0.5)) & ~foot & (z[mesh.faces].mean(axis=1) > FIRST)
        overhang = areas[risk] @ cosine[risk]
        score = (overhang - contact, h)
        if best is None or score < best[0]:
            best = score, t, n, contact, overhang, foot
    if best is None:
        raise ValueError(f"no tested orientation fits {SPAN:g} × {SPAN:g} × {BED:g} mm")
    _, t, n, contact, overhang, foot = best
    placed = mesh.copy().apply_transform(t)
    hull = MultiPoint(placed.triangles[foot, :, :2].reshape(-1, 2)).convex_hull
    stable = hull.contains(Point(placed.center_mass[:2]))
    poor = not stable or contact < max(6, np.prod(placed.extents[:2]) * 0.05)
    return (
        placed,
        t,
        {
            "down_in_stl": n.round(7).tolist(),
            "contact_mm2": round(float(contact), 3),
            "poor_contact": bool(poor),
            "mass_over_contact_hull": stable,
            "steep_underside_xy_mm2": round(float(overhang), 3),
        },
    )


def sections(mesh):
    """Flag isolated starts and narrow regions. This is a geometric screen only."""
    solid = mf.Manifold(mf.Mesh(np.array(mesh.vertices, np.float32), np.array(mesh.faces, np.uint32)))
    if solid.is_empty() or solid.status() != mf.Error.NoError:
        raise ValueError(f"invalid manifold ({solid.status()})")
    zs = np.r_[FIRST / 2, np.arange(FIRST + LAYER / 2, mesh.extents[2], LAYER)]
    thin, islands = {}, []
    prev = None
    for i, z in enumerate(zs):
        section = solid.slice(z)
        if prev is not None:
            for piece in section.decompose():
                if piece.area() > 0.01 and (piece ^ prev).is_empty():
                    islands.append({"z_mm": round(float(z), 3), "xy_box_mm": list(piece.bounds())})
        prev = section
        if i % max(1, len(zs) // 20) and i != len(zs) - 1:
            continue
        for width in (0.42, 0.84):
            r = width / 2
            opened = section.offset(-r, mf.JoinType.Miter).offset(r, mf.JoinType.Miter)
            lost = section - opened
            key = str(width)
            if lost.area() > max(0.05, thin.get(key, {}).get("area_mm2", 0)):
                thin[key] = {
                    "area_mm2": round(lost.area(), 4),
                    "z_mm": round(float(z), 3),
                    "xy_box_mm": list(lost.bounds()),
                }
    return {
        "island_starts": islands,
        "thin_xy_under_mm": thin,
        "first_slice_mm2": round(solid.slice(FIRST / 2).area(), 3),
    }


def prepare(path, record, down=None):
    mesh = trimesh.load_mesh(path)
    if not mesh.is_volume or not np.isfinite(mesh.vertices).all() or mesh.volume <= 0 or mesh.body_count != 1:
        raise ValueError("expected a single watertight, consistently wound STL with positive volume")
    if not np.isclose(mesh.volume, record["volume_mm3"], rtol=0.005, atol=0.001):
        raise ValueError(f"STL volume {mesh.volume:.3f} disagrees with CAD {record['volume_mm3']}")
    placed, t, info = choose(mesh, down)
    info.update(sections(placed))
    info.update(record)
    info.update(
        watertight=bool(mesh.is_watertight),
        shells=int(mesh.body_count),
        volume_stl_mm3=round(float(mesh.volume), 4),
        size_mm=placed.extents.round(4).tolist(),
        support_review=bool(info["island_starts"] or info["steep_underside_xy_mm2"] > 1),
    )
    if not info["first_slice_mm2"]:
        raise ValueError("empty first layer")
    return Item(placed, t, info)


def shelves(items):
    """Pack descending-depth rows, spilling onto another plate as needed."""
    x = y = row = 0
    plate = []
    for item in sorted(items, key=lambda p: (-p.mesh.extents[1], p.info["name"])):
        w, d = item.mesh.extents[:2]
        if x + w > SPAN:
            x, y, row = 0, y + row + GAP, 0
        if y + d > SPAN:
            yield center(plate)
            plate, x, y, row = [], 0, 0, 0
        plate.append((item, np.array([x, y])))
        x += w + GAP
        row = max(row, d)
    if plate:
        yield center(plate)


def gap(boxes):
    # Separating-axis clearance, conservative for diagonally adjacent boxes.
    return min(
        (float(np.maximum(a[0] - b[1], b[0] - a[1]).max()) for a, b in combinations(boxes, 2)), default=None
    )


def center(plate):
    far = np.max([xy + item.mesh.extents[:2] for item, xy in plate], axis=0)
    items = []
    for item, xy in plate:
        offset = np.r_[xy + (BED - far) / 2, 0]
        item.mesh.apply_translation(offset)
        item.matrix[:3, 3] += offset
        item.info.update(bed_from_stl=item.matrix.tolist(), bed_bounds_mm=item.mesh.bounds.round(4).tolist())
        items.append(item)
    boxes = np.array([item.mesh.bounds[:, :2] for item in items])
    clearance = gap(boxes)
    if (
        boxes.min() < MARGIN - 1e-6
        or boxes.max() > BED - MARGIN + 1e-6
        or (clearance is not None and clearance < GAP - 1e-6)
    ):
        raise ValueError("layout violates spacing or margin")
    return items, clearance
