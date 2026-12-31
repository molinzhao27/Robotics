"""Audit declared extrusion beads against the oriented mesh, layer by layer, in mm.

This checks what the slicer asked for. It cannot predict sag, warping, shrinkage or strength.
"""

import re
from collections import defaultdict
from dataclasses import dataclass, field

import manifold3d as mf
import numpy as np
import shapely
from shapely import LineString, Point, Polygon, box, unary_union

WORD = re.compile(r"([XYE])(-?[.0-9]+)")
OVERLAP = 0.30  # a bead may lean this far past the layer below
REACH = 1.0  # longer unsupported reach is listed for review
PAUSE = 3  # layers searched below for the support contact gap
EMPTY = Polygon()


@dataclass
class Layer:
    z: float
    height: float = 0.0
    model: dict = field(default_factory=lambda: defaultdict(list))
    support: list = field(default_factory=list)
    brim: list = field(default_factory=list)


def read(code, names):
    """Return ordered layers of polylines as (width, points). Firmware setup and travel are dropped."""
    layers = {}
    layer = line = None
    name, kind, width, relative, x, y = None, "Custom", 0.42, False, 0.0, 0.0
    with open(code) as source:
        for row in source:
            if row.startswith("EXCLUDE_OBJECT_START "):
                name, line = row.split()[1][5:].split(".stl")[0], None
                if name not in names:
                    raise ValueError(f"unexpected object {name}")
            elif row.startswith("EXCLUDE_OBJECT_END"):
                name = line = None
            elif row.startswith(";TYPE:"):
                kind, line = row[6:].strip(), None
            elif row.startswith(";WIDTH:"):
                width, line = float(row[7:]), None
            elif row.startswith(";Z:"):
                z, line = float(row[3:]), None
                layer = layers.setdefault(z, Layer(z))
            elif row.startswith(";HEIGHT:") and layer and not layer.height:
                layer.height = float(row[8:])
            elif row.startswith(("M82", "M83")):
                relative = row.startswith("M83")
            elif layer and row.startswith(("G2 ", "G3 ", "G91")):
                raise ValueError("unsupported arc or relative motion")
            elif row.startswith(("G1 ", "G0 ")):
                words = {k: float(v) for k, v in WORD.findall(row.split(";")[0])}
                a, b = x, y
                x, y = words.get("X", a), words.get("Y", b)
                if (x, y) == (a, b):
                    continue
                if layer is None or kind == "Custom" or words.get("E", 0) <= 0:
                    line = None
                    continue
                if not relative:
                    raise ValueError("expected M83 relative extrusion")
                if line is None:
                    line = [(a, b)]
                    if kind.startswith("Support"):
                        layer.support.append((width, line))
                    elif kind in ("Brim", "Skirt"):
                        layer.brim.append((width, line))
                    elif name is None:
                        raise ValueError(f"unlabelled {kind} extrusion")
                    else:
                        layer.model[name].append((width, line))
                line.append((x, y))
    return [layers[z] for z in sorted(layers)]


def beads(lines):
    if not lines:
        return EMPTY
    paths = [LineString(p) for _, p in lines]
    return shapely.union_all(shapely.buffer(paths, [w / 2 for w, _ in lines], quad_segs=3))


def pieces(shape, area=0.0):
    return [p for p in shapely.get_parts(shape) if p.geom_type == "Polygon" and p.area > area]


def manifold(mesh):
    solid = mf.Manifold(mf.Mesh(np.array(mesh.vertices, np.float32), np.array(mesh.faces, np.uint32)))
    if solid.is_empty() or solid.status() != mf.Error.NoError:
        raise ValueError(f"invalid manifold ({solid.status()})")
    return solid


def section(solid, z):
    """Slice as shapely geometry with holes and nested islands kept."""
    shapes = []
    for part in solid.slice(z).decompose():
        rings = sorted((Polygon(r) for r in part.to_polygons() if len(r) > 2), key=lambda p: -p.area)
        if rings:
            shapes.append(Polygon(rings[0].exterior, [r.exterior for r in rings[1:]]))
    return unary_union([s if s.is_valid else s.buffer(0) for s in shapes]) if shapes else EMPTY


def inscribed(shape):
    """Diameter and centre of the largest circle inside a polygon."""
    if shape.is_empty:
        return 0.0, None
    ray = shapely.maximum_inscribed_circle(shape, tolerance=0.01)
    return 2 * ray.length, ray.coords[0]


def bores(solid, extents, low=0.8, high=6.0, step=0.8):
    """Find closed holes along bed X and Y. Points are returned in part-minimum coordinates.

    Each record holds the axis, a sample position along it, the (cross, z) centre and the bore diameter.
    """
    found = []
    for axis, turn in (("x", (0, -90, 0)), ("y", (90, 0, 0))):
        along, cross = (0, 1) if axis == "x" else (1, 0)
        turned = solid.rotate(turn)
        # Rotating about Y by -90 maps (x, y, z) to (-z, y, x). About X by 90 maps it to (x, -z, y).
        tracks = []
        for at in np.arange(step / 2, extents[along], step):
            for shape in pieces(section(turned, at)):
                for ring in shape.interiors:
                    hole = Polygon(ring)
                    size, centre = inscribed(hole)
                    if not low <= size <= high or hole.area > 2.2 * np.pi * size**2 / 4:
                        continue
                    c, z = (centre[1], -centre[0]) if axis == "x" else (centre[0], -centre[1])
                    for t in tracks:
                        # A change of diameter starts a new record, as at the end of a stepped pocket.
                        near = abs(t["c"] - c) + abs(t["z"] - z) < 0.25 and at - t["at"][-1] < 1.5 * step
                        if near and abs(t["d"][-1] - size) < 0.2:
                            t["at"].append(at)
                            t["d"].append(size)
                            break
                    else:
                        tracks.append({"c": c, "z": z, "at": [at], "d": [size]})
        for t in tracks:
            found.append(
                {
                    "axis": axis,
                    "along_mm": [round(float(t["at"][0]), 2), round(float(t["at"][-1]), 2)],
                    "samples": t["at"][:: max(1, len(t["at"]) // 4)],
                    "cross_mm": round(float(t["c"]), 3),
                    "z_mm": round(float(t["z"]), 3),
                    "cad_mm": round(float(np.median(t["d"])), 3),
                }
            )
    return found


def probe(bore, origin, layers, solids, supports):
    """Clear circle left on a horizontal bore axis, ignoring sag, and whether support enters it."""
    c = bore["cross_mm"] + origin[1 if bore["axis"] == "x" else 0]
    z0, r = bore["z_mm"], bore["cad_mm"] / 2
    clear, blocked = 2 * r, False
    for at in bore["samples"]:
        p = at + origin[0 if bore["axis"] == "x" else 1]
        for layer, solid, support in zip(layers, solids, supports):
            top, low = layer.z, layer.z - layer.height
            if low > z0 + r or top < z0 - r:
                continue
            dz = max(low - z0, z0 - top, 0)
            ends = [(p, c - r), (p, c + r)] if bore["axis"] == "x" else [(c - r, p), (c + r, p)]
            line = LineString(ends)
            centre = Point(p, c) if bore["axis"] == "x" else Point(c, p)
            hit = line.intersection(solid)
            if not hit.is_empty:
                clear = min(clear, 2 * float(np.hypot(centre.distance(hit), dz)))
            blocked |= not support.is_empty and dz < r / 2 and support.distance(centre) < r / 2
    return {"slicer_clear_mm": round(clear, 3), "support_inside": bool(blocked)}


def reach(piece, base):
    """Farthest point of an unsupported piece from the material below."""
    points = shapely.points(shapely.get_coordinates(shapely.segmentize(piece, 0.3)))
    return float(shapely.distance(points, base).max())


def audit(item, layers):
    """Compare one part's beads with its mesh. Coordinates in the result use the oriented part minimum."""
    name, mesh = item.info["name"], item.mesh
    origin = mesh.bounds[0]
    solid = manifold(mesh.copy().apply_translation(-origin))
    window = box(*mesh.bounds[:, :2].ravel()).buffer(8)
    mine = [layer for layer in layers if layer.model.get(name)]
    if not mine:
        raise ValueError(f"{name}: no model extrusion")
    shapes = [shapely.transform(section(solid, a.z - a.height / 2), lambda v: v + origin[:2]) for a in mine]
    solids = [beads(a.model[name]) for a in mine]
    supports = [beads(a.support).intersection(window) for a in mine]

    def local(shape):
        b = np.array(shape.bounds).reshape(2, 2) - origin[:2]
        return b.round(2).ravel().tolist()

    result = defaultdict(list)
    parent = {}

    def root(k):
        while parent[k] != k:
            k = parent[k]
        return k

    holes = {}
    trapped = scar = 0.0
    previous = []
    for i, (layer, cad, solid_i, sup) in enumerate(zip(mine, shapes, solids, supports)):
        z = round(layer.z, 3)
        # Bead components must join into one body through the layer stack.
        now = pieces(solid_i)
        for j, piece in enumerate(now):
            parent[i, j] = (i, j)
            for k, below in enumerate(previous):
                if piece.intersects(below) and piece.intersection(below).area > 0.02:
                    parent[root((i, j))] = root((i - 1, k))
        previous = now
        # Boundary material that no bead covers, such as a dropped thin wall.
        band = cad.buffer(-0.06) - cad.buffer(-0.45)
        for piece in pieces(band - solid_i.buffer(0.06), 0.03):
            if piece.buffer(-0.04).area > 0.02:
                result["missing"].append({"z_mm": z, "mm2": round(piece.area, 3), "box_mm": local(piece)})
        # Vertical holes and pockets, measured on every layer.
        for part in pieces(cad):
            for ring in part.interiors:
                hole = Polygon(ring)
                nominal, centre = inscribed(hole)
                if not 0.3 < nominal <= 6:
                    continue
                free = pieces(hole - solid_i)
                clear = max((inscribed(p)[0] for p in free), default=0.0)
                key = tuple(np.round(np.array(centre) - origin[:2]).astype(int).tolist())
                row = holes.setdefault(
                    key, {"xy_mm": local(Point(centre))[:2], "layers": 0, "cad_mm": 9.0, "clear_mm": 9.0}
                )
                row["layers"] += 1
                if clear < row["clear_mm"]:
                    row.update(cad_mm=round(nominal, 3), clear_mm=round(clear, 3), z_mm=z)
        # Enclosed support cannot be pulled out sideways.
        inner = unary_union([Polygon(r) for p in pieces(cad) for r in p.interiors]) - solid_i
        trapped += inner.intersection(sup).area * layer.height
        if i == 0:
            continue
        below = solids[i - 1]
        rest = unary_union([below, *supports[max(0, i - PAUSE) : i]])
        if i > 1:
            scar += (solid_i - below.buffer(OVERLAP)).intersection(supports[i - 2]).area
        for piece in pieces(solid_i - rest.buffer(OVERLAP), 0.03):
            far = reach(piece, rest)
            if far > REACH:
                result["overhang"].append(
                    {"z_mm": z, "reach_mm": round(far, 2), "mm2": round(piece.area, 2), "box_mm": local(piece)}
                )
        for piece in now:
            if piece.intersection(rest).area < 0.02:
                result["floating"].append({"z_mm": z, "mm2": round(piece.area, 2), "box_mm": local(piece)})
    horizontal = []
    for bore in bores(solid, mesh.extents):
        bore |= probe(bore, origin, mine, solids, supports)
        del bore["samples"]
        horizontal.append(bore)
    bodies = len({root(k) for k in parent})
    heights = [round(a.z, 3) for a in mine]
    return {
        "layers": len(mine),
        "top_mm": heights[-1],
        "bodies": bodies,
        "first_layer_mm2": round(solids[0].area, 1),
        "floating": result["floating"],
        "missing_edge": result["missing"],
        "overhang": sorted(result["overhang"], key=lambda r: -r["reach_mm"]),
        "vertical_holes": sorted(holes.values(), key=lambda r: r["clear_mm"]),
        "horizontal_bores": horizontal,
        "enclosed_support_mm3": round(trapped, 1),
        "support_scar_mm2": round(scar, 1),
    }
