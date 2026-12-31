"""Volume and size of the meshes in an STL or 3MF, to tell whether a sliced
project still holds the shapes the CAD has now."""
from __future__ import annotations

import re
import struct
import zipfile
from pathlib import Path
from xml.etree import ElementTree


def measure(vertices, triangles):
    """(volume in mm3, sorted bounding box sides in mm). Unchanged by a move."""
    volume = 0.0
    for a, b, c in triangles:
        (ax, ay, az), (bx, by, bz), (cx, cy, cz) = vertices[a], vertices[b], vertices[c]
        volume += ax * (by * cz - bz * cy) - ay * (bx * cz - bz * cx) + az * (bx * cy - by * cx)
    used = [vertices[i] for triangle in triangles for i in triangle]
    sides = sorted(max(axis) - min(axis) for axis in zip(*used))
    return abs(volume) / 6, sides


def stl(path: Path):
    data = path.read_bytes()
    count = struct.unpack_from("<I", data, 80)[0] if len(data) >= 84 else -1
    if len(data) == 84 + 50 * count:
        vertices = []
        for i in range(count):
            values = struct.unpack_from("<12f", data, 84 + 50 * i)
            vertices += [values[3:6], values[6:9], values[9:12]]
    else:
        vertices = [tuple(map(float, m)) for m in
                    re.findall(r"vertex\s+(\S+)\s+(\S+)\s+(\S+)", data.decode("ascii", "replace"))]
    if not vertices:
        raise ValueError(f"{path.name}: no triangles")
    return measure(vertices, [(i, i + 1, i + 2) for i in range(0, len(vertices), 3)])


def threemf(path: Path):
    """One entry per mesh object, wherever the project keeps it."""
    found = []
    with zipfile.ZipFile(path) as archive:
        for name in sorted(archive.namelist()):
            if not name.lower().endswith(".model"):
                continue
            for element in ElementTree.fromstring(archive.read(name)).iter():
                if element.tag.rsplit("}", 1)[-1] != "mesh":
                    continue
                vertices, triangles = [], []
                for child in element.iter():
                    tag = child.tag.rsplit("}", 1)[-1]
                    if tag == "vertex":
                        vertices.append(tuple(float(child.get(k)) for k in "xyz"))
                    elif tag == "triangle":
                        triangles.append(tuple(int(child.get(k)) for k in ("v1", "v2", "v3")))
                if triangles:
                    found.append(measure(vertices, triangles))
    return found


def same(a, b) -> bool:
    return (abs(a[0] - b[0]) <= max(0.5, 0.005 * b[0])
            and all(abs(x - y) <= 0.05 for x, y in zip(a[1], b[1])))


def unmatched(project: Path, sources: list[Path]) -> int:
    """Meshes in the project that are none of the source shapes."""
    wanted = [stl(p) for p in sources]
    return sum(not any(same(mesh, shape) for shape in wanted) for mesh in threemf(project))
