"""Read configured Kobra X projects back and compare their meshes to each STL."""

import csv
import xml.etree.ElementTree as ET
from pathlib import Path
from zipfile import ZipFile

import numpy as np
import trimesh


def check_projects(root, *, folder="Kobra-X", layouts=None, subset=False):
    """Check what is actually placed on both the build and upgrade plates."""
    from collections import Counter

    from scipy.spatial import cKDTree

    with (root / "print/parts.csv").open() as f:
        expected = Counter({r["part"]: int(r["quantity"]) for r in csv.DictReader(f)})
    if subset:
        # Explicit alternatives only carry a subset of the complete bill.
        assert layouts
        expected = Counter(n for row in layouts.values() for n, _, _ in row)
    actual = Counter()
    checked = set()
    paths = sorted((root / "print" / folder).rglob("*.3mf"))
    if layouts is not None:
        assert {p.stem for p in paths} == set(layouts)
        assert len(paths) == len(layouts)
    for path in paths:
        positions = []
        placed = Counter()
        with ZipFile(path) as z:
            scene = ET.fromstring(z.read("3D/3dmodel.model"))
            assert scene.get("unit", "millimeter") == "millimeter"
            parts = {
                o.get("id"): o.find("{*}components/{*}component")
                for o in scene.findall("{*}resources/{*}object")
            }
            for item in scene.findall("{*}build/{*}item"):
                assert item.get("printable", "1") == "1"
                comp = parts[item.get("objectid")]
                key = next(v.lstrip("/") for k, v in comp.attrib.items() if k.endswith("}path"))
                name = Path(key).stem.rsplit("_", 1)[0]
                placed[name] += 1
                delta = np.zeros(3)
                for stage in (comp, item):
                    transform = np.fromstring(stage.get("transform"), sep=" ").reshape(4, 3)
                    np.testing.assert_allclose(transform[:3], np.eye(3), atol=1e-7)
                    delta += transform[-1]
                source = ET.fromstring(z.read(key))
                part = source.find(f'.//{{*}}object[@id="{comp.get("objectid")}"]/{{*}}mesh')
                vertices = np.array(
                    [[float(v.get(k)) for k in "xyz"] for v in part.find("{*}vertices")]
                )
                pts = vertices + delta
                assert min(pts[:, :2].min(), 260 - pts[:, :2].max()) > 7.95
                assert abs(pts[:, 2].min()) < 0.001
                centre = (pts.max(axis=0) + pts.min(axis=0)) / 2
                positions.append((name, centre[0], centre[1]))
                if (path, key) in checked:
                    continue
                checked.add((path, key))
                faces = np.array(
                    [[int(v.get(k)) for k in ("v1", "v2", "v3")] for v in part.find("{*}triangles")]
                )
                model = trimesh.Trimesh(vertices=pts, faces=faces, process=False)
                stock = trimesh.load_mesh(root / "print/stl" / (name + ".stl"))
                assert model.is_volume and len(faces) == len(stock.faces)
                np.testing.assert_allclose(model.volume, stock.volume, rtol=0.00001)
                # The slicer centres objects and adds the bed translation. Normalise both.
                a = model.vertices - model.bounds.mean(axis=0)
                b = stock.vertices - stock.bounds.mean(axis=0)
                assert cKDTree(a).query(b)[0].max() < 0.001
                assert cKDTree(b).query(a)[0].max() < 0.001
        if layouts is not None:
            assert len(positions) == len(layouts[path.stem])
            for (a, x, y), (b, u, v) in zip(sorted(positions), sorted(layouts[path.stem])):
                assert a == b and abs(x - u) + abs(y - v) < 0.01, (path, a, (x, y), b, (u, v))
        if path.stem == "04_claw_only":
            assert placed == {"36_cradle": 1, "37_hook": 1}
        else:
            actual.update(placed)
    assert actual == expected
