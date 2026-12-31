"""Source checks under pytest. Run this file in FreeCAD Python for real solid controls."""
import hashlib
import json
from pathlib import Path
import struct
import sys
import tempfile
import unittest

HERE = Path(__file__).resolve().parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))
import hand20_freecad as hf


def _stl(path, triangles, volume):
    raw = bytes(80) + struct.pack("<I", len(triangles))
    raw += b"".join(struct.pack("<12fH", 0, 0, 0, *a, *b, *c, 0) for a, b, c in triangles)
    (path / "reference").mkdir()
    (path / "reference/solid.stl").write_bytes(raw)
    return dict(name="solid", stl="reference/solid.stl", stl_sha256=hashlib.sha256(raw).hexdigest(),
                solids=1, volume_mm3=volume, stl_volume_relative_error=0, triangles=len(triangles),
                bounds_mm=[[0, 0, 0], [1, 1, 1]], world_from_stl=[
                    [1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]])


class VolumeInputs(unittest.TestCase):
    def test_previous_receipt_is_still_over_limit(self):
        row = dict(volume_mm3=1312.3190548022492, stl_volume_relative_error=0.0003522543029719216)
        measured = 1317.1669293395207
        delta = abs(measured - hf._legacy_target(row, measured))
        self.assertEqual(delta, 4.385604503345348)
        self.assertGreater(delta, hf.MESH_VOLUME_REL * row["volume_mm3"])

    def test_step_identity_bound_to_native_record(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder)
            step = path / "assembly.step"
            step.write_bytes(b"source")
            digest = hashlib.sha256(step.read_bytes()).hexdigest()
            record = f"mechanism: 1 parts, STEP sha256 {digest}"
            args = (path, dict(step=step.name, variant="mechanism"), [{}])
            self.assertEqual(hf._step_digest(*args, record), digest)
            for stale in ("", record.replace("mechanism", "working"), record + "\n" + record):
                with self.assertRaisesRegex(ValueError, "STEP identity"):
                    hf._step_digest(*args, stale)
            step.write_bytes(b"substitute")
            with self.assertRaisesRegex(ValueError, "STEP identity"):
                hf._step_digest(*args, record)

    def test_registered_volume_and_source_tampering(self):
        o, x, y, z = (0, 0, 0), (1, 0, 0), (0, 1, 0), (0, 0, 1)
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder)
            row = _stl(path, [(o, y, x), (o, x, z), (o, z, y), (x, y, z)], 1 / 6)
            self.assertAlmostEqual(hf._registered_volume(path, row), 1 / 6)
            for key, value in (("triangles", 3), ("volume_mm3", 2), ("stl_volume_relative_error", 0.003),
                               ("bounds_mm", [[1, 0, 0], [2, 1, 1]]), ("stl_sha256", "")):
                with self.subTest(key=key), self.assertRaises(ValueError):
                    hf._registered_volume(path, dict(row, **{key: value}))
            file = path / row["stl"]
            file.write_bytes(b"X" + file.read_bytes()[1:])  # Same triangles and volume, different bytes.
            with self.assertRaisesRegex(ValueError, "digest"):
                hf._registered_volume(path, row)


def native_controls(files):
    """Optionally pass reopened, source and wrong world-space BREPs from a diagnostic extraction."""
    sys.path.append(str(Path(sys.executable).resolve().parent.parent / "lib"))
    import FreeCAD as app
    import Part

    passed = {}

    def reject(case, fn, *args):
        try:
            fn(*args)
        except ValueError as exc:
            passed[case] = str(exc)
        else:
            raise AssertionError(f"accepted {case}")

    box = Part.makeBox(1, 1, 1)
    vertices, facets = box.tessellate(0.005)
    with tempfile.TemporaryDirectory() as folder:
        path = Path(folder)
        row = _stl(path, [[tuple(vertices[i]) for i in f] for f in facets], 1)
        args = (path, row, box, box.copy())
        assert hf._volume_pair(*args, 1)["mesh_delta_mm3"] < 1e-10
        reject("altered_tessellation", hf._volume_pair, *args, 1.002)
        reject("damaged_open_body", hf._brep_pair, Part.makeShell(box.Faces[:-1]), box, row)
        reject("missing_constituent", hf._brep_pair, box, box, dict(row, solids=2))

    def drilled(centres):
        body = Part.makeBox(10, 10, 10)
        for x, y in centres:
            body = body.cut(Part.makeCylinder(1, 12, app.Vector(x, y, -1)))
        return body

    a, b = drilled([(3, 5), (7, 5)]), drilled([(5, 3), (5, 7)])
    assert abs(a.Volume - b.Volume) < 1e-9 and (a.CenterOfGravity - b.CenterOfGravity).Length < 1e-9
    assert (a.BoundBox.Center - b.BoundBox.Center).Length < 1e-9
    reject("equal_volume_changed_bores", hf._brep_pair, a, b, dict(solids=1, volume_mm3=a.Volume))

    if files:
        native, source, wrong = (Part.read(str(Path(name).resolve())) for name in files)
    else:
        native, source, wrong = a, a.copy(), box
    row = dict(solids=1, volume_mm3=source.Volume)
    delta = hf._brep_pair(native, source, row)
    reject("wrong_source_body", hf._brep_pair, native, wrong, row)
    moved = native.copy()
    moved.translate(app.Vector(0.001, 0, 0))
    assert abs(native.Volume - moved.Volume) < hf.VOLUME_ABS
    assert (native.CenterOfGravity - moved.CenterOfGravity).Length < hf.CENTRE_MM
    reject("equal_volume_translation_0.001mm", hf._brep_pair, moved, source, row)
    print(json.dumps(dict(freecad=".".join(app.Version()[:3]), extracted=bool(files),
                          matched=delta, rejected=passed), indent=2))


if __name__ == "__main__":
    # FreeCAD startup clears some names in __main__.
    import test_volume_freecad
    test_volume_freecad.native_controls(sys.argv[1:])
