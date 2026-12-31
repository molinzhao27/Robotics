"""Reopen the nominal single-joint project and probe declared bead widths."""
from collections import defaultdict
import json
import sys
import tempfile
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "printing"))
import kobra


def paths(code):
    tracks = defaultdict(list)
    active, kind = None, "Custom"
    z = x = y = 0.
    width = .5
    relative = False
    for line in code.open():
        if line.startswith("EXCLUDE_OBJECT_START "):
            active = line.split()[1][5:].split(".stl")[0]
        elif line.startswith("EXCLUDE_OBJECT_END"):
            active = None
        elif line.startswith(";TYPE:"):
            kind = line[6:].strip()
        elif line.startswith(";Z:"):
            z = float(line[3:])
        elif line.startswith(";WIDTH:"):
            width = float(line[7:])
        elif line.startswith(("M83", "M82")):
            relative = line.startswith("M83")
        elif z and line.startswith(("G2 ", "G3 ", "G91 ")):
            raise ValueError("Unsupported motion")
        elif line.startswith(("G1 ", "G0 ")):
            coords = dict((k, float(v)) for k, v in kobra.COORD.findall(line.split(";")[0]))
            a, b = x, y
            x, y = coords.get("X", a), coords.get("Y", b)
            if active and z and (x, y) != (a, b) and coords.get("E", 0) > 0 and kind not in (
                    "Custom", "Brim"):
                assert relative
                tracks[active].append([z, width, a, b, x, y])
    return tracks


def inspect(tracks, receipt):
    # After rotation to the bed and translation by the exact CAD minima.
    centres = dict(seat=(9.4, 33), body=(8.3, 8.3), cup=(8, 8), rotor=(6.7, 6.7),
                   adapter=(6.6, 6.6), arm=(6.6, 6.6))
    assert tracks.keys() == centres.keys()
    result = {}
    for obj in receipt["objects"]:
        name = obj["name"]
        origin = np.array(obj["bed_from_stl"])[:2, 3] + centres[name]
        segments = np.array(tracks[name])
        vec = segments[:, 4:] - segments[:, 2:4]
        length = np.sum(vec ** 2, axis=1)
        heights = np.unique(segments[:, 0])
        assert len(heights) == receipt["model_layer_counts"][name]

        def gap(offset):
            d = segments[:, 2:4] - origin - offset
            t = np.clip(-np.sum(d * vec, axis=1) / length, 0, 1)
            return np.linalg.norm(d + t[:, None] * vec, axis=1) - segments[:, 1] / 2

        data = dict(layers=len(heights))
        if name != "arm":
            data["min_central_opening_mm"] = round(2 * float(gap(0).min()), 3)
        if name != "cup":
            ears = name in ("seat", "body")
            degrees = [45, 135, 225, 315] if ears else [30, 150, 210, 270, 330]
            a = np.radians(degrees)
            dirs = np.column_stack((-np.sin(a), np.cos(a)))
            radius = 9.6 if ears else 5.1
            data["pin_openings_mm"] = [round(2 * float(gap(radius * u).min()), 3) for u in dirs]
            if name == "seat":
                checks = [gap(8.425 * u) for u in dirs]
                data["missing_web_midpoints_by_corner_mm_z"] = [
                    [float(z) for z in heights if min(dist[segments[:, 0] == z]) > 0]
                    for dist in checks]
        result[name] = data
    return result


if __name__ == "__main__":
    folder = HERE / "plates"
    receipt = json.loads((folder / "joint.json").read_text())
    project = folder / "joint.3mf"
    assert kobra.sha(project) == receipt["project_sha256"]
    with tempfile.TemporaryDirectory() as tmp:
        code, log = kobra.run(Path(tmp), [project])
        report = inspect(paths(code), receipt)
    output = json.dumps(report, indent=2) + "\n"
    (folder / "probe.json").write_text(output)
    print(output)
