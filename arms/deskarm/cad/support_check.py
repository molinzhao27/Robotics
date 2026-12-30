"""Check the sliced underside of each Talon snap against the actual support paths.

Only the thick, circular underside of the two-sided detent starts in free
space on these parts. Do not silently accept islands elsewhere. Reopen the
configured projects and inspect temporary toolpaths without sending a print.
"""

import hashlib
import json
import re
import shutil
from collections import defaultdict
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np

from deskarm.geometry import ROOT

from .dynamics import mesh
from .plates import LAYOUTS, place

SNAPS = ("00g_tip_fit", "36_cradle", "37_hook")
PROJECTS = ("00_tip_fit", "04_black_claw", "upgrade/04_claw_only")


def check_path(lines, targets):
    """Find the dense interface under each centre, including the top Z and air gap."""
    xy = np.zeros(2)
    z = 0.0
    kind = ""
    paths = {n: defaultdict(list) for n in targets}
    coord = re.compile(r"([XYE])(-?[.0-9]+)")
    for line in lines:
        if line.startswith(";Z:"):
            z = float(line[3:])
        elif line.startswith(";TYPE:"):
            kind = line.strip()[6:]
        if not line.startswith(("G1 ", "G2 ", "G3 ")):
            continue
        word = {k: float(v) for k, v in coord.findall(line.split(";")[0])}
        a = xy
        xy = np.array([word.get(k, a[i]) for i, k in enumerate("XY")])
        if word.get("E", 0) <= 0:
            continue
        for key, centre in targets.items():
            if abs(z - centre[2]) > 0.85:
                continue
            u = xy - a
            if u @ u < 1e-12:
                continue
            d = np.linalg.norm(a - centre[:2] + u * np.clip((centre[:2] - a) @ u / (u @ u), 0, 1))
            if d < 1.22:
                paths[key][z].append((kind, float(d)))
    result = {}
    for n, c in targets.items():
        contacts = [
            z
            for z, tracks in paths[n].items()
            if z <= c[2]
            and sum(k == "Support interface" for k, d in tracks) >= 3
            and min(d for k, d in tracks if k == "Support interface") < 0.32
        ]
        starts = [z for z, tracks in paths[n].items() if any(k.endswith("wall") for k, d in tracks)]
        if not contacts or not starts or not 0.18 <= min(starts) - max(contacts) <= 0.46:
            raise ValueError(f"No close support under {n} at {c}")
        result[n] = dict(
            support_top_mm=round(max(contacts), 3),
            first_plastic_top_mm=round(min(starts), 3),
            nominal_air_gap_mm=round(min(starts) - max(contacts) - 0.2, 3),
        )
    return result


def verify(starts):
    from scripts.kobra_projects import run

    if set(starts) != set(SNAPS):
        raise ValueError(f"Unexpected unsupported regions: {starts}")
    checks = {}
    meshes = {f.stem: mesh(str(f.relative_to(ROOT))) for f in (ROOT / "print/stl").glob("*.stl")}
    for name in PROJECTS:
        project = ROOT / "print/Kobra-X" / (name + ".3mf")
        targets = {
            n: np.array([x, y, 0.0]) + starts[n]
            for n, x, y in place(LAYOUTS[project.stem], meshes)
            if n in starts
        }
        assert set(targets) == set(SNAPS[:1] if name.startswith("00") else SNAPS[1:])
        with TemporaryDirectory(prefix="talon-support-") as tmp:
            folder = Path(tmp)
            shutil.copyfile(project, folder / project.name)
            run(folder, ["--slice", "0", project.name])
            with (folder / "plate_1.gcode").open() as fd:
                data = check_path(fd, targets)
            checks[name] = dict(sha256=hashlib.sha256(project.read_bytes()).hexdigest(), snaps=data)
    (ROOT / "sim/supports.json").write_text(json.dumps(checks, indent=2) + "\n")
    print("Checked all five snap starts in the fit, full wrist and claw-only slicer projects.")
