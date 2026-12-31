"""Drape, check and export the A Seam knit at one point of the verified path rest>fist.

Run from hands/hand20, about 4 minutes:
    python gloves/balanced/study/deep_grip.py --at .719 --out OUT

A study. It writes only to OUT, adds the pose in this process only, and leaves
the released poses, contacts and defaults alone. Not a print or sewing file.
"""
import argparse
import hashlib
import json
import runpy
import sys
from dataclasses import replace
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE.parents[2]), str(HERE)]
import curl  # noqa: E402
from handcad import balanced as knit, balanced_shape  # noqa: E402
from handcad.export_mesh import write_stl  # noqa: E402
from slim import balanced, profile  # noqa: E402
from slim.reach import get_path, sample  # noqa: E402


def register(s):
    """Name a point of the staged path. Never a blend of the two end poses."""
    name = f"rest>fist@{s:.3f}"
    profile.POSES[name] = sample(get_path("rest", "fist"), s)
    return name


def fit_check(rig, pose, out, *flags):
    """The released fit check, unchanged, on this rig and the study drape."""
    released, argv = (balanced.RIG, knit.drape), sys.argv
    balanced.RIG, knit.drape = rig, lambda r, p: (curl.fit_curl(r, p), None)
    sys.argv = ["fit_check", pose, "--package", "slim", "--cache", str(out / "samples"), *flags]
    try:
        runpy.run_path(str(HERE.parent / "fit_check.py"), run_name="fit_check")
    finally:
        (balanced.RIG, knit.drape), sys.argv = released, argv


def seed(rig, pose, out):
    """Released contact points plus the parts and looms near the knit in this pose."""
    near = out / "near.npz"
    fit_check(replace(rig, contacts=near), pose, out, "--contacts")
    with np.load(rig.contacts) as a, np.load(near) as b:
        points = {k: np.concatenate([d[k] for d in (a, b) if k in d.files]) for k in {*a.files, *b.files}}
    np.savez_compressed(out / "contacts.npz", **points)


def solids(rig, pose):
    """Glove and nails, by the released builders."""
    shape = curl.fit_curl(rig, pose)
    outer = knit.solid(shape.layout.cage, shape.control)
    glove = knit._solid(knit._wrist_cut(knit._sheet(outer, knit._offset(shape, shape.thickness)), rig.hem))
    if not (glove.isValid() and knit._closed(glove)):
        raise ValueError(f"the knit did not close at {pose}")
    skin, F = knit.Skin(shape), rig.sk.frames(pose)
    nails = {f"{d}_nail": knit._nail(skin, d, F[knit.END[d]], rig.sk.lengths(d)[2]) for d in knit.DIGITS}
    return {"glove": glove, **nails}


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--at", type=float, default=.719, help="path position, 0 rest to 1 fist, clean from .20 to .72")
    ap.add_argument("--out", type=Path, required=True)
    a = ap.parse_args()
    a.out.mkdir(parents=True, exist_ok=True)
    pose = register(a.at)
    (a.out / "samples").mkdir(exist_ok=True)
    seed(balanced.RIG, pose, a.out)
    balanced_shape._contacts.cache_clear()
    rig = replace(balanced.RIG, contacts=a.out / "contacts.npz")
    fit_check(rig, pose, a.out, "--json", str(a.out / "fit.json"))
    report = {"pose": pose, "joints_deg": profile.POSES[pose], "profile": rig.name, "study_only": True,
              "wrist_rows": {"palm": list(map(float, rig.palm[0])), "cuff": list(map(float, rig.wrist[0]))},
              "source_sha256": hashlib.sha256((HERE / "curl.py").read_bytes()).hexdigest(), "stl": {}}
    for name, body in solids(rig, pose).items():
        path = a.out / "stl" / f"{name}.stl"
        report["stl"][name] = write_stl(path, body, body.Volume(), not name == "glove", np.eye(4))
        print(name, report["stl"][name]["stl_sha256"][:12], flush=True)
    (a.out / "report.json").write_text(json.dumps(report, indent=1) + "\n")


if __name__ == "__main__":
    main()
