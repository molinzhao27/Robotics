"""Does a kit still belong to the current Pearl? Run from hands/hand20, on any pair of Pearl exports:

python -m qualification.pearl_nails.current --kit KIT --export NEUTRAL --hero HERO

SAME FILES    nothing changed.
SAME SHAPE    other files, for example with the wrist lip added, but the same nails and fingertips. Keep the kit.
OBSOLETE      a nail or fingertip moved by more than LIMIT. Throw the kit away and make it again.

The fingertips are measured against the kit's own printed parts, so no old export is needed.
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np
import trimesh
from shapely.geometry import Polygon

from qualification.seam_nails import verify as v
from qualification.seam_nails.tools import BACK, DOWEL, DOWEL_DEEP, GAP

from . import film
from .source import DIGITS, pair, sha256
from .tools import Tip, mesh

LIMIT = .05                     # mm. The gauge leaves .25 mm of air, a cut nail may be .3 off
PULL = .1                       # N per 25 mm, for the bent finger


def drift(kit_dir, kit, ex, bent, d):
    """How far one finger of an export is from the kit, in mm."""
    row = kit["nails"][d]
    r, b, tip = film.pattern(ex.nail(d)), film.pattern(bent.nail(d)), Tip(ex.glove(d))
    out = {"cut_line": Polygon(r["cut"]).hausdorff_distance(Polygon(row["flat_outline_mm"])),
           "nail_place": np.abs(np.subtract(r["marks"], [row["cuticle_mark"], row["tip_mark"]])).max()}
    # Inside of the skin against the printed form, away from its rear face and dowel hole.
    fm = v.load(kit_dir / f"stl/pearl_{d}_form.stl")
    foot = Polygon(max(getattr(q := v.section_area(fm, .02), "geoms", [q]), key=lambda g: g.area).exterior).centroid
    fm.apply_transform(np.array(row["finger_from_bed"]["form"]))
    p, _ = trimesh.sample.sample_surface(fm, 3000, seed=4)
    socket = np.hypot(p[:, 0] - foot.x, p[:, 2] + foot.y) < DOWEL / 2 + .3
    p = p[(p[:, 1] > BACK + 1.1) & ~(socket & (p[:, 1] < BACK + DOWEL_DEEP + DOWEL / 2))]
    out["skin_inside"] = trimesh.proximity.closest_point(mesh(tip.inside), p)[1].max()
    # Outside of the skin against the gauge, whose lower face was cut GAP away from it.
    gm = v.load(kit_dir / f"stl/pearl_{d}_gauge.stl").apply_transform(np.array(row["finger_from_bed"]["gauge"]))
    q, face = trimesh.sample.sample_surface(gm, 6000, seed=5)
    near = trimesh.proximity.closest_point(mesh(tip.outside), q)
    along = np.abs((gm.face_normals[face] * (near[0] - q)).sum(1)) > .99 * near[1]      # faces that look straight at the skin
    out["skin_outside"] = np.abs(near[1][along & (near[1] < GAP + .6)] - GAP).max()
    pull = [film.study(r, b)["curled"]["pull_N_per_25mm"]["TPU 0.10"], row["film"]["curled"]["pull_N_per_25mm"]["TPU 0.10"]]
    return {**{k: round(float(x), 3) for k, x in out.items()}, "curled_pull_change_N": round(abs(pull[0] - pull[1]), 2)}


def answer(kit_dir, neutral, hero):
    kit_dir, (ex, bent) = Path(kit_dir), pair(neutral, hero)
    kit = json.loads((kit_dir / "manifest.json").read_text())
    for f, h in kit["files"].items():
        if sha256(kit_dir / f) != h:
            raise ValueError(f"{f} changed after the build")
    if (ex.hashes, bent.hashes) == (kit["source"].get("neutral"), kit["source"].get("hero")):
        return "SAME FILES", {}
    rows = {d: drift(kit_dir, kit, ex, bent, d) for d in DIGITS}
    good = all(x <= (PULL if k.startswith("curled") else LIMIT) for r in rows.values() for k, x in r.items())
    return "SAME SHAPE" if good else "OBSOLETE", rows


if __name__ == "__main__":
    a = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    for k in ("kit", "export", "hero"):
        a.add_argument(f"--{k}", required=True)
    a = a.parse_args()
    word, rows = answer(a.kit, a.export, a.hero)
    print(word)
    for d, r in rows.items():
        print(f"  {d}", r)
    raise SystemExit(word == "OBSOLETE")
