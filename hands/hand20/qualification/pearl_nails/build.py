"""Build the Pearl nail kit from the locked pair of Pearl exports. Run from hands/hand20:

python -m qualification.pearl_nails.build --export NEUTRAL --hero HERO --out OUT

Other exports are refused. `--relock COMMIT` first writes a new lock.json for them.
"""
from __future__ import annotations

import argparse
import json
import math
from pathlib import Path

import numpy as np
import trimesh
from shapely.geometry import LineString, Polygon, box

from qualification.seam_nails import tools as shared

from . import film, sheets, tools
from .source import DIGITS, LETTER, STAMP, locked_pair, sha256, write_lock

PRINT = {"printer": "Anycubic Kobra X, 0.4 mm nozzle", "material": "PETG, any colour but white",
         "layer_mm": .16, "first_layer_mm": .20, "walls": 3, "infill": "20% gyroid",
         "supports": False, "scale": "100%", "orientation": "as exported, bed at z = 0"}
SAFETY = 3.                     # trial weight over the largest calculated pull


def thin(p, tol=.01):
    return np.array(Polygon(p).simplify(tol).exterior.coords)[:-1].round(3).tolist()


def cut_at(m: trimesh.Trimesh, x):
    """Closed outlines of a cut along the finger, as (y, z)."""
    s = m.section(plane_origin=[x, 0, 0], plane_normal=[1, 0, 0])
    return [thin(q[:, 1:]) for q in s.discrete if len(q) > 3 and Polygon(q[:, 1:]).area > .3] if s else []


def plan_view(tip, rim):
    marks = [m[:2].round(3).tolist() for m in tools.centre(film.fine(rim))]
    finger = shared.area(tip.outside.project()).intersection(box(-40, rim[:, 1].min() - 6, 40, 60))
    return {"finger": thin(finger.exterior.coords[:-1]), "nail": thin(rim[:, :2]), "marks": marks}


def beside(plan):
    """Skin seen from above to the left and right of the nail, at half its length."""
    n, f = Polygon(plan["nail"]), Polygon(plan["finger"])
    y = .5 * (n.bounds[1] + n.bounds[3])
    a, b = (LineString([(-40, y), (40, y)]).intersection(q).bounds for q in (n, f))
    return [round(a[0] - b[0], 2), round(b[2] - a[2], 2)]


def build(export, hero, out, papers=("a4", "letter")):
    (ex, bent, lock), out = locked_pair(export, hero), Path(out)
    if out.exists() and any(out.iterdir()):
        raise ValueError(f"{out} is not empty. An old kit must not be mixed with a new one")
    (out / "stl").mkdir(parents=True, exist_ok=True)
    rows, files, section = {}, [], None
    for d in DIGITS:
        r, b = film.pattern(ex.nail(d)), film.pattern(bent.nail(d))
        tip = tools.Tip(ex.glove(d))
        body = tools.form(tip, LETTER[d])
        block, info = tools.gauge(tip, r["rim"], LETTER[d])
        flipped, on_finger = tools.gauge_print(block)
        for kind, m in (("form", body), ("gauge", flipped)):
            name = f"stl/pearl_{d}_{kind}.stl"
            tools.mesh(m).export(out / name)
            files.append(name)
        c, plan = r["marks"], plan_view(tip, r["rim"])
        rows[d] = {
            "letter": LETTER[d], "flat_mm": np.ptp(r["cut"], 0).round(2).tolist(),
            "on_finger_mm": np.ptp(r["rim"][:, :2], 0).round(2).tolist(),
            "front_edge_to_tip_mm": round(tip.apex - float(r["rim"][:, 1].max()), 2),
            "skin_beside_nail_mm": beside(plan),
            "cut_line_smoothing_mm": round(r["shift"], 3),
            "film": film.study(r, b),
            "cuticle_mark": c[0].round(3).tolist(), "tip_mark": c[1].round(3).tolist(), "gauge": info,
            "finger_from_bed": {"form": tools.FORM_BACK.round(6).tolist(), "gauge": on_finger.round(6).tolist()},
            "plan": plan, "flat_marks_mm": np.round(r["flat_marks"], 3).tolist(), "flat_outline_mm": r["cut"].round(4).tolist()}
        if d == "middle":
            # Just off the centre, so the cut misses the notches and shows both gauge bars.
            x = float(c[0][0]) - 1.2
            section = {k: cut_at(m, x) for k, m in (
                ("skin", tools.mesh(tip.knit)), ("form", tools.mesh(body.transform(tools.FORM_BACK[:3]))),
                ("gauge", tools.mesh(block)), ("nail", ex.nail(d)))}
    pull = max(max(r["film"][k]["pull_N_per_25mm"]["TPU 0.10"] for k in ("placed", "curled")) for r in rows.values())
    grams = max(200, 50 * math.ceil(SAFETY * pull / 9.81 * 1000 / 50))
    stretch = max(r["film"]["curled"]["stretch_peak_pct"] for r in rows.values())
    side, front = rows["middle"]["skin_beside_nail_mm"], rows["middle"]["front_edge_to_tip_mm"]
    doc = {"schema": "hand20-pearl-nails/1", "units": "mm", "hand": "right",
           "status": f"{STAMP}. Calculated, nothing printed, cut or stuck yet",
           "make_again_when": "qualification.pearl_nails.current says OBSOLETE for the current Pearl exports",
           "source": lock,
           "print": {**PRINT, "trial_first": ["stl/pearl_middle_form.stl", "stl/pearl_middle_gauge.stl"]},
           "trial": {"weight_g": grams, "margin": round(grams * .00981 / pull, 1), "largest_pull_N_per_25mm": pull,
                     "pull_to_mm": float(math.ceil(50 * (1 + stretch / 100))),
                     "side_range_mm": [round(max(min(side) - .8, .8), 1), round(max(side) + .8, 1)],
                     "front_range_mm": [.2, round(front + .6, 1)]},
           "nails": rows, "section": section}
    drawn = sheets.pages(doc)
    for k, name in enumerate(("cut", "place", "trial", "study")):
        (out / f"page{k + 1}_{name}.svg").write_text(sheets.svg(drawn[k]))
        files.append(f"page{k + 1}_{name}.svg")
    (out / "nails_cut_only.svg").write_text(sheets.cut_svg({d: np.array(r["flat_outline_mm"]) for d, r in rows.items()}))
    files.append("nails_cut_only.svg")
    for p in papers:
        sheets.pdf(out / f"pearl_nails_{p}.pdf", drawn, p)
        files.append(f"pearl_nails_{p}.pdf")
    doc["files"] = {f: sha256(out / f) for f in sorted(files)}
    (out / "manifest.json").write_text(json.dumps(doc, indent=1) + "\n")
    names = sorted([*files, "manifest.json"])
    (out / "SHA256SUMS").write_text("".join(f"{sha256(out / f)}  {f}\n" for f in names))
    return doc


if __name__ == "__main__":
    a = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    a.add_argument("--export", required=True)
    a.add_argument("--hero", required=True)
    a.add_argument("--out", required=True)
    a.add_argument("--relock", metavar="COMMIT", help="accept these exports as the new source, made from COMMIT")
    a = a.parse_args()
    if a.relock:
        write_lock(a.relock, a.export, a.hero)
    for d, r in build(a.export, a.hero, a.out)["nails"].items():
        print(d, {k: v for k, v in r.items() if k not in ("flat_outline_mm", "finger_from_bed", "plan")})
