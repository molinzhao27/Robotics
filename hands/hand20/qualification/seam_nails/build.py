"""Build the film nail kit. Run from hands/hand20:

python -m qualification.seam_nails.build --export NEUTRAL_EXPORT --out OUT
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np
from shapely.geometry import Polygon

from . import plates, sheets, tools
from .flatten import cut_line, flat_nail
from .source import DIGITS, GLOVE_SHA, LETTER, MANIFEST_SHA, NAIL_SHA, PROVISIONAL, REVISION, UNPOWERED, Export, sha256

PRINT = {"printer": "Anycubic Kobra X, 0.4 mm nozzle", "material": "PETG, any colour but white",
         "layer_mm": .16, "first_layer_mm": .20, "walls": 3, "infill": "20% gyroid",
         "supports": False, "scale": "100%", "orientation": "as exported, bed at z = 0"}


def bow(r):
    """How far the nail's middle line, cuticle to tip, departs from a straight line."""
    a, b = tools.centre(r["rim"])
    p = r["xyz"]
    q = p[np.abs(p[:, 0] - np.interp(p[:, 1], [a[1], b[1]], [a[0], b[0]])) < .35]
    return float(np.ptp(q[:, 2] - np.polyval(np.polyfit(q[:, 1], q[:, 2], 1), q[:, 1])))


def flat_marks(r, cut):
    """Where the gauge's cuticle and tip notches meet the flat nail, in cut line coordinates.

    Smoothing and centring the cut line moves it, so the two outlines are matched by their middles.
    """
    y = r["rim"][:, 1]
    move = np.subtract(Polygon(cut).centroid.coords[0], Polygon(r["flat"]).centroid.coords[0])
    return np.array([r["flat"][np.abs(y - end) < .25].mean(0) + move for end in (y.min(), y.max())])


def build(export, out, papers=("a4", "letter")):
    ex, out = Export(export), Path(out)
    (out / "stl").mkdir(parents=True, exist_ok=True)
    flats, marks, rows, files = {}, {}, {}, []
    for d in DIGITS:
        r = flat_nail(ex.nail(d))
        tip = tools.Tip(ex.glove(d))
        flats[d], shift = cut_line(r["flat"])
        marks[d] = flat_marks(r, flats[d])
        body = tools.form(tip, LETTER[d])
        block, info = tools.gauge(tip, r["rim"], LETTER[d])
        block, on_finger = tools.gauge_print(block)
        for kind, m in (("form", body), ("gauge", block)):
            name = f"stl/{d}_{kind}.stl"
            tools.mesh(m).export(out / name)
            files.append(name)
        c = tools.centre(r["rim"])
        rows[d] = {
            "flat_width_mm": round(float(np.ptp(flats[d][:, 0])), 2),
            "flat_length_mm": round(float(np.ptp(flats[d][:, 1])), 2),
            "width_on_finger_mm": round(float(np.ptp(r["rim"][:, 0])), 2),
            "length_on_finger_mm": round(float(np.ptp(r["rim"][:, 1])), 2),
            "front_edge_to_glove_tip_mm": round(tip.apex - float(r["rim"][:, 1].max()), 2),
            "cut_line_smoothing_mm": round(shift, 3),
            "film_stretch_max_pct": round(100 * r["stretch_max"], 2),
            "film_squeeze_max_pct": round(100 * r["squeeze_max"], 2),
            "middle_line_bow_mm": round(bow(r), 2),
            "cuticle_mark": c[0].round(3).tolist(), "tip_mark": c[1].round(3).tolist(),
            "flat_marks_mm": marks[d].round(4).tolist(),
            "gauge": info,
            "finger_from_bed": {"form": tools.FORM_BACK.round(6).tolist(), "gauge": on_finger.round(6).tolist()},
            "flat_outline_mm": flats[d].round(4).tolist()}
    note = [f"Made from Seam export {REVISION}, balanced_glove {GLOVE_SHA[:16]} and its five nails, neutral pose.",
            "The shape is calculated, not yet tried on fabric."]
    (out / "nails_true_size.svg").write_text(sheets.svg(flats, note, marks))
    (out / "nails_cut_only.svg").write_text(sheets.cut_svg(flats))
    files += ["nails_true_size.svg", "nails_cut_only.svg"]
    for p in papers:
        sheets.pdf(out / f"nails_{p}.pdf", flats, note, p, marks=marks)
        files.append(f"nails_{p}.pdf")
    for name in plates.PLATES:
        plates.write(out / f"{name}.3mf", out / "stl", name)
        files.append(f"{name}.3mf")
    doc = {"schema": "hand20-seam-nails/1", "units": "mm", "hand": "right",
           "status": PROVISIONAL, "use": UNPOWERED,
           "make_again_when": "the Seam export has any other balanced_glove or nail file than the ones below",
           "source": {"revision": REVISION, "released_export": False, "manifests": MANIFEST_SHA, "balanced_glove": GLOVE_SHA, "nails": NAIL_SHA,
                      "skeleton_sha256": ex.manifest["skeleton_sha256"], "pose": "neutral"},
           "print": PRINT,
           "design": {k.lower() + "_mm": getattr(tools, k) for k in ("DOWEL", "DOWEL_DEEP", "GAP", "WINDOW", "WALL", "BAR")},
           "nails": rows, "files": {f: sha256(out / f) for f in sorted(files)}}
    (out / "manifest.json").write_text(json.dumps(doc, indent=1) + "\n")
    return doc


if __name__ == "__main__":
    a = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    a.add_argument("--export", required=True)
    a.add_argument("--out", required=True)
    a = a.parse_args()
    for d, r in build(a.export, a.out)["nails"].items():
        print(d, {k: v for k, v in r.items() if k not in ("flat_outline_mm", "finger_from_bed")})
