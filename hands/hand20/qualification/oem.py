"""Compare a kit profile or a measurement log with the published J1506 outline.

A match means the numbers agree with the drawing. It never means a drive fits.
    python oem.py profile.json
    python oem.py --log measurements.csv
"""

import argparse
import csv
import json
import math
from pathlib import Path

HERE = Path(__file__).resolve().parent
OEM = json.loads((HERE / "oem.json").read_text())
OMITTED = [
    "rounded ear outline (02 uses a solid 16 x 16 square)",
    "four ear holes and their clocking",
    "five output holes, blank station and depth",
    "output projection and centre recess",
    "leads and the 3.15 rear reserve",
]


def limits(name):
    f = OEM["features"][name]
    if f["band"] is not None:
        return f["band"], "published"
    return [f["nominal"] - f["screen"], f["nominal"] + f["screen"]], "our screen"


def judge(name, value, bound=0.0):
    """ok only when value ± bound lies wholly inside, mismatch when wholly outside."""
    (lo, hi), basis = limits(name)
    row = {"feature": name, "value": value, "limits": [round(lo, 6), round(hi, 6)], "basis": basis}
    if not math.isfinite(value) or value + bound < lo - 1e-9 or value - bound > hi + 1e-9:
        return row | {"result": "mismatch"}
    inside = value - bound >= lo - 1e-9 and value + bound <= hi + 1e-9
    return row | {"result": "ok" if inside else "unresolved"}


def profile(p):
    near, far = p["ear_band_from_output_mm"]
    values = {
        "barrel_diameter": [p["diameter_mm"]],
        "length": [p["length_mm"]],
        "ear_near": [near],
        "ear_far": [far],
        "ear_span": p["ear_box_mm"],
    }
    if p["stator_witness_pcd_mm"] is not None:
        values["ear_pcd"] = [p["stator_witness_pcd_mm"]]
    rows = [judge(k, v) for k, many in values.items() for v in many]
    if "ear_pcd" not in values:
        rows.append({"feature": "ear_pcd", "value": None, "result": "omitted"})
    bad = [r["feature"] for r in rows if r["result"] == "mismatch"]
    return {
        "reference": OEM["part"],
        "profile_vs_drawing": "mismatch" if bad else "nominal match",
        "mismatched": bad,
        "features": rows,
        "dummy_does_not_represent": OMITTED,
        "hardware_fit": "unverified",
    }


def text(result):
    if result["mismatched"]:
        return "NOT J1506. Profile disagrees with the drawing on " + ", ".join(result["mismatched"])
    return "Profile matches published J1506 nominals. Hole patterns not represented, hardware fit unverified"


def log(path):
    """Read every sample row. Blank rows and missing bounds stay unresolved."""
    names = {f["log"]: k for k, f in OEM["features"].items()}
    seen, rows = set(), []
    with open(path, newline="") as handle:
        for row in csv.DictReader(handle):
            name = names.get(row["quantity"])
            if row["part_or_interface"] != "sample" or name is None:
                continue
            seen.add(name)
            if row["unit"] != "mm":
                raise ValueError(f"{row['quantity']}: use mm")
            values = [float(row[f"reading_{i}"]) for i in (1, 2, 3) if row[f"reading_{i}"].strip()]
            if not values or not row["absolute_bound"].strip():
                rows.append({"feature": name, "result": "unread" if not values else "no bound"})
                continue
            bound = float(row["absolute_bound"])
            if not (math.isfinite(bound) and bound >= 0):
                raise ValueError(f"{row['quantity']}: bound must be zero or more")
            rows.extend(judge(name, v, bound) for v in values)
    rows.extend({"feature": k, "result": "unread"} for k in OEM["features"] if k not in seen)
    return rows


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("profile", type=Path, nargs="?", default=HERE / "profile.json")
    parser.add_argument("--log", type=Path, help="Judge the sample rows of a measurement log")
    args = parser.parse_args()
    if not args.log:
        result = profile(json.loads(args.profile.read_text()))
        print(text(result))
        return int(bool(result["mismatched"]))
    rows = log(args.log)
    for r in rows:
        value = "" if r.get("value") is None else f"{r['value']:.3f} in {r['limits']} ({r['basis']})"
        print(f"{r['result']:10} {r['feature']:20} {value}")
    results = {r["result"] for r in rows}
    if "mismatch" in results:
        print("MISMATCH. Stop and resolve the revision.")
        return 1
    if results != {"ok"}:
        print("INCOMPLETE. The sample is not yet shown to match the drawing.")
        return 2
    print("Listed dimensions match. Clocking, runout, leads and loads need their own checks.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
