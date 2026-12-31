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


def sample_features():
    """Include published axial dimensions omitted from the packaging profile."""
    drawing = json.loads((HERE.parent / "config" / "actuator-evidence.json").read_text())["drawing_mm"]
    return OEM["features"] | {
        "front_section": {"band": drawing["front_section_range"], "log": "front section"},
        "shoulder_to_rear_seam": {
            "band": drawing["front_shoulder_to_rear_seam"], "log": "shoulder to rear seam"
        },
    }


def limits(name):
    if name == "output_thread_depth":
        return None, "design engagement cap only; no published measured-depth acceptance band (Q9 HOLD)"
    f = OEM["features"][name] if name in OEM["features"] else sample_features()[name]
    if f["band"] is not None:
        return f["band"], "published"
    return [f["nominal"] - f["screen"], f["nominal"] + f["screen"]], "our screen"


def judge(name, value, bound=0.0):
    """ok only when value ± bound lies wholly inside, mismatch when wholly outside."""
    if not math.isfinite(bound) or bound < 0:
        raise ValueError("bound must be finite and non-negative")
    band, basis = limits(name)
    if band is None:
        return {
            "feature": name, "value": value, "limits": None, "basis": basis,
            "engagement_cap_mm": OEM["features"][name]["nominal"], "result": "hold",
        }
    lo, hi = band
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
    """Screen one identified motor. Blank rows and missing bounds stay unresolved."""
    features = sample_features()
    names = {f["log"]: k for k, f in features.items()}
    seen, rows = set(), []
    sample_id = None
    with open(path, newline="") as handle:
        for row in csv.DictReader(handle):
            if row["part_or_interface"] != "sample":
                continue
            readings = [row[f"reading_{i}"].strip() for i in (1, 2, 3)]
            if any(readings):
                current = (row.get("sample_id") or "").strip()
                if not current:
                    raise ValueError(f"{row['quantity']}: sample_id required for recorded motor readings")
                if sample_id is not None and current != sample_id:
                    raise ValueError("Mixed sample_id values: use one measurement log per motor")
                sample_id = current
            name = names.get(row["quantity"])
            if name is None:
                continue
            seen.add(name)
            if row["unit"] != "mm":
                raise ValueError(f"{row['quantity']}: use mm")
            values = [float(value) for value in readings if value]
            if name == "output_thread_depth":
                # A recorded observation is not thread clearance or permission.
                rows.extend(judge(name, v) for v in (values or [None]))
                continue
            if not values or not row["absolute_bound"].strip():
                rows.append({"feature": name, "result": "unread" if not values else "no bound"})
                continue
            bound = float(row["absolute_bound"])
            if not (math.isfinite(bound) and bound >= 0):
                raise ValueError(f"{row['quantity']}: bound must be zero or more")
            rows.extend(judge(name, v, bound) for v in values)
    rows.extend(
        judge(k, None) if k == "output_thread_depth" else {"feature": k, "result": "unread"}
        for k in features if k not in seen
    )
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
    try:
        rows = log(args.log)
    except ValueError as exc:
        parser.error(str(exc))
    for r in rows:
        if r["result"] == "hold":
            value = f"{r['basis']}; cap {r['engagement_cap_mm']:.2f} mm"
            if r.get("value") is not None:
                value = f"recorded {r['value']:.3f} mm; " + value
        else:
            value = "" if r.get("value") is None else f"{r['value']:.3f} in {r['limits']} ({r['basis']})"
        print(f"{r['result']:10} {r['feature']:20} {value}")
    results = {r["result"] for r in rows}
    if "mismatch" in results:
        print("MISMATCH. Stop and resolve the revision.")
        return 1
    if results == {"ok", "hold"}:
        print("Other listed dimensions pass their bands/screens. Output thread remains on Q9 HOLD.")
    else:
        print("INCOMPLETE. The sample is not yet shown to match the drawing; Q9 remains on HOLD.")
    return 2


if __name__ == "__main__":
    raise SystemExit(main())
