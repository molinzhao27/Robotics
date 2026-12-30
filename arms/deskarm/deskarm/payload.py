"""Measure Talon's sensitivity to payload and pad friction in MuJoCo.

Every trial closes on, carries and releases a free 24 mm cube. The simulated
force clamps are design assumptions. No physical rating is derived here.
"""

import hashlib
import json
from concurrent.futures import ProcessPoolExecutor
from itertools import product

from .geometry import ROOT
from .plant import Plant
from .reach import exercise
from .settings import CAP, XML

# Keep a fixed grid rather than assuming failures are monotonic with mass.
LOADS = (7, 10, 15, 20, 25, 30, 40, 50, 60, 75, 100, 125, 150, 200)
RADII = ((300, 0), (400, 0), (450, 0), (500, 20))
FRICTION = (0.65, 1.15)
BEARING = 60.0


def run_series(args):
    (radius, lean), mu, outward = args
    plant = Plant(audit=True)
    result = []
    for grams in LOADS:
        row = exercise(plant, radius, BEARING, lean, mass=grams, outward=outward, friction=mu)
        row["pad_friction"] = mu
        result.append(row)
    return result


def report(rows):
    out = []
    for radius, lean in RADII:
        for mu in FRICTION:
            sample = [r for r in rows if r["radius_mm"] == radius and r["pad_friction"] == mu]
            passed = []
            failed = []
            for g in LOADS:
                tests = [r for r in sample if r["object_g"] == g]
                assert {r["outward"] for r in tests} == {True, False} and len(tests) == 2
                (passed if all(r["success"] for r in tests) else failed).append(g)
            out.append(
                dict(
                    radius_mm=radius,
                    lean_deg=lean,
                    pad_friction=mu,
                    both_passed_g=passed,
                    one_or_more_failed_g=failed,
                )
            )
    return out


def main():
    with ProcessPoolExecutor(max_workers=4) as pool:
        series = pool.map(run_series, product(RADII, FRICTION, (False, True)))
        trials = [r for group in series for r in group]
    summary = report(trials)
    result = dict(
        description="Free 24 mm cube, 300 mm home radius, 60 degree yaw. No hardware validation or electrical, thermal, or structural simulation.",
        xml_sha256=hashlib.sha256(XML.read_bytes()).hexdigest(),
        torque_limits_nm=CAP.tolist(),
        summary=summary,
        trials=trials,
    )
    dest = ROOT / "sim/payload.json"
    dest.write_text(json.dumps(result, indent=2) + "\n")
    print(len(trials), "transfers in simulation")
    for item in summary:
        print(item)


if __name__ == "__main__":
    main()
