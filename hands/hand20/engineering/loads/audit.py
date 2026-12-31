"""Tie the saved loads and simulation to one strict export, and show what they omit.

python -m engineering.loads.audit --manifest DIR/manifest.json

Compares the B-rep ledger with the STL-derived simulation inertias, lists
hardware and records source digests. Added harness masses are hypothetical.
"""
import argparse
from collections import Counter
from hashlib import sha256
import json
from pathlib import Path

import numpy as np

from handcad import skeleton as sk
from . import masses, statics

ROOT = Path(sk.__file__).resolve().parents[1]
HERE = Path(__file__).resolve().parent
SOURCES = ("handcad/__init__.py", "handcad/assembly.py", "handcad/core.py", "handcad/drives.py",
           "handcad/electronics.py", "handcad/fingers.py", "handcad/mounts.py", "handcad/palm.py",
           "handcad/skeleton.py", "handcad/thumb.py", "handcad/transmission.py",
           "config/skeleton.json", "config/actuator-evidence.json")


def digest(path):
    return sha256(Path(path).read_bytes()).hexdigest()


def source_hashes():
    return {name: digest(ROOT / name) for name in SOURCES}


def ceilings(links, rotors, pads):
    """Lowest rated-torque tip force and largest distal gravity demand."""
    rows = list(statics.evaluate(links, rotors, pads))
    tip = min((r for t, r in rows if t == "forces" and r["contact"] == "tip"), key=lambda r: r["worst_rated_N"])
    grav = max((r for t, r in rows if t == "bearings"), key=lambda r: r["worst_gravity_Nm"])
    wrist = max((r for t, r in rows if t == "wrist"), key=lambda r: r["mount_worst_Nm"])
    return dict(mass_g=round(1000*sum(m for m, _ in links.values()), 3),
                min_tip_N=round(tip["worst_rated_N"], 4), pose=tip["pose"], joint=tip["worst_rated_joint"],
                max_gravity_Nm=round(grav["worst_gravity_Nm"], 5), gravity_joint=grav["joint"],
                mount_Nm=round(wrist["mount_worst_Nm"], 4), mount_pose=wrist["pose"])


def audit(manifest, ledger, inertials):
    import csv

    data = json.loads(manifest.read_text())
    if data["errors"] or data["diagnostic"] or data["pose"] != "neutral" or data["variant"] != "mechanism":
        raise ValueError("Expected a strict neutral mechanism export")
    parts = {p["name"]: p for p in data["parts"]}
    kept = {n for n, p in parts.items() if p["process"] != "reference" or p["group"] == "drive"}
    with ledger.open() as f:
        rows = {r["name"]: r for r in csv.DictReader(f)}
    if set(rows) != kept:
        raise ValueError(f"Ledger differs from export: {sorted(set(rows) ^ kept)}")
    volume = max(abs(float(r["volume_mm3"]) / parts[n]["volume_mm3"] - 1) for n, r in rows.items())
    sim = json.loads(inertials.read_text())
    if sim["info"]["manifest_sha256"] != digest(manifest):
        raise ValueError("Inertials came from another export")
    links, rotors = masses.read(ledger)
    dm = max(abs(links[k][0] - v["mass"]) for k, v in sim["links"].items())
    dc = max(np.linalg.norm(links[k][1] - v["pos"]) for k, v in sim["links"].items())
    # The ledger and exporter use different volume integration tolerances.
    if volume > 1e-5 or dm > 1e-7 or dc > 5e-5:
        raise ValueError(f"Ledger and simulation disagree: {volume=}, {dm=} kg, {dc=} m")

    screws = [p for n, p in parts.items() if n.endswith("_screw") or "_screw_" in n]
    inserts = [p for n, p in parts.items() if n.endswith("_insert")]
    bought = [p for p in parts.values() if p["process"] == "buy"]
    omitted = [p for n, p in parts.items() if n not in kept]
    frames, scenarios = sk.frames(), {"as modelled": ceilings(links, rotors, ledger.with_name("pads.json"))}
    for rho in (1.5, 3.0):
        heavier = {}
        for link, (m, c) in links.items():
            extra = [(p["volume_mm3"]*rho*1e-6, np.linalg.solve(frames[link], [*p["center_mm"], 1])[:3]*.001)
                     for p in omitted if p["link"] == link]
            total = m + sum(e for e, _ in extra)
            heavier[link] = total, (m*c + sum(e*x for e, x in extra)) / total
        scenarios[f"omitted envelopes filled at {rho} g/cm3 (hypothetical)"] = ceilings(
            heavier, rotors, ledger.with_name("pads.json"))
    return dict(
        schema="hand20.loads_audit.v1",
        manifest_sha256=digest(manifest), skeleton_sha256=data["skeleton_sha256"], versions=data["versions"],
        source_sha256=source_hashes(), masses_sha256=digest(ledger), inertials_sha256=digest(inertials),
        export=dict(parts=len(parts), solids=sum(p["solids"] for p in parts.values()),
                    by_group=dict(Counter(p["group"] for p in parts.values())), ledger_parts=len(rows)),
        ledger_vs_simulation=dict(max_link_mass_g=dm*1000, max_link_centre_mm=dc*1000,
                                  max_relative_volume=volume),
        link_mass_g={k: round(m*1000, 4) for k, (m, _) in links.items()},
        hardware=dict(screws=len(screws), inserts=len(inserts), purchased_records=len(bought),
                      screws_by_size=dict(sorted(Counter(f"{p['meta']['thread']} x {p['meta']['length_mm']:g}, "
                                                         f"{p['sku'] or 'no SKU'}" for p in screws).items())),
                      inserts_by_sku=dict(sorted(Counter(p["sku"] for p in inserts).items())),
                      screws_without_sku=sum(p["sku"] is None for p in screws)),
        omitted=dict(records=len(omitted), volume_mm3=round(sum(p["volume_mm3"] for p in omitted), 1),
                     by_role={r: dict(n=sum(p["meta"].get("role") == r for p in omitted),
                                      volume_mm3=round(sum(p["volume_mm3"] for p in omitted if p["meta"].get("role") == r), 1))
                              for r in sorted({p["meta"].get("role") for p in omitted})}),
        sensitivity=scenarios)


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--manifest", type=Path, required=True)
    cli.add_argument("--loads", type=Path, default=HERE)
    cli.add_argument("--inertials", type=Path, default=ROOT / "simulation/results/inertials.json")
    args = cli.parse_args()
    result = audit(args.manifest, args.loads / "masses.csv", args.inertials)
    (args.loads / "audit.json").write_text(json.dumps(result, indent=2, allow_nan=False) + "\n")
    print(json.dumps({k: result[k] for k in ("export", "ledger_vs_simulation", "hardware", "omitted", "sensitivity")}, indent=1))
