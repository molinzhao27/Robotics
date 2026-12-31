"""Extract the bare CAD bill of materials into a portable mass ledger."""
import csv
import json
from pathlib import Path

import numpy as np

from handcad import skeleton as sk

LEDGER = Path(__file__).with_name("masses.csv")
# Screening inputs, g/cm³. No strength or heat treatment inferred.
DENSITIES = {
    "7075": 2.81, "6061": 2.70, "steel": 7.85, "brass": 8.5,
    "fr-4": 1.85, "elastomer": 1.15, "polyurethane": 1.15, "petg": 1.23,
    "pet sheet": 1.38,
}


def extract(parts, drive_g):
    frames = sk.frames()
    ledger, roles, ratios = [], {}, {}
    parents = {j.name: j.parent for j in sk.joints()}
    for p in parts:
        rotor = ""
        if p.group == "drive":
            # Reference contacts and rotor carry part of the purchased mass.
            joint, role = p.meta["joint"], p.meta["role"]
            if role == "rotor":
                rotor = joint
            if (joint, role) in roles or p.link != (rotor or parents[joint]):
                raise ValueError(f"Bad drive split at {p.name}")
            roles[joint, role] = p.meta["mass_g"]
        elif p.process == "reference":
            continue
        if p.group == "transmission" and "ratio" in p.meta:
            ratios[p.link] = p.meta["ratio"]
        volume = p.shape.Volume()
        density = ""
        if "mass_g" in p.meta:
            mass = float(p.meta["mass_g"])
        else:
            density = next((rho for key, rho in DENSITIES.items()
                            if key in p.material.lower()), None)
            if density is None:
                raise ValueError(f"No density for {p.material} ({p.name})")
            mass = volume * density / 1000
        xyz = np.linalg.solve(frames[p.link], [*p.shape.Center().toTuple(), 1])[:3]
        if not np.isfinite([*xyz, volume, mass]).all() or min(volume, mass) <= 0:
            raise ValueError(f"Invalid mass data for {p.name}")
        ledger.append(dict(name=p.name, link=p.link, group=p.group, rotor=rotor,
                           material=p.material, volume_mm3=round(volume, 6),
                           density_g_cm3=density, mass_g=round(mass, 8),
                           **{f"{k}_mm": round(x, 6) for k, x in zip("xyz", xyz)}))
    expected = {(j, r) for j in parents for r in ("stator", "rotor", "contacts")}
    if set(roles) != expected or ratios != dict.fromkeys(parents, 1):
        raise ValueError("Expected a three-part drive and a direct adapter at every joint")
    for j in parents:
        if not np.isclose(sum(m for (n, _), m in roles.items() if n == j), drive_g):
            raise ValueError(f"Incorrect module mass at {j}")
    return ledger


def refresh(path, drive_g):
    from handcad.assembly import collect

    from . import sections

    parts = collect("mechanism")
    rows = extract(parts, drive_g)
    sections.write(path.with_name("sections.csv"), parts)
    path.with_name("pads.json").write_text(json.dumps(sections.pad_geometry(parts), indent=2) + "\n")
    with path.open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=rows[0], lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)


def read(path=LEDGER):
    """Return link point masses (kg, local m) and the own rotors by joint."""
    with path.open() as f:
        rows = list(csv.DictReader(f))
    if len({r["name"] for r in rows}) != len(rows):
        raise ValueError("Duplicate BOM instance")
    if {r["group"] for r in rows} != {"drive", "finger", "thumb", "palm", "transmission", "electronics"}:
        raise ValueError("Expected all bare mechanism groups")
    masses = {link: [] for link in sk.LINKS}
    rotors = {}
    for row in rows:
        m = float(row["mass_g"]) * 1e-3
        c = np.array([float(row[k + "_mm"]) for k in "xyz"]) * 1e-3
        if not (m > 0 and np.isfinite([m, *c]).all()):
            raise ValueError(row["name"])
        masses[row["link"]].append((m, c))
        if row["rotor"]:
            rotors[row["rotor"]] = m, c
    if rotors.keys() != set(sk.JOINTS):
        raise ValueError("Missing output mass")
    links = {}
    for link, points in masses.items():
        total = sum(m for m, c in points)
        links[link] = total, sum(m*c for m, c in points) / total
    return links, rotors
