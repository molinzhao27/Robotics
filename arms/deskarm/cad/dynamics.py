"""Derive link inertia from print and simplified hardware meshes. All output is SI."""

import json
from functools import lru_cache

import numpy as np
import trimesh

from deskarm.geometry import ROOT

# Loose lead, unmodelled fasteners and routing allowance in grams per link.
EXTRA_G = {"turret": 8, "upper": 7, "fore": 7, "wrist": 5, "hand": 5}
# A little more lead and tie mass for the longer cable runs.
EXTRA_G.update(upper=10, fore=12)


@lru_cache(None)
def mesh(file):
    return trimesh.load_mesh(ROOT / file)


def bodies():
    items = json.loads((ROOT / "sim/parts.json").read_text())
    masses = json.loads((ROOT / "sim/slice.json").read_text())["grams_per_part"]
    result = {}
    for b in dict.fromkeys(p["body"] for p in items):
        parts = []
        for p in items:
            if p["body"] != b:
                continue
            grams = p["grams"] if p["grams"] is not None else masses.get(p["name"])
            if grams is None:
                raise ValueError(f"Re-slice and record mass for {p['name']}")
            if not grams:
                continue
            part = mesh(p["file"]).copy()
            part.apply_transform(np.array(p["pose"]))
            part.apply_scale(0.001)
            part.density = grams / 1000 / part.volume
            parts.append(part)
        m = sum(p.mass for p in parts)
        c = sum(p.mass * p.center_mass for p in parts) / m
        inertia = np.zeros((3, 3))
        for p in parts:
            r = p.center_mass - c
            inertia += p.moment_inertia + p.mass * (np.dot(r, r) * np.eye(3) - np.outer(r, r))
        # Distribute small allowances over the same material envelope.
        allowance = EXTRA_G.get(b, 0) / 1000
        result[b] = dict(mass=m + allowance, com=c, inertia=inertia * (1 + allowance / m))
    return result
