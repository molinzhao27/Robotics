"""Measure the middle finger of the unpowered passive hand for its knit sleeve.

    python -m qualification.knit.passive            (rewrites passive_middle.json)

The parts come from `slim/mockup`, built from the live Slim profile, so the current fingertips are used and not the
older snapshot stored there. Cloth does not follow a hollow, it spans it. So each outline is a cut through the convex
hull of all points within SPAN of it. Coordinates are mm in the middle_mcp frame, neutral pose.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
HAND20 = HERE.parents[1]
DATA = HERE / "passive_middle.json"
SPAN = 6.0
STEP = 0.5
Y_FROM, Y_TO = 14.5, 106.5


def _mockup():
    sys.path[:0] = [str(HAND20 / "slim/mockup")]
    import frames as K
    K.DATA = K.read_slim(HAND20)
    K.JOINTS = {j["name"]: j for j in K.DATA["joints"]}
    K.POSES = K.DATA["poses"]
    import cad
    return cad, K


def _dense(shape, longest=1.0) -> np.ndarray:
    """Points along every mesh edge, at most `longest` apart."""
    import trimesh
    v, t = shape.tessellate(0.02, 0.15)
    m = trimesh.Trimesh([p.toTuple() for p in v], t)
    e = m.vertices[m.edges_unique]
    out = []
    for a, b in e:
        n = int(np.linalg.norm(b - a) // longest) + 1
        out.append(a + (b - a) * np.linspace(0, 1, n + 1)[:, None])
    return np.vstack(out)


def measure() -> dict:
    import trimesh
    from scipy.spatial import ConvexHull
    import shapely
    cad, K = _mockup()
    F = K.frames("neutral")
    to_mcp = np.linalg.inv(F["middle_mcp"])
    solid = {}
    for d in ("index", "middle", "ring"):
        for part in ("1_knuckle", "2_proximal", "3_middle", "4_tip"):
            p = cad.piece(f"{d}_{part}")
            solid[p.name] = cad.place(p.shape, to_mcp @ F[p.link])
    points = [_dense(s) for n, s in solid.items() if n.startswith("middle")]
    for s in cad.screws():
        if s.joint in ("middle_mcp", "middle_pip", "middle_dip"):
            points += [_dense(cad.place(g, to_mcp @ F[s.link])) for g in cad.screw_solids(s)]
    P = np.vstack(points)
    rows = []
    for y in np.arange(Y_FROM, Y_TO + 1e-6, STEP):
        near = P[np.abs(P[:, 1] - y) < SPAN]
        hull = trimesh.Trimesh(near, ConvexHull(near).simplices)
        cut = shapely.MultiPoint(hull.section([0, 1, 0], [0, y, 0]).vertices[:, [0, 2]]).convex_hull
        x0, z0, x1, z1 = cut.bounds
        rows.append([round(float(v), 3) for v in (y, cut.length, x0, x1, z0, z1)])
    # Free width beside the finger, past the knuckles.
    own = [solid[f"middle_{p}"] for p in ("2_proximal", "3_middle", "4_tip")]
    gap = {d: round(min(a.distance(solid[f"{d}_{p}"]) for a in own for p in ("2_proximal", "3_middle", "4_tip")), 2) for d in ("index", "ring")}
    return dict(schema="hand20.knit.passive_middle.v1", digit="middle", pose="neutral", units="mm",
                profile_sha256=hashlib.sha256((HAND20 / "slim/architecture/profile.json").read_bytes()).hexdigest(),
                span_mm=SPAN, apex_y_mm=round(float(P[:, 1].max()), 3), gap_to_neighbour_mm=gap,
                columns=["y", "girth", "x_min", "x_max", "z_min", "z_max"], sections=rows)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--out", type=Path, default=DATA)
    a = ap.parse_args(argv)
    d = measure()
    head = {k: v for k, v in d.items() if k != "sections"}
    a.out.write_text(json.dumps(head, indent=1)[:-2] + ',\n "sections": [\n' + ",\n".join("  " + json.dumps(r) for r in d["sections"]) + "\n ]\n}\n", encoding="utf-8")
    print(f'{len(d["sections"])} sections, apex Y {d["apex_y_mm"]}, gap to neighbours {d["gap_to_neighbour_mm"]}')
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
