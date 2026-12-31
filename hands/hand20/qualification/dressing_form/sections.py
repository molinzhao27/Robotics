"""Cross-sections of the middle dressing form, read from the inner wall of the current Seam glove.

    python -m qualification.dressing_form.sections --glove-stl balanced_glove.stl      (rewrites sections.json)

A finger under the cloth is not an oval: motors make it nearly square at the joints. So the form copies the inside
of the glove. Where motor corners and wires touch or press on the cloth in the CAD, it is filled out to leave ROOM
over them. Below the web the glove opens into the palm. There the form is the outline of the first joint's
motor and wires. All coordinates are mm in the middle_mcp frame: X to the little finger, Y along, Z to the back.
"""
from __future__ import annotations

import argparse
import hashlib
import json
from functools import lru_cache
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
DATA = HERE / "sections.json"
CONTACTS = HERE.parents[1] / "gloves/balanced/contacts_slim.npz"      # points on the real hard parts, from the glove's owner
ROOM = 0.15                      # least cover of the form over motors, bones and wires, mm
REACH = 1.5                      # a section covers the hard points this far above and below it
JOINT_TO = 8.0                   # the outline of the first joint holds up to here, then runs into the first closed section
TIP_FROM = 88.0                  # from here on the slim fingertip lies well inside the cloth
Y_WEB = 14.50                    # lowest height at which the glove closes round this finger alone
ANGLES = 180
APEX_GAP = 0.10                  # the last section lies this far below the highest point of the inner wall


def _frame():
    from slim import profile
    return np.linalg.inv(profile.frames("neutral")["middle_mcp"])


def _local(p):
    T = _frame()
    return np.asarray(p, float) @ T[:3, :3].T + T[:3, 3]


def hard_points() -> np.ndarray:
    """Sampled surface points of the middle finger's motors, bones and tip core, neutral pose."""
    with np.load(CONTACTS) as d:
        return np.vstack([_local(d[k]) for k in ("middle_spread", "middle_mcp", "middle_pip", "middle_dip")])


def wire_points(step=0.25, around=8) -> np.ndarray:
    """Points on the surface of every solved middle-finger wire, neutral pose."""
    from slim.wiring import routes, shapes
    out = []
    for name, lines in shapes.world("neutral").items():
        if not name.startswith("loom_middle"):
            continue
        for a in lines:
            s = np.r_[0, np.cumsum(np.linalg.norm(np.diff(a, axis=0), axis=1))]
            u = np.arange(0, s[-1], step)
            p = _local(np.stack([np.interp(u, s, c) for c in a.T], 1))
            for t in np.linspace(0, 2 * np.pi, around, endpoint=False):       # round the wire, in the plane of the section
                out.append(p + routes.OD / 2 * np.array([np.cos(t), 0.0, np.sin(t)]))
    return np.vstack(out)


def walls(glove_stl):
    """Outer and inner wall of the glove in the middle_mcp frame."""
    import trimesh
    m = trimesh.load_mesh(str(glove_stl))
    y = m.triangles[:, :, 1]
    f = m.faces[~(y.max(1) < y.min() + 0.05)]
    lab = trimesh.graph.connected_component_labels(trimesh.graph.face_adjacency(f), node_count=len(f))
    two = [trimesh.Trimesh(_local(m.vertices), f[lab == k], process=False) for k in np.argsort(-np.bincount(lab))[:2]]
    return sorted(two, key=lambda s: -s.area)


def wall_section(wall, y):
    """Outline of a wall round the middle finger at height y as a polygon in X, Z."""
    import shapely
    cut = wall.section([0, 1, 0], [0, y, 0])
    P = [shapely.Polygon(q[:, [0, 2]]) for q in (cut.discrete if cut is not None else []) if len(q) > 3 and np.linalg.norm(q[0] - q[-1]) < 0.2]
    P = [p for p in P if abs(p.centroid.x) < 6 and p.bounds[2] - p.bounds[0] < 30]
    if not P:
        raise ValueError(f"No closed section of the finger at Y {y:.2f}")
    return max(P, key=lambda p: p.area)


def measure(glove_stl) -> dict:
    """Read the sections. Each is a centre and one radius for every angle, so stations can be interpolated."""
    import shapely
    _, inner = walls(glove_stl)
    p = inner.triangles.reshape(-1, 3)                        # not `vertices`: those still hold the outer wall
    apex = float(p[np.abs(p[:, 0]) < 9, 1].max())
    top = apex - APEX_GAP
    h = np.vstack([hard_points(), wire_points()])
    joint = h[(h[:, 1] > -9.0) & (h[:, 1] < Y_WEB + REACH)][:, [0, 2]]
    rows, t = [], np.arange(ANGLES) * 2 * np.pi / ANGLES
    # Close together where the outline changes quickly.
    ys = np.r_[0.0, JOINT_TO, np.arange(Y_WEB, 88.0, 1.5), np.arange(88.0, 100.0, 1.0), np.arange(100.0, top - 0.6, 0.5), top - 0.35, top - 0.15, top]
    for y in ys:
        low = y - REACH if y > Y_WEB else JOINT_TO                # the first closed section also covers the ramp below it
        near = joint if y < Y_WEB else h[(h[:, 1] > low) & (h[:, 1] < y + REACH)][:, [0, 2]]
        P = shapely.MultiPoint(near).convex_hull.buffer(ROOM + 0.10) if len(near) else shapely.Polygon()
        if y >= Y_WEB:
            P = shapely.unary_union([P, wall_section(inner, float(y))]).convex_hull if y < TIP_FROM else wall_section(inner, float(y))
        x0, z0, x1, z1 = P.bounds
        c = np.array([(x0 + x1) / 2, (z0 + z1) / 2])
        r = []
        for a in t:
            hit = P.exterior.intersection(shapely.LineString([c, c + 40 * np.array([np.cos(a), np.sin(a)])]))
            r.append(max(np.hypot(*(np.array(g.coords[0]) - c)) for g in getattr(hit, "geoms", [hit])))
        rows.append([round(float(y), 3), *np.round(c, 3).tolist(), *np.round(r, 2).tolist()])
    return dict(schema="hand20.dressing_form.sections.v1", digit="middle", pose="neutral", units="mm",
                glove_stl_sha256=hashlib.sha256(Path(glove_stl).read_bytes()).hexdigest(), contacts_sha256=hashlib.sha256(CONTACTS.read_bytes()).hexdigest(),
                room_mm=ROOM, inner_wall_apex_y_mm=round(apex, 3), columns=["y", "centre_x", "centre_z", f"radius at {ANGLES} even angles from +X toward +Z"], sections=rows)


@lru_cache(maxsize=1)
def load() -> dict:
    return json.loads(DATA.read_text(encoding="utf-8"))


@lru_cache(maxsize=1)
def _curves():
    from scipy.interpolate import PchipInterpolator
    a = np.array(load()["sections"], float)
    return a[0, 0], a[-1, 0], PchipInterpolator(a[:, 0], a[:, 1:], axis=0)


def outline(y: float, grow: float = 0.0) -> np.ndarray:
    """The section at height y as (ANGLES, 2) points X, Z. `grow` moves it outward along the radii."""
    lo, hi, f = _curves()
    v = f(np.clip(y, lo, hi))
    t = np.arange(ANGLES) * 2 * np.pi / ANGLES
    return v[:2] + (v[2:] + grow)[:, None] * np.c_[np.cos(t), np.sin(t)]


def girth(y: float) -> float:
    q = outline(y)
    return float(np.linalg.norm(np.roll(q, -1, axis=0) - q, axis=1).sum())


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--glove-stl", required=True, help="exported Seam glove, neutral pose")
    ap.add_argument("--out", type=Path, default=DATA)
    a = ap.parse_args(argv)
    d = measure(a.glove_stl)
    head = {k: v for k, v in d.items() if k != "sections"}
    text = json.dumps(head, indent=1)[:-2] + ',\n "sections": [\n' + ",\n".join("  " + json.dumps(r) for r in d["sections"]) + "\n ]\n}\n"
    a.out.write_text(text, encoding="utf-8")
    print(f'{len(d["sections"])} sections, inner wall apex Y {d["inner_wall_apex_y_mm"]}, glove {d["glove_stl_sha256"][:12]}')
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
