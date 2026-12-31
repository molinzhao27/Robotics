"""Research only: can the middle Plate fingernail be held in its cast cup by shape alone?

Stages (each cached in --out, run one at a time):  parts  key  cup  gates  limit  bounds  make  draw  export  verdict
`verdict` exits 1 unless every record is present and passes. Nothing here feeds a build. Drive-local frame, mm: +Y distal, +Z dorsal, +X rotor side.
"""
import argparse
import json
import sys
import time
from pathlib import Path

import cadquery as cq
import manifold3d as m3
import numpy as np
import trimesh
from shapely.geometry import LineString, Polygon, box
from shapely.ops import unary_union

HERE = Path(__file__).resolve()
sys.path[:0] = [str(HERE.parents[2]), str(HERE.parents[2] / "contour/gears")]
import onecpu  # noqa: E402

DIGIT, JOINT = "middle", "middle_dip"
REACH = 0.45        # flange beyond the nail edge, under the skin
SKIN = 0.42         # rubber over the flange, drawn
THICK = 0.72        # flange, measured down through the skin; about 0.5 square to itself
FOOT = 0.70         # overlap below the nail's own blunt edge
TOE0, Z_TOE = 21.0, 3.70       # hook start, and its depth limit above the nose
CENTRE = 2.40       # no flange across the straight free edge: no undercut there and it would print in air
FLOOR_TOE = 0.65
SLIP = 0.15
CAST_TOL = 0.15     # assumed cast plus print error for the tolerance gate
LINE = 0.42

GATE = dict(skin=0.36, floor=0.50, core=0.65, core_overlap=0.01, outside=0.05)


# ---------- mesh helpers ----------
def mesh(shape, tol=0.008, ang=0.10):
    v, t = shape.tessellate(tol, ang)
    v = np.round([p.toTuple() for p in v], 5)
    v, i = np.unique(v, axis=0, return_inverse=True)
    t = i.reshape(-1)[np.array(t)]
    return v, t[(t[:, 0] != t[:, 1]) & (t[:, 1] != t[:, 2]) & (t[:, 0] != t[:, 2])]


def solid(v, t):
    m = m3.Manifold(m3.Mesh64(vert_properties=v.astype(float), tri_verts=t.astype(np.uint64)))
    if m.status() != m3.Error.NoError:
        raise RuntimeError(m.status())
    return m


def tri(m):
    q = m.to_mesh64()
    return trimesh.Trimesh(np.asarray(q.vert_properties)[:, :3], np.asarray(q.tri_verts), process=False)


def cut(m, axis, at):
    """Section as a shapely shape in natural axes: y -> (x, z), x -> (y, z), z -> (x, y)."""
    r = {"z": np.eye(3), "y": np.array([[1, 0, 0], [0, 0, 1], [0, -1, 0]]), "x": np.array([[0, 1, 0], [0, 0, 1], [1, 0, 0]])}[axis]
    m = m.transform(np.column_stack([r.astype(float), np.zeros(3)]))
    g = Polygon()
    for p in m.slice(float(-at if axis == "y" else at)).to_polygons():
        if len(p) > 2:
            g = g.symmetric_difference(Polygon(np.asarray(p)).buffer(0))
    return g


def polys(g, a=0.0):
    return [p for p in getattr(g, "geoms", [g]) if p.geom_type == "Polygon" and p.area > a]


def dist(target, pts):
    return trimesh.proximity.closest_point(target, pts)[1]


class Box:
    """Cached B-reps and the JSON record."""

    def __init__(self, out):
        self.out = Path(out)
        self.out.mkdir(parents=True, exist_ok=True)

    def save(self, name, shape):
        if not shape.isValid():
            raise RuntimeError(f"{name}: invalid solid")
        shape.exportBrep(str(self.out / f"{name}.brep"))

    def load(self, name):
        return cq.Shape.importBrep(str(self.out / f"{name}.brep"))

    def man(self, name):
        fine = name.startswith("nail")             # old and new nail skins are compared directly
        return solid(*mesh(self.load(name), *((0.002, 0.05) if fine else (0.008, 0.10))))

    def note(self, stage, data):
        (self.out / f"{stage}.json").write_text(json.dumps(data, indent=1) + "\n")
        print(json.dumps({stage: data}, indent=1))


# ---------- geometry ----------
def outline():
    """Live nail outline, grown by any amount (constant or a function of Y)."""
    from slim import mechanical_digits as d
    from slim.profile import lengths
    length = lengths(DIGIT)[2]
    _, y0, reveal, _, w_sc, _ = d._NAIL_SPEC[DIGIT]
    y1 = length - reveal
    mid = 0.5 * (y0 + y1)

    def side(y, t):
        return d._pchip_hw(d._PLAN_Y_MID, d._PLAN_HW_MID, d._map_y_to_middle(min(length, y + reveal * t ** 3), length), 0.92) * w_sc

    a, b, *_ = d._tip_outer_section(DIGIT, length, mid)
    left, right = (d.nail_side(y0, y1, side, mid, f * 0.5 * (b - a)) for f in d.NAIL_SIDE_FRAC[DIGIT])

    def grown(by, fn=None):
        fn = fn or (lambda y: by)

        def off(h):
            return lambda y: max(0.0, h(min(y1 - 1e-3, max(y0 + 1e-3, y))) + fn(y)) if y0 - by < y < y1 + by else 0.0
        return d.nail_outline(0.5 * (a + b), y0 - by, y1 + by, off(right), 0.0, 14.0, off(left))
    return d, length, y0, y1, grown


def stage_parts(bx):
    from handcad.core import place
    from slim.profile import drive_frame
    from slim.tipshape import finger_tip_form
    d, length, *_ = outline()
    inv = np.linalg.inv(drive_frame(JOINT))
    parts = {p.name: place(p.shape, inv) for p in d.tip_parts(JOINT)}
    bx.save("nail0", parts[f"plate_{JOINT}_nail"])
    bx.save("cup0", parts[f"plate_{JOINT}_cup"])
    bx.save("core", finger_tip_form(length, inset=0.0, stations=18))
    bx.save("slip", finger_tip_form(length, inset=-0.12, stations=18))
    bx.save("outer", d._tip_loft(DIGIT, length, y0=d.TIP_Y0))


def stage_key(bx):
    """Two hidden side hooks beside the free edge, fused to the live nail."""
    from slim.tipshape import finger_tip_form
    d, length, _, _, grown = outline()

    def reach(y):                                  # 45 degree run-out, so it prints on edge
        return min(REACH, max(0.0, y - TOE0))
    outer = bx.load("outer")
    ring = grown(REACH, reach).cut(grown(-FOOT))
    f = ring.intersect(d._tip_loft(DIGIT, length, inset=SKIN, y0=d.TIP_Y0).cut(d._tip_loft(DIGIT, length, inset=SKIN + THICK, y0=d.TIP_Y0)))
    for v in ((0, -0.44, 0), (0.33, -0.33, 0), (-0.33, -0.33, 0), (0, -0.33, -0.33), (0.27, -0.27, -0.27), (-0.27, -0.27, -0.27)):
        f = f.intersect(outer.translate(v).fuse(d.box(-12, 12, 0, TOE0 - 0.5, -10, 15)))      # free edge only
    wedge = cq.Workplane("YZ").polyline([(TOE0 - 0.01, 4.5), (TOE0 - 0.01, -6), (TOE0 + 10.5, -6)]).close().extrude(24).val().translate((-12, 0, 0))
    guard = finger_tip_form(length, inset=-(SLIP + FLOOR_TOE + 0.14), stations=18)
    hooks = [d.carve(f.intersect(d.box(*x, TOE0, 40, Z_TOE, 15)), wedge, guard) for x in ((-12, -CENTRE), (CENTRE, 12))]
    k = bx.load("nail0").fuse(*hooks).Solids()
    if len(k) != 1:
        raise RuntimeError(f"key is not one body: {len(k)}")
    bx.save("nail1", k[0])


def stage_cup(bx):
    """Nominal cup with its tape and side gaps closed, cast round the keyed nail."""
    from slim.tipshape import finger_tip_form
    d, length, _, _, grown = outline()
    plan = grown(0.22).fuse(d.box(-9, 9, 22.0, 40, -1, 15))      # the offset outline dips at the free edge, so a plain block there
    fill = d.carve(bx.load("outer").intersect(plan).intersect(d.box(-9, 9, 0, 40, 4.0, 15)),
                   finger_tip_form(length, inset=-0.40, stations=18), d._core_guard(length, 0.45), d._neck_void(length, 0.30), d.cyl_x(0.0, d.MOUTH_R + 0.30))
    full = d.largest(bx.load("cup0").fuse(fill))
    bx.save("full", full)
    solid(*mesh(full.copy(mesh=False)))             # refuse a cup that does not mesh closed
    c = full.cut(bx.load("nail1")).Solids()
    if len(c) != 1:
        raise RuntimeError(f"co-cast cup is not one body: {len(c)}")
    bx.save("cup1", c[0])


if __name__ == "__main__":
    if not all(onecpu.limit_one_thread(strict=True).values()):
        raise SystemExit("one-thread cap not active")
    from verification.nail_key import checks
    stages = dict(parts=stage_parts, key=stage_key, cup=stage_cup, **checks.STAGES)
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("stage", choices=stages)
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    t = time.time()
    ok = stages[a.stage](Box(a.out))
    print(f"{a.stage}: {time.time() - t:.0f} s")
    sys.exit(1 if ok is False else 0)
