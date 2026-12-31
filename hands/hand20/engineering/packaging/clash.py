"""Exact B-rep clearances between simplified hard envelopes (no covers, no palm)."""
from functools import lru_cache

import cadquery as cq
import numpy as np
from OCP.BRepExtrema import BRepExtrema_DistShapeShape
from OCP.OSD import OSD_Parallel, OSD_ThreadPool
from OCP.gp import gp_Trsf

import hand as h

OSD_Parallel.SetUseOcctThreads_s(True)
OSD_ThreadPool.DefaultPool_s(1).SetNbDefaultThreadsToLaunch(1)     # one core per process

E = h.IN["envelope"]


def cyl(r, x0, x1):
    return cq.Workplane("YZ", origin=(x0, 0, 0)).circle(r).extrude(x1 - x0)


def box(x, y, z):
    return cq.Workplane("XY").box(x[1] - x[0], y[1] - y[0], z[1] - z[0], centered=False)\
        .translate((x[0], y[0], z[0]))


@lru_cache(None)
def stator():
    s, e = E["support_half"], E["ear_half"]
    sup = box(E["support_x"], (-s, s), (-s, s)).edges("|X").fillet(E["support_corner_r"])
    sup = sup.intersect(cyl(E["support_trim_r"], *E["support_x"]))
    k = E["screw_head_half"]
    heads = box(E["screw_head_x"], (-k, k), (-k, k))\
        .intersect(cyl(E["screw_head_r"], *E["screw_head_x"]))
    ear = box(E["ear_x"], (-e, e), (-e, e)).edges("|X").fillet(E["ear_corner_r"])
    return cyl(E["barrel_r"], *E["barrel_x"]).union(sup).union(heads).union(ear)\
        .union(cyl(E["rear_r"], *E["rear_x"])).val()


@lru_cache(None)
def rotor(kind, length, drop=0.0):
    """kind: link (parallel next axis), cmc (rolled next axis), tip, or base (next
    drive turned 90 deg). drop > 0 is the thumb opposition link."""
    w = E["bridge_half_z"]
    a0, a1 = E["arm_x"]
    out = cyl(E["rotor_r"], *E["rotor_x"])
    ret = box((E["return_x0"], a1), (E["return_y0"], 12.5), (-E["return_half_z"], E["return_half_z"]))
    if kind == "tip":
        y0, ya = E["tip_start_y"], E["tip_arm_end_y"]
        hx, hz = E["tip_half"]
        x, b0, b1, bz = E["tip_screw"]
        out = out.union(box((a0, a1), (0, ya), (-hz, hz))).union(ret)
        out = out.union(box((x, 0), (b0, b1), (-bz, bz)))
        out = out.union(box((-hx, a1), (y0, ya), (-hz, hz)))
        out = out.union(box((-3.5, 3.5), (length - 8.5, length - 3.5), (0, 6.3)))   # cover post
        return out.union(box((-hx, hx), (y0, length - E["tip_soft"]), (-hz, hz))).val()
    y0, y1 = (length - v for v in E["bridge_y_from_next_axis"])
    if kind in ("link", "cmc"):
        y0 = E["link_inner_r"]
    else:
        y0 = E["opposition_y0"] if drop else E["spread_carrier_y0"]
    out = out.union(box((a0, a1), (0, y1), (-E["arm_half_z"], E["arm_half_z"])))
    if kind in ("link", "cmc"):
        out = out.union(ret)
        lo, hi, near = E["ear_x"][0], a1, length - E["support_half"]
        out = out.union(box((E["support_x"][0], a1), (y0, near), (-w, w)))
        if length > E["printed_link_min_length"]:
            out = out.union(box((E["printed_link_x0"], a1), (y0, near - 1.9), (-w, w)))
            x, b0, b1, bz = E["beam_screw"]
            out = out.union(box((x, 0), (b0, b1), (-bz, bz)))
        if kind == "cmc":
            out = out.union(box(*E["cmc_rail"]))
    else:
        s = E["support_half"]
        lo, hi = min(a0, drop - s), max(a1, drop + s)
        if drop:
            lo = min(lo, E["opposition_x0"])
            sx, sy, sz = E["loom_saddle_from_drop"]
            out = out.union(box((drop + sx[0], drop + sx[1]), sy, sz))
    return out.union(box((lo, hi), (y0, y1), (-w, w))).val()


def put(shape, m):
    tr = gp_Trsf()
    tr.SetValues(*m[:3].ravel().tolist())
    return shape.moved(cq.Location(tr))


def solids(digit, q, thumb=None):
    S, L, _ = h.chain(digit, q, thumb)
    a, b, c = h.lengths(digit)
    if digit == "thumb":
        off = {**h.IN["thumb"], **(thumb or {})}["cmc_offset"]
        base = rotor("base", off[1], -off[2])
        clock = 90
    else:
        base, clock = rotor("base", 24, 0.0), -90
    r = [base, rotor("cmc" if digit == "thumb" else "link", a), rotor("link", b), rotor("tip", c)]
    out = []
    for i in range(4):
        out.append((digit, "S", i, put(stator(), S[i]), S[i][:3, 3]))
        m = L[i] @ h.T(R=h.rot("y", clock)) if i == 0 else L[i]
        out.append((digit, "R", i, put(r[i], m), m[:3, 3]))
    return out


def distance(a, b):
    d = BRepExtrema_DistShapeShape(a.wrapped, b.wrapped)
    return d.Value()


def skip(a, b):
    """Same digit: mating pair S_i/R_i and the rigid pair R_i/S_i+1."""
    if a[0] != b[0]:
        return False
    (s, r) = (a, b) if a[1] == "S" else (b, a)
    return s[1] != r[1] and (s[2] == r[2] or s[2] == r[2] + 1)


def check(p, thumb=None, digits=h.DIGITS, near=3.0):
    items = [x for d in digits for x in solids(d, p[d], thumb if d == "thumb" else None)]
    boxes = [x[3].BoundingBox() for x in items]
    res = []
    for i, a in enumerate(items):
        for j in range(i + 1, len(items)):
            b, A, B = items[j], boxes[i], boxes[j]
            if skip(a, b):
                continue
            g = max(A.xmin - B.xmax, B.xmin - A.xmax, A.ymin - B.ymax, B.ymin - A.ymax,
                    A.zmin - B.zmax, B.zmin - A.zmax)
            if g > near:
                continue
            d = distance(a[3], b[3])
            if d < near:
                v = a[3].intersect(b[3]).Volume() if d < 1e-6 else 0.0
                res.append((round(d, 2), round(v, 1), f"{a[0]}_{a[1]}{a[2]}", f"{b[0]}_{b[1]}{b[2]}"))
    return sorted(res)
