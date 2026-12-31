"""Fail-closed gates, bounds for the rejected concepts, print and mould release, pictures."""
import json

import numpy as np
import trimesh
from shapely.geometry import LineString, Polygon, box
from shapely.ops import unary_union

from verification.nail_key.study import CAST_TOL, GATE, LINE, cut, dist, polys, tri


def _samples(key, nail0, n=50000):
    q, _ = trimesh.sample.sample_surface_even(tri(key), n, seed=1)
    return q[dist(tri(nail0), q) > 0.03]


def _tilt(m, dz=0.0, deg=0.0, piv=(0.0, 0.0, 0.0)):
    a = np.radians(deg)
    r = np.array([[1, 0, 0], [0, np.cos(a), -np.sin(a)], [0, np.sin(a), np.cos(a)]])
    p = np.array(piv)
    return m.transform(np.column_stack([r, p - r @ p + (0.0, 0.0, dz)]))


def gates(bx):
    m = {k: bx.man(k) for k in ("nail0", "nail1", "cup0", "cup1", "full", "core", "slip", "outer")}
    asm, ref = m["cup1"] + m["nail1"], m["outer"] + m["nail0"]
    s = _samples(m["nail1"], m["nail0"])
    # inner wall of the rubber: full cup surface that is neither outer skin nor nail seat
    f = tri(m["full"])
    inner = trimesh.Trimesh(f.vertices, f.faces[dist(tri(m["outer"]), f.triangles_center) > 0.25], process=False)
    r = dict(added_mm3=round((m["nail1"] - m["nail0"]).volume(), 3), nail_cut_away_mm3=round((m["nail0"] - m["nail1"]).volume(), 3))
    p, _ = trimesh.sample.sample_surface_even(tri(asm), 25000, seed=2)
    r["outer_shape_max_growth"] = round(float(-trimesh.proximity.signed_distance(tri(ref), p).min()), 3)
    c0, _ = trimesh.sample.sample_surface_even(tri(m["cup0"] + m["nail0"]), 25000, seed=2)
    r["outer_shape_control"] = round(float(-trimesh.proximity.signed_distance(tri(ref), c0).min()), 3)
    r["rubber_in_core_slip_mm3"] = [round((m[k] ^ m["slip"]).volume(), 4) for k in ("cup0", "cup1")]
    r["bodies_genus"] = {k: [len(m[k].decompose()), m[k].genus()] for k in ("nail0", "nail1", "cup1")}
    di, do, dc = dist(inner, s), dist(tri(m["outer"]), s), dist(tri(m["core"]), s)
    r["flange"] = dict(floor=round(di.min(), 3), floor_at=s[di.argmin()].round(2).tolist(), skin=round(do.min(), 3), skin_at=s[do.argmin()].round(2).tolist(),
                       to_hard_tip=round(dc.min(), 3), floor_after_tolerance=round(di.min() - CAST_TOL, 3), skin_after_tolerance=round(do.min() - CAST_TOL, 3))
    b, _ = trimesh.sample.sample_surface_even(tri(m["nail0"]), 40000, seed=1)
    r["nominal_nail_to_hard_tip"] = round(dist(tri(m["core"]), b).min(), 3)
    plain = (m["cup1"] + (m["nail1"] - m["nail0"])) - m["nail0"]        # control: same cup, plain nail
    # rubber a rigid nail must push aside; zero means it simply lifts out
    r["rubber_in_the_way_mm3"] = {
        k: dict(keyed=round((_tilt(m["nail1"], **a) ^ m["cup1"]).volume(), 3), plain=round((_tilt(m["nail0"], **a) ^ plain).volume(), 3))
        for k, a in dict(lift=dict(dz=0.4), cuticle_up=dict(deg=-np.degrees(0.4 / 15), piv=(0, 25.5, 5)),
                         free_edge_up=dict(deg=np.degrees(0.4 / 15), piv=(0, 10.2, 7.5))).items()}
    ok = dict(
        hard_nail_kept=r["nail_cut_away_mm3"] < 0.06,           # mesh noise between two tessellations
        outer_unchanged=r["outer_shape_max_growth"] <= max(GATE["outside"], r["outer_shape_control"] + 0.02),
        void_unchanged=abs(np.subtract(*r["rubber_in_core_slip_mm3"])) < GATE["core_overlap"],
        one_body_no_holes=all(v == [1, 0] for v in r["bodies_genus"].values()),
        floor=r["flange"]["floor"] >= GATE["floor"],
        skin=r["flange"]["skin"] >= GATE["skin"],
        hard_tip=r["flange"]["to_hard_tip"] >= GATE["core"],
        captures_lift=r["rubber_in_the_way_mm3"]["lift"]["keyed"] > 5 * max(0.02, r["rubber_in_the_way_mm3"]["lift"]["plain"]))
    r["nominal_gates"] = {k: bool(v) for k, v in ok.items()}
    r["floor_gate_after_tolerance"] = bool(r["flange"]["floor_after_tolerance"] >= GATE["floor"] - 1e-9)
    bx.note("gates", r)
    return all(ok.values())


def _flange_room(n, c, o, floor, skin=0.40):
    """Widest hook beyond each nail edge that a LINE wide bead can print, one section."""
    air = o.buffer(-0.02).difference(unary_union([c, n]).buffer(0.09))
    hollow = unary_union(polys(air, 2.0)).buffer(floor)
    x0, z0, x1, _ = n.bounds
    out = []
    for sg, e in ((-1, x0), (1, x1)):
        q = [p for p in n.exterior.coords if abs(p[0] - e) < 0.12]
        lo, hi = min(p[1] for p in q), max(p[1] for p in q)
        a = unary_union([o.buffer(-skin).difference(hollow).intersection(box(-9, lo - 1.2, 9, hi)), n]).buffer(1e-3)
        a = max(polys(a.buffer(-LINE / 2).buffer(LINE / 2)), key=lambda p: p.area).bounds
        out.append(round(max(0.0, (a[2] - e) if sg > 0 else (e - a[0])), 2))
    return out


def _ledge_limit(m, floor, skin=0.40, line=LINE, grow=0.12, y0=10.1, y1=25.9, layer=0.12):
    """Most undercut any flange could have: every allowed point, grown layer by layer from the cuticle
    under the print rules (grow per layer, line wide). Distances are 3-D. Returns rows of (Y, -X, +X) reach."""
    ys = np.arange(y0 - 0.84, y1 + 0.84, layer)
    nail, out, hollow = [], [], []
    for y in ys:
        n, c, o = (cut(m[k], "y", y) for k in ("nail0", "full", "outer"))
        nail.append(n)
        out.append(o)
        hollow.append(unary_union(polys(o.buffer(-0.02).difference(unary_union([c, n]).buffer(0.03)), 0.3)))
    k = int(round(0.72 / layer))
    grown, rows = None, []
    for i in range(k, len(ys) - k):
        if nail[i].is_empty:
            continue
        ok = out[i].buffer(-skin)
        for j in range(-k, k + 1):
            dy = abs(j) * layer
            if dy < floor and not hollow[i + j].is_empty:
                ok = ok.difference(hollow[i + j].buffer(np.sqrt(floor ** 2 - dy ** 2)))
            if dy < skin and j:
                ok = ok.intersection(out[i + j].buffer(-np.sqrt(skin ** 2 - dy ** 2)))
        s = nail[i] if grown is None else unary_union([nail[i], ok.intersection(grown.buffer(grow))]).buffer(1e-3)
        o = s.buffer(-line / 2).buffer(line / 2 + 1e-3)
        s = unary_union([nail[i], *[q for q in polys(o.intersection(s)) if q.intersects(nail[i])]])
        grown = s
        solid_ = max(polys(s.buffer(-line / 2).buffer(line / 2)), key=lambda p: p.area).bounds
        b = nail[i].bounds
        rows.append((round(float(ys[i]), 2), round(max(0.0, b[0] - solid_[0]), 2), round(max(0.0, solid_[2] - b[2]), 2)))
    return rows


def limit(bx):
    m = {k: bx.man(k) for k in ("nail0", "full", "outer")}
    r = {}
    cases = dict(floor_050={}, floor_065=dict(floor=0.65), floor_050_no_overhang_rule=dict(grow=2.0), floor_050_line_030=dict(line=0.30),
                 floor_040_broken_rule=dict(floor=0.40), floor_040_skin_030_broken_rules=dict(floor=0.40, skin=0.30))
    for name, kw in cases.items():
        rows = _ledge_limit(m, **{"floor": 0.50, **kw})
        area = lambda a, b, i: round(0.12 * sum(q[i] for q in rows if a <= q[0] < b), 2)
        r[name] = dict(cuticle_mm2=[area(10, 14.4, 1), area(10, 14.4, 2)], shoulder_mm2=[area(14.4, 20, 1), area(14.4, 20, 2)],
                                       free_edge_mm2=[area(20, 27, 1), area(20, 27, 2)], rows=[q for q in rows if q[1] + q[2] > 0.05])
    bx.note("limit", r)


def bounds(bx):
    """Room for the other concepts, station by station. All numbers are upper limits."""
    m = {k: bx.man(k) for k in ("nail0", "full", "core", "outer")}
    rows = []
    for y in (10.5, 11.25, 12.0, 12.6, 13.9, 14.5, 16.0, 17.5, 19.0, 20.6, 22.0, 23.4, 24.5):
        n, c, o = (cut(m[k], "y", y) for k in ("nail0", "full", "outer"))
        ray = LineString([(0, -20), (0, 20)])
        top = min(p.bounds[1] for p in getattr(n.intersection(ray), "geoms", [n.intersection(ray)]))
        whole = unary_union([c, n]).buffer(0.01).buffer(-0.01).intersection(LineString([(0, -20), (0, top)]))
        seg = max(getattr(whole, "geoms", [whole]), key=lambda g: g.bounds[3])
        rubber = top - seg.bounds[1]
        skin_t = max(p.length for p in getattr(n.intersection(ray), "geoms", [n.intersection(ray)]))
        # groove: horizontal wall at mid height of the nail's edge face
        e = n.bounds[2]
        near = [q for q in n.exterior.coords if abs(q[0] - e) < 0.12]
        z = 0.5 * (min(q[1] for q in near) + max(q[1] for q in near))
        wall = [p for p in getattr(n.intersection(LineString([(-9, z), (9, z)])), "geoms", [n.intersection(LineString([(-9, z), (9, z)]))]) if p.bounds[2] > e - 0.4]
        w = min(p.length for p in wall) if wall else 0.0
        rows.append(dict(y=y, rubber_under_centre=round(rubber, 2), T_rail_lip=round(rubber - 0.50 - 0.45, 2),
                         pocket_depth_left=round(skin_t - LINE - LINE, 2), edge_wall=round(min(w, 9.9), 2), groove_depth=round(min(w, 9.9) - 0.40, 2),
                         flange_floor_050=_flange_room(n, c, o, 0.50), flange_floor_065=_flange_room(n, c, o, 0.65)))
    # the same rules summed along the cuticle half: rubber feature at least 0.40 thick, hidden, printable walls
    groove, rail = [0.0, 0.0], []
    for y in np.arange(10.2, 14.4, 0.12):
        n, c, o = (cut(m[k], "y", y) for k in ("nail0", "full", "outer"))
        for i, sg in enumerate((-1, 1)):
            e = n.bounds[0] if sg < 0 else n.bounds[2]
            q = [p[1] for p in n.exterior.coords if abs(p[0] - e) < 0.12]
            lo, hi = min(q), max(q)
            if hi - lo - 2 * LINE < 0.40:               # printed ledge below, printed cover above, rubber tongue between
                continue
            w = n.intersection(LineString([(-9, 0.5 * (lo + hi)), (9, 0.5 * (lo + hi))]))
            w = min(p.length for p in getattr(w, "geoms", [w]) if min(abs(p.bounds[0] - e), abs(p.bounds[2] - e)) < 0.4)
            groove[i] += 0.12 * min(0.45, max(0.0, w - 0.40))
        ray = LineString([(0, -20), (0, 20)])
        top = min(p.bounds[1] for p in getattr(n.intersection(ray), "geoms", [n.intersection(ray)]))
        w = unary_union([c, n]).buffer(0.01).buffer(-0.01).intersection(LineString([(0, -20), (0, top)]))
        rail.append((float(y), top - max(getattr(w, "geoms", [w]), key=lambda g: g.bounds[3]).bounds[1] - 0.95))
    cuticle = dict(groove_ledge_mm2=[round(v, 2) for v in groove])
    for name, tol in (("nominal", 0.0), ("after_tolerance", CAST_TOL)):
        ys = [y for y, lip in rail if lip - tol >= 0.40]
        cuticle[f"rail_lip_040_{name}"] = [round(min(ys), 2), round(max(ys), 2)] if ys else None
    bx.note("bounds", dict(cuticle_half=cuticle, rule="T rail: rubber - 0.50 floor - 0.45 head. pocket: nail - 0.42 skin - 0.42 ledge. groove: edge wall - 0.40", rows=rows))


def _bead(m, width, layer=0.12):
    """Printed cuticle down: boundary a bead of this width cannot fill, and new unsupported area."""
    y0, y1 = m.bounding_box()[1], m.bounding_box()[4]
    miss, air, drop, prev = [], 0.0, 0.0, None
    for y in np.arange(y0 + 0.10, y1, layer):
        s = cut(m, "y", y)
        op = s.buffer(-width / 2).buffer(width / 2)
        miss += [(round(float(y), 2), round(p.area, 3)) for p in polys((s.buffer(-0.06) - s.buffer(-0.45)) - op.buffer(0.06), 0.03) if p.buffer(-0.04).area > 0.02]
        if prev is not None:
            air += sum(p.area for p in polys(s - prev.buffer(layer), 0.02))      # past 45 degrees
            drop = max(drop, max((p.area for p in polys(s - prev.buffer(width), 0.02)), default=0.0))
        prev = s
    return dict(bead=width, missed_layers=len({a for a, _ in miss}), missed_mm2=round(sum(a for _, a in miss), 2),
                first_y=miss[0][0] if miss else None, last_y=miss[-1][0] if miss else None, past_45deg_mm2=round(air, 2), whole_line_in_air_mm2=round(drop, 2))


def _pull(m, step=0.15):
    """Straight +X / -X mould opening at the x = 0 split: thickest rubber in the way along each pull line."""
    b, worst = m.bounding_box(), {"+X": (0.0, None), "-X": (0.0, None)}
    for z in np.arange(b[2] + 0.1, b[5], step):
        g = cut(m, "z", z)
        for y in np.arange(b[1] + 0.05, b[4], step):
            for lab, sg in (("+X", 1), ("-X", -1)):
                q = g.intersection(LineString([(0, y), (sg * 15, y)]))
                iv = sorted((min(abs(p.bounds[0]), abs(p.bounds[2])), max(abs(p.bounds[0]), abs(p.bounds[2]))) for p in getattr(q, "geoms", [q]) if p.length > 0.02)
                # rubber lying outside a cavity the mould fills: it must be pushed aside to open
                deep = sum(b2 - a2 for a2, b2 in (iv if iv and iv[0][0] > 0.02 else iv[1:]))
                if deep > worst[lab][0] + 1e-6:
                    worst[lab] = (round(float(deep), 3), [round(float(y), 2), round(float(z), 2)])
    return worst


def make(bx):
    m = {k: bx.man(k) for k in ("nail0", "nail1", "outer")}
    r = dict(print_on_edge={k: [_bead(m[k], w) for w in (0.42, 0.50)] for k in ("nail0", "nail1")})
    end = (m["outer"] + m["nail1"]).trim_by_plane((0.0, 0.0, 1.0), 3.0)             # nail side of the outer shape
    r["mould_pull_rubber_in_the_way_mm"] = dict(nail_cast_in=_pull(end))
    # printable undercut only, and an assumed-modulus estimate
    ledge = edge = arm = 0.0
    for y in np.arange(20.7, 26.0, 0.1):
        k, n = cut(m["nail1"], "y", y), cut(m["nail0"], "y", y)
        k = k.buffer(-LINE / 2).buffer(LINE / 2)
        if k.is_empty or n.is_empty:
            continue
        for w in (k.bounds[2] - n.bounds[2], n.bounds[0] - k.bounds[0]):
            if w > 0.05:
                ledge, edge, arm = ledge + 0.1 * w, edge + 0.1, arm + 0.1 * w * (25.5 - y)
    pull = [round(g * 0.50 * edge, 1) for g in (0.55, 1.3)]                            # lip 0.50 at 100 % shear
    r["capture"] = dict(printable_ledge_mm2=round(ledge, 2), edge_length_mm=round(edge, 1), mean_reach_mm=round(ledge / edge, 2),
                        free_edge_let_go_N=pull, cuticle_let_go_N=[round(p * arm / ledge / 15.0, 2) for p in pull],
                        note="Estimate: G 0.55 to 1.3 MPa (about 40A to 60A) assumed, 0.50 mm lip sheared 100 %. "
                             "No friction, bond or tear. Cuticle lever 15 mm. Untested.")
    bx.note("make", r)


def draw(bx):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from mpl_toolkits.mplot3d.art3d import Poly3DCollection
    m = {k: bx.man(k) for k in ("nail0", "nail1", "cup1", "core")}
    m["key"] = sum((q for q in (m["nail1"] - m["nail0"]).decompose() if q.volume() > 0.5), type(m["nail1"])())
    look = (("cup1", "#e9ded2", "rubber cup"), ("core", "#9aa3ad", "hard tip"), ("nail0", "#ffffff", "nail"), ("key", "#d9542b", "hidden hook"))
    fig = plt.figure(figsize=(15, 9.2))
    views = [("z", 4.0, (-8, 8, 17, 27), "Looking down, Z 4.0"), ("x", 4.6, (9, 27, -1, 9), "Along the finger, 4.6 mm to the side"),
             ("y", 11.3, (-9, 9, 2, 9), "Cuticle end, Y 11.3: not held"), ("y", 17.5, (-9, 9, 2, 9), "Shoulders, Y 17.5: no room"),
             ("y", 22.5, (-9, 9, 0, 8), "Side hooks, Y 22.5")]
    for i, (ax, at, lim, title) in enumerate(views):
        a = fig.add_subplot(2, 3, i + 1)
        for k, colour, label in look:
            for j, p in enumerate(polys(cut(m[k], ax, at), 0.01)):
                a.fill(*p.exterior.xy, fc=colour, ec="#333", lw=0.7, label=label if j == 0 else None)
                for h in p.interiors:
                    a.fill(*h.xy, fc="#fbfaf8", ec="#333", lw=0.7)
                    for q in polys(cut(m["core"], ax, at)) if k == "cup1" else ():
                        a.fill(*q.exterior.xy, fc="#9aa3ad", ec="#333", lw=0.7)
        a.set(xlim=lim[:2], ylim=lim[2:], title=title, aspect="equal")
        a.set_facecolor("#fbfaf8")
        if i == 1:
            a.legend(loc="lower left", fontsize=8, facecolor="white", framealpha=1)
    a = fig.add_subplot(2, 3, 6, projection="3d")
    sun = np.array([0.3, 0.5, -0.8]) / np.linalg.norm([0.3, 0.5, -0.8])
    for k, c in (("nail0", (0.93, 0.92, 0.90)), ("key", (0.85, 0.33, 0.17))):
        t = tri(m[k])
        sh = 0.45 + 0.55 * np.clip(t.face_normals @ sun, 0, 1)
        a.add_collection3d(Poly3DCollection(t.triangles, facecolors=np.clip(np.outer(sh, c), 0, 1), edgecolors="none"))
    a.set(xlim=(-8, 8), ylim=(10, 26), zlim=(-2, 14), title="Keyed nail from below")
    a.set_box_aspect((1, 1, 1), zoom=1.7)
    a.view_init(elev=-28, azim=78)
    a.set_axis_off()
    fig.tight_layout()
    fig.savefig(bx.out / "sections.png", dpi=110)


def export(bx):
    """Proof solids as STEP, and the nail in its print pose. Research parts, not for a build."""
    import cadquery as cq
    for k, name in (("nail1", "PROOF_keyed_nail"), ("cup1", "PROOF_cocast_cup")):
        cq.exporters.export(cq.Workplane(obj=bx.load(k)), str(bx.out / f"{name}.step"))
    n = bx.load("nail1").rotate((0, 0, 0), (1, 0, 0), 90)
    n = n.translate((0, 0, -n.BoundingBox().zmin))
    n.exportStl(str(bx.out / "PROOF_keyed_nail_on_edge.stl"), 0.005, 0.08)
    t = trimesh.load(bx.out / "PROOF_keyed_nail_on_edge.stl")
    b = n.BoundingBox()
    bx.note("export", dict(watertight=bool(t.is_watertight), size=[round(v, 2) for v in (b.xlen, b.ylen, b.zlen)]))
    return bool(t.is_watertight)


def judge(rec):
    """Can shape alone replace the adhesive? Anything missing or failing means no."""
    why = []
    g, lim, mk = (rec.get(k) or {} for k in ("gates", "limit", "make"))
    nominal = g.get("nominal_gates") or {}
    if not nominal or not all(nominal.values()):
        why.append("nominal geometry gate missing or failed: " + ", ".join(k for k, v in nominal.items() if not v))
    if g.get("floor_gate_after_tolerance") is not True:
        why.append(f"rubber floor under 0.50 mm once {CAST_TOL} mm error is taken off")
    cut_ = (lim.get("floor_050") or {}).get("cuticle_mm2")
    if not cut_ or min(cut_) < 0.5:                 # at least half a square millimetre each side
        why.append(f"no printable flange undercut at the cuticle end: {cut_} mm2")
    air = [(q["whole_line_in_air_mm2"], q["bead"]) for q in (mk.get("print_on_edge") or {}).get("nail1", [])]
    if not air or max(air)[0] > 0.3:
        why.append("print check missing or a whole line starts in air")
    pull = (mk.get("mould_pull_rubber_in_the_way_mm") or {}).get("nail_cast_in")
    if not pull or any(v[0] > 0.0 for v in pull.values()):
        why.append("mould release missing or blocked")
    return dict(replaces_adhesive=not why, reasons=why)


def verdict(bx):
    rec = {k: json.loads(f.read_text()) for k in ("gates", "limit", "make") if (f := bx.out / f"{k}.json").exists()}
    r = judge(rec)
    bx.note("verdict", r)
    return r["replaces_adhesive"]


STAGES = dict(verdict=verdict, export=export, limit=limit, gates=gates, bounds=bounds, make=make, draw=draw)
