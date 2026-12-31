"""Does the written pattern land on the exported film, in the neutral and in the hero pose?

Starts from the cut file a cutter would use, not from the builder's shapes.

The gauge is only for a finger held straight on its form. A curled last joint pushes the
knit up behind the cuticle, right under the gauge's rear bar. That is measured, not judged.
"""
from __future__ import annotations

import re

import numpy as np
import trimesh
from shapely import affinity
from shapely.geometry import MultiPoint, Point, Polygon

from . import tools
from .flatten import flat_nail, rim, underside
from .source import DIGITS, link

EDGE, SEAT, SHAPE, SKIN = .15, .08, .05, .10         # most allowed, mm


def cut_file(path) -> dict:
    """The five closed lines of nails_cut_only.svg, centred, fingertip towards +y."""
    text = path.read_text()
    w, h, vw, vh = map(float, re.search(r'width="([\d.]+)mm" height="([\d.]+)mm" viewBox="0 0 ([\d.]+) ([\d.]+)"', text).groups())
    out = {}
    for d, line in re.findall(r'<path d="M([^"]+) Z" id="(\w+)"', text):
        p = np.array([q.split(",") for q in d.split(" L")], float) * [w / vw, -h / vh]
        out[line] = p - .5 * (p.min(0) + p.max(0))
    return out


def edge_error(cut, unrolled) -> float:
    """Largest distance between a cut line and the unrolled film edge, laid middle on middle."""
    a, b = Polygon(cut), Polygon(unrolled)
    b = affinity.translate(b, *np.subtract(a.centroid.coords[0], b.centroid.coords[0]))
    return float(max(max(b.exterior.distance(Point(p)) for p in a.exterior.coords),
                     max(a.exterior.distance(Point(p)) for p in b.exterior.coords)))


def stand_off(nail, tip) -> float:
    """Largest distance from the film's underside to the outside of the knit."""
    m = tools.mesh(tip.outside.trim_by_plane([0, 1, 0], 4.).trim_by_plane([0, 0, 1], 0.))
    u = underside(nail)
    p = np.vstack([trimesh.sample.sample_surface(u, 1200, seed=1)[0], u.vertices])
    return float(trimesh.proximity.closest_point(m, p)[1].max())


def curves(nail) -> tuple[float, float]:
    """Height of the bow from cuticle to tip, and of the crown from side to side at the middle."""
    p, out = nail.bounds.mean(0), []
    for along, across in ((1, 0), (0, 1)):
        s = underside(nail).section(plane_origin=p, plane_normal=np.eye(3)[across])
        q = s.vertices[np.argsort(s.vertices[:, along])]
        a, b = q[0], q[-1]
        out.append(float((q[:, 2] - np.interp(q[:, along], [a[along], b[along]], [a[2], b[2]])).max()))
    return out[0], out[1]


def top(tip, y0):
    """Back of the fingertip from `y0` to the tip."""
    return tip.outside.trim_by_plane([0, 1, 0], y0).trim_by_plane([0, 0, 1], 2.)


def apart(a, b) -> float:
    """Largest distance from the skin of `a` to the skin of `b`, away from the flat cuts."""
    pa, mb = tools.mesh(a), tools.mesh(b)
    lo = pa.bounds[0]
    v = pa.vertices[(pa.vertices[:, 1] > lo[1] + .5) & (pa.vertices[:, 2] > lo[2] + .5)]
    return float(trimesh.proximity.closest_point(mb, v)[1].max())


def beside(nail, tip) -> list:
    """Knit showing left and right of the nail at mid length, seen from above."""
    y = float(nail.bounds[:, 1].mean())
    b = tip.outside.trim_by_plane([0, 1, 0], y - .05).trim_by_plane([0, -1, 0], -y - .05).bounding_box()
    x = nail.section(plane_origin=[0, y, 0], plane_normal=[0, 1, 0]).vertices[:, 0]
    return [round(float(x.min() - b[0]), 2), round(float(b[3] - x.max()), 2)]


def ring_length(area) -> float:
    return MultiPoint(area.exterior.coords).convex_hull.length


def pull_out(form, glove, back=55.) -> dict:
    """How much longer the knit must get, all round, to let the stiff form slide out towards the cuff."""
    front, need, where = 0., 0., None
    g = tools.solid(glove).transform(tools.UPRIGHT)
    f = form.transform(tools.UPRIGHT)
    box = f.bounding_box()
    for y in np.arange(box[5] - .5, -back, -1.):
        if y > box[2]:
            front = max(front, ring_length(tools.area(f.slice(float(y)))))
        holes = [Polygon(r) for r in g.slice(float(y)).to_polygons() if len(r) > 2]
        holes = [h for h in holes if h.contains(Point(0, 0))]
        if len(holes) < 2 or not front:         # the outside and the space inside
            continue
        free = ring_length(min(holes, key=lambda h: h.area))
        if front / free - 1 > need:
            need, where = front / free - 1, float(y)
    return {"knit_must_stretch_pct": round(100 * need, 1), "at_mm_from_last_joint": where}


def right_handed(ex) -> dict:
    """Is this a right hand, and is the finger frame the one the tools and the page assume?"""
    w = ex.manifest["world_from_body"]
    into = np.linalg.inv(np.array(w["middle_dip"]))
    x = {d: float((into @ np.array(w[link(d)]))[0, 3]) for d in DIGITS}
    pad = {d: float(ex.local(f"balanced_{d}_pad", d).bounds[:, 2].mean() - ex.nail(d).bounds[:, 2].mean()) for d in DIGITS}
    up = {d: float(ex.nail(d).bounds[:, 1].mean()) for d in DIGITS}
    return {"thumb_to_little_left_to_right": x["thumb"] < 0 and x["index"] < x["middle"] < x["ring"] < x["little"],
            "nail_on_the_back": all(v < 0 for v in pad.values()), "tips_point_up": all(v > 0 for v in up.values()),
            "not_mirrored": all(np.linalg.det(np.array(w[link(d)])[:3, :3]) > .999 for d in DIGITS)}


def check(ex, hx, kit, doc) -> dict:
    from . import verify as v
    cut, out = cut_file(kit / "nails_cut_only.svg"), {"digits": {}}
    flats = {}
    for d in DIGITS:
        r, tips, nails = {}, {}, {}
        for pose, e in (("neutral", ex), ("hero", hx)):
            nail, tip = e.nail(d), tools.Tip(e.glove(d))
            tips[pose], nails[pose] = tip, nail
            flat = flat_nail(nail)["flat"]
            flats.setdefault(d, flat)
            edge = rim(underside(nail))
            bow, crown = curves(nail)
            r[pose] = {"cut_to_film_edge_max_mm": round(edge_error(cut[d], flat), 3),
                       "cut_line_length_mm": round(Polygon(cut[d]).length, 2),
                       "film_edge_length_on_finger_mm": round(float(np.linalg.norm(edge - np.roll(edge, 1, 0), axis=1).sum()), 2),
                       "underside_to_knit_max_mm": round(stand_off(nail, tip), 3),
                       "bow_mm": round(bow, 3), "crown_mm": round(crown, 3)}
        y0 = float(nails["neutral"].bounds[0, 1]) - .5          # compared from the cuticle to the tip
        a, b = (top(tips[k], y0) for k in ("neutral", "hero"))
        r["hero_skin_apart_mm"] = round(max(apart(a, b), apart(b, a)), 3)
        r["gauge_in_hero_knit_mm3"] = round((v.on_finger(kit, doc, d) ^ tips["hero"].outside).volume(), 2)
        fm = tools.solid(v.load(kit / f"stl/{d}_form.stl")).transform(np.array(doc["nails"][d]["finger_from_bed"]["form"])[:3])
        r["knit_beside_nail_mm"] = beside(nails["neutral"], tips["neutral"])
        r["form_pull_out"] = pull_out(fm, ex.glove(d))
        out["digits"][d] = {"poses": r}
    out["right_hand"] = right_handed(ex)
    mirror = {"world_from_body": {k: (np.diag([-1, 1, 1, 1]) @ np.array(m)).tolist() for k, m in ex.manifest["world_from_body"].items()}}
    wrong = type("Mirrored", (), {"manifest": mirror, "local": ex.local, "nail": ex.nail})()
    tip, nail = tools.Tip(ex.glove("index")), ex.nail("index")
    lifted, flatter = nail.copy(), nail.copy()
    lifted.apply_translation([0, 0, .15])
    flatter.vertices[:, 2] *= .9
    out["pose_controls"] = {k: bool(ok) for k, ok in {
        "ring pattern on the index film": edge_error(cut["ring"], flats["index"]) > EDGE,
        "mirrored little pattern": edge_error(cut["little"] * [-1, 1], flats["little"]) > EDGE,
        "cut file at 97%": edge_error(cut["index"] * .97, flats["index"]) > EDGE,
        "film .15 mm off the knit": stand_off(lifted, tip) > SEAT,
        "film a tenth too flat": max(abs(np.subtract(curves(flatter), curves(nail)))) > SHAPE,
        "left hand": not all(right_handed(wrong).values())}.items()}
    return out


def judge(out) -> list:
    bad = []
    for d, q in out["digits"].items():
        r = q["poses"]
        n, h = r["neutral"], r["hero"]
        rules = [(max(n["cut_to_film_edge_max_mm"], h["cut_to_film_edge_max_mm"]) < EDGE, "cut line is not the film's edge"),
                 (max(n["underside_to_knit_max_mm"], h["underside_to_knit_max_mm"]) < SEAT, "film stands off the knit"),
                 (max(abs(n[k] - h[k]) for k in ("bow_mm", "crown_mm")) < SHAPE, "film is curved differently in hero"),
                 (r["hero_skin_apart_mm"] < SKIN, "fingertip under the nail differs in hero")]
        bad += [f"{d}: {t}" for ok, t in rules if not ok]
    bad += [f"right hand: {k}" for k, ok in out["right_hand"].items() if not ok]
    return bad + [f"control not caught: {k}" for k, ok in out["pose_controls"].items() if not ok]
