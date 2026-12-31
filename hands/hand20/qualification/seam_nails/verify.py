"""Re-read a built kit and measure it against the locked glove. Run from hands/hand20:

python -m qualification.seam_nails.verify --export NEUTRAL_EXPORT --kit OUT --hero HERO_EXPORT

Uses the written files only, never the builder's own shapes. Each measuring
method is also run on a deliberately wrong input, which it has to reject.
"""
from __future__ import annotations

import argparse
import json
import shutil
import tempfile
from pathlib import Path

import numpy as np
import trimesh
from scipy.spatial import cKDTree
from shapely import affinity
from shapely.geometry import LineString, Point, Polygon, box
from shapely.ops import unary_union

from . import plates, poses, sheets
from .flatten import cut_line, flat_nail, rim, underside
from .source import DIGITS, Export, sha256
from .tools import DOWEL, GAP, WINDOW, Tip, mesh, prism, solid


def load(path):
    m = trimesh.load(path, force="mesh")
    m.merge_vertices()
    return m


def section_area(m, z):
    """Filled area of one layer. trimesh joins the cut lines wrongly now and then, so closed solids are cut by manifold."""
    if m.is_watertight:
        out = Polygon()
        for q in solid(m).slice(float(z)).to_polygons():
            if len(q) > 2:
                out = out.symmetric_difference(Polygon(q).buffer(0))       # a loop inside another one is a hole
        return out
    s = m.section(plane_origin=[0, 0, z], plane_normal=[0, 0, 1])
    if s is None:
        return Polygon()
    p, _ = s.to_2D(to_2D=np.array([[1., 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, -z], [0, 0, 0, 1]]))
    return unary_union([g.buffer(0) for g in p.polygons_full])


def print_check(m, layer=.16):
    """Loose bodies, bed contact, unsupported area per layer and lines too thin for a .4 nozzle."""
    zs = np.arange(layer / 2, m.bounds[1, 2], layer)
    last, over, thin, where = None, 0., 0., 0.
    for z in zs:
        a = section_area(m, z)
        if last is not None:
            air = a.difference(last.buffer(layer * 1.05)).buffer(-.05).buffer(.05).area
            if air > over:
                over, where = air, float(z)
        lost = a.difference(a.buffer(-.19).buffer(.2)).area
        thin = max(thin, lost)
        last = a
    return {"watertight": bool(m.is_watertight), "bodies": len(m.split(only_watertight=False)),
            "bed_z": round(float(m.bounds[0, 2]), 4), "size_mm": m.extents.round(2).tolist(),
            "worst_layer_in_air_mm2": round(over, 2), "at_z": round(where, 2),
            "worst_layer_too_thin_mm2": round(thin, 3)}


def gap(m, other, n=6000, seed=3):
    """Smallest distance from a surface to another, by sampling."""
    p, _ = trimesh.sample.sample_surface(m, n, seed=seed)
    p = np.vstack([p, m.vertices])
    if len(other.faces) > 60000:            # the contact dots: so finely meshed that corners are enough
        v = other.vertices
        # No corner further out than a distance already found can be the nearest one.
        far = cKDTree(p).query(v[::97])[0].min() + 1e-6
        v = v[((v > p.min(0) - far) & (v < p.max(0) + far)).all(1)]
        return cKDTree(p).query(v)[0]
    return trimesh.proximity.closest_point(other, p)[1]


def crop(m, bounds, pad):
    c = m.triangles_center
    k = ((c > bounds[0] - pad) & (c < bounds[1] + pad)).all(1)
    return m.submesh([np.flatnonzero(k)], append=True, repair=False)


def moved(m, x=0., y=0., z=0., turn=0., pivot=(0, 0, 0)):
    t = np.eye(4)
    c, s = np.cos(np.radians(turn)), np.sin(np.radians(turn))
    p = np.array(pivot, float)
    t[:2, :2] = [[c, -s], [s, c]]
    t[:3, 3] = p - t[:3, :3] @ p + [x, y, z]
    return m.transform(t[:3])


def touchable(tip):
    """The part of a fingertip a gauge can reach. Same answers, far fewer triangles."""
    return tip.trim_by_plane([0, 0, 1], 1.5).trim_by_plane([0, 1, 0], -3.)


def hits(g, tip):
    return (g ^ tip).volume() > .02


def seated(g, tip, **kw):
    """Height at which the gauge comes to rest, 0 is its drawn position."""
    lo, hi = -1.5, 6.
    if hits(moved(g, z=hi, **kw), tip):
        return hi
    for _ in range(12):
        mid = .5 * (lo + hi)
        lo, hi = (mid, hi) if hits(moved(g, z=mid, **kw), tip) else (lo, mid)
    return hi


def slack(g, tip, floor, pivot, spare=.2):
    """How far the gauge can shift while it stays within `spare` of fully down."""
    out = {}
    for name, sign, top in (("x", 1, 3), ("x", -1, 3), ("y", 1, 3), ("y", -1, 3), ("turn", 1, 15), ("turn", -1, 15)):
        lo, hi = 0., float(top)
        for _ in range(8):
            mid = .5 * (lo + hi)
            free = not hits(moved(g, z=floor + spare, pivot=pivot, **{name: sign * mid}), tip)
            lo, hi = (mid, hi) if free else (lo, mid)
        out[f"{name}{'+' if sign > 0 else '-'}"] = round(lo, 2)
    return out


def best_seat(g, tip, home):
    """Lowest rest height of a gauge on some finger, over small shifts."""
    return min(seated(g, tip, x=home[0] + x, y=home[1] + y) for x in (-.6, 0, .6) for y in (-1., -.5, 0, .5, 1.))


def page_check(pdf, paper, flats, marks=None):
    """Rasterise at 600 dpi. Measure the size and the place of the square, the bar and every nail, and each centre tick."""
    import pymupdf
    page = pymupdf.open(pdf)[0]
    k = 600 / 25.4
    pix = page.get_pixmap(matrix=pymupdf.Matrix(600 / 72, 600 / 72), colorspace=pymupdf.csGRAY)
    ink = np.frombuffer(pix.samples, np.uint8).reshape(pix.height, pix.stride)[:, :pix.width] < 128
    pw, ph = sheets.PAPER[paper]
    ox, oy = (pw - sheets.W) / 2, (ph - sheets.H) / 2

    def seen(x0, y0, x1, y1):
        """Box of the ink inside a window, in sheet mm."""
        i, j = int((oy + y0) * k), int((ox + x0) * k)
        a = ink[i:int((oy + y1) * k), j:int((ox + x1) * k)]
        r, c = np.flatnonzero(a.any(1)), np.flatnonzero(a.any(0))
        if not len(c):
            return np.full((2, 2), np.nan)
        return np.array([[j + c[0], i + r[0]], [j + c[-1] + 1, i + r[-1] + 1]]) / k - [ox, oy]

    def off(got, want):
        size, place = np.ptp(got, 0) - np.ptp(want, 0), got.mean(0) - np.mean(want, 0)
        return [float(np.nan_to_num(abs(q), nan=99.).max()) for q in (size, place)]

    y = sheets.TOP
    bar = np.nan_to_num(seen(29, y + 9.5, 133, y + 10.5)[:, 0], nan=-99.)      # length only, its ticks hang below it
    errors = [off(seen(-1, y - .7, 21, y + 21), np.array([[-.125, y - .125], [20.125, y + 20.125]])),
              [float(abs(np.ptp(bar) - 100.25)), float(abs(bar.mean() - 80))]]
    ticks = []
    for _, p, cut, tip, b in sheets.layout(flats, marks):
        errors.append(off(seen(b[0] - .7, b[1] - .7, b[2] + .7, b[3] + .7), np.array([p.min(0) - .075, p.max(0) + .075])))
        for x, y0, y1 in ((tip, b[1] - 4, b[1] - 1.2), (cut, b[3] + 1.2, b[3] + 4)):
            ticks.append(abs(float(np.nan_to_num(seen(x - 1, y0, x + 1, y1)[:, 0].mean(), nan=99.)) - x))
    err, place = zip(*errors)
    rows, cols = np.flatnonzero(ink.any(1)), np.flatnonzero(ink.any(0))
    margin = min(rows[0], cols[0], pix.height - rows[-1], pix.width - cols[-1]) / k
    return {"worst_error_mm": round(float(max(err)), 3), "worst_place_error_mm": round(float(max(place)), 3),
            "worst_tick_error_mm": round(float(max(ticks)), 3), "nails_measured": len(errors) - 2, "margin_mm": round(float(margin), 2),
            "page_mm": [round(page.rect.width / 72 * 25.4, 2), round(page.rect.height / 72 * 25.4, 2)]}


def arc(nail, axis, at):
    """Length over the curved nail along one straight cut: half the outline of the film's cross section."""
    s = nail.section(plane_origin=np.eye(3)[axis] * at, plane_normal=np.eye(3)[axis])
    return .5 * s.length - .12


def dent(p):
    """Most inward turn along a closed line in degrees. A clean nail outline never turns inward."""
    d = np.roll(p, -1, 0) - p
    e = np.roll(d, -1, 0)
    return float(np.degrees(np.arctan2(d[:, 0] * e[:, 1] - d[:, 1] * e[:, 0], (d * e).sum(1))).min())


def flat_across(flat, frac):
    p = Polygon(flat)
    x0, y0, x1, y1 = p.bounds
    y = y0 + frac * (y1 - y0)
    return p.intersection(LineString([(x0 - 1, y), (x1 + 1, y)])).length


def size_wrong(nail, flat, x, limit=.2) -> dict:
    """Which of a flat pattern's two sizes disagree with lengths measured straight on the CAD nail."""
    return {"flat width": abs(arc(nail, 1, nail.bounds[:, 1].mean()) - flat_across(flat, .5)) >= limit,
            "flat length": abs(arc(nail, 0, x) - np.ptp(np.asarray(flat)[:, 1])) >= limit}


PARTS = (*DIGITS, *(f"{d}-near" for d in DIGITS), "swap", "paper", "poses", "plates")


def one_near(ex, kit, doc, d):
    """Print checks and distances of one finger's tools, the half that needs no motion."""
    fm, gm = load(kit / f"stl/{d}_form.stl"), load(kit / f"stl/{d}_gauge.stl")
    r = {"form_print": print_check(fm), "gauge_print": print_check(gm)}
    gm.apply_transform(np.array(doc["nails"][d]["finger_from_bed"]["gauge"]))
    glove, nail = ex.glove(d), ex.nail(d)
    tip = Tip(glove)
    r["gauge_to_knit_min_mm"] = round(float(gap(gm, mesh(tip.outside)).min()), 3)
    here = ex.parts[f"balanced_{d}_nail"]["body"]
    pads = [ex.local(n, d) for n, q in ex.parts.items() if (n.endswith("_pad") or "dots" in n) and q["body"] == here]
    r["contact_parts_compared"] = len(pads)
    r["nail_to_contact_pad_mm"] = round(min(float(gap(nail, o).min()) for o in pads), 2)
    r["gauge_to_contact_pad_mm"] = round(min(float(gap(gm, o).min()) for o in pads), 2)
    r["hits_neighbour_on_hand_mm3"] = round((solid(gm) ^ (solid(glove) - tip.outside)).volume(), 1)
    return r


def home(g, tip):
    """Where the gauge ends up when pressed down and pushed back towards the knuckle."""
    rest = seated(g, tip)
    y = max((k * -.05 for k in range(12) if seated(g, tip, y=k * -.05) <= rest + .1), key=abs)
    return y, seated(g, tip, y=y)


def one_digit(ex, kit, doc, d):
    row = doc["nails"][d]
    glove, nail = ex.glove(d), ex.nail(d)
    fm, gm = load(kit / f"stl/{d}_form.stl"), load(kit / f"stl/{d}_gauge.stl")
    r = {}
    fm.apply_transform(np.array(row["finger_from_bed"]["form"]))
    gm.apply_transform(np.array(row["finger_from_bed"]["gauge"]))
    # Form against the inside of the knit, away from its own rear face and socket.
    p, _ = trimesh.sample.sample_surface(fm, 6000, seed=2)
    rear = (p[:, 1] < -4.9) | ((np.hypot(p[:, 0], p[:, 2]) < DOWEL / 2 + .8) & (p[:, 1] < 14))
    r["form_to_knit_max_mm"] = round(float(trimesh.proximity.closest_point(crop(glove, fm.bounds, 4), p[~rear])[1].max()), 3)
    tip, g = Tip(glove), solid(gm)
    r["form_knit_overlap_mm3"] = round((solid(fm) ^ tip.knit).volume(), 3)
    r["lifts_off_clear"] = not any(hits(moved(g, z=z), tip.outside) for z in np.arange(0, 9, .5))
    # The nail window is the largest hole. The centre notches widen it, never narrow it.
    s = section_area(gm, gm.bounds[1, 2] - .8)
    s = max(getattr(s, "geoms", [s]), key=lambda q: q.area)
    window = Polygon(max(s.interiors, key=lambda q: Polygon(q).area))
    top = touchable(tip.outside)
    y, z = home(g, top)
    r["home_mm"] = [round(y, 2), round(z, 2)]
    window = affinity.translate(window, 0, y)
    shadow = Polygon(outline_from_above(nail))
    air = [window.exterior.distance(q) for q in map(Point, shadow.exterior.coords)]
    r["nail_inside_window"] = bool(window.contains(shadow))
    r["window_air_mm"] = [round(min(air), 3), round(max(air), 3)]
    pivot = np.mean([row["cuticle_mark"], row["tip_mark"]], 0)
    r["rest_height_mm"] = round(seated(g, top), 2)
    r["slack"] = slack(g, top, r["rest_height_mm"], pivot)
    # Flat pattern against lengths measured straight off the CAD nail.
    flat = np.array(row["flat_outline_mm"])
    r["width_over_nail_mm"] = round(arc(nail, 1, nail.bounds[:, 1].mean()), 2)
    r["width_flat_mm"] = round(flat_across(flat, .5), 2)
    r["length_over_nail_mm"] = round(arc(nail, 0, pivot[0]), 2)
    r["length_flat_mm"] = round(float(np.ptp(flat[:, 1])), 2)
    r["size_wrong"] = [k for k, no in size_wrong(nail, flat, pivot[0]).items() if no]
    return r


def on_finger(kit, doc, d):
    m = load(kit / f"stl/{d}_gauge.stl")
    m.apply_transform(np.array(doc["nails"][d]["finger_from_bed"]["gauge"]))
    return solid(m)


def swaps(ex, kit, doc):
    """A gauge on the wrong finger, and a left hand gauge on the right finger."""
    tips = {d: touchable(Tip(ex.glove(d)).outside) for d in DIGITS}
    out = {"wrong_finger_extra_height_mm": {}, "left_hand_gauge_extra_height_mm": {}}
    for a in DIGITS:
        g = on_finger(kit, doc, a)
        base = seated(g, tips[a])
        out["wrong_finger_extra_height_mm"][a] = {
            b: round(best_seat(g, tips[b], (0, _apex(tips[b]) - _apex(tips[a]))) - base, 2) for b in DIGITS if b != a}
        out["left_hand_gauge_extra_height_mm"][a] = round(best_seat(g.mirror([1, 0, 0]), tips[a], (0, 0)) - base, 2)
    return out


def paper(ex, kit, doc, hero=None):
    flats = {d: np.array(doc["nails"][d]["flat_outline_mm"]) for d in DIGITS}
    marks = {d: np.array(doc["nails"][d]["flat_marks_mm"]) for d in DIGITS}
    out = {"paper": {p: page_check(kit / f"nails_{p}.pdf", p, flats, marks) for p in sheets.PAPER},
           "sharpest_dent_deg": {d: round(dent(p), 2) for d, p in flats.items()},
           "negative_controls": controls(ex, kit, doc, flats)}
    if hero:
        hx = Export(hero)
        out["hero_pattern_change_mm"] = {
            d: round(Polygon(flats[d]).hausdorff_distance(Polygon(cut_line(flat_nail(hx.nail(d))["flat"])[0])), 3) for d in DIGITS}
    return out


def plate_files(kit):
    out = {"plates": {n: plates.check(kit / f"{n}.3mf", kit / "stl", n) for n in plates.PLATES}}
    with tempfile.TemporaryDirectory() as t:
        f, c = Path(t) / "bad.3mf", {}
        for name, kw in (("3MF in inches", {"unit": "inch"}), ("3MF at 97%", {"scale": .97})):
            plates.write(f, kit / "stl", "middle_trial", **kw)
            c[name] = not plates.check(f, kit / "stl", "middle_trial")["ok"]
        shutil.copytree(kit / "stl", Path(t) / "stl")
        shutil.copy(kit / "stl/ring_gauge.stl", Path(t) / "stl/middle_gauge.stl")
        plates.write(f, Path(t) / "stl", "middle_trial")
        c["3MF with the ring gauge named middle"] = not plates.check(f, kit / "stl", "middle_trial")["ok"]
    return {**out, "plate_controls": c}


def measure(part, export, kit, hero=None):
    ex, kit = Export(export), Path(kit)
    doc = json.loads((kit / "manifest.json").read_text())
    for f, h in doc["files"].items():
        if sha256(kit / f) != h:
            raise ValueError(f"{f} changed after the build")
    d, _, near = part.partition("-")
    if d in DIGITS:
        got = {"digits": {d: one_near(ex, kit, doc, d) if near else one_digit(ex, kit, doc, d)}}
    elif part == "poses":
        if not hero:
            raise ValueError("the poses part needs the hero export")
        got = poses.check(ex, Export(hero), kit, doc)
    elif part == "plates":
        got = plate_files(kit)
    else:
        got = swaps(ex, kit, doc) if part == "swap" else paper(ex, kit, doc, hero)
    return {"kit_manifest_sha256": sha256(kit / "manifest.json"), **got}


def collect(kit):
    """Join the parts and judge them. Refuses missing parts and parts from another build."""
    kit = Path(kit)
    want = sha256(kit / "manifest.json")
    out = {"kit_manifest_sha256": want, "digits": {}}
    for part in PARTS:
        q = json.loads((kit / f"verify_{part}.json").read_text())
        if q.pop("kit_manifest_sha256") != want:
            raise ValueError(f"verify_{part}.json belongs to another build")
        for d, r in q.pop("digits", {}).items():
            out["digits"].setdefault(d, {}).update(r)
        out.update(q)
    out["pass"], out["failed"] = judge(out)
    (kit / "verify.json").write_text(json.dumps(out, indent=1) + "\n")
    return out


def outline_from_above(nail):
    """The nail's outline seen from straight above."""
    return rim(underside(nail))[:, :2]


def _apex(tip):
    return tip.bounding_box()[4]


def controls(ex, kit, doc, flats):
    """Every entry must be True, meaning the wrong input was caught."""
    c = {}
    with tempfile.TemporaryDirectory() as t:
        bad = Path(t) / "bad.pdf"
        sheets.pdf(bad, flats, [], "a4", scale=.97)               # the usual "fit to page" mistake
        c["page printed at 97%"] = page_check(bad, "a4", flats)["worst_error_mm"] > .2
        sheets.pdf(bad, flats, [], "a4", marks={d: np.array([[.5, 0], [.5, 0]]) for d in DIGITS})
        c["centre ticks half a mm off"] = page_check(bad, "a4", flats, {d: np.zeros((2, 2)) for d in DIGITS})["worst_tick_error_mm"] > .3
        # A file that is not the locked nail.
        f = Path(t) / "export"
        shutil.copytree(ex.folder / "stl", f / "stl")
        (f / "reference").mkdir()
        shutil.copy(ex.folder / "reference/balanced_glove.stl", f / "reference")
        shutil.copy(ex.folder / "manifest.json", f)
        shutil.copy(f / "stl/balanced_ring_nail.stl", f / "stl/balanced_index_nail.stl")
        try:
            Export(f)
            c["ring nail file in place of index"] = False
        except ValueError:
            c["ring nail file in place of index"] = True
    # Judged by the same rule as the real pattern, and for every nail.
    c["straight down outline used as the pattern"] = all(
        any(size_wrong(n, outline_from_above(n), np.mean([doc["nails"][d][k][0] for k in ("cuticle_mark", "tip_mark")])).values())
        for d in DIGITS for n in [ex.nail(d)])
    c["cut line with a .3 mm dent"] = dent(np.vstack([flats["index"][:40], flats["index"][40:41] * .965, flats["index"][41:]])) < -.2
    g, tip = on_finger(kit, doc, "index"), Tip(ex.glove("index")).outside
    c["gauge pushed 1 mm into the finger"] = hits(moved(g, z=-1.), tip)
    c["gauge shifted 1 mm sideways"] = hits(moved(g, x=1.), tip)
    # A wall that reaches below the widest line would drag the nail when lifted.
    b = tip.bounding_box()
    low = prism(box(b[0] - 3, 6, b[3] + 3, b[4] + 3), -5, 8) - Tip(ex.glove("index")).grown(GAP)
    c["gauge with an undercut"] = any(hits(moved(low, z=z), tip) for z in np.arange(0, 9, .5))
    thin = mesh(prism(box(0, 0, .25, 10), 0, 3) + prism(box(0, 0, 10, 2), 0, 3))
    c["wall thinner than the nozzle"] = print_check(thin)["worst_layer_too_thin_mm2"] > 1
    shelf = mesh(prism(box(0, 0, 4, 4), 0, 5) + prism(box(0, 0, 12, 4), 4, 5))
    c["shelf printed over air"] = print_check(shelf)["worst_layer_in_air_mm2"] > 10
    return {k: bool(v) for k, v in c.items()}


def judge(out):
    bad = []
    for d, r in out["digits"].items():
        for k in ("form_print", "gauge_print"):
            q = r[k]
            if not q["watertight"] or q["bodies"] != 1 or abs(q["bed_z"]) > .001:
                bad.append(f"{d} {k}: not one closed body on the bed")
            if q["worst_layer_in_air_mm2"] > 8:
                bad.append(f"{d} {k}: needs support")
            if q["worst_layer_too_thin_mm2"] > 1:
                bad.append(f"{d} {k}: wall too thin for the nozzle")
        rules = [(r["form_to_knit_max_mm"] < .05, "form differs from the space in the glove"),
                 (r["form_knit_overlap_mm3"] < .5, "form cuts into the knit"),
                 (r["gauge_to_knit_min_mm"] > GAP - .05, "gauge too close to the knit"),
                 (r["lifts_off_clear"], "gauge catches when lifted"),
                 (r["nail_inside_window"] and r["window_air_mm"][0] > WINDOW - .12, "window clips the nail"),
                 (r["nail_to_contact_pad_mm"] > 1, "nail reaches the contact pad")]
        bad += [f"{d}: {text}" for ok, text in rules if not ok] + [f"{d}: {text}" for text in r["size_wrong"]]
    bad += [f"{d}: cut line has a dent" for d, t in out["sharpest_dent_deg"].items() if t < -.2]
    bad += [f"{p}: page scale" for p, q in out["paper"].items() if q["worst_error_mm"] > .1 or q["margin_mm"] < 5]
    bad += [f"{p}: a nail or tick is out of place" for p, q in out["paper"].items()
            if max(q["worst_place_error_mm"], q["worst_tick_error_mm"]) > .1 or q["nails_measured"] != 10]
    bad += [f"{n}.3mf: not the tools at true size, flat on the bed" for n, q in out["plates"].items() if not q["ok"]]
    bad += [f"control not caught: {k}" for k, ok in {**out["negative_controls"], **out["plate_controls"]}.items() if not ok]
    bad += poses.judge(out)
    return not bad, bad


if __name__ == "__main__":
    a = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    a.add_argument("--export", required=True)
    a.add_argument("--kit", required=True)
    a.add_argument("--hero", help="needed for the poses part and for a full run")
    a.add_argument("--part", choices=PARTS, help="measure one part only, parts may run side by side")
    a.add_argument("--collect", action="store_true", help="join finished parts and judge them")
    a = a.parse_args()
    if not a.collect:
        for part in [a.part] if a.part else PARTS:
            got = measure(part, a.export, a.kit, a.hero)
            (Path(a.kit) / f"verify_{part}.json").write_text(json.dumps(got, indent=1) + "\n")
        if a.part:
            raise SystemExit(0)
    result = collect(a.kit)
    print("PASS" if result["pass"] else "FAIL", *result["failed"], sep="\n")
    raise SystemExit(0 if result["pass"] else 1)
