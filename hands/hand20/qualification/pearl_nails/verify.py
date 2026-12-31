"""Re-read a built kit and measure it against the locked exports. Run from hands/hand20:

python -m qualification.pearl_nails.verify --export NEUTRAL --hero HERO --kit OUT

`--part NAME` measures one part, so parts can run side by side. `--collect` joins and judges them.
Uses the written files only. Every measuring method is also run on wrong input it has to reject.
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
from shapely.geometry import Point, Polygon, box
from shapely.ops import unary_union

from qualification.seam_nails import verify as v
from qualification.seam_nails.tools import BACK, DOWEL, DOWEL_DEEP, GAP, LETTERS, UPRIGHT, WINDOW, area, letter, prism, solid

from . import sheets
from .source import DIGITS, LETTER, SKIN, STAMP, Export, link, locked_pair, seam, sha256
from .tools import Tip, _p, mesh

BRIDGE = 1.2                    # widest strip a layer may print over air, the letter roofs


def print_check(m, layer=.16):
    """Closed body, bed contact, widest unsupported strip and anything thinner than the nozzle."""
    last, wide, thin = None, 0., 0.
    for z in np.arange(layer / 2, m.bounds[1, 2], layer):
        a = v.section_area(m, z)
        if last is not None:
            air = a.difference(last.buffer(layer * 1.05))
            while air.buffer(-wide / 2 - .05).area > 0:
                wide += .1
        thin = max(thin, a.difference(a.buffer(-.19).buffer(.2)).area)
        last = a
    return {"watertight": bool(m.is_watertight), "bodies": len(m.split(only_watertight=False)),
            "bed_z": round(float(m.bounds[0, 2]), 4), "bed_area_mm2": round(v.section_area(m, .02).area, 1),
            "size_mm": m.extents.round(2).tolist(), "volume_mm3": round(float(m.volume), 1),
            "widest_strip_over_air_mm": round(wide, 1), "worst_layer_too_thin_mm2": round(thin, 2)}


def outline_error(ink, k, at, p, w):
    """Largest distance between a drawn line and its expected outline, both ways, in mm, line width taken off."""
    r = Polygon(p).exterior
    x0, y0, x1, y1 = (int(round(c)) for c in np.array(r.bounds) * k + np.array([*at, *at]) * k + [-24, -24, 24, 24])
    y, x = np.nonzero(ink[y0:y1, x0:x1])
    if not len(x):
        return 99.
    q = np.c_[(x + x0 + .5) / k - at[0], (y + y0 + .5) / k - at[1]]
    line = np.array([r.interpolate(s).coords[0] for s in np.arange(0, r.length, .05)])
    d = cKDTree(line).query(q)[0]
    near = d < .3                                       # farther ink is text, ticks or a neighbour
    return max(0., float(max(np.percentile(d[near], 99) if near.any() else 99., cKDTree(q).query(line)[0].max())) - w / 2)


def tick_error(ink, k, at, kit):
    """Farthest any centre tick is drawn from the line through its two notch points, in mm."""
    worst = 0.
    for _, a, b in sheets.ticks(kit):
        u = (b - a) / np.linalg.norm(b - a)
        for f in (.2, .5, .8):
            c = a + f * (b - a)
            s = np.arange(-1.2, 1.2, .01)
            q = ((c + np.outer(s, [-u[1], u[0]]) + at) * k).astype(int)
            on = ink[q[:, 1], q[:, 0]]
            worst = max(worst, abs(float(s[on].mean())) if on.any() else 99.)
    return round(worst, 3)


def pages_check(pdf, paper, kit):
    """Rasterise all four pages at 600 dpi and compare with the outlines in the manifest."""
    import pymupdf
    book, k = pymupdf.open(pdf), 600 / 25.4
    pw, ph = sheets.PAPER[paper]
    at = ((pw - sheets.W) / 2, (ph - sheets.H) / 2)
    out = {"pages": len(book), "margin_mm": 99., "outline_error_mm": {}}
    for n, (page, drawn) in enumerate(zip(book, sheets.pages(kit)), 1):
        pix = page.get_pixmap(matrix=pymupdf.Matrix(600 / 72, 600 / 72), colorspace=pymupdf.csGRAY)
        grey = np.frombuffer(pix.samples, np.uint8).reshape(pix.height, pix.stride)[:, :pix.width]
        ink = grey < 128
        r, c = np.flatnonzero((grey < 250).any(1)), np.flatnonzero((grey < 250).any(0))
        out["margin_mm"] = min(out["margin_mm"], round(min(r[0], c[0], pix.height - r[-1], pix.width - c[-1]) / k, 2))
        for j, (tag, p, w) in enumerate(sheets.tagged(drawn)):
            out["outline_error_mm"][f"{n} {tag} {j}"] = round(outline_error(ink, k, at, p, w), 3)
        if n == 1:
            out["tick_error_mm"] = tick_error(ink, k, at, kit)
        out["pages_stamped"] = out.get("pages_stamped", 0) + (STAMP in page.get_text())
        if n == 1:                                      # the two 100 mm bars, in plain page mm
            row = ink[int((at[1] + 26.6) * k):int((at[1] + 27.4) * k), int((at[0] + 28) * k):int((at[0] + 132) * k)].any(0)
            col = ink[int((at[1] + 46) * k):int((at[1] + 150) * k), int((at[0] + 179.6) * k):int((at[0] + 180.4) * k)].any(1)
            out["bars_mm"] = [round(float(np.ptp(np.flatnonzero(a)) + 1) / k - .25, 2) if a.any() else 0. for a in (row, col)]
    out["worst_error_mm"] = max(out["outline_error_mm"].values())
    return out


def svg_check(kit_dir, kit):
    """Cut file: real mm, and each path the same as the manifest outline."""
    import re
    s = (kit_dir / "nails_cut_only.svg").read_text()
    w, h, vw, vh = map(float, re.search(r'width="([\d.]+)mm" height="([\d.]+)mm" viewBox="0 0 ([\d.]+) ([\d.]+)"', s).groups())
    worst = abs(w - vw) + abs(h - vh)
    for d in DIGITS:
        p = np.array([list(map(float, q.split(","))) for q in re.search(rf'<path d="M([^"]+) Z" id="{d}"', s).group(1).split(" L")])
        q = np.array(kit["nails"][d]["flat_outline_mm"]) * [1, -1]
        worst = max(worst, float(np.abs((p - p.min(0)) - (q - q.min(0))).max()))
    return round(worst, 4)


def bones(ex):
    """Line pieces from knuckle to tip for each digit, in the hand frame."""
    at = {k: np.array(m) for k, m in ex.manifest["world_from_body"].items()}
    out = {}
    for d in DIGITS:
        chain = ["thumb_cmc", "thumb_mcp", "thumb_ip"] if d == "thumb" else [f"{d}_{j}" for j in ("mcp", "pip", "dip")]
        end = at[link(d)]
        out[d] = [at[c][:3, 3] for c in chain] + [end[:3, 3] + 20 * end[:3, 1]]
    return out


def neighbour(ex):
    """Smallest air from each nail to the skin of any other digit, in one pose."""
    skin, line = ex.world(SKIN), bones(ex)
    c = skin.triangles_center
    far = []
    for d in DIGITS:
        best = np.full(len(c), np.inf)
        for a, b in zip(line[d], line[d][1:]):
            t = np.clip(((c - a) @ (b - a)) / ((b - a) @ (b - a)), 0, 1)
            best = np.minimum(best, np.linalg.norm(c - a - t[:, None] * (b - a), axis=1))
        far.append(best)
    who, out = np.argmin(far, 0), {}
    for i, d in enumerate(DIGITS):
        nail = ex.world(f"organic_nail_{d}")
        other = skin.submesh([np.flatnonzero(who != i)], append=True, repair=False)
        p = np.vstack([trimesh.sample.sample_surface(nail, 1500, seed=1)[0], nail.vertices[::7]])
        c0, reach = other.triangles_center, 25.
        near = ((c0 > nail.bounds[0] - reach) & (c0 < nail.bounds[1] + reach)).all(1)
        if near.any():
            close = other.submesh([np.flatnonzero(near)], append=True, repair=False)
            reach = min(reach, float(trimesh.proximity.closest_point(close, p)[1].min()))
        out[d] = round(reach, 2)                        # 25 means 25 or more
    return out


def read_letters(section):
    """Letters cut into a face, left to right as the reader sees it. `?` for anything unclear, mirrored ones too.

    Read twice, the second time with every eye filled, as a coarse nozzle may leave it.
    """
    whole = unary_union([Polygon(g.exterior) for g in getattr(section, "geoms", [section])])
    marks = [g for g in getattr(whole.difference(section), "geoms", []) if 3 < g.area < 16 and g.bounds[3] - g.bounds[1] > 3.3]
    out = []
    for g in sorted(marks, key=lambda q: q.centroid.x):
        x0, y0, x1, y1 = g.bounds
        got = []
        for fill in (False, True):
            def shape(q):
                q = affinity.translate(q, *(-np.array([q.bounds[0] + q.bounds[2], q.bounds[1] + q.bounds[3]]) / 2))
                return Polygon(q.exterior) if fill else q
            g0, score = shape(g), {}
            for ch in ("P", *LETTERS):
                t = shape(_p(y1 - y0, (0, 0)) if ch == "P" else letter(ch, y1 - y0, (0, 0)))
                score[ch] = g0.intersection(t).area / g0.union(t).area
            best = sorted(score, key=score.get)[::-1]
            got.append(best[0] if score[best[0]] > .9 and score[best[0]] - score[best[1]] > .15 else "?")
        out.append(got)
    return ["".join(q[k] for q in out) for k in (0, 1)]


def inner_girth(ex, d):
    """Smallest way round the inside of the finger that the form has to pass, in mm."""
    skin, line, best = ex.world(SKIN), bones(ex)[d], 99.
    end = np.array(ex.manifest["world_from_body"][link(d)])
    line = [*line[:-1][-3:], end[:3, 3]]
    for a, b in zip(line, line[1:]):
        long = np.linalg.norm(b - a)
        if long < 1e-6:
            continue
        u = (b - a) / long
        for s in np.arange(4., long, 3.):
            o = a + s * u
            cut = skin.section(plane_origin=o, plane_normal=u)
            if cut is None:
                continue
            flat, back = cut.to_2D()
            c = Point((np.linalg.inv(back) @ [*o, 1])[:2])
            holes = [Polygon(r) for g in flat.polygons_full for r in g.interiors]
            best = min([best, *(h.length for h in holes if h.contains(c) and h.length > 40)])
    return best


def signs(nail, skin, gm, fm):
    """Everything the right way out and the right way round. Finger frame: y to the tip, z out of the back."""
    n, c, w = nail.face_normals, nail.triangles_center, nail.area_faces
    top = n[:, 2] > .3
    front, rear = (top & (c[:, 1] > np.quantile(c[top, 1], .9)), top & (c[:, 1] < np.quantile(c[top, 1], .1)))
    mean = [np.average(n[k], axis=0, weights=w[k]) for k in (front, rear)]
    s = v.section_area(gm, gm.bounds[1, 2] - .8)
    return {"volumes_positive": bool(min(m.volume for m in (nail, skin, gm, fm)) > 0),
            "nail_front_faces_tip_and_back": bool(mean[0][1] > .15 and mean[0][2] > .5),
            "nail_front_lower_than_cuticle": bool(c[front, 2].mean() < c[rear, 2].mean() - 1),
            "gauge_above_finger_axis": bool(gm.bounds[0, 2] > 0),
            "form_tip_at_front": bool(fm.bounds[1, 1] > 15 and v.section_area(fm.copy().apply_transform(np.array(
                [[1., 0, 0, 0], [0, 0, 1, 0], [0, 1, 0, 0], [0, 0, 0, 1]])), fm.bounds[1, 1] - 1).area < 120),
            "gauge_wide_bar_at_cuticle": bool(s.bounds[1] < nail.bounds[0, 1] - 4 and s.bounds[3] - nail.bounds[1, 1] < 4.5)}


def fit_on(g, tip_a, tip_b, window, nail_b):
    """A gauge on some other finger: how high it rides, and how much of that finger's nail its window hides."""
    step = v._apex(tip_b) - v._apex(tip_a)
    ride = min((v.seated(g, tip_b, x=x, y=step + y), abs(x) + abs(y), x, step + y) for x in (-.4, 0, .4) for y in (-.6, -.2, .2))
    hidden = nail_b.difference(affinity.translate(window, ride[2], ride[3])).area / nail_b.area
    return round(ride[0], 2), round(100 * hidden, 1)


def window_of(gm):
    s = v.section_area(gm, gm.bounds[1, 2] - .8)
    s = max(getattr(s, "geoms", [s]), key=lambda q: q.area)
    return Polygon(max(s.interiors, key=lambda q: Polygon(q).area))


def on_finger(kit_dir, kit, d, name="pearl_{}_gauge"):
    m = v.load(kit_dir / f"stl/{name.format(d)}.stl")
    return m.apply_transform(np.array(kit["nails"][d]["finger_from_bed"]["gauge"]))


def wrong_fit(ex, kit_dir, kit, a, others=None):
    """Gauge `a` on every other Pearl finger, and mirrored on its own. `others` adds more fingers as {name: Export like}."""
    m = on_finger(kit_dir, kit, a)
    g, window, own = solid(m), window_of(m), v.touchable(Tip(ex.glove(a)).outside)
    base = v.seated(g, own)
    out = {}
    for name, e in {"": ex, **(others or {})}.items():
        for b in DIGITS:
            if name or b != a:
                tip = v.touchable(Tip(e.glove(b)).outside)
                high, hidden = fit_on(g, own, tip, window, Polygon(v.outline_from_above(e.nail(b))))
                out[f"{name} {b}".strip()] = {"rides_higher_mm": round(high - base, 2), "nail_hidden_pct": hidden}
    flip = affinity.scale(window, -1, 1, origin=(0, 0))
    high, hidden = fit_on(g.mirror([1, 0, 0]), own, own, flip, Polygon(v.outline_from_above(ex.nail(a))))
    out["left hand gauge"] = {"rides_higher_mm": round(high - base, 2), "nail_hidden_pct": hidden}
    return out


def one_digit(ex, kit_dir, kit, d):
    row = kit["nails"][d]
    skin, nail = ex.glove(d), ex.nail(d)
    fm, gm = (v.load(kit_dir / f"stl/pearl_{d}_{k}.stl") for k in ("form", "gauge"))
    r = {"form_print": print_check(fm), "gauge_print": print_check(gm)}
    fm.apply_transform(np.array(row["finger_from_bed"]["form"]))
    gm.apply_transform(np.array(row["finger_from_bed"]["gauge"]))
    tip, g = Tip(skin), solid(gm)
    p, _ = trimesh.sample.sample_surface(fm, 5000, seed=2)
    hole = area(tip.inside.transform(UPRIGHT).translate([0, 0, -BACK]).slice(.02)).centroid      # bed y is minus finger z
    socket = np.hypot(p[:, 0] - hole.x, p[:, 2] + hole.y) < DOWEL / 2 + .1
    rear = (p[:, 1] < -4.9) | (socket & (p[:, 1] < BACK + DOWEL_DEEP + DOWEL / 2))
    r["form_to_skin_max_mm"] = round(float(trimesh.proximity.closest_point(v.crop(skin, fm.bounds, 4), p[~rear])[1].max()), 3)
    r["form_skin_overlap_mm3"] = round((solid(fm) ^ tip.knit).volume(), 3)
    r["gauge_to_skin_min_mm"] = round(float(v.gap(gm, mesh(tip.outside)).min()), 3)
    r["lifts_off_clear"] = not any(v.hits(v.moved(g, z=z), tip.outside) for z in np.arange(0, 9, .5))
    # The nail stays while the gauge goes: lift straight, and with the gauge shifted to either stop.
    plate = solid(nail)
    r["lifts_off_nail_clear"] = not any((v.moved(g, z=z) ^ plate).volume() > .001 for z in np.arange(0, 9, .5))
    r["signs"] = signs(nail, skin, gm, fm)
    s = v.section_area(gm, gm.bounds[1, 2] - .24)
    r["gauge_letters"] = read_letters(s)
    r["form_letters"] = read_letters(affinity.scale(v.section_area(v.load(kit_dir / f"stl/pearl_{d}_form.stl"), .24), 1, -1, origin=(0, 0)))
    turned = fm.copy().apply_transform(np.array([[1., 0, 0, 0], [0, 0, 1, 0], [0, 1, 0, 0], [0, 0, 0, 1]]))      # finger y becomes up
    round_form = max(Polygon(max(getattr(q, "geoms", [q]), key=lambda e: e.area).exterior).length
                     for q in (v.section_area(turned, y) for y in np.arange(turned.bounds[0, 2] + 1, turned.bounds[1, 2], 2)))
    r["skin_stretch_to_pull_form_pct"] = round(max(0., 100 * (round_form / inner_girth(ex, d) - 1)), 1)
    r["hits_neighbour_on_hand_mm3"] = round((g ^ (solid(skin) - tip.outside)).volume(), 1)
    top = v.touchable(tip.outside)
    y, z = v.home(g, top)
    window = affinity.translate(window_of(gm), 0, y)
    shadow = Polygon(v.outline_from_above(nail))
    air = [window.exterior.distance(q) for q in map(Point, shadow.exterior.coords)]
    r["home_mm"], r["window_air_mm"] = [round(y, 2), round(z, 2)], [round(min(air), 3), round(max(air), 3)]
    r["nail_inside_window"] = bool(window.contains(shadow))
    marks = np.array([row["cuticle_mark"], row["tip_mark"]])
    # Notch points as cut in the file, against the nail's own ends. The page ticks are drawn from the same two places.
    w = np.array(window.exterior.coords)
    real = np.array([w[np.abs(w[:, 1] - e) < .02, 0].mean() for e in (w[:, 1].min(), w[:, 1].max())])
    ends = [shadow.intersection(box(-40, y0, 40, y1)).bounds for y0, y1 in
            ((shadow.bounds[1], shadow.bounds[1] + .25), (shadow.bounds[3] - .25, shadow.bounds[3]))]
    r["notch_to_nail_end_mm"] = round(float(np.abs(real - [(b[0] + b[2]) / 2 for b in ends]).max()), 3)
    r["slack"] = v.slack(g, top, round(v.seated(g, top), 2), marks.mean(0))
    side = max(r["slack"]["x+"], r["slack"]["x-"])
    r["window_air_at_worst_shift_mm"] = round(min(shadow.exterior.distance(affinity.translate(window, x).exterior)
                                                  * (1 if affinity.translate(window, x).contains(shadow) else -1) for x in (-side, side)), 3)
    # Flat pattern against lengths measured straight off the CAD nail.
    flat = np.array(row["flat_outline_mm"])
    r["width_over_nail_mm"], r["width_flat_mm"] = round(v.arc(nail, 1, nail.bounds[:, 1].mean()), 2), round(v.flat_across(flat, .5), 2)
    r["length_over_nail_mm"], r["length_flat_mm"] = round(v.arc(nail, 0, marks[:, 0].mean()), 2), round(float(np.ptp(flat[:, 1])), 2)
    r["marks_flat_mm"] = round(float(np.linalg.norm(np.diff(row["flat_marks_mm"], axis=0))), 2)
    r["sharpest_dent_deg"] = round(v.dent(flat), 2)
    # Pad side: skin left between the nail and the finger's widest line, going down the side at mid nail.
    y = float(nail.bounds[:, 1].mean())
    n, o = (m.section(plane_origin=[0, y, 0], plane_normal=[0, 1, 0]).vertices for m in (nail, mesh(tip.outside)))
    r["nail_above_widest_line_mm"] = round(float(n[:, 2].min() - max(o[o[:, 0].argmin(), 2], o[o[:, 0].argmax(), 2])), 2)
    return r


def controls(ex, hero, kit_dir, kit):
    """Every entry must be True, meaning the wrong input was caught."""
    c, drawn = {}, sheets.pages(kit)

    def missed(pdf):
        """The best drawn nail on a wrong page still has to be clearly wrong, or the page would pass."""
        return min(e for n, e in pages_check(pdf, "a4", kit)["outline_error_mm"].items() if " nail:" in n)
    with tempfile.TemporaryDirectory() as t:
        t = Path(t)
        for name, scale in (("page printed at 97 %", (.97, .97)), ("page 1.5 % short in one direction", (1., .985))):
            sheets.pdf(t / "bad.pdf", drawn, "a4", scale)
            c[name] = missed(t / "bad.pdf") > .15
        flip = {d: {**r, **{q: (np.array(r[q]) * [-1, 1]).tolist() for q in ("flat_outline_mm", "flat_marks_mm")}} for d, r in kit["nails"].items()}
        sheets.pdf(t / "bad.pdf", sheets.pages({**kit, "nails": flip}), "a4")
        c["every nail drawn mirrored"] = missed(t / "bad.pdf") > .15
        c["the true page is not called wrong"] = missed(kit_dir / "pearl_nails_a4.pdf") < .05
        half = {d: {**r, "flat_marks_mm": (np.array(r["flat_marks_mm"]) + [.5, 0]).tolist()} for d, r in kit["nails"].items()}
        sheets.pdf(t / "bad.pdf", sheets.pages({**kit, "nails": half}), "a4")
        c["centre ticks half a mm off"] = pages_check(t / "bad.pdf", "a4", kit)["tick_error_mm"] > .4
        for name, change in (("ring nail file in place of index", None), ("hero export given as neutral", {"pose": "hero"}),
                             ("another cover's export", {"variant": "balanced"})):
            f = t / name.replace(" ", "_")
            for n in (SKIN, *(f"organic_nail_{d}" for d in DIGITS)):
                q = ex.parts[n]["stl"]
                (f / q).parent.mkdir(parents=True, exist_ok=True)
                shutil.copy(ex.folder / q, f / q)
            (f / "manifest.json").write_text(json.dumps({**ex.manifest, **(change or {})}))
            if not change:
                shutil.copy(f / ex.parts["organic_nail_ring"]["stl"], f / ex.parts["organic_nail_index"]["stl"])
            try:
                locked_pair(f, hero)
                c[name] = False
            except ValueError:
                c[name] = True
    row, nail = kit["nails"]["index"], ex.nail("index")
    c["view from above used as the pattern"] = v.arc(nail, 1, nail.bounds[:, 1].mean()) - v.flat_across(v.outline_from_above(nail), .5) > .3
    flat = np.array(row["flat_outline_mm"])
    c["cut line with a .3 mm dent"] = v.dent(np.vstack([flat[:40], flat[40:41] * .965, flat[41:]])) < -.2
    m = v.load(kit_dir / "stl/pearl_index_gauge.stl")
    m.apply_transform(np.array(row["finger_from_bed"]["gauge"]))
    g, tip = solid(m), Tip(ex.glove("index"))
    c["gauge pushed 1 mm into the finger"] = v.hits(v.moved(g, z=-1.), tip.outside)
    c["gauge shifted 1 mm sideways"] = v.hits(v.moved(g, x=1.), tip.outside)
    m = v.load(kit_dir / "stl/pearl_index_form.stl")
    m.apply_transform(np.array(row["finger_from_bed"]["form"]))
    c["form .3 mm off"] = (solid(m.apply_translation([.3, 0, 0])) ^ tip.knit).volume() > .5
    glyph = v.section_area(v.load(kit_dir / "stl/pearl_ring_form.stl"), .24)
    c["letters read from the wrong side"] = "?" in read_letters(glyph)[0]
    inside_out = nail.copy()
    inside_out.invert()
    fm = v.load(kit_dir / "stl/pearl_index_form.stl").apply_transform(np.array(row["finger_from_bed"]["form"]))
    skin, back = ex.glove("index"), trimesh.transformations.rotation_matrix(np.pi, [0, 0, 1], [0, nail.bounds[:, 1].mean(), 0])
    gm = on_finger(kit_dir, kit, "index")
    c["nail inside out"] = not signs(inside_out, skin, gm, fm)["volumes_positive"]
    turned = signs(nail.copy().apply_transform(back), skin, gm, fm)
    c["nail turned back to front"] = not (turned["nail_front_faces_tip_and_back"] or turned["nail_front_lower_than_cuticle"])
    b = tip.outside.bounding_box()
    low = prism(box(b[0] - 3, 6, b[3] + 3, b[4] + 3), -5, 8) - tip.grown(GAP)
    c["gauge with an undercut"] = any(v.hits(v.moved(low, z=z), tip.outside) for z in np.arange(0, 9, .5))
    c["wall thinner than the nozzle"] = print_check(mesh(prism(box(0, 0, .25, 10), 0, 3) + prism(box(0, 0, 10, 2), 0, 3)))["worst_layer_too_thin_mm2"] > 1
    c["shelf printed over air"] = print_check(mesh(prism(box(0, 0, 4, 4), 0, 5) + prism(box(0, 0, 12, 4), 4, 5)))["widest_strip_over_air_mm"] > BRIDGE
    return {k: bool(q) for k, q in c.items()}


def judge(out):
    bad = []
    for d, r in out["digits"].items():
        for k in ("form_print", "gauge_print"):
            q = r[k]
            rules = [(q["watertight"] and q["bodies"] == 1 and abs(q["bed_z"]) < .001, "not one closed body on the bed"),
                     (q["widest_strip_over_air_mm"] <= BRIDGE, "needs support"), (q["worst_layer_too_thin_mm2"] < 1, "wall too thin")]
            bad += [f"{d} {k}: {text}" for ok, text in rules if not ok]
        rules = [(r["form_to_skin_max_mm"] < .05, "form differs from the space in the glove"),
                 (r["form_skin_overlap_mm3"] < .5, "form cuts into the skin"),
                 (r["gauge_to_skin_min_mm"] > GAP - .05, "gauge too close to the skin"),
                 (r["lifts_off_clear"] and r["lifts_off_nail_clear"], "gauge catches when lifted"),
                 (r["window_air_at_worst_shift_mm"] > -.1, "a shifted gauge covers the nail edge"),
                 (all(r["signs"].values()), "something is inside out or back to front"),
                 (r["gauge_letters"] == [f"P{LETTER[d]}"] * 2 and r["form_letters"] == [f"P{LETTER[d]}"] * 2, "letters do not read"),
                 (r["notch_to_nail_end_mm"] < .05, "notches off the nail's centre line"),
                 (r["nail_inside_window"] and r["window_air_mm"][0] > WINDOW - .12, "window clips the nail"),
                 (max(r["slack"][k] for k in ("x+", "x-")) < .6, "gauge too loose sideways"),
                 (r["nail_above_widest_line_mm"] > 1, "nail reaches round to the pad side"),
                 (abs(r["width_over_nail_mm"] - r["width_flat_mm"]) < .2, "flat width"),
                 (abs(r["length_over_nail_mm"] - r["length_flat_mm"]) < .2, "flat length"),
                 (abs(r["length_over_nail_mm"] - r["marks_flat_mm"]) < .2, "centre ticks"),
                 (r["sharpest_dent_deg"] > -.2, "cut line has a dent")]
        bad += [f"{d}: {text}" for ok, text in rules if not ok]
    for p, q in out["paper"].items():
        if q["worst_error_mm"] > .05 or q["margin_mm"] < 9 or q["pages"] != 4 or q["pages_stamped"] != 4 or q["tick_error_mm"] > .05 or max(abs(b - 100) for b in q["bars_mm"]) > .1:
            bad.append(f"{p}: page size")
    if out["cut_file_error_mm"] > .01:
        bad.append("cut file")
    bad += [f"{pose} {d}: nail closer than 1 mm to another finger" for pose, q in out["nail_to_other_fingers_mm"].items() for d, x in q.items() if x < 1]
    return bad + [f"control not caught: {k}" for k, ok in out["negative_controls"].items() if not ok]


PARTS = (*DIGITS, *(f"{d}-wrong" for d in DIGITS), "neutral", "hero", "a4", "letter", "controls")


def measure(part, export, hero, kit_dir, seam_export=None):
    """One part of the check. Refuses other exports and a kit that was edited or made for another Pearl."""
    (ex, bent, lock), kit_dir = locked_pair(export, hero), Path(kit_dir)
    kit = json.loads((kit_dir / "manifest.json").read_text())
    if kit["source"] != lock:
        raise ValueError("the kit was made for another Pearl")
    for f, h in kit["files"].items():
        if sha256(kit_dir / f) != h:
            raise ValueError(f"{f} changed after the build")
    d, _, wrong = part.partition("-")
    if wrong:
        got = {"wrong_finger": {d: wrong_fit(ex, kit_dir, kit, d, {"Seam": SeamAsPearl(seam_export)} if seam_export else None)}}
    elif part in DIGITS:
        got = {"digits": {part: one_digit(ex, kit_dir, kit, part)}}
    elif part in ("neutral", "hero"):
        got = {"nail_to_other_fingers_mm": {part: neighbour(ex if part == "neutral" else bent)}}
    elif part in sheets.PAPER:
        got = {"paper": {part: pages_check(kit_dir / f"pearl_nails_{part}.pdf", part, kit)}}
    else:
        got = {"cut_file_error_mm": svg_check(kit_dir, kit), "negative_controls": controls(ex, hero, kit_dir, kit)}
    return {"kit_manifest_sha256": sha256(kit_dir / "manifest.json"), **got}


class SeamAsPearl(seam.Export):
    """A Seam export, only to try Pearl gauges on it."""

    def __init__(self, folder):
        super().__init__(folder, locked=False)


def collect(kit_dir):
    """Join the parts and judge them. Refuses a missing part or one from another build."""
    kit_dir = Path(kit_dir)
    want = sha256(kit_dir / "manifest.json")
    out = {"kit_manifest_sha256": want}
    for part in PARTS:
        q = json.loads((kit_dir / f"checks/{part}.json").read_text())
        if q.pop("kit_manifest_sha256") != want:
            raise ValueError(f"{part} was checked on another build")
        for k, x in q.items():
            out[k] = {**out.get(k, {}), **x} if isinstance(x, dict) else x
    out["failed"] = judge(out)
    out["pass"] = not out["failed"]
    (kit_dir / "verify.json").write_text(json.dumps(out, indent=1) + "\n")
    return out


if __name__ == "__main__":
    a = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    a.add_argument("--kit", required=True)
    a.add_argument("--export")
    a.add_argument("--hero")
    a.add_argument("--seam", help="a neutral Seam export, to try Pearl gauges on Seam fingers too")
    a.add_argument("--part", nargs="+", choices=PARTS)
    a.add_argument("--collect", action="store_true")
    a = a.parse_args()
    if not a.collect:
        (Path(a.kit) / "checks").mkdir(exist_ok=True)
        for part in a.part or PARTS:
            (Path(a.kit) / f"checks/{part}.json").write_text(json.dumps(measure(part, a.export, a.hero, a.kit, a.seam), indent=1) + "\n")
        if a.part:
            raise SystemExit(0)
    got = collect(a.kit)
    print("PASS" if got["pass"] else "FAIL", *got["failed"], sep="\n")
    raise SystemExit(0 if got["pass"] else 1)
