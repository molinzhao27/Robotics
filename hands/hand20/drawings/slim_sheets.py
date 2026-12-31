"""HAND20 Slim detail sheets.

Parts are drawn in drive-local millimetres (+X output, +Y distal, +Z dorsal).
Frames come from the model's own rig, slim.profile. Nothing here reads the
baseline skeleton. Dimensions are measured from the parts, as on every sheet.
"""
from __future__ import annotations

import re
from dataclasses import replace
from fnmatch import fnmatch
from math import cos, degrees, radians, sin

import numpy as np
from handcad.core import place
from shapely.geometry import LineString

from .draft import GREY, INK, RUST, STEEL, Sheet, View, bounds, fmt, section
from .sheets import (LEGEND, REV, X, Y, Z, _axes, _balloons, _bom, _clip, _match, _paint,
                     _ring_box, _seat_dims, _span, _status, bay_plane, callout, general_arrangement,
                     personal_arrangement)

AXIS = (5, 1.2, 1, 1.2)
MADE = {"machine": "machined", "print": "printed", "cast": "cast"}


def _local(model, joint, names):
    """The named parts, moved into one drive frame."""
    inverse = np.linalg.inv(model.rig.drive_frame(joint))
    return {n: replace(model.parts[n], shape=place(model.parts[n].shape, inverse)) for n in names}


def _made(part):
    return f"{part.material}, {MADE[part.process]}"


def _holes(part, axis, size):
    """Centres of the bores of one diameter, sorted along the finger."""
    found = [c for d, c in _axes(part.shape, axis) if abs(d - size) < .01]
    return sorted(found, key=lambda c: tuple(c.round(3)))


def _gap(polygons, a, b):
    """Empty length on the line a-b between the material at its two ends."""
    line, hits = LineString([a, b]), []
    for p in polygons:
        cut = line.intersection(p)
        for g in getattr(cut, "geoms", [cut]):
            if g.geom_type == "LineString" and g.length > 1e-6:
                hits.append(sorted(line.project(type(line.interpolate(0))(q)) for q in (g.coords[0], g.coords[-1])))
    hits.sort()
    free = max(((q[0] - p[1], p[1], q[0]) for p, q in zip(hits, hits[1:])))
    return [np.array(line.interpolate(v).coords[0]) for v in free[1:]]


def _axis_line(sheet, view, a, b):
    sheet.ops.insert(20, ("path", np.array([view(a), view(b)]), .12, GREY, AXIS, False, None))


SLIM_LEGEND = "Dagger \u2020: unmeasured J1506 / wire / flex-life hold. Brackets: reference. Teal: ref-only envelopes."


def _sheet(model, number, title, scale, needs, page, pages):
    return Sheet(f"{model.series}-{number}", title, scale, _status(model, needs), page, pages,
                 model.rev, SLIM_LEGEND)


# --- long finger, exploded ------------------------------------------------------

def finger(model, page, pages, digit="middle"):
    sheet = _sheet(model, "FG01", f"Long finger stack, {digit}", "1.5:1 AND 1:1",
                   ("fingers", "drives"), page, pages)
    s, m, p, d = (f"{digit}_{k}" for k in ("spread", "mcp", "pip", "dip"))
    names = [n for n, q in model.parts.items() if q.group in ("finger", "drive")
             and re.match(rf"(drive_)?{digit}_", n) and not n.startswith(f"drive_{s}")]
    P = _local(model, m, names)

    shift = {f"{s}_yoke": 0 * X, **{n: Z * 12 for n in names if n.startswith(f"{s}_rotor_screw")}}
    base = 0
    for joint in (m, p, d):
        body = base + 31
        rules = {f"{joint}_ear_screw_*": base - 13, f"drive_{joint}_*": base + 20, f"{joint}_link": body,
                 f"{joint}_rotor_screw_*": body + 15, f"{joint}_cheek": body - 20,
                 f"{joint}_cheek_screw_*": body - 31}
        shift.update({n: X * dx for pattern, dx in rules.items() for n in names if fnmatch(n, pattern)})
        base = body
    shift[f"{d}_tip"] = X * base + Y * 13
    shift.update({n: X * base + Y * 13 + Z * 13 for n in names if fnmatch(n, f"{d}_tip_screw_*")})
    if lost := set(names) - set(shift):
        raise ValueError(f"finger sheet has no place for {sorted(lost)}")

    view = View.looking((1, -1, 1), Z, 1.5, (0, 0))
    sheet.heading(12, 269, "01", "Exploded stack", "isometric, spaced along each drive axis, 1.5:1")
    lines = model.draw(sheet, "sfg-iso", P, view, (14, 92, 282, 264), shift)
    rig = model.rig
    at = {j: (np.linalg.inv(rig.drive_frame(m)) @ rig.drive_frame(j))[:3, 3] for j in (m, p, d)}
    for i, j in enumerate((m, p, d)):
        _axis_line(sheet, view, at[j] + X * (31 * i - 20), at[j] + X * (31 * i + 60))

    q = model.parts
    items = [([f"{s}_yoke"], "Spread yoke", _made(q[f"{s}_yoke"])),
             ([f"drive_{j}_stator" for j in (m, p, d)], "Drive module", "Mosrac J1506\u2020"),
             ([f"{j}_ear_screw_*" for j in (m, p, d)], "Ear screw", callout(q[f"{m}_ear_screw_1"])),
             ([f"{m}_link"], "MCP link, root to PIP seat", _made(q[f"{m}_link"])),
             ([f"{p}_link"], "PIP link, root to DIP seat", _made(q[f"{p}_link"])),
             ([f"{d}_link"], "Distal link and tongue", _made(q[f"{d}_link"])),
             ([f"{j}_rotor_screw_*" for j in (s, m, p, d)], "Rotor screw", callout(q[f"{m}_rotor_screw_1"])),
             ([f"{m}_cheek"], "MCP cheek, wire trough", _made(q[f"{m}_cheek"])),
             ([f"{p}_cheek"], "PIP cheek", _made(q[f"{p}_cheek"])),
             ([f"{m}_cheek_screw_*", f"{p}_cheek_screw_*"], "Cheek screw", callout(q[f"{m}_cheek_screw_1"])),
             ([f"{d}_tip"], "Fingertip", _made(q[f"{d}_tip"])),
             ([f"{d}_tip_screw_*"], "Tip screw", callout(q[f"{d}_tip_screw_1"]))]
    x = 290
    sheet.heading(x, 269, "03", "Parts", "one finger; base drive & ref-only wires excluded")
    y = _bom(sheet, model, x, 262.5, items, 118, 58)
    _balloons(sheet, view, lines, {
        1: (f"{s}_yoke", (-10, -20)), 2: (f"drive_{m}_stator", (-10, -24)), 3: (f"{m}_ear_screw_*", (-10, 10)),
        4: (f"{m}_link", (22, -24)), 5: (f"{p}_link", (-6, -34)), 6: (f"{d}_link", (4, -26)),
        7: (f"{m}_rotor_screw_*", (-8, -16)), 8: (f"{m}_cheek", (6, 24)), 9: (f"{p}_cheek", (-8, 20)),
        10: (f"{m}_cheek_screw_*", (-14, 8)), 11: (f"{d}_tip", (14, 14)), 12: (f"{d}_tip_screw_*", (8, 10))})

    # 02 the same parts closed up, full size
    sheet.heading(12, 86, "02", "Assembled, 1:1", "from the back of the hand, and from the output side")
    top, side = View(Y, -X, 1, (62, 65)), View(Y, Z, 1, (62, 34))
    model.draw(sheet, "sfg-top", P, top)
    model.draw(sheet, "sfg-side", P, side)
    box = bounds([v.shape for v in P.values()])
    spread = (np.linalg.inv(rig.drive_frame(m)) @ rig.drive_frame(s))[:3, 3]
    tip = (np.linalg.inv(rig.drive_frame(m)) @ np.append(rig.tips()[digit], 1))[:3]
    row = [spread, at[m], at[p], at[d], tip]
    for v in row:
        sheet.line([side(v * Y) + (0, -13), side(v * Y) + (0, 11)], .12, GREY, AXIS)
    for a, b in zip(row, row[1:]):
        sheet.dim(side, a * Y, b * Y, "x", 19.5, source="Slim joint frames and finished tip")
    hard = Y * box[1][1]
    sheet.dim(side, hard, tip * Y, "x", 47, source="hard tip to finished tip", shift=11)
    a, b = Y * (at[m][1]) + X * rig.CONFIG["interface"]["rear_keepout_x"][0], Y * at[m][1] + X * box[1][0]
    sheet.dim(top, a, b, "y", 190, mark="\u2020", source="drive stack with wire zone")
    sheet.dim(side, Y * at[p][1] + Z * box[0][2], Y * at[p][1] + Z * box[1][2], "y", 190, source="part bounds")
    k = {name: i for i, (_, name, _) in enumerate(items, 1)}
    sheet.heading(x, y - 3, "04", "Fit order")
    sheet.paragraph(x, y - 9, [
        "Build full finger off the palm. Mark motor zero before fitting links.",
        "Motor into seat from +X; item 3 from rear. Link onto rotor; item 7 from +X.",
        "Cheeks go on after ear screws (they cover driver lanes); solder wires last.",
        "Slide tip over tongue (0.20/side fit; file pocket, never tongue); item 12 from back.",
        "Drop finger onto palm from back (guard OFF); calibrate spread zero."], 2.35)
    sheet.heading(x, y - 34, "05", "Cautions")
    sheet.paragraph(x, y - 40, [
        f"Item {k['Rotor screw']} (M1.6x3): sort 2.80-3.10, gauge 1.70-2.00 (reject >2.20); never -ALK or 4/5 mm.",
        f"Item {k['Ear screw']} ear & {k['Tip screw']} tip (M1.6x4): sort 3.80-4.05 (ear <=0.05 proud, 15/20 axes).",
        f"Item {k['Cheek screw']} cheek (M1.6x4): sort 3.80-4.10 (segregate >4.05 away from ear/tip bins).",
        "Cheeks \u00d83.04 ok; tips \u00d83.00 (2.84-2.85 sliced) dry-check \u00d82.50 T4 & M1.6 drop-through.",
        "Fixed-blade \u00d82.50 T4 only (\u00d83.0/\u00d84.0 blocked). No torque, preload, bearing or flex spec\u2020"], 2.3)
    return sheet


# --- joint stack, spread yoke, base seat -----------------------------------------

def _stack_section(sheet, P, rig, seat, link, joint, centre, scale=5):
    """Aligned half sections through one ear screw and one rotor screw."""
    I = rig.CONFIG["interface"]
    names = [n for n in P if n in (seat, link) or n.startswith((f"drive_{joint}_", f"{joint}_ear_screw",
                                                               f"{joint}_rotor_screw"))]
    for angle, sign in ((I["stator_angles"][1], 1), (I["output_angles"][2], -1)):
        radial = Y * cos(radians(angle)) + Z * sin(radians(angle))
        half = View(X, radial * sign, scale, centre)
        _paint(sheet, half, {n: P[n] for n in names}, (-14, 0, 15, 12.2) if sign > 0 else (-14, -12.2, 15, 0), 1.9)
    view = View(X, Y, scale, centre)
    sheet.centre(view(X * -14), view(X * 14), 2)
    return view


def joint(model, page, pages, digit="middle"):
    sheet = _sheet(model, "FG02", "Joint stack, spread yoke and base seat", "5:1 AND 2:1",
                   ("fingers", "palm", "drives"), page, pages)
    s, m = f"{digit}_spread", f"{digit}_mcp"
    rig, I = model.rig, model.rig.CONFIG["interface"]
    yoke, link, base = f"{s}_yoke", f"{m}_link", f"palm_{s}_seat"
    P = _local(model, m, [n for n in model.parts if n in (yoke, link) or n.startswith((f"drive_{m}_", f"{m}_"))])

    sheet.heading(12, 269, "01", "Joint stack", f"{digit} MCP, the same on all 20 axes, aligned section, 5:1")
    cx, cy = 92., 192.
    view = _stack_section(sheet, P, rig, yoke, link, m, (cx, cy))
    box = lambda n: bounds([P[n].shape])[:, 0]
    stator, rotor = box(f"drive_{m}_stator"), box(f"drive_{m}_rotor")
    ear, screw = box(f"{m}_ear_screw_1"), box(f"{m}_rotor_screw_1")
    probe = View(X, Z, 1, (0, 0))
    land = _span([g for g in section(P[link].shape, probe, (-14, -12, 15, 0)) if g.centroid.x > 5])
    root = (land[0], land[2])
    plate = section(P[yoke].shape, View(X, Y * cos(radians(135)) + Z * sin(radians(135)), 1, (0, 0)), (-14, 8, 14, 13))
    plate = _span(plate)
    rear = I["rear_keepout_x"][0]
    for u, rise in ((rear, 44), (I["head_limit_x"], 62)):
        a = view(X * u)
        sheet.line([a - (0, 64), a + (0, rise)], .13, RUST, (3, 1))
    at = lambda u, v=0.: X * u + Y * v
    top, low = cy + 66, cy - 67
    sheet.dim(view, at(plate[0], 11), at(plate[2], 11), "x", top, source="seat plate", shift=-13)
    sheet.dim(view, at(root[0], 7), at(root[1], 7), "x", top, source="root land to outer face", shift=13)
    sheet.dim(view, at(rear, -11), at(stator[0], -7), "x", low, mark="\u2020", source="wire zone", shift=-14)
    sheet.dim(view, at(stator[0], -7), at(rotor[1], -7), "x", low, mark="\u2020", source="drive body length")
    sheet.dim(view, at(rear, -11), at(I["head_limit_x"], -11), "x", low - 7, ref=True, source="axial stack")
    sheet.text(view(at(-4))[0], cy - 24, "Drive internals not shown", 2.3, STEEL, "middle")
    one, four = model.parts[f"{m}_rotor_screw_1"], model.parts[f"{m}_ear_screw_1"]
    r = I["output_pcd"] / 2
    sheet.leader(view(at(screw[1] - .2, -r)), (160, cy - 38),
                 [f"5x {callout(one)}", f"{fmt(rotor[1] - screw[0])} engaged, 2.2 maximum\u2020",
                  f"head {fmt(root[1] - screw[1])} under the outer face"])
    e = view(at(ear[0], I["stator_pcd"] / 2))
    sheet.leader(e, (e[0] - 8, e[1] + 9), [f"4x {callout(four)}", f"{fmt(ear[1] - plate[2])} in the ear\u2020"], side=-1)
    hole = max(d for d, c in _axes(P[link].shape, X) if abs(np.hypot(c[1], c[2]) - r) < .02)
    rim = max(-land[1], land[3])        # the section covers one side of the axis only
    air = P[link].shape.distance(P[f"drive_{m}_stator"].shape)
    sheet.leader(view(at(root[1] - .3, rim - .1)), (160, cy + 40),
                 [f"\u00d8{fmt(2 * rim)} collar, \u00d813.14 land (0.409 gap)",
                  f"wall outside recess {fmt(rim - r - hole / 2, 3)}; R0.30 land fillet",
                  "Rolled R0.50 arm fillet + R1.35 runout; 0.35 feeler"])
    bore = min(d for d, c in _axes(P[yoke].shape, X) if np.hypot(c[1], c[2]) < .02)
    can = 2 * -bounds([P[f"drive_{m}_stator"].shape])[0][1]
    sheet.paragraph(160, cy + 12, [
        f"Seat bore \u00d8{fmt(bore)} over \u00d8{fmt(can)} can\u2020",
        f"{fmt((bore - can) / 2, 3)} radial, nominal. Do not force a tight can.",
        "Metal seat and metal root only. Never print them."], 2.4)

    # 02 spread yoke, side and plan
    sheet.heading(12, 112, "02", "Spread yoke", f"{_made(model.parts[yoke])}, 2:1")
    only = {yoke: P[yoke]}
    side, plan = View(Y, Z, 2, (84, 62)), View(Y, -X, 2, (192, 62))
    model.draw(sheet, "sjs-side", only, side)
    model.draw(sheet, "sjs-plan", only, plan)
    axis = (np.linalg.inv(rig.drive_frame(m)) @ rig.drive_frame(s))[:3, 3]
    b = bounds([P[yoke].shape])
    for v, w in ((side, 11.5), (plan, 9.8)):
        c = v(axis * Y)
        sheet.line([c - (0, 2 * w), c + (0, 2 * w)], .12, GREY, AXIS)
        sheet.cross(v(0 * Y), 2.4)
    sheet.dim(side, axis * Y, 0 * Y, "x", 34, source="spread axis to MCP axis")
    sheet.dim(side, Y * b[0][1] + Z * b[1][2], Z * 0, "y", 20, source="yoke top over MCP axis")
    sheet.dim(side, Z * b[0][2], Z * -b[0][2], "y", 108, source="seat across flats")
    neck = _span(section(P[yoke].shape, View(X, Z, 1, (0, 0), axis * Y + Y * 7.9), (-12, -12, 12, 14)))
    thick = np.ptp([v for v in neck[1::2]])
    n0 = axis * Y + Y * 7.9
    sheet.dim(plan, n0 + X * neck[0], n0 + X * neck[2], "y", 123, source="neck width beside the rotor")
    sheet.leader(side(n0 + Z * (neck[3] - thick / 2)), (side(n0)[0] + 10, 96),
                 [f"neck {fmt(thick)} thick at rotor", "R0.50 arm fillet at Y 8.50"])
    sheet.dim(plan, X * plate[0] , X * plate[2], "y", 216, source="seat plate", shift=9)

    # 03 the seat every base drive shares
    B = _local(model, s, [base])
    look = View(Y, Z, 2, (318, 62))
    sheet.heading(236, 112, "03", "Base seat", f"{_made(model.parts[base])}, all five, 2:1")
    model.draw(sheet, "sjs-seat", B, look)
    _seat_dims(sheet, look, B[base], 0 * X, X, Y, Z, 88, 32, 352, pcd=I["stator_pcd"], word="tab")

    # 04 fasteners
    x = 236
    sheet.heading(x, 269, "04", "Joint and finger screws", "whole hand, same head on every M1.6, sort them by length")
    rows = []
    for name, n, use, side_ in ((f"{m}_rotor_screw_1", 100, "rotor, every axis", "output side"),
                                (f"{m}_ear_screw_1", 80, "motor ears, every axis", "rear"),
                                (f"palm_{s}_seat_1_screw", 10, "base seat to palm", "output side"),
                                (f"{m}_cheek_screw_1", None, "finger cheeks", "rear"),
                                (f"{digit}_dip_tip_screw_1", None, "fingertips", "back")):
        stem = name.rsplit("_", 1)[0] if not name.endswith("screw") else name
        tail = "_" + "_".join(stem.split("_")[2:]) if not name.endswith("screw") else None
        count = (sum(1 for q in model.parts if re.fullmatch(rf"\w+{tail}_\d", q)
                     and (n or q.startswith(rig.FINGERS))) if tail
                 else sum(1 for q in model.parts if re.fullmatch(r"palm_\w+_seat_\d_screw", q)))
        if n and n != count:
            raise ValueError(f"{count} screws like {name}, expected {n}")
        rows.append((str(count), callout(model.parts[name], sku=False), use, side_,
                     model.parts[name].meta.get("sku", "")))
    y = sheet.table(x, 262.5, [("QTY", 0, "l"), ("SCREW", 16, "l"), ("USE", 48, "l"),
                               ("FROM", 88, "l"), ("SKU", 112, "l")], rows, 4.6)
    sheet.line([(x + 112, 260.9), (x + 150, 260.9)], .18, INK)
    sheet.heading(x, y - 6, "05", "Fit, machining and registration notes")
    sheet.paragraph(x, y - 12, [
        "Rotor (2.80-3.10): open-through hole; gauge 1.70-2.00 (reject >2.20), never -ALK.",
        "Ear & fingertip M1.6x4 (3.80-4.05); cheek M1.6x4 (3.80-4.10, segregate >4.05).",
        "Ear: <=0.05 proud of ear front (>=1.25 engaged, 15/20 axes), 0.20 feeler check.",
        "H900 spread/MCP (black oxide); 7075-T6 PIP/DIP/seats (anodise). Mask seats/roots/threads.",
        "Necks: R0.30 land (0.10 flat), rolled R0.50 arm fillet, R1.35 palmar runout (1.25 neck).",
        "PROPOSED (confirm w/ tool) — 7075 blind: 1.5P spiral-flute cutting tap (Yamawa SP or equal); no form taps.",
        "17-4PH blind: cutting tap rated for actual hardness, shop to propose; no form taps.",
        "7075 finish order (PROPOSED): DRILL, TAP, DEBURR, INSPECT, MASK THREADS, ANODISE, UNMASK, GAUGE 6H.",
        "Tool lanes: fixed \u00d82.50 T4 (Wiha 26704/Wera 2067; \u00d83.0/\u00d84.0 blocked); 1.3 hex (Wera 2054 \u00d83.0).",
        f"Mark motor zero before rotor fit. Root clears bezel {air:.1f} nom. No torque/preload/bearing spec\u2020"], 2.22)
    return sheet


# --- links, cheeks and tip -------------------------------------------------------

def links(model, page, pages, digit="middle"):
    sheet = _sheet(model, "FG03", "Links, cheeks and fingertip", "2:1 AND 4:1", ("fingers",), page, pages)
    m, p, d = (f"{digit}_{k}" for k in ("mcp", "pip", "dip"))
    rig, I = model.rig, model.rig.CONFIG["interface"]
    link, cheek = f"{m}_link", f"{m}_cheek"
    P = _local(model, m, [link, cheek])
    L, C = P[link], P[cheek]
    span = (np.linalg.inv(rig.drive_frame(m)) @ rig.drive_frame(p))[1, 3]
    b, k = bounds([L.shape]), bounds([C.shape])

    # Rear view with the plan above it. Distal is to the left in both.
    sheet.heading(12, 269, "01", "MCP link", f"{_made(model.parts[link])}, from the back and from the rear, 2:1")
    rear, plan = View(-Y, Z, 2, (166, 191)), View(-Y, X, 2, (166, 227))
    model.draw(sheet, "slk-plan", {link: L}, plan)
    model.draw(sheet, "slk-rear", {link: L}, rear)
    for v in (0., span):
        sheet.line([rear(Y * v) - (0, 21), (rear(Y * v)[0], plan(X * b[1][0])[1] + 3)], .12, GREY, AXIS)
    taps = _holes(L, X, 1.6)
    for t in taps:
        sheet.cross(rear(t), 2)
    sheet.dim(rear, 0 * Y, Y * span, "x", 166, source="MCP axis to PIP axis")
    sheet.dim(rear, 0 * Y, taps[0], "x", 173, source="cheek tap from MCP axis")
    sheet.dim(rear, taps[0], taps[1], "y", 196, source="cheek tap pitch")
    sheet.dim(rear, Y * span + Z * b[0][2], Y * span + Z * b[1][2], "y", 36, source="seat across flats")
    sheet.dim(plan, X * b[0][0], X * b[1][0], "y", 196, source="link depth on the drive axis")
    mid = section(L.shape, View(X, Z, 1, (0, 0), Y * (taps[0][1] + 4)), (-14, -12, 14, 12))
    outer = _span(mid)[2]
    q = Y * (taps[0][1] + 4)
    sheet.dim(plan, q + X * b[0][0], q + X * outer, "y", 28, source="metal depth at mid bone")
    sheet.leader(rear(taps[1]) + (-1.2, 1.4), (rear(taps[1])[0] - 6, 215),
                 ["2x M1.6x0.35-6H, 2.60 MIN FULL THD (PROPOSED)",
                  "DRILL \u00d81.25-1.30, FULL \u00d8 3.50-4.10, PT EXTRA (CAD 3.20)"], side=-1, size=2.15)
    sheet.leader(plan(Y * 8.5 + X * 9.95), (132, 256),
                 ["Rolled R0.50 arm fillet", "R1.35 palmar V-notch runout"], side=-1)

    # 02 cheek
    sheet.heading(12, 154, "02", "MCP cheek", f"{_made(model.parts[cheek])}, from the rear and from the back, 2:1")
    look, edge = View(-Y, Z, 2, (166, 84)), View(-Y, X, 2, (166, 142))
    model.draw(sheet, "slk-cheek", {cheek: C}, look)
    model.draw(sheet, "slk-cheek-plan", {cheek: C}, edge)
    screws = _holes(C, X, 1.8)
    for t in screws:
        sheet.cross(look(t), 2)
    c0 = look(0 * Y)
    sheet.cross(c0, 2.4)
    sheet.dim(look, 0 * Y, Y * k[0][1], "x", 51, source="cheek start from MCP axis")
    sheet.dim(look, Y * k[0][1], Y * k[1][1], "x", 51, source="cheek length")
    long = _gap(section(C.shape, View(X, Y, 1, (0, 0)), (-14, 0, 0, span)), (k[0][0] + .1, 12), (k[0][0] + .1, span - 9))
    sheet.dim(look, 0 * Y, Y * long[0][1], "x", 57.5, source="trough start from MCP axis")
    sheet.dim(look, Y * long[0][1], Y * long[1][1], "x", 57.5, source="trough length with ramps")
    sheet.dim(look, screws[0], screws[1], "y", 176, source="cheek screw pitch")
    sheet.dim(look, Y * k[1][1] + Z * k[0][2], Y * k[1][1] + Z * k[1][2], "y", 66, source="cheek width")
    sheet.dim(edge, Y * k[1][1] + X * k[0][0], Y * k[1][1] + X * k[1][0], "y", 66, source="cheek depth")
    sheet.leader(look(screws[1]) + (1.5, 1.5), (look(screws[1])[0] + 18, 108),
                 ["\u00d83.04 U-slot throat", "1.80 floor; A4 24/24 ok"])
    yc = float(taps[0][1]) + 3.4
    cutline = look(Y * yc)
    for end, sign in ((c0[1] - 21, 1), (c0[1] + 21, -1)):
        sheet.line([(cutline[0], end), (cutline[0], end + 4 * sign)], .5)
        sheet.arrow((cutline[0] - 5, end), (cutline[0], end), INK, 2.4)
        sheet.line([(cutline[0], end), (cutline[0] - 3, end)], .25)
        sheet.text(cutline[0] - 8.5, end - 1.1, "D", 3.4, INK, bold=True)

    # 03 section through link, cheek and trough
    at = Y * yc
    bone = View(X, Z, 4, (268, 214), at)
    sheet.heading(214, 269, "03", "Section D-D", f"at Y {fmt(yc)}, looking to the fingertip, 4:1")
    faces = _paint(sheet, bone, P, (-14, -12, 14, 12))
    whole = _span(faces[link] + faces[cheek])
    low, high = _gap(faces[cheek], (whole[0] + .1, -7), (whole[0] + .1, 7))
    wide = _gap(faces[cheek], (whole[0] + 1.3, -7), (whole[0] + 1.3, 7))
    floor = min(g.bounds[0] for g in (LineString([(-14, 0), (0, 0)]).intersection(f) for f in faces[cheek])
                if not g.is_empty)
    w = lambda u, v: at + X * u + Z * v
    sheet.dim(bone, w(whole[0], 0), w(whole[2], 0), "x", 178, source="bone depth")
    sheet.dim(bone, w(whole[2] - 4, whole[1]), w(whole[2] - 4, whole[3]), "y", 318, source="bone width")
    sheet.dim(bone, w(whole[0], low[1]), w(whole[0], high[1]), "y", 224, source="trough mouth")
    sheet.dim(bone, w(whole[0] + 1.3, wide[0][1]), w(whole[0] + 1.3, wide[1][1]), "y", 217, source="trough inside")
    sheet.dim(bone, w(whole[0], 0), w(floor, 0), "x", 250, source="trough depth", shift=-10)
    sheet.text(*(bone(w(4, -.6)) + (0, 0)), "METAL", 2.3, GREY, "middle", mask=True)

    # 04 fingertip and tongue (prototype section: milled support + slide-fit 0.20 gap + distal bevel)
    T = _local(model, d, [n for n in model.parts if n in (f"{d}_link", f"{d}_tip") or n.startswith(f"{d}_tip_screw")])
    tip, tongue = T[f"{d}_tip"], T[f"{d}_link"]
    cut = View(Y, Z, 4, (222, 122), X * T[f"{d}_tip_screw_1"].shape.Center().x)
    sheet.heading(214, 160, "04", "Fingertip & milled support", "section through tip screw, 0.20 slide fit, 4:1")
    tfaces = _paint(sheet, cut, T, (-9, -9, 32, 9))
    e, t = bounds([tip.shape]), bounds([tongue.shape])
    length = (np.linalg.inv(rig.drive_frame(d)) @ np.append(rig.tips()[digit], 1))[1]
    s1 = bounds([T[f"{d}_tip_screw_1"].shape])
    sy = s1.mean(0)[1]
    # Measure exact milled tongue thickness and 0.20 slide-fit gap from the cut polygons at Y = sy - 2.0.
    ym = sy - 2.0
    m_z0, m_z1 = _span([g for g in tfaces[f"{d}_link"]])[1::2]
    # Cut a vertical probe at ym to measure tongue thickness and dorsal/palmar pocket clearance directly.
    v_line = LineString([(ym, -9), (ym, 9)])
    m_seg = [v_line.intersection(f) for f in tfaces[f"{d}_link"]]
    m_zs = sorted(pt[1] for g in m_seg if not g.is_empty for c_ in getattr(g, "geoms", [g]) for pt in c_.coords)
    tz0, tz1 = m_zs[0], m_zs[-1]
    p_seg = [v_line.intersection(f) for f in tfaces[f"{d}_tip"]]
    p_hi = min(pt[1] for g in p_seg if not g.is_empty for c_ in getattr(g, "geoms", [g])
               for pt in c_.coords if pt[1] > tz1)
    sheet.cross(cut(0 * Y), 2.6)
    f = cut(Y * length)
    sheet.line([f - (0, 26), f + (0, 26)], .16, RUST, AXIS)
    sheet.dim(cut, 0 * Y, Y * sy, "x", 91, source="tip screw from DIP axis")
    sheet.dim(cut, 0 * Y, Y * e[1][1], "x", 85, source="hard tip from DIP axis")
    sheet.dim(cut, 0 * Y, Y * length, "x", 79, source="finished tip from DIP axis")
    sheet.dim(cut, Y * 18 + Z * e[0][2], Y * 18 + Z * e[1][2], "y", 347, source="tip depth")
    sheet.dim(cut, Y * ym + Z * tz0, Y * ym + Z * tz1, "y", 258, source="milled tongue thickness")
    sheet.dim(cut, Y * ym + Z * tz1, Y * ym + Z * p_hi, "y", 248, source="slide-fit pocket gap", shift=8)
    sheet.leader(cut(Y * sy + Z * (s1[1][2] - .2)), (cut(Y * sy)[0] + 14, 152),
                 [f"2x {callout(model.parts[f'{d}_tip_screw_1'])}, sort 3.80-4.05",
                  "dorsal \u00d83.00 throat (2.84-2.85 sliced); probe \u00d82.50 T4 + M1.6"])
    sheet.leader(cut(Y * (t[1][1] - .8) + Z * (tz0 + .6)), (351, 100),
                 ["7075-T6 bevel: 1.60 end / 0.65 +X",
                  "0.20 slide gap; 0.30 45\u00b0 bridge",
                  "PROPOSED: THRU \u00d81.25-1.30, TAP PRE-BEVEL",
                  "DORSAL CSK \u00d82.00 MAX; PALMAR DEBURR 0.10"], size=2.1)

    # 05 the same construction on the other bones
    x = 214
    sheet.heading(x, 69, "05", "All bones", "drive-local mm; MCP 17-4PH H900, PIP 7075-T6")
    rows = []
    for f_ in rig.FINGERS:
        for a, z in (("mcp", "pip"), ("pip", "dip")):
            one = _local(model, f"{f_}_{a}", [f"{f_}_{a}_link", f"{f_}_{a}_cheek"])
            hole = _holes(one[f"{f_}_{a}_link"], X, 1.6)
            reach = (np.linalg.inv(rig.drive_frame(f"{f_}_{a}")) @ rig.drive_frame(f"{f_}_{z}"))[1, 3]
            c = bounds([one[f"{f_}_{a}_cheek"].shape])
            mark = section(one[f"{f_}_{a}_cheek"].shape, View(X, Z, 1, (0, 0), Y * hole[0][1]), (-14, -9, 0, 9))
            solid = any(g.contains(LineString([(c[0][0] + .1, -.1), (c[0][0] + .1, .1)])) for g in mark)
            rows.append((f"{f_} {a.upper()}", fmt(reach, 3), fmt(hole[0][1]), fmt(np.ptp([h[2] for h in hole])),
                         fmt(c[1][1] - c[0][1]), "flat" if solid else "yes"))
    sheet.table(x, 63, [("BONE", 0, "l"), ("SPAN", 40, "r"), ("TAP Y", 58, "r"), ("TAP PITCH", 80, "r"),
                        ("CHEEK LENGTH", 106, "r"), ("TROUGH", 124, "r")], rows, 4.2)
    x = 346
    sheet.heading(x, 258, "06", "Machining & wire notes")
    sheet.paragraph(x, 252, [
        "PROPOSED (CONFIRM W/ TOOL):",
        "Blind cheek taps (CAD 3.20):",
        "M1.6x0.35-6H, 2.60 min full.",
        "Drill \u00d81.25-1.30, full \u00d8 3.50-4.10",
        "pt extra (clear +0.35/1P; shop",
        "states chamfer & end form).",
        "1-form mill: full \u00d8 3.20-3.40.", "",
        "Little PIP only (PROPOSED):",
        "Tap to distal 0.958 \u00b10.05; tap",
        "before distal finish; no sliver/",
        "burr; report any opening.", "",
        "Little DIP (PROPOSED): thru",
        "tap pre-bevel; dorsal csk \u00d82.00",
        "max; palmar deburr 0.10, no csk.", "",
        "7075: DRILL, TAP, DEBURR,",
        "INSPECT, MASK, ANODISE,",
        "UNMASK, GAUGE 6H. H900:",
        "shop proposes tap (FG02).",
        "Cheeks \u00d83.04 (3.80-4.10);",
        "tips \u00d83.00 (3.80-4.05). Wires",
        "loose at bends; tips nose up."], 2.05, lead=1.35)
    return sheet


# --- thumb -----------------------------------------------------------------------

CHAIN = ("thumb_opposition", "thumb_cmc", "thumb_mcp", "thumb_ip")


def thumb(model, page, pages):
    sheet = _sheet(model, "TB01", "Thumb stack", "1.75:1", ("palm", "thumb", "drives"), page, pages)
    rig, q = model.rig, model.parts
    names = [n for n, v in q.items() if v.group in ("thumb", "drive") and "thumb_" in n
             or re.match(r"thumb_\w+_ear_screw|palm_thumb_opposition_seat(_\d_screw)?$", n)]
    bodies = {"thumb_opposition": "thumb_opposition_yoke", "thumb_cmc": "thumb_cmc_yoke",
              "thumb_mcp": "thumb_mcp_yoke", "thumb_ip": "thumb_ip_blade"}
    base, shift, ends = 0 * X, {"palm_thumb_opposition_seat": 0 * X}, {}
    for j in CHAIN:
        F = rig.drive_frame(j)
        a = F[:3, 0]
        body = base + a * 34
        rules = {f"{j}_ear_screw_*": base - a * 13, f"drive_{j}_*": base + a * 20, bodies[j]: body,
                 f"{j}_rotor_screw_*": body + a * 13}
        if j == CHAIN[0]:
            rules["palm_thumb_opposition_seat_?_screw"] = base + a * 9
        shift.update({n: v for pattern, v in rules.items() for n in names if fnmatch(n, pattern)})
        ends[j] = (F[:3, 3] + base - a * 20, F[:3, 3] + body + a * 26)
        base = body
    along, back = F[:3, 1], F[:3, 2]
    shift["thumb_ip_tip"] = base + along * 14
    shift["thumb_ip_pad"] = base + along * 14 - back * 15
    shift.update({n: base + along * 14 + back * 13 for n in names if fnmatch(n, "thumb_ip_tip_screw_*")})
    if lost := set(names) - set(shift):
        raise ValueError(f"thumb sheet has no place for {sorted(lost)}")
    parts = {n: q[n] for n in names}
    # Look almost square to all four axes, tipped a little toward the output faces.
    axes = np.array([rig.drive_frame(j)[:3, 0] for j in CHAIN])
    clear = np.linalg.eigh(axes.T @ axes)[1][:, 0]
    view = View.looking(clear * np.sign(clear @ TOWARD) + .45 * axes.mean(0), Z, 1.75, (0, 0))
    sheet.heading(12, 269, "01", "Exploded stack", "seen from the palm side, spaced along each drive axis, 1.75:1")
    lines = model.draw(sheet, "stb-iso", parts, view, (14, 22, 282, 262), shift)
    for a, b in ends.values():
        _axis_line(sheet, view, a, b)
    items = [(["palm_thumb_opposition_seat"], "Base seat", _made(q["palm_thumb_opposition_seat"])),
             (["palm_thumb_opposition_seat_?_screw"], "Seat screw", callout(q["palm_thumb_opposition_seat_1_screw"])),
             ([f"drive_{j}_stator" for j in CHAIN], "Drive module", "Mosrac J1506\u2020"),
             ([f"{j}_ear_screw_*" for j in CHAIN], "Ear screw", callout(q["thumb_cmc_ear_screw_1"])),
             (["thumb_opposition_yoke"], "Opposition yoke", _made(q["thumb_opposition_yoke"])),
             (["thumb_cmc_yoke"], "CMC yoke", _made(q["thumb_cmc_yoke"])),
             (["thumb_mcp_yoke"], "MCP yoke", _made(q["thumb_mcp_yoke"])),
             (["thumb_ip_blade"], "Tip blade", _made(q["thumb_ip_blade"])),
             ([f"{j}_rotor_screw_*" for j in CHAIN], "Rotor screw", callout(q["thumb_cmc_rotor_screw_1"])),
             (["thumb_ip_tip"], "End core", _made(q["thumb_ip_tip"])),
             (["thumb_ip_pad"], "Soft pad", "Polyurethane, Shore A 40 nominal, cast"),
             (["thumb_ip_tip_screw_*"], "Tip screw", callout(q["thumb_ip_tip_screw_1"]) + ", low head")]
    x = 290
    sheet.heading(x, 269, "02", "Parts", "thumb & base seat (ref-only wires excluded)")
    y = _bom(sheet, model, x, 262.5, items, 118, 57)
    _balloons(sheet, view, lines, SPOTS)
    sheet.heading(x, y - 3, "03", "Fit order")
    sheet.paragraph(x, y - 9, [
        "Build full thumb off palm (base seat included); mark motor zero.",
        "Motor into seat from +X; item 4 from rear. Link onto rotor; item 9 from +X.",
        "Press pad buttons into core, slide onto blade; item 12 from back.",
        "Solder wires last from open rear; base feed hangs free on palm side.",
        "Enter palm from palmar side (guard OFF); item 2 from same side."], 2.35)
    sheet.heading(x, y - 34, "04", "Cautions")
    sheet.paragraph(x, y - 40, [
        "Item 9 (M1.6x3): sort 2.80-3.10, gauge 1.70-2.00 (reject >2.20); never -ALK.",
        "Item 4 (M1.6x4): sort 3.80-4.05, <=0.05 proud (opposition 0.40 gap).",
        "Item 12 (CBSST2-5, alt SLH0205): measured-only 4.80-5.10, 1.3 hex;",
        "retighten PETG roof after 1st day/load. Blade through-tapped (1.5P).",
        "No wire clip modelled on any thumb link. Leave rear zone open (flex\u2020).",
        "No torque, preload, bearing load or pad retention spec released\u2020"], 2.35)
    return sheet


TOWARD = (-1, -1, 0)
SPOTS = {1: ("palm_thumb_opposition_seat", (-20, 14)), 2: ("palm_thumb_opposition_seat_?_screw", (-16, -8)),
         3: ("drive_thumb_opposition_stator", (22, 8)), 4: ("thumb_opposition_ear_screw_*", (14, 10)),
         5: ("thumb_opposition_yoke", (22, 0)), 6: ("thumb_cmc_yoke", (0, 26)), 7: ("thumb_mcp_yoke", (0, 28)),
         8: ("thumb_ip_blade", (0, 24)), 9: ("thumb_cmc_rotor_screw_*", (-10, -12)), 10: ("thumb_ip_tip", (2.5, -19)),
         11: ("thumb_ip_pad", (11, -22)), 12: ("thumb_ip_tip_screw_*", (-14, 12))}


def thumb_links(model, page, pages):
    sheet = _sheet(model, "TB02", "Thumb yokes and tip", "2:1 AND 4:1", ("thumb",), page, pages)
    rig = model.rig
    rows = []
    for i, (j, nxt, title) in enumerate(((CHAIN[0], CHAIN[1], "Opposition yoke"), (CHAIN[1], CHAIN[2], "CMC yoke"),
                                         (CHAIN[2], CHAIN[3], "MCP yoke"))):
        name = f"{j}_yoke"
        P = _local(model, j, [name])
        T = np.linalg.inv(rig.drive_frame(j)) @ rig.drive_frame(nxt)
        c, x0 = T[:3, 3], 12 + 134 * i
        b = bounds([P[name].shape])
        sheet.heading(x0, 269, f"0{i + 1}", title, f"{_made(model.parts[name])}, 2:1")
        face = View(Y, Z, 2, (x0 + 34, 222 if i else 230))
        plan = View(Y, -X, 2, (x0 + 34, 158 if i else 166))
        for key, v in (("face", face), ("plan", plan)):
            model.draw(sheet, f"stl-{j}-{key}", P, v)
            sheet.cross(v(0 * X), 2.4)
            sheet.cross(v(c), 2.4)
        low = min(face(Z * b[0][2])[1], face(c)[1]) - 6
        sheet.dim(face, 0 * Y, c, "x", low, source="axis to next drive centre")
        right = face(Y * b[1][1])[0] + 7
        if abs(c[2]) > .01:
            sheet.dim(face, 0 * Y, c, "y", right, source="axis to next drive centre")
        if abs(c[0]) > .01:
            sheet.dim(plan, 0 * X, c, "y", x0 + 13, source="axis to next drive centre")
        sheet.dim(plan, X * b[0][0], X * b[1][0], "y", right, source="yoke depth along its axis")
        root = section(P[name].shape, View(X, Z, 1, (0, 0), Y * 8.0), (5, -12, 13, 12))
        r = _span(root)
        sheet.dim(face, Y * 8 + Z * r[1], Y * 8 + Z * r[3], "y", x0 + 13, source="neck width at Y 8")
        turn = degrees(np.arccos(np.clip(T[:3, 0] @ X, -1, 1)))
        rows.append((title, *(fmt(v, 3) for v in c), f"{fmt(turn)}\u00b0", fmt(r[3] - r[1]),
                     callout(model.parts[f"{j}_rotor_screw_1"], sku=False),
                     callout(model.parts[f"{nxt}_ear_screw_1"], sku=False)))

    # 04 tip, cut through one clamp screw
    j = CHAIN[3]
    names = [n for n in model.parts if n in ("thumb_ip_blade", "thumb_ip_tip", "thumb_ip_pad")
             or n.startswith("thumb_ip_tip_screw")]
    P = _local(model, j, names)
    one = bounds([P["thumb_ip_tip_screw_1"].shape])
    sx, sy = one.mean(0)[:2]
    cut = View(Y, Z, 4, (56, 84), X * sx)
    sheet.heading(12, 122, "04", "Thumb tip", "section through one clamp screw, 4:1")
    _paint(sheet, cut, P, (-9, -9, 30, 9))
    ends = {n: bounds([P[n].shape]) for n in names}
    length = (np.linalg.inv(rig.drive_frame(j)) @ np.append(rig.tips()["thumb"], 1))[1]
    sheet.cross(cut(0 * Y), 2.6)
    f = cut(Y * length)
    sheet.line([f - (0, 30), f + (0, 22)], .16, RUST, AXIS)
    for k, (v, why) in enumerate(((sy, "clamp screw from IP axis"), (ends["thumb_ip_blade"][1][1], "blade end"),
                                  (ends["thumb_ip_tip"][1][1], "hard core end"),
                                  (ends["thumb_ip_pad"][1][1], "soft pad end"), (length, "tip landmark"))):
        sheet.dim(cut, 0 * Y, Y * v, "x", 51 - 6 * k, source=why)
    sheet.leader(cut(Y * sy + Z * (one[1][2] - .3)), (cut(Y * sy)[0] + 12, 112),
                 [f"2x {callout(model.parts['thumb_ip_tip_screw_1'])}, low head",
                  "alt Azuma SLH0205; sort 4.80-5.10, 1.3 hex"])
    sheet.text(*cut(Y * 24.6 + Z * -.9), "PAD", 2.2, GREY, "middle", mask=True)

    x = 214
    sheet.heading(x, 122, "05", "Axis to axis", "in the drive frame each yoke bolts to")
    y = sheet.table(x, 115.5, [("YOKE", 0, "l"), ("X", 44, "r"), ("Y", 60, "r"), ("Z", 76, "r"), ("TURN", 92, "r"),
                               ("NECK", 106, "r"), ("ROTOR 5x", 114, "l"), ("EARS 4x", 146, "l")], rows, 4.6)
    sheet.line([(x + 146, 113.9), (x + 178, 113.9)], .18, INK)
    sheet.heading(x, y - 6, "06", "Interfaces and cautions")
    sheet.paragraph(x, y - 12, [
        "Root (R0.30 land, rolled R0.50/R1.35) & seat per H20S-FG02. CMC yoke is 17-4PH H900.",
        "Blade (PROPOSED, confirm w/ tool): 2x M2x0.4-6H THRU, drill \u00d81.60-1.65, dorsal chmf 0.20 max,",
        "palmar exit deburr 0.10 max, no csk. 7075: DRILL, TAP, DEBURR, INSPECT, MASK, ANODISE, UNMASK, GAUGE 6H.",
        "Tip slot: 0.20/side, 0.40 under/end; sculpted core & Shore A 40 trial pad. Retighten PETG.",
        "No wire clip or trough exists on these links; keep open rear zone clear (flex life\u2020).",
        f"Pad ends {fmt(length - ends['thumb_ip_pad'][1][1])} short of tip landmark (skin allowance). No torque/preload/bearing spec\u2020"], 2.2)
    return sheet


# --- wrist -----------------------------------------------------------------------

def _inserts(P, stem):
    """Insert axes, measured from the installed inserts."""
    return np.array([bounds([P[n].shape]).mean(0) for n in sorted(P) if re.fullmatch(rf"palm_{stem}_\d_insert", n)])


def wrist(model, page, pages):
    sheet = _sheet(model, "WR01", "Wrist mount and cable path", "2:1", ("palm", "electronics"), page, pages)
    P = model.parts
    fixed = model.pick(lambda p: p.link == "palm" and p.group in ("palm", "electronics")
                       and "ear_screw" not in p.name)
    wires = [n for n, p in fixed.items() if p.group == "electronics" and re.search("loom|wire|cable", n)]
    boards = [n for n, p in fixed.items() if p.group == "electronics" and "interposer" in n]
    frame, guard = P["palm_frame"].shape, bounds([P["palm_guard"].shape])
    arm_y = bounds([frame])[0][1]
    arm, board, lids, cuff = (_inserts(P, s) for s in ("arm", "board", "guard", "cuff"))
    solid = {n: p for n, p in fixed.items() if p.process != "reference" or n in wires}

    # 01 arm face, seen from the arm. Little finger is on the right.
    face = View.looking(-Y, Z, 2, (92, 212))
    sheet.heading(12, 269, "01", "Arm face", "looking distally from the arm")
    model.draw(sheet, "swr-face", _clip({n: p for n, p in fixed.items() if p.group == "palm"},
                                        (-60, arm_y - 1, -40), (60, -.02, 40)), face)
    ring = section(frame, View.looking(-Y, Z, 1, (0, 0), Y * (arm_y + .05)), (-40, -25, 40, 25))
    x0, z0, x1, z1 = _span(ring)
    mouth = min((_ring_box(r.coords) for p in ring for r in p.interiors),
                key=lambda b: abs(b[0] + b[2]) + abs(b[1] + b[3]))
    at = lambda u, v: (u, arm_y, v)
    for p in arm:
        sheet.cross(face(p), 3.4)
    xs, zs = sorted(set(arm[:, 0].round(4))), sorted(set(arm[:, 2].round(4)))
    sheet.centre(face(at(x0, 0)), face(at(x1, 0)), 3)
    sheet.centre(face(at(0, z0)), face(at(0, z1)), 4)
    sheet.dim(face, (xs[0], arm_y, zs[1]), (xs[1], arm_y, zs[1]), "x", 252, source="arm insert axes")
    sheet.dim(face, at(x0, z1 - 7), at(x1, z1 - 7), "x", 259, source="arm face section")
    sheet.dim(face, at(mouth[0], mouth[1]), at(mouth[2], mouth[1]), "x", 172, source="cable mouth")
    sheet.dim(face, (xs[0], arm_y, zs[0]), (xs[0], arm_y, zs[1]), "y", 166, source="arm insert axes")
    sheet.dim(face, at(x1 - 7, z0), at(x1 - 7, z1), "y", 174, source="arm face section")
    sheet.dim(face, at(mouth[0], mouth[1]), at(mouth[0], mouth[3]), "y", 20, source="cable mouth")
    insert = bounds([P["palm_arm_1_insert"].shape])
    low = next(p for p in arm if p[2] < 0 and face(p)[0] > 92)
    sheet.leader(face(low) + (2.6, -3.7), (142, 172),
                 [f"4x M3 heat-set insert", f"\u00d8{fmt(np.ptp(insert[:, 0]))} x {fmt(np.ptp(insert[:, 1]))} installed"])
    sheet.text(46, 172, "PALMAR SIDE", 2.3, GREY)

    # 02 lengthwise section, off the centre rib so the bay stays readable
    plane = bay_plane(P)
    cut = View(Y, Z, 2, (256, 212), X * plane)
    y_end = 56.
    window = (arm_y - 1, -30, y_end, 30)
    sheet.heading(196, 269, "02", "Section A-A", f"at X {fmt(plane)}, beside the centre rib, from the little finger side")
    model.draw(sheet, "swr-aa", _clip({n: P[n] for n in ("palm_frame", "palm_guard")},
                                      (-60, arm_y - 1, -40), (plane, y_end, 40)), cut)
    faces = _paint(sheet, cut, solid, window)
    pt = lambda y, z: X * plane + Y * y + Z * z
    crease, floor = cut(pt(0, 0)), cut(pt(0, -16.5))[1]
    sheet.line([(crease[0], floor - 6), (crease[0], 250)], .16, RUST, AXIS)
    sheet.text(crease[0] - 2, 252, "CREASE  Y 0", 2.3, RUST, "end")
    seat_z = bounds([P["palm_board_insulator_1"].shape])[1][2]
    saddle = max(q.bounds[3] for q in section(frame, View(X, Z, 1, (0, 0), Y * 2.5), (-9, -12, 15, 8)))
    tray = [q for q in section(frame, View(X, Z, 1, (0, 0), Y * 24), (plane - 2, -12, plane + 2, 0))]
    deck = _span(tray)
    right = cut(pt(y_end, 0))[0] + 8
    sheet.dim(cut, pt(arm_y, -15.5), pt(0, -15.5), "x", floor - 9, source="arm face to crease")
    if "wrist_interposer" in P:
        pcb = bounds([P["wrist_interposer"].shape])
        sheet.dim(cut, pt(0, 0), pt(pcb[0][1], pcb[0][2]), "x", floor - 9, source="board edge")
        sheet.dim(cut, pt(pcb[0][1], pcb[0][2]), pt(pcb[1][1], pcb[0][2]), "x", floor - 9, source="board length")
    sheet.dim(cut, pt(24, deck[1]), pt(24, guard[1][2]), "y", right + 14, source="mid palm, floor to guard")
    sheet.dim(cut, pt(24, 0), pt(24, seat_z), "y", right, source="board underside over wrist axis", shift=-11)
    sheet.dim(cut, pt(24, 0), pt(24, guard[0][2]), "y", right + 7,
              source="guard post land over wrist axis")
    sheet.leader(cut(pt(2.5, saddle - .3)), (cut(pt(9, 0))[0], floor + 2), "Cable saddle, tie slot & band", dot=True)

    # 03 section at the crease, where the duct is lowest
    station = -.5
    neck = View.looking(-Y, Z, 2, (92, 92), Y * station)
    sheet.heading(12, 146, "03", "Section B-B", f"at Y {fmt(station)}, cable gate")
    gate = _paint(sheet, neck, solid, (-40, -25, 40, 25))
    duct = max((_ring_box(r.coords) for p in gate["palm_frame"] for r in p.interiors),
               key=lambda b: (b[2] - b[0]) * (b[3] - b[1]))
    q = lambda u, v: (u, station, v)
    ox0, oz0, ox1, oz1 = _span(gate["palm_frame"])
    sheet.dim(neck, q(duct[0], duct[3]), q(duct[2], duct[3]), "x", 137, source="duct at crease")
    sheet.dim(neck, q(duct[2], duct[1]), q(duct[2], duct[3]), "y", 172, source="duct at crease")
    sheet.dim(neck, q(duct[2], 0), q(duct[2], duct[1]), "y", 166, source="duct floor over wrist axis", shift=-9)
    middle = (duct[0] + duct[2]) / 2
    sheet.line([neck(q(0, oz0)) - (0, 3), neck(q(0, oz1)) + (0, 3)], .12, GREY, AXIS)
    sheet.dim(neck, q(middle, duct[1] - 1), q(0, duct[1] - 1), "x", 86, source="duct centre from wrist centre", shift=-11)
    sheet.dim(neck, q(ox0, 0), q(ox1, 0), "x", 48, source="wrist under cuff tongue")
    sheet.dim(neck, q(ox0 + 9, oz0), q(ox0 + 9, oz1), "y", 20, source="wrist under cuff tongue")
    looms = [f for n, fs in gate.items() if n in wires for f in fs]
    if looms:
        lb = _span(looms)
        side_gap = min(lb[0] - duct[0], duct[2] - lb[2])
        top_gap, under_gap = duct[3] - lb[3], lb[1] - duct[1]
        sheet.measured.append({"label": "loom clearance side/top/under", "source": "section B-B",
                               "value_mm": [round(float(v), 4) for v in (side_gap, top_gap, under_gap)]})
        wire_line = (f"Loom to duct nom: {fmt(side_gap)} side, {fmt(top_gap)} top, {fmt(under_gap)} below\u2020 "
                     f"({len(looms)} ref-only \u00d80.63 envelopes, not cut/ordered).")
    else:
        wire_line = "No wires drawn. The Slim loom model is not released."
    sheet.paragraph(12, 41, [
        wire_line,
        "Size 3 band (2.16 nom/2.39 max) flush @ Y 1.00; J1-J5 \u00b10.20 cut, reject if 0.10 feeler fits either flank; \u00b10.10 knuckle cut.",
        "Board bolted: mate J6-J10 center-out (J8-J7-J9-J6-J10, 45\u00b0 slant, do not lift board); keep arm plugs proximal to Y -25.",
        "Guard OFF to unplug J6-J10 or lift middle/ring (clear neighbor feed at J9/ring & index). Lift inboard lever straight up (30 cyc max).",
        "UL/PCB hold: 29 V / +75\u00b0C cap; 1.2 mm PCB warpage <=0.02; J1506 pinout TBD (do not copy board pin order)."], 2.1, lead=1.5)

    # 04 interposer bay, guard lifted off
    bay = View.looking(Z, Y, 2, (278, 40))
    sheet.heading(196, 146, "04", "Interposer bay", "dorsal, guard and wires removed")
    inside = {n: p for n, p in fixed.items() if n not in wires and n != "palm_guard"
              and not n.startswith(("tap", "palm_guard")) or re.fullmatch(r"palm_guard_\d_insert", n)}
    model.draw(sheet, "swr-bay", _clip(inside, (-32, .05, -11), (36, 48, 40)), bay)
    for p in (*board, *lids):
        sheet.cross(bay(p), 2.6)
    bx, by = sorted(set(board[:, 0].round(4))), sorted(set(board[:, 1].round(4)))
    g = lambda u, v: X * u + Y * v
    o = bay(0 * X)
    sheet.line([o - (0, 4), o + (0, 98)], .12, RUST, AXIS)
    sheet.text(o[0] - 1.5, o[1] + 98.5, "WRIST CENTRE  X 0", 2.2, RUST, "end")
    sheet.dim(bay, g(bx[0], by[0]), g(0, by[0]), "x", 31, source="board screw from wrist centre")
    sheet.dim(bay, g(0, by[0]), g(bx[1], by[0]), "x", 31, source="board screw from wrist centre")
    sheet.dim(bay, g(bx[1], by[0]), g(bx[1], by[1]), "y", 354, source="board screw axes")
    sheet.dim(bay, g(bx[0], 0), g(bx[0], by[0]), "y", 208, source="board screw from crease")
    x = 364
    sheet.text(x, 140, "GUARD SCREWS", 2.2, GREY)
    y = sheet.table(x, 134, [("NO", 0, "l"), ("X", 22, "r"), ("Y", 38, "r")],
                    [(str(i), fmt(p[0]), fmt(p[1])) for i, p in enumerate(lids, 1)], 4.2)
    for i, p in enumerate(lids, 1):
        c = bay(p)
        sheet.text(c[0] + 3.4, c[1] + 2.2, str(i), 2.6, RUST, bold=True, mask=True)
        sheet.measured.append({"label": fmt(p[0]), "value_mm": [round(float(v), 4) for v in p[:2]],
                               "source": f"guard insert {i}"})
    screw = lambda n: callout(P[n], sku=False)
    sheet.paragraph(x, y - 3, [
        f"Guard 4x {screw('palm_guard_1_screw')} (T6)", "bare/work; S8p M2x8 Plate only",
        f"Board 4x {screw('palm_board_1_screw')} (1.3 hex)", f"on {fmt(np.ptp(bounds([P['palm_board_insulator_1'].shape])[:, 2]))} insulators",
        f"Cuff 2x {screw('palm_cuff_1_screw')} (1.3 hex)", f"at X \u00b1{fmt(cuff[:, 0].max())}, Y {fmt(cuff[0][1])}",
        "M2 inserts (tip <=\u00d83.7);", "use seat/guard as templates.",
        "Dress 20\u00b0 thumb land flat.",
        "J1-J5 exit -Y; J6-J10 +Y", "(headers are ref keepouts).",
        f"Board Z {fmt(seat_z)}, Guard Z {fmt(guard[1][2])}",
        *([] if boards else ["", "Board not drawn.", "Slim electronics is", "not released."])], 2.25, lead=1.45)
    q_ = cut(pt(station, 0))[0]
    for yy, d in ((floor - 3.5, 1), (247, -1)):
        sheet.line([(q_, yy), (q_, yy + 4 * d)], .5)
        sheet.line([(q_, yy), (q_ + 3, yy)], .25)
        sheet.arrow((q_ + 5, yy), (q_, yy), INK, 2.4)
        sheet.text(q_ + 6, yy - 1.1, "B", 3.4, INK, bold=True)
    return sheet


SHEETS = {"ga": general_arrangement, "wr": wrist, "fg": finger, "fg2": joint, "fg3": links,
          "tb": thumb, "tb2": thumb_links, "gp": personal_arrangement}
NEEDS = {"wr": {"palm"}, "fg": {"fingers", "drives"}, "fg2": {"fingers", "palm", "drives"}, "fg3": {"fingers"},
         "tb": {"palm", "thumb", "drives"}, "tb2": {"thumb"}}
