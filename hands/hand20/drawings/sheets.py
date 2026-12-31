"""HAND20 sheet set. Every number comes from a part, a bore or a joint frame."""
from __future__ import annotations

import re

from dataclasses import replace
from fnmatch import fnmatch
from math import cos, radians, sin

import cadquery as cq
import numpy as np
from handcad import palm, skeleton
from handcad.assembly import MECHANISM
from handcad.core import place

from .draft import (BRONZE, GREY, INK, PALE, RUST, STEEL, TEAL, Sheet, View, bores, bounds, fmt,
                    section, text_width)

REV = "P1"
X, Y, Z = np.eye(3)
SHORT = {"index": "I", "middle": "M", "ring": "R", "little": "L", "thumb": "T"}
LEGEND = "Dagger \u2020: open until a J1506 sample is measured. Brackets: reference."


def label(joint):
    digit = joint.split("_")[0]
    chain = [j.name for j in skeleton.joints() if j.digit == digit]
    return f"{SHORT[digit]}{chain.index(joint) + 1}"


def style(part):
    """Weight and tone by group: structure leads, purchased items recede."""
    if part.group == "drive":
        return .13, STEEL
    if part.group == "transmission":
        return .13, BRONZE
    if part.group == "electronics":
        return .13, TEAL
    if part.process == "buy":
        return .10, GREY
    return .22, INK


class Model:
    """Neutral parts plus the projector that draws them."""

    def __init__(self, parts, missing, project, rig=skeleton, series="H20", release="BASELINE",
                 rev=REV, status=None, pose_loader=None):
        self.parts = {p.name: p for p in parts}
        self.missing, self.project = tuple(missing), project
        self.rig, self.series, self.release = rig, series, release
        self.rev = rev
        self.status = status or f"{release}, PRELIMINARY"
        self._pose_loader = pose_loader

    def posed(self, pose):
        if pose == "neutral":
            return self.parts
        if self._pose_loader:
            return self._pose_loader(pose)
        move = self.rig.delta(pose)
        return {n: replace(p, shape=place(p.shape, move[p.link])) for n, p in self.parts.items()}

    def pick(self, test):
        return {n: p for n, p in self.parts.items() if test(p)}

    def draw(self, sheet, key, parts, view, box=None, offsets=None):
        shapes = {n: p.shape.translate(tuple(offsets[n])) if offsets and n in offsets else p.shape
                  for n, p in parts.items()}
        lines = self.project(key + repr(sorted((n, np.round(o, 6).tolist()) for n, o in
                                               (offsets or {}).items())), shapes, view)
        if box:
            view.fit(lines, box)
        sheet.geometry(view, lines, lambda n: style(parts[n]))
        return lines


def _status(model, needs):
    gaps = [m for m in model.missing if m in needs]
    return f"PARTIAL: {', '.join(gaps)} not released" if gaps else model.status


def bay_plane(parts):
    """X of the Slim lengthwise wrist section: 5 mm beside the board centre, clear of the rib."""
    posts = [bounds([p.shape]).mean(0)[0] for n, p in parts.items() if fnmatch(n, "palm_board_?_insert")]
    return float(np.mean(posts)) + 5


# --- 1. general arrangement -----------------------------------------------------

def general_arrangement(model, page, pages, pose="neutral"):
    """Dorsal and thumb-side views of whatever assembly it is given, full size.

    The model carries its own skeleton, so a Slim assembly is drawn by passing
    Model(parts, missing, project, rig=slim.profile, series="H20S", release="SLIM").
    """
    neutral, rig = pose == "neutral", model.rig
    slim = rig is not skeleton
    legend = ("Dagger \u2020: unmeasured J1506 / wire / flex-life hold. Brackets: reference. Teal: ref-only envelopes."
              if slim else LEGEND)
    sheet = Sheet(f"{model.series}-GA0{1 if neutral else 2}",
                  "General arrangement" if neutral else f"Arrangement, {pose} pose", "1:1",
                  _status(model, MECHANISM), page, pages, model.rev, legend)
    tips, frames, joints = rig.tips(pose), rig.frames(pose), rig.joints()
    parts, angles = model.posed(pose), rig.pose(pose)
    extents = {n: bounds([p.shape]) for n, p in parts.items()}
    box = np.array([np.min([b[0] for b in extents.values()], 0), np.max([b[1] for b in extents.values()], 0)])

    def extreme(end, k):
        """Middle of the part that sets this side of the envelope."""
        pick = (min if end == 0 else max)(extents.values(), key=lambda b: b[end][k])
        point = pick.mean(0)
        point[k] = pick[end][k]
        return point
    top = max(box[1][1], max(t[1] for t in tips.values()))
    base = 34 - box[0][1]
    dorsal = View.looking(Z, Y, 1, (0, 0))
    side = View.looking(-X, Y, 1, (0, 0))
    gap = max(102, 28 + box[1][2] - box[0][2] + 16)
    dorsal.at = np.array([gap - box[0][0], base])
    side.at = np.array([28 - box[0][2], base])

    sheet.heading(12, 269, "01", "Thumb side")
    sheet.heading(gap - 10, 269, "02", "Dorsal", f"right hand, {pose} pose")
    tag = f"{pose}-posed" if (not neutral and model._pose_loader) else pose
    model.draw(sheet, f"ga-side-{tag}", parts, side)
    model.draw(sheet, f"ga-dorsal-{tag}", parts, dorsal)

    # Wrist crease is the datum for every table entry.
    for view, lo, hi in ((side, (0, 0, box[0][2]), (0, 0, box[1][2])),
                         (dorsal, (box[0][0], 0, 0), (box[1][0], 0, 0))):
        a, b = view(lo), view(hi)
        sheet.line([a - (4, 0), b + (4, 0)], .16, RUST, (5, 1.2, 1, 1.2))
    p = dorsal((box[0][0], 0, 0))
    sheet.text(p[0] - 3, p[1] - 3.4, "WRIST CREASE  Y 0", 2.3, RUST)
    spots = [dorsal(frames[f"{f}_spread"][:3, 3]) for f in ("index", "little")]
    sheet.probe = {"kind": "I1 to L1 centres", "paper_mm": [q.tolist() for q in spots],
                   "model_mm": float(np.ptp([frames[f"{f}_spread"][0, 3] for f in ("index", "little")]))}

    for j in joints:
        c = dorsal(frames[j.name][:3, 3])
        sheet.cross(c)
        sheet.text(c[0] + 2.0, c[1] + .9, label(j.name), 2.3, RUST, mask=True)
        if j.digit == "thumb":
            c = side(frames[j.name][:3, 3])
            sheet.cross(c)
            sheet.text(c[0] + 2.0, c[1] + .9, label(j.name), 2.3, RUST, mask=True)
    for t in tips.values():
        c = dorsal(t)
        sheet.line([c - (4, 0), c + (4, 0)], .25, RUST)

    # Envelope and reach dimensions
    face, hand = np.array([0, box[0][1], 0]), tips["middle"]
    right = dorsal(box[1])[0]
    sheet.dim(dorsal, (0, 0, 0), hand, "y", right + 14, source="skeleton.tips")
    if "palm" not in model.missing:  # without the cuff the lowest part is not the arm face
        sheet.dim(dorsal, face, (0, 0, 0), "y", right + 14, source="arm face to crease")
        sheet.dim(dorsal, face, hand, "y", right + 21, ref=True, source="arm face to finished tip")
    sheet.dim(dorsal, extreme(0, 0), extreme(1, 0), "x", 24, source="part bounds")
    sheet.dim(side, extreme(0, 2), extreme(1, 2), "x", 24, source="part bounds")
    knuckles = [frames[f"{d}_spread"][:3, 3] for d in rig.FINGERS]
    y = dorsal(hand)[1] + 5
    for a, b in zip(knuckles, knuckles[1:]):
        sheet.dim(dorsal, a * (1, 0, 1) + hand * Y, b * (1, 0, 1) + hand * Y, "x", y,
                  source="spread axis pitch")

    # Section references. A-A sits where the wrist sheet of this profile cuts.
    slim = model.rig is not skeleton
    if "palm" not in model.missing:
        cut = bay_plane(model.parts) if slim else 0
        bottom, upper = dorsal((cut, box[0][1], 0)), dorsal((cut, 46, 0))
        for q, s in ((bottom, -1), (upper, 1)):
            sheet.line([q + (0, 1.0 * s), q + (0, 5 * s)], .5)
            sheet.arrow(q + (-5, 4 * s), q + (0, 4 * s), INK, 2.4)
            sheet.line([q + (0, 4 * s), q + (-3, 4 * s)], .25)
            sheet.text(q[0] + 5, q[1] + 4 * s - 1, "A", 3.4, INK, "end", True, mask=True)
        thumb = side(frames["thumb_opposition"][:3, 3])
        sheet.circle(thumb, 15, .3, INK, (6, 1.2, 1.2, 1.2))
        sheet.text(thumb[0] - 11.5, thumb[1] - 13.5, "C", 3.4, INK, "end", True, mask=True)

    # Tables
    x = 299
    sheet.heading(x, 269, "03", "Joint datums", "stator centre, wrist origin")
    rows = []
    for i, j in enumerate(joints):
        if i and i % 4 == 0:
            rows.append(None)
        c = frames[j.name][:3, 3]
        rows.append((label(j.name), j.name.replace("_", " "), *(fmt(v) for v in c),
                     f"{fmt(j.limits[0])} / {fmt(j.limits[1])}" if neutral else fmt(angles[j.name])))
    y = sheet.table(x, 262.5, [("ID", 0, "l"), ("JOINT", 8, "l"), ("X", 52, "r"), ("Y", 67, "r"),
                               ("Z", 82, "r"), ("LIMITS \u00b0" if neutral else "ANGLE \u00b0", 109, "r")], rows, 4.15)
    y -= 5
    sheet.heading(x, y, "04", "Fingertip reach", "from wrist origin")
    rows = []
    for d, t in tips.items():
        rows.append((d, *(fmt(v) for v in t), fmt(float(np.linalg.norm(t)))))
    y = sheet.table(x, y - 6.5, [("FINISHED TIP", 0, "l"), ("X", 52, "r"), ("Y", 67, "r"), ("Z", 82, "r"),
                                 ("STRAIGHT LINE", 109, "r")], rows, 4.15)
    y -= 5
    if neutral and "personal" in rig.POSES:
        personal = rig.pose("personal")
        moved = [n for n in rig.JOINTS if personal[n]]
        sheet.heading(x, y, "05", "Personal pose", f"drawn on {model.series}-GA02")
        y = sheet.paragraph(x, y - 6, [
            "   ".join(f"{label(n)} {fmt(personal[n])}\u00b0" for n in moved[k:k + 4])
            for k in range(0, len(moved), 4)] + ["Other joints 0\u00b0."], 2.4) - 4
    sheet.heading(x, y, "06" if neutral else "05", "Read with this sheet")
    allowance = rig.CONFIG["interface"].get("tip_allowance", 2)
    if slim:
        notes = [
            "A-A   Wrist and cable section, H20S-WR01",
            "C       Thumb, H20S-TB01 and TB02",
            "Fingers & stack, H20S-FG01, FG02 and FG03",
            f"{len(model.parts)}-part bare mechanism (do not mix working cast cups/skins). Tip +{fmt(allowance)}.",
            "Teal looms, taps & headers: ref-only envelopes (not ordered/weighable).",
            "Rev P5 (Option C): longer tips, beveled tongues, \u00d83.04/\u00d83.00, R0.50/R1.35.",
            "Build hold (PROTOTYPE): no motor, print, torque, preload or flex-life test\u2020"
            if neutral else "Pose is provisional Option C; links, covers & paths unchecked.",
            "Provisional poses: pending canonical motion & soft-skin signoff.",
            *([f"Not drawn: {', '.join(model.missing)}."] if model.missing else []),
        ]
    else:
        notes = [
            "A-A   Wrist and cable section, H20-WR01",
            "C       Thumb base and drive seat, H20-TB01",
            "Finger stack, H20-FG01. Rotor adapter, H20-TR01-A",
            f"Finished tip includes {fmt(allowance)} mm of cover past the hard core.",
            "Joint limits are software targets. They do not clear collisions."
            if neutral else "Pose screened with drive envelopes only. Links, covers and",
            *([] if neutral else ["motion between poses still need a full clearance check."]),
            *([] if "electronics" in model.missing else ["Teal looms are deformable envelopes, not cut lengths."]),
            *([f"Not drawn: {', '.join(model.missing)}. Views show released parts only."]
              if model.missing else []),
        ]
    y = sheet.paragraph(x, y - 6, notes, 2.35 if slim else 2.4)
    sheet.scale_bar(x, 25)
    return sheet


# --- 2. wrist -------------------------------------------------------------------

def _pattern(parts, prefix, axis):
    """Insert axes measured from the installed insert solids."""
    return np.array([min(bores(p.shape, axis), key=lambda b: b[0])[1]
                     for n, p in sorted(parts.items())
                     if n.startswith(prefix) and n.endswith("_insert")])


def _ring_box(points):
    xs, ys = np.asarray(points).T
    return xs.min(), ys.min(), xs.max(), ys.max()


def _clip(parts, lo, hi):
    """Trim parts for a view. Trimmed shapes are never measured."""
    lo, hi = np.asarray(lo, float), np.asarray(hi, float)
    tool = cq.Solid.makeBox(*(hi - lo), cq.Vector(*lo))
    kept = {}
    for name, part in parts.items():
        box = bounds([part.shape])
        if (box[0] >= hi).any() or (box[1] <= lo).any():
            continue
        if (box[0] >= lo).all() and (box[1] <= hi).all():
            kept[name] = part
            continue
        shape = part.shape.intersect(tool)
        if shape.Solids():
            kept[name] = replace(part, shape=shape)
    return kept


def _paint(sheet, view, parts, window, hatch=1.7):
    """Section fills for every part the view plane crosses."""
    out = {}
    for i, (n, p) in enumerate(parts.items()):
        faces = section(p.shape, view, window)
        if not faces:
            continue
        out[n] = faces
        width, color = style(p)
        if p.group == "electronics":
            sheet.cut(view, faces, 0, fill="#D5E4E3", width=width, color=color)
        elif p.group == "drive":
            sheet.cut(view, faces, 0, fill=PALE, width=.18, color=color)
        elif p.process == "buy" and "insert" not in n:
            sheet.cut(view, faces, 0, fill="#C9CFD0", width=.15, color=INK)
        else:
            small = max(f.area for f in faces) * view.scale ** 2 < 150
            sheet.cut(view, faces, hatch * (.55 if small else 1), 135 if i % 2 else 45,
                      fill="#FFFFFF", width=.28)
    return out


def _span(polygons):
    return _ring_box(np.vstack([np.asarray(p.exterior.coords) for p in polygons]))


def wrist(model, page, pages):
    sheet = Sheet("H20-WR01", "Wrist mount and cable path", "2:1",
                  _status(model, ("palm", "electronics")), page, pages, REV, LEGEND)
    P = model.parts
    frame = P["palm_frame"].shape
    arm_y = bounds([frame])[0][1]
    fixed = model.pick(lambda p: p.link == "palm" and p.group in ("palm", "electronics"))
    arm = _pattern(P, "palm_arm", Y)

    # 01 arm face, seen from the arm. Little finger is on the right.
    face = View.looking(-Y, Z, 2, (92, 212))
    sheet.heading(12, 269, "01", "Arm face", "looking distally from the arm")
    model.draw(sheet, "wr-face", _clip({n: p for n, p in fixed.items() if p.group == "palm"},
                                      (-60, arm_y - 1, -40), (60, -.02, 40)), face)
    probe = View.looking(-Y, Z, 1, (0, 0), (0, arm_y + .05, 0))
    ring = section(frame, probe, (-40, -25, 40, 25))
    fx0, fz0, fx1, fz1 = _span(ring)
    holes = [_ring_box(r.coords) for p in ring for r in p.interiors]
    mouth = min(holes, key=lambda b: abs(b[0] + b[2]) + abs(b[1] + b[3]))
    at = lambda u, v: (u, arm_y, v)
    for p in arm:
        sheet.cross(face(p), 3.4, RUST)
    xs, zs = sorted(set(arm[:, 0].round(4))), sorted(set(arm[:, 2].round(4)))
    sheet.centre(face(at(fx0, 0)), face(at(fx1, 0)), 3)
    sheet.centre(face(at(0, fz0)), face(at(0, fz1)), 4)
    sheet.dim(face, (xs[0], arm_y, zs[1]), (xs[1], arm_y, zs[1]), "x", 252, source="arm insert axes")
    sheet.dim(face, at(fx0, fz1 - 7), at(fx1, fz1 - 7), "x", 259, source="arm face section")
    sheet.dim(face, at(mouth[0], mouth[1]), at(mouth[2], mouth[1]), "x", 172, source="cable mouth")
    sheet.dim(face, (xs[0], arm_y, zs[0]), (xs[0], arm_y, zs[1]), "y", 166, source="arm insert axes")
    sheet.dim(face, at(fx1 - 7, fz0), at(fx1 - 7, fz1), "y", 174, source="arm face section")
    sheet.dim(face, at(mouth[0], mouth[1]), at(mouth[0], mouth[3]), "y", 20, source="cable mouth")
    insert = P["palm_arm_1_insert"]
    od = max(b[0] for b in bores(insert.shape, Y))
    low = next(p for p in arm if p[2] < 0 and face(p)[0] > 92)
    sheet.leader(face(low) + (2.6, -3.7), (142, 172),
                 [f"4x {insert.meta['thread']} heat-set insert",
                  f"\u00d8{fmt(od)} x {fmt(insert.meta['length_mm'])} installed"])
    sheet.text(46, 172, "PALMAR SIDE", 2.3, GREY)

    # 02 section A-A
    cut = View(Y, Z, 2, (262, 212))
    window = (arm_y - 1, -30, 46, 30)
    sheet.heading(196, 269, "02", "Section A-A", "at X 0, seen from the little finger side")
    far = _clip({n: P[n] for n in ("palm_frame", "palm_guard", "palm_wrist_band")},
                (-60, arm_y - 1, -40), (0, 46, 40))
    model.draw(sheet, "wr-aa", far, cut)
    solid = {n: p for n, p in fixed.items() if p.process != "reference" or "loom" in n}
    faces = _paint(sheet, cut, solid, window)
    floor = cut((0, 0, -17))[1]
    crease = cut((0, 0, 0))
    sheet.line([(crease[0], floor - 6), (crease[0], 250)], .16, RUST, (5, 1.2, 1, 1.2))
    sheet.text(crease[0] - 2, 252, "CREASE  Y 0", 2.3, RUST, "end")
    z_top = bounds([P["palm_guard"].shape])[1][2]
    board = bounds([P["wrist_interposer"].shape])
    deck = section(frame, View.looking(-Y, Z, 1, (0, 0), (0, 3, 0)), (-12, -5, 12, 20))
    saddle = _span([p for p in deck if p.centroid.y > 0])
    y_end = cut((0, 46, 0))[0]
    sheet.dim(cut, (0, arm_y, -15.5), (0, 0, -15.5), "x", floor - 9, source="arm face to crease")
    right = y_end + 9
    sheet.dim(cut, (0, 44, 0), (0, 44, z_top), "y", right + 14, source="guard top over wrist axis")
    sheet.dim(cut, (0, board[1][1], 0), (0, board[1][1], board[0][2]), "y", right,
              source="interposer seat height")
    sheet.dim(cut, (0, board[1][1], board[1][2]), (0, 44, bounds([P["palm_guard"].shape])[0][2]),
              "y", right + 7, source="board to guard")
    sheet.dim(cut, (0, 0, 0), (0, board[0][1], board[0][2]), "x", floor - 9, source="board edge")
    sheet.dim(cut, (0, board[0][1], board[0][2]), (0, board[1][1], board[0][2]), "x", floor - 9,
              source="board length")
    sheet.leader(cut((0, 3, saddle[3] - .4)), (cut((0, 9, 0))[0], floor + 6),
                 "Cable saddle, strap slot below", dot=True)

    # 03 section B-B at the crease, where the duct is lowest
    station = -.5
    neck = View.looking(-Y, Z, 2, (92, 92), (0, station, 0))
    sheet.heading(12, 146, "03", "Section B-B", f"at Y {fmt(station)}, cable gate")
    gate = _paint(sheet, neck, solid, (-40, -25, 40, 25))
    duct = min((_ring_box(r.coords) for p in gate["palm_frame"] for r in p.interiors),
               key=lambda b: abs(b[0] + b[2]))
    looms = _span([f for n, fs in gate.items() if "loom" in n for f in fs])
    q = lambda u, v: (u, station, v)
    ox0, oz0, ox1, oz1 = _span(gate["palm_frame"])
    sheet.dim(neck, q(duct[0], duct[3]), q(duct[2], duct[3]), "x", 137, source="duct at crease")
    sheet.dim(neck, q(duct[2], duct[1]), q(duct[2], duct[3]), "y", 172, source="duct at crease")
    sheet.dim(neck, q(looms[0], looms[1]), q(looms[2], looms[1]), "x", 101, mark="\u2020",
              source="five loom envelopes")
    sheet.dim(neck, q(ox0, 0), q(ox1, 0), "x", 48, source="wrist under cuff tongue")
    sheet.dim(neck, q(ox0 + 8.4, oz0), q(ox0 + 8.4, oz1), "y", 20, source="wrist under cuff tongue")
    side, top, under = looms[0] - duct[0], duct[3] - looms[3], looms[1] - duct[1]
    sheet.paragraph(12, 37, [
        f"Loom to duct, nominal: {fmt(side)} each side, {fmt(top)} above, {fmt(under)} below\u2020",
        f"Five four-core looms, {fmt(looms[3] - looms[1])} high in the gate. Envelopes only.",
        "Cuff tongue removed. It fills the step outside this outline."], 2.4)
    sheet.measured.append({"label": "loom clearance side/top/under", "source": "section B-B",
                           "value_mm": [round(float(v), 4) for v in (side, top, under)]})

    # 04 interposer bay, guard lifted off
    bay = View.looking(Z, Y, 2, (290, 44))
    sheet.heading(196, 146, "04", "Interposer bay", "dorsal, guard and looms removed")
    inside = {n: p for n, p in fixed.items() if not n.startswith(("loom", "tap")) and n != "palm_guard"
              and not n.startswith("palm_lid") or "lid" in n and n.endswith("insert")}
    model.draw(sheet, "wr-bay", _clip(inside, (-31, .05, -.5), (31, 46, 40)), bay)
    boards, lids = _pattern(P, "palm_board", Z), _pattern(P, "palm_lid", Z)
    for p in (*boards, *lids):
        sheet.cross(bay(p), 2.6, RUST)
    bx, by = sorted(set(boards[:, 0].round(4))), sorted(set(boards[:, 1].round(4)))
    lx, ly = sorted(set(lids[:, 0].round(4))), sorted(set(lids[:, 1].round(4)))
    pt = lambda u, v: (u, v, 0)
    sheet.dim(bay, pt(bx[0], by[0]), pt(bx[1], by[0]), "x", 36, source="board insert axes")
    sheet.dim(bay, pt(lx[0], ly[0]), pt(lx[1], ly[0]), "x", 29, source="guard insert axes")
    sheet.dim(bay, pt(lx[1], ly[0]), pt(lx[1], ly[1]), "y", 372, source="guard insert axes")
    sheet.dim(bay, pt(bx[1], by[0]), pt(bx[1], by[1]), "y", 364, source="board insert axes")
    sheet.dim(bay, pt(lx[0], 0), pt(lx[0], ly[0]), "y", 218, source="guard insert from crease")
    sheet.dim(bay, pt(bx[0], 0), pt(bx[0], by[0]), "y", 211, source="board insert from crease")
    q = cut((0, station, 0))[0]
    for y, d in ((floor - 3.5, 1), (247, -1)):
        sheet.line([(q, y), (q, y + 4 * d)], .5)
        sheet.line([(q, y), (q + 3, y)], .25)
        sheet.arrow((q + 5, y), (q, y), INK, 2.4)
        sheet.text(q + 6, y - 1.1, "B", 3.4, INK, bold=True)
    thread = P["palm_board_1_insert"].meta["thread"]
    sheet.paragraph(376, 124, [f"8x {thread} insert", f"Board underside Z {fmt(board[0][2])}",
                               f"Guard underside Z {fmt(bounds([P['palm_guard'].shape])[0][2])}",
                               "Connector blocks", "are envelopes"], 2.4)
    return sheet


# --- exploded views ---------------------------------------------------------------

def _match(parts, patterns):
    found = [n for n in sorted(parts) if any(fnmatch(n, p) for p in patterns)]
    if not found:
        raise KeyError(f"no part matches {patterns}")
    return found


def _bom(sheet, model, x, y, items, right=122, detail_at=74):
    rows, record = [], []
    for i, (patterns, name, detail) in enumerate(items, 1):
        found = _match(model.parts, patterns)
        p = model.parts[found[0]]
        rows.append((str(i), str(len(found)), name, detail or p.material))
        rows.append(("", "", patterns[0] + (f"  +{len(patterns) - 1}" if len(patterns) > 1 else ""), ""))
        record.append({"item": i, "quantity": len(found), "description": name, "bom_names": found})
    sheet.bom = record
    y0 = y
    sheet.table(x, y, [("ITEM", 0, "l"), ("QTY", 9, "l"), ("PART / BOM NAME", 18, "l"),
                       ("DETAIL", detail_at, "l")], [])
    y -= 5.4
    for i, name in enumerate(rows):
        if i % 2 == 0:
            sheet.text(x + 1, y, name[0], 2.5, INK, bold=True)
            sheet.text(x + 9, y, name[1], 2.4)
            sheet.text(x + 18, y, name[2], 2.4)
            sheet.text(x + detail_at, y, name[3], 2.3)
            y -= 3.1
        else:
            sheet.text(x + 18, y, name[2], 2.0, GREY)
            y -= 4.3
    sheet.line([(x, y0 - 1.6), (x + right, y0 - 1.6)], .18, INK)
    return y


def _anchor(lines, view, name, toward):
    """Edge point of the drawn part closest to its balloon."""
    pts = np.vstack(lines[name]) * view.scale + view.at
    return pts[np.argmin(np.hypot(*(pts - toward).T))]


def _thread(p):
    return f"{p.meta['thread']} x {fmt(p.meta['length_mm'])}"


def callout(p, sku=True):
    """Screw thread and length from the part record, or from its SKU, checked against the solid."""
    code = p.meta.get("sku", "")
    if "length_mm" in p.meta:
        thread, length = p.meta["thread"], float(p.meta["length_mm"])
    else:
        size, length = re.search(r"M(\d+(?:\.\d+)?)[x-](\d+)", code).groups()
        thread, length = f"M{size}", float(length)
    long = max(np.linalg.norm(np.ptp(np.array([v.toTuple() for v in p.shape.Vertices()]), axis=0)), length)
    if not length <= long < length + 5:
        raise ValueError(f"{p.name}: {length} mm in the record does not fit the solid")
    return f"{thread} x {fmt(length)}" + (f", {code}" if sku and code else "")


def finger(model, page, pages, digit="middle"):
    sheet = Sheet("H20-FG01", f"Long finger stack, {digit}", "1.5:1 AND 2:1",
                  _status(model, ("fingers", "drives", "transmission")), page, pages, REV, LEGEND)
    P = model.parts
    s, m, p, d = (f"{digit}_{k}" for k in ("spread", "mcp", "pip", "dip"))
    bends = (m, p, d)
    drive, adapter, arm, screws = 22., 31., 39., 53.
    shift = {f"{s}_yoke": (0, 0, 0)}
    base = 0.

    for joint in bends:
        follow = bends[bends.index(joint) + 1] if joint != d else None
        one_piece = f"{joint}_yoke" in P
        body = base + arm - (0 if one_piece else 12)
        rules = {f"{joint}_ear_screw_*": (base - 13, 0), f"drive_{joint}_*": (base + drive, 0),
                 f"{joint}_rotor_adapter": (base + adapter, 0), f"{joint}_rotor_screw_*": (base + screws, 0),
                 f"{joint}_yoke": (body, 0), f"{joint}_arm": (base + arm, 0),
                 f"{joint}_nut_bar": (body, 15),
                 f"{joint}_bridge": (body, 0), f"{joint}_tip": (body, 0),
                 f"{follow}_seat": (body - 12, 0)}
        for pattern, (dx, dz) in rules.items():
            for n in (n for n in P if fnmatch(n, pattern)):
                shift[n] = (dx, 0, dz)
        for tail in (f"{joint}_arm_screw_*", f"{joint}_tip_screw_*", f"{joint}_bridge_screw_*",
                     f"{follow}_seat_screw_*"):
            for n in (n for n in P if fnmatch(n, tail)):
                # Withdraw toward the head, past the face it enters.
                x0, x1 = bounds([P[n].shape])[:, 0]
                out = 1 if P[n].shape.Center().x > (x0 + x1) / 2 else -1
                shift[n] = (body + out * (x1 - x0 + 7), 0, 0)
        base = body - (0 if one_piece else 12)
    lost = [n for n, q in P.items() if q.group in ("finger", "transmission", "drive")
            and digit in n.split("_")[:2] and f"{s}_" not in n.replace(f"{s}_yoke", "") and n not in shift]
    if lost:
        raise ValueError(f"finger sheet has no place for {lost}")
    parts = {n: P[n] for n in shift}
    view = View.looking((1, -1, 1), Z, 1.5, (0, 0))
    sheet.heading(12, 269, "01", "Exploded stack", "isometric, spaced along each drive axis")
    lines = model.draw(sheet, "fg-iso", parts, view, (14, 88, 280, 263), shift)
    for joint in bends:
        c = skeleton.drive_frame(joint)
        on = [n for n in shift if n.startswith((joint, f"drive_{joint}")) and "tip" not in n
              and not n.endswith(("_seat", "_yoke", "_bar")) and "arm_screw" not in n and "seat_screw" not in n]
        xs = [shift[n][0] for n in on]
        a, b = (view(c[:3, 3] + c[:3, 0] * (k)) for k in (min(xs) - 6, max(xs) + 16))
        sheet.ops.insert(20, ("path", np.array([a, b]), .12, GREY, (5, 1.2, 1, 1.2), False, None))

    one = P[f"{p}_rotor_screw_1"]
    has = lambda *patterns: [q for q in patterns if any(fnmatch(n, q) for n in P)]
    every = lambda tail: has(*(f"{j}_{tail}" for j in bends))
    # role: BOM patterns, name, detail (blank prints the material), balloon host, balloon offset
    roles = {
        "yoke1": (has(f"{s}_yoke"), "Spread yoke", "", f"{s}_yoke", (-14, -12)),
        "drive": ([f"drive_{j}_stator" for j in bends], "Drive module", "Mosrac J1506\u2020",
                  f"drive_{m}_stator", (-10, -24)),
        "ear": (every("ear_screw_*"), "Ear screw", None, f"{m}_ear_screw_*", (0, 13)),
        "adapter": (every("rotor_adapter"), "Rotor adapter", "See H20-TR01-A", f"{m}_rotor_adapter", (0, -22)),
        "rotor": (every("rotor_screw_*"), "Rotor screw", f"NBK {one.meta['sku']}", f"{m}_rotor_screw_*", (6, -15)),
        "plate": (has(f"{m}_arm"), "MCP output plate", "", f"{m}_arm", (-3, -24)),
        "bar": (every("nut_bar"), "Nut bar", "", f"{m}_nut_bar", (-13, 5)),
        "flat": (every("arm_screw_*"), "Plate screw", None, f"{m}_arm_screw_*", (-8, 13)),
        "bridge": (has(f"{m}_bridge"), "Proximal bridge", "", f"{m}_bridge", (-14, 13)),
        "clamp": (has(f"{m}_bridge_screw_*"), "Bridge screw", None, f"{m}_bridge_screw_*", (-12, 6)),
        "seat": (has(f"{p}_seat"), "PIP seat", "", f"{p}_seat", (9, 20)),
        "splice": (has(f"{p}_seat_screw_*"), "Seat screw", None, f"{p}_seat_screw_*", (6, -16)),
        "yoke2": (has(f"{p}_yoke"), "Middle yoke", "", f"{p}_yoke", (-14, 15)),
        "tiparm": (has(f"{d}_arm"), "DIP output arm", "", f"{d}_arm", (-5, -26)),
        "tip": (has(f"{d}_tip"), "Distal core", "", f"{d}_tip", (13, 14)),
        "tipscrew": (has(f"{d}_tip_screw_*"), "Tip screw", None, f"{d}_tip_screw_*", (-8, 13)),
    }
    roles = {k: v for k, v in roles.items() if v[0]}
    item = {k: i for i, k in enumerate(roles, 1)}
    items = [(q, name, _thread(P[_match(P, q)[0]]) if text is None else text)
             for q, name, text, *_ in roles.values()]
    x = 286
    sheet.heading(x, 269, "02", "Parts", "one finger, base drive excluded")
    _bom(sheet, model, x, 262.5, items)
    _balloons(sheet, view, lines, {item[k]: v[3:] for k, v in roles.items()})

    # Mating faces, measured from the parts themselves
    c = skeleton.drive_frame(p)[:3, 3]
    seat, plate = P[f"{p}_seat"], P[f"{m}_arm"]
    look = View(Y, Z, 2, (0, 0), c)
    look.at = np.array([72., 50.])
    sheet.heading(12, 80, "03", "PIP seat", f"from the drive side, 2:1")
    model.draw(sheet, "fg-seat", {f"{p}_seat": seat}, look)
    _seat_dims(sheet, look, seat, c, X, Y, Z, 73.5, 24, 104)
    c = skeleton.drive_frame(m)[:3, 3]
    look = View(Y, Z, 2, (196, 50), c)
    sheet.heading(150, 80, "04", "MCP output plate", "from the output side, 2:1")
    model.draw(sheet, "fg-plate", {f"{m}_arm": plate}, look)
    holes = _axes(plate.shape, X)
    root = min(np.ptp(bounds([f])[:, 0]) for f in plate.shape.Faces() if f.geomType() == "CYLINDER"
               and np.hypot(*(np.array(f.Center().toTuple()) - c)[1:]) < 7)
    flat = any(f.geomType() == "CONE" for f in plate.shape.Faces())
    thread = _tap(plate)
    far = [h for h in holes if (h[1] - c)[1] > 9]
    fix = min(far, key=lambda h: h[0])[0]
    pair = sorted((h[1] for h in far if h[0] == fix), key=lambda v: v[2])
    box = bounds([plate.shape])
    sheet.cross(look(c), 2.2)
    for v in pair:
        sheet.cross(look(v), 2.2)
    sheet.dim(look, c, pair[0], "x", 27, source="plate screw axis from drive axis")
    sheet.dim(look, pair[0], pair[1], "y", 250, source="plate screw pitch")
    sheet.dim(look, c + Z * (box[0] - c)[2], c + Z * (box[1] - c)[2], "y", 174, source="plate root")
    sheet.leader(look(pair[1]) + (1.2, 1.8), (240, 70),
                 [f"2x {thread} tapped" if thread else f"2x \u00d8{fmt(fix)}" + (", 90\u00b0 seat" if flat else ""),
                  f"root {fmt(root)} thick"])
    y = 262.5 - 7.4 * len(items) - 10
    sheet.heading(x, y, "05", "Axis spacing", "all long fingers")
    rows = [(f, *(fmt(v, 3) for v in skeleton.lengths(f))) for f in skeleton.FINGERS]
    y = sheet.table(x, y - 6.5, [("FINGER", 0, "l"), ("MCP-PIP", 50, "r"), ("PIP-DIP", 80, "r"),
                                 ("DIP-TIP", 110, "r")], rows)
    sheet.heading(x, y - 4, "06", "Fit order")
    sheet.paragraph(x, y - 10, [
        f"Seat each drive from its output side. Drive item {item['ear']} from the rear.",
        f"Clamp item {item['adapter']} and the next link with five rotor screws per joint.",
        *([f"Drop item {item['bar']} into its pocket before the plate goes on."] if "bar" in item else []),
        "Build the whole chain off the palm. Neighbours block tool access.",
        *(["Little finger uses a one-piece yoke from MCP to PIP."] if "little_mcp_yoke" in P else []),
        "Torque, thread depth and output moment are not released\u2020",
    ], 2.4)
    return sheet


def _tap(part):
    """Thread called out by a machined part, e.g. '2 x M2x0.4 through cheek'."""
    return part.meta.get("thread", "").split(" x ")[-1].split(" ")[0]


def _axes(shape, axis):
    """Unique bore axes, one entry per diameter and centre line."""
    axis, seen = np.asarray(axis, float), {}
    for d, c in bores(shape, axis):
        seen[(round(d, 3), *(c - axis * (c @ axis)).round(3))] = (round(d, 4), c)
    return list(seen.values())


def _seat_dims(sheet, view, part, c, ax, across, up, y_at, y_low, x_at, tab=9.8, pcd=None,
               word="splice"):
    """Ear bolt square, bore and splice holes of a stator seat."""
    holes = [(d, v, round((v - c) @ across, 3), round((v - c) @ up, 3)) for d, v in _axes(part.shape, ax)]
    ears = [h for h in holes if d_near(np.hypot(h[2], h[3]), (pcd or skeleton.CONFIG["interface"]["stator_pcd"]) / 2)]
    size = min(h[0] for h in ears)
    ears = [h for h in ears if h[0] == size]
    bore = min((h for h in holes if np.hypot(h[2], h[3]) < .01), key=lambda h: h[0])
    splice = [h for h in holes if h[2] < -tab]
    small = min(h[0] for h in splice)
    splice = sorted((h for h in splice if h[0] == small), key=lambda h: h[3])
    sheet.cross(view(c), 2.4)
    for h in (*ears, *splice):
        sheet.cross(view(h[1]), 2.0)
    low, high = min(h[2] for h in ears), max(h[2] for h in ears)
    e1 = next(h for h in ears if h[2] == high and h[3] < 0)
    e2 = next(h for h in ears if h[2] == high and h[3] > 0)
    e3 = next(h for h in ears if h[2] == low and h[3] > 0)
    sheet.dim(view, e3[1], e2[1], "x", y_at, source="ear hole pitch")
    sheet.dim(view, e1[1], e2[1], "y", x_at, source="ear hole pitch")
    sheet.dim(view, splice[0][1], c, "x", y_low, source="splice to drive axis")
    sheet.dim(view, splice[0][1], splice[-1][1], "y", view(splice[0][1])[0] - 11, source="splice pitch")
    radius, thread = bore[0] / 2 * view.scale, _tap(part)
    a = radians(15)
    edge = view(c) + np.array([cos(a), sin(a)]) * radius
    sheet.leader(edge, (x_at + 4, view(c)[1] + 9),
                 [f"\u00d8{fmt(bore[0])} bore", f"4x \u00d8{fmt(size)} on \u00d8{fmt(2 * np.hypot(*e1[2:]))}\u2020",
                  f"2x {thread} tapped" if thread else f"2x \u00d8{fmt(small)} {word}"])


def d_near(a, b, tol=.02):
    return abs(a - b) < tol


def _balloons(sheet, view, lines, spots):
    """Point each balloon at the instance with the most visible outline."""
    seen = lambda n: sum(np.hypot(*np.diff(l, axis=0).T).sum() for l in lines[n])
    for item, (pattern, offset) in spots.items():
        host = max((n for n in lines if fnmatch(n, pattern)), key=seen)
        pts = np.vstack(lines[host]) * view.scale + view.at
        at = (pts.min(0) + pts.max(0)) / 2 + offset
        sheet.balloon(item, _anchor(lines, view, host, at), at)


def thumb_base(model, page, pages):
    sheet = Sheet("H20-TB01", "Thumb base and drive seat", "1.5:1, 2:1 AND 5:1",
                  _status(model, ("palm", "thumb", "drives", "transmission")), page, pages, REV, LEGEND)
    P, j, nxt = model.parts, "thumb_opposition", "thumb_cmc"
    F = skeleton.drive_frame(j)
    c, ax = F[:3, 3], F[:3, 0]

    # 01 stack below the palm, spaced along the opposition axis
    names = {"palm_frame": 0, f"{j}_ear_screw_*": 15, f"palm_{j}_seat": 30, f"palm_{j}_?_screw": 42,
             f"drive_{j}_*": 52, f"{j}_rotor_adapter": 61, f"{j}_yoke": 69, f"{j}_rotor_screw_*": 100}
    shift, parts = {}, {}
    for pattern, d in names.items():
        for n in _match(P, [pattern]):
            shift[n], parts[n] = ax * d, P[n]
    parts.update({n: P[n] for n in _match(P, [f"palm_{j}_?_insert"])})
    local = _clip({"palm_frame": P["palm_frame"]}, c + (-14, -13, -12), c + (24, 24, 22))
    parts.update(local)
    view = View.looking((-.16, .97, -.55), Z, 1.5, (0, 0))
    sheet.heading(12, 269, "01", "Base stack", "seen from below, distal side, 1.5:1")
    lines = model.draw(sheet, "tb-iso", parts, view, (24, 22, 150, 262), shift)
    sheet.ops.insert(20, ("path", np.array([view(c + ax * 8), view(c + ax * 122)]), .12, GREY,
                          (5, 1.2, 1, 1.2), False, None))
    _balloons(sheet, view, lines, {
        1: ("palm_frame", (30, 8)), 2: (f"{j}_ear_screw_*", (20, 4)), 3: (f"palm_{j}_seat", (34, 4)),
        4: (f"palm_{j}_?_screw", (-18, 0)), 5: (f"drive_{j}_stator", (-28, 2)),
        6: (f"{j}_rotor_adapter", (-24, -2)), 7: (f"{j}_yoke", (17, 25)),
        8: (f"{j}_rotor_screw_*", (20, -2))})

    # 02 aligned section through one ear screw and one rotor screw
    sheet.heading(158, 269, "02", "Section through the drive", "aligned, 5:1")
    cx, cy = 226., 196.
    stack = [n for n in (f"palm_{j}_seat", f"drive_{j}_stator", f"drive_{j}_rotor",
                         f"drive_{j}_contacts", f"tap_{j}", f"{j}_rotor_adapter", f"{j}_yoke",
                         *(f"{j}_ear_screw_{i}" for i in range(1, 5)),
                         *(f"{j}_rotor_screw_{i}" for i in range(1, 6))) if n in P]
    I = skeleton.CONFIG["interface"]
    for angle, sign in ((I["stator_angles"][2], 1), (I["output_angles"][3], -1)):
        radial = F[:3, 1] * cos(radians(angle)) + F[:3, 2] * sin(radians(angle))
        half = View(ax, radial * sign, 5, (cx, cy), c)
        window = (-14, 0, 15, 12.2) if sign > 0 else (-14, -12.2, 15, 0)
        _paint(sheet, half, {n: P[n] for n in stack}, window, 1.9)
    axis = View(ax, F[:3, 1], 5, (cx, cy), c)
    sheet.centre(axis(c - ax * 14), axis(c + ax * 15), 2)
    span = lambda n: np.array([(v - c) @ ax for v in _extent(P[n].shape, ax)])
    seat, stator, rotor = span(f"palm_{j}_seat"), span(f"drive_{j}_stator"), span(f"drive_{j}_rotor")
    ring, screw = span(f"{j}_rotor_adapter"), span(f"{j}_rotor_screw_1")
    at = lambda u, v=0: c + ax * u + F[:3, 1] * v
    rim, root, can = 11.4, -6.8, max(d for d, _ in bores(P[f"drive_{j}_stator"].shape, ax))
    top, low = cy + 64, cy - 66
    keep, limit = I["rear_keepout_x"][0], I["head_limit_x"]
    for u in (keep, limit):
        a = axis(at(u))
        sheet.line([a - (0, 62), a + (0, 62)], .13, RUST, (3, 1))
    sheet.dim(axis, at(seat[0], rim), at(seat[1], rim), "x", top, source="seat plate thickness", shift=-13)
    sheet.dim(axis, at(ring[0], -root), at(ring[1], -root), "x", top, source="adapter thickness", shift=-13)
    sheet.dim(axis, at(ring[1], -root), at(I["arm_x"][1], -root), "x", top, source="yoke root thickness", shift=14)
    sheet.dim(axis, at(stator[0], root - 1.2), at(rotor[1], root), "x", low, mark="\u2020", source="drive body length")
    sheet.dim(axis, at(keep, -12.4), at(stator[0], root - 1.2), "x", low, mark="\u2020", source="rear reserve", shift=-15)
    sheet.dim(axis, at(keep, -12.4), at(limit, -12.4), "x", low - 7, ref=True, source="axial reserve")
    sheet.dim(axis, at(rotor[1], root), at(screw[1], root + .4), "x", low, source="output face to screw head", shift=16)
    sheet.text(axis(at(-4))[0], cy - 22, "Drive internals not shown", 2.3, STEEL, "middle")
    bore = min(d for d, v in _axes(P[f"palm_{j}_seat"].shape, ax)
               if np.linalg.norm(np.cross(v - c, ax)) < .01)
    sheet.leader(axis(at(-.6, (bore + can) / 4)), axis(at(-3.4, 10.4)),
                 [f"\u00d8{fmt(bore)} bore", f"\u00d8{fmt(can)} can\u2020"], side=-1)

    # 03 seat plate
    G = palm.seat_frame(j)
    look = View(G[:3, 1], G[:3, 2], 2, (214, 58), c)
    sheet.heading(158, 108, "03", "Base seat", "palm seat, all five base drives, 2:1")
    n = f"palm_{j}_seat"
    model.draw(sheet, "tb-seat", {n: P[n]}, look)
    _seat_dims(sheet, look, P[n], c, ax, G[:3, 1], G[:3, 2], 82, 32, 246)

    # 04 yoke offsets, in the plane of the yoke
    L = skeleton.frames()[j]
    d = skeleton.frames()[nxt][:3, 3]
    link = View.looking(-L[:3, 0], Z, 1, (0, 0), c)
    sheet.heading(308, 108, "04", "Opposition yoke", "1:1")
    pick = {n: P[n] for n in _match(P, [f"{j}_yoke", f"drive_{j}_*", f"drive_{nxt}_*", f"palm_{j}_seat"])}
    lines = model.draw(sheet, "tb-yoke", pick, link, (318, 40, 392, 100))
    sheet.cross(link(d))
    a = link(c)
    sheet.centre(a + (0, 12), (a[0], link(d)[1] - 8), 0)
    sheet.dim(link, c, d, "x", 34, source="opposition axis to CMC axis")
    sheet.dim(link, c, d, "y", 398 if link(d)[0] > a[0] else 312, source="opposition centre to CMC centre")

    one = P[f"{j}_rotor_screw_1"]
    x = 308
    sheet.heading(x, 269, "05", "Parts", "thumb base")
    y = _bom(sheet, model, x, 262.5, [
        (["palm_frame"], "Palm frame, cropped", ""),
        ([f"{j}_ear_screw_*"], "Ear screw", _thread(P[f"{j}_ear_screw_1"])),
        ([f"palm_{j}_seat"], "Base seat", ""),
        ([f"palm_{j}_?_screw"], "Seat screw", _thread(P[f"palm_{j}_1_screw"])),
        ([f"drive_{j}_stator"], "Drive module", "Mosrac J1506\u2020"),
        ([f"{j}_rotor_adapter"], "Rotor adapter", "See H20-TR01-A"),
        ([f"{j}_yoke"], "Opposition yoke", ""),
        ([f"{j}_rotor_screw_*"], "Rotor screw", f"NBK {one.meta['sku']}")], 100, 58)
    sheet.heading(x, y - 5, "06", "Read with section 02")
    sheet.paragraph(x, y - 11, [
        "Upper half cuts an ear screw at 225\u00b0, lower half a",
        "rotor screw at 270\u00b0, both in drive coordinates.",
        "Dashed lines mark the rear wire and screw head reserves.",
        "Bolt the drive to its seat before item 4 fixes it to the palm.",
        "Ear tap depth and output face relief need a sample\u2020",
    ], 2.4)
    return sheet


def _extent(shape, axis):
    """Extreme points of a solid along any axis, from its exact bounding box."""
    axis = np.asarray(axis, float)
    side = X if abs(axis @ X) < .9 else Y
    plane = cq.Plane((0, 0, 0), tuple(side - axis * (side @ axis)), tuple(axis))
    box = plane.toLocalCoords(shape).BoundingBox(tolerance=1e-4)
    return axis * box.zmin, axis * box.zmax


def arm_face_dxf(model, path):
    """Arm mating face at full size in wrist X, Z: outline, cable mouth, insert axes."""
    import ezdxf
    from ezdxf import units

    frame, y = model.parts["palm_frame"].shape, bounds([model.parts["palm_frame"].shape])[0][1]
    # Local +Y of the DXF is dorsal. Seen from the hand, little finger to the right.
    view = View(X, Z, 1, (0, 0), (0, y + .05, 0))
    rings = [r for p in section(frame, view, (-40, -25, 40, 25)) for r in (p.exterior, *p.interiors)]
    outer = max(rings, key=lambda r: r.length)
    inner = min((r for r in rings if r is not outer),
                key=lambda r: abs(r.centroid.x) + abs(r.centroid.y))
    doc = ezdxf.new("R2010", units=units.MM)
    for name, color in (("OUTLINE", 7), ("CABLE_MOUTH", 4), ("INSERT_M3", 1)):
        doc.layers.add(name, color=color)
    space = doc.modelspace()
    for ring, layer in ((outer, "OUTLINE"), (inner, "CABLE_MOUTH")):
        space.add_lwpolyline(np.asarray(ring.coords)[:-1], close=True, dxfattribs={"layer": layer})
    meta = model.parts["palm_arm_1_insert"].meta
    thread = float(re.search(r"M(\d+(?:\.\d+)?)", meta.get("thread") or meta["sku"])[1])
    for c in _pattern(model.parts, "palm_arm", Y):
        space.add_circle((c[0], c[2]), thread / 2, dxfattribs={"layer": "INSERT_M3"})
        space.add_point((c[0], c[2]), dxfattribs={"layer": "INSERT_M3"})
    doc.saveas(path)


def personal_arrangement(model, page, pages):
    return general_arrangement(model, page, pages, "personal")


SHEETS = {"ga": general_arrangement, "wr": wrist, "fg": finger, "tb": thumb_base,
          "gp": personal_arrangement}
# Detail sheets measure these modules. The arrangement draws whatever exists.
NEEDS = {"wr": {"palm", "electronics"}, "fg": {"fingers", "drives", "transmission"},
         "tb": {"palm", "thumb", "drives", "transmission"}}
