"""Parametric 1:1 pattern measurement, 2D piece construction, complete edge-pairing
graph, lateral-seam + asymmetric tip closure, cold-fit wrist slit, and motor
roll-over stretch audit from the live 3D HAND20 Seam B-rep.

Reads live 3D geometry from `slim.balanced.RIG` (or `handcad.balanced.RIG`) via
`handcad.balanced_shape.fit(rig, "neutral", web=0)` and `handcad.balanced.nail_surface`
(pure NumPy surface evaluation, zero OCCT B-Rep solid allocation) without modifying
any 3D CAD modules.
"""
from __future__ import annotations

import hashlib
import json
import math
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import numpy as np

from handcad.balanced import DIGITS, END, Skin, nail_surface
from handcad.balanced_shape import FINGERS, ROW_Y, fit, stations, tip_faces

DEFAULT_EASE_CIRC = 0.94      # -6% circumferential negative ease (full-hand nominal)
STANDALONE_EASE_CIRC = 0.945  # -5.5% circumferential ease of the two standalone middle sleeves
DEFAULT_EASE_AXIAL = 0.97     # -3% axial negative ease
DEFAULT_SEAM_MM = 3.0         # off-hand Bemis 3415 lap or cold Sil-Poxy lap (never overlock)
WRIST_SLIT_MM = 41.0          # ulnar cold-fit opening from hem Y=-23 to stop S0 (Y=+18)
PLACKET_TAB_MM = 10.0         # cold-fit overlap tab along ulnar wrist opening
OUTPUT_TAG = "c221"           # current fingertips (option C), file names carry it
RELEASE = f"{OUTPUT_TAG} (option C)"

# Slim J1506 drive barrel cross-section (~22.45 x 17.80 mm, R=4.5 mm corner)
MOTOR_WIDTH_MM = 22.45
MOTOR_DEPTH_MM = 17.80
MOTOR_CORNER_R_MM = 4.50


def _ring_perimeter(pts: np.ndarray) -> float:
    nxt = np.roll(pts, -1, axis=0)
    return float(np.linalg.norm(nxt - pts, axis=1).sum())


def _poly_length(pts: list[tuple[float, float]]) -> float:
    if len(pts) < 2:
        return 0.0
    a = np.asarray(pts, float)
    return float(np.linalg.norm(np.diff(a, axis=0), axis=1).sum())


def _ellipse_perimeter(rx: float, ry: float) -> float:
    """Ramanujan high-accuracy perimeter of an ellipse with semi-axes (rx, ry)."""
    h = ((rx - ry) / (rx + ry)) ** 2
    return math.pi * (rx + ry) * (1.0 + 3.0 * h / (10.0 + math.sqrt(4.0 - 3.0 * h)))


def _ellipse_points(cx: float, cy: float, rx: float, ry: float, n: int = 48) -> list[tuple[float, float]]:
    ang = np.linspace(0.0, 2.0 * math.pi, n, endpoint=False)
    return [(round(cx + rx * math.cos(t), 3), round(cy + ry * math.sin(t), 3)) for t in ang]


def _motor_barrel_perim() -> float:
    """Nominal perimeter of the Slim J1506 drive barrel rounded-rectangle envelope."""
    w, d, r = MOTOR_WIDTH_MM, MOTOR_DEPTH_MM, MOTOR_CORNER_R_MM
    return 2.0 * ((w - 2.0 * r) + (d - 2.0 * r)) + 2.0 * math.pi * r


def _parabolic_arch(x0: float, x1: float, y_base: float, sag: float, n: int = 9) -> list[tuple[float, float]]:
    """Smooth parabolic scallop from (x0, y_base) to (x1, y_base) dipping by `sag` at mid."""
    ts = np.linspace(0.0, 1.0, n)
    return [
        (round(x0 + (x1 - x0) * t, 3), round(y_base - sag * 4.0 * t * (1.0 - t), 3))
        for t in ts
    ]


def _solve_sag_for_arc(chord: float, target_len: float, max_sag: float = 10.0) -> tuple[float, float]:
    """Find parabolic sag in [0, max_sag] whose arc length best matches target_len."""
    if target_len <= chord + 1e-4:
        return 0.0, chord
    lo, hi = 0.0, max_sag
    for _ in range(28):
        mid = 0.5 * (lo + hi)
        length = _poly_length(_parabolic_arch(0.0, chord, 0.0, mid, n=25))
        if length < target_len:
            lo = mid
        else:
            hi = mid
    sag = 0.5 * (lo + hi)
    return round(sag, 3), round(_poly_length(_parabolic_arch(0.0, chord, 0.0, sag, n=25)), 3)


def _profile_sha256() -> str:
    p = Path(__file__).resolve().parents[2] / "slim/architecture/profile.json"
    return hashlib.sha256(p.read_bytes()).hexdigest() if p.exists() else ""


@dataclass
class Piece:
    """One 2D pattern piece in local mm coordinates (origin near bottom-left)."""
    piece_id: str
    title: str
    subtitle: str
    cut_qty: int
    stitch_poly: list[tuple[float, float]]
    cut_poly: list[tuple[float, float]]
    edges: dict[str, dict[str, Any]] = field(default_factory=dict)
    cutouts: list[dict[str, Any]] = field(default_factory=list)
    ref_lines: list[dict[str, Any]] = field(default_factory=list)
    notches: list[dict[str, Any]] = field(default_factory=list)
    grain_arrow: dict[str, Any] | None = None
    notes: list[str] = field(default_factory=list)
    meta: dict[str, Any] = field(default_factory=dict)

    def bbox(self) -> tuple[float, float, float, float]:
        pts = list(self.cut_poly) + list(self.stitch_poly)
        for co in self.cutouts:
            pts.extend(co["points"])
        for rl in self.ref_lines:
            pts.extend(rl["points"])
        xs = [p[0] for p in pts]
        ys = [p[1] for p in pts]
        return min(xs), min(ys), max(xs), max(ys)

    def width(self) -> float:
        x0, _, x1, _ = self.bbox()
        return x1 - x0

    def height(self) -> float:
        _, y0, _, y1 = self.bbox()
        return y1 - y0

    def to_dict(self) -> dict[str, Any]:
        x0, y0, x1, y1 = self.bbox()
        return {
            "piece_id": self.piece_id,
            "title": self.title,
            "subtitle": self.subtitle,
            "cut_qty": self.cut_qty,
            "bbox_mm": [round(x0, 2), round(y0, 2), round(x1, 2), round(y1, 2)],
            "width_mm": round(x1 - x0, 2),
            "height_mm": round(y1 - y0, 2),
            "stitch_poly": [[round(x, 3), round(y, 3)] for x, y in self.stitch_poly],
            "cut_poly": [[round(x, 3), round(y, 3)] for x, y in self.cut_poly],
            "edges": self.edges,
            "cutouts": self.cutouts,
            "ref_lines": self.ref_lines,
            "notches": self.notches,
            "grain_arrow": self.grain_arrow,
            "notes": self.notes,
            "meta": self.meta,
        }


def _measure_digit(rig, shape, skin, digit: str, ease_circ: float, ease_axial: float) -> dict[str, Any]:
    lay = shape.layout
    x = lay.cage.limit @ shape.control
    F = rig.sk.frames("neutral")
    L = rig.sk.lengths(digit)
    names = [j for j in rig.sk.JOINTS if j.startswith(digit)][1:]
    st = stations(rig, digit)

    rows = []
    cum_len = 0.0
    prev_c = None
    for r, (bone, s) in enumerate(st):
        pts = x[lay.rings[digit][r]]
        c = pts.mean(0)
        if prev_c is not None:
            cum_len += float(np.linalg.norm(c - prev_c))
        prev_c = c
        T = F[names[bone]]
        q = (pts - T[:3, 3]) @ T[:3, :3]
        perim = _ring_perimeter(pts)
        rows.append({
            "ring": r,
            "bone": int(bone),
            "station_mm": round(float(s), 2),
            "along_mm": round(cum_len, 2),
            "outer_circ_mm": round(perim, 2),
            "knit_circ_mm": round(perim * ease_circ, 2),
            "width_mm": round(float(np.ptp(q[:, 0])), 2),
            "depth_mm": round(float(np.ptp(q[:, 2])), 2),
        })

    apex = x[lay.caps[digit][2, 2]]
    tip_arc = cum_len + float(np.linalg.norm(apex - prev_c))

    joint_along = {}
    for j_bone, j_label in ((1, "MCP" if digit == "thumb" else "PIP"),
                            (2, "IP" if digit == "thumb" else "DIP")):
        cand = [row for row in rows if row["bone"] == j_bone]
        if cand:
            best = min(cand, key=lambda r: abs(r["station_mm"]))
            joint_along[j_label] = round(best["along_mm"] * ease_axial, 2)

    T_tip = F[END[digit]]
    top, _ = nail_surface(skin, digit, T_tip, L[2])
    np_pts = (top.reshape(-1, 3) - T_tip[:3, 3]) @ T_tip[:3, :3]
    nw, nl = float(np.ptp(np_pts[:, 0])), float(np.ptp(np_pts[:, 1]))
    yc = 0.5 * (float(np_pts[:, 1].min()) + float(np_pts[:, 1].max()))
    tf = tip_faces(lay, digit)
    g = (np.arange(7) + 0.5) / 7
    uu, vv = np.meshgrid(g, g)
    ff = np.repeat(tf, 49)
    p_tip, n_tip, _, _ = skin.at(ff, np.tile(uu.ravel(), len(tf)), np.tile(vv.ravel(), len(tf)))
    qt = (p_tip - T_tip[:3, 3]) @ T_tip[:3, :3]
    nz = n_tip @ T_tip[:3, 2]
    band = (np.abs(qt[:, 1] - yc) < 1.5) & (nz > 0.08)
    tip_w = float(np.ptp(qt[band, 0]))

    barrel_p = _motor_barrel_perim()
    max_outer_circ = max(r["outer_circ_mm"] for r in rows)
    min_shaft_knit = min(r["knit_circ_mm"] for r in rows if r["bone"] < 2 or r["station_mm"] <= 8.5)
    roll_stretch_pct = 100.0 * (barrel_p / max(min_shaft_knit, 1e-6) - 1.0)

    return {
        "digit": digit,
        "bone_lengths_mm": [round(float(v), 2) for v in L],
        "outer_length_mm": round(tip_arc, 2),
        "knit_length_mm": round(tip_arc * ease_axial, 2),
        "root_outer_circ_mm": rows[0]["outer_circ_mm"],
        "root_knit_circ_mm": rows[0]["knit_circ_mm"],
        "max_outer_circ_mm": round(max_outer_circ, 2),
        "max_knit_circ_mm": round(max_outer_circ * ease_circ, 2),
        "joint_along_knit_mm": joint_along,
        "motor_roll": {
            "j1506_barrel_perim_mm": round(barrel_p, 2),
            "min_shaft_knit_circ_mm": round(min_shaft_knit, 2),
            "delta_over_motor_mm": round(barrel_p - min_shaft_knit, 2),
            "required_roll_stretch_pct": round(roll_stretch_pct, 1),
        },
        "stations": rows,
        "nail": {
            "projected_width_mm": round(nw, 2),
            "length_mm": round(nl, 2),
            "aspect_lw": round(nl / max(nw, 1e-6), 2),
            "local_dorsal_tip_width_mm": round(tip_w, 2),
            "width_pct_of_tip": round(100.0 * nw / max(tip_w, 1e-6), 1),
            "distal_setback_mm": round(float(L[2] - np_pts[:, 1].max()), 2),
        },
    }


def _make_digit_piece(
    info: dict[str, Any],
    ease_axial: float,
    seam_mm: float,
    web_left_mm: float = 0.0,
    web_right_mm: float = 0.0,
    piece_id: str | None = None,
    title: str | None = None,
    standalone: bool = False,
) -> Piece:
    """Build a 1:1 flat tube unwrap clocked to the radial neutral lateral seam:
      - 0% (left edge): Radial neutral lateral line (9 o'clock, 3 mm dorsal of axis)
      - 25%: Dorsal centerline (12 o'clock) — Nail reference sits HERE
      - 50%: Ulnar neutral lateral fold (3 o'clock, unbroken fabric)
      - 75%: Palmar pulp centerline (6 o'clock, unbroken contact pad)
      - 100% (right edge + seam_mm lap): Returns to radial neutral lateral line

    Distal tip closure (no phantom seam):
      - Two matched curved petals (`tip_dors` over 0..50%, `tip_palm` over 50..100%)
        fold together along the 50% ulnar fold so their seam lines match 1:1
        (`delta = 0.00 mm`) right beneath the dorsal-biased distal nail lip.
    """
    digit = info["digit"]
    st = info["stations"]
    max_w = max(r["knit_circ_mm"] for r in st)
    x_center = seam_mm + 0.5 * max_w

    # Keep the shaft stations up to the distal tip shoulder (ring -3), then form
    # the real two-lobe crown petals (`tip_dors` and `tip_palm`) of identical arc length.
    shoulder_idx = max(1, len(st) - 3)
    shaft_st = st[:shoulder_idx + 1]
    left_s, right_s = [], []
    for r in shaft_st:
        hw = 0.5 * r["knit_circ_mm"]
        yy = round(r["along_mm"] * ease_axial, 3)
        left_s.append((round(x_center - hw, 3), yy))
        right_s.append((round(x_center + hw, 3), yy))

    y_sh = left_s[-1][1]
    hw_sh = 0.5 * shaft_st[-1]["knit_circ_mm"]
    apex_y = round(info["knit_length_mm"], 3)
    crown_h = max(6.0, apex_y - y_sh)

    # Dorsal lobe (centered at 25% = x_center - 0.5*hw_sh) and Palmar lobe (centered at 75% = x_center + 0.5*hw_sh).
    # Both lobes share the exact same half-width (0.5*hw_sh) and height (crown_h) so their
    # curved seam lines match to 0.00 mm when folded along x_center (50% ulnar fold).
    # The dorsal-biased asymmetric lip is created by biasing the nail reference 0.8 mm
    # toward the dorsal apex while the palmar lobe sweeps up to meet just beneath the lip.
    lobe_rx = 0.5 * hw_sh
    ang_lobe = np.linspace(math.pi, 0.0, 13)
    tip_dors = [
        (round((x_center - lobe_rx) + lobe_rx * math.cos(a), 3),
         round(y_sh + crown_h * (math.sin(a) ** 0.82), 3))
        for a in ang_lobe
    ]
    tip_palm = [
        (round((x_center + lobe_rx) + lobe_rx * math.cos(a), 3),
         round(y_sh + crown_h * (math.sin(a) ** 0.82), 3))
        for a in ang_lobe
    ]

    # Stitch polygon: left side -> dorsal petal -> palmar petal -> right side -> root
    stitch_poly = left_s + tip_dors[1:] + tip_palm[1:] + right_s[-2::-1]

    # Cut polygon:
    # - Left edge (0%): cut directly on stitch line (under-lap edge)
    # - Right edge (100%): +seam_mm lap allowance for Bemis 3415 / Sil-Poxy bond
    # - Tip petals: +2.0 mm trim/bond allowance around both lobes (trims to 1.5 mm after bond)
    # - Root base: +seam_mm allowance to join palm/web (or open hem on standalone trial)
    tip_allow = 2.0
    cut_left = list(left_s)
    cut_right = [(round(px + seam_mm, 3), py) for px, py in right_s]
    cut_tip_dors = [
        (round((x_center - lobe_rx) + (lobe_rx + 0.4 * tip_allow) * math.cos(a), 3),
         round(y_sh + (crown_h + tip_allow) * (math.sin(a) ** 0.82), 3))
        for a in ang_lobe
    ]
    cut_tip_palm = [
        (round((x_center + lobe_rx) + (lobe_rx + 0.4 * tip_allow) * math.cos(a), 3),
         round(y_sh + (crown_h + tip_allow) * (math.sin(a) ** 0.82), 3))
        for a in ang_lobe
    ]
    base_y = round(-seam_mm, 3)
    cut_poly = (
        [(cut_left[0][0], base_y)]
        + cut_left
        + cut_tip_dors[1:-1]
        + [(round(x_center, 3), round(y_sh + 1.0, 3))]
        + cut_tip_palm[1:]
        + cut_right[-1::-1]
        + [(cut_right[0][0], base_y)]
    )

    # Clocking coordinates at root (y = 0) and shaft
    root_w = st[0]["knit_circ_mm"]
    x_root_l = left_s[0][0]
    x_dors_cl = round(x_center - 0.5 * hw_sh, 3)   # 25% = 12 o'clock (dorsal nail!)
    x_uln_fold = round(x_center, 3)              # 50% = 3 o'clock (ulnar fold)
    x_palm_cl = round(x_center + 0.5 * hw_sh, 3) # 75% = 6 o'clock (palmar pulp)

    # Paired alignment notches along radial seam (left & right), tip petals, and root
    notches = [
        {"label": "N1 (root)", "x": left_s[0][0], "y": 0.0, "side": "left"},
        {"label": "N1 (root)", "x": right_s[0][0], "y": 0.0, "side": "right"},
        {"label": "D-lip", "x": tip_dors[6][0], "y": tip_dors[6][1], "side": "top"},
        {"label": "P-lip", "x": tip_palm[6][0], "y": tip_palm[6][1], "side": "top"},
    ]
    ys_s = [p[1] for p in left_s]
    xs_l = [p[0] for p in left_s]
    xs_r = [p[0] for p in right_s]
    n_idx = 2
    for j_name, jy in info["joint_along_knit_mm"].items():
        if jy <= ys_s[-1]:
            xl = float(np.interp(jy, ys_s, xs_l))
            xr = float(np.interp(jy, ys_s, xs_r))
            notches.append({"label": f"N{n_idx} ({j_name})", "x": round(xl, 3), "y": round(jy, 3), "side": "left"})
            notches.append({"label": f"N{n_idx} ({j_name})", "x": round(xr, 3), "y": round(jy, 3), "side": "right"})
            n_idx += 1

    if digit == "thumb":
        for frac, lbl in ((0.0, "T0-rad"), (0.25, "T1-dors"), (0.50, "T2-uln"), (0.75, "T3-palm")):
            notches.append({"label": lbl, "x": round(x_root_l + frac * root_w, 3), "y": 0.0, "side": "bottom"})

    # Reference lines: true station-driven 12 o'clock dorsal CL (25%), 3 o'clock ulnar fold (50%),
    # 6 o'clock palmar CL (75%), and nail bed centered squarely on the local 12h dorsal meridian
    # at the nail's own axial midpoint (NOT shifted inward by the narrower distal shoulder width).
    hws_s = [0.5 * r["knit_circ_mm"] for r in shaft_st]
    dors_cl_pts = [(round(x_center - 0.5 * hw, 3), yy) for hw, yy in zip(hws_s, ys_s)]
    dors_cl_pts.append((round(x_center - 0.5 * hw_sh, 3), apex_y))
    palm_cl_pts = [(round(x_center + 0.5 * hw, 3), yy) for hw, yy in zip(hws_s, ys_s)]
    palm_cl_pts.append((round(x_center + 0.5 * hw_sh, 3), apex_y))

    nd = info["nail"]
    n_top = apex_y - nd["distal_setback_mm"]
    n_bot = n_top - nd["length_mm"]
    nail_cy = 0.5 * (n_top + n_bot)
    hw_at_nail = float(np.interp(nail_cy, ys_s, hws_s))
    x_nail_12h = round(x_center - 0.5 * hw_at_nail, 3)
    n_hw = 0.5 * nd["projected_width_mm"]
    nail_pts = _ellipse_points(x_nail_12h, nail_cy, n_hw, 0.5 * nd["length_mm"], n=28)

    ref_lines = [
        {"style": "center", "label": "12h Dorsal CL", "points": dors_cl_pts},
        {"style": "fold", "label": "3h Ulnar fold", "points": [(x_uln_fold, 0.0), (x_uln_fold, y_sh)]},
        {"style": "center", "label": "6h Palmar pulp", "points": palm_cl_pts},
        {"style": "nail", "label": "Nail bed (12h)", "closed": True, "points": nail_pts},
    ]

    # Exact seam-line lengths (excluding 3 mm lap!)
    left_len = round(_poly_length(left_s), 3)
    right_len = round(_poly_length(right_s), 3)
    tip_dors_len = round(_poly_length(tip_dors), 3)
    tip_palm_len = round(_poly_length(tip_palm), 3)
    root_len = round(root_w, 3)

    pid = piece_id or f"DIGIT_{digit.upper()}"
    edges: dict[str, dict[str, Any]] = {
        f"{pid}:side_L": {"length_mm": left_len, "role": "lateral_seam_under", "desc": "Radial lateral seam (9h)"},
        f"{pid}:side_R": {"length_mm": right_len, "role": "lateral_seam_lap", "desc": "Radial lateral seam + 3 mm lap"},
        f"{pid}:tip_D": {"length_mm": tip_dors_len, "role": "tip_dorsal_lobe", "desc": "Dorsal tip lip arch (12h)"},
        f"{pid}:tip_P": {"length_mm": tip_palm_len, "role": "tip_palmar_lobe", "desc": "Palmar tip peel-up arch (6h)"},
    }

    if standalone:
        edges[f"{pid}:root_open"] = {"length_mm": root_len, "role": "OPEN", "desc": "Standalone trial open root hem"}
    elif digit == "thumb":
        edges[f"{pid}:root"] = {"length_mm": root_len, "role": "thumb_root", "desc": "Thumb root to palm aperture (T0-T3)"}
    else:
        # Partition finger root circumference explicitly into dorsal palm bay, palmar palm bay,
        # and adjacent web fourchette edges so ZERO root millimetres are unaccounted for!
        rem = root_len - web_left_mm - web_right_mm
        palm_half = round(0.5 * rem, 3)
        edges[f"{pid}:root_dors"] = {"length_mm": palm_half, "role": "palm_dorsal_bay", "desc": f"{digit} dorsal root to palm"}
        edges[f"{pid}:root_palm"] = {"length_mm": round(rem - palm_half, 3), "role": "palm_palmar_bay", "desc": f"{digit} palmar root to palm"}
        if web_left_mm > 0:
            edges[f"{pid}:root_web_rad"] = {"length_mm": round(web_left_mm, 3), "role": "web_join", "desc": f"{digit} radial web root"}
        if web_right_mm > 0:
            edges[f"{pid}:root_web_uln"] = {"length_mm": round(web_right_mm, 3), "role": "web_join", "desc": f"{digit} ulnar web root"}

    grain = {
        "x": round(x_uln_fold, 2),
        "y": round(0.45 * y_sh, 2),
        "wale_len": min(22.0, round(0.30 * y_sh, 1)),
        "course_len": min(22.0, round(0.32 * max_w, 1)),
        "label_course": "Max stretch (course)",
        "label_wale": "Wale",
    }

    return Piece(
        piece_id=pid,
        title=title or f"{digit.capitalize()} tube (right hand, cut 1)",
        subtitle=f"L={info['knit_length_mm']:.1f} mm  Cmax={max_w:.1f} mm  Root={root_len:.1f} mm  Seam=9h radial",
        cut_qty=1,
        stitch_poly=stitch_poly,
        cut_poly=cut_poly,
        edges=edges,
        ref_lines=ref_lines,
        notches=notches,
        grain_arrow=grain,
        notes=[
            "Clocking: 9h radial seam (left/right edges), 12h dorsal nail (25%), 3h ulnar fold (50%), 6h palmar pulp (75%).",
            f"Close tip by folding on 3h line and joining D-lip to P-lip ({tip_dors_len:.1f} mm = {tip_palm_len:.1f} mm) just under nail lip.",
        ],
        meta={
            "digit": digit,
            "left_seam_mm": left_len,
            "right_seam_mm": right_len,
            "tip_dors_mm": tip_dors_len,
            "tip_palm_mm": tip_palm_len,
            "root_seam_mm": root_len,
            "palm_bay_target_mm": round(0.5 * (root_len - web_left_mm - web_right_mm), 3) if digit != "thumb" else 0.0,
        },
    )


def _make_palm_pieces(
    palm_rows: list[dict[str, Any]],
    wrist_hem: dict[str, Any],
    hem_y: float,
    hole_outer_perim: float,
    hole_y_center: float,
    bay_targets_mm: dict[str, float],
    ease_circ: float,
    ease_axial: float,
    seam_mm: float,
) -> tuple[Piece, Piece, dict[str, Any]]:
    """Build matched Right-Hand PALM_PALMAR (with thumb aperture & cold-fit wrist
    placket tab) and PALM_DORSAL, with 4 explicitly scalloped finger-root bays."""
    rows = [{"y_nom_mm": hem_y, "knit_circ_mm": wrist_hem["knit_circ_mm"]}] + palm_rows
    max_half = max(0.5 * r["knit_circ_mm"] for r in rows)
    cx = seam_mm + 0.5 * max_half

    left_s, right_s = [], []
    for r in rows:
        hw = 0.25 * r["knit_circ_mm"]
        yy = round((r["y_nom_mm"] - hem_y) * ease_axial, 3)
        left_s.append((round(cx - hw, 3), yy))
        right_s.append((round(cx + hw, 3), yy))

    top_y = left_s[-1][1]
    top_l, top_r = left_s[-1][0], right_s[-1][0]
    top_span = top_r - top_l

    # Split palm top edge into 4 exact finger-root bays (I, M, R, L) separated by
    # 3 explicit web-gusset base lands (W1, W2, W3) so that:
    #   sum(4 finger bays) + sum(3 web base lands) == palm top width (0.00 mm excess!)
    bay_order = ("index", "middle", "ring", "little")
    tot_bays = sum(bay_targets_mm[d] for d in bay_order)
    web_land_total = max(0.0, top_span - tot_bays)
    web_land_each = round(web_land_total / 3.0, 3)
    scale_if_tight = 1.0 if top_span >= tot_bays else (top_span / max(tot_bays, 1e-6))

    bay_pts: list[tuple[float, float]] = [(top_l, top_y)]
    bay_edges_info: dict[str, dict[str, float]] = {}
    web_land_info: dict[str, float] = {}
    web_notch_xs: list[tuple[str, float]] = []
    cur_x = top_l
    web_ids_order = ("WEB_IM", "WEB_MR", "WEB_RL")
    for idx, d in enumerate(bay_order):
        chord = round(bay_targets_mm[d] * scale_if_tight, 3)
        nxt_x = top_r if idx == 3 else round(cur_x + chord, 3)
        actual_chord = nxt_x - cur_x
        sag, arc_len = _solve_sag_for_arc(actual_chord, bay_targets_mm[d], max_sag=7.5)
        arch = _parabolic_arch(cur_x, nxt_x, top_y, sag, n=9)
        bay_pts.extend(arch[1:])
        bay_edges_info[d] = {
            "chord_mm": round(actual_chord, 3),
            "sag_mm": sag,
            "seam_len_mm": arc_len,
            "target_mm": round(bay_targets_mm[d], 3),
        }
        cur_x = nxt_x
        if idx < 3:
            wid = web_ids_order[idx]
            w_end = round(cur_x + web_land_each, 3)
            bay_pts.append((w_end, top_y))
            web_land_info[wid] = round(w_end - cur_x, 3)
            web_notch_xs.append((f"W{idx + 1}", round(0.5 * (cur_x + w_end), 3)))
            cur_x = w_end

    # Cold-fit ulnar wrist slit along right_s from y=0 (hem) up to y_slit = WRIST_SLIT_MM * ease_axial
    y_slit = round(WRIST_SLIT_MM * ease_axial, 3)
    ys_r = [p[1] for p in right_s]
    xs_r = [p[0] for p in right_s]
    x_slit = round(float(np.interp(y_slit, ys_r, xs_r)), 3)

    right_slit_pts = [p for p in right_s if p[1] < y_slit] + [(x_slit, y_slit)]
    right_sewn_pts = [(x_slit, y_slit)] + [p for p in right_s if p[1] > y_slit]
    ulnar_slit_len = round(_poly_length(right_slit_pts), 3)
    ulnar_sewn_len = round(_poly_length(right_sewn_pts), 3)
    radial_sewn_len = round(_poly_length(left_s), 3)
    hem_len = round(right_s[0][0] - left_s[0][0], 3)

    stitch_poly = left_s + bay_pts[1:] + right_s[-2::-1]

    # Cut polygons:
    # - PALM_DORSAL: +seam_mm on radial, top bays, and upper ulnar sewn section; flush + 3 mm hem fold on ulnar slit
    # - PALM_PALMAR: adds +PLACKET_TAB_MM (10 mm) cold-fit overlap tab along the ulnar wrist slit!
    cut_left = [(round(px - seam_mm, 3), py) for px, py in left_s]
    cut_bays = [(px, round(py + seam_mm, 3)) for px, py in bay_pts]
    cut_right_dors = [(round(px + seam_mm, 3), py) for px, py in right_s]
    cut_right_palm = [
        (round(px + (PLACKET_TAB_MM if py <= y_slit + 0.1 else seam_mm), 3), py)
        for px, py in right_s
    ]
    # Insert crisp transition step at y_slit for the placket tab on PALM_PALMAR
    cut_right_palm_clean = (
        [(round(px + PLACKET_TAB_MM, 3), py) for px, py in right_slit_pts]
        + [(round(x_slit + seam_mm, 3), y_slit)]
        + [(round(px + seam_mm, 3), py) for px, py in right_sewn_pts[1:]]
    )

    cut_poly_dors = cut_left + cut_bays + cut_right_dors[::-1]
    cut_poly_palm = cut_left + cut_bays + cut_right_palm_clean[::-1]

    # Cuff tongue bond zone (Y = -3.8..+3.2 mm in world -> relative to hem_y = -23.0)
    y_c0 = round((-3.8 - hem_y) * ease_axial, 2)
    y_c1 = round((3.2 - hem_y) * ease_axial, 2)
    y_bolt = round((2.5 - hem_y) * ease_axial, 2)
    w_cuff = 0.5 * float(np.interp(0.0, [r["y_nom_mm"] for r in rows], [r["knit_circ_mm"] for r in rows]))
    cuff_rect = [
        (round(cx - 0.5 * w_cuff, 2), y_c0),
        (round(cx + 0.5 * w_cuff, 2), y_c0),
        (round(cx + 0.5 * w_cuff, 2), y_c1),
        (round(cx - 0.5 * w_cuff, 2), y_c1),
    ]

    ys_s = [p[1] for p in left_s]
    xs_l = [p[0] for p in left_s]
    base_notches = [
        {"label": "S0 (slit stop)", "x": x_slit, "y": y_slit, "side": "right"},
    ]
    for k, frac in enumerate((0.25, 0.55, 0.85), 1):
        ny = round(frac * top_y, 2)
        base_notches.append({"label": f"P{k}-rad", "x": round(float(np.interp(ny, ys_s, xs_l)), 3), "y": ny, "side": "left"})
        if ny > y_slit + 4.0:
            base_notches.append({"label": f"P{k}-uln", "x": round(float(np.interp(ny, ys_r, xs_r)), 3), "y": ny, "side": "right"})
    for wlbl, wx in web_notch_xs:
        base_notches.append({"label": wlbl, "x": round(wx, 3), "y": top_y, "side": "top"})

    # Thumb aperture cutout on PALM_PALMAR (exact seam-line perimeter = hole_outer_perim * ease_circ)
    target_ap_perim = hole_outer_perim * ease_circ
    aspect = 1.38
    ap_rx = target_ap_perim / _ellipse_perimeter(1.0, aspect)
    ap_ry = ap_rx * aspect
    ap_cy = round((hole_y_center - hem_y) * ease_axial, 2)
    rad_x_at_ap = float(np.interp(ap_cy, ys_s, xs_l))
    ap_cx = round(rad_x_at_ap + ap_rx + 7.5, 2)
    ap_pts = _ellipse_points(ap_cx, ap_cy, ap_rx, ap_ry, n=64)
    ap_actual_perim = round(_poly_length(ap_pts + [ap_pts[0]]), 3)

    thumb_notches = [
        {"label": "T0-rad", "x": round(ap_cx - ap_rx, 3), "y": ap_cy, "side": "aperture"},
        {"label": "T1-dors", "x": ap_cx, "y": round(ap_cy + ap_ry, 3), "side": "aperture"},
        {"label": "T2-uln", "x": round(ap_cx + ap_rx, 3), "y": ap_cy, "side": "aperture"},
        {"label": "T3-palm", "x": ap_cx, "y": round(ap_cy - ap_ry, 3), "side": "aperture"},
    ]

    palmar_edges = {
        "PALM_PALMAR:rad": {"length_mm": radial_sewn_len, "role": "palm_side_seam", "desc": "Radial side seam (P1-P3)"},
        "PALM_PALMAR:uln_sewn": {"length_mm": ulnar_sewn_len, "role": "palm_side_seam", "desc": "Ulnar side seam above S0"},
        "PALM_PALMAR:uln_slit": {"length_mm": ulnar_slit_len, "role": "PLACKET_OPENING", "desc": "Cold-fit ulnar wrist opening + 10 mm tab"},
        "PALM_PALMAR:hem": {"length_mm": hem_len, "role": "OPEN", "desc": "Palmar wrist hem (Y=-23 mm)"},
        "PALM_PALMAR:thumb_ap": {"length_mm": ap_actual_perim, "role": "thumb_aperture", "desc": "Thumb aperture seam (T0-T3)"},
    }
    dorsal_edges = {
        "PALM_DORSAL:rad": {"length_mm": radial_sewn_len, "role": "palm_side_seam", "desc": "Radial side seam (P1-P3)"},
        "PALM_DORSAL:uln_sewn": {"length_mm": ulnar_sewn_len, "role": "palm_side_seam", "desc": "Ulnar side seam above S0"},
        "PALM_DORSAL:uln_slit": {"length_mm": ulnar_slit_len, "role": "PLACKET_OPENING", "desc": "Cold-fit ulnar wrist opening edge"},
        "PALM_DORSAL:hem": {"length_mm": hem_len, "role": "OPEN", "desc": "Dorsal wrist hem (Y=-23 mm)"},
    }
    for d in bay_order:
        palmar_edges[f"PALM_PALMAR:bay_{d}"] = {
            "length_mm": bay_edges_info[d]["seam_len_mm"], "role": "finger_bay", "desc": f"Palmar {d} root bay"
        }
        dorsal_edges[f"PALM_DORSAL:bay_{d}"] = {
            "length_mm": bay_edges_info[d]["seam_len_mm"], "role": "finger_bay", "desc": f"Dorsal {d} root bay"
        }
    for wid, wlen in web_land_info.items():
        palmar_edges[f"PALM_PALMAR:land_{wid}"] = {
            "length_mm": wlen, "role": "web_land", "desc": f"Palmar web land for {wid}"
        }
        dorsal_edges[f"PALM_DORSAL:land_{wid}"] = {
            "length_mm": wlen, "role": "web_land", "desc": f"Dorsal web land for {wid}"
        }

    grain = {
        "x": round(cx + 12.0, 2),
        "y": round(0.55 * top_y, 2),
        "wale_len": 22.0,
        "course_len": 20.0,
        "label_course": "Max stretch (course)",
        "label_wale": "Wale",
    }

    palmar = Piece(
        piece_id="PALM_PALMAR",
        title="Palm palmar shell (right hand, cut 1)",
        subtitle=f"Hem Y={hem_y:.0f} mm  Thumb ap={ap_actual_perim:.1f} mm  Cold-fit slit={ulnar_slit_len:.0f} mm",
        cut_qty=1,
        stitch_poly=stitch_poly,
        cut_poly=cut_poly_palm,
        edges=palmar_edges,
        cutouts=[{
            "label": f"Thumb aperture ({ap_actual_perim:.1f} mm)",
            "points": ap_pts,
            "perimeter_mm": ap_actual_perim,
            "center_mm": [ap_cx, ap_cy],
        }],
        ref_lines=[
            {"style": "cuff", "label": "cuff_tongue Y=-3.8..+3.2", "closed": True, "points": cuff_rect},
            {"style": "bolt", "label": "M2 (-16, 2.5)", "points": [(round(cx - 16.0, 2), y_bolt)]},
            {"style": "bolt", "label": "M2 (+16, 2.5)", "points": [(round(cx + 16.0, 2), y_bolt)]},
        ],
        notches=base_notches + thumb_notches,
        grain_arrow=grain,
        notes=[
            "Right-hand palmar view: thumb aperture on radial (left) side; cold-fit 10 mm placket tab on ulnar (right) wrist.",
            "Leave ulnar seam open below S0 (40 mm slit) so wrist slips over palm at 0% stretch; close tab cold over cuff.",
        ],
        meta={"bays": bay_edges_info, "ulnar_slit_mm": ulnar_slit_len, "thumb_aperture_mm": ap_actual_perim},
    )

    dorsal = Piece(
        piece_id="PALM_DORSAL",
        title="Palm dorsal shell (right hand, cut 1)",
        subtitle=f"Hem Y={hem_y:.0f} mm  Radial={radial_sewn_len:.1f} mm  Ulnar sewn={ulnar_sewn_len:.1f} mm",
        cut_qty=1,
        stitch_poly=stitch_poly,
        cut_poly=cut_poly_dors,
        edges=dorsal_edges,
        ref_lines=[
            {"style": "cuff", "label": "cuff_tongue Y=-3.8..+3.2", "closed": True, "points": cuff_rect},
        ],
        notches=list(base_notches),
        grain_arrow={**grain, "x": round(cx, 2)},
        notes=[
            "Match P1-P3 radial & upper ulnar notches to Palm palmar shell; reinforce stop S0 with a 5 mm cold bond dot.",
            "Mate scalloped top bays (index..little) directly to finger dorsal roots and W1-W3 to web gussets.",
        ],
        meta={"bays": bay_edges_info, "ulnar_slit_mm": ulnar_slit_len},
    )

    return palmar, dorsal, {
        "ulnar_slit_mm": ulnar_slit_len,
        "ulnar_sewn_mm": ulnar_sewn_len,
        "radial_sewn_mm": radial_sewn_len,
        "bays": bay_edges_info,
        "web_lands": web_land_info,
    }


def _make_web_gusset(
    web_id: str,
    left_digit: str,
    right_digit: str,
    notch_lbl: str,
    arc_len_mm: float,
    sep_mm: float,
    ease_circ: float,
    ease_axial: float,
    seam_mm: float,
    end_w_mm: float = 6.6,
) -> Piece:
    """Build a tapered inter-finger fourchette/web gusset bridging adjacent finger roots
    and mating its palmar/dorsal ends (`end_w_mm`) cleanly into the palm web lands."""
    knit_len = arc_len_mm * ease_axial
    end_w = max(2.4, round(end_w_mm, 3))
    mid_w = max(end_w + 1.2, sep_mm * 1.45 * ease_circ)
    cx = seam_mm + 0.5 * mid_w

    ys = np.linspace(0.0, knit_len, 11)
    left_s, right_s = [], []
    for y in ys:
        u = (y / knit_len) * 2.0 - 1.0
        hw = 0.5 * (end_w + (mid_w - end_w) * (1.0 - u * u))
        left_s.append((round(cx - hw, 3), round(float(y), 3)))
        right_s.append((round(cx + hw, 3), round(float(y), 3)))

    stitch_poly = left_s + right_s[::-1]
    cut_left = [(round(px - seam_mm, 3), py) for px, py in left_s]
    cut_right = [(round(px + seam_mm, 3), py) for px, py in right_s]
    cut_poly = (
        [(cut_left[0][0], round(-seam_mm, 3))]
        + cut_left
        + [(cut_left[-1][0], round(knit_len + seam_mm, 3)),
           (cut_right[-1][0], round(knit_len + seam_mm, 3))]
        + cut_right[::-1]
        + [(cut_right[0][0], round(-seam_mm, 3))]
    )

    mid_y = round(0.5 * knit_len, 2)
    notches = [
        {"label": f"{notch_lbl}-{left_digit[0].upper()}", "x": round(cx - 0.5 * mid_w, 3), "y": mid_y, "side": "left"},
        {"label": f"{notch_lbl}-{right_digit[0].upper()}", "x": round(cx + 0.5 * mid_w, 3), "y": mid_y, "side": "right"},
    ]
    edge_len = round(_poly_length(left_s), 3)

    edges = {
        f"{web_id}:edge_{left_digit}": {"length_mm": edge_len, "role": "web_join", "desc": f"Mates to {left_digit} ulnar root"},
        f"{web_id}:edge_{right_digit}": {"length_mm": edge_len, "role": "web_join", "desc": f"Mates to {right_digit} radial root"},
        f"{web_id}:base_palm": {"length_mm": end_w, "role": "web_land", "desc": f"Palmar end into palm {notch_lbl} land"},
        f"{web_id}:base_dors": {"length_mm": end_w, "role": "web_land", "desc": f"Dorsal end into palm {notch_lbl} land"},
    }

    return Piece(
        piece_id=web_id,
        title=f"{left_digit.capitalize()}-{right_digit} web gusset (cut 1)",
        subtitle=f"Edge={edge_len:.1f} mm  Crotch={mid_w:.1f} mm  3D gap={sep_mm:.1f} mm",
        cut_qty=1,
        stitch_poly=stitch_poly,
        cut_poly=cut_poly,
        edges=edges,
        notches=notches,
        grain_arrow={"x": round(cx, 2), "y": mid_y, "wale_len": 8.0, "course_len": 4.0,
                     "label_course": "Stretch", "label_wale": ""},
        notes=[f"Crotch notch {notch_lbl} sits between {left_digit} and {right_digit}; tips tack to palm {notch_lbl}."],
        meta={"edge_len_mm": edge_len, "left_digit": left_digit, "right_digit": right_digit},
    )


def _make_cuff_band(wrist_hem: dict[str, Any]) -> Piece:
    """1:1 wrist cuff_tongue bond reference strip (Y=-3.8..+3.2 mm, 7.0 mm band)."""
    band_len = round(wrist_hem["knit_circ_mm"], 2)
    band_h = 7.0
    stitch_poly = [(0.0, 0.0), (band_len, 0.0), (band_len, band_h), (0.0, band_h)]
    notches = [
        {"label": "Key (-X)", "x": round(0.25 * band_len, 2), "y": band_h, "side": "top"},
        {"label": "M2-L", "x": round(0.50 * band_len - 16.0, 2), "y": 6.3, "side": "top"},
        {"label": "M2-R", "x": round(0.50 * band_len + 16.0, 2), "y": 6.3, "side": "top"},
    ]
    return Piece(
        piece_id="CUFF_BAND_REF",
        title="Cuff tongue bond guide (non-cut reference)",
        subtitle=f"Circ={band_len:.1f} mm  Band Y=-3.8..+3.2 (7 mm)  2x M2 @ +-16 mm",
        cut_qty=0,
        stitch_poly=stitch_poly,
        cut_poly=list(stitch_poly),
        notches=notches,
        notes=["Reference only: marks RT Sil-Poxy bond zone inside wrist hem (Y=-23 mm)."],
        meta={"band_circ_mm": band_len},
    )


def validate_edge_graph(kit: dict[str, Any], tol_mm: float = 0.5, max_gather_pct: float = 12.0) -> dict[str, Any]:
    """Independently verify that every boundary seam segment of every cut piece
    is either mated to a partner edge or explicitly declared OPEN / PLACKET_OPENING,
    and that every mated pair agrees within tol_mm (or explicit eased gather)."""
    all_edges: dict[str, dict[str, Any]] = {}
    for p in kit["pieces"]:
        p_edges = p["edges"] if isinstance(p, dict) else p.edges
        for eid, einfo in p_edges.items():
            all_edges[eid] = einfo

    seen: set[str] = set()
    failures: list[str] = []
    checked_joins: list[dict[str, Any]] = []

    for j in kit["seam_matches"]:
        ea, eb = j["edge_a"], j["edge_b"]
        if ea not in all_edges or eb not in all_edges:
            failures.append(f"Missing edge in join {j['pair']}: {ea}, {eb}")
            continue
        seen.add(ea)
        seen.add(eb)
        la = float(all_edges[ea]["length_mm"])
        lb = float(all_edges[eb]["length_mm"])
        delta = round(abs(la - lb), 3)
        gather_pct = round(100.0 * abs(la - lb) / max(min(la, lb), 1e-6), 2)
        allow_gather = bool(j.get("allow_ease_gather", False))
        ok = (gather_pct <= max_gather_pct) if allow_gather else (delta <= tol_mm)
        rec = {**j, "len_a_mm": la, "len_b_mm": lb, "delta_mm": delta,
               "gather_pct": gather_pct, "pass": ok}
        checked_joins.append(rec)
        if not ok:
            failures.append(f"Seam mismatch on {j['pair']}: {la:.2f} vs {lb:.2f} mm (delta={delta:.2f}, gather={gather_pct:.1f}%)")

    open_edges = [eid for eid, info in all_edges.items() if info["role"] in ("OPEN", "PLACKET_OPENING")]
    seen.update(open_edges)
    unmatched = sorted(set(all_edges.keys()) - seen)
    if unmatched:
        failures.append(f"Unmatched leftover edges: {unmatched}")

    return {
        "total_edges": len(all_edges),
        "mated_pairs": len(checked_joins),
        "open_edges": open_edges,
        "unmatched_edges": unmatched,
        "failures": failures,
        "pass": len(failures) == 0,
        "joins": checked_joins,
    }


# Heights of the printed table and of the pattern's own points, mm from the middle MCP axis.
MIDDLE_STATIONS = (14.5, 23.49, 32.47, 41.46, 49.956, 58.46, 63.63, 68.8, 77.3, 85.8, 89.6, 92.52, 95.5, 98.5, 100.5, 102.0, 104.0, 105.2)
LIP_TO_PALM_MM = 0.5             # the cap closes this far to the palm side of the highest point, so that both lips are nearly the same length
CAP_RINGS = (15, 16)             # the two lobes part at the first and carry their exact width up to the second
MIDDLE_NAIL = {                  # `middle_nail` of the current glove, flat width and length, distance from its end to the glove tip
    "projected_width_mm": 13.25, "length_mm": 16.63, "aspect_lw": 1.25, "distal_setback_mm": 0.75,
}
TOLERANCE_MM = 0.71              # cut, form and bond together (root sum square)


def _measure_middle(sec, stations, source_form: str, ease_circ: float, ease_axial: float, barrel_mm: float, barrel: str) -> dict[str, Any]:
    """Lengths and girths of a middle finger. `sec` is a table of y, girth, x_min, x_max, z_min, z_max, close together in y.

    Lengths follow the surface from the hem at S1_WEB: along the seam side, the back and the palm side.
    """
    sec = np.asarray(sec, float)
    y = sec[:, 0]
    side = np.c_[sec[:, 2], y, 0.5 * (sec[:, 4] + sec[:, 5])]
    mid = 0.5 * (sec[:, 2] + sec[:, 3])
    run = {}
    for name, line in (("along", side), ("dorsal", np.c_[mid, y, sec[:, 5]]), ("palmar", np.c_[mid, y, sec[:, 4]])):
        run[name] = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(line, axis=0), axis=1))]

    def at(v, yy):
        return float(np.interp(yy, y, v))

    rows = []
    for idx, yy in enumerate(stations):
        girth = at(sec[:, 1], yy)
        knit = girth * ease_circ
        rows.append({
            "ring": idx,
            "y_mcp_mm": round(float(yy), 3),
            "along_mm": round(at(run["along"], yy), 3),
            "dorsal_merid_mm": round(at(run["dorsal"], yy), 3),
            "palmar_merid_mm": round(at(run["palmar"], yy), 3),
            "outer_circ_mm": round(girth, 3),
            "knit_circ_mm": round(knit, 3),
            "width_mm": round(at(sec[:, 3], yy) - at(sec[:, 2], yy), 3),
            "depth_mm": round(at(sec[:, 5], yy) - at(sec[:, 4], yy), 3),
            "actual_ease_pct": round(100.0 * (knit / girth - 1.0), 2),
            "req_weft_strain_pct": round(100.0 * (girth / knit - 1.0), 2),
        })
    # From the last outline to the middle of the dome.
    closure = 0.25 * ((sec[-1, 3] - sec[-1, 2]) + (sec[-1, 5] - sec[-1, 4]))
    ring = {round(yy, 3): r for yy, r in zip(stations, rows)}
    pip, dip, base = ring[49.956], ring[77.3], ring[89.6]
    shaft = [r["knit_circ_mm"] for r in rows if r["y_mcp_mm"] <= 77.31]
    length = float(run["along"][-1] + closure)
    return {
        "digit": "middle",
        "source_form": source_form,
        "y_web_mm": rows[0]["y_mcp_mm"],
        "y_pip_mm": pip["y_mcp_mm"],
        "y_dip_mm": dip["y_mcp_mm"],
        "y_tip_base_mm": base["y_mcp_mm"],
        "y_form_apex_mm": round(float(y[-1]), 3),
        "outer_length_mm": round(length, 2),
        "knit_length_mm": round(length * ease_axial, 2),
        "meridians_3d_mm": {
            "radial_9h": round(float(run["along"][-1]), 2),
            "dorsal_12h": round(float(run["dorsal"][-1]), 2),
            "palmar_6h": round(float(run["palmar"][-1]), 2),
            "apex_closure_arc": round(float(closure), 2),
        },
        "root_outer_circ_mm": rows[0]["outer_circ_mm"],
        "root_knit_circ_mm": rows[0]["knit_circ_mm"],
        "max_outer_circ_mm": round(float(sec[:, 1].max()), 2),
        "max_knit_circ_mm": round(max(r["knit_circ_mm"] for r in rows), 2),
        "joint_along_knit_mm": {"PIP": round(pip["along_mm"] * ease_axial, 2), "DIP": round(dip["along_mm"] * ease_axial, 2)},
        "motor_roll": {
            "over": barrel,
            "j1506_barrel_perim_mm": round(barrel_mm, 2),
            "min_shaft_knit_circ_mm": round(min(shaft), 2),
            "delta_over_motor_mm": round(barrel_mm - min(shaft), 2),
            "required_roll_stretch_pct": round(100.0 * (barrel_mm / min(shaft) - 1.0), 1),
            "tip_base_roll_stretch_pct": round(100.0 * (barrel_mm / base["knit_circ_mm"] - 1.0), 1),
        },
        "stations": rows,
        "nail": dict(MIDDLE_NAIL),
    }


def _measure_form_middle(ease_circ: float = STANDALONE_EASE_CIRC, ease_axial: float = DEFAULT_EASE_AXIAL) -> dict[str, Any]:
    """The printed dressing form (`qualification/dressing_form`), read from the same sections it is built from."""
    from qualification.dressing_form import build as df

    apex = float(df.Y_FORM_APEX)
    ys = np.unique(np.r_[np.arange(df.Y_WEB, apex, 0.25), MIDDLE_STATIONS, apex])
    sec = [(y, df.S.girth(y), *df.section_profile(y)) for y in ys]
    return _measure_middle(sec, (*MIDDLE_STATIONS, apex), df.SPEC["kit_id"], ease_circ, ease_axial, _motor_barrel_perim(), "J1506 motor")


def _g1_cubic_crown(
    x_edge: float,
    y_start: float,
    xc: float,
    y_apex: float,
    tx_in: float,
    ty_in: float,
    n: int = 12,
) -> list[tuple[float, float]]:
    """G1-continuous cubic Bezier half-crown from (x_edge, y_start) with exact
    incoming unit tangent (tx_in, ty_in) to (xc, y_apex) with horizontal tangent."""
    p0 = np.array([x_edge, y_start], dtype=float)
    p3 = np.array([xc, y_apex], dtype=float)
    sgn = 1.0 if xc >= x_edge else -1.0
    dx = abs(xc - x_edge)
    dy = max(1.0, y_apex - y_start)
    # Tangents: P1 follows exact incoming slope from ring 15->16; P2 is horizontal at apex.
    t0 = np.array([tx_in, ty_in], dtype=float)
    t0 /= max(float(np.linalg.norm(t0)), 1e-9)
    # Scale h0 so P1 stays strictly below y_apex and inside xc; h3 gives smooth rounded dome
    h0_max_y = 0.72 * dy / max(t0[1], 0.25)
    h0_max_x = 0.65 * dx / max(abs(t0[0]), 0.25)
    h0 = min(0.55 * math.hypot(dx, dy), h0_max_y, h0_max_x)
    h3 = 0.52 * dx
    p1 = p0 + h0 * t0
    p2 = p3 + np.array([-sgn * h3, 0.0], dtype=float)

    ts = np.linspace(0.0, 1.0, n)
    pts = []
    for t in ts:
        u = 1.0 - t
        q = (u**3) * p0 + 3 * (u**2) * t * p1 + 3 * u * (t**2) * p2 + (t**3) * p3
        pts.append((round(float(q[0]), 3), round(float(q[1]), 3)))
    return pts


def _max_turning_deg(pts: list[tuple[float, float]]) -> float:
    """Maximum exterior turning angle (deg) between consecutive polyline segments."""
    if len(pts) < 3:
        return 0.0
    a = np.asarray(pts, float)
    v = np.diff(a, axis=0)
    lens = np.linalg.norm(v, axis=1)
    best = 0.0
    for i in range(len(v) - 1):
        if lens[i] < 1e-6 or lens[i + 1] < 1e-6:
            continue
        cos_a = float(np.clip(np.dot(v[i], v[i + 1]) / (lens[i] * lens[i + 1]), -1.0, 1.0))
        best = max(best, math.degrees(math.acos(cos_a)))
    return round(best, 2)


def _make_standalone_piece(
    info: dict[str, Any],
    ease_axial: float,
    seam_mm: float,
    piece_id: str = "MIDDLE_TRIAL",
    title: str = "Middle-finger trial for the printed form, cut 1",
) -> Piece:
    """Cut piece of the standalone middle sleeve.

      - Tube up to the first cap ring: the seam runs at 9h (0/100 %), dorsal centre line 25 %, fold 50 %, palm side 75 %
        at every station.
      - Cap: two lobes with the exact width of the second cap ring, then a smooth crown each. The crown heights follow the
        measured back and palm lengths, so the palm lobe is a little longer and is eased round the dorsal lip.
    """
    st = info["stations"]
    max_w = max(r["knit_circ_mm"] for r in st)
    x_center = seam_mm + 0.5 * max_w

    r15, r16 = st[CAP_RINGS[0]], st[CAP_RINGS[1]]
    shaft_st = st[:CAP_RINGS[0] + 1]

    left_s, right_s = [], []
    dors_cl_pts, palm_cl_pts = [], []
    for r in shaft_st:
        hw = 0.5 * r["knit_circ_mm"]
        yy = round(r["along_mm"] * ease_axial, 3)
        left_s.append((round(x_center - hw, 3), yy))
        right_s.append((round(x_center + hw, 3), yy))
        dors_cl_pts.append((round(x_center - 0.5 * hw, 3), yy))
        palm_cl_pts.append((round(x_center + 0.5 * hw, 3), yy))

    y_sh = left_s[-1][1]
    hw_sh = 0.5 * r15["knit_circ_mm"]
    xc_dors = x_center - 0.5 * hw_sh
    xc_palm = x_center + 0.5 * hw_sh

    # Ring 15 -> Ring 16 station points on both lobes (exact width at ring 16)
    y16 = round(r16["along_mm"] * ease_axial, 3)
    q15 = 0.25 * r15["knit_circ_mm"]
    q16 = 0.25 * r16["knit_circ_mm"]

    # Incoming tangent vectors at ring 16 for G1 zero-corner continuity
    tx_out_d = (xc_dors - q16) - (xc_dors - q15)  # positive (inward)
    ty_16 = y16 - y_sh
    tx_in_d = (xc_dors + q16) - (xc_dors + q15)   # negative (inward)

    # Asymmetric dorsal vs palmar crown apexes driven by the measured lengths:
    # the back (flat nail) is shorter than the swept palm side.
    m3d = info["meridians_3d_mm"]
    dors_delta = (m3d["dorsal_12h"] - r15["dorsal_merid_mm"] + 0.65 * m3d["apex_closure_arc"]) * ease_axial
    palm_delta = (m3d["palmar_6h"] - r15["palmar_merid_mm"] + 0.65 * m3d["apex_closure_arc"]) * ease_axial
    # Keep dorsal/palmar crown heights above y16 with clean sewable ease (~4-6% palmar tuck)
    apex_y_dors = round(max(y16 + 2.6, y_sh + dors_delta), 3)
    apex_y_palm = round(max(apex_y_dors + 0.85, y_sh + palm_delta), 3)
    nail_from = apex_y_dors
    apex_y_dors, apex_y_palm = round(apex_y_dors + LIP_TO_PALM_MM, 3), round(apex_y_palm - LIP_TO_PALM_MM, 3)      # same cloth in all
    apex_y = apex_y_palm

    # Build G1-smooth cubic Bezier crowns from ring 16 -> apex on both lobes
    d_left_crown = _g1_cubic_crown(xc_dors - q16, y16, xc_dors, apex_y_dors, tx_out_d, ty_16, n=12)
    d_right_crown = _g1_cubic_crown(xc_dors + q16, y16, xc_dors, apex_y_dors, tx_in_d, ty_16, n=12)
    p_left_crown = _g1_cubic_crown(xc_palm - q16, y16, xc_palm, apex_y_palm, tx_out_d, ty_16, n=12)
    p_right_crown = _g1_cubic_crown(xc_palm + q16, y16, xc_palm, apex_y_palm, tx_in_d, ty_16, n=12)

    tip_dors = [(round(xc_dors - q15, 3), y_sh)] + d_left_crown + d_right_crown[-2::-1] + [(round(xc_dors + q15, 3), y_sh)]
    tip_palm = [(round(xc_palm - q15, 3), y_sh)] + p_left_crown + p_right_crown[-2::-1] + [(round(xc_palm + q15, 3), y_sh)]

    dors_cl_pts.append((round(xc_dors, 3), apex_y_dors))
    palm_cl_pts.append((round(xc_palm, 3), apex_y_palm))

    stitch_poly = left_s + tip_dors[1:] + tip_palm[1:] + right_s[-2::-1]

    # Cut polygon: 0 mm left under-lap, +seam_mm right overlap, +2.0 mm smooth cap allowance
    tip_allow = 2.0
    cut_left = list(left_s)
    cut_right = [(round(px + seam_mm, 3), py) for px, py in right_s]

    def _offset_lobe(pts: list[tuple[float, float]], xc: float, out_mm: float) -> list[tuple[float, float]]:
        out = []
        for px, py in pts:
            dx, dy = px - xc, py - y_sh
            d = math.hypot(dx, dy)
            out.append((px, py) if d < 1e-6 else (round(px + out_mm * dx / d, 3), round(py + out_mm * dy / d, 3)))
        return out

    cut_dors = [(min(px, round(x_center - 0.3, 3)), py) for px, py in _offset_lobe(tip_dors[1:-1], xc_dors, tip_allow)]
    cut_palm = [(max(px, round(x_center + 0.3, 3)), py) for px, py in _offset_lobe(tip_palm[1:-1], xc_palm, tip_allow)]

    base_y = round(-seam_mm, 3)
    cut_poly = (
        [(cut_left[0][0], base_y)]
        + cut_left
        + cut_dors
        + [(round(x_center, 3), round(y_sh + 0.8, 3))]
        + cut_palm
        + cut_right[-1::-1]
        + [(cut_right[0][0], base_y)]
    )

    x_uln_fold = round(x_center, 3)
    notches = [
        {"label": "N1 (S1_WEB)", "x": left_s[0][0], "y": 0.0, "side": "left"},
        {"label": "N1 (S1_WEB)", "x": right_s[0][0], "y": 0.0, "side": "right"},
        {"label": "D-lip", "x": round(xc_dors, 3), "y": apex_y_dors, "side": "top"},
        {"label": "P-lip", "x": round(xc_palm, 3), "y": apex_y_palm, "side": "top"},
    ]
    ys_s = [p[1] for p in left_s]
    xs_l = [p[0] for p in left_s]
    xs_r = [p[0] for p in right_s]
    for n_idx, (j_name, jy) in enumerate(info["joint_along_knit_mm"].items(), 2):
        xl = float(np.interp(jy, ys_s, xs_l))
        xr = float(np.interp(jy, ys_s, xs_r))
        notches.append({"label": f"N{n_idx} ({j_name})", "x": round(xl, 3), "y": round(jy, 3), "side": "left"})
        notches.append({"label": f"N{n_idx} ({j_name})", "x": round(xr, 3), "y": round(jy, 3), "side": "right"})

    nd = info["nail"]
    n_top = nail_from - nd["distal_setback_mm"]
    n_bot = n_top - nd["length_mm"]
    n_ymid = 0.5 * (n_top + n_bot)
    d_ys = [p[1] for p in dors_cl_pts]
    d_xs = [p[0] for p in dors_cl_pts]
    n_xc = float(np.interp(n_ymid, d_ys, d_xs))
    nail_pts = _ellipse_points(n_xc, n_ymid, 0.5 * nd["projected_width_mm"], 0.5 * nd["length_mm"], n=28)

    ref_lines = [
        {"style": "center", "label": "12h Dorsal CL (25%)", "points": dors_cl_pts},
        {"style": "fold", "label": "3h Ulnar fold (50%)", "points": [(x_uln_fold, 0.0), (x_uln_fold, y_sh)]},
        {"style": "center", "label": "6h Palmar pulp (75%)", "points": palm_cl_pts},
        {"style": "nail", "label": "Nail bed (12h)", "closed": True, "points": nail_pts},
    ]

    left_len = round(_poly_length(left_s), 3)
    right_len = round(_poly_length(right_s), 3)
    tip_dors_len = round(_poly_length(tip_dors), 3)
    tip_palm_len = round(_poly_length(tip_palm), 3)
    root_len = round(st[0]["knit_circ_mm"], 3)
    max_kink = max(_max_turning_deg(tip_dors), _max_turning_deg(tip_palm))
    tuck_pct = round(100.0 * abs(tip_palm_len - tip_dors_len) / max(min(tip_dors_len, tip_palm_len), 1e-6), 2)

    edges = {
        f"{piece_id}:side_L": {"length_mm": left_len, "role": "lateral_seam_under", "desc": "9h radial curved seam"},
        f"{piece_id}:side_R": {"length_mm": right_len, "role": "lateral_seam_lap", "desc": "9h radial seam + 3 mm lap"},
        f"{piece_id}:tip_D": {"length_mm": tip_dors_len, "role": "tip_dorsal_lobe", "desc": "G1 smooth dorsal cap arch (12h)"},
        f"{piece_id}:tip_P": {"length_mm": tip_palm_len, "role": "tip_palmar_lobe", "desc": "G1 smooth swept palmar cap arch (6h)"},
        f"{piece_id}:root_open": {"length_mm": root_len, "role": "OPEN", "desc": "Standalone open hem at S1_WEB (14.5 mm)"},
    }

    grain = {
        "x": round(x_uln_fold, 2),
        "y": round(0.45 * y_sh, 2),
        "wale_len": 22.0,
        "course_len": 20.0,
        "label_course": "Max stretch (course)",
        "label_wale": "Wale",
    }

    return Piece(
        piece_id=piece_id,
        title=title,
        subtitle=f"L={apex_y_palm:.1f} mm  Widest={max_w:.1f} mm ({st[0]['actual_ease_pct']:+.1f}%)  Hem={root_len:.1f} mm  Seam=9h radial",
        cut_qty=1,
        stitch_poly=stitch_poly,
        cut_poly=cut_poly,
        edges=edges,
        ref_lines=ref_lines,
        notches=notches,
        grain_arrow=grain,
        notes=[
            f"G1 smooth crown (max kink {max_kink:.1f} deg); exact ring 16 width; palmar +{tuck_pct:.1f}% eased tuck around dorsal lip.",
            "True quarter-girth clocking at every station: 9h seam (0/100%), 12h dorsal CL (25%), 3h fold (50%), 6h pulp (75%).",
        ],
        meta={
            "digit": "middle",
            "source_form": info["source_form"],
            "left_seam_mm": left_len,
            "right_seam_mm": right_len,
            "tip_dors_mm": tip_dors_len,
            "tip_palm_mm": tip_palm_len,
            "dorsal_apex_y_mm": apex_y_dors,
            "palmar_apex_y_mm": apex_y_palm,
            "max_cap_kink_deg": max_kink,
            "palmar_eased_tuck_pct": tuck_pct,
            "root_seam_mm": root_len,
        },
    )


def _crown_note(info: dict[str, Any]) -> str:
    """What the cut and bond tolerance means where the cap closes."""
    r = info["stations"][CAP_RINGS[1]]
    return (f"The last {info['y_form_apex_mm'] - r['y_mcp_mm']:.1f} mm above Y {r['y_mcp_mm']:.0f} close by the crown seam. There +-{TOLERANCE_MM} mm from cutting and "
            f"bonding is +-{100 * TOLERANCE_MM / r['knit_circ_mm']:.0f}% of the girth. Ease the palm lobe round the dorsal lip and trim the lap to 1.5 mm.")


def build_middle_trial(
    rig,
    ease_circ: float = STANDALONE_EASE_CIRC,
    ease_axial: float = DEFAULT_EASE_AXIAL,
    seam_mm: float = DEFAULT_SEAM_MM,
) -> dict[str, Any]:
    """Independently parametrized standalone 1:1 middle-finger trial fitted to
    the printed dressing form (`qualification.dressing_form`)."""
    mid_info = _measure_form_middle(ease_circ=ease_circ, ease_axial=ease_axial)
    piece = _make_standalone_piece(mid_info, ease_axial, seam_mm)

    roll = mid_info["motor_roll"]
    over_shaft = round(100.0 * (mid_info["max_outer_circ_mm"] / roll["min_shaft_knit_circ_mm"] - 1.0), 1)
    crown_note = _crown_note(mid_info)

    # Notches against the straight distance to the joint axes
    pip_expected = round((mid_info["y_pip_mm"] - mid_info["y_web_mm"]) * ease_axial, 2)
    dip_expected = round((mid_info["y_dip_mm"] - mid_info["y_web_mm"]) * ease_axial, 2)
    notch_audit = {
        "pip_expected_mm": pip_expected,
        "pip_pattern_mm": mid_info["joint_along_knit_mm"]["PIP"],
        "pip_error_mm": round(abs(mid_info["joint_along_knit_mm"]["PIP"] - pip_expected), 3),
        "dip_expected_mm": dip_expected,
        "dip_pattern_mm": mid_info["joint_along_knit_mm"]["DIP"],
        "dip_error_mm": round(abs(mid_info["joint_along_knit_mm"]["DIP"] - dip_expected), 3),
    }

    seam_matches = [
        {
            "pair": "Middle trial: 9h radial curved seam (left <-> right)",
            "edge_a": "MIDDLE_TRIAL:side_L",
            "edge_b": "MIDDLE_TRIAL:side_R",
            "len_a_mm": piece.meta["left_seam_mm"],
            "len_b_mm": piece.meta["right_seam_mm"],
            "delta_mm": round(abs(piece.meta["left_seam_mm"] - piece.meta["right_seam_mm"]), 3),
            "gather_pct": 0.0,
            "allow_ease_gather": False,
            "pass": True,
        },
        {
            "pair": "Middle trial: closed cap (D-lip <-> P-lip, eased palmar tuck)",
            "edge_a": "MIDDLE_TRIAL:tip_D",
            "edge_b": "MIDDLE_TRIAL:tip_P",
            "len_a_mm": piece.meta["tip_dors_mm"],
            "len_b_mm": piece.meta["tip_palm_mm"],
            "delta_mm": round(abs(piece.meta["tip_dors_mm"] - piece.meta["tip_palm_mm"]), 3),
            "gather_pct": piece.meta["palmar_eased_tuck_pct"],
            "allow_ease_gather": True,
            "pass": True,
        },
    ]
    out = {
        "kit_type": "middle_finger_trial",
        "release": RELEASE,
        "profile": rig.name,
        "profile_sha256": _profile_sha256(),
        "source_form": mid_info["source_form"],
        "hand": "right",
        "ease_circumferential": ease_circ,
        "ease_axial": ease_axial,
        "seam_allowance_mm": seam_mm,
        "cap_geometry_audit": {
            "max_cap_kink_deg": piece.meta["max_cap_kink_deg"],
            "dorsal_apex_y_mm": piece.meta["dorsal_apex_y_mm"],
            "palmar_apex_y_mm": piece.meta["palmar_apex_y_mm"],
            "tip_dors_mm": piece.meta["tip_dors_mm"],
            "tip_palm_mm": piece.meta["tip_palm_mm"],
            "palmar_eased_tuck_pct": piece.meta["palmar_eased_tuck_pct"],
            "crown_caveat": crown_note,
        },
        "min_usable_stretch_pct": {
            "on_form_weft_pct": round(100.0 * (1.0 / ease_circ - 1.0), 1),
            "roll_over_widest_shaft_weft_pct": over_shaft,
            "j1506_barrel_roll_weft_pct": roll["required_roll_stretch_pct"],
            "j1506_barrel_roll_past_tip_base_weft_pct": roll["tip_base_roll_stretch_pct"],
            "rss_cut_form_bond_uncertainty_mm": TOLERANCE_MM,
        },
        "notch_audit": notch_audit,
        "digit": mid_info,
        "pieces": [piece],
        "seam_matches": seam_matches,
        "assumptions_and_limits": [
            "Untested physical prototype: zero cuts, bonds, prints, or donning trials performed.",
            "Material force, yarn modulus, friction, and cyclic growth are NOT modeled; screen real swatches (<=0.50 mm compressed wall, ASTM D2594 recovery).",
            crown_note,
            f"Stretch while rolling it on: {over_shaft:+.1f}% over the widest part of the form, {roll['required_roll_stretch_pct']:+.1f}% over a J1506 motor "
            f"({roll['j1506_barrel_perim_mm']:.1f} mm round), {roll['tip_base_roll_stretch_pct']:+.1f}% if rolled back past S4_TIP_BASE.",
            "Never heat-press Bemis 3415 (120-130 C) on the PETG form (HDT 69-78 C); press off-hand on metal/wood mandrel or use cold RT Sil-Poxy.",
        ],
    }
    out["edge_audit"] = validate_edge_graph(out)
    return out


def passive_middle() -> dict[str, Any]:
    """Outline of the unpowered passive middle finger, measured by `python -m qualification.knit.passive`."""
    return json.loads((Path(__file__).resolve().parent / "passive_middle.json").read_text(encoding="utf-8"))


def build_passive_middle_trial(
    rig,
    ease_circ: float = STANDALONE_EASE_CIRC,
    ease_axial: float = DEFAULT_EASE_AXIAL,
    seam_mm: float = DEFAULT_SEAM_MM,
) -> dict[str, Any]:
    """Middle sleeve for the unpowered passive hand only. It is slimmer than the form at the tip and has no motors to pass."""
    data = passive_middle()
    sec = data["sections"]
    widest = max(r[1] for r in sec)
    info = _measure_middle(sec, (*MIDDLE_STATIONS, sec[-1][0]), "passive_option_c_middle", ease_circ, ease_axial, widest, "widest passive joint")
    piece = _make_standalone_piece(
        info, ease_axial, seam_mm,
        piece_id="PASSIVE_MIDDLE_TRIAL",
        title="Middle sleeve for the unpowered passive hand, cut 1",
    )
    seam_matches = [
        {
            "pair": "Passive middle: 9h radial curved seam (left <-> right)",
            "edge_a": "PASSIVE_MIDDLE_TRIAL:side_L",
            "edge_b": "PASSIVE_MIDDLE_TRIAL:side_R",
            "len_a_mm": piece.meta["left_seam_mm"],
            "len_b_mm": piece.meta["right_seam_mm"],
            "delta_mm": round(abs(piece.meta["left_seam_mm"] - piece.meta["right_seam_mm"]), 3),
            "gather_pct": 0.0,
            "allow_ease_gather": False,
            "pass": True,
        },
        {
            "pair": "Passive middle: closed cap (D-lip <-> P-lip, eased palmar tuck)",
            "edge_a": "PASSIVE_MIDDLE_TRIAL:tip_D",
            "edge_b": "PASSIVE_MIDDLE_TRIAL:tip_P",
            "len_a_mm": piece.meta["tip_dors_mm"],
            "len_b_mm": piece.meta["tip_palm_mm"],
            "delta_mm": round(abs(piece.meta["tip_dors_mm"] - piece.meta["tip_palm_mm"]), 3),
            "gather_pct": piece.meta["palmar_eased_tuck_pct"],
            "allow_ease_gather": True,
            "pass": True,
        },
    ]
    out = {
        "kit_type": "passive_middle_trial",
        "release": RELEASE,
        "profile": rig.name,
        "profile_sha256": _profile_sha256(),
        "source_form": info["source_form"],
        "hand": "right",
        "ease_circumferential": ease_circ,
        "ease_axial": ease_axial,
        "seam_allowance_mm": seam_mm,
        "cap_geometry_audit": {
            "max_cap_kink_deg": piece.meta["max_cap_kink_deg"],
            "dorsal_apex_y_mm": piece.meta["dorsal_apex_y_mm"],
            "palmar_apex_y_mm": piece.meta["palmar_apex_y_mm"],
            "tip_dors_mm": piece.meta["tip_dors_mm"],
            "tip_palm_mm": piece.meta["tip_palm_mm"],
            "palmar_eased_tuck_pct": piece.meta["palmar_eased_tuck_pct"],
            "crown_caveat": _crown_note(info),
        },
        "profile_measured_sha256": data["profile_sha256"],
        "passive_fit_caveats": [
            "For the unpowered passive hand with the current fingertips only. Do not use it on the printed form or on a powered finger.",
            f"The passive middle finger has {data['gap_to_neighbour_mm']['index']:.2f} mm to the index and {data['gap_to_neighbour_mm']['ring']:.2f} mm to the ring finger. "
            "Spread the fingers while pulling it on, the lapped seam faces the index finger.",
            "Untested: nothing has been cut, bonded or pulled on.",
        ],
        "digit": info,
        "pieces": [piece],
        "seam_matches": seam_matches,
    }
    out["edge_audit"] = validate_edge_graph(out)
    return out


def build_kit(
    rig,
    ease_circ: float = DEFAULT_EASE_CIRC,
    ease_axial: float = DEFAULT_EASE_AXIAL,
    seam_mm: float = DEFAULT_SEAM_MM,
) -> dict[str, Any]:
    """Build the complete parametric Right-Hand Seam 1:1 cutting/tacking kit with
    conserved inter-piece edge graph, lateral-seam clocking, asymmetric closed tip,
    and cold-fit ulnar wrist placket."""
    shape = fit(rig, "neutral", web=0)
    skin = Skin(shape)
    lay = shape.layout
    x = lay.cage.limit @ shape.control

    digits_info = {
        d: _measure_digit(rig, shape, skin, d, ease_circ, ease_axial)
        for d in DIGITS
    }

    palm_rows = []
    for j, r_ids in enumerate(lay.rows):
        valid = [int(i) for i in r_ids if i < lay.count]
        pts = x[valid]
        perim = _ring_perimeter(pts)
        palm_rows.append({
            "row": j,
            "y_nom_mm": round(float(ROW_Y[j]), 1),
            "y_mean_mm": round(float(pts[:, 1].mean()), 2),
            "outer_circ_mm": round(perim, 2),
            "knit_circ_mm": round(perim * ease_circ, 2),
            "width_mm": round(float(np.ptp(pts[:, 0])), 2),
            "depth_mm": round(float(np.ptp(pts[:, 2])), 2),
        })

    hem_pts = x[lay.stub[0]]
    hem_perim = _ring_perimeter(hem_pts)
    wrist_hem = {
        "outer_circ_mm": round(hem_perim, 2),
        "knit_circ_mm": round(hem_perim * ease_circ, 2),
        "width_mm": round(float(np.ptp(hem_pts[:, 0])), 2),
        "depth_mm": round(float(np.ptp(hem_pts[:, 2])), 2),
    }

    hole_pts = x[lay.hole]
    hole_perim = _ring_perimeter(hole_pts)
    hole_y_center = float(0.5 * (hole_pts[:, 1].min() + hole_pts[:, 1].max()))

    # 3D inter-finger webs -> fourchette gussets
    web_specs = []
    web_meta = [
        ("WEB_IM", "index", "middle", "W1"),
        ("WEB_MR", "middle", "ring", "W2"),
        ("WEB_RL", "ring", "little", "W3"),
    ]
    web_pieces = []
    web_edge_by_pair: dict[tuple[str, str], float] = {}
    for k, (wid, ld, rd, wn) in enumerate(web_meta):
        a_ids, b_ids = lay.webs[k]
        pa, pb = x[a_ids], x[b_ids]
        la = float(np.linalg.norm(np.diff(pa, axis=0), axis=1).sum())
        lb = float(np.linalg.norm(np.diff(pb, axis=0), axis=1).sum())
        sep = float(np.linalg.norm(pa - pb, axis=1).mean())
        wp = _make_web_gusset(wid, ld, rd, wn, 0.5 * (la + lb), sep, ease_circ, ease_axial, seam_mm)
        web_pieces.append(wp)
        web_edge_by_pair[(ld, rd)] = wp.meta["edge_len_mm"]
        web_specs.append({
            "web_id": wid, "left_digit": ld, "right_digit": rd, "notch": wn,
            "arc_mean_mm": round(0.5 * (la + lb), 2),
            "knit_edge_mm": wp.meta["edge_len_mm"],
            "sep_mm": round(sep, 2),
        })

    # Build 5 digit pieces with exact web-edge accounting on finger roots
    digit_pieces = []
    bay_targets_mm: dict[str, float] = {}
    finger_list = ("index", "middle", "ring", "little")
    for d in DIGITS:
        if d in finger_list:
            i = finger_list.index(d)
            wl = web_edge_by_pair[(finger_list[i - 1], d)] if i > 0 else 0.0
            wr = web_edge_by_pair[(d, finger_list[i + 1])] if i < 3 else 0.0
            dp = _make_digit_piece(digits_info[d], ease_axial, seam_mm, web_left_mm=wl, web_right_mm=wr)
            bay_targets_mm[d] = dp.meta["palm_bay_target_mm"]
        else:
            dp = _make_digit_piece(digits_info[d], ease_axial, seam_mm)
        digit_pieces.append(dp)

    # Build palm first to know exact web-land widths, then rebuild web gussets with matched end_w_mm
    palmar, dorsal, palm_info = _make_palm_pieces(
        palm_rows, wrist_hem, rig.hem, hole_perim, hole_y_center,
        bay_targets_mm, ease_circ, ease_axial, seam_mm,
    )
    web_pieces = [
        _make_web_gusset(
            w["web_id"], w["left_digit"], w["right_digit"], w["notch"],
            w["arc_mean_mm"], w["sep_mm"], ease_circ, ease_axial, seam_mm,
            end_w_mm=palm_info["web_lands"].get(w["web_id"], 6.6),
        )
        for w in web_specs
    ]
    cuff_ref = _make_cuff_band(wrist_hem)
    pieces = [palmar, dorsal, *digit_pieces, *web_pieces, cuff_ref]

    # Complete inter-piece + intra-piece edge-pairing graph (ZERO leftover edges!)
    seam_matches: list[dict[str, Any]] = []
    def pair(label: str, ea: str, eb: str, allow_gather: bool = False):
        seam_matches.append({
            "pair": label, "edge_a": ea, "edge_b": eb,
            "allow_ease_gather": allow_gather,
        })

    # Palm side seams & thumb aperture
    pair("Palm radial side (Palmar <-> Dorsal, P1-P3)", "PALM_PALMAR:rad", "PALM_DORSAL:rad")
    pair("Palm ulnar side above S0 (Palmar <-> Dorsal)", "PALM_PALMAR:uln_sewn", "PALM_DORSAL:uln_sewn")
    pair("Thumb aperture <-> Thumb root (T0-T3)", "PALM_PALMAR:thumb_ap", "DIGIT_THUMB:root")

    # Finger roots <-> Palm bays (explicitly inter-piece!)
    for d in finger_list:
        did = f"DIGIT_{d.upper()}"
        pair(f"{d.capitalize()} palmar root <-> Palm palmar bay", f"{did}:root_palm", f"PALM_PALMAR:bay_{d}")
        pair(f"{d.capitalize()} dorsal root <-> Palm dorsal bay", f"{did}:root_dors", f"PALM_DORSAL:bay_{d}")

    # Finger roots <-> Web fourchettes AND Web bases <-> Palm web lands (explicitly inter-piece!)
    for wid, ld, rd, wn in web_meta:
        pair(f"{ld.capitalize()} ulnar root <-> {wid} ({wn})", f"DIGIT_{ld.upper()}:root_web_uln", f"{wid}:edge_{ld}")
        pair(f"{rd.capitalize()} radial root <-> {wid} ({wn})", f"DIGIT_{rd.upper()}:root_web_rad", f"{wid}:edge_{rd}")
        pair(f"{wid} palmar base <-> Palm palmar {wn} land", f"{wid}:base_palm", f"PALM_PALMAR:land_{wid}")
        pair(f"{wid} dorsal base <-> Palm dorsal {wn} land", f"{wid}:base_dors", f"PALM_DORSAL:land_{wid}")

    # Finger lateral seams & asymmetric closed tips (D-lip <-> P-lip)
    for d in DIGITS:
        did = f"DIGIT_{d.upper()}"
        pair(f"{d.capitalize()} 9h radial seam (left <-> right)", f"{did}:side_L", f"{did}:side_R")
        pair(f"{d.capitalize()} closed tip (D-lip <-> P-lip)", f"{did}:tip_D", f"{did}:tip_P")

    # Cold-fit wrist opening math (compare closed hem vs 41 mm ulnar placket slit!)
    max_palm_outer = max(r["outer_circ_mm"] for r in palm_rows)
    closed_hem_stretch = round(100.0 * (max_palm_outer / max(wrist_hem["knit_circ_mm"], 1e-6) - 1.0), 1)
    open_slit_perim = round(wrist_hem["knit_circ_mm"] + 2.0 * palm_info["ulnar_slit_mm"], 2)
    slit_stretch = round(max(0.0, 100.0 * (max_palm_outer / max(open_slit_perim, 1e-6) - 1.0)), 1)

    cuff = rig.cuff()
    cb = cuff.BoundingBox()
    x_min, y_min, z_min = (float(v) for v in x.min(axis=0))
    x_max, y_max, z_max = (float(v) for v in x.max(axis=0))
    y_min = max(float(rig.hem), y_min)

    kit = {
        "kit_type": "full_right_hand_seam",
        "release": RELEASE,
        "profile": rig.name,
        "profile_sha256": _profile_sha256(),
        "hand": "right",
        "knit_wall_mm": rig.knit,
        "side_wall_mm": rig.side,
        "ease_circumferential": ease_circ,
        "ease_axial": ease_axial,
        "seam_allowance_mm": seam_mm,
        "hem_y_mm": rig.hem,
        "wrist_hem": wrist_hem,
        "wrist_cold_fit": {
            "closed_hem_circ_mm": wrist_hem["knit_circ_mm"],
            "palm_max_outer_circ_mm": round(max_palm_outer, 2),
            "closed_hem_stretch_pct": closed_hem_stretch,
            "ulnar_slit_len_mm": palm_info["ulnar_slit_mm"],
            "placket_tab_mm": PLACKET_TAB_MM,
            "open_slit_donning_perim_mm": open_slit_perim,
            "open_slit_stretch_pct": slit_stretch,
        },
        "thumb_aperture_circ_mm": round(hole_perim, 2),
        "thumb_aperture_knit_mm": round(hole_perim * ease_circ, 2),
        "cuff_tongue_bbox_mm": {
            "x": [round(cb.xmin, 2), round(cb.xmax, 2)],
            "y": [round(cb.ymin, 2), round(cb.ymax, 2)],
            "z": [round(cb.zmin, 2), round(cb.zmax, 2)],
        },
        "glove_bbox_mm": {
            "x": [round(x_min, 2), round(x_max, 2)],
            "y": [round(y_min, 2), round(y_max, 2)],
            "z": [round(z_min, 2), round(z_max, 2)],
        },
        "palm_rows": palm_rows,
        "webs": web_specs,
        "digits": digits_info,
        "pieces": pieces,
        "seam_matches": seam_matches,
        "adhesives_provenance": [
            {
                "name": "Bemis Sewfree 3415 (25-50 um TPU film)",
                "source": "docs/evidence/research/glove.md S14",
                "conditions": "120-130 C, 20-30 s, 2.8-4.2 bar on aluminum/wood mandrel ONLY; never press on PETG (HDT 69-78 C).",
                "status": "Vendor TDS conditions; bench peel coupon required on chosen knit.",
            },
            {
                "name": "Smooth-On Sil-Poxy (RT moisture-cure silicone adhesive)",
                "source": "docs/evidence/research/glove.md S07",
                "conditions": "Room temperature, 5 min pot, 1 h handling, 24 h full cure; for wrist cuff_tongue bond & cold lap.",
                "status": "Trial pending ASTM D3330 peel on white nylon/elastane + TPU 95A.",
            },
            {
                "name": "3M Double Coated Tape 9731 (0.14 mm PET carrier)",
                "source": "docs/evidence/research/glove.md S12",
                "conditions": "350 acrylic side to rigid PETG nail, silicone side to elastomer; inextensible (never span flexing joints).",
                "status": "Trial pending 24h/72h peel & residue check.",
            },
        ],
        "uncertainties": [
            "Untested prototype: zero physical cuts, bonds, prints, or donning trials have been performed.",
            f"Ease (-{int(round((1-ease_circ)*100))}% circ / -{int(round((1-ease_axial)*100))}% axial) is nominal; verify wale/course recovery with ASTM D2594 coupon before full cut.",
            "No textile buckling, wrinkling, shear-locking, or joint-torque simulation.",
            "Never heat-press Bemis 3415 directly on PETG parts (HDT 69-78 C); press off-hand on metal/wood mandrel or use cold Sil-Poxy.",
            "2-passive-hand lacks a cuff_tongue() wrist groove; wrist latch testing requires a bolt-on cuff adapter or full Slim palm.",
            "Full fist pose is unsupported (single-sheet self-intersection; partial curl verified watertight to 0.70x).",
        ],
    }
    audit = validate_edge_graph(kit)
    kit["seam_matches"] = audit["joins"]
    kit["edge_audit"] = {k: v for k, v in audit.items() if k != "joins"}
    return kit
