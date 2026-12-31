"""Generate 1:1 first-sample knit/sewing pattern dimensions and SVG templates
directly from the fitted A Seam (balanced) B-rep surface. Run from hands/hand20:

python gloves/balanced/patterns.py [--out DIR] [--package slim|handcad]
"""
from __future__ import annotations

import argparse
import importlib
import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path.cwd()))
from handcad.balanced import DIGITS, END, Skin, _nail, drape  # noqa: E402
from handcad.balanced_shape import FINGERS, ROW_Y, stations, tip_faces  # noqa: E402

EASE_CIRC = 0.94        # -6% circumferential negative ease (working tautness; verify ASTM D2594)
EASE_AXIAL = 0.97       # -3% axial negative ease
SEAM_LAP_MM = 3.0       # Bemis Sewfree 3415 (25-50 um) off-hand heat-bond lap on neutral side line


def _ring_perimeter(pts: np.ndarray) -> float:
    nxt = np.roll(pts, -1, axis=0)
    return float(np.linalg.norm(nxt - pts, axis=1).sum())


def measure_pattern(rig) -> dict:
    shape, glove = drape(rig, "neutral")
    skin = Skin(shape)
    lay = shape.layout
    x = lay.cage.limit @ shape.control
    F = rig.sk.frames("neutral")

    digits_out = {}
    for digit in DIGITS:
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
            w, dp = float(np.ptp(q[:, 0])), float(np.ptp(q[:, 2]))
            rows.append({
                "ring": r, "bone": bone, "station_mm": round(float(s), 2),
                "along_mm": round(cum_len, 2),
                "outer_circ_mm": round(perim, 2),
                "knit_circ_mm": round(perim * EASE_CIRC, 2),
                "width_mm": round(w, 2), "depth_mm": round(dp, 2),
            })
        # Add tip apex arc length
        apex = x[lay.caps[digit][2, 2]]
        tip_arc = cum_len + float(np.linalg.norm(apex - prev_c))
        # Nail measurements
        T_tip = F[END[digit]]
        nail = _nail(skin, digit, T_tip, L[2])
        nv, _ = nail.tessellate(0.08, 0.2)
        np_pts = (np.array([v.toTuple() for v in nv]) - T_tip[:3, 3]) @ T_tip[:3, :3]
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
        digits_out[digit] = {
            "bone_lengths_mm": [round(float(v), 2) for v in L],
            "outer_length_mm": round(tip_arc, 2),
            "knit_length_mm": round(tip_arc * EASE_AXIAL, 2),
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

    palm_rows = []
    for j, r_ids in enumerate(lay.rows):
        valid = [int(i) for i in r_ids if i < lay.count]
        pts = x[valid]
        perim = _ring_perimeter(pts)
        palm_rows.append({
            "row": j, "y_nom_mm": round(float(ROW_Y[j]), 1),
            "y_mean_mm": round(float(pts[:, 1].mean()), 2),
            "outer_circ_mm": round(perim, 2),
            "knit_circ_mm": round(perim * EASE_CIRC, 2),
            "width_mm": round(float(np.ptp(pts[:, 0])), 2),
            "depth_mm": round(float(np.ptp(pts[:, 2])), 2),
        })

    # Wrist cuff hem row
    hem_pts = x[lay.stub[0]]
    hem_perim = _ring_perimeter(hem_pts)
    hole_pts = x[lay.hole]
    hole_perim = _ring_perimeter(hole_pts)

    cuff = rig.cuff()
    cb = cuff.BoundingBox()
    gb = glove.BoundingBox()

    return {
        "profile": rig.name,
        "knit_wall_mm": rig.knit,
        "side_wall_mm": rig.side,
        "ease_circumferential": EASE_CIRC,
        "ease_axial": EASE_AXIAL,
        "seam_lap_mm": SEAM_LAP_MM,
        "hem_y_mm": rig.hem,
        "wrist_hem": {
            "outer_circ_mm": round(hem_perim, 2),
            "knit_circ_mm": round(hem_perim * EASE_CIRC, 2),
            "width_mm": round(float(np.ptp(hem_pts[:, 0])), 2),
            "depth_mm": round(float(np.ptp(hem_pts[:, 2])), 2),
        },
        "cuff_tongue_bbox_mm": {
            "x": [round(cb.xmin, 2), round(cb.xmax, 2)],
            "y": [round(cb.ymin, 2), round(cb.ymax, 2)],
            "z": [round(cb.zmin, 2), round(cb.zmax, 2)],
        },
        "glove_bbox_mm": {
            "x": [round(gb.xmin, 2), round(gb.xmax, 2)],
            "y": [round(gb.ymin, 2), round(gb.ymax, 2)],
            "z": [round(gb.zmin, 2), round(gb.zmax, 2)],
        },
        "thumb_aperture_circ_mm": round(hole_perim, 2),
        "palm_rows": palm_rows,
        "digits": digits_out,
    }


def write_svg(data: dict, out_path: Path) -> None:
    """Write a 1:1 millimetre SVG cutting/knitting template for first-sample fabrication."""
    W, H = 440.0, 260.0
    lines = [
        f'<svg xmlns="http://www.w3.org/2000/svg" width="{W}mm" height="{H}mm" viewBox="0 0 {W} {H}">',
        '<style>'
        'text{font-family:Helvetica,Arial,sans-serif;fill:#111}'
        '.cut{fill:#f7f7f5;stroke:#111;stroke-width:0.35}'
        '.seam{fill:none;stroke:#0066cc;stroke-width:0.25;stroke-dasharray:2,1.5}'
        '.ref{fill:none;stroke:#cc3300;stroke-width:0.25;stroke-dasharray:1,1}'
        '</style>',
        '<text x="10" y="12" font-size="5" font-weight="bold">'
        f'HAND20 A Seam ({data["profile"]}) — 1:1 First-Sample Flat Pattern (mm)</text>',
        '<text x="10" y="18" font-size="3.2">'
        f'Ease: {int(round((1-EASE_CIRC)*100))}% circ / {int(round((1-EASE_AXIAL)*100))}% axial. '
        f'Dashed blue: {SEAM_LAP_MM:.1f} mm Bemis 3415 off-hand bond lap (neutral side line; never overlock). '
        'Dashed red: cuff_tongue Y=-3.8..+3.2 bond zone.</text>',
        # 50 mm scale bar
        '<line x1="10" y1="24" x2="60" y2="24" stroke="#111" stroke-width="0.6"/>'
        '<text x="62" y="25.2" font-size="3">50 mm scale bar</text>',
    ]

    # 1. Five finger tube unwraps (side-seam flat templates)
    x0 = 12.0
    y_base = 132.0
    for digit in DIGITS:
        info = data["digits"][digit]
        st = info["stations"]
        max_w = max(r["knit_circ_mm"] for r in st)
        cx = x0 + max_w / 2 + SEAM_LAP_MM
        left_pts, right_pts = [], []
        for r in st:
            hw = 0.5 * r["knit_circ_mm"]
            yy = y_base - r["along_mm"] * EASE_AXIAL
            left_pts.append((cx - hw, yy))
            right_pts.append((cx + hw, yy))
        apex_y = y_base - info["knit_length_mm"]
        poly = left_pts + [(cx, apex_y)] + right_pts[::-1]
        pts_str = " ".join(f"{px:.2f},{py:.2f}" for px, py in poly)
        lines.append(f'<polygon class="cut" points="{pts_str}"/>')
        # Bond lap allowance on right edge
        lap = [(px + SEAM_LAP_MM, py) for px, py in right_pts]
        lap_str = " ".join(f"{px:.2f},{py:.2f}" for px, py in lap)
        lines.append(f'<polyline class="seam" points="{lap_str}"/>')
        lines.append(f'<text x="{cx:.1f}" y="{y_base + 5:.1f}" font-size="3.4" text-anchor="middle">'
                     f'{digit.upper()}</text>')
        lines.append(f'<text x="{cx:.1f}" y="{y_base + 9.5:.1f}" font-size="2.6" text-anchor="middle">'
                     f'L={info["knit_length_mm"]:.1f}  Cmax={max_w:.1f}</text>')
        x0 += max_w + 14.0

    # 2. Palm half-shell panel (dorsal / palmar half-circumference)
    px0 = 14.0
    py_hem = 242.0
    p_rows = [{"y_nom_mm": data["hem_y_mm"], "knit_circ_mm": data["wrist_hem"]["knit_circ_mm"]}] + data["palm_rows"]
    max_pw = max(r["knit_circ_mm"] * 0.5 for r in p_rows)
    pcx = px0 + max_pw / 2 + 4.0
    pl, pr = [], []
    y_min = data["hem_y_mm"]
    for r in p_rows:
        hw = 0.25 * r["knit_circ_mm"]
        yy = py_hem - (r["y_nom_mm"] - y_min) * EASE_AXIAL
        pl.append((pcx - hw, yy))
        pr.append((pcx + hw, yy))
    p_poly = pl + pr[::-1]
    lines.append(f'<polygon class="cut" points="{" ".join(f"{a:.2f},{b:.2f}" for a, b in p_poly)}"/>')
    # Cuff tongue bond zone (Y = -3.8..+3.2)
    y_c0 = py_hem - (-3.8 - y_min) * EASE_AXIAL
    y_c1 = py_hem - (3.2 - y_min) * EASE_AXIAL
    lines.append(f'<rect class="ref" x="{pcx - max_pw/2:.2f}" y="{y_c1:.2f}" '
                 f'width="{max_pw:.2f}" height="{y_c0 - y_c1:.2f}"/>')
    lines.append(f'<text x="{pcx:.1f}" y="{py_hem + 6:.1f}" font-size="3.4" text-anchor="middle">'
                 f'PALM HALF-PANEL (x2: dorsal + palmar, hem Y={y_min:.0f} mm)</text>')

    # 3. Nail templates (1:1 squoval outlines)
    nx0 = pcx + max_pw / 2 + 24.0
    ny = 195.0
    lines.append(f'<text x="{nx0:.1f}" y="{ny - 22:.1f}" font-size="3.5" font-weight="bold">'
                 'NAIL PLATES (1:1 projected chord, 0.24 mm crown)</text>')
    for digit in DIGITS:
        nd = data["digits"][digit]["nail"]
        nw, nl = nd["projected_width_mm"], nd["length_mm"]
        lines.append(f'<rect class="cut" x="{nx0:.2f}" y="{ny - nl/2:.2f}" width="{nw:.2f}" '
                     f'height="{nl:.2f}" rx="{nw*0.32:.2f}" ry="{nl*0.32:.2f}"/>')
        lines.append(f'<text x="{nx0 + nw/2:.1f}" y="{ny + nl/2 + 5:.1f}" font-size="2.7" text-anchor="middle">'
                     f'{digit}: {nw:.1f}x{nl:.1f}</text>')
        lines.append(f'<text x="{nx0 + nw/2:.1f}" y="{ny + nl/2 + 8.5:.1f}" font-size="2.4" text-anchor="middle">'
                     f'({nd["width_pct_of_tip"]:.0f}%, -{nd["distal_setback_mm"]:.2f})</text>')
        nx0 += nw + 12.0

    lines.append('</svg>')
    out_path.write_text("\n".join(lines) + "\n")


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--package", default="slim", choices=("slim", "handcad"))
    ap.add_argument("--out", type=Path, default=Path("gloves/balanced/patterns"))
    args = ap.parse_args()
    cover = importlib.import_module(f"{args.package}.balanced")
    args.out.mkdir(parents=True, exist_ok=True)
    data = measure_pattern(cover.RIG)
    (args.out / "seam_pattern_data.json").write_text(json.dumps(data, indent=2) + "\n")
    write_svg(data, args.out / "seam_pattern_1to1.svg")
    print(f"Wrote {args.out}/seam_pattern_data.json and seam_pattern_1to1.svg")


if __name__ == "__main__":
    main()
