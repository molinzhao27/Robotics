"""Stage 1: Complete 20-motor-back termination-zone & OCCT BRep clamp-clipping audit.

Audits every moving crossing (spread, mcp, pip, thumb_opposition, thumb_cmc, thumb_mcp)
plus all 5 static base feeds on route168/hand20/slim/wiring against:
  - TAP_R = 7.80 mm (foil disc)
  - PASS_R = 7.95 mm (CAD stock clipping cylinder in electronics.tap)
  - STATOR_R = 8.00 mm (metal stator OD/2)
Distinguishes:
  - Round jacket free-end exit/entry point
  - Clamp zone (0..2.0 mm behind free end)
  - Solder land zone (2.0..3.2 mm behind free end)
  - Actual OCCT BRep volume of `_clamp(box, inward)` before vs after `PASS_R=7.95` clipping
  - Co-located strip-to-strip `box_gap` on every motor back.
"""
from __future__ import annotations

import argparse
import importlib.util
import json
import os
from pathlib import Path

for _v in (
    "OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS",
    "BLIS_NUM_THREADS", "VECLIB_MAXIMUM_THREADS", "NUMEXPR_NUM_THREADS",
):
    os.environ[_v] = "1"

import cadquery as cq
import numpy as np

from slim import electronics, profile as P
from slim.wiring import feeds, routes

TAP_R = float(electronics.TAP_R)    # 7.80
PASS_R = float(electronics.PASS_R)  # 7.95
STATOR_R = 8.00


def load_overlay_layout(routes_py: Path) -> dict:
    """Read-only load of LAYOUT from an alternate routes.py without touching source files."""
    import sys
    spec = importlib.util.spec_from_file_location("_overlay_routes", str(routes_py))
    mod = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = mod
    spec.loader.exec_module(mod)
    return {k: routes.Route(v.exit, v.back, v.side, v.y, v.z, v.enter, v.slack, v.skew) for k, v in mod.LAYOUT.items()}


def _lane_radii(pts, sign_behind: float) -> list[dict]:
    lanes = []
    for w, (p, t) in enumerate(pts):
        p_yz, t_yz = p[1:], t[1:]
        n_yz = np.array([-t_yz[1], t_yz[0]])
        p_cl = p_yz + sign_behind * routes.CLAMP * t_yz
        p_la = p_yz + sign_behind * (routes.CLAMP + routes.LAND) * t_yz
        def _rmax(a, b):
            return float(max(
                np.hypot(*(pt + sg * (routes.OD / 2.0) * n_yz))
                for pt in (a, b) for sg in (-1, 1)
            ))
        r_tip_out = float(max(np.hypot(*(p_yz + sg * (routes.OD / 2.0) * n_yz)) for sg in (-1, 1)))
        r_clamp_out = _rmax(p_yz, p_cl)
        r_land_out = _rmax(p_cl, p_la)
        r_all = max(r_clamp_out, r_land_out)
        lanes.append({
            "lane": w,
            "r_free_tip_mm": round(r_tip_out, 3),
            "r_clamp_max_mm": round(r_clamp_out, 3),
            "r_land_max_mm": round(r_land_out, 3),
            "r_total_max_mm": round(r_all, 3),
            "margin_to_foil_7p80_mm": round(TAP_R - r_all, 3),
            "margin_to_stator_8p00_mm": round(STATOR_R - r_all, 3),
        })
    return lanes


def _brep_clamp_clip(box, inward: int) -> dict:
    """Measure exact OCCT BRep volume of _clamp(box, inward) before vs after PASS_R=7.95 & TAP_R=7.80."""
    bar = electronics._clamp(box, inward)
    v_raw = float(bar.Volume())
    bore_pass = cq.Solid.makeCylinder(PASS_R, 4.0, (-routes.REAR - 3.0, 0, 0), (1, 0, 0))
    bore_foil = cq.Solid.makeCylinder(TAP_R, 4.0, (-routes.REAR - 3.0, 0, 0), (1, 0, 0))
    v_pass = float(bar.intersect(bore_pass).Volume())
    v_foil = float(bar.intersect(bore_foil).Volume())
    return {
        "clamp_vol_raw_mm3": round(v_raw, 4),
        "clipped_by_pass_7p95_pct": round(100.0 * max(0.0, v_raw - v_pass) / v_raw, 2) if v_raw > 0 else 0.0,
        "outside_foil_7p80_pct": round(100.0 * max(0.0, v_raw - v_foil) / v_raw, 2) if v_raw > 0 else 0.0,
    }


def audit_route(rname: str, r: routes.Route) -> dict:
    out_lanes = _lane_radii(routes.start_strip(r), -1.0)
    in_lanes = _lane_radii(routes.strip(r.y, r.z, r.enter), +1.0)
    out_clip = _brep_clamp_clip(routes.out_strip(r), -1)
    in_clip = _brep_clamp_clip(routes.in_strip(r), +1)
    return {
        "route_name": rname,
        "params": {
            "exit": r.exit, "back": r.back, "side": r.side,
            "y": r.y, "z": r.z, "enter": r.enter, "slack": r.slack, "skew": r.skew,
        },
        "out_strip": {
            "max_r_mm": max(x["r_total_max_mm"] for x in out_lanes),
            "clamp_max_r_mm": max(x["r_clamp_max_mm"] for x in out_lanes),
            "land_max_r_mm": max(x["r_land_max_mm"] for x in out_lanes),
            "margin_to_foil_mm": min(x["margin_to_foil_7p80_mm"] for x in out_lanes),
            "brep_clip": out_clip,
            "lanes": out_lanes,
        },
        "in_strip": {
            "max_r_mm": max(x["r_total_max_mm"] for x in in_lanes),
            "clamp_max_r_mm": max(x["r_clamp_max_mm"] for x in in_lanes),
            "land_max_r_mm": max(x["r_land_max_mm"] for x in in_lanes),
            "margin_to_foil_mm": min(x["margin_to_foil_7p80_mm"] for x in in_lanes),
            "brep_clip": in_clip,
            "lanes": in_lanes,
        },
    }


def audit_all_20_motors() -> list[dict]:
    """Check co-located strips and static base_box on every one of the 20 motor backs."""
    rows = []
    for d in P.DIGITS:
        chain = [j.name for j in routes.CHAIN[d]]
        for i, jname in enumerate(chain):
            strips = electronics.tap_strips(jname)
            coloc_gap = float(routes.box_gap(strips[0][0], strips[1][0])) if len(strips) == 2 else None
            strip_info = []
            for idx, (box, inward) in enumerate(strips):
                cs = routes.corners(box)
                rmax = float(np.hypot(cs[:, 0], cs[:, 1]).max())
                clip = _brep_clamp_clip(box, inward)
                role = ("base_feed" if i == 0 else f"in:{chain[i-1]}") if (idx == 0 and (i == 0 or len(strips) == 2 or i == 3)) else f"out:{jname}"
                strip_info.append({
                    "role": role,
                    "box_max_r_mm": round(rmax, 3),
                    "margin_to_foil_mm": round(TAP_R - rmax, 3),
                    "clipped_by_pass_7p95_pct": clip["clipped_by_pass_7p95_pct"],
                })
            rows.append({
                "motor": jname,
                "colocated_strip_gap_mm": round(coloc_gap, 3) if coloc_gap is not None else None,
                "strips": strip_info,
            })
    return rows


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--routes-py", type=Path, default=None, help="Optional alternate routes.py to overlay LAYOUT in memory")
    args = ap.parse_args(argv)
    if args.routes_py is not None:
        overlay = load_overlay_layout(args.routes_py)
        routes.LAYOUT.clear()
        routes.LAYOUT.update(overlay)
    print("=== ALL 6 ROUTE TEMPLATES (exact route168 LAYOUT) ===", flush=True)
    for rname, r in routes.LAYOUT.items():
        a = audit_route(rname, r)
        o, i = a["out_strip"], a["in_strip"]
        print(
            f"{rname:17s} | OUT max_r={o['max_r_mm']:5.3f}(cl={o['clamp_max_r_mm']:.2f},la={o['land_max_r_mm']:.2f},m_foil={o['margin_to_foil_mm']:+.3f},clip795={o['brep_clip']['clipped_by_pass_7p95_pct']:4.1f}%) | "
            f"IN  max_r={i['max_r_mm']:5.3f}(cl={i['clamp_max_r_mm']:.2f},la={i['land_max_r_mm']:.2f},m_foil={i['margin_to_foil_mm']:+.3f},clip795={i['brep_clip']['clipped_by_pass_7p95_pct']:4.1f}%)",
            flush=True,
        )
    print("\n=== ALL 5 STATIC BASE FEEDS + 20 MOTOR CO-LOCATED GAPS ===", flush=True)
    for m in audit_all_20_motors():
        ss = " ; ".join(f"{s['role']}:r={s['box_max_r_mm']:.3f}(m={s['margin_to_foil_mm']:+.3f},clip={s['clipped_by_pass_7p95_pct']:.1f}%)" for s in m["strips"])
        g = f"{m['colocated_strip_gap_mm']:+.3f}" if m["colocated_strip_gap_mm"] is not None else "  n/a"
        print(f"  {m['motor']:17s} coloc_gap={g} | {ss}", flush=True)


if __name__ == "__main__":
    main()
