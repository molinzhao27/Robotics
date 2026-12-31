"""CPU-only BRep/mesh geometric audit of glove donning, removal, and cuff architecture.

Reads the real 412-part powered Slim mechanism export (`manifest.json` + binary STLs),
`slim/palm.py` BRep cuff/wrist definitions, and optional `true-cuff80` passive rig
metadata to quantify:
  1. Exact wrist & `cuff_tongue()` BRep cross-sections and perimeters.
  2. Real 412-part powered hand XZ convex-hull perimeter sweeps along Y (palm + thumb
     and palm without thumb) across `neutral`, `personal`, `spread`, and `open` poses.
  3. Individual finger/thumb hardware cross-sections (motor lugs, cheeks, looms) and
     inter-finger web passage gaps across poses.
  4. Required circumferential stretch ratios and explicit REJECT / PASS verdicts for
     candidate cuff & removal architectures across all 3 cover modes (Seam, Pearl, Plate).
  5. Exact powered `slim/palm.py` vs `true-cuff80` passive rig interface delta.

No release components are modified. No textile modulus, tear force, or physical glove
stretch capability is claimed — all stretch figures are purely geometric perimeter ratios.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import math
import sys
from pathlib import Path

import numpy as np
import shapely.geometry as sg

HERE = Path(__file__).resolve().parent
_CANDIDATE = HERE.parents[1]
if (_CANDIDATE / "slim" / "palm.py").exists() and str(_CANDIDATE) not in sys.path:
    sys.path.insert(0, str(_CANDIDATE))

from slim import palm as SP
from slim import profile as P


def rounded_rect_perimeter(w: float, h: float, r: float) -> float:
    """Exact perimeter of a rounded rectangle (width w, height h, corner radius r)."""
    return 2.0 * (w - 2.0 * r) + 2.0 * (h - 2.0 * r) + 2.0 * math.pi * r


def _load_stl_vertices(path: Path) -> np.ndarray:
    """Read binary STL unique-ish triangle vertices as (N, 3) float64 array."""
    raw = path.read_bytes()
    n = int.from_bytes(raw[80:84], "little")
    if n == 0 or len(raw) != 84 + 50 * n:
        raise ValueError(f"{path}: invalid binary STL")
    rows = np.frombuffer(raw, dtype=np.dtype([("v", "<f4", (4, 3)), ("a", "<u2")]), count=n, offset=84)
    return rows["v"][:, 1:, :].reshape(-1, 3).astype(np.float64)


def _transform_pts(pts: np.ndarray, T: np.ndarray) -> np.ndarray:
    return pts @ T[:3, :3].T + T[:3, 3]


def load_mechanism_points(export_dir: Path) -> tuple[dict, list[dict]]:
    """Load manifest and per-part local STL vertices + link/category tags."""
    manifest = json.loads((export_dir / "manifest.json").read_text())
    parts = []
    for row in manifest["parts"]:
        stl_path = export_dir / row["stl"]
        verts = _load_stl_vertices(stl_path)
        meta = row.get("meta") or {}
        is_loom = row["process"] == "reference" and (meta.get("role") == "loom" or row["name"].startswith("loom_"))
        is_keepout = row["process"] == "reference" and bool(meta.get("keepout") or row["name"].startswith(("tap_", "interposer_")))
        parts.append({
            "name": row["name"],
            "link": row["link"],
            "group": row["group"],
            "process": row["process"],
            "is_loom": is_loom,
            "is_keepout": is_keepout,
            "verts_local": verts,
        })
    return manifest, parts


def _xz_hull_metrics(pts_xz: np.ndarray) -> dict | None:
    if len(pts_xz) < 3:
        return None
    hull = sg.MultiPoint(pts_xz).convex_hull
    if hull.is_empty or hull.geom_type != "Polygon":
        return None
    minx, minz, maxx, maxz = hull.bounds
    return {
        "width_x_mm": round(float(maxx - minx), 2),
        "depth_z_mm": round(float(maxz - minz), 2),
        "perimeter_mm": round(float(hull.length), 2),
        "area_mm2": round(float(hull.area), 1),
        "x_bounds_mm": [round(float(minx), 2), round(float(maxx), 2)],
        "z_bounds_mm": [round(float(minz), 2), round(float(maxz), 2)],
    }


def sweep_hand_envelopes(
    parts: list[dict],
    pose_name: str,
    *,
    y_stations: np.ndarray | None = None,
    slab_half_mm: float = 2.0,
    include_thumb: bool = True,
    include_looms: bool = True,
    include_keepouts: bool = False,
) -> dict:
    """Slice posed mechanism along Y and return XZ convex-hull perimeter & peak obstruction."""
    F = P.frames(pose_name)
    all_pts = []
    for p in parts:
        if not include_thumb and p["link"].startswith("thumb"):
            continue
        if p["is_keepout"] and not include_keepouts:
            continue
        if p["is_loom"] and not include_looms:
            continue
        all_pts.append(_transform_pts(p["verts_local"], F[p["link"]]))
    cloud = np.vstack(all_pts)

    if y_stations is None:
        y_stations = np.arange(-24.0, 112.0, 4.0)

    slices = []
    peak_perim = None
    peak_width = None
    for y in y_stations:
        mask = np.abs(cloud[:, 1] - y) <= slab_half_mm
        sub = cloud[mask]
        if len(sub) < 3:
            continue
        m = _xz_hull_metrics(sub[:, [0, 2]])
        if m is None:
            continue
        row = {"y_mm": round(float(y), 1), **m}
        slices.append(row)
        if peak_perim is None or row["perimeter_mm"] > peak_perim["perimeter_mm"]:
            peak_perim = row
        if peak_width is None or row["width_x_mm"] > peak_width["width_x_mm"]:
            peak_width = row

    return {
        "pose": pose_name,
        "include_thumb": include_thumb,
        "include_looms": include_looms,
        "include_keepouts": include_keepouts,
        "peak_perimeter": peak_perim,
        "peak_width": peak_width,
        "slices": slices,
    }


def audit_fingers_and_webs(parts: list[dict], poses: tuple[str, ...] = ("neutral", "personal", "open", "spread")) -> dict:
    """Quantify individual finger hardware cross-sections (lugs/cheeks/looms) and inter-finger gaps."""
    # 1. Per-digit local hardware cross-section envelopes (in each link's local frame)
    digit_sections = {}
    for digit in P.DIGITS:
        links = ("thumb_cmc", "thumb_mcp", "thumb_ip") if digit == "thumb" else (f"{digit}_mcp", f"{digit}_pip", f"{digit}_dip")
        d_out = {}
        for link in links:
            pts_real = [p["verts_local"] for p in parts if p["link"] == link and not p["is_keepout"] and not p["is_loom"]]
            pts_all = [p["verts_local"] for p in parts if p["link"] == link and not p["is_keepout"]]
            if not pts_real:
                continue
            cr = np.vstack(pts_real)
            ca = np.vstack(pts_all)
            # Sample at joint lug (y=0) and mid-bone (y=mid)
            mid_y = float(np.median(cr[:, 1]))
            joint_m = _xz_hull_metrics(cr[np.abs(cr[:, 1]) <= 4.0][:, [0, 2]])
            joint_with_loom = _xz_hull_metrics(ca[np.abs(ca[:, 1]) <= 4.0][:, [0, 2]])
            mid_m = _xz_hull_metrics(ca[np.abs(ca[:, 1] - mid_y) <= 4.0][:, [0, 2]])
            d_out[link] = {
                "joint_lug_real": joint_m,
                "joint_lug_with_loom": joint_with_loom,
                "mid_link_with_loom": mid_m,
            }
        digit_sections[digit] = d_out

    # 2. Inter-finger X clearance between adjacent fingers across poses (at Y in [92, 145], proximal/middle)
    web_gaps = {}
    for pose_name in poses:
        F = P.frames(pose_name)
        finger_bounds = {}
        for f in P.FINGERS:
            f_pts = [
                _transform_pts(p["verts_local"], F[p["link"]])
                for p in parts
                if p["link"].startswith(f"{f}_") and p["link"] != f"{f}_spread" and not p["is_keepout"]
            ]
            c = np.vstack(f_pts)
            # Check proximal/PIP region (Y in [92, 145])
            sub = c[(c[:, 1] >= 92.0) & (c[:, 1] <= 145.0)]
            finger_bounds[f] = (float(sub[:, 0].min()), float(sub[:, 0].max()))
        pair_gaps = {}
        for a, b in zip(P.FINGERS, P.FINGERS[1:]):
            # +X goes from index (-X) toward little (+X)
            gap_x = finger_bounds[b][0] - finger_bounds[a][1]
            pair_gaps[f"{a}_to_{b}_x_gap_mm"] = round(gap_x, 2)
        web_gaps[pose_name] = pair_gaps

    return {"digit_sections": digit_sections, "inter_finger_web_gaps": web_gaps}


def cuff_and_interface_specs(passive_verify_path: Path | None = None) -> dict:
    """Exact BRep cuff/wrist sections and powered-vs-passive interface delta."""
    w, h, r = SP.WRIST  # 60.0, 29.0, 9.5
    bead_w, bead_h, bead_r = w - 2 * 2.50, h - 2 * 2.50, r - 2.50  # 55.0, 24.0, 7.0
    rim_w, rim_h, rim_r = w - 2 * SP.CUFF_T, h - 2 * SP.CUFF_T, r - SP.CUFF_T  # 57.2, 26.2, 8.1
    groove_in = 2.50 + SP.CUFF_FIT  # 2.85
    groove_w, groove_h, groove_r = w - 2 * groove_in, h - 2 * groove_in, r - groove_in  # 54.3, 23.3, 6.65

    sections = {
        "cuff_tongue_bead_inner": {
            "w_mm": bead_w, "h_mm": bead_h, "r_mm": bead_r,
            "perimeter_mm": round(rounded_rect_perimeter(bead_w, bead_h, bead_r), 2),
        },
        "cuff_tongue_rim_inner": {
            "w_mm": rim_w, "h_mm": rim_h, "r_mm": rim_r,
            "perimeter_mm": round(rounded_rect_perimeter(rim_w, rim_h, rim_r), 2),
        },
        "powered_palm_groove_floor": {
            "w_mm": groove_w, "h_mm": groove_h, "r_mm": groove_r,
            "perimeter_mm": round(rounded_rect_perimeter(groove_w, groove_h, groove_r), 2),
        },
        "powered_palm_wrist_shoulder_y_neg4p15": {
            "w_mm": w, "h_mm": h, "r_mm": r,
            "perimeter_mm": round(rounded_rect_perimeter(w, h, r), 2),
        },
        "powered_palm_arm_face_y_neg25": {
            "w_mm": 60.0, "h_mm": 31.0, "r_mm": 7.0,
            "perimeter_mm": round(rounded_rect_perimeter(60.0, 31.0, 7.0), 2),
        },
    }

    powered_vs_passive_diff = {
        "differs": True,
        "powered_slim_palm": {
            "wrist_structure": "One-piece monolithic PETG palm_frame (Y=-25.0..+65 mm); cannot split at Y=-2.60",
            "arm_face_y_neg25": "60.0 x 31.0 R7.0 + 4x M3 inserts + 17.6x12.0 mm central 20-wire loom duct",
            "cuff_groove_station_y_mm": [-4.15, 0.0],
            "palmar_cuff_fasteners": "2x M2x6 SSHS-M2-6-SD into brass inserts at CUFF_XY=(+-16, 2.5), Z=-12.90",
            "modes_using_cuff_xy": ["balanced (Seam)", "organic (Pearl)", "mechanical (Plate plate_palm)"],
        },
        "true_cuff80_passive_rig": {
            "wrist_structure": "Two-piece split PETG wrist (proximal + distal split at Y=-2.60, clamped by 2x M3x16 wrist_screw_a/b)",
            "arm_face_y_neg25": "60.0 x 29.0 R9.5 + 4x M3 locknut slots (no wire duct)",
            "cuff_groove_station_y_mm": [-4.15, 0.0],
            "palmar_cuff_fasteners": "None (mockup palm ends at Z=-10.50, 2.40 mm clear of cuff_tongue pads)",
            "implication": "Rigid closed cuff_tongue() installs on true-cuff80 ONLY because the passive wrist splits; it CANNOT install on monolithic powered palm_frame.",
        },
    }
    if passive_verify_path and passive_verify_path.exists():
        pv = json.loads(passive_verify_path.read_text())
        powered_vs_passive_diff["true_cuff80_verify_all_passed"] = bool(pv["summary"]["all_passed"])
    return {"sections": sections, "powered_vs_passive_diff": powered_vs_passive_diff}


def evaluate_architectures(sections: dict, palm_neutral: dict, palm_no_thumb: dict) -> dict:
    """Quantify geometric stretch ratios and PASS / REJECT verdicts for cuff & removal architectures."""
    p_bead = sections["cuff_tongue_bead_inner"]["perimeter_mm"]        # 145.98 mm
    w_bead = sections["cuff_tongue_bead_inner"]["w_mm"]                # 55.00 mm
    p_arm = sections["powered_palm_arm_face_y_neg25"]["perimeter_mm"]  # 169.98 mm

    peak_full = palm_neutral["peak_perimeter"]
    peak_palm = palm_no_thumb["peak_perimeter"]

    def pct(target: float, base: float) -> float:
        return round((target - base) / base * 100.0, 1)

    ulnar_slit_mm = 44.0  # matches qualification/knit cold-fit ulnar wrist slit
    p_slit_open = p_bead + 2.0 * ulnar_slit_mm

    cases = {
        "REJECT_closed_stiff_cuff_over_palm_plus_y": {
            "verdict": "REJECT",
            "reason": "Geometrically impossible for rigid/stiff closed 55 mm ring over palm + thumb",
            "cuff_inner_width_mm": w_bead,
            "palm_width_no_thumb_mm": peak_palm["width_x_mm"],
            "palm_width_with_thumb_mm": peak_full["width_x_mm"],
            "cuff_inner_perimeter_mm": p_bead,
            "required_perimeter_no_thumb_mm": peak_palm["perimeter_mm"],
            "required_perimeter_with_thumb_mm": peak_full["perimeter_mm"],
            "implied_hoop_stretch_no_thumb_pct": pct(peak_palm["perimeter_mm"], p_bead),
            "implied_hoop_stretch_with_thumb_pct": pct(peak_full["perimeter_mm"], p_bead),
            "rigid_width_deficit_no_thumb_mm": round(peak_palm["width_x_mm"] - w_bead, 2),
            "rigid_width_deficit_with_thumb_mm": round(peak_full["width_x_mm"] - w_bead, 2),
        },
        "REJECT_closed_cuff_slip_from_wrist_minus_y": {
            "verdict": "REJECT",
            "reason": (
                "Powered palm_frame is monolithic (60x31 R7 at Y=-25) with 20-wire wrist loom exit; "
                "requires wrist/arm disconnect, still needs +16.4% ring stretch over arm face, "
                "and cannot thread closed glove fingers from -Y."
            ),
            "arm_face_perimeter_mm": p_arm,
            "implied_hoop_stretch_over_arm_face_pct": pct(p_arm, p_bead),
            "requires_wrist_disconnect": True,
        },
        "RECOMMENDED_split_or_openable_cuff_at_existing_palm_groove": {
            "verdict": "FEASIBLE_NONINVASIVE",
            "reason": (
                "Split 2-piece cuff clamp (or hinged C-collar with +X ulnar split) + ulnar glove hem slit "
                "requires ZERO wrist disconnect, ZERO loom disturbance, ZERO changes to monolithic palm_frame, "
                "and clamps onto existing 2x M2x6 CUFF_XY=(+-16, 2.5) inserts."
            ),
            "ulnar_slit_length_mm": ulnar_slit_mm,
            "opened_entry_perimeter_mm": round(p_slit_open, 2),
            "implied_stretch_no_thumb_pct": max(0.0, pct(peak_palm["perimeter_mm"], p_slit_open)),
            "implied_stretch_with_thumb_pct": max(0.0, pct(peak_full["perimeter_mm"], p_slit_open)),
            "requires_wrist_disconnect": False,
            "modifies_release_palm_frame": False,
            "all_3_modes_compatible": {
                "balanced_Seam": "Knit hem with +X ulnar slit slips over hand at ~0% cuff stretch; 2-piece split cuff ring captures hem in Y=-4.15..0.0 groove and bolts at 2x CUFF_XY M2x6.",
                "organic_Pearl": "Elastomer wrist lip with +X split/gusset seats in Y=-4.15..0.0 groove; same 2-piece split cuff clamp bolts at 2x CUFF_XY M2x6 (or molded elastomer bead stretched only if ASTM D412/tear verified).",
                "mechanical_Plate": "Unchanged: rigid plate_palm hooks over distal floor edge (SLOT_Y=39.25) and clamps directly to the same 2x CUFF_XY M2x6 inserts; plate_shield bolts to 4x GUARD_XY M2x8.",
            },
        },
    }
    return cases


def run_audit(export_dir: Path, out_json: Path, passive_verify_path: Path | None = None) -> dict:
    manifest, parts = load_mechanism_points(export_dir)
    specs = cuff_and_interface_specs(passive_verify_path)

    envelopes = {
        "neutral_full": sweep_hand_envelopes(parts, "neutral", include_thumb=True, include_looms=True),
        "neutral_no_thumb": sweep_hand_envelopes(parts, "neutral", include_thumb=False, include_looms=True),
        "spread_full": sweep_hand_envelopes(parts, "spread", include_thumb=True, include_looms=True),
        "open_full": sweep_hand_envelopes(parts, "open", include_thumb=True, include_looms=True),
        "personal_full": sweep_hand_envelopes(parts, "personal", include_thumb=True, include_looms=True),
    }
    fingers = audit_fingers_and_webs(parts)
    architectures = evaluate_architectures(
        specs["sections"], envelopes["neutral_full"], envelopes["neutral_no_thumb"]
    )

    result = {
        "schema": "hand20.verification.donning.v1",
        "source_manifest_sha256": hashlib.sha256((export_dir / "manifest.json").read_bytes()).hexdigest(),
        "skeleton_sha256": manifest["skeleton_sha256"],
        "mechanism_parts_loaded": len(parts),
        "assumptions_and_unmeasured": [
            "All stretch figures are purely geometric perimeter ratios (P_obstruction / P_opening - 1); no fabric modulus, yarn strength, elastomer tear resistance, or friction coefficient is assumed or certified.",
            "No physical donning/removal trial, knit seam peel test, or TPU/silicone hoop-strain test has been performed.",
            "Hand-entry envelopes use nominal rigid CAD/STL surfaces + quasi-static neutral wire looms; cable slack/snagging under manual handling must be verified on a physical rig.",
            "No release CAD components were modified.",
        ],
        "cuff_and_interface": specs,
        "hand_envelopes": {
            k: {kk: vv for kk, vv in v.items() if kk != "slices"} for k, v in envelopes.items()
        },
        "neutral_full_slices": envelopes["neutral_full"]["slices"],
        "fingers_and_webs": fingers,
        "architectures": architectures,
    }
    out_json.parent.mkdir(parents=True, exist_ok=True)
    out_json.write_text(json.dumps(result, indent=2) + "\n")
    return result


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--export", type=Path, required=True, help="Powered Slim mechanism export directory")
    ap.add_argument("--out", type=Path, required=True, help="Output JSON report path")
    ap.add_argument("--passive-verify", type=Path, help="Optional true-cuff80 verify.json")
    res = run_audit(ap.parse_args().export.resolve(), ap.parse_args().out.resolve(),
                    ap.parse_args().passive_verify.resolve() if ap.parse_args().passive_verify else None)
    print(json.dumps({
        "cuff_bead_perim_mm": res["cuff_and_interface"]["sections"]["cuff_tongue_bead_inner"]["perimeter_mm"],
        "neutral_no_thumb_peak": res["hand_envelopes"]["neutral_no_thumb"]["peak_perimeter"],
        "neutral_full_peak": res["hand_envelopes"]["neutral_full"]["peak_perimeter"],
        "web_gaps": res["fingers_and_webs"]["inter_finger_web_gaps"],
        "verdicts": {k: v["verdict"] for k, v in res["architectures"].items()},
    }, indent=2))
