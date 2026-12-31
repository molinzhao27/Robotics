"""Geometry-driven orientation, printability, retention, and stock analysis for Slim Plate shells."""
from __future__ import annotations

from dataclasses import asdict, dataclass
from math import cos, radians, sin
from typing import Any

import numpy as np
import trimesh

# Canonical candidate orientations (name, rot_x_deg, rot_y_deg, description)
CANDIDATE_ORIENTATIONS: tuple[tuple[str, float, float, str], ...] = (
    ("local_z_up", 0.0, 0.0, "Local +Z dorsal up"),
    ("local_z_down", 180.0, 0.0, "Local -Z palmar up"),
    ("proximal_down", 90.0, 0.0, "Proximal / cuticle edge on bed (+Y up)"),
    ("distal_down", -90.0, 0.0, "Distal edge on bed (-Y up)"),
    ("side_x_pos_down", 0.0, 90.0, "Lateral +X edge on bed"),
    ("side_x_neg_down", 0.0, -90.0, "Lateral -X edge on bed"),
)

# Stock & printer feed definitions (explicitly flags ACE Pro incompatibility for TPU)
STOCK_PROFILES: dict[str, dict[str, Any]] = {
    "petg_white_shell": {
        "material": "PETG (matte white, 100% infill)",
        "ace_pro_compatible": True,
        "feed_path": "Anycubic ACE Pro slot or drybox",
        "nozzle_mm": 0.40,
        "layer_height_mm": 0.12,
        "first_layer_mm": 0.16,
        "wall_generator": "Arachne (default 85%; try 0.08 mm layers on plate_shield, whose countersink rims dropped slivers with classic walls)",
        "note": "Dry PETG (<20% RH); crown-up on buildplate-only tree support (interior face only) or flat where self-supporting.",
    },
    "petg_satin_nail": {
        "material": "PETG (satin warm white)",
        "ace_pro_compatible": True,
        "feed_path": "Anycubic ACE Pro slot or drybox",
        "nozzle_mm": 0.40,
        "layer_height_mm": 0.12,
        "first_layer_mm": 0.16,
        "wall_generator": "Arachne (85% default; verify 65% fallback if any long-nail shoulder < 0.38 mm)",
        "note": "On-edge cuticle down with 3 mm outer brim, zero supports.",
    },
    "tpu95a_thumb_cap": {
        "material": "Anycubic TPU 95A (external spool only) or cast elastomer (Shore 40A-60A)",
        "ace_pro_compatible": False,
        "feed_path": "EXTERNAL SINGLE-SPOOL DIRECT-DRIVE ONLY (DO NOT LOAD IN ACE PRO) OR CAST MOLD",
        "nozzle_mm": 0.40,
        "layer_height_mm": 0.16,
        "first_layer_mm": 0.20,
        "wall_generator": "Arachne (default 85%, 100% solid)",
        "note": "plate_thumb_ip_shell is soft TPU95A clearance body (NOT PETG). Supplemental loose STL included for direct-FDM viability test; cast elastomer alternate.",
    },
    "tpu_grip_pad": {
        "material": "Anycubic TPU 95A (external spool only, #1F2428)",
        "ace_pro_compatible": False,
        "feed_path": "EXTERNAL SINGLE-SPOOL DIRECT-DRIVE ONLY (DO NOT LOAD IN ACE PRO)",
        "nozzle_mm": 0.40,
        "layer_height_mm": 0.16,
        "first_layer_mm": 0.20,
        "wall_generator": "Classic/Arachne (3 walls, 100% solid, flange down)",
        "note": "Reshaped for Option C. Slice it again before any trial.",
    },
    "elastomer_fingertip_cup": {
        "material": "Cast elastomer (Shore 40A-60A PU / Dragon Skin) primary; TPU 95A direct-FDM unproven trial",
        "ace_pro_compatible": False,
        "feed_path": "CAST MOLD PRIMARY (qualification/production_tip) — EXTERNAL TPU95A SUPPLEMENTAL TRIAL ONLY",
        "nozzle_mm": 0.40,
        "layer_height_mm": 0.16,
        "first_layer_mm": 0.20,
        "wall_generator": "N/A for cast mold; external TPU95A trial with brim (stretch over 0.25 mm bead unproven)",
        "note": "0.35 mm minimum floor under nail & 0.25 mm retention bead stretch unproven in FDM TPU 95A; cast elastomer primary.",
    },
}

# The Option C Plate cover: 3 palm, 24 finger and 4 thumb parts. The three PIP palmar pads are retired, all five MCP pads stay.
_FINGERS = ("index", "middle", "ring", "little")
PALM_PARTS = ("plate_shield", "plate_palm", "plate_palm_grip")
MCP_PADS = tuple(f"plate_{d}_mcp_clamp" for d in (*_FINGERS, "thumb"))
RETIRED_PARTS = tuple(f"plate_{d}_pip_clamp" for d in _FINGERS[:3])
PLATE_COVERS: dict[str, str] = {
    **{name: "palm" for name in PALM_PARTS},
    **{f"plate_{d}_{end}": f"{d}_{joint}" for d in _FINGERS for end, joint in (
        ("spread_cap", "spread"), ("mcp_back", "mcp"), ("mcp_clamp", "mcp"),
        ("pip_back", "pip"), ("dip_cup", "dip"), ("dip_nail", "dip"))},
    "plate_thumb_mcp_back": "thumb_mcp",
    "plate_thumb_mcp_clamp": "thumb_mcp",
    "plate_thumb_ip_shell": "thumb_ip",
    "plate_thumb_ip_nail": "thumb_ip",
}
# No earlier project file is credited to an Option C part. Every hold below is physical and stays open until tried.
RESLICE_HOLD = "option_c_shape_needs_its_own_slice_no_earlier_project_credited"
WIRE_HOLD = "r120_l8_wire_fit_and_dynamic_clearance_require_separate_checks"
CURL_HOLD = "keep_plate_curl_limit_check_spread_wire_clearance_before_motion"


def check_cover_set(links: dict[str, str]) -> None:
    """Refuse anything but the exact 31 covers on their own links."""
    retired = sorted(set(links) & set(RETIRED_PARTS))
    missing = sorted(set(PLATE_COVERS) - set(links))
    extra = sorted(set(links) - set(PLATE_COVERS) - set(retired))
    moved = sorted(n for n in set(links) & set(PLATE_COVERS) if links[n] != PLATE_COVERS[n])
    if retired or missing or extra or moved:
        raise ValueError(f"not the Option C Plate cover: retired={retired} missing={missing} extra={extra} wrong_link={moved}")


@dataclass
class OrientationEval:
    name: str
    description: str
    rot_x_deg: float
    rot_y_deg: float
    bed_from_local_4x4: list[list[float]]
    size_mm: list[float]
    bed_contact_mm2: float
    contact_span_mm: list[float]
    stability_ratio: float
    overhang_gt45_mm2: float
    overhang_gt60_mm2: float
    max_bridge_span_mm: float
    cosmetic_support_risk: bool
    score: float


@dataclass
class PartQualification:
    name: str
    link: str
    stock_group: str
    ace_pro_compatible: bool
    material_raw: str
    volume_mm3: float
    watertight: bool
    components: int
    genus: int
    through_holes_est: int
    wall_3d_mm: dict[str, float]
    tiny_feature_flag: bool
    bridge_flag: bool
    keeper_tail_probe: dict[str, Any]
    face_normals_summary: dict[str, float]
    retention_mode: str
    uses_psa_tape: bool
    living_snap_present: bool
    attachment_tooling_note: str
    open_check_note: str
    selected_orientation: dict[str, Any]
    bed_adhesion: str
    support_strategy: str
    mold_recommended: bool
    verdict: str
    trial_category: str
    send_to_linux_now: bool
    palm_cover: bool
    hold_reasons: list[str]
    xy_outline_mm: list[list[float]]

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


def _rot_xy(rx_deg: float, ry_deg: float) -> np.ndarray:
    ax, ay = radians(rx_deg), radians(ry_deg)
    cx, sx = cos(ax), sin(ax)
    cy, sy = cos(ay), sin(ay)
    Rx = np.array([[1, 0, 0, 0], [0, cx, -sx, 0], [0, sx, cx, 0], [0, 0, 0, 1]], dtype=np.float64)
    Ry = np.array([[cy, 0, sy, 0], [0, 1, 0, 0], [-sy, 0, cy, 0], [0, 0, 0, 1]], dtype=np.float64)
    return Ry @ Rx


def classify_stock_group(name: str, material: str) -> str:
    low_n = name.lower()
    low_m = (material or "").lower()
    if low_n.endswith("_nail"):
        return "petg_satin_nail"
    if low_n.endswith("_dip_cup"):
        return "elastomer_fingertip_cup"
    if low_n == "plate_thumb_ip_shell":
        # Soft TPU 95A, NOT PETG
        return "tpu95a_thumb_cap"
    if "grip" in low_n or "tpu" in low_m or "silicone" in low_m:
        return "tpu_grip_pad"
    return "petg_white_shell"


def _cosmetic_face_normal_local(name: str) -> np.ndarray:
    """Primary visible exterior normal in link-local frame (+Z dorsal, -Z palmar)."""
    low = name.lower()
    if "clamp" in low or low == "plate_palm" or "grip" in low:
        return np.array([0.0, 0.0, -1.0])
    return np.array([0.0, 0.0, 1.0])


def _estimate_max_bridge_span(centers: np.ndarray, normals: np.ndarray, areas: np.ndarray) -> float:
    """Estimate maximum unsupported horizontal ceiling span (z > 0.30 mm, nz < -0.85)."""
    mask = (centers[:, 2] > 0.30) & (normals[:, 2] < -0.85)
    if not np.any(mask) or float(areas[mask].sum()) < 1.5:
        return 0.0
    pts = centers[mask]
    z_bins = np.round(pts[:, 2] * 2.0) / 2.0
    max_span = 0.0
    for zb in np.unique(z_bins):
        sub = pts[z_bins == zb]
        if len(sub) < 4:
            continue
        xy = sub[:, :2]
        centered = xy - xy.mean(axis=0)
        cov = np.cov(centered.T) if len(xy) >= 3 else np.eye(2)
        _, eigvecs = np.linalg.eigh(cov)
        proj = centered @ eigvecs
        spans = proj.max(axis=0) - proj.min(axis=0)
        span_minor = float(np.min(spans))
        if span_minor > max_span:
            max_span = span_minor
    return round(max_span, 2)


def _summarize_face_normals(mesh_bed: trimesh.Trimesh) -> dict[str, float]:
    """Area fraction breakdown by dominant normal direction in bed frame."""
    areas = mesh_bed.area_faces
    total = max(1e-9, float(areas.sum()))
    n = mesh_bed.face_normals
    return {
        "total_surface_area_mm2": round(total, 2),
        "pos_z_up_pct": round(100.0 * float(areas[n[:, 2] > 0.7071].sum()) / total, 1),
        "neg_z_down_pct": round(100.0 * float(areas[n[:, 2] < -0.7071].sum()) / total, 1),
        "lateral_xy_pct": round(100.0 * float(areas[np.abs(n[:, 2]) <= 0.7071].sum()) / total, 1),
    }


def _probe_keeper_tails(mesh_bed: trimesh.Trimesh, name: str) -> dict[str, Any]:
    """Probe cantilevered tails, drive saddles, flanges, and elevated unsupported tips."""
    lo, hi = mesh_bed.bounds
    size = hi - lo
    centers = mesh_bed.triangles_center
    normals = mesh_bed.face_normals
    areas = mesh_bed.area_faces

    # Elevated downward-facing overhang area (> 1.5 mm above bed)
    elev_ovh = float(areas[(centers[:, 2] > 1.5) & (normals[:, 2] < -0.7071)].sum())
    # Slender aspect ratio check
    aspect_xy = float(max(size[0], size[1]) / max(0.5, min(size[0], size[1])))
    low = name.lower()
    feature_type = "none"
    if low.endswith("_spread_cap"):
        feature_type = "cantilever_can_tongue_on_petal"
    elif low.endswith("_mcp_back") or low.endswith("_pip_back"):
        feature_type = "distal_drive_saddle_hood"
    elif low == "plate_palm":
        feature_type = "floor_edge_hook_and_cuff_lips"
    elif low == "plate_palm_grip":
        feature_type = "captive_perimeter_flange"
    elif low.endswith("_dip_cup"):
        feature_type = "0.25mm_internal_retention_bead"
    return {
        "feature_type": feature_type,
        "elevated_overhang_gt45_mm2": round(elev_ovh, 2),
        "xy_aspect_ratio": round(aspect_xy, 2),
        "needs_tail_support": bool(elev_ovh > 8.0),
    }


def evaluate_orientation(
    mesh_local: trimesh.Trimesh,
    part_name: str,
    orient_name: str,
    rx_deg: float,
    ry_deg: float,
    desc: str,
) -> OrientationEval:
    R = _rot_xy(rx_deg, ry_deg)
    m = mesh_local.copy()
    m.apply_transform(R)
    lo, hi = m.bounds
    cx, cy = 0.5 * (lo[0] + hi[0]), 0.5 * (lo[1] + hi[1])
    shift = np.eye(4)
    shift[:3, 3] = [-cx, -cy, -lo[2]]
    T = shift @ R
    m.apply_transform(shift)

    lo, hi = m.bounds
    size = (hi - lo).tolist()
    areas = m.area_faces
    normals = m.face_normals
    centers = m.triangles_center

    bed_mask = (centers[:, 2] <= 0.18) & (normals[:, 2] < -0.80)
    bed_contact = float(areas[bed_mask].sum())
    if np.any(bed_mask):
        bpts = centers[bed_mask, :2]
        c_span = (bpts.max(axis=0) - bpts.min(axis=0)).tolist()
    else:
        c_span = [0.0, 0.0]

    min_base = max(0.5, min(c_span[0], c_span[1])) if bed_contact >= 1.0 else 0.5
    stability = float(size[2] / min_base)

    ovh45 = float(areas[(centers[:, 2] > 0.25) & (normals[:, 2] < -0.7071)].sum())
    ovh60 = float(areas[(centers[:, 2] > 0.25) & (normals[:, 2] < -0.8660)].sum())
    bridge = _estimate_max_bridge_span(centers, normals, areas)

    cos_n_bed = R[:3, :3] @ _cosmetic_face_normal_local(part_name)
    cosmetic_down = bool(cos_n_bed[2] < -0.55)

    # Geometry-driven composite score (lower is better)
    low = part_name.lower()
    scar_pen = 240.0 if (cosmetic_down and ovh45 > 10.0) else (90.0 if cosmetic_down else 0.0)
    contact_pen = 180.0 if bed_contact < 2.5 else (40.0 if bed_contact < 6.0 else 0.0)
    stab_pen = max(0.0, stability - 3.5) * 14.0 + max(0.0, stability - 6.0) * 30.0
    ovh_pen = 1.1 * ovh45 + 1.6 * ovh60 + 8.0 * max(0.0, bridge - 4.0)

    # Domain tie-breakers aligned with proven Linux slicing:
    # - Nails: cuticle-down on-edge (+Y up) avoids dorsal scarring & interior tree supports
    # - Fingertip cups: mouth-down (proximal_down)
    # - Palm parts, as designed: plate_shield flat back down, plate_palm distal edge down, plate_palm_grip flange down
    tie_bias = 0.0
    if low.endswith("_nail") and orient_name == "proximal_down":
        tie_bias = -120.0
    elif low.endswith("_dip_cup") and orient_name == "proximal_down":
        tie_bias = -120.0
    elif low == "plate_palm" and orient_name == "distal_down":
        tie_bias = -200.0
    elif low == "plate_palm_grip" and orient_name == "local_z_down":
        tie_bias = -200.0
    elif low == "plate_shield" and orient_name == "local_z_up":
        tie_bias = -200.0

    score = round(scar_pen + contact_pen + stab_pen + ovh_pen + tie_bias, 2)

    return OrientationEval(
        name=orient_name,
        description=desc,
        rot_x_deg=rx_deg,
        rot_y_deg=ry_deg,
        bed_from_local_4x4=[[round(float(v), 6) for v in row] for row in T],
        size_mm=[round(float(s), 2) for s in size],
        bed_contact_mm2=round(bed_contact, 2),
        contact_span_mm=[round(float(c), 2) for c in c_span],
        stability_ratio=round(stability, 2),
        overhang_gt45_mm2=round(ovh45, 2),
        overhang_gt60_mm2=round(ovh60, 2),
        max_bridge_span_mm=bridge,
        cosmetic_support_risk=cosmetic_down,
        score=score,
    )


def measure_wall_3d(mesh: trimesh.Trimesh, max_samples: int = 900) -> dict[str, float]:
    """Inward-normal raycast 3D thickness distribution (mm)."""
    centers = mesh.triangles_center
    normals = mesh.face_normals
    step = max(1, len(centers) // max_samples)
    idx = np.arange(0, len(centers), step)
    origins = centers[idx] - 1e-3 * normals[idx]
    dirs = -normals[idx]
    # Bound the fallback R-tree's temporary triangle arrays on dense Plate meshes.
    # Keep every original ray and compute percentiles only after combining all hits.
    batches = []
    for start in range(0, len(idx), 32):
        chunk = origins[start:start + 32]
        locs, ridx, _ = mesh.ray.intersects_location(chunk, dirs[start:start + 32], multiple_hits=False)
        if len(locs):
            batches.append(np.linalg.norm(locs - chunk[ridx], axis=1))
    if not batches:
        return {"min": 0.0, "p02": 0.0, "p05": 0.0, "p10": 0.0, "median": 0.0, "max": 0.0}
    dists = np.concatenate(batches)
    valid = dists[dists > 0.08]
    if not len(valid):
        valid = dists
    return {
        "min": round(float(np.min(valid)), 3),
        "p02": round(float(np.percentile(valid, 2)), 3),
        "p05": round(float(np.percentile(valid, 5)), 3),
        "p10": round(float(np.percentile(valid, 10)), 3),
        "median": round(float(np.median(valid)), 3),
        "max": round(float(np.max(valid)), 3),
    }


def extract_xy_outline(mesh_oriented: trimesh.Trimesh, max_pts: int = 48) -> list[list[float]]:
    """2D convex-hull XY footprint outline (mm) for plate maps & individual outlines."""
    from scipy.spatial import ConvexHull

    xy = mesh_oriented.vertices[:, :2]
    if len(xy) < 3:
        return []
    hull = ConvexHull(xy)
    pts = xy[hull.vertices]
    if len(pts) > max_pts:
        idx = np.linspace(0, len(pts) - 1, max_pts, dtype=int)
        pts = pts[idx]
    return [[round(float(p[0]), 2), round(float(p[1]), 2)] for p in pts]


def audit_retention(name: str, meta: dict[str, Any]) -> tuple[str, bool, bool, str, str]:
    """Audit mechanical retention vs PSA tape, living snaps, and service/tooling notes for the Option C cover."""
    low = name.lower()

    if low == "plate_shield":
        return (
            "SCREW_SHARED",
            False,
            False,
            "4x ISO 14581 M2x8, T6, through shield and guard, fourth one at (30, 27.5). Go back to M2x6 if the shield stays off.",
            "Reshaped for Option C, needs a new slice. Screw torque in PETG is untested.",
        )
    if low == "plate_palm":
        return (
            "SCREW_AND_EDGE_HOOK",
            False,
            False,
            "Two lips hook the floor edge at Y 39.25, then the 2x M2 cuff screws clamp it (no tape). Slide on over 2.05 mm.",
            "Reshaped for Option C, needs a new slice. Lip strength and the 0.9 mm wall over the ring loom are untested.",
        )
    if low == "plate_palm_grip":
        return (
            "CAPTIVE_FLANGE",
            False,
            True,
            "Captive by its own flange inside the plate_palm window (no tape, TPU95A external spool).",
            "Reshaped for Option C, needs a new slice. External spool only (never ACE Pro).",
        )
    if low.endswith("_dip_cup"):
        return (
            "SLIP_CUFF_BEAD_LOCK",
            False,
            False,
            "Slips over the hard tip core with 0.25 mm bead in core groove at Y=13.25 (zero tape); peel along +Y to access 2x M1.6 tip screws.",
            "Cast elastomer primary (Shore 40A-60A); 0.25 mm bead stretch unproven in FDM TPU95A.",
        )
    if low == "plate_thumb_ip_shell":
        return (
            "SOFT_TPU_BONDED_CAP",
            True,
            False,
            "Soft TPU95A clearance cap on two trial tape strips (about 10 mm2) on the roof of thumb_ip_tip, one each side of the screws.",
            "External TPU95A or cast elastomer only (NOT PETG, NOT ACE Pro); pull-test a strip coupon first.",
        )
    if low.endswith("_nail"):
        return (
            "CLOSED_SEAT_BONDED",
            True,
            False,
            "Flush nail in a closed seat (0.14 mm under the crown, 0.02 mm at the finger nail wings, 0.08 mm around); one centre strip, cuticle first, cup off the hand.",
            "Option C fingertips are longer, so older nail slices are not credited. Fresh Linux slice required.",
        )
    if low.endswith("_spread_cap"):
        return (
            "BONDED_LAND_PETAL",
            True,
            False,
            "Swept knuckle petal bonded on spread rotor flange + MCP can (136 mm2 land, 0.14 mm tape); nothing snaps.",
            "Unpowered lab trial only; peel strength & motor-can heat unmeasured — pull-test coupon before powered use.",
        )
    if low.endswith("_mcp_back") or low.endswith("_pip_back") or low == "plate_thumb_mcp_back":
        return (
            "BONDED_LAND_SADDLE",
            True,
            False,
            "Swept dorsal panel saddling next drive (85-370 mm2 land, 0.14 mm tape); covers dorsal ear screws — peel to service drive.",
            "Unpowered lab trial only; nothing snaps; peel strength & motor-can heating unmeasured.",
        )
    if name not in MCP_PADS:
        raise ValueError(f"{name} is not part of the Option C Plate cover")
    return (
        "BONDED_LAND_SMALL_PAD",
        True,
        False,
        "Small palmar pad (thumb 55, little 43, other fingers 141-214 mm2 land, 0.14 mm tape); peel to service drive.",
        "Unpowered lab trial only; 43-55 mm2 pads have high peel-risk — pull-test coupon first.",
    )


def qualify_part(
    name: str,
    link: str,
    material: str,
    mesh_local: trimesh.Trimesh,
    meta: dict[str, Any],
) -> PartQualification:
    """Run full geometry-driven qualification for one Plate cover part."""
    stock_group = classify_stock_group(name, material)
    stock = STOCK_PROFILES[stock_group]
    ace_ok = bool(stock["ace_pro_compatible"])

    evals = [evaluate_orientation(mesh_local, name, *cand) for cand in CANDIDATE_ORIENTATIONS]
    best = min(evals, key=lambda e: e.score)

    T_bed = np.array(best.bed_from_local_4x4, dtype=np.float64)
    mesh_bed = mesh_local.copy()
    mesh_bed.apply_transform(T_bed)

    comps = len(mesh_bed.split(only_watertight=False))
    euler = int(mesh_bed.euler_number)
    genus = (2 - euler) // 2 if mesh_bed.is_watertight and comps == 1 else -1
    through_holes = max(0, genus)
    wall = measure_wall_3d(mesh_bed)
    outline = extract_xy_outline(mesh_bed)
    normals_sum = _summarize_face_normals(mesh_bed)
    tail_probe = _probe_keeper_tails(mesh_bed, name)

    tiny_flag = bool(wall["p02"] < 0.40 or wall["min"] < 0.34)
    bridge_flag = bool(best.max_bridge_span_mm > 5.0)
    ret_mode, uses_psa, has_snap, tool_note, open_note = audit_retention(name, meta)

    mold_rec = stock_group == "elastomer_fingertip_cup"
    if mold_rec:
        adhesion = "Cast mold primary; if direct TPU95A trial: 5 mm brim"
        support = "Cast elastomer in printed 2-part mold (qualification/production_tip); supplemental STL for direct-FDM viability test only"
    elif name in PALM_PARTS:
        adhesion = "8 mm outer brim" if name == "plate_palm" else "No brim"
        support = "Designed support-free, confirm in the new slice"
    else:
        if best.bed_contact_mm2 < 3.0 or best.stability_ratio > 5.5:
            adhesion = "5 mm outer brim"
        elif best.bed_contact_mm2 < 15.0 or best.stability_ratio > 2.8:
            adhesion = "3 mm outer brim"
        else:
            adhesion = "Skirt only (or 2 mm brim optional)"

        if best.overhang_gt45_mm2 <= 10.0 and not bridge_flag:
            support = "None (support-free)"
        elif not best.cosmetic_support_risk:
            support = "Tree support (buildplate only, interior non-cosmetic face, top Z 0.20 mm)"
        else:
            support = "Tree support (caution: touches cosmetic face — orient crown-up or refine)"

    holds: list[str] = []
    if not mesh_bed.is_watertight or comps != 1:
        holds.append(f"non_manifold_or_multi_body(wt={mesh_bed.is_watertight},comp={comps})")

    if stock_group != "elastomer_fingertip_cup":
        holds.append(RESLICE_HOLD)
    holds.append(WIRE_HOLD)
    if name in PALM_PARTS:
        holds.append("fit_lip_strength_and_screw_torque_untested" if stock_group != "tpu_grip_pad" else "tpu_not_ace_pro_compatible")
        verdict = "RESLICE_PALM_COVER"
        trial_cat = "held_palm_cover_geometry"
        holds.append("withheld_8b_palm_covers")
        send_now = False
    elif stock_group == "elastomer_fingertip_cup":
        holds.append("cast_elastomer_primary_0.25mm_bead_stretch_unproven_in_tpu95a")
        holds.append("tpu_not_ace_pro_compatible")
        if name != "plate_little_dip_cup":
            holds.append(CURL_HOLD)
        else:
            holds.append("nominal_little_cup_not_the_a2_mold_trial")
        verdict = "HOLD_CAST_MOLD"
        trial_cat = "molded_primary_supplemental_fdm_trial"
        send_now = False
    elif stock_group == "tpu95a_thumb_cap":
        holds.append("withheld_8d_thumb_trial")
        holds.append("soft_tpu95a_clearance_body_not_petg_not_ace_pro")
        holds.append("two_strip_bond_about_10mm2_peel_untested")
        verdict = "SUPPLEMENTAL_EXTERNAL_TPU95A_TRIAL"
        trial_cat = "unpowered_lab_external_tpu95a_trial"
        send_now = False
    elif stock_group == "petg_satin_nail":
        holds.append("nail_bond_and_seat_fit_untested")
        if tiny_flag:
            holds.append(f"thin_nail_edge_p02={wall['p02']}mm_check_arachne_65pct_on_linux")
        verdict = "SEND_LINUX_NEW_NAIL_TRIAL"
        trial_cat = "unpowered_lab_trial_petg_satin"
        send_now = name != "plate_thumb_ip_nail"
        if not send_now:
            verdict = "HOLD_THUMB_NAIL"
            trial_cat = "held_thumb_nail_geometry"
            holds.append("withheld_8d_thumb_trial")
    else:
        holds.append("unpowered_lab_trial_bonded_land_peel_and_heat_untested")
        if best.overhang_gt45_mm2 > 15.0:
            holds.append(f"interior_overhang_{best.overhang_gt45_mm2:.0f}mm2_needs_tree_support")
        if bridge_flag:
            holds.append(f"bridge_span_{best.max_bridge_span_mm:.1f}mm")
        if tiny_flag:
            holds.append(f"thin_feature_p02={wall['p02']}mm")
        verdict = "SEND_LINUX_NEW_PANEL_TRIAL"
        trial_cat = "unpowered_lab_trial_petg_white"
        send_now = True

    return PartQualification(
        name=name,
        link=link,
        stock_group=stock_group,
        ace_pro_compatible=ace_ok,
        material_raw=material,
        volume_mm3=round(float(mesh_bed.volume), 2),
        watertight=bool(mesh_bed.is_watertight),
        components=int(comps),
        genus=int(genus),
        through_holes_est=through_holes,
        wall_3d_mm=wall,
        tiny_feature_flag=tiny_flag,
        bridge_flag=bridge_flag,
        keeper_tail_probe=tail_probe,
        face_normals_summary=normals_sum,
        retention_mode=ret_mode,
        uses_psa_tape=uses_psa,
        living_snap_present=has_snap,
        attachment_tooling_note=tool_note,
        open_check_note=open_note,
        selected_orientation=asdict(best),
        bed_adhesion=adhesion,
        support_strategy=support,
        mold_recommended=mold_rec,
        verdict=verdict,
        trial_category=trial_cat,
        send_to_linux_now=send_now,
        palm_cover=name in PALM_PARTS,
        hold_reasons=holds,
        xy_outline_mm=outline,
    )
