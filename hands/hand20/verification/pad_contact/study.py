"""Core geometric stack, platen-indentation, control-shape, and convergence engine.

All lengths in mm, areas in mm^2, in the distal link's local frame (+Y distal tip,
-Z palmar, +Z dorsal, +X toward drive rotor). Purely geometric — never infers
elastomer modulus, contact force, or structural strength.
"""

from __future__ import annotations

import csv
import hashlib
import json
import math
from pathlib import Path
from typing import Any

import numpy as np
import trimesh
from shapely.geometry import Polygon
from shapely.ops import unary_union

DIGITS = ("index", "middle", "ring", "little", "thumb")
INDENT_STEPS_MM = (0.0, 0.1, 0.25, 0.5, 0.75, 1.0, 1.25, 1.5, 2.0)

# Outward contact normals in distal link-local frame (+Y tip, -Z palmar, +Z dorsal, +X rotor side)
USE_DIRECTIONS: dict[str, tuple[float, float, float]] = {
    "palmar_pad_first": (0.0, 0.0, -1.0),
    "oblique_pad_tip_45": (0.0, math.sqrt(0.5), -math.sqrt(0.5)),
    "tip_edge": (0.0, 1.0, 0.0),
    "lateral_pinch_radial_neg_x": (-1.0, 0.0, 0.0),
    "lateral_pinch_ulnar_pos_x": (1.0, 0.0, 0.0),
}


def _unit(v) -> np.ndarray:
    a = np.asarray(v, dtype=float)
    n = float(np.linalg.norm(a))
    if n < 1e-12:
        raise ValueError("zero vector")
    return a / n


def _basis_from_normal(n_out: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Return two orthonormal tangent vectors (u, v) perpendicular to n_out."""
    ref = np.array([1.0, 0.0, 0.0]) if abs(n_out[0]) < 0.9 else np.array([0.0, 1.0, 0.0])
    u = _unit(np.cross(n_out, ref))
    v = _unit(np.cross(n_out, u))
    return u, v


def classify_distal_part(part: dict[str, Any]) -> str:
    """Classify a non-reference distal link part into physical contact roles."""
    name = part["name"]
    mat = part["material"].lower()
    if any(k in mat for k in ("tpu", "polyurethane", "elastomer")) or name.endswith(("_dip_cup", "_ip_pad")):
        return "soft_pad"
    if "nail" in name:
        return "nail_rim"
    if name.endswith(("_dip_tip", "_ip_tip", "_ip_shell")) or "tip_screw" in name:
        return "backing_core"
    return "metal_structure"


def load_distal_meshes(export_dir: Path, digit: str) -> dict[str, Any]:
    """Load and verify all non-reference distal-link STLs for one digit."""
    manifest = json.loads((export_dir / "manifest.json").read_text())
    link = "thumb_ip" if digit == "thumb" else f"{digit}_dip"
    rows = [p for p in manifest["parts"] if p["link"] == link and p["process"] != "reference"]
    if not rows:
        raise ValueError(f"No non-reference parts found for {link} in {export_dir}")

    parts_by_role: dict[str, list[tuple[dict[str, Any], trimesh.Trimesh]]] = {
        "soft_pad": [],
        "nail_rim": [],
        "backing_core": [],
        "metal_structure": [],
    }
    for p in rows:
        stl_path = export_dir / p["stl"]
        actual_sha = hashlib.sha256(stl_path.read_bytes()).hexdigest()
        if actual_sha != p["stl_sha256"]:
            raise ValueError(f"{p['name']}: STL SHA-256 mismatch")
        mesh = trimesh.load(stl_path, force="mesh", process=True)
        if not isinstance(mesh, trimesh.Trimesh) or len(mesh.faces) == 0:
            raise ValueError(f"{p['name']}: invalid mesh")
        role = classify_distal_part(p)
        parts_by_role[role].append((p, mesh))

    if len(parts_by_role["soft_pad"]) != 1:
        raise ValueError(
            f"{link}: expected exactly 1 soft pad mesh, got {[p['name'] for p, _ in parts_by_role['soft_pad']]}"
        )
    return {
        "digit": digit,
        "link": link,
        "manifest_skeleton_sha256": manifest.get("skeleton_sha256"),
        "parts_by_role": parts_by_role,
    }


def _ray_hits(mesh: trimesh.Trimesh, origin: np.ndarray, direction: np.ndarray) -> np.ndarray:
    """Exact vectorized Moller-Trumbore ray-triangle intersection (zero rtree dependency)."""
    tris = mesh.triangles  # (N, 3, 3)
    v0 = tris[:, 0]
    e1 = tris[:, 1] - v0
    e2 = tris[:, 2] - v0
    h = np.cross(direction, e2)
    a = np.einsum("ij,ij->i", e1, h)
    valid = np.abs(a) > 1e-12
    if not np.any(valid):
        return np.array([], dtype=float)
    f = 1.0 / a[valid]
    s = origin - v0[valid]
    u = f * np.einsum("ij,ij->i", s, h[valid])
    m1 = (u >= -1e-7) & (u <= 1.0 + 1e-7)
    if not np.any(m1):
        return np.array([], dtype=float)
    q = np.cross(s[m1], e1[valid][m1])
    v = f[m1] * np.einsum("ij,j->i", q, direction)
    m2 = (v >= -1e-7) & (u[m1] + v <= 1.0 + 1e-7)
    if not np.any(m2):
        return np.array([], dtype=float)
    t = f[m1][m2] * np.einsum("ij,ij->i", e2[valid][m1][m2], q[m2])
    t = t[t >= 1e-6]
    return np.sort(t)


def measure_inward_stack(
    p_surface: np.ndarray,
    n_in: np.ndarray,
    soft_mesh: trimesh.Trimesh,
    rigid_named_meshes: list[tuple[str, str, trimesh.Trimesh]],
) -> dict[str, Any]:
    """Measure exact geometric layer stack along inward ray from outer soft surface.

    Distinguishes soft wall thickness, internal seating gap/void, and hidden
    rigid support substrate inside a hollow cup (never mistaking a rigid core
    inside a hollow mesh for open free space).
    """
    n_in = _unit(n_in)
    # Offset slightly outside so entry is clean, then subtract offset
    eps = 0.05
    orig = p_surface - eps * n_in
    soft_ts = _ray_hits(soft_mesh, orig, n_in) - eps
    soft_ts = soft_ts[soft_ts >= -1e-4]
    # Remove near-duplicate hits (shared triangle edges)
    dedup_soft = []
    for t in soft_ts:
        if not dedup_soft or abs(t - dedup_soft[-1]) > 1e-3:
            dedup_soft.append(float(max(0.0, t)))

    if len(dedup_soft) >= 2:
        soft_wall_mm = dedup_soft[1] - dedup_soft[0]
        soft_exit_mm = dedup_soft[1]
    elif len(dedup_soft) == 1:
        soft_wall_mm = dedup_soft[0]
        soft_exit_mm = dedup_soft[0]
    else:
        soft_wall_mm = 0.0
        soft_exit_mm = 0.0

    # Find nearest rigid substrate hit along the SAME inward ray
    nearest_t = math.inf
    nearest_part = None
    nearest_role = None
    all_rigid_hits = []
    for role, name, rmesh in rigid_named_meshes:
        rts = _ray_hits(rmesh, orig, n_in) - eps
        rts = rts[rts >= -1e-4]
        if len(rts) > 0:
            t0 = float(max(0.0, rts[0]))
            all_rigid_hits.append((t0, role, name))
            if t0 < nearest_t:
                nearest_t = t0
                nearest_part = name
                nearest_role = role

    if not math.isfinite(nearest_t):
        return {
            "soft_wall_mm": round(soft_wall_mm, 4),
            "seating_gap_mm": None,
            "total_to_rigid_mm": None,
            "substrate_status": "open_overhang_no_backing_on_ray",
            "substrate_part": None,
            "substrate_role": None,
            "conservative_hard_stop_mm": round(soft_wall_mm, 4),
            "fifty_pct_strain_mm": round(0.5 * soft_wall_mm, 4),
        }

    if nearest_t <= soft_exit_mm + 0.02:
        # Soft pad directly contacts/bonds to rigid substrate (or slightly overlaps CAD)
        eff_soft = min(soft_wall_mm, nearest_t)
        return {
            "soft_wall_mm": round(soft_wall_mm, 4),
            "seating_gap_mm": 0.0,
            "total_to_rigid_mm": round(nearest_t, 4),
            "substrate_status": "direct_backing",
            "substrate_part": nearest_part,
            "substrate_role": nearest_role,
            "conservative_hard_stop_mm": round(eff_soft, 4),
            "fifty_pct_strain_mm": round(0.5 * eff_soft, 4),
        }

    gap = nearest_t - soft_exit_mm
    return {
        "soft_wall_mm": round(soft_wall_mm, 4),
        "seating_gap_mm": round(gap, 4),
        "total_to_rigid_mm": round(nearest_t, 4),
        "substrate_status": "hollow_seating_gap_to_substrate",
        "substrate_part": nearest_part,
        "substrate_role": nearest_role,
        # Conservative hard stop counts soft wall compression (gap closes easily first;
        # total travel before rigid bottom-out = soft_wall + gap).
        "conservative_hard_stop_mm": round(soft_wall_mm, 4),
        "total_travel_incl_gap_mm": round(nearest_t, 4),
        "fifty_pct_strain_mm": round(0.5 * soft_wall_mm, 4),
    }


def _slice_areas_at_plane(
    mesh: trimesh.Trimesh,
    plane_origin: np.ndarray,
    plane_normal: np.ndarray,
) -> tuple[float, float]:
    """Return (solid_ring_area_mm2, outer_footprint_area_mm2) of mesh sliced by plane.

    Uses shapely directly on planar.polygons_closed (no rtree dependency).
    Symmetric difference of closed contours gives exact odd-even solid ring area;
    unary_union gives exact outer footprint area (filling interior cavities).
    """
    section = mesh.section(plane_origin=plane_origin, plane_normal=plane_normal)
    if section is None:
        return 0.0, 0.0
    try:
        planar, _ = section.to_2D()
    except Exception:
        return 0.0, 0.0
    raw = [p for p in planar.polygons_closed if p is not None and p.area > 1e-6]
    polys = [p if p.is_valid else p.buffer(0) for p in raw]
    polys = [p for p in polys if not p.is_empty and p.area > 1e-6]
    if not polys:
        return 0.0, 0.0
    outer_area = float(unary_union(polys).area)
    solid_geom = polys[0]
    for p in polys[1:]:
        solid_geom = solid_geom.symmetric_difference(p)
    solid_area = float(solid_geom.area)
    return solid_area, outer_area


def _max_extent_along(mesh: trimesh.Trimesh, n_out: np.ndarray, mask: np.ndarray | None = None) -> float:
    verts = mesh.vertices if mask is None else mesh.vertices[mask]
    if len(verts) == 0:
        return -math.inf
    return float(np.max(verts @ n_out))


def analyze_use_location(
    soft_mesh: trimesh.Trimesh,
    parts_by_role: dict[str, list[tuple[dict[str, Any], trimesh.Trimesh]]],
    direction_name: str,
    n_out_raw: tuple[float, float, float],
    indent_steps: tuple[float, ...] = INDENT_STEPS_MM,
) -> dict[str, Any]:
    """Analyze one contact direction: apex stack, 5-point neighborhood stack, and platen indentation sweep."""
    n_out = _unit(n_out_raw)
    u, v = _basis_from_normal(n_out)

    # Initial touching point on soft pad along n_out
    proj_soft = soft_mesh.vertices @ n_out
    s_pad_max = float(np.max(proj_soft))
    # Average top vertices within 0.02 mm of maximum for stable crest point
    crest_verts = soft_mesh.vertices[proj_soft >= s_pad_max - 0.02]
    p_crest = np.mean(crest_verts, axis=0)
    # Snap p_crest exactly onto soft surface along -n_out
    snap_orig = p_crest + 2.0 * n_out
    snap_ts = _ray_hits(soft_mesh, snap_orig, -n_out)
    if len(snap_ts) > 0:
        p_crest = snap_orig + snap_ts[0] * (-n_out)
        s_pad_max = float(p_crest @ n_out)

    rigid_named = [
        (role, p["name"], m)
        for role in ("backing_core", "nail_rim", "metal_structure")
        for p, m in parts_by_role[role]
    ]

    # Measure stack at crest + 4 small tangent offsets (+/- 1.5 mm) to capture local variation
    crest_stack = measure_inward_stack(p_crest, -n_out, soft_mesh, rigid_named)
    patch_walls = []
    patch_gaps = []
    for du, dv in ((0.0, 0.0), (1.5, 0.0), (-1.5, 0.0), (0.0, 1.5), (0.0, -1.5)):
        probe_start = p_crest + du * u + dv * v + 5.0 * n_out
        pts = _ray_hits(soft_mesh, probe_start, -n_out)
        if len(pts) > 0:
            ps = probe_start + pts[0] * (-n_out)
            st = measure_inward_stack(ps, -n_out, soft_mesh, rigid_named)
            if st["soft_wall_mm"] > 0:
                patch_walls.append(st["soft_wall_mm"])
            if st["seating_gap_mm"] is not None:
                patch_gaps.append(st["seating_gap_mm"])

    # Rigid onset depths delta = s_pad_max - s_rigid_max (negative => rigid part ALREADY overhangs pad!)
    # Distinguish:
    #   (a) Global full-link flat platen (includes proximal joint metal root!)
    #   (b) Distal pad-zone (y >= soft_y_min - 0.5 mm, excludes proximal joint barrel)
    soft_y_min = float(soft_mesh.bounds[0][1])

    def role_onset(role: str, distal_only: bool = False) -> tuple[float | None, str | None]:
        best_s = -math.inf
        best_name = None
        for p, m in parts_by_role[role]:
            mask = (m.vertices[:, 1] >= soft_y_min - 0.5) if distal_only else None
            s_max = _max_extent_along(m, n_out, mask=mask)
            if s_max > best_s:
                best_s = s_max
                best_name = p["name"]
        if not math.isfinite(best_s):
            return None, None
        return round(s_pad_max - best_s, 4), best_name

    d_nail, nail_part = role_onset("nail_rim", distal_only=False)
    d_back, back_part = role_onset("backing_core", distal_only=False)
    d_metal_global, metal_global_part = role_onset("metal_structure", distal_only=False)
    d_metal_distal, metal_distal_part = role_onset("metal_structure", distal_only=True)

    # First rigid limiter in distal pad zone vs global full-link platen
    distal_candidates = [
        (d, role, name)
        for d, role, name in (
            (d_nail, "nail_rim", nail_part),
            (d_back, "backing_core", back_part),
            (d_metal_distal, "metal_structure_distal", metal_distal_part),
        )
        if d is not None
    ]
    distal_first = min(distal_candidates, key=lambda x: x[0]) if distal_candidates else (None, None, None)

    global_candidates = [
        *distal_candidates,
        *(([(d_metal_global, "metal_structure_global", metal_global_part)]) if d_metal_global is not None else []),
    ]
    global_first = min(global_candidates, key=lambda x: x[0]) if global_candidates else (None, None, None)

    # Useful soft-only indentation window (distal pad zone):
    # bounded by min(soft_wall hard stop, first distal rigid surface reaching platen)
    hard_stop = crest_stack["conservative_hard_stop_mm"]
    distal_rigid_limit = distal_first[0] if distal_first[0] is not None else math.inf
    useful_soft_only = round(max(0.0, min(hard_stop, distal_rigid_limit)), 4)

    # Platen indentation sweep
    sweep = []
    for delta in indent_steps:
        plane_orig = (s_pad_max - delta) * n_out
        solid_area, outer_area = _slice_areas_at_plane(soft_mesh, plane_orig, n_out)
        # Clearances to platen at this delta (<= 0 means rigid contact!)
        c_nail = round(d_nail - delta, 4) if d_nail is not None else None
        c_back = round(d_back - delta, 4) if d_back is not None else None
        c_metal_distal = round(d_metal_distal - delta, 4) if d_metal_distal is not None else None
        c_metal_global = round(d_metal_global - delta, 4) if d_metal_global is not None else None
        sweep.append(
            {
                "indent_mm": delta,
                "soft_slice_solid_area_mm2": round(solid_area, 3),
                "soft_outer_footprint_area_mm2": round(outer_area, 3),
                "nail_clearance_mm": c_nail,
                "backing_clearance_mm": c_back,
                "metal_distal_clearance_mm": c_metal_distal,
                "metal_global_clearance_mm": c_metal_global,
                "genuine_soft_only_distal": bool(
                    delta <= hard_stop + 1e-9
                    and (c_nail is None or c_nail > 0.0)
                    and (c_back is None or c_back > 0.0)
                    and (c_metal_distal is None or c_metal_distal > 0.0)
                ),
                "simultaneous_global_metal_contact": bool(
                    c_metal_global is not None and c_metal_global <= 0.0
                ),
            }
        )

    return {
        "direction": direction_name,
        "normal_out": [round(float(x), 6) for x in n_out],
        "crest_point_mm": [round(float(x), 4) for x in p_crest],
        "crest_stack": crest_stack,
        "patch_soft_wall_min_max_mm": (
            [round(min(patch_walls), 4), round(max(patch_walls), 4)] if patch_walls else None
        ),
        "patch_seating_gap_min_max_mm": (
            [round(min(patch_gaps), 4), round(max(patch_gaps), 4)] if patch_gaps else None
        ),
        "rigid_onset_mm": {
            "nail_rim": {"delta_mm": d_nail, "part": nail_part},
            "backing_core": {"delta_mm": d_back, "part": back_part},
            "metal_structure_distal": {"delta_mm": d_metal_distal, "part": metal_distal_part},
            "metal_structure_global": {"delta_mm": d_metal_global, "part": metal_global_part},
        },
        "first_distal_rigid_limiter": {
            "delta_mm": distal_first[0],
            "role": distal_first[1],
            "part": distal_first[2],
        },
        "first_global_rigid_limiter": {
            "delta_mm": global_first[0],
            "role": global_first[1],
            "part": global_first[2],
        },
        "useful_soft_only_window_distal_mm": useful_soft_only,
        "sweep": sweep,
    }


def analyze_digit(export_dir: Path, digit: str) -> dict[str, Any]:
    """Run full stack & indentation analysis for one digit across all use directions."""
    data = load_distal_meshes(export_dir, digit)
    soft_part, soft_mesh = data["parts_by_role"]["soft_pad"][0]
    locations = {}
    for dname, n_vec in USE_DIRECTIONS.items():
        locations[dname] = analyze_use_location(soft_mesh, data["parts_by_role"], dname, n_vec)
    return {
        "digit": digit,
        "link": data["link"],
        "soft_pad_part": soft_part["name"],
        "soft_pad_material": soft_part["material"],
        "soft_pad_watertight": bool(soft_mesh.is_watertight),
        "soft_pad_triangles": int(len(soft_mesh.faces)),
        "rigid_parts": {
            role: [p["name"] for p, _ in plist]
            for role, plist in data["parts_by_role"].items()
            if role != "soft_pad"
        },
        "locations": locations,
    }


def run_control_shapes() -> dict[str, Any]:
    """Validate ray-stack and platen-area engine against exact analytical control shapes."""
    # Control 1: Hollow soft sphere (R_out=10, R_in=8 => exact wall=2.0 mm)
    # around rigid inner sphere (R_core=7.7 => exact seating gap=0.30 mm, total=2.30 mm)
    # plus rigid dorsal nail box reaching y=+9.0 mm (exact nail onset along +Y = 1.00 mm).
    outer = trimesh.creation.icosphere(subdivisions=4, radius=10.0)
    inner = trimesh.creation.icosphere(subdivisions=4, radius=8.0)
    inner.invert()
    hollow_soft = trimesh.util.concatenate([outer, inner])
    rigid_core = trimesh.creation.icosphere(subdivisions=4, radius=7.7)
    rigid_nail = trimesh.creation.box(extents=[4.0, 4.0, 2.0])
    rigid_nail.apply_translation([0.0, 7.0, 9.5])  # y in [5, 9], z in [8.5, 10.5]

    parts_by_role = {
        "soft_pad": [({"name": "ctrl_soft", "material": "TPU"}, hollow_soft)],
        "backing_core": [({"name": "ctrl_core", "material": "PETG"}, rigid_core)],
        "nail_rim": [({"name": "ctrl_nail", "material": "PETG"}, rigid_nail)],
        "metal_structure": [],
    }
    res_palmar = analyze_use_location(hollow_soft, parts_by_role, "palmar", (0.0, 0.0, -1.0))
    res_tip = analyze_use_location(hollow_soft, parts_by_role, "tip", (0.0, 1.0, 0.0))

    # Analytical circle area at delta=0.5 mm on R=10 sphere: pi*(2*10*0.5 - 0.5^2) = 9.75*pi
    exact_area_05 = math.pi * (2.0 * 10.0 * 0.5 - 0.5**2)
    got_area_05 = next(r["soft_outer_footprint_area_mm2"] for r in res_palmar["sweep"] if r["indent_mm"] == 0.5)
    area_rel_err = abs(got_area_05 - exact_area_05) / exact_area_05

    wall_err = abs(res_palmar["crest_stack"]["soft_wall_mm"] - 2.0)
    gap_err = abs(res_palmar["crest_stack"]["seating_gap_mm"] - 0.3)
    nail_err = abs(res_tip["rigid_onset_mm"]["nail_rim"]["delta_mm"] - 1.0)

    passed = wall_err < 0.05 and gap_err < 0.05 and nail_err < 0.05 and area_rel_err < 0.03
    return {
        "passed": passed,
        "hollow_sphere_wall_mm": {"expected": 2.0, "measured": res_palmar["crest_stack"]["soft_wall_mm"], "err_mm": round(wall_err, 5)},
        "hidden_core_seating_gap_mm": {"expected": 0.3, "measured": res_palmar["crest_stack"]["seating_gap_mm"], "err_mm": round(gap_err, 5)},
        "nail_onset_tip_mm": {"expected": 1.0, "measured": res_tip["rigid_onset_mm"]["nail_rim"]["delta_mm"], "err_mm": round(nail_err, 5)},
        "platen_area_at_0_5mm": {"expected_mm2": round(exact_area_05, 3), "measured_mm2": got_area_05, "rel_err": round(area_rel_err, 5)},
    }


def run_mesh_convergence(export_dir: Path, digits: tuple[str, ...] = ("middle", "thumb")) -> dict[str, Any]:
    """Compare native STL vs 1-level midpoint-subdivided STL (4x faces) to verify tessellation convergence."""
    out = {}
    for digit in digits:
        data = load_distal_meshes(export_dir, digit)
        _, soft_native = data["parts_by_role"]["soft_pad"][0]
        soft_fine = soft_native.subdivide()

        native_res = analyze_use_location(soft_native, data["parts_by_role"], "palmar_pad_first", (0.0, 0.0, -1.0))
        fine_roles = {**data["parts_by_role"], "soft_pad": [(data["parts_by_role"]["soft_pad"][0][0], soft_fine)]}
        fine_res = analyze_use_location(soft_fine, fine_roles, "palmar_pad_first", (0.0, 0.0, -1.0))

        a_nat = next(r["soft_outer_footprint_area_mm2"] for r in native_res["sweep"] if r["indent_mm"] == 0.5)
        a_fin = next(r["soft_outer_footprint_area_mm2"] for r in fine_res["sweep"] if r["indent_mm"] == 0.5)
        wall_diff = abs(native_res["crest_stack"]["soft_wall_mm"] - fine_res["crest_stack"]["soft_wall_mm"])
        area_rel = abs(a_nat - a_fin) / max(a_fin, 1e-6)
        out[digit] = {
            "native_tris": int(len(soft_native.faces)),
            "subdivided_tris": int(len(soft_fine.faces)),
            "wall_native_mm": native_res["crest_stack"]["soft_wall_mm"],
            "wall_fine_mm": fine_res["crest_stack"]["soft_wall_mm"],
            "wall_diff_mm": round(wall_diff, 5),
            "area_0_5mm_native_mm2": a_nat,
            "area_0_5mm_fine_mm2": a_fin,
            "area_rel_diff": round(area_rel, 5),
            "converged": wall_diff < 0.02 and area_rel < 0.02,
        }
    return out


def run_study(
    export_dir: str | Path,
    out_dir: str | Path,
    *,
    digits: tuple[str, ...] = DIGITS,
) -> dict[str, Any]:
    """Run full geometric pad-contact study, control shapes, convergence, and write JSON/CSV outputs."""
    export_dir = Path(export_dir).resolve()
    out_dir = Path(out_dir).resolve()
    out_dir.mkdir(parents=True, exist_ok=True)

    manifest = json.loads((export_dir / "manifest.json").read_text())
    controls = run_control_shapes()
    convergence = run_mesh_convergence(export_dir, digits=("middle", "thumb"))
    digit_results = {d: analyze_digit(export_dir, d) for d in digits}

    summary = {
        "schema": "hand20.pad_contact_study.v1",
        "source_variant": manifest.get("variant"),
        "source_skeleton_sha256": manifest.get("skeleton_sha256"),
        "source_manifest_sha256": hashlib.sha256((export_dir / "manifest.json").read_bytes()).hexdigest(),
        "note": (
            "Purely geometric indentation and stack analysis on validated neutral STL layers. "
            "Elastomer modulus, friction, bond strength, and contact forces are NOT assumed or claimed."
        ),
        "control_shapes": controls,
        "mesh_convergence": convergence,
        "digits": digit_results,
    }
    (out_dir / "pad_contact_study.json").write_text(json.dumps(summary, indent=2) + "\n")

    # Flat CSV summary table (one row per digit x use_direction)
    rows = []
    for d, dres in digit_results.items():
        for loc_name, loc in dres["locations"].items():
            st = loc["crest_stack"]
            a05 = next(r["soft_outer_footprint_area_mm2"] for r in loc["sweep"] if r["indent_mm"] == 0.5)
            a10 = next(r["soft_outer_footprint_area_mm2"] for r in loc["sweep"] if r["indent_mm"] == 1.0)
            rows.append(
                {
                    "digit": d,
                    "direction": loc_name,
                    "soft_pad": dres["soft_pad_part"],
                    "soft_wall_mm": st["soft_wall_mm"],
                    "seating_gap_mm": st["seating_gap_mm"],
                    "total_to_rigid_mm": st["total_to_rigid_mm"],
                    "substrate_status": st["substrate_status"],
                    "substrate_part": st["substrate_part"],
                    "fifty_pct_strain_mm": st["fifty_pct_strain_mm"],
                    "nail_onset_mm": loc["rigid_onset_mm"]["nail_rim"]["delta_mm"],
                    "backing_onset_mm": loc["rigid_onset_mm"]["backing_core"]["delta_mm"],
                    "metal_distal_onset_mm": loc["rigid_onset_mm"]["metal_structure_distal"]["delta_mm"],
                    "metal_global_onset_mm": loc["rigid_onset_mm"]["metal_structure_global"]["delta_mm"],
                    "first_distal_limiter": loc["first_distal_rigid_limiter"]["role"],
                    "useful_soft_only_distal_mm": loc["useful_soft_only_window_distal_mm"],
                    "footprint_area_0_5mm_mm2": a05,
                    "footprint_area_1_0mm_mm2": a10,
                }
            )
    with (out_dir / "pad_contact_summary.csv").open("w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()), lineterminator="\n")
        w.writeheader()
        w.writerows(rows)

    return summary
