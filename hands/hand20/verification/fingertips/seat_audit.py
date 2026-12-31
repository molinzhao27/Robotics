"""Nail-pocket floor continuity & through-window audit for HAND20 Slim Plate covers.

Portable QA module: audits whether each finger + thumb elastomer cup/shell has
a continuous load-bearing floor under the nail pocket or a true through-window,
WITHOUT counting the PETG nail as structural wall.

Run from hands/hand20:
  python -m verification.fingertips.seat_audit --export-dir <EXPORT> --out <OUT>
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import numpy as np
import trimesh

DIGITS = ("index", "middle", "ring", "little", "thumb")
GRID_STEP_MM = 0.15
TOL_MM = 0.10
SLIP_MM = 0.15
CAST_MIN_MM = 0.40
FDM_MIN_MM = 0.85


def _ray_hits_z(mesh: trimesh.Trimesh, xy: np.ndarray, z_start: float, direction: float) -> tuple[np.ndarray, np.ndarray]:
    """Cast vertical rays at xy (N, 2) from z_start along (0, 0, direction).
    Returns (hit_mask (N,), z_hit (N,) with NaN on miss).
    """
    n = len(xy)
    origins = np.column_stack([xy[:, 0], xy[:, 1], np.full(n, z_start, dtype=np.float64)])
    dirs = np.tile(np.array([[0.0, 0.0, direction]], dtype=np.float64), (n, 1))
    locs, ray_idx, _ = mesh.ray.intersects_location(origins, dirs, multiple_hits=False)
    hit = np.zeros(n, dtype=bool)
    z_out = np.full(n, np.nan, dtype=np.float64)
    if len(ray_idx):
        hit[ray_idx] = True
        z_out[ray_idx] = locs[:, 2]
    return hit, z_out


def audit_meshes(
    digit: str,
    cup_mesh: trimesh.Trimesh,
    nail_mesh: trimesh.Trimesh,
    core_mesh: trimesh.Trimesh,
    *,
    grid_step: float = GRID_STEP_MM,
    rim_width_mm: float = 0.80,
) -> dict:
    """Audit one digit's cup/shell floor under the nail pocket in drive-local mm (+Z dorsal UP).

    All wall measurements EXCLUDE the PETG nail and measure only the cup/shell solid
    between the nail underside and the inner cavity / hard core.
    """
    n_lo, n_hi = nail_mesh.bounds
    xs = np.arange(n_lo[0] + 0.5 * grid_step, n_hi[0], grid_step)
    ys = np.arange(n_lo[1] + 0.5 * grid_step, n_hi[1], grid_step)
    gx, gy = np.meshgrid(xs, ys)
    xy_all = np.column_stack([gx.ravel(), gy.ravel()])

    # 1. Identify exact nail XY footprint + nail dorsal/underside Z
    n_top_hit, n_top_z = _ray_hits_z(nail_mesh, xy_all, z_start=n_hi[2] + 5.0, direction=-1.0)
    n_bot_hit, n_bot_z = _ray_hits_z(nail_mesh, xy_all, z_start=n_lo[2] - 5.0, direction=+1.0)
    in_nail = n_top_hit & n_bot_hit & (n_top_z > n_bot_z + 0.05)

    xy = xy_all[in_nail]
    z_nail_top = n_top_z[in_nail]
    z_nail_bot = n_bot_z[in_nail]
    cell_area = grid_step * grid_step
    nail_area_mm2 = float(len(xy) * cell_area)

    # 2. Identify hard-core dorsal Z under each nail footprint point
    c_lo, c_hi = core_mesh.bounds
    core_hit, z_core_top = _ray_hits_z(core_mesh, xy, z_start=c_hi[2] + 5.0, direction=-1.0)

    # 3. Raycast ALL vertical intersections of the cup/shell (WITHOUT nail) at each (x, y)
    # A vertical segment inside the cup between z_core_top (or cavity bottom) and z_nail_top
    # tells us whether a continuous dorsal seat exists or if there is a true through-window!
    z_probe_hi = float(max(n_hi[2], cup_mesh.bounds[1, 2]) + 5.0)
    z_probe_lo = float(min(c_lo[2], cup_mesh.bounds[0, 2]) - 5.0)
    origins = np.column_stack([xy[:, 0], xy[:, 1], np.full(len(xy), z_probe_hi)])
    dirs = np.tile(np.array([[0.0, 0.0, -1.0]]), (len(xy), 1))
    locs, ridx, _ = cup_mesh.ray.intersects_location(origins, dirs, multiple_hits=True)

    # Group z-intersections per ray
    cup_z_lists: list[list[float]] = [[] for _ in range(len(xy))]
    for r, loc in zip(ridx, locs):
        cup_z_lists[int(r)].append(float(loc[2]))

    # Determine dorsal seat thickness (solid cup vertical span ABOVE core center / cavity midline)
    # For finger cups, palmar pad sits below Z = 0; dorsal seat sits above Z = 0 (or above z_core_top - 0.5).
    # For thumb dorsal-only shell, entire shell sits above Z = 3.0.
    z_cavity_mid = 3.0 if digit == "thumb" else 0.0
    dz_floor = np.zeros(len(xy), dtype=np.float64)
    z_seat_top = np.full(len(xy), np.nan, dtype=np.float64)
    z_seat_bot = np.full(len(xy), np.nan, dtype=np.float64)

    for i, zs in enumerate(cup_z_lists):
        if len(zs) < 2:
            continue
        zs_sorted = sorted(zs, reverse=True)  # top to bottom
        # Pair entry/exit intervals [z_hi, z_lo]
        for k in range(0, len(zs_sorted) - 1, 2):
            zhi, zlo = zs_sorted[k], zs_sorted[k + 1]
            # Dorsal seat interval must sit above the cavity midline (not the palmar pad!)
            # and its top must be at or below nail_top + 0.2
            z_ref = max(z_cavity_mid, float(z_core_top[i]) - 0.35) if core_hit[i] else z_cavity_mid
            if zhi >= z_ref:
                span = max(0.0, zhi - max(zlo, z_cavity_mid))
                if span > dz_floor[i]:
                    dz_floor[i] = span
                    z_seat_top[i] = zhi
                    z_seat_bot[i] = zlo

    # True 3D wall thickness at solid dorsal seat points:
    # Distance from each dorsal seat top point (x, y, z_seat_top) to the inner cavity / hard core
    # (and capped by vertical dz_floor so it never overestimates).
    solid_mask = dz_floor > 0.02
    window_mask = ~solid_mask

    # Compute 3D distance from seat top to core_mesh (minus 0.15 mm slip if cup has cavity)
    wall_3d = np.zeros(len(xy), dtype=np.float64)
    if np.any(solid_mask):
        top_pts = np.column_stack([xy[solid_mask, 0], xy[solid_mask, 1], z_seat_top[solid_mask]])
        # Measure exact 3D distance from seat_top to the cup's own inner-cavity triangles (facing -Z/inward)
        # approximated cleanly by min(dz_floor, distance to core - 0.15 slip) where core exists,
        # or dz_floor * cos(local slope) distally past core_end.
        _, d_to_core, _ = trimesh.proximity.closest_point(core_mesh, top_pts)
        # Where core is directly underneath, cavity is ~0.15 mm outside core
        d_eff = np.where(core_hit[solid_mask], np.maximum(0.0, d_to_core - SLIP_MM), dz_floor[solid_mask])
        wall_3d[solid_mask] = np.minimum(dz_floor[solid_mask], d_eff)

    # Partition nail footprint into center floor vs lateral retention rim (|x - x_edge| <= rim_width_mm)
    # Compute local nail half-width at each y row
    is_lateral_rim = np.zeros(len(xy), dtype=bool)
    for y_val in np.unique(xy[:, 1]):
        m = xy[:, 1] == y_val
        x_lo_r, x_hi_r = xy[m, 0].min(), xy[m, 0].max()
        is_lateral_rim[m] = (xy[m, 0] <= x_lo_r + rim_width_mm) | (xy[m, 0] >= x_hi_r - rim_width_mm)
    is_center = ~is_lateral_rim

    # Prior total_room comparison at the exact same (x, y) points (outer nail top to core)
    nail_top_pts = np.column_stack([xy[:, 0], xy[:, 1], z_nail_top])
    _, d_outer_to_core, _ = trimesh.proximity.closest_point(core_mesh, nail_top_pts)
    nail_local_t = z_nail_top - z_nail_bot

    # Window geometry & stats
    win_area_mm2 = float(window_mask.sum() * cell_area)
    win_center_area = float((window_mask & is_center).sum() * cell_area)
    win_rim_area = float((window_mask & is_lateral_rim).sum() * cell_area)
    win_bbox = None
    if np.any(window_mask):
        wpts = xy[window_mask]
        wz = z_nail_bot[window_mask]
        win_bbox = {
            "x_mm": [round(float(wpts[:, 0].min()), 2), round(float(wpts[:, 0].max()), 2)],
            "y_mm": [round(float(wpts[:, 1].min()), 2), round(float(wpts[:, 1].max()), 2)],
            "z_nail_bot_mm": [round(float(wz.min()), 2), round(float(wz.max()), 2)],
        }

    def _stats(arr: np.ndarray) -> dict:
        if len(arr) == 0:
            return {"count": 0, "min": None, "p05": None, "p10": None, "median": None, "max": None}
        return {
            "count": int(len(arr)),
            "min": round(float(arr.min()), 3),
            "p05": round(float(np.percentile(arr, 5)), 3),
            "p10": round(float(np.percentile(arr, 10)), 3),
            "median": round(float(np.median(arr)), 3),
            "max": round(float(arr.max()), 3),
        }

    # Tolerance sensitivity (±0.10 mm) and cast-in-place (0.00 mm slip) on the ENTIRE nail footprint
    w_nom = wall_3d
    w_minus = w_nom - TOL_MM
    w_plus = w_nom + TOL_MM
    w_cast_in_place = np.where(core_hit, w_nom + SLIP_MM, w_nom)

    return {
        "digit": digit,
        "has_through_window": bool(win_area_mm2 > 0.25),
        "classification": "THROUGH_WINDOW" if win_area_mm2 > 0.25 else "CONTINUOUS_SEAT",
        "nail_footprint_area_mm2": round(nail_area_mm2, 2),
        "through_window_area_mm2": round(win_area_mm2, 2),
        "through_window_pct": round(100.0 * win_area_mm2 / max(nail_area_mm2, 1e-6), 2),
        "through_window_center_mm2": round(win_center_area, 2),
        "through_window_lateral_rim_mm2": round(win_rim_area, 2),
        "through_window_bbox": win_bbox,
        "floor_wall_3d_all_mm": _stats(w_nom),
        "floor_wall_3d_solid_only_mm": _stats(w_nom[solid_mask]),
        "floor_wall_3d_center_mm": _stats(w_nom[is_center]),
        "floor_wall_3d_lateral_rim_mm": _stats(w_nom[is_lateral_rim]),
        "tolerance_sensitivity": {
            "nominal_flush_lt_0p40_pct": round(100.0 * float((w_nom < CAST_MIN_MM).mean()), 1),
            "nominal_flush_lt_0p85_pct": round(100.0 * float((w_nom < FDM_MIN_MM).mean()), 1),
            "minus_0p10_breakthrough_pct": round(100.0 * float((w_minus <= 0.0).mean()), 1),
            "minus_0p10_lt_0p40_pct": round(100.0 * float((w_minus < CAST_MIN_MM).mean()), 1),
            "plus_0p10_breakthrough_pct": round(100.0 * float((w_plus <= 0.0).mean()), 1),
            "cast_in_place_0p00_slip_min_mm": round(float(w_cast_in_place.min()), 3) if len(w_cast_in_place) else None,
            "cast_in_place_0p00_slip_lt_0p40_pct": round(100.0 * float((w_cast_in_place < CAST_MIN_MM).mean()), 1),
        },
        "comparison_vs_total_room": {
            "outer_to_core_over_nail_min_mm": round(float(d_outer_to_core[core_hit].min()), 3) if np.any(core_hit) else None,
            "outer_to_core_over_nail_med_mm": round(float(np.median(d_outer_to_core[core_hit])), 3) if np.any(core_hit) else None,
            "petg_nail_thickness_med_mm": round(float(np.median(nail_local_t)), 3),
            "explanation": "Prior total_room measured outer skin to tip44 hard core INCLUDING the ~1.25 mm PETG nail; subtracting the recessed nail pocket leaves ~0.00-0.65 mm elastomer floor, with true through-window where the blunted nail bed meets the dorsal/lateral core shoulder.",
        },
        "_grid": {
            "xy": xy,
            "wall_3d": wall_3d,
            "dz_floor": dz_floor,
            "window_mask": window_mask,
            "is_lateral_rim": is_lateral_rim,
            "core_hit": core_hit,
        },
    }


def load_export_digit_meshes(export_dir: Path, digit: str) -> tuple[trimesh.Trimesh, trimesh.Trimesh, trimesh.Trimesh]:
    """Load cup/shell, nail, and hard-tip STLs from an export dir into drive-local mm."""
    from slim import profile

    manifest = json.loads((export_dir / "manifest.json").read_text())
    by_name = {p["name"]: p for p in manifest["parts"]}
    joint = "thumb_ip" if digit == "thumb" else f"{digit}_dip"
    cup_name = "plate_thumb_ip_shell" if digit == "thumb" else f"plate_{joint}_cup"
    nail_name = f"plate_{joint}_nail"
    core_name = f"{joint}_tip"

    T_drive_inv = np.linalg.inv(profile.drive_frame(joint))

    def _load(name: str) -> trimesh.Trimesh:
        row = by_name[name]
        mesh = trimesh.load_mesh(export_dir / row["stl"])
        T_world = np.array(row["world_from_stl"], dtype=np.float64)
        mesh.apply_transform(T_drive_inv @ T_world)
        return mesh

    return _load(cup_name), _load(nail_name), _load(core_name)


def _plot_heatmaps(audits: list[dict], out_png: Path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    fig, axes = plt.subplots(1, 5, figsize=(16.5, 4.2), dpi=180)
    for ax, res in zip(axes, audits):
        g = res["_grid"]
        xy, w3, win, rim = g["xy"], g["wall_3d"], g["window_mask"], g["is_lateral_rim"]
        sc = ax.scatter(xy[~win, 0], xy[~win, 1], c=w3[~win], cmap="viridis", vmin=0.0, vmax=1.2, s=5, marker="s")
        if np.any(win):
            ax.scatter(xy[win, 0], xy[win, 1], c="#E53935", s=6, marker="s", label=f"Through-window ({res['through_window_area_mm2']:.1f} mm²)")
        ax.set_aspect("equal")
        ax.set_title(
            f"{res['digit'].upper()}\n{res['classification']}\nwin={res['through_window_area_mm2']:.1f} mm² ({res['through_window_pct']:.0f}%)",
            fontsize=8.5,
        )
        ax.set_xlabel("X (mm)", fontsize=7.5)
        ax.set_ylabel("Y (mm)", fontsize=7.5)
        ax.tick_params(labelsize=7)
        ax.grid(True, ls=":", alpha=0.35)
        if np.any(win):
            ax.legend(loc="lower center", fontsize=6.5, framealpha=0.85)
    cbar = fig.colorbar(sc, ax=axes.tolist(), shrink=0.78, pad=0.02)
    cbar.set_label("Cup Floor Wall to Inner Cavity (mm, excl. PETG nail)", fontsize=8.5)
    fig.suptitle("HAND20 Slim Plate — Nail-Pocket Floor Wall Map & Through-Window Audit (Drive-Local mm)", fontsize=11)
    out_png.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out_png, dpi=180, bbox_inches="tight")
    plt.close(fig)


def _plot_middle_sections(cup: trimesh.Trimesh, nail: trimesh.Trimesh, core: trimesh.Trimesh, out_png: Path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    def _slice(mesh, normal, origin, cols):
        segs = trimesh.intersections.mesh_plane(mesh, plane_normal=normal, plane_origin=origin)
        if segs is None or len(segs) == 0:
            return []
        return segs[:, :, cols]

    fig, axes = plt.subplots(1, 3, figsize=(14.5, 4.4), dpi=180)
    planes = [
        ("Medial YZ (X = 0 mm)", [1, 0, 0], [0, 0, 0], [1, 2], "Distal +Y (mm)", "Dorsal +Z (mm)"),
        ("Transverse XZ (Y = 17.5 mm)", [0, 1, 0], [0, 17.5, 0], [0, 2], "Lateral X (mm)", "Dorsal +Z (mm)"),
        ("Transverse XZ (Y = 20.5 mm)", [0, 1, 0], [0, 20.5, 0], [0, 2], "Lateral X (mm)", "Dorsal +Z (mm)"),
    ]
    for ax, (title, nrm, org, cols, xl, yl) in zip(axes, planes):
        for mesh, color, lw, ls, lbl in [
            (cup, "#1E88E5", 2.0, "-", "Elastomer cup (without nail)"),
            (nail, "#8E24AA", 1.4, "--", "PETG nail (excluded from wall)"),
            (core, "#2E7D32", 1.5, ":", "tip44 hard core"),
        ]:
            segs = _slice(mesh, nrm, org, cols)
            for k, seg in enumerate(segs):
                ax.plot(seg[:, 0], seg[:, 1], color=color, lw=lw, ls=ls, label=lbl if k == 0 else None)
        ax.set_aspect("equal")
        ax.set_title(title, fontsize=9.5)
        ax.set_xlabel(xl, fontsize=8)
        ax.set_ylabel(yl, fontsize=8)
        ax.grid(True, ls=":", alpha=0.4)
        ax.legend(loc="lower left", fontsize=7)
    fig.suptitle("HAND20 Slim Plate Middle Tip — Actual Sliced Sections Showing Nail-Pocket Floor & Through-Window", fontsize=10.5)
    fig.tight_layout()
    out_png.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out_png, dpi=180)
    plt.close(fig)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--export-dir", type=Path, required=True, help="Frozen mechanical export dir (manifest.json + stl/)")
    ap.add_argument("--out", type=Path, required=True, help="Output directory for JSON + visual sections")
    args = ap.parse_args(argv)

    sys.path.insert(0, str(Path.cwd()))
    args.out.mkdir(parents=True, exist_ok=True)

    audits = []
    middle_meshes = None
    for digit in DIGITS:
        cup, nail, core = load_export_digit_meshes(args.export_dir, digit)
        res = audit_meshes(digit, cup, nail, core)
        audits.append(res)
        if digit == "middle":
            middle_meshes = (cup, nail, core)
        print(
            f"  {digit:7s} [{res['classification']:15s}] win={res['through_window_area_mm2']:5.2f} mm2 "
            f"({res['through_window_pct']:4.1f}% of {res['nail_footprint_area_mm2']:.1f} mm2; "
            f"center={res['through_window_center_mm2']:.2f}, rim={res['through_window_lateral_rim_mm2']:.2f})  "
            f"floor_3d(min/p05/med)={res['floor_wall_3d_all_mm']['min']}/{res['floor_wall_3d_all_mm']['p05']}/{res['floor_wall_3d_all_mm']['median']} mm",
            flush=True,
        )

    _plot_heatmaps(audits, args.out / "seat_floor_heatmaps.png")
    if middle_meshes is not None:
        _plot_middle_sections(*middle_meshes, args.out / "seat_cross_sections_middle.png")

    clean = [{k: v for k, v in a.items() if k != "_grid"} for a in audits]
    payload = {
        "schema": "hand20.fingertip_seat_audit.v1",
        "grid_step_mm": GRID_STEP_MM,
        "tolerance_mm": TOL_MM,
        "slip_mm": SLIP_MM,
        "digits": clean,
    }
    (args.out / "seat_audit.json").write_text(json.dumps(payload, indent=2) + "\n")
    print(f"\nWrote {args.out / 'seat_audit.json'} and visual sections.", flush=True)


if __name__ == "__main__":
    main()
