"""Slice actual exported Slim Plate fingertip STLs at medial plane X=0 and overlay on approved Panel A curve."""
from __future__ import annotations

import csv
import json
import sys
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import trimesh


def _slice_x0(stl_path: Path, link_to_drive: np.ndarray) -> np.ndarray:
    """Return (N, 2) array of (y_mm, z_mm) points sliced at X=0 in drive-local frame."""
    mesh = trimesh.load_mesh(stl_path)
    mesh.apply_transform(link_to_drive)
    segs = trimesh.intersections.mesh_plane(mesh, plane_normal=[1.0, 0.0, 0.0], plane_origin=[0.0, 0.0, 0.0])
    if segs is None or len(segs) == 0:
        return np.zeros((0, 2))
    pts = segs.reshape(-1, 3)
    return pts[:, [1, 2]]  # (y, z)


def _load_csv(path: Path) -> dict[str, np.ndarray]:
    rows = list(csv.DictReader(path.open()))
    out = {}
    for k in rows[0]:
        out[k] = np.array([float(r[k]) if r[k] != "" else np.nan for r in rows], dtype=float)
    return out


def _manifest_stl_path(export_dir: Path, part_name: str) -> Path:
    """Resolve a part's exported STL path strictly from export_dir/manifest.json.

    Rejects missing manifest/part entries, absolute paths, and path traversal outside export_dir.
    """
    manifest_path = export_dir / "manifest.json"
    if not manifest_path.is_file():
        raise FileNotFoundError(f"Missing export manifest: {manifest_path}")
    manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
    matches = [p for p in manifest.get("parts", []) if p.get("name") == part_name]
    if not matches:
        raise KeyError(f"Part {part_name!r} not found in {manifest_path}")
    if len(matches) > 1:
        raise ValueError(f"Duplicate manifest entries for part {part_name!r} in {manifest_path}")
    rel = str(matches[0].get("stl") or "").strip()
    if not rel:
        raise ValueError(f"Manifest entry for {part_name!r} has empty 'stl' path")
    rel_path = Path(rel)
    if rel_path.is_absolute() or ".." in rel_path.parts:
        raise ValueError(f"Unsafe manifest STL path for {part_name!r}: {rel!r}")
    root = export_dir.resolve()
    resolved = (root / rel_path).resolve()
    if not resolved.is_relative_to(root):
        raise ValueError(f"Manifest STL path escapes export_dir for {part_name!r}: {rel!r}")
    if not resolved.is_file():
        raise FileNotFoundError(f"Manifest STL file missing for {part_name!r}: {resolved}")
    return resolved


def main():
    export_dir = Path(sys.argv[1]) if len(sys.argv) > 1 else Path("output/slim-mech-strict")
    out_png = Path(sys.argv[2]) if len(sys.argv) > 2 else Path("output/slim_plate_medial_overlay.png")
    approved_dir = Path(__file__).resolve().parents[2] / "verification/fingertips/data"

    sys.path.insert(0, str(Path.cwd()))
    from slim import profile

    # Exported STLs live in link frame (neutral[link]). Transform to drive_frame("middle_dip").
    T_world_from_link = profile.frames()["middle_dip"]
    T_world_from_drive = profile.drive_frame("middle_dip")
    T_drive_from_link = np.linalg.inv(T_world_from_drive) @ T_world_from_link

    cup_path = _manifest_stl_path(export_dir, "plate_middle_dip_cup")
    nail_path = _manifest_stl_path(export_dir, "plate_middle_dip_nail")
    cup_yz = _slice_x0(cup_path, T_drive_from_link)
    nail_yz = _slice_x0(nail_path, T_drive_from_link)

    mid = _load_csv(approved_dir / "middle.csv")
    hard = _load_csv(approved_dir / "hard.csv")

    # Compute exact offsets at key Y stations against approved middle.csv
    stations = [14.5, 17.5, 20.6, 22.5, 24.3, 25.4, 26.0]
    offsets = []
    for y_st in stations:
        idx = int(np.argmin(np.abs(mid["y_mm"] - y_st)))
        zd_ref, zp_ref, zn_ref = mid["z_dorsal_mm"][idx], mid["z_palmar_mm"][idx], mid["z_nail_mm"][idx]
        near_c = cup_yz[np.abs(cup_yz[:, 0] - y_st) < 0.25]
        near_n = nail_yz[np.abs(nail_yz[:, 0] - y_st) < 0.25]
        zp_act = float(near_c[:, 1].min()) if len(near_c) else np.nan
        zd_act = float(near_n[:, 1].max()) if len(near_n) else (float(near_c[:, 1].max()) if len(near_c) else np.nan)
        offsets.append({
            "y_mm": y_st,
            "ref_dorsal": round(float(zd_ref), 3),
            "ref_nail": None if np.isnan(zn_ref) else round(float(zn_ref), 3),
            "actual_top": None if np.isnan(zd_act) else round(zd_act, 3),
            "err_top_mm": None if np.isnan(zd_act) else round(zd_act - (float(zn_ref) if not np.isnan(zn_ref) else float(zd_ref)), 3),
            "ref_palmar": round(float(zp_ref), 3),
            "actual_palmar": None if np.isnan(zp_act) else round(zp_act, 3),
            "err_palmar_mm": None if np.isnan(zp_act) else round(zp_act - float(zp_ref), 3),
        })

    print("Registered medial (X=0) center-section comparison (middle_dip, mm):")
    for o in offsets:
        print(
            f"  Y={o['y_mm']:5.2f}  top_err={str(o['err_top_mm']):>7s}  "
            f"palmar_err={str(o['err_palmar_mm']):>7s}  "
            f"(actual palmar={o['actual_palmar']} vs ref={o['ref_palmar']})"
        )
    print(f"Actual exported cup apex: Y_max={cup_yz[:,0].max():.3f} mm (ref 26.187), Z at apex={cup_yz[np.argmax(cup_yz[:,0]), 1]:.3f} mm (ref +4.000)")
    print(f"Actual exported nail range: Y=[{nail_yz[:,0].min():.3f}, {nail_yz[:,0].max():.3f}] mm (ref max 25.500)")

    # Plot registered overlay
    fig, ax = plt.subplots(figsize=(8.5, 5.2), dpi=180)
    ax.plot(mid["y_mm"], mid["z_dorsal_mm"], "k-", lw=2.0, label="Approved Panel A outer (middle.csv)")
    ax.plot(mid["y_mm"], mid["z_palmar_mm"], "k-", lw=2.0)
    ax.plot(mid["y_mm"], mid["z_nail_mm"], color="#1E88E5", lw=2.2, label="Approved blue nail (+0.14 mm)")
    ax.plot(hard["y_mm"], hard["z_dorsal_mm"], color="#00897B", ls="--", lw=1.4, label="Approved formed core (hard.csv)")
    ax.plot(hard["y_mm"], hard["z_palmar_mm"], color="#00897B", ls="--", lw=1.4)

    ax.scatter(cup_yz[:, 0], cup_yz[:, 1], s=4, color="#E53935", alpha=0.85, label="Actual exported plate_middle_dip_cup.stl (X=0)")
    ax.scatter(nail_yz[:, 0], nail_yz[:, 1], s=5, color="#8E24AA", alpha=0.90, label="Actual exported plate_middle_dip_nail.stl (X=0)")

    ax.set_aspect("equal")
    ax.set_xlim(10.0, 27.5)
    ax.set_ylim(-10.5, 9.5)
    ax.grid(True, ls=":", alpha=0.4)
    ax.set_xlabel("Distal +Y from DIP Pivot (mm)")
    ax.set_ylabel("Dorsal +Z / Palmar -Z (mm)")
    ax.set_title("HAND20 Slim Plate — Actual Exported Medial Section (X=0) vs Approved Panel A")
    ax.legend(loc="lower left", fontsize=7.5)
    fig.tight_layout()
    out_png.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out_png, dpi=180)
    plt.close(fig)
    (out_png.with_suffix(".json")).write_text(json.dumps(offsets, indent=2))
    print(f"Wrote {out_png}")


if __name__ == "__main__":
    main()
