"""Repeatable CLI for Slim Plate print fixtures, orientation, Kobra X export & Linux transfer tree.

Run from hands/hand20:
  python -m qualification.plate_fit --out <work>/plate_fit --label option-c
  python -m qualification.plate_fit --export-dir <path/to/export> --out <work>/plate_fit --label option-c
"""
from __future__ import annotations

import argparse
import csv
import hashlib
import json
import shutil
import subprocess
import sys
from pathlib import Path
from typing import Any

import numpy as np
import trimesh

_HAND20 = Path(__file__).resolve().parents[2]
if str(_HAND20) not in sys.path:
    sys.path.insert(0, str(_HAND20))

from qualification.production_tip.lineage import EXPORTS, checked_export, source_identity
from . import NON_POWERED_LAB_LABEL, SCHEMA_VERSION
from .analyze import (
    PALM_PARTS,
    RETIRED_PARTS,
    STOCK_PROFILES,
    PartQualification,
    check_cover_set,
    qualify_part,
)
from .pack import PlateLayout, pack_plate, render_outline_gallery, render_plate_map


def _sha256_file(path: Path) -> str | None:
    return hashlib.sha256(path.read_bytes()).hexdigest() if path.exists() else None


def _git_head_sha() -> str:
    try:
        return subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=_HAND20, text=True).strip()
    except Exception:
        return "unknown"


SUPERSEDED = {
    "print-review86": "Palm shield, panel and grip from before Option C. All three shapes changed, slice them again.",
    "print-review118": "The three finger PIP palmar pads. Retired, do not print.",
}


def _load_live_parts(tmp_stl_dir: Path) -> list[tuple[str, str, str, trimesh.Trimesh, np.ndarray, dict[str, Any]]]:
    """Build live neutral Slim Plate parts and return (name, link, material, local_mesh, world_from_local, meta)."""
    from handcad.core import place
    from handcad.export_mesh import write_stl
    from slim import mechanical, profile

    tmp_stl_dir.mkdir(parents=True, exist_ok=True)
    frames_map = profile.frames()
    loaded = []
    for part in mechanical.build():
        if part.link == "palm":
            T_wfl = np.eye(4)
        elif part.link.endswith("_spread"):
            T_wfl = np.array(frames_map[part.link], dtype=np.float64)
        else:
            T_wfl = np.array(profile.drive_frame(part.link), dtype=np.float64)
        inv = np.linalg.inv(T_wfl)
        local_sh = place(part.shape, inv)
        stl_p = tmp_stl_dir / f"{part.name}_local.stl"
        vol = float(local_sh.Volume(1e-6))
        write_stl(stl_p, local_sh, vol, True, np.eye(4))
        mesh = trimesh.load_mesh(stl_p)
        loaded.append((part.name, part.link, str(part.material), mesh, T_wfl, dict(part.meta or {})))
    return loaded


def _load_export_parts(export_dir: Path) -> list[tuple[str, str, str, trimesh.Trimesh, np.ndarray, dict[str, Any]]]:
    """Only the approved neutral Plate export is a valid frozen parent."""
    source_identity(_HAND20)
    return _cover_meshes(export_dir, checked_export(export_dir, "plate"))


def _cover_meshes(export_dir: Path, manifest: dict):
    """Transform the verified Plate rows to their local qualification frames."""
    from slim import profile

    frames_map = profile.frames()
    loaded = []
    for row in manifest.get("parts", []):
        name = row["name"]
        if row.get("group") != "mechanical" and not name.startswith("plate_"):
            continue
        link = row["link"]
        mesh = trimesh.load_mesh(export_dir / row["stl"])
        T_world = np.array(row["world_from_stl"], dtype=np.float64)
        if link == "palm":
            T_wfl = np.eye(4)
        elif link.endswith("_spread") and link in frames_map:
            T_wfl = np.array(frames_map[link], dtype=np.float64)
        else:
            T_wfl = np.array(profile.drive_frame(link), dtype=np.float64)
        mesh.apply_transform(np.linalg.inv(T_wfl) @ T_world)
        loaded.append((name, link, str(row["material"]), mesh, T_wfl, dict(row.get("meta", {}))))
    return loaded


def _write_slicing_guide(
    transfer_dir: Path,
    label: str,
    head_sha: str,
    profile_sha: str | None,
    parts: list[PartQualification],
    plates: list[PlateLayout],
) -> None:
    nails = [p for p in parts if p.stock_group == "petg_satin_nail"]
    lines = [
        f"# HAND20 Slim Plate — Linux Kobra X Transfer & Slicing Guide (`{label}`)",
        "",
        f"> **{NON_POWERED_LAB_LABEL}** — Geometry unmodified; isolated Linux Anycubic Slicer Next only (no Mac slicing).",
        "",
        f"- **Source commit:** `{head_sha}` (Option C, longer fingertips)",
        f"- **profile.json SHA-256:** `{profile_sha}`",
        f"- **Parts:** {len(parts)} covers. {sum(p.send_to_linux_now for p in parts)} to slice, "
        f"{sum(not p.send_to_linux_now for p in parts)} held reference parts in `supplemental_stl/`.",
        "",
        "## 1. Older slices do not apply",
        *[f"- `{review}`: {why}" for review, why in SUPERSEDED.items()],
        f"- Retired parts: {', '.join(f'`{n}`' for n in RETIRED_PARTS)}. All five MCP palmar pads stay.",
        "- No earlier project file is credited here. Wire fit and motion clearance require separate checks with the Plate curl limit.",
        "- Orientations are geometry proposals. Keep a proven slicer orientation where the slicing owner has one.",
        "",
        "## 2. Build Plates & ACE Pro Rules",
        "",
        "| Plate ID | Stock Group | Parts | ACE Pro | Min Gap | Linux Slicing Action |",
        "|---|---|---:|---|---:|---|",
    ]
    for pl in plates:
        ace = "Yes" if pl.ace_pro_compatible else "**NO (EXTERNAL SPOOL / MOLD)**"
        act = "**SLICE ON LINUX NOW (Unpowered Lab Trial)**" if pl.send_to_linux_now else "**HOLD / SUPPLEMENTAL TRIAL ONLY**"
        lines.append(
            f"| `{pl.plate_id}` | `{pl.stock_group}` | {len(pl.placements)} | {ace} | {pl.min_clearance_verified_mm:.1f} mm | {act} |"
        )

    lines += [
        "",
        "## 3. Four fingernail trials and one held thumb nail",
        "",
        "| Nail | Size (mm) | Bed (`mm²`) | Ovh>45 (`mm²`) | Wall `min/p02/med` (mm) | FDM Compatibility Note |",
        "|---|---:|---:|---:|---:|---|",
    ]
    for n in nails:
        o = n.selected_orientation
        sz = f"{o['size_mm'][0]:.1f}×{o['size_mm'][1]:.1f}×{o['size_mm'][2]:.1f}"
        w = n.wall_3d_mm
        note = "Check Arachne 65% on Linux (thin edge <0.38 mm)" if n.tiny_feature_flag else "Clears 0.4 mm Arachne"
        if not n.send_to_linux_now:
            note = "HELD for geometry reference"
        lines.append(
            f"| `{n.name}` | {sz} | {o['bed_contact_mm2']:.1f} | {o['overhang_gt45_mm2']:.1f} | "
            f"{w['min']:.3f}/{w['p02']:.3f}/{w['median']:.3f} | {note} |"
        )

    lines += [
        "",
        "Wall `min` and `p02` include the square cuticle corner, which tapers to an edge.",
        "",
        "## 4. Held reference STLs (`supplemental_stl/`)",
        "- Palm covers (8b), thumb shell and thumb nail (8d) are withheld. Keep these files for geometry reference only.",
        "- **`plate_{index,middle,ring,little}_dip_cup` (`elastomer_fingertip_cup`):** **Cast elastomer primary** (nominal Shore A 40 soft warm white; exported at `reference/plate_<finger>_dip_cup.stl`; R120 L8 tooling checks in `qualification/production_tip/`, physical print/cast/fit validation still ON HOLD. The 416 little cup is unrelieved. The 10c right-little A2 mold is a separate trial). Loose copies in `supplemental_stl/` are geometry reference only — NOT approved for direct TPU 95A printing.",
    ]
    (transfer_dir / "SLICING_GUIDE.md").write_text("\n".join(lines) + "\n")


def run_pipeline(
    out_dir: Path,
    *,
    label: str = "option-c",
    export_dir: Path | None = None,
) -> dict[str, Any]:
    identity = source_identity(_HAND20)
    if export_dir is not None:
        identity["plate_manifest_sha256"] = EXPORTS["plate"]["manifest.json"]
    if (out_dir / "transfer").exists():
        raise ValueError("Choose a fresh output directory to avoid mixing held and current meshes")
    out_dir.mkdir(parents=True, exist_ok=True)
    maps_dir = out_dir / "plate_maps"
    maps_dir.mkdir(parents=True, exist_ok=True)

    transfer_dir = out_dir / "transfer"
    t_stl_dir = transfer_dir / "stl"
    t_supp_dir = transfer_dir / "supplemental_stl"
    t_stl_dir.mkdir(parents=True, exist_ok=True)
    t_supp_dir.mkdir(parents=True, exist_ok=True)

    tmp_local = out_dir / "_tmp_local_stl"
    if export_dir is not None:
        raw_parts = _load_export_parts(export_dir)
        source_desc = "neutral R120 L8 Plate export"
    else:
        raw_parts = _load_live_parts(tmp_local)
        source_desc = "live:slim.mechanical.build()"

    check_cover_set({name: link for name, link, *_ in raw_parts})
    qualified: list[PartQualification] = []
    meshes_bed: dict[str, trimesh.Trimesh] = {}
    world_from_local_map: dict[str, list[list[float]]] = {}

    for name, link, mat, mesh_local, T_wfl, meta in raw_parts:
        pq = qualify_part(name, link, mat, mesh_local, meta)
        if not pq.watertight or pq.components != 1:
            raise ValueError(f"{name}: invalid cover geometry, refusing transfer")
        qualified.append(pq)
        T = np.array(pq.selected_orientation["bed_from_local_4x4"], dtype=np.float64)
        m_bed = mesh_local.copy()
        m_bed.apply_transform(T)
        meshes_bed[name] = m_bed
        world_from_local_map[name] = [[round(float(v), 6) for v in row] for row in T_wfl]

    if tmp_local.exists():
        shutil.rmtree(tmp_local)

    by_name = {p.name: p for p in qualified}

    # Group into Kobra X build plates by stock/plastic & hold status
    new_petg_panels = [
        p for p in qualified
        if p.stock_group == "petg_white_shell" and not p.palm_cover
    ]
    new_petg_nails = [p for p in qualified if p.stock_group == "petg_satin_nail" and p.send_to_linux_now]
    thumb_tpu_cap = [p for p in qualified if p.stock_group == "tpu95a_thumb_cap"]
    mold_cups = [p for p in qualified if p.stock_group == "elastomer_fingertip_cup"]

    plates: list[PlateLayout] = []
    if new_petg_panels:
        plates.append(
            pack_plate(
                "plate_01_petg_panels",
                f"Plate 01 — {len(new_petg_panels)} PETG Panels, Pads & Petals",
                "petg_white_shell",
                new_petg_panels,
                send_to_linux_now=True,
            )
        )
    if new_petg_nails:
        plates.append(
            pack_plate(
                "plate_02_petg_satin_nails",
                f"Plate 02 — {len(new_petg_nails)} Satin PETG Fingernails",
                "petg_satin_nail",
                new_petg_nails,
                send_to_linux_now=True,
            )
        )
    if thumb_tpu_cap:
        plates.append(
            pack_plate(
                "plate_03_supplemental_tpu95a_thumb_cap",
                "Supplemental — Soft TPU 95A Thumb Cap (EXTERNAL SPOOL / CAST ONLY)",
                "tpu95a_thumb_cap",
                thumb_tpu_cap,
                send_to_linux_now=False,
            )
        )
    if mold_cups:
        plates.append(
            pack_plate(
                "hold_04_cast_mold_cups_4",
                "HOLD — 4 Fingertip Cups (CAST MOLD PRIMARY / SUPPLEMENTAL FDM TRIAL)",
                "elastomer_fingertip_cup",
                mold_cups,
                send_to_linux_now=False,
            )
        )
    thumb_nail = by_name["plate_thumb_ip_nail"]
    plates.append(pack_plate("hold_thumb_nail", "HOLD — thumb nail", thumb_nail.stock_group,
                             [thumb_nail], send_to_linux_now=False))
    # Palm covers use three different recipes, so each gets its own plate.
    for n, name in enumerate(PALM_PARTS, 5):
        p = by_name[name]
        plates.append(pack_plate(f"plate_{n:02d}_{name.removeprefix('plate_')}", f"HOLD — {name}", p.stock_group, [p], send_to_linux_now=False))

    for pl in plates:
        render_plate_map(pl, by_name, maps_dir / f"{pl.plate_id}.png")
    render_outline_gallery(qualified, out_dir / "part_outlines.png")

    # Export portable transfer tree — zero CAD alteration, exact trace origins
    # A checkout revision cannot identify a separate frozen export.
    head_sha = _git_head_sha() if export_dir is None else "unrecorded"
    profile_sha = _sha256_file(_HAND20 / "slim" / "architecture" / "profile.json")
    transfer_items: list[dict[str, Any]] = []

    for p in qualified:
        m = meshes_bed[p.name]
        if not p.send_to_linux_now:
            sub_dir, rel_dir, bundle = t_supp_dir, "supplemental_stl", "supplemental_loose"
        else:
            sub_dir, rel_dir, bundle = t_stl_dir, "stl", "primary"
        fname = f"{p.name}_{p.selected_orientation['name']}.stl"
        stl_out = sub_dir / fname
        m.export(stl_out)
        transfer_items.append(
            {
                "name": p.name,
                "link": p.link,
                "stl": f"{rel_dir}/{fname}",
                "stl_sha256": _sha256_file(stl_out),
                "bundle": bundle,
                "stock_group": p.stock_group,
                "ace_pro_compatible": p.ace_pro_compatible,
                "trial_category": p.trial_category,
                "verdict": p.verdict,
                "orientation": p.selected_orientation["name"],
                "size_mm": p.selected_orientation["size_mm"],
                "volume_mm3": p.volume_mm3,
                "watertight": p.watertight,
                "genus": p.genus,
                "through_holes_est": p.through_holes_est,
                "bed_contact_mm2": p.selected_orientation["bed_contact_mm2"],
                "overhang_gt45_mm2": p.selected_orientation["overhang_gt45_mm2"],
                "max_bridge_span_mm": p.selected_orientation["max_bridge_span_mm"],
                "wall_3d_mm": p.wall_3d_mm,
                "keeper_tail_probe": p.keeper_tail_probe,
                "face_normals_summary": p.face_normals_summary,
                "bed_adhesion": p.bed_adhesion,
                "support_strategy": p.support_strategy,
                "hold_reasons": p.hold_reasons,
                "trace_origin": {
                    "source_commit": head_sha,
                    "profile_json_sha256": profile_sha,
                    "world_from_local_4x4": world_from_local_map[p.name],
                    "bed_from_local_4x4": p.selected_orientation["bed_from_local_4x4"],
                },
            }
        )

    kobra_payload = {
        "schema": SCHEMA_VERSION,
        "label": label,
        "non_powered_lab_only": True,
        "lab_disclaimer": NON_POWERED_LAB_LABEL,
        "r120_l8_sources": identity,
        "source_commit": head_sha,
        "profile_json_sha256": profile_sha,
        "plates": [pl.to_dict() for pl in plates],
    }
    (out_dir / "kobra_x_plates.json").write_text(json.dumps(kobra_payload, indent=2) + "\n")
    (transfer_dir / "kobra_x_plates.json").write_text(json.dumps(kobra_payload, indent=2) + "\n")

    transfer_manifest = {
        "schema": SCHEMA_VERSION,
        "label": label,
        "non_powered_lab_only": True,
        "lab_disclaimer": NON_POWERED_LAB_LABEL,
        "r120_l8_sources": identity,
        "source_commit": head_sha,
        "profile_json_sha256": profile_sha,
        "primary_count": sum(1 for it in transfer_items if it["bundle"] == "primary"),
        "supplemental_loose_count": sum(1 for it in transfer_items if it["bundle"] == "supplemental_loose"),
        "superseded_slices": SUPERSEDED,
        "stock_profiles": STOCK_PROFILES,
        "items": transfer_items,
    }
    (transfer_dir / "transfer_manifest.json").write_text(json.dumps(transfer_manifest, indent=2) + "\n")
    _write_slicing_guide(transfer_dir, label, head_sha, profile_sha, qualified, plates)

    full_manifest = {
        "schema": SCHEMA_VERSION,
        "label": label,
        "non_powered_lab_only": True,
        "lab_disclaimer": NON_POWERED_LAB_LABEL,
        "r120_l8_sources": identity,
        "source": source_desc,
        "source_commit": head_sha,
        "profile_json_sha256": profile_sha,
        "part_count": len(qualified),
        "verdict_counts": {
            v: sum(1 for p in qualified if p.verdict == v)
            for v in sorted({p.verdict for p in qualified})
        },
        "superseded_slices": SUPERSEDED,
        "retired_parts": list(RETIRED_PARTS),
        "stock_profiles": STOCK_PROFILES,
        "parts": [p.to_dict() for p in qualified],
    }
    (out_dir / f"plate_fit_{label}_manifest.json").write_text(json.dumps(full_manifest, indent=2) + "\n")

    # Flat CSV summary
    csv_path = out_dir / f"plate_fit_{label}_summary.csv"
    with csv_path.open("w", newline="") as fh:
        w = csv.writer(fh)
        w.writerow([
            "name", "link", "stock_group", "ace_pro", "verdict", "trial_category", "send_to_linux_now",
            "orientation", "sx_mm", "sy_mm", "sz_mm", "bed_contact_mm2", "stability_ratio",
            "overhang_gt45_mm2", "max_bridge_mm", "wall_min_mm", "wall_p02_mm", "wall_med_mm",
            "watertight", "genus", "through_holes", "keeper_tail", "retention_mode",
            "bed_adhesion", "support_strategy", "hold_reasons",
        ])
        for p in qualified:
            o = p.selected_orientation
            w.writerow([
                p.name, p.link, p.stock_group, p.ace_pro_compatible, p.verdict, p.trial_category, p.send_to_linux_now,
                o["name"], o["size_mm"][0], o["size_mm"][1], o["size_mm"][2],
                o["bed_contact_mm2"], o["stability_ratio"], o["overhang_gt45_mm2"], o["max_bridge_span_mm"],
                p.wall_3d_mm["min"], p.wall_3d_mm["p02"], p.wall_3d_mm["median"],
                p.watertight, p.genus, p.through_holes_est, p.keeper_tail_probe["feature_type"], p.retention_mode,
                p.bed_adhesion, p.support_strategy, "; ".join(p.hold_reasons),
            ])

    # Copy guide to top-level REPORT.md as well
    shutil.copyfile(transfer_dir / "SLICING_GUIDE.md", out_dir / "REPORT.md")
    return full_manifest


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--out", type=Path, required=True, help="Output directory (e.g. <work>/plate_fit)")
    ap.add_argument("--label", default="option-c", help="Run label (default: option-c)")
    ap.add_argument("--export-dir", type=Path, default=None, help="Optional frozen export dir")
    args = ap.parse_args(argv)

    manifest = run_pipeline(
        args.out,
        label=args.label,
        export_dir=args.export_dir,
    )
    print(f"Qualified {manifest['part_count']} Slim Plate parts -> {args.out} ({manifest['label']})")
    for k, v in manifest["verdict_counts"].items():
        print(f"  {k:36s}: {v}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
