"""CLI to build the parametric 1:1 HAND20 A Seam cutting/tacking kit,
standalone middle-finger trial, calibrated A4/US Letter tiled PDFs, and software proofs.

Run from hands/hand20:
  python -m qualification.knit.cli --out /path/to/out [--papers a4,letter] [--proofs]
  python -m qualification.knit.cli --middle-only --out /path/to/out
  python -m qualification.knit.cli --out /path/to/out --update-legacy
"""
from __future__ import annotations

import argparse
import importlib
import json
import sys
from pathlib import Path
from typing import Any

_HAND20 = Path(__file__).resolve().parents[2]
if str(_HAND20) not in sys.path:
    sys.path.insert(0, str(_HAND20))

from qualification.knit.measure import (  # noqa: E402
    DEFAULT_EASE_AXIAL,
    DEFAULT_EASE_CIRC,
    DEFAULT_SEAM_MM,
    OUTPUT_TAG,
    STANDALONE_EASE_CIRC,
    build_kit,
    build_middle_trial,
    build_passive_middle_trial,
)
from qualification.knit.render import (  # noqa: E402
    PAPERS,
    layout_master,
    render_pdf_proofs,
    write_master_svg,
    write_middle_trial_pdf,
    write_middle_trial_svg,
    write_tiled_pdf,
)


def _serialize_kit(kit: dict[str, Any]) -> dict[str, Any]:
    out = {k: v for k, v in kit.items() if k != "pieces"}
    out["pieces"] = [p.to_dict() for p in kit["pieces"]]
    return out


def _rel(path: Path, base: Path) -> str:
    """Return a portable POSIX relative path (never leak absolute host home paths)."""
    try:
        return path.resolve().relative_to(base.resolve()).as_posix()
    except ValueError:
        return path.name


def generate_all(
    rig,
    out_dir: Path,
    papers: tuple[str, ...] = ("a4", "letter"),
    ease_circ: float = DEFAULT_EASE_CIRC,
    standalone_ease_circ: float = STANDALONE_EASE_CIRC,
    ease_axial: float = DEFAULT_EASE_AXIAL,
    seam_mm: float = DEFAULT_SEAM_MM,
    middle_only: bool = False,
    proofs: bool = False,
    legacy_dir: Path | None = None,
    tag: str = OUTPUT_TAG,
) -> dict[str, Any]:
    out_dir.mkdir(parents=True, exist_ok=True)
    manifest: dict[str, Any] = {
        "release": f"{tag} (option C)",
        "profile": rig.name,
        "ease_circ_full_hand": ease_circ,
        "ease_circ_standalone": standalone_ease_circ,
        "ease_axial": ease_axial,
        "seam_mm": seam_mm,
        "files": {},
        "pdfs": {},
    }
    optional_proofs: list[str] = []

    # 1. Independently parametrized standalone middle-finger trial (fitted to the printed dressing form)
    trial = build_middle_trial(
        rig, ease_circ=standalone_ease_circ, ease_axial=ease_axial, seam_mm=seam_mm
    )
    mid_json = out_dir / f"middle_trial_{tag}_data.json"
    mid_svg = out_dir / f"middle_trial_{tag}_1to1.svg"
    mid_json.write_text(json.dumps(_serialize_kit(trial), indent=2) + "\n")
    write_middle_trial_svg(trial, mid_svg)
    manifest["files"]["middle_trial_data"] = _rel(mid_json, out_dir)
    manifest["files"]["middle_trial_svg"] = _rel(mid_svg, out_dir)
    manifest["standalone_source_form"] = trial["source_form"]
    manifest["standalone_notch_audit"] = trial["notch_audit"]
    manifest["standalone_edge_audit"] = trial["edge_audit"]

    for paper in papers:
        mpdf = out_dir / f"middle_trial_{tag}_{paper.upper()}.pdf"
        info = write_middle_trial_pdf(trial, paper, mpdf)
        manifest["pdfs"][f"middle_trial_{paper}"] = {"path": _rel(mpdf, out_dir), **info}
        if proofs:
            for png in render_pdf_proofs(mpdf, out_dir / "proofs"):
                optional_proofs.append(_rel(png, out_dir))

    if middle_only:
        (out_dir / "kit_manifest.json").write_text(json.dumps(manifest, indent=2) + "\n")
        if optional_proofs:
            (out_dir / "proofs" / "proofs_manifest.json").write_text(
                json.dumps({"release": manifest["release"], "proofs": optional_proofs}, indent=2) + "\n"
            )
        return manifest

    # 2. Full Right-Hand Seam Draft (kept separate; its 3D CAD will update)
    kit = build_kit(rig, ease_circ=ease_circ, ease_axial=ease_axial, seam_mm=seam_mm)
    layout = layout_master(kit)
    kit_json = out_dir / f"seam_{tag}_kit_data.json"
    kit_svg = out_dir / f"seam_{tag}_full_1to1.svg"
    kit_ser = _serialize_kit(kit)
    kit_ser["master_layout_mm"] = {
        "width_mm": layout["width_mm"],
        "height_mm": layout["height_mm"],
        "margin_mm": layout["margin_mm"],
        "placements": [
            {"piece_id": pl["piece"].piece_id, "bbox_mm": pl["bbox"]}
            for pl in layout["placements"]
        ],
    }
    kit_json.write_text(json.dumps(kit_ser, indent=2) + "\n")
    write_master_svg(kit, kit_svg, layout=layout)
    manifest["files"]["seam_kit_data"] = _rel(kit_json, out_dir)
    manifest["files"]["seam_full_svg"] = _rel(kit_svg, out_dir)
    manifest["profile_sha256"] = kit["profile_sha256"]
    manifest["edge_audit"] = kit["edge_audit"]
    manifest["wrist_cold_fit"] = kit["wrist_cold_fit"]
    manifest["seam_matches"] = kit["seam_matches"]
    manifest["master_size_mm"] = [layout["width_mm"], layout["height_mm"]]

    for paper in papers:
        kpdf = out_dir / f"seam_{tag}_kit_{paper.upper()}.pdf"
        info = write_tiled_pdf(kit, paper, kpdf, layout=layout)
        manifest["pdfs"][f"seam_kit_{paper}"] = {"path": _rel(kpdf, out_dir), **info}
        if proofs:
            for png in render_pdf_proofs(kpdf, out_dir / "proofs"):
                optional_proofs.append(_rel(png, out_dir))

    # 3. Optionally supersede legacy gloves/balanced/patterns/
    if legacy_dir is not None:
        legacy_dir.mkdir(parents=True, exist_ok=True)
        (legacy_dir / "seam_pattern_data.json").write_text(json.dumps(kit_ser, indent=2) + "\n")
        write_master_svg(kit, legacy_dir / "seam_pattern_1to1.svg", layout=layout)
        manifest["files"]["legacy_svg"] = "gloves/balanced/patterns/seam_pattern_1to1.svg"
        manifest["files"]["legacy_data"] = "gloves/balanced/patterns/seam_pattern_data.json"

    (out_dir / "kit_manifest.json").write_text(json.dumps(manifest, indent=2) + "\n")
    if optional_proofs:
        (out_dir / "proofs" / "proofs_manifest.json").write_text(
            json.dumps({"release": manifest["release"], "proofs": optional_proofs}, indent=2) + "\n"
        )
    return manifest


def generate_passive_middle(
    rig,
    out_dir: Path,
    papers: tuple[str, ...] = ("a4", "letter"),
    ease_circ: float = STANDALONE_EASE_CIRC,
    ease_axial: float = DEFAULT_EASE_AXIAL,
    seam_mm: float = DEFAULT_SEAM_MM,
    proofs: bool = False,
    tag: str = OUTPUT_TAG,
) -> dict[str, Any]:
    """Generate the separable unpowered passive middle sleeve in its own directory."""
    out_dir.mkdir(parents=True, exist_ok=True)
    trial = build_passive_middle_trial(rig, ease_circ=ease_circ, ease_axial=ease_axial, seam_mm=seam_mm)
    p_json = out_dir / f"passive_middle_{tag}_data.json"
    p_svg = out_dir / f"passive_middle_{tag}_1to1.svg"
    p_json.write_text(json.dumps(_serialize_kit(trial), indent=2) + "\n")
    write_middle_trial_svg(trial, p_svg)
    manifest: dict[str, Any] = {
        "release": f"{tag} (option C)",
        "target": "unpowered_passive_hand_option_c_only",
        "ease_circ": ease_circ,
        "ease_axial": ease_axial,
        "seam_mm": seam_mm,
        "cap_geometry_audit": trial["cap_geometry_audit"],
        "edge_audit": trial["edge_audit"],
        "files": {
            "passive_middle_data": _rel(p_json, out_dir),
            "passive_middle_svg": _rel(p_svg, out_dir),
        },
        "pdfs": {},
    }
    opt_proofs: list[str] = []
    for paper in papers:
        mpdf = out_dir / f"passive_middle_{tag}_{paper.upper()}.pdf"
        info = write_middle_trial_pdf(trial, paper, mpdf)
        manifest["pdfs"][f"passive_middle_{paper}"] = {"path": _rel(mpdf, out_dir), **info}
        if proofs:
            for png in render_pdf_proofs(mpdf, out_dir / "proofs"):
                opt_proofs.append(_rel(png, out_dir))
    (out_dir / "passive_manifest.json").write_text(json.dumps(manifest, indent=2) + "\n")
    if opt_proofs:
        (out_dir / "proofs" / "proofs_manifest.json").write_text(
            json.dumps({"release": manifest["release"], "proofs": opt_proofs}, indent=2) + "\n"
        )
    return manifest


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--package", default="slim", choices=("slim", "handcad"),
                    help="3D Seam source module (default: slim; re-run after Opus 3D updates)")
    ap.add_argument("--out", type=Path, required=True, help="Output directory for SVG/PDF/JSON/proofs")
    ap.add_argument("--papers", default="a4,letter",
                    help="Comma-separated paper sizes (a4,letter) or 'none' for SVG/JSON only")
    ap.add_argument("--tag", default=OUTPUT_TAG, help="Output naming tag (default: %(default)s)")
    ap.add_argument("--ease-circ", type=float, default=DEFAULT_EASE_CIRC)
    ap.add_argument("--ease-axial", type=float, default=DEFAULT_EASE_AXIAL)
    ap.add_argument("--seam-mm", type=float, default=DEFAULT_SEAM_MM)
    ap.add_argument("--middle-only", action="store_true", help="Skip the full-hand draft")
    ap.add_argument("--passive-middle", action="store_true",
                    help="Also write the middle sleeve for the unpowered passive hand, in out/passive_middle/")
    ap.add_argument("--proofs", action="store_true", help="Render 140 DPI PNG proofs of every PDF page")
    ap.add_argument("--update-legacy", action="store_true",
                    help="Supersede clipped legacy gloves/balanced/patterns/{seam_pattern_1to1.svg,seam_pattern_data.json}")
    args = ap.parse_args(argv)

    raw_papers = args.papers.strip().lower()
    papers = () if raw_papers in ("", "none") else tuple(p.strip() for p in raw_papers.split(",") if p.strip())
    for p in papers:
        if p not in PAPERS:
            ap.error(f"unsupported paper {p!r}; choose from {sorted(PAPERS)} or 'none'")

    mod = importlib.import_module(f"{args.package}.balanced")
    legacy_dir = (_HAND20 / "gloves/balanced/patterns") if args.update_legacy else None
    manifest = generate_all(
        mod.RIG,
        args.out,
        papers=papers,
        ease_circ=args.ease_circ,
        ease_axial=args.ease_axial,
        seam_mm=args.seam_mm,
        middle_only=args.middle_only,
        proofs=args.proofs,
        legacy_dir=legacy_dir,
        tag=args.tag,
    )
    if args.passive_middle:
        generate_passive_middle(
            mod.RIG,
            args.out / "passive_middle",
            papers=papers,
            ease_axial=args.ease_axial,
            seam_mm=args.seam_mm,
            proofs=args.proofs,
            tag=args.tag,
        )
    print(f"Generated Seam knit kit ({args.tag}) in {args.out}:")
    if "master_size_mm" in manifest:
        print(f"  Master SVG: {manifest['master_size_mm'][0]:.1f} x {manifest['master_size_mm'][1]:.1f} mm")
        ea = manifest["edge_audit"]
        print(f"  Edge audit: pass={ea['pass']} mated={ea['mated_pairs']} open={len(ea['open_edges'])} unmatched={len(ea['unmatched_edges'])}")
        wc = manifest["wrist_cold_fit"]
        print(f"  Cold-fit wrist slit: {wc['open_slit_stretch_pct']:.1f}% stretch (vs +{wc['closed_hem_stretch_pct']:.1f}% closed hem)")
    for k, v in manifest["pdfs"].items():
        print(f"  PDF {k}: {v['pages']} page(s) ({v['paper'].upper()})")
    if args.proofs and (args.out / "proofs" / "proofs_manifest.json").exists():
        pm = json.loads((args.out / "proofs" / "proofs_manifest.json").read_text())
        print(f"  Rendered {len(pm['proofs'])} optional PNG proof(s) in {args.out / 'proofs'}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
