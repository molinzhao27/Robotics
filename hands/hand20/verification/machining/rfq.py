"""Compact RFQ pack generator for one powered HAND20 Slim middle finger.

Selects the five minimal machined parts from the verified neutral mechanism
assembly (`slim.assembly.collect("mechanism")`), exports part-local STEP solids,
re-imports and audits every STEP via `check.inspect_step()`, and writes a
portable, revision-free RFQ package (no private paths, no CAM readiness claims).

Run from `hands/hand20`:
    python -m verification.machining.rfq --out OUT_DIR
"""
from __future__ import annotations

import argparse
import hashlib
import json
import re
import shutil
from pathlib import Path
from typing import Any

import cadquery as cq
import numpy as np

from handcad.core import place
from slim import assembly, links, palm, profile, tipshape

from .check import PARTS, inspect_step

DRAWING_SHEETS = ("H20S-FG01", "H20S-FG02", "H20S-FG03")


def _sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def _released_drawings(hand_root: Path, drawings_dir: Path | None = None) -> dict[str, Any]:
    """Derive exact Slim drawing revision and metadata from released sheet JSON + SVG title blocks."""
    slim_dir = Path(drawings_dir) if drawings_dir is not None else (hand_root / "drawings" / "sheets" / "slim")
    revs: set[str] = set()
    statuses: set[str] = set()
    source_shas: set[str] = set()
    sheets_meta: list[dict[str, Any]] = []
    for sheet in DRAWING_SHEETS:
        jpath = slim_dir / f"{sheet}.json"
        spath = slim_dir / f"{sheet}.svg"
        ppath = slim_dir / f"{sheet}.pdf"
        if not jpath.exists() or not spath.exists() or not ppath.exists():
            raise RuntimeError(f"Missing released drawing artifact for {sheet} in drawings/sheets/slim/")
        data = json.loads(jpath.read_text())
        if data.get("profile") != "slim" or data.get("missing_modules") or data.get("layout_faults"):
            raise RuntimeError(f"Released drawing {sheet} is incomplete or has layout faults")
        m = re.search(r"\bREV\s+(P\d+)\b", spath.read_text())
        if not m:
            raise RuntimeError(f"Could not parse REV P# from {sheet}.svg title block")
        rev = m.group(1)
        revs.add(rev)
        statuses.add(str(data.get("status", "")))
        source_shas.add(str(data.get("source_sha256", "")))
        sheets_meta.append({
            "sheet": sheet,
            "revision": rev,
            "status": data["status"],
            "pdf_relpath": f"drawings/{sheet}.pdf",
            "pdf_sha256": _sha256(ppath),
            "json_source_sha256": data["source_sha256"],
            "profile_json_sha256": data["source_files"].get("slim/architecture/profile.json", ""),
        })
    if len(revs) != 1:
        raise RuntimeError(f"Mismatched Slim drawing revisions across FG sheets: {sorted(revs)}")
    rev = next(iter(revs))
    return {
        "revision": rev,
        "status": next(iter(statuses)),
        "label": f"H20S (Slim Rev {rev} — {', '.join(DRAWING_SHEETS)})",
        "source_sha256": next(iter(source_shas)) if len(source_shas) == 1 else "mixed",
        "sheets": sheets_meta,
    }


def _rfq_readme(manifest: dict[str, Any]) -> str:
    lines = [
        "# HAND20 Slim — First-Article Middle Finger Machined Parts RFQ Pack",
        "",
        f"**Status: Preliminary first-article quoting & manufacturability review only ({manifest['drawing_status']}).**",
        "No CAM program, vendor quote, material lot certificate, motor sample, fastener lot, finish coupon, or fatigue/bearing qualification is released. All material properties are candidate literature values only.",
        "",
        f"**Drawing Reference:** `{manifest['drawing_set']}` (portable PDF sheets included in `drawings/`).",
        "",
        "## Scope: Representative 5-Part Sample (One Powered Slim Middle Finger)",
        "- **Sample scope only:** covers the 5 machined metal parts for one powered Slim middle finger — **NOT** the full 29-part machined hand set. Small-link features on other digits (e.g. `little_pip_link` 0.16 mm blind-tap end wall, `little_dip_link` 0.455 mm palmar exit wall) are out of scope here and must be reviewed separately before full-hand quoting.",
        "- **No procurement or release commitment:** preliminary quoting and first-article manufacturability review only under Build Hold.",
        "",
        "| Part (STEP) | Common / Unique | Qty (1 finger / 1 hand) | Material (preliminary) | Nominal Mass (g) | Min Stock (mm) | Drawing Ref |",
        "|---|---|---:|---|---:|---|---|",
    ]
    for row in manifest["parts"]:
        m = row["measured"]
        s = row["spec"]
        stock_str = " x ".join(f"{v:.1f}" for v in m["raw_stock_min_mm"])
        lines.append(
            f"| `{row['step_file']}` | {s['commonality'].split(' ')[0]} | "
            f"{s['qty_per_finger']} / {s['qty_per_hand']} | {s['material']} | "
            f"{m['mass_g']:.2f} | {stock_str} | {', '.join(s['drawing_refs'])} |"
        )
    lines += [
        "",
        "## Coordinate Frame & Thread Callout Rule",
        "- Every STEP is exported in its **part-local datum frame** (+X motor output / Datum B axis, +Y distal, +Z dorsal).",
        "- **Tapped M1.6x0.35 holes are modeled as Ø1.60 mm nominal major cylinders** in the STEP solids (`middle_mcp_link` and `middle_pip_link` blind `Ø1.60 x 3.20` modeled CAD cylinder; `middle_dip_link` through `2.60`). Do **not** drill Ø1.60 mm and do **not** read `3.20` as full thread depth. **PROPOSED, CONFIRM WITH ACTUAL TOOL** (`engineering/small_taps/README.md`, **Build Hold**): blind cheek taps `2x M1.6x0.35-6H, FULL THREAD 2.60 MIN. DRILL Ø1.25-1.30, FULL Ø DEPTH 3.50-4.10, POINT EXTRA` (clear full thread + tap chamfer + any external centre by `0.35 mm`; shop to state tap chamfer & end form), OR single-form thread mill (`2.60 MIN` reach, `FULL Ø DEPTH 3.20-3.40`). **7075-T6:** `1.5P` spiral-flute cutting tap (`Yamawa SP` or equal); finish order `DRILL, TAP, DEBURR, INSPECT, MASK THREADS, ANODISE, UNMASK, GAUGE 6H`. **17-4PH H900:** cutting tap rated for actual hardness, shop to propose. **NO FORM TAPS.**",
        "- Rotor clearance holes (5x Ø1.80, cbore Ø2.65 x 0.55) and ear holes (4x Ø1.80) are unthreaded clearance holes.",
        "",
        "## Segregated Fastener Sub-Bins (Rev P4 — Do Not Mix M1.6x4 Stock)",
        "- **Rotor (`S1r`, 20x):** `NBK SNZCXS-M1.6-3` sorted **`2.80–3.10 mm`** (`L - 1.10 floor = 1.70–2.00 mm`, hard reject `> 2.20 mm` into J1506; reject `-ALK`).",
        "- **Ear (`S2e`, 16x incl. base seat):** `NBK SNZCXS-M1.6-4` sorted **`3.80–4.05 mm`** (`<= 0.05 mm` proud of ear front, `>= 1.25 mm` engaged; 15/20 moving-link axes critical).",
        "- **Fingertip (`S4t`, 2x):** `NBK SNZCXS-M1.6-4` sorted **`3.80–4.05 mm`** (segregated from `> 4.05` cheek stock; entry csk `<= 0.20 x 45 deg`).",
        "- **Cheek (`S3c`, 4x):** `NBK SNZCXS-M1.6-4` sorted **`3.80–4.10 mm`** (**segregate `4.05 < L <= 4.10 mm` strictly to cheek bin only — never mix into ear or fingertip bins**).",
        "- **Palm seat (`SLH-M2-6`, 2x):** `SLH-M2-6` (`M2x6` low-head 1.3 hex) into palm M2 brass heat-set inserts.",
        "",
        "## Key Shop Constraints & Missing Consumable Specs to Confirm Before Quoting",
        "1. **5-axis / 3+2 access for root fillets:** `middle_spread_yoke`, `middle_mcp_link`, `middle_pip_link`, and `middle_dip_link` carry an **R0.30** concave fillet at the Ø13.14 land step and an **R0.50** arm-step fillet (`R0.50` rolled around `R1.00`/`R1.35` on MCP/PIP). Straight `-X` plunging with a Ø3.0 shank crashes into the `11.7–16.35 mm` tall arm wall; use a **15–35 deg 5-axis tilt** (verified collision-free on exported STEPs) or necked lollipop cutter.",
        "2. **Orthogonal axes:** `middle_spread_yoke` has 90 deg orthogonal rotor and seat axes; `middle_dip_link` has orthogonal rotor (+X) and tongue-tap (±Z) axes.",
        "3. **Critical tolerances & finish masking:** Hold rotor counterbore floor `1.10 ±0.05 mm`, seat plate thickness `2.50 ±0.05 mm`, rotor-land-to-step `6.90 ±0.05 mm`, and Ø1.80 hole true position `Ø0.05 mm` to Ø13.14 land. Mask all seats, bores, and threads before black oxide (H900) or graphite anodise (7075-T6).",
        "4. **Preliminary material choice (governing H900 vs historical 7075-T6):** Governing CAD/BOM grade for `middle_spread_yoke` and `middle_mcp_link` is **17-4PH H900** (462 MPa at 7.06 N sideways exceeds 7075-T651 372 MPa min yield; disregard any historical 7075-T6 MCP references). Confirm whether 17-4PH parts are rough-machined in Condition A + aged to H900 + finish-machined on critical datums/bores/fillets to control distortion. An alternate light-prototype 7075-T6 `middle_mcp_link` saves 20.5 g (71.3 g/hand) only with reduced sideways load limits.",
        "5. **Missing tool-consumable specifications (shop to propose):** Specific micro-cutter SKUs/coatings (`Ø0.60` / `Ø1.00` ball endmills), H900 feeds/speeds/coolant, actual `M1.6x0.35` tap chamfer/end-form and H900-rated cutting tap (no form taps; confirm `3.50–4.10 mm` pilot depth or `3.20–3.40 mm` thread mill), and workholding/masking consumables are **not** specified in this package.",
        "6. **Optional supporting jig (not in STEP folder):** `cup_master` centring cup (`qualification/slim/coupon.py`, Ø16.04–16.06 / Ø14.64–14.66, 0.03 TIR) is common across all 20 axes.",
        "",
        "See `PROCESS_SHEET.md`, `drawings/H20S-FG0{1,2,3}.pdf`, `inspection.json`, `manifest.json`, and `SHA256SUMS` for full measured B-rep ligaments, radii, cutter-reach checks, and file digests.",
    ]
    return "\n".join(lines) + "\n"


def build_rfq(out_dir: Path, include_drawings: bool = True, drawings_dir: Path | None = None) -> dict[str, Any]:
    """Build and verify the compact middle-finger RFQ pack in `out_dir`."""
    out_dir = Path(out_dir)
    step_dir = out_dir / "step"
    step_dir.mkdir(parents=True, exist_ok=True)

    hand_root = Path(profile.__file__).resolve().parents[1]
    drawing_info = _released_drawings(hand_root, drawings_dir=drawings_dir)
    slim_draw_dir = Path(drawings_dir) if drawings_dir is not None else (hand_root / "drawings" / "sheets" / "slim")
    profile_json_path = Path(profile.__file__).resolve().parent / "architecture" / "profile.json"
    active_profile_sha = _sha256(profile_json_path)

    # Verify neutral mechanism assembly integrity before extracting parts
    sources = assembly.components("mechanism", "neutral", None)
    asm_errors = assembly.check(sources, assembly.MECHANISM)
    if asm_errors:
        raise RuntimeError(f"Neutral mechanism assembly check failed: {asm_errors[:5]}")

    by_name = {s.part.name: s.part for s in sources}
    rows: list[dict[str, Any]] = []
    for spec in PARTS:
        part = by_name.get(spec.name)
        if part is None:
            raise RuntimeError(f"Missing required part {spec.name!r} in neutral mechanism assembly")
        if part.process != "machine":
            raise RuntimeError(f"{spec.name!r} has process {part.process!r}, expected 'machine'")
        local_shape = place(part.shape, np.linalg.inv(profile.drive_frame(spec.joint)))
        step_path = step_dir / f"{spec.name}.step"
        cq.exporters.export(local_shape, str(step_path))
        result = inspect_step(spec.name, step_path, expected_volume_mm3=float(local_shape.Volume()))
        result["step_file"] = f"step/{spec.name}.step"
        result["step_sha256"] = _sha256(step_path)
        rows.append(result)

    # Copy portable P4 drawing PDFs and process sheet into the pack
    included_pdfs: list[dict[str, str]] = []
    if include_drawings:
        draw_dir = out_dir / "drawings"
        draw_dir.mkdir(parents=True, exist_ok=True)
        for meta in drawing_info["sheets"]:
            src = slim_draw_dir / f"{meta['sheet']}.pdf"
            dst = draw_dir / f"{meta['sheet']}.pdf"
            shutil.copy2(src, dst)
            included_pdfs.append({
                "sheet": meta["sheet"],
                "revision": meta["revision"],
                "file": meta["pdf_relpath"],
                "sha256": _sha256(dst),
            })

    proc_src = Path(__file__).resolve().parent / "README.md"
    proc_dst = out_dir / "PROCESS_SHEET.md"
    shutil.copy2(proc_src, proc_dst)

    all_pass = all(r["status"] == "PASS" for r in rows)
    drawing_profile_sha = drawing_info["sheets"][0]["profile_json_sha256"]
    canonical_skeleton_sha = hashlib.sha256(
        json.dumps(profile.CONFIG, sort_keys=True).encode("utf-8")
    ).hexdigest()
    manifest = {
        "schema": "hand20.slim.machining_rfq.v2",
        "scope": "representative 5-part sample for one powered Slim middle finger (not full 29-part machined hand set)",
        "sample_status": "preliminary first-article sample quoting only — no procurement, distribution, or production release",
        "status": "PASS" if all_pass else "FAIL",
        "build_hold": True,
        "cam_status": "preliminary — no CAM program, fixture drawing, or vendor quote released",
        "material_status": "preliminary — candidate literature properties only, no mill certificates or lot tests; governing CAD/BOM grade is 17-4PH H900 on spread yoke and MCP link (supersedes historical 7075-T6 MCP references)",
        "missing_tool_consumable_spec": "Micro-cutter SKUs/coatings (Ø0.60/Ø1.00 ball endmills), 17-4PH H900 feeds/speeds/coolant, actual M1.6x0.35 tap chamfer/end-form and H900-rated cutting tap (NO FORM TAPS; PROPOSED 3.50-4.10 mm pilot depth or 3.20-3.40 mm thread mill, CONFIRM WITH ACTUAL TOOL per engineering/small_taps/README.md), and workholding/masking consumables are not specified; shop to propose and confirm.",
        "small_taps_callout_status": "PROPOSED, CONFIRM WITH ACTUAL TOOL (engineering/small_taps/README.md; CAD models Ø1.60 x 3.20 cylinder only; BUILD HOLD)",
        "small_links_out_of_scope": "Out-of-scope digits carry tighter features (e.g. little_pip_link 0.16 mm blind-tap end wall, little_dip_link 0.455 mm palmar exit wall) and require separate review before scaling beyond this 5-part sample.",
        "drawing_revision": drawing_info["revision"],
        "drawing_status": drawing_info["status"],
        "drawing_set": drawing_info["label"],
        "drawing_source_sha256": drawing_info["source_sha256"],
        "included_drawings": included_pdfs,
        "process_sheet": {"file": "PROCESS_SHEET.md", "sha256": _sha256(proc_dst)},
        "source_digests": {
            "slim_profile_json_sha256": active_profile_sha,
            "canonical_skeleton_sha256": canonical_skeleton_sha,
            "slim_links_py_sha256": _sha256(Path(links.__file__)),
            "slim_palm_py_sha256": _sha256(Path(palm.__file__)),
            "slim_tipshape_py_sha256": _sha256(Path(tipshape.__file__)),
            "profile_matches_released_drawings": active_profile_sha == drawing_profile_sha,
        },
        "critical_screw_sub_bins": {
            "S1r_rotor": {
                "sku": "NBK SNZCXS-M1.6-3",
                "qty_middle_finger": 20,
                "accept_mm": "2.80-3.10",
                "gate": "length minus 1.10 floor = 1.70-2.00 mm (hard reject >2.20 mm into J1506; reject -ALK)",
            },
            "S2e_ear": {
                "sku": "NBK SNZCXS-M1.6-4",
                "qty_middle_finger": 16,
                "accept_mm": "3.80-4.05",
                "gate": "<=0.05 mm proud of ear front, >=1.25 mm engaged (15/20 moving-link axes critical); never mix >4.05 cheek stock",
            },
            "S4t_fingertip": {
                "sku": "NBK SNZCXS-M1.6-4",
                "qty_middle_finger": 2,
                "accept_mm": "3.80-4.05",
                "gate": "segregated from >4.05 cheek stock; dorsal tap entry csk <=0.20x45 deg",
            },
            "S3c_cheek": {
                "sku": "NBK SNZCXS-M1.6-4",
                "qty_middle_finger": 4,
                "accept_mm": "3.80-4.10",
                "gate": "segregate 4.05 < L <= 4.10 mm strictly to cheek bin only (never ear or fingertip bins)",
            },
            "palm_seat_m2": {
                "sku": "SLH-M2-6 (M2x6 low-head 1.3 hex)",
                "qty_middle_finger": 2,
                "accept_mm": "nominal",
                "gate": "into palm M2 brass heat-set inserts (RX-M2x4)",
            },
        },
        "optional_supporting_jig": {
            "name": "cup_master",
            "source": "qualification/slim/coupon.py",
            "commonality": "common across all 20 drive axes",
            "note": "Optional machined centring cup (Ø16.04-16.06 barrel / Ø14.64-14.66 collar, 0.03 TIR)",
        },
        "parts": rows,
    }

    (out_dir / "inspection.json").write_text(json.dumps(rows, indent=2) + "\n")
    (out_dir / "manifest.json").write_text(json.dumps(manifest, indent=2) + "\n")
    (out_dir / "RFQ_README.md").write_text(_rfq_readme(manifest))

    # Write portable relative-path SHA256SUMS covering every deliverable in the pack
    checksum_lines = []
    for rel in sorted(p.relative_to(out_dir).as_posix() for p in out_dir.rglob("*") if p.is_file() and p.name != "SHA256SUMS"):
        checksum_lines.append(f"{_sha256(out_dir / rel)}  {rel}")
    (out_dir / "SHA256SUMS").write_text("\n".join(checksum_lines) + "\n")

    if not all_pass:
        bad = [r["name"] for r in rows if r["status"] != "PASS"]
        raise RuntimeError(f"Machining STEP inspection failed for: {bad}")
    return manifest


def main() -> None:
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--out", type=Path, required=True, help="Output directory for compact RFQ pack")
    cli.add_argument("--drawings-dir", type=Path, default=None, help="Optional override directory containing released Slim H20S-FG0{1,2,3}.{pdf,svg,json}")
    args = cli.parse_args()
    m = build_rfq(args.out, drawings_dir=args.drawings_dir)
    print(f"RFQ pack built: {len(m['parts'])} STEP parts, status={m['status']}")


if __name__ == "__main__":
    main()
