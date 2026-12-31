"""Build macro-free native FreeCAD 26.3 inspection assemblies (.FCStd) for Contour 399-solid sets.

Supports TWO explicitly distinguished variants (zero hidden macros, zero host paths or off-host links):
  - --variant v42           : Original exact Contour v4.2 399 baseline (103 machined, 176 sourced incl. 8 dowels, 16 keepouts).
  - --variant fork_revision : Experimental dorsal-slot fork revision 399 (replaces 12 parts: distal_fork, distal_tip,
                              ISO 4762 M1.6x3 tip_screw on all 4 fingers; 387 parts untouched; CAD study only, bare).

Run with FreeCAD 26.3's bundled Python (headless, no GPU/display/network required):
    <freecad_python> build_freecad.py --variant fork_revision --pose neutral \
        --step contour_fork_revision_neutral_complete399.step \
        --bom bom_fork_revision_399.json --poses poses.json \
        --out contour_fork_revision_neutral_399.FCStd
"""
from __future__ import annotations

import argparse
import hashlib
import json
import os
import shutil
import sys
import tempfile
import time
import traceback
from pathlib import Path

CLEANUP: list[str] = []
DIGITS = ("index", "middle", "ring", "little")
ALL_DIGITS = ("index", "middle", "ring", "little", "thumb")
FORK_REV_12 = frozenset(
    f"metal_{d}_{suf}"
    for d in DIGITS
    for suf in ("distal_fork", "distal_tip", "tip_screw")
)

README_TEMPLATE = """CONTOUR 399 ({variant_label}, {pose}) — NATIVE FREECAD INSPECTION ASSEMBLY (DERIVED CAD)

{variant_banner}

Units: mm | Variant: {variant} | Pose: {pose} | Solids: {total} ({mech} mechanical + {ref} reference envelopes)
BOM Totals: 103 machined_metal, 176 sourced_cots_mechanical (incl. 8 metal_v42 dowels),
56 custom_precision_gears, 56 electronic_and_loom (40 real + 16 unmeasured keepouts),
8 polymer_kobra_x_test = 399 total.
Source STEP SHA256: {step_sha256}

MODEL TREE & QUICK TOGGLES (select any folder and press Space)
- Mechanical_383        : Real mechanical, gear, cable, polymer, and actuator solids.
  - Palm                : Palm_Structure, Palm_SpreadDrive, Palm_DIPDrive
  - Thumb               : Thumb_Structure, Thumb_Actuators
  - Index/Middle/Ring/Little:
      <Digit>_Metal_Structure (carriers, bodies, distal fork/tip, caps, dowels, bushes, screws)
      <Digit>_Gears           (pinions, joint gears, hubs, bearings, shims, pins, screws)
      <Digit>_Cable           (drums, crossover wheels, lips, eyelets, strands, stops, tensioner)
      <Digit>_Actuators       (MCP & PIP motors)
- ReferenceEnvelopes_16 : UNMEASURED KEEPOUTS ONLY (35% translucent).
                          1 PCB (ref_env_pcb), 10 plugs (ref_env_plug_J1..J10),
                          5 wrist looms (ref_env_loom_0..4). NOT measured physical electronics.
- BOM_And_Joints        : Read-only spreadsheet with BOM totals, 12 revised-part summary (when fork_revision),
                          pose joint angles, and Contour thumb kinematic rule.

INSPECTION WORKFLOW
1. Section cuts  : View -> Clipping plane (X / Y / Z sliders for dorsal tang slot, ISO 4762 M1.6x3 screw
                   engagement, gear mesh, cable shoes, and PCB keepout clearances).
2. Measurements  : Part workbench / Measure tool -> Linear / Angular on exact B-Rep faces and axes.
3. Part metadata : Select any solid -> Data tab -> HAND20 section (Variant, IsForkRevisionPart,
                   BOMBucket, Material, Process, QualificationHurdle, IsReference).

LIMITATIONS
- Derived static B-Rep snapshot (macro-free, zero sketches/feature history); edit Python/CadQuery to change CAD.
- Fork revision is an experimental CAD study only (bare, no glove/exterior, not machined/printed/load-tested;
  no tightening torque certified in PA12; M1.6x3 stock not verified).
- 16 ref_env_* solids are unmeasured keepout placeholders, never measured physical electronics.
"""


def start_freecad():
    os.environ["QT_QPA_PLATFORM"] = "offscreen"
    uh = tempfile.mkdtemp(prefix="contour-fc81-")
    os.environ["FREECAD_USER_HOME"] = uh
    CLEANUP.append(uh)
    bundled = Path(sys.executable).resolve().parent.parent / "lib"
    sys.path.append(os.environ.get("PATH_TO_FREECAD_LIBDIR", str(bundled)))
    import FreeCAD
    import FreeCADGui

    FreeCADGui.showMainWindow()
    FreeCAD.ParamGet("User parameter:BaseApp/Preferences/Document").SetBool("SaveThumbnail", False)
    return FreeCAD, FreeCADGui


def classify_part(step_name: str, bom_row: dict) -> tuple[str, ...]:
    if step_name.startswith("ref_env_"):
        if step_name == "ref_env_pcb":
            return ("ReferenceEnvelopes_16", "Ref_PCB")
        if step_name.startswith("ref_env_plug_"):
            return ("ReferenceEnvelopes_16", "Ref_Plugs_J1_J10")
        return ("ReferenceEnvelopes_16", "Ref_WristLooms_0_4")

    sub = bom_row.get("subsystem", "")
    if sub == "thumb_core34" or step_name.startswith(("thumb_", "drive_thumb_")):
        if step_name.startswith("drive_thumb_"):
            return ("Mechanical_383", "Thumb", "Thumb_Actuators")
        return ("Mechanical_383", "Thumb", "Thumb_Structure")

    if sub == "palm_v04":
        if any(k in step_name for k in ("_spread", "crank_", "rod_", "yoke_", "pin_carrier_")):
            return ("Mechanical_383", "Palm", "Palm_SpreadDrive")
        if any(k in step_name for k in ("_dip", "wire_harness_")):
            return ("Mechanical_383", "Palm", "Palm_DIPDrive")
        return ("Mechanical_383", "Palm", "Palm_Structure")

    for d in DIGITS:
        if f"_{d}_" in step_name or step_name.endswith(f"_{d}"):
            dtitle = d.title()
            if step_name.startswith("gear_"):
                return ("Mechanical_383", dtitle, f"{dtitle}_Gears")
            if step_name.startswith("c03_"):
                return ("Mechanical_383", dtitle, f"{dtitle}_Cable")
            if step_name.endswith("_motor"):
                return ("Mechanical_383", dtitle, f"{dtitle}_Actuators")
            return ("Mechanical_383", dtitle, f"{dtitle}_Metal_Structure")

    return ("Mechanical_383", "Other")


def digit_of(step_name: str, bom_row: dict) -> str:
    if step_name.startswith("ref_env_"):
        return "palm_reference"
    if bom_row.get("subsystem") == "thumb_core34" or "thumb" in step_name:
        return "thumb"
    for d in DIGITS:
        if f"_{d}_" in step_name or step_name.endswith(f"_{d}"):
            return d
    return "palm"


def attach_metadata(obj, step_name: str, bom_name: str, bom_row: dict, pose: str, variant: str):
    is_ref = step_name.startswith("ref_env_")
    is_rev12 = (variant == "fork_revision") and (step_name in FORK_REV_12)
    var_str = "fork_revision_experimental_bare" if variant == "fork_revision" else "v42_baseline"
    # Strictly assign mass/material from canonical BOM (never aluminum mass on plastic caps)
    if is_ref:
        mass_est = "N/A (unmeasured keepout envelope)"
    elif "mass_pa12_g" in bom_row:
        mass_est = f"{bom_row['mass_pa12_g']} g (PA12-MJF assumed)"
    elif "mass_7075_g" in bom_row:
        mass_est = f"{bom_row['mass_7075_g']} g (7075-T6 assumed)"
    elif "volume_note" in bom_row:
        mass_est = f"N/A ({bom_row['volume_note']})"
    else:
        mass_est = ""
    props = {
        "Variant": var_str,
        "PartName": step_name,
        "BOMName": bom_name,
        "BOMBucket": "reference_envelope_keepout" if is_ref else str(bom_row.get("bucket", "")),
        "Subsystem": str(bom_row.get("subsystem", "")),
        "Family": str(bom_row.get("family", "")),
        "Digit": digit_of(step_name, bom_row),
        "MaterialHint": str(bom_row.get("material_hint", "")),
        "Material": (
            f"UNMEASURED REFERENCE ENVELOPE: {bom_row.get('material', '')}"
            if is_ref
            else str(bom_row.get("material", ""))
        ),
        "MassEstimate": mass_est,
        "Process": "reference_keepout_only" if is_ref else str(bom_row.get("process", "")),
        "Role": "reference_envelope" if is_ref else ("fork_revision_12" if is_rev12 else "mechanical"),
        "RevisionStatus": str(bom_row.get("status", "")),
        "QualificationHurdle": str(bom_row.get("qualification_hurdle", "")),
        "Pose": pose,
        "Units": "mm",
    }
    for pname, pval in props.items():
        obj.addProperty("App::PropertyString", pname, "HAND20")
        setattr(obj, pname, pval)
        obj.setEditorMode(pname, 1)
    obj.addProperty("App::PropertyBool", "IsReference", "HAND20")
    obj.IsReference = is_ref
    obj.setEditorMode("IsReference", 1)
    obj.addProperty("App::PropertyBool", "IsForkRevisionPart", "HAND20")
    obj.IsForkRevisionPart = is_rev12
    obj.setEditorMode("IsForkRevisionPart", 1)


def populate_bom_and_joints_sheet(doc, bom_data: dict, poses_data: dict | None, pose: str, variant: str):
    sheet = doc.addObject("Spreadsheet::Sheet", "BOM_And_Joints")
    v_tag = (
        "fork_revision (12 parts revised: dorsal-slot fork, tang cap, ISO 4762 M1.6x3 screw; 387 untouched)"
        if variant == "fork_revision"
        else "v42_baseline (original 399)"
    )
    sheet.Label = f"BOM_And_Joints ({variant}, read-only)"
    sheet.set("A1", f"Contour 399 Native FreeCAD Inspection — {v_tag}")
    sheet.set("B1", f"Pose: {pose}")
    sheet.set("C1", "Units: mm")
    sheet.set("D1", "383 Mechanical + 16 Unmeasured Keepouts = 399 Exact B-Reps")

    sheet.set("A3", "BOM_Bucket")
    sheet.set("B3", "Part_Instances")
    sheet.set("C3", "Unique_Families")
    sheet.set("D3", "Note")
    r = 4
    for bucket, info in (bom_data.get("bucket_totals_399") or {}).items():
        sheet.set(f"A{r}", str(bucket))
        sheet.set(f"B{r}", str(info.get("part_instances", 0)))
        sheet.set(f"C{r}", str(info.get("unique_groups", 0)))
        if bucket == "machined_metal":
            note = "103 machined parts (includes 4 revised dorsal-slot distal_fork in fork_revision)"
        elif bucket == "sourced_cots_mechanical":
            note = "176 sourced parts (incl. 8 dowels & 4 ISO 4762 M1.6x3 tip_screw in fork_revision)"
        elif bucket == "electronic_and_loom":
            note = "40 real actuators/leads/harnesses + 16 unmeasured keepouts (ReferenceEnvelopes_16)"
        elif bucket == "polymer_kobra_x_test" and variant == "fork_revision":
            note = "Includes 4 revised dorsal-tang distal_tip caps (bare, experimental CAD study only)"
        else:
            note = "Canonical parts under Mechanical_383"
        sheet.set(f"D{r}", note)
        r += 1

    if variant == "fork_revision":
        r += 1
        sheet.set(f"A{r}", "Fork_Revision_12_Parts")
        sheet.set(f"B{r}", "Bucket")
        sheet.set(f"C{r}", "Material")
        sheet.set(f"D{r}", "Engineering_Note")
        r += 1
        for row in bom_data.get("all_399_parts", []):
            if row["name"] in FORK_REV_12:
                sheet.set(f"A{r}", row["name"])
                sheet.set(f"B{r}", row["bucket"])
                sheet.set(f"C{r}", str(row.get("material", ""))[:110])
                sheet.set(f"D{r}", str(row.get("qualification_hurdle", ""))[:140])
                r += 1

    r += 1
    sheet.set(f"A{r}", "Joint_Name")
    sheet.set(f"B{r}", "Digit")
    sheet.set(f"C{r}", f"Angle_{pose}_deg")
    sheet.set(f"D{r}", "Intentional_Axis_And_Notes")
    r += 1
    pose_dict = ((poses_data or {}).get("poses") or {}).get(pose, {})
    for d in ALL_DIGITS:
        jnames = ("opposition", "cmc", "mcp", "ip") if d == "thumb" else ("spread", "mcp", "pip", "dip")
        vals = pose_dict.get(d, [0.0, 0.0, 0.0, 0.0])
        for idx, jn in enumerate(jnames):
            axis_note = (
                "Direct-drive thumb; Contour rule: CMC>=-5 deg when opp>=40 deg, opp<=83.5 deg"
                if d == "thumb"
                else ("Spread (-Z)" if idx == 0 else ("Miter-bevel driven (-X)" if idx in (1, 2) else "Cable-driven DIP (-X)"))
            )
            sheet.set(f"A{r}", f"{d}_{jn}")
            sheet.set(f"B{r}", d)
            sheet.set(f"C{r}", f"{float(vals[idx]):g}")
            sheet.set(f"D{r}", axis_note)
            r += 1


def build(args) -> int:
    t0 = time.time()
    step_path = args.step.resolve()
    bom_path = args.bom.resolve()
    out_path = args.out.resolve()
    if out_path.suffix != ".FCStd":
        raise SystemExit("Output path must end in .FCStd")

    bom_data = json.loads(bom_path.read_text())
    bom_by_name = {row["name"]: row for row in bom_data.get("all_399_parts", [])}
    if len(bom_by_name) != 399:
        raise SystemExit(f"Expected 399 entries in BOM all_399_parts, got {len(bom_by_name)}")
    bt = bom_data.get("bucket_totals_399") or {}
    if bt.get("machined_metal", {}).get("part_instances") != 103 or bt.get("sourced_cots_mechanical", {}).get("part_instances") != 176:
        raise SystemExit(f"Expected 103 machined / 176 sourced BOM counts, got {bt}")

    poses_data = json.loads(args.poses.resolve().read_text()) if args.poses else None
    step_sha256 = hashlib.sha256(step_path.read_bytes()).hexdigest()

    app, gui = start_freecad()
    import ImportGui

    tmp_doc = app.newDocument("step_import")
    ImportGui.insert(name=str(step_path), docName=tmp_doc.Name, merge=True, useLinkGroup=False)
    feats = [o for o in tmp_doc.Objects if o.isDerivedFrom("Part::Feature")]
    if len(feats) != 399:
        raise SystemExit(f"Expected 399 Part::Feature solids from {step_path.name}, got {len(feats)}")

    imported: list[tuple[str, object, tuple[float, float, float]]] = []
    seen: set[str] = set()
    for o in feats:
        lbl = o.Label
        if lbl in seen:
            raise SystemExit(f"Duplicate STEP label: {lbl}")
        seen.add(lbl)
        sh = o.Shape.copy()
        gp = o.getGlobalPlacement()
        if not gp.isIdentity():
            sh.Placement = gp * sh.Placement
        rgb = (0.6, 0.6, 0.6)
        if o.ViewObject and o.ViewObject.ShapeAppearance:
            dc = o.ViewObject.ShapeAppearance[0].DiffuseColor
            rgb = (float(dc[0]), float(dc[1]), float(dc[2]))
        imported.append((lbl, sh, rgb))
    app.closeDocument(tmp_doc.Name)

    doc = app.newDocument(f"Contour_{args.variant}_{args.pose}")
    doc.UndoMode = 0

    note = doc.addObject("App::TextDocument", "README")
    v_label = "EXPERIMENTAL FORK REVISION (12 PARTS REVISED, BARE)" if args.variant == "fork_revision" else "ORIGINAL v4.2 BASELINE"
    note.Label = f"READ ME: Contour {v_label} ({args.pose})"
    populate_bom_and_joints_sheet(doc, bom_data, poses_data, args.pose, args.variant)

    folder_labels = {
        "Mechanical_383": f"Mechanical_383 ({args.variant} real hardware — Space to toggle)",
        "ReferenceEnvelopes_16": "ReferenceEnvelopes_16 (UNMEASURED KEEPOUTS — Space to toggle)",
        "Ref_PCB": "Ref_PCB (1 unmeasured keepout)",
        "Ref_Plugs_J1_J10": "Ref_Plugs_J1_J10 (10 unmeasured keepouts)",
        "Ref_WristLooms_0_4": "Ref_WristLooms_0_4 (5 unmeasured keepouts)",
    }
    folders: dict[tuple[str, ...], object] = {}

    def ensure_folder(path_tuple: tuple[str, ...]):
        if path_tuple in folders:
            return folders[path_tuple]
        parent = ensure_folder(path_tuple[:-1]) if len(path_tuple) > 1 else None
        key = path_tuple[-1]
        obj = doc.addObject("App::Part", key)
        obj.Label = folder_labels.get(key, key)
        if parent is not None:
            parent.addObject(obj)
        folders[path_tuple] = obj
        return obj

    ensure_folder(("Mechanical_383",))
    for sub in ("Palm_Structure", "Palm_SpreadDrive", "Palm_DIPDrive"):
        ensure_folder(("Mechanical_383", "Palm", sub))
    for sub in ("Thumb_Structure", "Thumb_Actuators"):
        ensure_folder(("Mechanical_383", "Thumb", sub))
    for d in DIGITS:
        dt = d.title()
        for sub in (f"{dt}_Metal_Structure", f"{dt}_Gears", f"{dt}_Cable", f"{dt}_Actuators"):
            ensure_folder(("Mechanical_383", dt, sub))
    for sub in ("Ref_PCB", "Ref_Plugs_J1_J10", "Ref_WristLooms_0_4"):
        ensure_folder(("ReferenceEnvelopes_16", sub))

    mech_count = 0
    ref_count = 0
    for step_name, shape, rgb in sorted(imported, key=lambda x: x[0]):
        bom_name = step_name[len("ref_env_") :] if step_name.startswith("ref_env_") else step_name
        if bom_name not in bom_by_name:
            raise SystemExit(f"Part {step_name} (BOM key {bom_name}) missing from BOM JSON")
        bom_row = bom_by_name[bom_name]
        ftuple = classify_part(step_name, bom_row)
        target = ensure_folder(ftuple)

        feat = doc.addObject("Part::Feature", step_name)
        feat.Label = step_name
        feat.Shape = shape
        feat.ViewObject.ShapeColor = rgb
        if step_name.startswith("ref_env_"):
            feat.ViewObject.Transparency = 35
            ref_count += 1
        else:
            mech_count += 1
        attach_metadata(feat, step_name, bom_name, bom_row, args.pose, args.variant)
        target.addObject(feat)

    if mech_count != 383 or ref_count != 16:
        raise SystemExit(f"Expected 383 mech + 16 ref_env, got {mech_count} + {ref_count}")

    v_banner = (
        "VARIANT: EXPERIMENTAL FORK REVISION (12 PARTS REVISED, 387 UNTOUCHED) — BARE CAD STUDY ONLY.\n"
        "Replaces distal_fork (dorsal slot, 1.1 mm nose), distal_tip (dorsal tang cap), and tip_screw\n"
        "(standardized ISO 4762 M1.6x3 from above) on index, middle, ring, and little. Preserves DIP axis,\n"
        "wheel, tendon anchors, tensioner access, split plane (y=16.20), and finger lengths."
        if args.variant == "fork_revision"
        else "VARIANT: ORIGINAL EXACT CONTOUR v4.2 BASELINE (399 solids, corrected bom68 metadata)."
    )
    note.Text = README_TEMPLATE.format(
        variant_label=v_label,
        variant_banner=v_banner,
        variant=args.variant,
        pose=args.pose,
        total=mech_count + ref_count,
        mech=mech_count,
        ref=ref_count,
        step_sha256=step_sha256,
    )
    doc.License = ""
    doc.LicenseURL = ""
    doc.Comment = (
        f"Contour {args.variant} ({args.pose}) native FreeCAD inspection assembly: "
        f"383 mechanical + 16 unmeasured keepouts = 399 exact B-Reps; 103 machined / 176 sourced. "
        + (
            "Experimental fork_revision (12 revised parts: dorsal-slot fork, tang cap, ISO 4762 M1.6x3 screw; bare CAD study)."
            if args.variant == "fork_revision"
            else "Original v4.2 baseline."
        )
    )
    doc.recompute()

    view = gui.getDocument(doc.Name).ActiveView
    if view is not None:
        view.viewIsometric()
        view.fitAll()

    out_path.parent.mkdir(parents=True, exist_ok=True)
    doc.saveAs(str(out_path))
    app.closeDocument(doc.Name)
    elapsed = time.time() - t0
    print(
        f"BUILT [{args.variant}/{args.pose}] {out_path.name}: {mech_count} mech + {ref_count} ref_env = 399 "
        f"({out_path.stat().st_size // 1024} KB) in {elapsed:.1f}s",
        flush=True,
    )
    return 0


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--variant", required=True, choices=("v42", "fork_revision"))
    ap.add_argument("--pose", required=True, help="Pose name (neutral, graceful)")
    ap.add_argument("--step", required=True, type=Path, help="Input complete399 STEP file")
    ap.add_argument("--bom", required=True, type=Path, help="Input BOM JSON")
    ap.add_argument("--poses", type=Path, help="Optional poses.json")
    ap.add_argument("--out", required=True, type=Path, help="Output .FCStd path")
    args = ap.parse_args()
    try:
        code = build(args)
    except SystemExit as e:
        print(f"ERROR: {e}", file=sys.stderr)
        code = 1
    except Exception:
        traceback.print_exc()
        code = 2
    for d in CLEANUP:
        shutil.rmtree(d, ignore_errors=True)
    sys.stdout.flush()
    sys.stderr.flush()
    os._exit(code)


if __name__ == "__main__":
    sys.path.insert(0, str(Path(__file__).resolve().parent))
    import build_freecad

    build_freecad.main()
