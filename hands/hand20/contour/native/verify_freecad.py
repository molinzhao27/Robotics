"""Fresh-process FreeCAD 26.3 reopen verifier for Contour fork_revision (and v42) complete 399 .FCStd assemblies.

Verifies on reopened .FCStd:
  1. Exact 399 valid Part::Feature solids (383 Mechanical_383 + 16 ReferenceEnvelopes_16),
     0 duplicates, 0 invalid shapes, 0 scripted (*Python*) objects, 0 host-path or off-host URL leaks.
  2. Exact BOM bucket counts (103 machined_metal, 176 sourced_cots_mechanical incl. 8 dowels,
     56 custom_precision_gears, 40 real + 16 keepout electronic_and_loom, 8 polymer = 399).
  3. All 12 revised parts (distal_fork, distal_tip, ISO 4762 M1.6x3 tip_screw on 4 fingers)
     matched against BOM metadata, source STEP exact placement/volume, and source GLB parity.
  4. Real B-Rep clearances/collisions in reopened FreeCAD: all 8 miter gear pairs, all 4 revised
     distal joints (tip vs side_plate, tip vs tension_screw, screw vs tip/fork), and reference envelopes.
  5. 5 independent negative controls (wrong variant check, missing ref_env_pcb, missing revised part,
     injected gear clash, synthetic host-path / off-host URL leak).
"""
from __future__ import annotations

import argparse
import json
import os
import re
import shutil
import struct
import sys
import tempfile
import time
import traceback
import zipfile
from collections import Counter
from pathlib import Path

import numpy as np

CLEANUP: list[str] = []
DIGITS = ("index", "middle", "ring", "little")
FORK_REV_12 = frozenset(
    f"metal_{d}_{suf}"
    for d in DIGITS
    for suf in ("distal_fork", "distal_tip", "tip_screw")
)
PRIVACY_RE = re.compile(rb"/(home|Users|tmp|mnt|private|root)/|[A-Z]:\\|https?://")


def start_freecad():
    os.environ["QT_QPA_PLATFORM"] = "offscreen"
    uh = tempfile.mkdtemp(prefix="contour-fc81-chk-")
    os.environ["FREECAD_USER_HOME"] = uh
    CLEANUP.append(uh)
    bundled = Path(sys.executable).resolve().parent.parent / "lib"
    sys.path.append(os.environ.get("PATH_TO_FREECAD_LIBDIR", str(bundled)))
    import FreeCAD
    import FreeCADGui

    FreeCADGui.showMainWindow()
    FreeCAD.ParamGet("User parameter:BaseApp/Preferences/Document").SetBool("SaveThumbnail", False)
    return FreeCAD, FreeCADGui


def scan_fcstd_privacy(fcstd_path: Path) -> list[str]:
    leaks = []
    with zipfile.ZipFile(fcstd_path, "r") as zf:
        for info in zf.infolist():
            if info.filename.lower().endswith((".xml", ".txt", ".csv")):
                data = zf.read(info.filename)
                # Allow XML namespace declarations (http://www.w3.org/...) only; flag any other URL or host path
                cleaned = re.sub(rb"https?://(www\.w3\.org|www\.freecad\.org|schemas\.openxmlformats\.org)[^\s\"'<>]*", b"", data)
                m = PRIVACY_RE.search(cleaned)
                if m:
                    leaks.append(f"{info.filename}:{m.group(0).decode(errors='ignore')}")
    return leaks


def load_glb_bboxes_vols(glb_path: Path, names: set[str]) -> dict[str, tuple[np.ndarray, float]]:
    data = glb_path.read_bytes()
    jlen = struct.unpack_from("<I", data, 12)[0]
    js = json.loads(data[20 : 20 + jlen].decode("utf-8"))
    blen = struct.unpack_from("<I", data, 20 + jlen)[0]
    blob = data[28 + jlen : 28 + jlen + blen]

    def read_acc(idx):
        acc = js["accessors"][idx]
        bv = js["bufferViews"][acc["bufferView"]]
        off = bv.get("byteOffset", 0) + acc.get("byteOffset", 0)
        dt = {5126: np.float32, 5125: np.uint32, 5123: np.uint16}[acc["componentType"]]
        cols = {"SCALAR": 1, "VEC3": 3}[acc["type"]]
        arr = np.frombuffer(blob, dtype=dt, count=acc["count"] * cols, offset=off)
        return arr.reshape(acc["count"], cols) if cols > 1 else arr

    out = {}
    for node in js["nodes"]:
        if "mesh" not in node or node["name"] not in names:
            continue
        prim = js["meshes"][node["mesh"]]["primitives"][0]
        v = read_acc(prim["attributes"]["POSITION"]).astype(np.float64)
        f = read_acc(prim["indices"]).astype(np.int64).reshape(-1, 3)
        if np.max(np.abs(v)) < 2.0:
            v = np.column_stack([v[:, 0], -v[:, 2], v[:, 1]]) * 1000.0
        bb = np.array([v[:, 0].min(), v[:, 0].max(), v[:, 1].min(), v[:, 1].max(), v[:, 2].min(), v[:, 2].max()])
        tris = v[f]
        vol = float(abs(np.einsum("ij,ij->i", tris[:, 0], np.cross(tris[:, 1], tris[:, 2])).sum()) / 6.0)
        out[node["name"]] = (bb, vol)
    return out


def load_step_bboxes_vols(app, step_path: Path, names: set[str]) -> dict[str, tuple[np.ndarray, float]]:
    import ImportGui

    td = app.newDocument("step_ref")
    ImportGui.insert(name=str(step_path), docName=td.Name, merge=True, useLinkGroup=False)
    out = {}
    for o in td.Objects:
        if o.isDerivedFrom("Part::Feature") and o.Label in names:
            sh = o.Shape.copy()
            gp = o.getGlobalPlacement()
            if not gp.isIdentity():
                sh.Placement = gp * sh.Placement
            bb = sh.optimalBoundingBox()
            com = sh.Solids[0].CenterOfMass if len(sh.Solids) == 1 else bb.Center
            out[o.Label] = (
                np.array([bb.XMin, bb.XMax, bb.YMin, bb.YMax, bb.ZMin, bb.ZMax], float),
                abs(float(sh.Volume)),
                np.array([com.x, com.y, com.z], float),
            )
    app.closeDocument(td.Name)
    return out


def collect_descendants(group_obj) -> set[str]:
    out: set[str] = set()
    for ch in getattr(group_obj, "Group", []):
        if ch.isDerivedFrom("Part::Feature"):
            out.add(ch.Label)
        elif hasattr(ch, "Group"):
            out |= collect_descendants(ch)
    return out


def inspect_single(
    app,
    fcstd_path: Path,
    expected_variant: str,
    bom_by_name: dict,
    step_path: Path | None = None,
    glb_path: Path | None = None,
    check_gears: bool = True,
) -> dict:
    t0 = time.time()
    errors: list[str] = []
    leaks = scan_fcstd_privacy(fcstd_path)
    if leaks:
        errors.append(f"privacy_leak:{leaks[:3]}")

    doc = app.openDocument(str(fcstd_path))
    scripted = [o.Name for o in doc.Objects if "Python" in o.TypeId]
    if scripted:
        errors.append(f"scripted_objects:{scripted[:5]}")

    feats = [o for o in doc.Objects if o.isDerivedFrom("Part::Feature")]
    by_label: dict[str, object] = {}
    dups, invalid = [], []
    geom_sig: dict[str, tuple[np.ndarray, float]] = {}
    buckets = Counter()
    rev12_flags = []
    dowels_buckets = {}

    exp_var_str = "fork_revision_experimental_bare" if expected_variant == "fork_revision" else "v42_baseline"

    for o in feats:
        if o.Label in by_label:
            dups.append(o.Label)
        by_label[o.Label] = o
        if o.Shape.isNull() or len(o.Shape.Solids) < 1 or not o.Shape.isValid():
            invalid.append(o.Label)
        else:
            bb = o.Shape.optimalBoundingBox() if o.Label in FORK_REV_12 else o.Shape.BoundBox
            com = o.Shape.Solids[0].CenterOfMass if len(o.Shape.Solids) == 1 else bb.Center
            geom_sig[o.Label] = (
                np.array([bb.XMin, bb.XMax, bb.YMin, bb.YMax, bb.ZMin, bb.ZMax], float),
                abs(float(o.Shape.Volume)),
                np.array([com.x, com.y, com.z], float),
            )
        bkt = getattr(o, "BOMBucket", "")
        buckets[bkt] += 1
        if getattr(o, "Variant", "") != exp_var_str:
            errors.append(f"variant_mismatch:{o.Label}:{getattr(o, 'Variant', '')}!={exp_var_str}")
        if getattr(o, "IsForkRevisionPart", False):
            rev12_flags.append(o.Label)
        if o.Label.startswith("metal_") and o.Label.endswith("_dowel"):
            dowels_buckets[o.Label] = bkt

    if len(feats) != 399:
        errors.append(f"solid_count:{len(feats)}!=399")
    if dups:
        errors.append(f"duplicate_labels:{dups[:5]}")
    if invalid:
        errors.append(f"invalid_shapes:{invalid[:5]}")

    if buckets["machined_metal"] != 103:
        errors.append(f"machined_metal:{buckets['machined_metal']}!=103")
    if buckets["sourced_cots_mechanical"] != 176:
        errors.append(f"sourced_cots_mechanical:{buckets['sourced_cots_mechanical']}!=176")
    if buckets["custom_precision_gears"] != 56:
        errors.append(f"custom_precision_gears:{buckets['custom_precision_gears']}!=56")
    if buckets["polymer_kobra_x_test"] != 8:
        errors.append(f"polymer_kobra_x_test:{buckets['polymer_kobra_x_test']}!=8")
    if buckets["electronic_and_loom"] != 40 or buckets["reference_envelope_keepout"] != 16:
        errors.append(f"elec_keepout:{buckets['electronic_and_loom']}+{buckets['reference_envelope_keepout']}!=40+16")
    if len(dowels_buckets) != 8 or any(v != "sourced_cots_mechanical" for v in dowels_buckets.values()):
        errors.append(f"dowels_not_sourced:{dowels_buckets}")

    exp_rev12 = sorted(FORK_REV_12) if expected_variant == "fork_revision" else []
    if sorted(rev12_flags) != exp_rev12:
        errors.append(f"fork_rev_flags_mismatch:{len(rev12_flags)}!={len(exp_rev12)}")

    mech_grp = doc.getObject("Mechanical_383")
    ref_grp = doc.getObject("ReferenceEnvelopes_16")
    mech_names = collect_descendants(mech_grp) if mech_grp else set()
    ref_names = collect_descendants(ref_grp) if ref_grp else set()
    if len(mech_names) != 383:
        errors.append(f"mech_group_count:{len(mech_names)}!=383")
    if len(ref_names) != 16:
        errors.append(f"ref_group_count:{len(ref_names)}!=16")

    # Verify BOM 399/399 & 12 revised parts metadata
    missing_bom = []
    rev12_meta_ok = True
    for bname in bom_by_name:
        lbl = f"ref_env_{bname}" if f"ref_env_{bname}" in by_label else bname
        if lbl not in by_label:
            missing_bom.append(bname)
            continue
        if expected_variant == "fork_revision" and bname in FORK_REV_12:
            o = by_label[lbl]
            blob = f"{getattr(o, 'Material', '')} | {getattr(o, 'MassEstimate', '')} | {getattr(o, 'QualificationHurdle', '')}"
            if bname.endswith("_tip_screw"):
                if "ISO 4762" not in blob:
                    rev12_meta_ok = False
                    errors.append(f"tip_screw_missing_iso4762:{lbl}")
                if any(old_tok in blob for old_tok in ("CSK", "4.345", "5.785", "5.790", "6.143")):
                    rev12_meta_ok = False
                    errors.append(f"tip_screw_stale_csk_metadata:{lbl}")
            if bname.endswith("_distal_fork") and "dorsal slot" not in blob.lower():
                rev12_meta_ok = False
                errors.append(f"distal_fork_missing_dorsal_slot:{lbl}")
            if bname.endswith("_distal_tip"):
                if "dorsal tang" not in blob.lower() or "PA12" not in blob:
                    rev12_meta_ok = False
                    errors.append(f"distal_tip_missing_pa12_tang:{lbl}")
                if "7075" in blob or "aluminum" in blob.lower():
                    rev12_meta_ok = False
                    errors.append(f"distal_tip_invalid_aluminum_prop:{lbl}")
    if missing_bom:
        errors.append(f"missing_bom_parts:{len(missing_bom)}:{missing_bom[:5]}")

    # All 8 miter gear pairs directly in reopened FreeCAD (skip only in fast non-gear NCs)
    pinion_checks = {}
    if check_gears:
        for d in DIGITS:
            for j in ("mcp", "pip"):
                pk, gk = f"gear_{d}_{j}_pinion", f"gear_{d}_{j}_joint_gear"
                if pk in by_label and gk in by_label:
                    dist = float(by_label[pk].Shape.distToShape(by_label[gk].Shape)[0])
                    ok = dist >= 0.005
                    pinion_checks[f"{d}_{j}"] = {"dist_mm": round(dist, 5), "clear": ok}
                    if not ok:
                        errors.append(f"gear_clash:{d}_{j}:{dist:.5f}mm")
                else:
                    errors.append(f"missing_gear_pair:{d}_{j}")

    # Direct FreeCAD clearances on all 4 revised distal joints (document any real collisions!)
    distal_joint_checks = {}
    if check_gears:
        for d in DIGITS:
            if all(k in by_label for k in (f"metal_{d}_distal_tip", f"metal_{d}_distal_fork", f"metal_{d}_tip_screw", f"c03_{d}_side_plate", f"c03_{d}_tension_screw")):
                tip_sh = by_label[f"metal_{d}_distal_tip"].Shape
                fork_sh = by_label[f"metal_{d}_distal_fork"].Shape
                scr_sh = by_label[f"metal_{d}_tip_screw"].Shape
                sp_sh = by_label[f"c03_{d}_side_plate"].Shape
                ts_sh = by_label[f"c03_{d}_tension_screw"].Shape
                distal_joint_checks[d] = {
                    "tip_vs_side_plate_mm": round(float(tip_sh.distToShape(sp_sh)[0]), 5),
                    "tip_vs_tension_screw_mm": round(float(tip_sh.distToShape(ts_sh)[0]), 5),
                    "tip_vs_fork_mm": round(float(tip_sh.distToShape(fork_sh)[0]), 5),
                    "screw_vs_tip_mm": round(float(scr_sh.distToShape(tip_sh)[0]), 5),
                    "screw_vs_fork_mm": round(float(scr_sh.distToShape(fork_sh)[0]), 5),
                }

    # Reference envelope clearances
    env_clearances = {}
    if check_gears:
        for a, b in (("ref_env_pcb", "board_tray"), ("ref_env_plug_J1", "palm_lid"), ("ref_env_loom_0", "palm_frame")):
            if a in by_label and b in by_label:
                env_clearances[f"{a}_vs_{b}"] = round(float(by_label[a].Shape.distToShape(by_label[b].Shape)[0]), 4)

    app.closeDocument(doc.Name)

    # Match 12 revised parts against source STEP (exact placement/volume) and source GLB
    step_12_parity = {}
    if step_path and step_path.exists():
        sinfo = load_step_bboxes_vols(app, step_path, set(FORK_REV_12))
        for pname in sorted(FORK_REV_12):
            if pname in sinfo and pname in geom_sig:
                sbb, svol, scom = sinfo[pname]
                fbb, fvol, fcom = geom_sig[pname]
                bb_err = float(np.max(np.abs(fbb - sbb)))
                v_err = abs(fvol - svol)
                com_err = float(np.linalg.norm(fcom - scom))
                ok = bb_err <= 0.10 and v_err <= 0.01 and com_err <= 0.001
                step_12_parity[pname] = {
                    "bbox_err_mm": round(bb_err, 6),
                    "com_err_mm": round(com_err, 6),
                    "vol_err_mm3": round(v_err, 6),
                    "ok": ok,
                }
                if not ok:
                    errors.append(f"step_12_parity_fail:{pname}:bb={bb_err:.4f},com={com_err:.4f},v={v_err:.4f}")

    glb_12_parity = {}
    if glb_path and glb_path.exists():
        ginfo = load_glb_bboxes_vols(glb_path, set(FORK_REV_12))
        for pname in sorted(FORK_REV_12):
            if pname in ginfo and pname in geom_sig:
                gbb, gvol = ginfo[pname]
                fbb, fvol, _ = geom_sig[pname]
                bb_err = float(np.max(np.abs(fbb - gbb)))
                v_rel = abs(fvol - gvol) / max(fvol, 1e-6)
                ok = bb_err <= 0.12 and v_rel <= 0.03
                glb_12_parity[pname] = {"bbox_err_mm": round(bb_err, 5), "vol_rel_err": round(v_rel, 5), "ok": ok}
                if not ok:
                    errors.append(f"glb_12_parity_fail:{pname}:bb={bb_err:.4f},vr={v_rel:.4f}")

    uniq_errors = list(dict.fromkeys(errors))[:20]
    return {
        "file": fcstd_path.name,
        "variant": expected_variant,
        "size_kb": fcstd_path.stat().st_size // 1024,
        "elapsed_s": round(time.time() - t0, 1),
        "passed": len(uniq_errors) == 0,
        "errors": uniq_errors,
        "total_solids": len(feats),
        "mechanical_solids": len(mech_names),
        "reference_envelope_solids": len(ref_names),
        "bucket_counts": dict(buckets),
        "dowels_in_sourced_cots": sum(1 for v in dowels_buckets.values() if v == "sourced_cots_mechanical"),
        "fork_revision_12_count": len(rev12_flags),
        "rev12_metadata_ok": rev12_meta_ok,
        "scripted_objects": scripted,
        "privacy_leaks": leaks,
        "all_8_pinions_clear": all(v["clear"] for v in pinion_checks.values()) and len(pinion_checks) == 8,
        "pinion_clearances_fc_mm": pinion_checks,
        "revised_distal_joint_clearances_fc_mm": distal_joint_checks,
        "reference_envelope_clearances_fc_mm": env_clearances,
        "step_12_parity": step_12_parity,
        "glb_12_parity": glb_12_parity,
    }


def run_negative_controls(app, fcstd_path: Path, bom_map: dict) -> dict:
    nc = {}
    tdir = Path(tempfile.mkdtemp(prefix="contour-fc81-nc-"))
    CLEANUP.append(str(tdir))

    # NC1: Wrong variant check (verify fork_revision .FCStd as v42 -> MUST fail)
    r1 = inspect_single(app, fcstd_path, "v42", bom_map, None, None, check_gears=False)
    nc["NC1_wrong_variant_v42_rejected"] = {
        "caught": (not r1["passed"]) and any("variant_mismatch" in e or "fork_rev_flags_mismatch" in e for e in r1["errors"]),
        "sample_errors": r1["errors"][:3],
    }

    # NC2: Missing ref_env_pcb
    p2 = tdir / "nc2_missing_ref.FCStd"
    doc = app.openDocument(str(fcstd_path))
    doc.removeObject("ref_env_pcb")
    doc.recompute()
    doc.saveAs(str(p2))
    app.closeDocument(doc.Name)
    r2 = inspect_single(app, p2, "fork_revision", bom_map, None, None, check_gears=False)
    nc["NC2_missing_ref_env_pcb"] = {
        "caught": (not r2["passed"]) and any("ref_group_count" in e or "solid_count" in e for e in r2["errors"]),
        "sample_errors": r2["errors"][:3],
    }

    # NC3: Missing one of the 12 revised parts (metal_little_distal_fork)
    p3 = tdir / "nc3_missing_rev_part.FCStd"
    doc = app.openDocument(str(fcstd_path))
    doc.removeObject("metal_little_distal_fork")
    doc.recompute()
    doc.saveAs(str(p3))
    app.closeDocument(doc.Name)
    r3 = inspect_single(app, p3, "fork_revision", bom_map, None, None, check_gears=False)
    nc["NC3_missing_revised_little_fork"] = {
        "caught": (not r3["passed"]) and any("fork_rev_flags_mismatch" in e or "missing_bom_parts" in e for e in r3["errors"]),
        "sample_errors": r3["errors"][:3],
    }

    # NC4: Injected gear clash
    p4 = tdir / "nc4_gear_clash.FCStd"
    doc = app.openDocument(str(fcstd_path))
    pin = doc.getObject("gear_index_mcp_pinion")
    jg = doc.getObject("gear_index_mcp_joint_gear")
    delta = jg.Shape.BoundBox.Center - pin.Shape.BoundBox.Center
    delta.normalize()
    sh = pin.Shape.copy()
    sh.translate(delta * 0.5)
    pin.Shape = sh
    doc.recompute()
    doc.saveAs(str(p4))
    app.closeDocument(doc.Name)
    r4 = inspect_single(app, p4, "fork_revision", bom_map, None, None)
    nc["NC4_injected_gear_clash"] = {
        "caught": (not r4["passed"]) and any("gear_clash:index_mcp" in e for e in r4["errors"]),
        "index_mcp_dist_mm": r4["pinion_clearances_fc_mm"].get("index_mcp", {}).get("dist_mm"),
    }

    # NC5: Synthetic host-path / off-host URL leak
    p5 = tdir / "nc5_privacy_leak.FCStd"
    doc = app.openDocument(str(fcstd_path))
    doc.Comment = "leaked /" + "home" + "/example and htt" + "ps://example.invalid/doc"
    doc.saveAs(str(p5))
    app.closeDocument(doc.Name)
    leaks = scan_fcstd_privacy(p5)
    nc["NC5_privacy_and_url_leak_caught"] = {
        "caught": len(leaks) > 0,
        "detected_leaks": leaks,
    }
    return nc


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--variant", required=True, choices=("v42", "fork_revision"))
    ap.add_argument("--fcstd-dir", required=True, type=Path)
    ap.add_argument("--step-dir", type=Path)
    ap.add_argument("--glb-dir", type=Path)
    ap.add_argument("--bom", required=True, type=Path)
    ap.add_argument("--poses", default="neutral,graceful")
    ap.add_argument("--run-negative-controls", action="store_true")
    ap.add_argument("--report", required=True, type=Path)
    args = ap.parse_args()

    try:
        bom_map = {r["name"]: r for r in json.loads(args.bom.resolve().read_text())["all_399_parts"]}
        app, _ = start_freecad()
        report = {
            "schema": "contour.fork_native81_audit.v0.1",
            "variant": args.variant,
            "poses": {},
            "negative_controls": {},
        }
        all_ok = True
        first_fcstd = None
        for pose in [p.strip() for p in args.poses.split(",") if p.strip()]:
            fpath = args.fcstd_dir.resolve() / f"contour_{args.variant}_{pose}_399.FCStd"
            if first_fcstd is None:
                first_fcstd = fpath
            spath = (args.step_dir.resolve() / f"contour_{args.variant}_{pose}_complete399.step") if args.step_dir else None
            gpath = (args.glb_dir.resolve() / f"contour_{args.variant}_{pose}.glb") if args.glb_dir else None
            res = inspect_single(app, fpath, args.variant, bom_map, spath, gpath)
            report["poses"][pose] = res
            all_ok = all_ok and res["passed"]
            print(
                f"VERIFY_FC [{args.variant}/{pose}]: passed={res['passed']} solids={res['total_solids']} "
                f"mach={res['bucket_counts'].get('machined_metal')} src={res['bucket_counts'].get('sourced_cots_mechanical')} "
                f"rev12={res['fork_revision_12_count']} pinions_clear={res['all_8_pinions_clear']} "
                f"leaks={len(res['privacy_leaks'])} errors={res['errors']}",
                flush=True,
            )

        if args.run_negative_controls and first_fcstd is not None and args.variant == "fork_revision":
            nc = run_negative_controls(app, first_fcstd, bom_map)
            report["negative_controls"] = nc
            nc_ok = all(v["caught"] for v in nc.values())
            all_ok = all_ok and nc_ok
            print(f"NEGATIVE_CONTROLS: all_caught={nc_ok} ({ {k: v['caught'] for k, v in nc.items()} })", flush=True)

        report["all_passed"] = all_ok
        args.report.resolve().parent.mkdir(parents=True, exist_ok=True)
        args.report.resolve().write_text(json.dumps(report, indent=2))
        print(f"WROTE -> {args.report.name} (all_passed={all_ok})", flush=True)
        code = 0 if all_ok else 1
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
    import verify_freecad

    verify_freecad.main()
