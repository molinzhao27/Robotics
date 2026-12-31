"""Build and verify a neutral FreeCAD appearance-comparison assembly (.FCStd).

Reuses tools.freecad.hand20_freecad for STEP reading, App::Link part sharing,
datum placements, and B-rep checks without duplicating downstream CAD.
"""

from __future__ import annotations

import hashlib
import json
import os
import shutil
import sys
import tempfile
import time
import zipfile
from collections import Counter, defaultdict
from pathlib import Path
from typing import Any

from tools.freecad import hand20_freecad as hf

SCHEMA = "hand20.export.v1"
LAYERS_SCHEMA = "hand20.freecad.layers.v1"
REQUIRED_MECHANISM_MODULES = frozenset({"fingers", "thumb", "palm", "drives", "electronics"})
REQUIRED_RELEASE_VARIANTS = ("mechanism", "balanced", "organic", "mechanical")
SKIN_VARIANTS = ("balanced", "organic", "mechanical")
# Exact Plate-only hardware replacement contract (slim/mechanical_palm.py):
# ONLY these 4 palm guard screws may swap from bare M2x6 S8 to Plate M2x8 S8p.
# All other shared solids across bare, Seam, Pearl, and Plate MUST match identically (fail-closed).
ALLOWED_PLATE_S8P_SCREWS = frozenset(
    {
        "palm_guard_1_screw",
        "palm_guard_2_screw",
        "palm_guard_3_screw",
        "palm_guard_4_screw",
    }
)
BARE_S8_SKU = "ISO 14581 M2x6"
PLATE_S8P_SKU = "ISO 14581 M2x8"
BARE_S8_GROUP_NAME = "Core_Guard_Screws_S8_M2x6"
BARE_S8_GROUP_LABEL = "Hardware: Bare/Seam/Pearl Guard Screws (4x M2x6 S8 — hide for Plate)"
PLATE_S8P_GROUP_NAME = "Plate_Guard_Screws_S8p_M2x8"
PLATE_S8P_GROUP_LABEL = "Hardware: Plate Guard Screws (4x M2x8 S8p — replaces S8 M2x6)"
VARIANT_TITLES = {
    "mechanism": "Mechanism (Bare)",
    "balanced": "Balanced (Seam)",
    "organic": "Organic (Pearl)",
    "mechanical": "Mechanical (Plate)",
}
COVER_GROUP_NAMES = {
    "balanced": "Cover_Balanced_Seam",
    "organic": "Cover_Organic_Pearl",
    "mechanical": "Cover_Mechanical_Plate",
}
COVER_GROUP_LABELS = {
    "balanced": "Cover: Balanced (Seam)",
    "organic": "Cover: Organic (Pearl)",
    "mechanical": "Cover: Mechanical (Plate)",
}


def start_freecad():
    """Start headless FreeCAD 26.3 with offscreen Qt GUI so GuiDocument.xml is written."""
    os.environ["FREECAD_QT_QPA_PLATFORM"] = "offscreen"
    os.environ["QT_QPA_PLATFORM"] = "offscreen"
    return hf.freecad()


def _resolve_export_dirs(paths: list[str | Path]) -> list[Path]:
    resolved = [Path(p).resolve() for p in paths]
    if len(resolved) == 1 and not (resolved[0] / "manifest.json").is_file():
        root = resolved[0]
        mech = root / "mechanism"
        if not (mech / "manifest.json").is_file():
            raise ValueError(f"{root}: expected mechanism/manifest.json under root directory")
        others = [
            root / v
            for v in SKIN_VARIANTS
            if (root / v / "manifest.json").is_file()
        ]
        resolved = [mech, *others]
    return resolved


def load_variant_exports(
    paths: list[str | Path],
    *,
    release: bool = False,
) -> dict[str, tuple[Path, dict[str, Any]]]:
    """Strictly validate complete neutral Slim exports with identical skeleton & interface.

    Returns dict mapping variant -> (export_dir, manifest), with 'mechanism' first.
    """
    dirs = _resolve_export_dirs(paths)
    if not dirs:
        raise ValueError("no export directories provided")

    loaded: dict[str, tuple[Path, dict[str, Any]]] = {}
    for d in dirs:
        mpath = d / "manifest.json"
        spath = d / "assembly.step"
        if not mpath.is_file():
            raise ValueError(f"{d}: missing manifest.json")
        if not spath.is_file():
            raise ValueError(f"{d}: missing assembly.step")
        m = json.loads(mpath.read_text())
        if m.get("schema") != SCHEMA:
            raise ValueError(f"{d}: expected schema {SCHEMA}, got {m.get('schema')!r}")
        if m.get("profile") != "slim":
            raise ValueError(f"{d}: expected profile 'slim', got {m.get('profile')!r}")
        if m.get("units") != "mm":
            raise ValueError(f"{d}: expected units 'mm', got {m.get('units')!r}")
        if m.get("pose") != "neutral" or any(
            abs(float(v)) > 1e-9 for v in (m.get("joint_degrees") or {}).values()
        ):
            raise ValueError(f"{d}: expected neutral pose (all 0 deg), got {m.get('pose')!r}")
        if m.get("diagnostic") is not False or m.get("errors"):
            raise ValueError(f"{d}: refusing diagnostic or errored export")
        variant = m.get("variant")
        if variant not in REQUIRED_RELEASE_VARIANTS:
            raise ValueError(f"{d}: unsupported variant {variant!r}")
        if variant in loaded:
            raise ValueError(f"{d}: duplicate variant {variant!r}")
        mods = set(m.get("modules") or [])
        expected_mods = (
            REQUIRED_MECHANISM_MODULES
            if variant == "mechanism"
            else (REQUIRED_MECHANISM_MODULES | {variant})
        )
        if not expected_mods <= mods:
            missing_mods = sorted(expected_mods - mods)
            raise ValueError(f"{d} ({variant}): missing required modules {missing_mods}")
        if not m.get("parts"):
            raise ValueError(f"{d} ({variant}): manifest has no parts")
        loaded[variant] = (d, m)

    if "mechanism" not in loaded:
        raise ValueError("mechanism export is required")

    if release:
        missing_vars = [v for v in REQUIRED_RELEASE_VARIANTS if v not in loaded]
        if missing_vars:
            raise ValueError(
                f"--release requires all four variants {list(REQUIRED_RELEASE_VARIANTS)}; "
                f"missing {missing_vars}"
            )
    else:
        if len(loaded) < 2:
            raise ValueError("provide mechanism plus at least one cover variant (balanced, organic, mechanical)")

    # Cross-variant consistency: skeleton_sha256, profile_schema, world_from_body, joint_limits_degrees
    base_dir, base_m = loaded["mechanism"]
    for variant, (d, m) in loaded.items():
        if variant == "mechanism":
            continue
        for key in ("skeleton_sha256", "profile_schema", "drive_interface"):
            if m.get(key) != base_m.get(key):
                raise ValueError(
                    f"{variant} ({d}): {key} differs from mechanism ({base_dir})"
                )
        if m.get("world_from_body") != base_m.get("world_from_body"):
            raise ValueError(f"{variant} ({d}): world_from_body frames differ from mechanism")
        if m.get("joint_limits_degrees") != base_m.get("joint_limits_degrees"):
            raise ValueError(f"{variant} ({d}): joint_limits_degrees differ from mechanism")

    # Canonical order: mechanism first, then balanced, organic, mechanical
    ordered = {"mechanism": loaded["mechanism"]}
    for v in SKIN_VARIANTS:
        if v in loaded:
            ordered[v] = loaded[v]
    return ordered


def partition_parts(
    loaded: dict[str, tuple[Path, dict[str, Any]]],
) -> dict[str, Any]:
    """Split mechanism parts into ONE common core + Plate-only 4x M2x8 S8p replacement set.

    Fail-closed rules:
      - balanced (Seam) and organic (Pearl): EVERY mechanism-group solid must match
        the bare mechanism export identically (zero replacements permitted).
      - mechanical (Plate): EVERY mechanism-group solid outside ALLOWED_PLATE_S8P_SCREWS
        must match the bare mechanism export identically. For the 4 palm_guard_{1..4}_screw
        parts, either all 4 are swapped together to SKU 'ISO 14581 M2x8' (S8p) on link 'palm'
        with distinct geometry, or all 4 match bare M2x6 S8 identically (pre-swap export).
        Partial swaps, wrong SKUs, missing parts, or extra mechanism parts fail closed.
    """
    _, base_m = loaded["mechanism"]
    base_by_name = {r["name"]: r for r in base_m["parts"]}

    replaced_by_variant: dict[str, set[str]] = defaultdict(set)
    variant_replacements: dict[str, list[dict[str, Any]]] = {}
    variant_covers: dict[str, list[dict[str, Any]]] = {}

    for variant, (vdir, m) in loaded.items():
        if variant == "mechanism":
            continue
        covers = [r for r in m["parts"] if r["group"] == variant]
        mech_in_var = {r["name"]: r for r in m["parts"] if r["group"] != variant}

        # Fail closed on missing or extra mechanism-group parts in ANY cover variant
        missing_mech = sorted(set(base_by_name) - set(mech_in_var))
        extra_mech = sorted(set(mech_in_var) - set(base_by_name))
        if missing_mech:
            raise ValueError(
                f"{variant} ({vdir}): missing shared mechanism part(s) {missing_mech[:5]}"
            )
        if extra_mech:
            raise ValueError(
                f"{variant} ({vdir}): unexpected extra mechanism part(s) {extra_mech[:5]}"
            )

        changed_names = [
            name
            for name, row in sorted(mech_in_var.items())
            if not hf.same_part(row, base_by_name[name])
        ]

        if variant != "mechanical":
            if changed_names:
                raise ValueError(
                    f"{variant} ({vdir}): shared mechanism solid(s) differ from bare mechanism "
                    f"(fail-closed, no hardware swap allowed for {variant}): {changed_names[:5]}"
                )
            variant_covers[variant] = covers
            variant_replacements[variant] = []
            continue

        # mechanical (Plate): ONLY ALLOWED_PLATE_S8P_SCREWS may differ, and all 4 must swap together
        disallowed = sorted(set(changed_names) - ALLOWED_PLATE_S8P_SCREWS)
        if disallowed:
            raise ValueError(
                f"mechanical ({vdir}): disallowed shared mechanism solid(s) differ from bare "
                f"(only {sorted(ALLOWED_PLATE_S8P_SCREWS)} may swap): {disallowed[:5]}"
            )

        repls = []
        if changed_names:
            if set(changed_names) != ALLOWED_PLATE_S8P_SCREWS:
                raise ValueError(
                    f"mechanical ({vdir}): partial Plate S8p screw swap detected "
                    f"(got {changed_names}, expected all 4 of {sorted(ALLOWED_PLATE_S8P_SCREWS)})"
                )
            for name in sorted(ALLOWED_PLATE_S8P_SCREWS):
                row = mech_in_var[name]
                sku = row.get("sku") or (row.get("meta") or {}).get("sku")
                if sku != PLATE_S8P_SKU:
                    raise ValueError(
                        f"mechanical ({vdir}): {name} replacement SKU is {sku!r}, expected {PLATE_S8P_SKU!r}"
                    )
                if row["link"] != "palm" or row["group"] != "palm" or row["process"] != "buy":
                    raise ValueError(
                        f"mechanical ({vdir}): {name} replacement must be buy/palm/palm, got "
                        f"{row['process']}/{row['group']}/{row['link']}"
                    )
                replaced_by_variant[name].add("mechanical")
                repls.append(row)

        variant_covers[variant] = covers
        variant_replacements[variant] = repls

    replaced_names = set(replaced_by_variant.keys())
    common_core_rows = [r for r in base_m["parts"] if r["name"] not in replaced_names]
    baseline_replaced_rows = [r for r in base_m["parts"] if r["name"] in replaced_names]

    return {
        "common_core": common_core_rows,
        "baseline_replaced": baseline_replaced_rows,
        "replaced_by_variant": {k: sorted(v) for k, v in sorted(replaced_by_variant.items())},
        "variant_covers": variant_covers,
        "variant_replacements": variant_replacements,
    }


def _make_part_group(doc, name: str, label: str, visible: bool = True):
    grp = doc.addObject("App::Part", name)
    grp.Label = label
    grp.ViewObject.Visibility = visible
    return grp


def _readme_text(
    revision: str,
    release: bool,
    loaded: dict[str, tuple[Path, dict[str, Any]]],
    parts_plan: dict[str, Any],
) -> str:
    mode_tag = "RELEASE (all 4 variants)" if release else "SUBSET_TRIAL (labeled subset)"
    variants = [f"{v} ({VARIANT_TITLES[v]})" for v in loaded]
    base_m = loaded["mechanism"][1]
    replaced = parts_plan["replaced_by_variant"]
    if replaced:
        swap_note = (
            f"Plate-only 4x M2x8 S8p screw replacement active ({len(replaced)} screws): "
            f"{', '.join(sorted(replaced))}.\n"
            f"- Bare / Seam / Pearl default: '{BARE_S8_GROUP_LABEL}' is VISIBLE.\n"
            f"- Plate review: HIDE '{BARE_S8_GROUP_LABEL}' and SHOW 'Cover: Mechanical (Plate)' "
            f"(which contains '{PLATE_S8P_GROUP_LABEL}'). NEVER enable both simultaneously."
        )
    else:
        swap_note = (
            "No Plate S8p screw replacement was present in the provided exports (all 4 guard screws "
            "matched bare M2x6 S8). When Plate exports emit the 4x ISO 14581 M2x8 S8p screws, they "
            f"are automatically isolated into '{BARE_S8_GROUP_NAME}' vs '{PLATE_S8P_GROUP_NAME}'."
        )
    return f"""HAND20 SLIM NEUTRAL APPEARANCE COMPARISON ASSEMBLY ({revision})

DERIVED CAD ONLY — NOT THE DESIGN SOURCE.
No Python macros or scripted objects. All B-rep solids are embedded directly
from strict validated neutral STEP exports (zero external file references).

Status: {mode_tag}
Profile: {base_m.get('profile')} ({base_m.get('profile_schema')})
Skeleton SHA-256: {base_m.get('skeleton_sha256')}
Included exports: {', '.join(variants)}

HOW TO COMPARE APPEARANCES (MACRO-FREE)
1. 'Common_Core' -> 'Core: Mechanism' is VISIBLE by default (ONE shared core,
   zero duplicate CAD).
2. All cover groups ('Cover: Balanced (Seam)', 'Cover: Organic (Pearl)',
   'Cover: Mechanical (Plate)') are HIDDEN by default.
3. Select ONE cover group and press Space to show it; press Space again to hide
   it before showing another cover.
4. 'Core: Wiring' (neutral deformable looms) and 'Core: Reference' (keepouts and
   drive sub-envelopes) are HIDDEN by default; toggle with Space if needed.
   Deformed neutral looms are reference-only and do not imply rigid articulation.

MUTUALLY EXCLUSIVE HARDWARE RULE
{swap_note}
"""


def _set_doc_meta(doc, key: str, value: str):
    if key not in doc.PropertiesList:
        doc.addProperty("App::PropertyString", key, "HAND20")
    setattr(doc, key, value)


def _add_shared_parts_to_container(
    app,
    doc,
    rows_with_keys: list[tuple[dict[str, Any], str, str, str]],
    shapes_by_key: dict[str, Any],
    shared_folder,
    container_for_row,
    revision: str,
    used_shared_counter: list[int],
):
    """Add parts using App::Link deduplication where identical solids repeat.

    rows_with_keys: list of (row, shape_key, obj_name, variant_tag)
    """
    import numpy as np

    # Build temporary shape dict keyed by unique obj_name so hf.share can match
    temp_rows = []
    temp_shapes = {}
    meta_by_obj = {}
    for row, shape_key, obj_name, variant_tag in rows_with_keys:
        r_copy = dict(row)
        r_copy["name"] = obj_name
        temp_rows.append(r_copy)
        temp_shapes[obj_name] = shapes_by_key[shape_key]
        meta_by_obj[obj_name] = (row, variant_tag)

    groups = hf.share(temp_rows, temp_shapes)
    created = []
    for group in groups:
        if len(group) == 1:
            r_copy, _, _ = group[0]
            orig_row, variant_tag = meta_by_obj[r_copy["name"]]
            container, inv_pl = container_for_row(orig_row, variant_tag)
            obj = doc.addObject("Part::Feature", r_copy["name"])
            obj.Label = orig_row["name"]
            sh = temp_shapes[r_copy["name"]].copy()
            sh.Placement = inv_pl.multiply(sh.Placement)
            obj.Shape = sh
            obj.ViewObject.ShapeColor = hf.rgb(orig_row)
            obj.ViewObject.Visibility = True
            hf.label_part(obj, orig_row, variant_tag, revision)
            obj.addProperty("App::PropertyString", "SourcePartName", "HAND20")
            obj.SourcePartName = orig_row["name"]
            obj.setEditorMode("SourcePartName", 1)
            container.addObject(obj)
            created.append(obj)
        else:
            # Create one centered master solid in shared_folder + App::Link per copy
            first_copy, _, _ = group[0]
            first_orig, _ = meta_by_obj[first_copy["name"]]
            master_shape = temp_shapes[first_copy["name"]].copy()
            used_shared_counter[0] += 1
            master_name = f"shared_{used_shared_counter[0]:03d}_{first_orig['name']}"
            master = doc.addObject("Part::Feature", master_name)
            master.Label = f"Master: {first_orig['name']}"
            master.Shape = master_shape
            master.ViewObject.ShapeColor = hf.rgb(first_orig)
            master.ViewObject.Visibility = False
            shared_folder.addObject(master)

            for r_copy, rot_m, trans_v in group:
                orig_row, variant_tag = meta_by_obj[r_copy["name"]]
                container, inv_pl = container_for_row(orig_row, variant_tag)
                mat4 = np.eye(4)
                mat4[:3, :3] = rot_m
                mat4[:3, 3] = trans_v
                world_pl = hf.matrix_to_placement(app, mat4.tolist())
                link = doc.addObject("App::Link", r_copy["name"])
                link.Label = orig_row["name"]
                link.LinkedObject = master
                link.Placement = inv_pl.multiply(world_pl)
                link.ViewObject.Visibility = True
                hf.label_part(link, orig_row, variant_tag, revision)
                link.addProperty("App::PropertyString", "SourcePartName", "HAND20")
                link.SourcePartName = orig_row["name"]
                link.setEditorMode("SourcePartName", 1)
                container.addObject(link)
                created.append(link)
    return created


def build_layers(
    out_fcstd: str | Path,
    export_dirs: list[str | Path],
    *,
    revision: str,
    release: bool = False,
    report_path: str | Path | None = None,
) -> dict[str, Any]:
    """Build the neutral appearance-comparison .FCStd assembly and save it."""
    t0 = time.monotonic()
    out_fcstd = Path(out_fcstd).resolve()
    out_fcstd.parent.mkdir(parents=True, exist_ok=True)

    loaded = load_variant_exports(export_dirs, release=release)
    plan = partition_parts(loaded)

    app, _gui = start_freecad()
    doc = app.newDocument("hand20_slim_layers")
    doc.Label = f"HAND20 Slim Appearance Layers ({revision})"

    # Read STEP shapes once per variant (only the parts we actually need from each STEP!)
    shapes_by_key: dict[str, Any] = {}
    recoloured_count = 0

    mech_dir, mech_m = loaded["mechanism"]
    mech_shapes, mech_recol = hf.read_step(app, mech_dir / "assembly.step", mech_m["parts"])
    recoloured_count += len(mech_recol)
    for name, sh in mech_shapes.items():
        shapes_by_key[f"mechanism::{name}"] = sh

    for variant in SKIN_VARIANTS:
        if variant not in loaded:
            continue
        vdir, vm = loaded[variant]
        needed_rows = plan["variant_covers"][variant] + plan["variant_replacements"][variant]
        v_shapes, v_recol = hf.read_step(app, vdir / "assembly.step", needed_rows)
        recoloured_count += len(v_recol)
        for name, sh in v_shapes.items():
            shapes_by_key[f"{variant}::{name}"] = sh

    # ReadMe text document
    readme = doc.addObject("App::TextDocument", "ReadMe")
    readme.Label = "ReadMe"
    readme.Text = _readme_text(revision, release, loaded, plan)

    # Top-level containers (App::Part = native macro-free GeoFeatureGroup)
    common_core = _make_part_group(doc, "Common_Core", "Common Core (shared across all covers)", visible=True)
    core_mech = _make_part_group(doc, "Core_Mechanism", "Core: Mechanism", visible=True)
    common_core.addObject(core_mech)

    # Datum App::Part hierarchy inside Core_Mechanism (Palm + 5 digits -> 20 Link App::Parts)
    body_frames = mech_m.get("world_from_body") or {}
    body_pls = {k: hf.matrix_to_placement(app, m4) for k, m4 in body_frames.items()}
    body_inv_pls = {k: pl.inverse() for k, pl in body_pls.items()}

    palm_part = _make_part_group(doc, "core_palm", "Palm", visible=True)
    palm_part.Placement = body_pls["palm"]
    hf.label_body_folder(palm_part, "palm", mech_m, pose_mode=False)
    core_mech.addObject(palm_part)

    digit_groups = {}
    link_parts = {"palm": palm_part}
    for d in hf.DIGITS:
        dg = _make_part_group(doc, f"core_{d}", hf.digit_title(d), visible=True)
        core_mech.addObject(dg)
        digit_groups[d] = dg
    for jname, digit, _, _ in hf.JOINT_CHAIN:
        lp = _make_part_group(doc, f"link_{jname}", f"Link: {jname}", visible=True)
        lp.Placement = body_pls[jname]
        hf.label_body_folder(lp, jname, mech_m, pose_mode=False)
        digit_groups[digit].addObject(lp)
        link_parts[jname] = lp

    core_wiring = _make_part_group(
        doc, "Core_Wiring", "Core: Wiring (neutral reference, hidden by default)", visible=False
    )
    common_core.addObject(core_wiring)

    core_ref = _make_part_group(
        doc, "Core_Reference", "Core: Reference (keepouts & drive envelopes, hidden)", visible=False
    )
    common_core.addObject(core_ref)

    baseline_hw = None
    if plan["baseline_replaced"]:
        baseline_hw = _make_part_group(
            doc,
            BARE_S8_GROUP_NAME,
            BARE_S8_GROUP_LABEL,
            visible=True,
        )
        common_core.addObject(baseline_hw)

    cover_groups = {}
    plate_s8p_group = None
    for variant in SKIN_VARIANTS:
        if variant not in loaded:
            continue
        cg = _make_part_group(
            doc,
            COVER_GROUP_NAMES[variant],
            COVER_GROUP_LABELS[variant],
            visible=False,
        )
        cover_groups[variant] = cg
        if variant == "mechanical" and plan["variant_replacements"].get("mechanical"):
            plate_s8p_group = _make_part_group(
                doc,
                PLATE_S8P_GROUP_NAME,
                PLATE_S8P_GROUP_LABEL,
                visible=True,  # Hidden automatically by parent Cover_Mechanical_Plate
            )
            cg.addObject(plate_s8p_group)

    shared_folder = _make_part_group(
        doc, "Shared_Part_Definitions", "Shared part definitions (hidden, keep)", visible=False
    )

    # Collect all part placement tuples
    rows_to_add: list[tuple[dict[str, Any], str, str, str]] = []
    for row in plan["common_core"]:
        rows_to_add.append((row, f"mechanism::{row['name']}", row["name"], "mechanism"))
    for row in plan["baseline_replaced"]:
        rows_to_add.append((row, f"mechanism::{row['name']}", row["name"], "mechanism"))
    for variant in SKIN_VARIANTS:
        if variant not in loaded:
            continue
        for row in plan["variant_covers"][variant]:
            rows_to_add.append((row, f"{variant}::{row['name']}", row["name"], variant))
        for row in plan["variant_replacements"][variant]:
            obj_name = f"{row['name']}__plate_s8p" if variant == "mechanical" else f"{row['name']}__{variant}"
            rows_to_add.append((row, f"{variant}::{row['name']}", obj_name, variant))

    replaced_names = set(plan["replaced_by_variant"].keys())
    id_pl = app.Placement()

    def container_for_row(orig_row, variant_tag):
        if variant_tag != "mechanism":
            if variant_tag == "mechanical" and orig_row["name"] in replaced_names and plate_s8p_group is not None:
                return plate_s8p_group, id_pl
            return cover_groups[variant_tag], id_pl
        if orig_row["name"] in replaced_names:
            return baseline_hw, id_pl
        top, _cat = hf.classify(orig_row, "mechanism")
        if top == "mechanism":
            link_name = orig_row["link"]
            return link_parts[link_name], body_inv_pls[link_name]
        if top == "wiring":
            return core_wiring, id_pl
        return core_ref, id_pl

    shared_counter = [0]
    _add_shared_parts_to_container(
        app,
        doc,
        rows_to_add,
        shapes_by_key,
        shared_folder,
        container_for_row,
        revision,
        shared_counter,
    )

    # Store clean metadata on document (no host paths!)
    doc.Comment = json.dumps(
        {
            "schema": LAYERS_SCHEMA,
            "revision": revision,
            "release": release,
            "mode": "release_4variant" if release else "subset_trial",
            "profile": mech_m.get("profile"),
            "profile_schema": mech_m.get("profile_schema"),
            "skeleton_sha256": mech_m.get("skeleton_sha256"),
            "variants": list(loaded.keys()),
            "common_core_parts": len(plan["common_core"]),
            "baseline_replaced_parts": len(plan["baseline_replaced"]),
            "replaced_by_variant": plan["replaced_by_variant"],
            "cover_parts": {v: len(plan["variant_covers"][v]) for v in cover_groups},
            "replacement_parts": {v: len(plan["variant_replacements"][v]) for v in cover_groups},
        },
        sort_keys=True,
    )

    doc.recompute()
    doc.saveAs(str(out_fcstd))
    app.closeDocument(doc.Name)

    # Verify embedded-only immediately
    with zipfile.ZipFile(out_fcstd) as zf:
        bad_paths = [n for n in zf.namelist() if hf.LOCAL.search(zf.read(n))]
        has_gui_xml = "GuiDocument.xml" in zf.namelist()
    if bad_paths:
        raise RuntimeError(f"saved .FCStd contains local paths in {bad_paths}")

    report = {
        "schema": LAYERS_SCHEMA,
        "file": out_fcstd.name,
        "file_sha256": hashlib.sha256(out_fcstd.read_bytes()).hexdigest(),
        "size_bytes": out_fcstd.stat().st_size,
        "freecad": ".".join(app.Version()[:3]),
        "build_seconds": round(time.monotonic() - t0, 2),
        "revision": revision,
        "release": release,
        "mode": "release_4variant" if release else "subset_trial",
        "skeleton_sha256": mech_m.get("skeleton_sha256"),
        "variants": list(loaded.keys()),
        "has_gui_document_xml": has_gui_xml,
        "common_core_parts": len(plan["common_core"]),
        "baseline_replaced_parts": len(plan["baseline_replaced"]),
        "replaced_by_variant": plan["replaced_by_variant"],
        "cover_parts": {v: len(plan["variant_covers"][v]) for v in cover_groups},
        "replacement_parts": {v: len(plan["variant_replacements"][v]) for v in cover_groups},
        "shared_master_solids": shared_counter[0],
        "recoloured_from_manifest": recoloured_count,
    }
    if report_path:
        rp = Path(report_path).resolve()
        rp.parent.mkdir(parents=True, exist_ok=True)
        rp.write_text(json.dumps(report, indent=2, sort_keys=True) + "\n")
    return report


def check_layers(
    fcstd_path: str | Path,
    export_dirs: list[str | Path],
    *,
    release: bool = False,
    report_path: str | Path | None = None,
    reopen_isolated_copy: bool = True,
) -> dict[str, Any]:
    """Reopen .FCStd in FreeCAD and verify geometry, placements, counts, groups, visibility, colors, and embedded-only."""
    import numpy as np

    fcstd_path = Path(fcstd_path).resolve()
    loaded = load_variant_exports(export_dirs, release=release)
    plan = partition_parts(loaded)

    tmp_dir = None
    open_path = fcstd_path
    if reopen_isolated_copy:
        tmp_dir = tempfile.mkdtemp(prefix="hand20-layers-reopen-")
        open_path = Path(tmp_dir) / fcstd_path.name
        shutil.copy2(fcstd_path, open_path)

    try:
        app, _gui = start_freecad()
        import Part

        t0 = time.monotonic()
        doc = app.openDocument(str(open_path))
        open_sec = round(time.monotonic() - t0, 2)

        errors: list[str] = []

        # 1. Embedded-only & GuiDocument.xml check
        with zipfile.ZipFile(open_path) as zf:
            names_in_zip = zf.namelist()
            has_gui_xml = "GuiDocument.xml" in names_in_zip
            if not has_gui_xml:
                errors.append("missing GuiDocument.xml (colors/visibility would not persist in GUI)")
            for member in names_in_zip:
                if hf.LOCAL.search(zf.read(member)):
                    errors.append(f"{member}: contains local machine path")

        # 2. Zero macros / zero scripted objects
        scripted = [o.Name for o in doc.Objects if "Python" in o.TypeId]
        if scripted:
            errors.append(f"unexpected scripted/macro objects: {scripted[:5]}")

        # 3. Group existence & visibility states
        expected_vis = {
            "Common_Core": True,
            "Core_Mechanism": True,
            "Core_Wiring": False,
            "Core_Reference": False,
            "Shared_Part_Definitions": False,
        }
        if plan["baseline_replaced"]:
            expected_vis[BARE_S8_GROUP_NAME] = True
            if plan["variant_replacements"].get("mechanical"):
                expected_vis[PLATE_S8P_GROUP_NAME] = True
        for v in SKIN_VARIANTS:
            if v in loaded:
                expected_vis[COVER_GROUP_NAMES[v]] = False

        actual_vis = {}
        for gname, want_vis in expected_vis.items():
            gobj = doc.getObject(gname)
            if gobj is None:
                errors.append(f"missing group {gname}")
                continue
            vis = bool(gobj.ViewObject.Visibility)
            actual_vis[gname] = vis
            if vis != want_vis:
                errors.append(f"group {gname}: Visibility={vis}, expected {want_vis}")

        # 4. Mutually exclusive hardware visibility guard (no coincident S8 + S8p visible)
        if plan["baseline_replaced"]:
            base_vis = actual_vis.get(BARE_S8_GROUP_NAME, False)
            for v, repls in plan["variant_replacements"].items():
                if repls and base_vis and actual_vis.get(COVER_GROUP_NAMES[v], False):
                    errors.append(
                        f"mutually exclusive hardware simultaneously visible: "
                        f"{BARE_S8_GROUP_NAME} and {COVER_GROUP_NAMES[v]}"
                    )

        # 5. Datum placement verification on Palm + 20 Link App::Parts
        mech_m = loaded["mechanism"][1]
        body_frames = mech_m.get("world_from_body") or {}
        worst_datum_pos, worst_datum_rot = 0.0, 0.0
        datum_checked = 0
        for body_name, mat4 in sorted(body_frames.items()):
            fname = "core_palm" if body_name == "palm" else f"link_{body_name}"
            fobj = doc.getObject(fname)
            if fobj is None:
                errors.append(f"missing datum subassembly {fname}")
                continue
            pos_err, rot_err = hf.placement_error(
                fobj.getGlobalPlacement(), hf.matrix_to_placement(app, mat4)
            )
            worst_datum_pos = max(worst_datum_pos, pos_err)
            worst_datum_rot = max(worst_datum_rot, rot_err)
            datum_checked += 1
            if pos_err > hf.DATUM_POS_MM or rot_err > hf.DATUM_ROT_RAD:
                errors.append(f"{fname}: datum off by {pos_err:.3e} mm, {rot_err:.3e} rad")

        # 6. Expected part inventory & exact geometry/placement/color/group verification
        expected_parts: dict[str, tuple[dict[str, Any], str, str]] = {}
        replaced_names = set(plan["replaced_by_variant"].keys())
        for r in plan["common_core"]:
            top, _ = hf.classify(r, "mechanism")
            grp = (
                "Core_Mechanism"
                if top == "mechanism"
                else ("Core_Wiring" if top == "wiring" else "Core_Reference")
            )
            expected_parts[r["name"]] = (r, "mechanism", grp)
        for r in plan["baseline_replaced"]:
            expected_parts[r["name"]] = (r, "mechanism", BARE_S8_GROUP_NAME)
        for v in SKIN_VARIANTS:
            if v not in loaded:
                continue
            for r in plan["variant_covers"][v]:
                expected_parts[r["name"]] = (r, v, COVER_GROUP_NAMES[v])
            for r in plan["variant_replacements"][v]:
                obj_name = f"{r['name']}__plate_s8p" if v == "mechanical" else f"{r['name']}__{v}"
                want_grp = PLATE_S8P_GROUP_NAME if v == "mechanical" else COVER_GROUP_NAMES[v]
                expected_parts[obj_name] = (r, v, want_grp)

        actual_parts = {o.Name: o for o in doc.Objects if "PartMaterial" in o.PropertiesList}
        errors += [f"missing part {n}" for n in sorted(set(expected_parts) - set(actual_parts))]
        errors += [f"unexpected part {n}" for n in sorted(set(actual_parts) - set(expected_parts))]

        worst = Counter()
        valid_cache: dict[str, bool] = {}
        surf_cache: dict[str, Any] = {}
        by_group = Counter()
        by_mesh = []

        for obj_name in sorted(set(expected_parts) & set(actual_parts)):
            row, variant, want_group = expected_parts[obj_name]
            obj = actual_parts[obj_name]
            by_group[want_group] += 1

            chain = []
            node = obj
            while node := node.getParentGeoFeatureGroup():
                chain.append(node.Name)
            if want_group not in chain:
                errors.append(f"{obj_name}: expected under {want_group}, got parent chain {chain}")

            shape = Part.getShape(obj)
            if chain:
                shape.Placement = doc.getObject(chain[0]).getGlobalPlacement() * shape.Placement

            source = obj.LinkedObject if obj.TypeId == "App::Link" else obj
            if source.Name not in valid_cache:
                valid_cache[source.Name] = source.Shape.isValid()
                local = source.Shape.copy()
                local.Placement = app.Placement()
                surf_cache[source.Name] = hf.mesh(local, 0.05)[0]

            m4 = np.array(shape.Placement.Matrix.A).reshape(4, 4)
            verts = surf_cache[source.Name] @ m4[:3, :3].T + m4[:3, 3]
            bounds = [verts.min(0).tolist(), verts.max(0).tolist()]

            exp_vol = row["volume_mm3"]
            vol, allowed = shape.Volume, max(hf.VOLUME_ABS, hf.VOLUME_REL * exp_vol)
            if abs(vol - exp_vol) > allowed:
                vol, allowed = hf.mesh(shape, 0.005)[1], hf.MESH_VOLUME_REL * exp_vol
                gap = row["stl_volume_relative_error"]
                exp_vol = min((exp_vol * k for k in (1, 1 + gap, 1 - gap)), key=lambda x: abs(x - vol))
                by_mesh.append(obj_name)

            off = {
                "volume_mm3": abs(vol - exp_vol),
                "centre_mm": (shape.CenterOfGravity - app.Vector(*row["center_mm"])).Length,
                "bounds_mm": max(
                    abs(a - b) for p, q in zip(bounds, row["bounds_mm"]) for a, b in zip(p, q)
                ),
            }
            for k, val in off.items():
                worst[k] = max(worst[k], val)

            colour = source.ViewObject.ShapeColor[:3]
            bad = []
            if obj.Label != row["name"]:
                bad.append("label")
            if not valid_cache[source.Name]:
                bad.append("invalid solid")
            if len(shape.Solids) != row["solids"]:
                bad.append("solid count")
            if (obj.PartMaterial, obj.PartProcess, obj.MovingLink) != (
                row["material"],
                row["process"],
                row["link"],
            ):
                bad.append("metadata")
            if any(abs(a - b) > 0.003 for a, b in zip(colour, hf.rgb(row))):
                bad.append("colour")
            if off["volume_mm3"] > allowed:
                bad.append("volume")
            if off["centre_mm"] > hf.CENTRE_MM:
                bad.append("centre")
            if off["bounds_mm"] > hf.BOUNDS_MM:
                bad.append("bounds")
            if bad:
                errors.append(f"{obj_name}: {', '.join(bad)} {off}")

        app.closeDocument(doc.Name)

        report = {
            "schema": LAYERS_SCHEMA,
            "file": fcstd_path.name,
            "reopened_isolated_copy": reopen_isolated_copy,
            "freecad": ".".join(app.Version()[:3]),
            "open_seconds": open_sec,
            "release": release,
            "variants": list(loaded.keys()),
            "has_gui_document_xml": has_gui_xml,
            "embedded_only_no_local_paths": not any("local machine path" in e for e in errors),
            "scripted_objects": len(scripted),
            "parts_checked": len(actual_parts),
            "by_group": dict(by_group),
            "group_visibility": actual_vis,
            "datum_subassemblies_checked": datum_checked,
            "worst_datum_error": {"position_mm": worst_datum_pos, "rotation_rad": worst_datum_rot},
            "worst_difference_from_manifest": dict(worst),
            "volume_confirmed_by_mesh": by_mesh,
            "all_checks_passed": len(errors) == 0,
            "errors": errors,
        }
        if report_path:
            rp = Path(report_path).resolve()
            rp.parent.mkdir(parents=True, exist_ok=True)
            rp.write_text(json.dumps(report, indent=2, sort_keys=True) + "\n")
        return report
    finally:
        if tmp_dir:
            shutil.rmtree(tmp_dir, ignore_errors=True)
