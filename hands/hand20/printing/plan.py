"""Prepare HAND20 qualification or exported plates. Add --slice on macOS for checked 3MF projects."""

import argparse
import json
import re
import subprocess
import tempfile
from collections import defaultdict
from pathlib import Path

import geometry as g
import kobra
import trimesh
from coupons import flex_strip

ROOT = Path(__file__).resolve().parents[1]
PRESETS = {"petg": "PETG", "pla": "PLA", "tpu95a": "TPU 95A"}
KIT = {"01_ladder", "02_front", "03_rear", "04_seat", "05_arm"}


def filament(material):
    key = re.sub(r"[ _-]", "", material.lower())
    if key not in PRESETS:
        raise ValueError(f"no verified preset for {material!r}, set --trial-material explicitly for fit studies")
    return PRESETS[key]


def inputs(folder, kit, down, trials):
    source = folder / ("report.json" if kit else "manifest.json")
    data = json.loads(source.read_text())
    if data["units"] != "mm":
        raise ValueError("millimetres required")
    dims = None
    if kit:
        if {p["name"] for p in data["parts"]} != KIT or down or trials:
            raise ValueError("expected the five qualification coupons as supplied, flat PETG, no overrides")
        dims = data["derived_mm"] | {"pcd": data["profile"]["stator_witness_pcd_mm"]}
    elif data["schema"] != "hand20.export.v1" or data["diagnostic"] or data.get("errors"):
        raise ValueError("expected a strict, error-free HAND20 v1 export")
    report = {
        "schema": "hand20.plates.v1",
        "source": source.name,
        "source_sha256": kobra.sha(source),
        "selection": {k: data[k] for k in ("variant", "module", "pose") if k in data},
        "units": "mm",
        "bed_mm": [g.BED] * 3,
        "margin_mm": g.MARGIN,
        "part_gap_mm": g.GAP,
        "excluded": [],
        "plates": [],
        "physical_print_tested": False,
    }
    groups = defaultdict(list)
    names = set()
    materials = set()
    for row in data["parts"]:
        name = row["name"]
        if not re.fullmatch(r"[a-z0-9_]+", name) or name in names:
            raise ValueError(f"bad or duplicate name: {name}")
        names.add(name)
        if not kit:
            if row["printable"] is not (row["process"] == "print"):
                raise ValueError(f"{name}: inconsistent printable flag")
            if not row["printable"]:
                report["excluded"].append({"name": name, "process": row["process"]})
                continue
        path = (folder / row["stl"]).resolve()
        if path.suffix.lower() != ".stl" or not path.is_relative_to(folder.resolve()):
            raise ValueError(f"{name}: expected local STL")
        digest = kobra.sha(path)
        if row.get("stl_sha256", digest) != digest:
            raise ValueError(f"{name}: STL hash mismatch")
        material = "PETG" if kit else row["material"]
        materials.add(material)
        preset = filament(trials.get(material, material))
        color = "sample" if kit else row["color"].upper()
        if not kit and not re.fullmatch("#[0-9A-F]{6}", color):
            raise ValueError(f"{name}: invalid color")
        record = {
            "name": name,
            "source": row["stl"],
            "stl_sha256": digest,
            "material": material,
            "trial_substitution": material in trials,
            "volume_mm3": row["volume_mm3"],
        }
        try:
            item = g.prepare(path, record, "-z" if kit else down.pop(name, None))
        except (ValueError, KeyError) as error:
            raise ValueError(f"{name}: {error}") from error
        stage = ("ladder" if name == "01_ladder" else "fixture") if kit else "hand"
        support = not kit and item.info["support_review"]
        groups[stage, preset, color, support, material].append(item)
    if down or trials.keys() - materials:
        raise ValueError(f"unused overrides: {list(down)} {trials.keys() - materials}")
    if not groups:
        raise ValueError("no print-process parts in this selection")
    return report, groups, dims


def plan(args):
    substitutions = dict(args.trial_material)
    report, groups, dims = inputs(args.kit or args.export, bool(args.kit), dict(args.down), substitutions)
    if args.flex:
        if not args.kit:
            raise ValueError("--flex is an extra qualification plate, use with --kit")
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "flex_strip.stl"
            volume = flex_strip(path)
            record = {
                "name": "flex_strip",
                "source": "coupons.py: flex_strip",
                "stl_sha256": kobra.sha(path),
                "material": "TPU 95A",
                "trial_substitution": False,
                "volume_mm3": volume,
            }
            groups["strip", "TPU 95A", "sample", False, "TPU 95A"].append(g.prepare(path, record, "-z"))
    config = json.loads((ROOT / "config/printer.json").read_text()) if args.slice else None
    out = args.out
    out.mkdir(parents=True, exist_ok=True)
    if any(out.iterdir()):
        raise ValueError("choose an empty output directory to avoid stale plates")
    errors, halted = [], False
    for stage, preset, color, support, material in sorted(groups, key=lambda k: (k[0] != "ladder", k)):
        parts = groups[stage, preset, color, support, material]
        for items, clearance in g.shelves(parts):
            label = f"{len(report['plates']) + 1:02}_{stage}_{preset.replace(' ', '_')}_{color.lstrip('#')}"
            if material in substitutions:
                label += "_trial"
            if support:
                label += "_support"
            plate = {
                "label": label,
                "filament": preset,
                "source_material": material,
                "color": color,
                "support_enabled": support,
                "gap_mm": clearance,
                "parts": [i.info for i in items],
            }
            report["plates"].append(plate)
            stl = out / f"{label}.stl"
            trimesh.util.concatenate([i.mesh for i in items]).export(stl)
            plate.update(stl=stl.name, stl_sha256=kobra.sha(stl))
            print(label, len(items), "parts", flush=True)
            if args.slice:
                if halted:
                    result = {"errors": ["not attempted after an earlier slicer failure"]}
                else:
                    try:
                        result = kobra.slice_plate(
                            items, preset, config, support, out / f"{label}.3mf", dims, args.stock_first_width
                        )
                    except (ValueError, RuntimeError, OSError, subprocess.TimeoutExpired) as error:
                        halted = isinstance(error, (RuntimeError, subprocess.TimeoutExpired))
                        result = {"errors": [str(error)]}
                plate["slice"] = result
                errors.extend(f"{label}: {e}" for e in result["errors"])
                print(result.get("grams"), "g", result.get("time"), result["errors"], flush=True)
    report["status"] = "failed" if errors else "sliced_for_review" if args.slice else "geometry_only"
    (out / "manifest.json").write_text(json.dumps(report, indent=2, allow_nan=False) + "\n")
    return int(bool(errors))


def pair(value):
    if "=" not in value:
        raise argparse.ArgumentTypeError("expected key=value")
    return value.split("=", 1)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--export", type=Path, help="strict export directory")
    mode.add_argument("--kit", type=Path, nargs="?", const=ROOT / "qualification/exports")
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--slice", action="store_true")
    parser.add_argument("--flex", action="store_true", help="add a TPU 95A strip to the kit")
    parser.add_argument("--stock-first-width", action="store_true", help="compare the 0.50 mm stock baseline")
    parser.add_argument("--down", action="append", type=pair, default=[], metavar="PART=-z")
    parser.add_argument("--trial-material", action="append", type=pair, default=[], metavar="MATERIAL=PETG")
    try:
        raise SystemExit(plan(parser.parse_args()))
    except (ValueError, OSError, KeyError) as exc:
        parser.exit(2, f"{exc}\n")
