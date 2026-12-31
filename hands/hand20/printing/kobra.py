"""Anycubic Slicer Next for macOS, network denied. No retained machine instructions."""

import hashlib
import json
import os
import plistlib
import re
import subprocess
import tempfile
from pathlib import Path
from xml.etree import ElementTree as ET
from zipfile import ZIP_DEFLATED, ZipFile

import numpy as np
from coupons import inspect_coupon
from geometry import BED, FIRST, LAYER, gap
from production.preflight import require

APP = Path("/Applications/AnycubicSlicerNext.app/Contents")
PROFILES = APP / "Resources/profiles/Anycubic"
MACHINE = "Anycubic Kobra X 0.4 nozzle"
PROCESS = "0.16mm Standard @" + MACHINE
COORD = re.compile(r"([XYE])(-?[.0-9]+)")


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def profiles(material, config):
    filament = f"Anycubic {material} @{MACHINE}"
    paths = [
        PROFILES / group / f"{name}.json"
        for group, name in (("machine", MACHINE), ("process", PROCESS), ("filament", filament))
    ]
    machine, process, spool = data = [json.loads(p.read_text()) for p in paths]
    version = plistlib.loads((APP / "Info.plist").read_bytes())["CFBundleShortVersionString"]
    if (
        machine["printer_settings_id"] != MACHINE
        or machine["nozzle_diameter"] != ["0.4"]
        or machine["printable_area"] != ["0x0", "260x0", "260x260", "0x260"]
        or float(machine["printable_height"]) != BED
        or machine["bed_exclude_area"]
        or machine["version"] != config["nozzle"]["supported_diameters"]["0.4"]["profile_version"]
        or process["print_settings_id"] != PROCESS
        or spool["filament_settings_id"] != [filament]
        or MACHINE not in spool["compatible_printers"]
    ):
        raise ValueError("wrong Kobra X machine, build volume, profile version or preset")
    proof = {p.stem: {"version": d["version"], "sha256": sha(p)} for p, d in zip(paths, data)}
    return paths, process, {"app_version": version, "profiles": proof}


def run(folder, files, *, options=()):
    """Slice explicit input files in an isolated temporary directory."""
    for file in files:
        if Path(file).suffix.lower() == ".3mf":
            require(folder / file)
    folder.mkdir(exist_ok=True)
    (folder / "data").mkdir()
    cmd = [
        "/usr/bin/sandbox-exec",
        "-p",
        "(version 1)(allow default)(deny network*)",
        str(APP / "MacOS/AnycubicSlicerNext"),
        "--debug",
        "1",
        "--datadir",
        str(folder / "data"),
        "--slice",
        "0",
        "--outputdir",
        str(folder),
        *options,
        *map(str, files),
    ]
    env = dict(os.environ, HOME=str(folder), CFFIXED_USER_HOME=str(folder), TMPDIR=str(folder))
    r = subprocess.run(
        cmd, check=False, cwd=folder, env=env, capture_output=True, text=True, errors="replace", timeout=240
    )
    codes = list(folder.glob("plate_*.gcode"))
    if r.returncode or len(codes) != 1:
        raise RuntimeError(f"slicer exit {r.returncode}, {len(codes)} plates. {(r.stdout + r.stderr)[-500:]}")
    messages = [
        s.split("]", 3)[-1].strip()
        for s in (r.stdout + r.stderr).splitlines()
        if "[error]" in s or "[warning]" in s
    ]
    return codes[0], sorted(set(messages))


def inspect(code, items, expected, dims=None):
    """Track model layers independently of support, brims and travel."""
    wanted = {p.info["name"]: p for p in items}
    layers = {name: set() for name in wanted}
    envelopes = {name: [BED, BED, 0, 0] for name in wanted}
    labels, settings, samples = {}, {}, {}
    model_boxes = {k: v.copy() for k, v in envelopes.items()}
    name = None
    z = x = y = support = brim = 0.0
    width = 0.5
    relative = False
    kind = "Custom"
    margin = BED
    for line in code.open():
        if line.startswith("EXCLUDE_OBJECT_DEFINE "):
            uid = line.split()[1][5:]
            part = uid.split(".stl")[0]
            if part not in wanted or part in labels.values():
                raise ValueError(f"unexpected object {uid}")
            labels[uid] = part
        elif line.startswith("EXCLUDE_OBJECT_START "):
            name = labels[line.split()[1][5:]]
        elif line.startswith("EXCLUDE_OBJECT_END"):
            name = None
        elif line.startswith(";TYPE:"):
            kind = line[6:].strip()
        elif line.startswith(";Z:"):
            z = float(line[3:])
        elif line.startswith(";WIDTH:"):
            width = float(line[7:])
        elif line.startswith("; ") and " = " in line:
            key, value = line[2:].rstrip("\n").split(" = ", 1)
            settings[key] = value.strip('"')
        elif line.startswith(("M83", "M82")):
            relative = line.startswith("M83")
        elif z and line.startswith(("G2 ", "G3 ", "G91 ")):
            raise ValueError("unsupported arc or relative motion")
        elif line.startswith(("G1 ", "G0 ")):
            c = {k: float(v) for k, v in COORD.findall(line.split(";")[0])}
            a, b = x, y
            x, y = c.get("X", a), c.get("Y", b)
            if not z or kind == "Custom" or (x, y) == (a, b) or c.get("E", 0) <= 0:
                continue
            if not relative:
                raise ValueError("expected M83 relative extrusion")
            r = width / 2
            margin = min(margin, min(x, y, a, b, BED - x, BED - y, BED - a, BED - b) - r)
            auxiliary = kind.startswith("Support") or kind == "Brim"
            if name:
                for box in [envelopes[name]] if auxiliary else [envelopes[name], model_boxes[name]]:
                    box[:] = (
                        min(box[0], a - r, x - r),
                        min(box[1], b - r, y - r),
                        max(box[2], a + r, x + r),
                        max(box[3], b + r, y + r),
                    )
            if kind.startswith("Support"):
                support += c["E"]
            elif kind == "Brim":
                brim += c["E"]
            elif name:
                layers[name].add(z)
                if dims and name in ("01_ladder", "04_seat"):
                    samples.setdefault(name, []).append((z, width, a, b, x, y))
    errors = [f"expected {k}={v}, got {settings.get(k)}" for k, v in expected.items() if settings.get(k) != v]
    for key, part in wanted.items():
        heights = sorted(layers[key])
        if (
            not heights
            or abs(heights[-1] - part.mesh.extents[2]) > LAYER
            or not np.allclose(heights, FIRST + LAYER * np.arange(len(heights)), atol=0.001)
        ):
            errors.append(f"{key}: missing or unexpected model layers")
        if heights:
            box = np.array(model_boxes[key]).reshape(2, 2)
            if np.max(np.abs(part.mesh.bounds[:, :2] - box)) > 1:
                errors.append(f"{key}: misplaced or incomplete XY envelope")
    clearance = gap(np.array(list(envelopes.values())).reshape(-1, 2, 2))
    if margin < 2 or (clearance is not None and clearance < 1):
        errors.append("deposition too close to edge or adjacent object")
    if support > 0 and expected["enable_support"] == "0":
        errors.append("unexpected support")
    if support == 0 and any(p.info["island_starts"] for p in items):
        errors.append("isolated starts but no supports extruded")
    probes = {k: inspect_coupon(k, wanted[k].matrix, v, dims) for k, v in samples.items()}
    keys = (
        *expected,
        "curr_bed_type",
        "nozzle_temperature",
        "nozzle_temperature_initial_layer",
        "textured_plate_temp",
        "support_type",
        "filament_type",
        "initial_layer_line_width",
        "wall_generator",
        "elefant_foot_compensation",
    )
    return {
        "settings": {k: settings.get(k) for k in keys},
        "errors": errors,
        "coupon_probes": probes,
        "grams": float(settings["filament used [g]"]),
        "time": settings["estimated printing time (normal mode)"],
        "edge_mm": round(margin, 3),
        "gap_mm": round(clearance, 3) if clearance is not None else None,
        "model_layer_counts": {k: len(v) for k, v in layers.items()},
        "support_filament_mm": round(support, 2),
        "brim_filament_mm": round(brim, 2),
    }


def first(folder, items, material, config, support, changes, dims):
    paths, process, proof = profiles(material, config)
    opts = (
        config["slicer_cli"]["proven_structural_process_overrides"]
        | {"enable_support": str(int(support))}
        | changes
    )
    (folder / "process.json").write_text(json.dumps(process | opts))
    files = []
    for item in items:
        files.append(str(folder / (item.info["name"] + ".stl")))
        item.mesh.export(files[-1])
    code, log = run(
        folder,
        files,
        options=[
            "--load-settings",
            f"{paths[0]};{folder / 'process.json'}",
            "--load-filaments",
            str(paths[2]),
            "--load-filament-ids",
            ",".join("1" * len(files)),
            "--arrange",
            "0",
            "--export-3mf",
            "plate.3mf",
        ],
    )
    expected = opts | {
        "printer_settings_id": MACHINE,
        "print_settings_id": PROCESS,
        "filament_settings_id": paths[2].stem,
        "nozzle_diameter": "0.4",
        "initial_layer_print_height": "0.2",
        "print_sequence": "by layer",
        "wall_generator": "classic",
        "curr_bed_type": "Textured PEI Plate",
        "support_type": "tree(auto)",
        "filament_type": material.split()[0],
    }
    result = inspect(code, items, expected, dims)
    return proof | result | {"cli_messages": log}, expected


def clean(src, dst):
    """Retain editable settings and labelled models. Drop sliced outputs and their links."""
    with ZipFile(src) as archive, ZipFile(dst, "w", ZIP_DEFLATED) as out:
        warnings = [w.attrib for w in ET.fromstring(archive.read("Metadata/slice_info.config")).iter("warning")]
        for name in archive.namelist():
            if ".gcode" in name or name.endswith(
                ("model_settings.config.rels", "slice_info.config", "plate_1.json")
            ):
                continue
            data = archive.read(name)
            if name == "[Content_Types].xml":
                data = re.sub(rb'\s*<Default Extension="gcode"[^>]*/>', b"", data)
            if name == "_rels/.rels":
                data = re.sub(rb'\s*<Relationship Target="/Metadata/plate_[^>]+png"[^>]*/>', b"", data)
            if name.endswith("model_settings.config"):
                data = re.sub(rb'\s*<metadata key="gcode_file"[^>]*/>', b"", data)
            if name.endswith("project_settings.config"):
                for key, value in json.loads(data).items():
                    if (
                        re.search("^print_?host$|printhost_(user|port|cafile)|api_?key|password|webui", key)
                        and any(value if isinstance(value, list) else [value])
                        and value != "0"
                    ):
                        raise ValueError(f"unexpected connection setting {key}")
            if any(
                token in data for token in (b"/Users/", b"/private/", b"/var/folders/", b"Metadata/plate_1.gcode")
            ):
                raise ValueError(f"path or toolpath reference in {name}")
            out.writestr(name, data)
    return warnings


def slice_plate(items, material, config, support, dest, dims=None, baseline=False):
    with tempfile.TemporaryDirectory(prefix="hand20_") as tmp:
        root = Path(tmp)
        changes = {} if baseline else {"initial_layer_line_width": "0.42"}
        result, expected = first(root, items, material, config, support, changes, dims)
        project = root / "models.3mf"
        result["warnings"] = clean(root / "plate.3mf", project)
        code, messages = run(root / "again", [project])
        check = inspect(code, items, expected, dims)
        result["reslice"] = {"grams": check["grams"], "time": check["time"], "cli_messages": messages}
        result["errors"].extend("reslice: " + e for e in check["errors"])
        for key in ("settings", "model_layer_counts", "coupon_probes"):
            if result[key] != check[key]:
                result["errors"].append("reslice mismatch: " + key)
        if abs(result["grams"] - check["grams"]) > 0.02 * result["grams"]:
            result["errors"].append("reslice mass changed by >2%")
        probes = result["coupon_probes"]
        if "04_seat" in probes:
            seat = probes["04_seat"]
            if any(w["missed_midpoint_z_mm"] for w in seat["witnesses"]):
                result["errors"].append("seat witness midpoint missed")
            if min(seat["pivot_opening_mm"], seat["bore_opening_mm"]) <= 0 or any(
                w["hole_opening_mm"] <= 0 for w in seat["witnesses"]
            ):
                result["errors"].append("seat hole closed")
        if "01_ladder" in probes:
            ladder = probes["01_ladder"]
            if min([d for row in ladder["hole_openings_mm"] for d in row] + ladder["slot_mid_openings_mm"]) <= 0:
                result["errors"].append("ladder hole or slot midpoint closed")
        if not result["errors"]:
            dest.write_bytes(project.read_bytes())
            result.update(project=dest.name, project_sha256=sha(dest))
        return result
