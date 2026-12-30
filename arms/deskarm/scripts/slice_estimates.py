"""Rehearse slicing locally with AnycubicSlicerNext. No device, network or send command.

Only mass/time results are retained. The temporary machine profile adds a 2x2 mm
exclusion at the origin to avoid a spurious empty-array warning in 2.0.0.3.
All objects are at least 8 mm from this bed's edges. The stock profile gave the
same masses. The temporary G-code is deliberately discarded.
"""

import json
import math
import subprocess
from argparse import ArgumentParser
from collections import defaultdict
from pathlib import Path
from tempfile import TemporaryDirectory

import trimesh

from cad.plates import ALTERNATES, LAYOUTS, place
from cad.print_setup import CUSTOM, customize
from deskarm.geometry import ROOT

KOBRA = "Anycubic Kobra X 0.4 nozzle"
DEFAULT_APP = Path("/Applications/AnycubicSlicerNext.app/Contents")
PROFILES = Path("Resources/profiles/Anycubic")
FILAMENT_AREA = math.pi * (1.75 / 2) ** 2


def summarize(gcode, items, density=1.24):
    masses = defaultdict(float)
    support = 0.0
    removable = False
    labels = {}
    current = None
    used = None
    duration = None
    relative = False
    for line in gcode.open():
        if line.startswith(";TYPE:"):
            removable = line.startswith(";TYPE:Support")
        elif line.startswith("EXCLUDE_OBJECT_DEFINE"):
            key = line.split()[1][5:]
            x, y = map(float, line.split()[2][7:].split(","))
            names = [n for n, xx, yy in items if abs(xx - x) + abs(yy - y) < 0.1]
            if len(names) != 1:
                raise ValueError(f"unexpected sliced centre at {x}, {y}")
            labels[key] = names[0]
        elif line.startswith("EXCLUDE_OBJECT_START"):
            current = line.split()[1][5:]
        elif line.startswith("EXCLUDE_OBJECT_END"):
            current = None
        elif (
            current is not None
            and line.startswith(("G1 ", "G2 ", "G3 "))
            and " E" in line
            and " X" in line
        ):
            grams = max(0, float(line.split(" E")[1].split()[0])) * FILAMENT_AREA * density / 1000
            if removable:
                support += grams
            else:
                masses[current] += grams
        elif line.startswith("; total filament used [g]"):
            used = float(line.split(" = ")[1])
        elif line.startswith("; estimated printing time (normal mode)"):
            duration = line.split(" = ")[1].strip()
        elif line.startswith("; use_relative_e_distances = 1"):
            relative = True
    if not (
        relative
        and len(masses) == len(items)
        and used
        and duration
        and abs(sum(masses.values()) + support - used) < 0.3
    ):
        raise ValueError(f"unexpected extrusion totals or G-code format for {gcode.name}")
    means = {}
    for name in sorted(set(labels.values())):
        values = [v for key, v in masses.items() if labels[key] == name]
        means[name] = round(sum(values) / len(values), 2)
    report = dict(grams=used, time=duration)
    if support:
        report.update(support_g=round(support, 2))
    return report, means


def material_for(name):
    return "TPU 95A" if "tpu" in name else "PETG" if "petg" in name else "PLA"


def process_for(name, presets):
    petg = "petg" in name
    process = json.loads((presets / f"process/0.20mm Standard @{KOBRA}.json").read_text())
    infill = {
        "00_petg_adjusters": "50%",
        "01_petg_saddle": "50%",
        "01_black_base": "20%",
        "07_white_practice": "15%",
    }.get(name, "30%")
    process.update(
        wall_loops="6" if petg else "4",
        bottom_shell_layers="6" if petg else "5",
        top_shell_layers="6" if petg else "5",
        sparse_infill_pattern="gyroid",
        sparse_infill_density=infill,
        brim_type="no_brim",
        enable_support="0",
    )
    if name in ("04_black_claw", "04_claw_only", "00_tip_fit"):
        # Keep the motor pocket clear. Support the fingers and contact pegs from the plate.
        process.update(
            enable_support="1",
            support_on_build_plate_only="1",
            support_type="normal(auto)",
            support_style="snug",
            support_threshold_angle="35",
            support_top_z_distance="0.2",
            support_interface_top_layers="3",
        )
    if name in ("04_tpu_tips", "01_tpu_liners"):
        # Print both small caps open side down, supported by the flat annulus.
        process.update(
            wall_loops="3",
            sparse_infill_density="20%",
            initial_layer_speed="15",
            initial_layer_infill_speed="15",
            outer_wall_speed="20",
            inner_wall_speed="25",
            bridge_speed="14",
            sparse_infill_speed="25",
            top_surface_speed="20",
            internal_solid_infill_speed="25",
        )
    if name == "01_tpu_liners":
        process.update(wall_loops="4", sparse_infill_density="30%")
    return process


def slice_plates(app, work, stock=False, *, layouts=None):
    presets = app / PROFILES
    exe = app / "MacOS/AnycubicSlicerNext"
    machine = presets / f"machine/{KOBRA}.json"
    if not stock:
        params = json.loads(machine.read_text())
        if not params.get("bed_exclude_area"):
            params["bed_exclude_area"] = ["0x0", "2x0", "2x2", "0x2"]
            machine = work / "machine.json"
            machine.write_text(json.dumps(params))
    meshes = {p.stem: trimesh.load_mesh(p) for p in (ROOT / "print/stl").glob("*.stl")}
    per_plate = {}
    grams = {}
    for name, layout in sorted((LAYOUTS if layouts is None else layouts).items()):
        material = material_for(name)
        filament = presets / f"filament/Anycubic {material} @{KOBRA}.json"
        density = float(json.loads(filament.read_text())["filament_density"][0])
        folder = work / name
        folder.mkdir()
        process = process_for(name, presets)
        (folder / "process.json").write_text(json.dumps(process))
        args = [
            str(exe),
            "--datadir",
            str(work / "profiles"),
            "--orient",
            "0",
            "--arrange",
            "0",
            "--outputdir",
            str(folder),
        ]
        overrides = [
            "--load-settings",
            f"{machine};{folder}/process.json",
            "--load-filaments",
            str(filament),
        ]
        raw = ROOT / "print" / ("alternate" if name in ALTERNATES else "plates") / (name + ".3mf")

        def execute(command):
            run = subprocess.run(
                command, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, timeout=90
            )
            errors = [
                line
                for line in run.stdout.splitlines()
                if "[error]" in line
                and not (
                    stock and "calc_exclude_triangles:Unable to create exclude triangles" in line
                )
            ]
            if run.returncode or errors:
                raise RuntimeError(run.stdout[-1600:])

        if name in CUSTOM:
            # The project carries per-object settings that a global process
            # preset cannot express. Include them in the reference mass too.
            configured = folder / "configured.3mf"
            execute([*args, *overrides, "--export-3mf", configured.name, str(raw)])
            customize(configured, name, place(layout, meshes))
            execute([*args, "--slice", "0", str(configured)])
        else:
            execute([*args, *overrides, "--slice", "0", str(raw)])
        result, parts = summarize(folder / "plate_1.gcode", place(layout, meshes), density)
        print(name, result, flush=True)
        per_plate[name] = result
        if (
            name in ("04_black_claw", "04_claw_only", "00_tip_fit")
            and result.get("support_g", 0) <= 0
        ):
            raise ValueError("Missing supports under tapered fingers")
        if name not in ALTERNATES:
            grams.update(parts)
    return dict(plates=per_plate, grams_per_part=dict(sorted(grams.items())))


def main():
    p = ArgumentParser(description=__doc__)
    p.add_argument("--app", default=DEFAULT_APP, type=Path)
    p.add_argument("--stock", action="store_true", help="keep the stock empty bed-exclusion array")
    p.add_argument("--out", type=Path, default=ROOT / "sim/slice.json")
    args = p.parse_args()
    with TemporaryDirectory(prefix="deskarm-slice-") as directory:
        result = slice_plates(args.app, Path(directory), args.stock)
    args.out.write_text(json.dumps(result, indent=2) + "\n")


if __name__ == "__main__":
    main()
