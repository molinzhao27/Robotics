"""Export editable Kobra X projects. Reload each from scratch and re-slice without overrides."""

from __future__ import annotations

import json
import shutil
import subprocess
from pathlib import Path
from tempfile import TemporaryDirectory
from zipfile import ZipFile

import trimesh

from cad.plates import ALTERNATES, LAYOUTS, place
from cad.print_setup import customize
from deskarm.geometry import ROOT
from scripts.slice_estimates import (
    DEFAULT_APP,
    KOBRA,
    PROFILES,
    material_for,
    process_for,
    summarize,
)


def run(folder, args):
    command = [
        DEFAULT_APP / "MacOS/AnycubicSlicerNext",
        "--datadir",
        str(folder / "presets"),
        "--outputdir",
        str(folder),
        "--orient",
        "0",
        "--arrange",
        "0",
        *args,
    ]
    out = subprocess.run(command, cwd=folder, timeout=95, capture_output=True, text=True)
    # The stock Kobra X profile has an empty keep-out list. This specific
    # diagnostic appears on load even with no geometry. Never ignore another.
    errors = [
        line
        for line in (out.stdout + out.stderr).splitlines()
        if "[error]" in line
        and "calc_exclude_triangles:Unable to create exclude triangles" not in line
    ]
    if out.returncode or errors:
        raise RuntimeError((out.stdout + out.stderr)[-1200:])


def project(folder, name, plan, meshes, reference):
    profiles = DEFAULT_APP / PROFILES
    material = material_for(name)
    raw = ROOT / "print" / ("alternate" if name in ALTERNATES else "plates") / (name + ".3mf")
    dest = ROOT / "print/Kobra-X"
    if name in ALTERNATES:
        dest = dest / "upgrade"
    dest.mkdir(exist_ok=True, parents=True)
    machine = profiles / f"machine/{KOBRA}.json"
    process = process_for(name, profiles)
    (folder / "process.json").write_text(json.dumps(process))
    fil = json.loads((profiles / f"filament/Anycubic {material} @{KOBRA}.json").read_text())
    color = "#EBEBE7" if "white" in name or "tpu" in name else "#272A2E"
    if "tpu" in name:
        color = "#57B86A"
    fil["filament_colour"] = [color]
    (folder / "filament.json").write_text(json.dumps(fil))
    density = float(fil["filament_density"][0])
    # Relative filenames in the 3MF source metadata keep projects portable.
    shutil.copyfile(raw, folder / raw.name)
    out = folder / "configured.3mf"
    run(
        folder,
        [
            "--load-settings",
            f"{machine};{folder}/process.json",
            "--load-filaments",
            str(folder / "filament.json"),
            "--export-3mf",
            out.name,
            raw.name,
        ],
    )
    customize(out, name, place(plan, meshes))
    with ZipFile(out) as z:
        assert z.testzip() is None
        for path in z.namelist():
            assert not path.endswith(".gcode")
            contents = z.read(path)
            assert not any(
                v in contents for v in [b"/Users/", b"/private/", b"/var/folders/", b"/tmp/"]
            )
        cfg = json.loads(z.read("Metadata/project_settings.config"))
        assert cfg["printer_settings_id"] == KOBRA
        assert cfg["filament_type"] == [material.split()[0]]
        for key in (
            "wall_loops",
            "sparse_infill_density",
            "sparse_infill_pattern",
            "enable_support",
            "top_shell_layers",
            "bottom_shell_layers",
        ):
            assert cfg[key] == process[key], (name, key, cfg[key])
        if process["enable_support"] == "1":
            assert (
                cfg["enable_support"],
                cfg["support_on_build_plate_only"],
                cfg["support_style"],
            ) == ("1", "1", "snug")
    reload = folder / "reload"
    reload.mkdir()
    shutil.copyfile(out, reload / raw.name)
    run(reload, ["--slice", "0", raw.name])
    fresh, parts = summarize(reload / "plate_1.gcode", place(plan, meshes), density)
    before = reference["plates"][name]
    if (
        abs(before["grams"] - fresh["grams"]) > 0.15
        or abs(before.get("support_g", 0) - fresh.get("support_g", 0)) > 0.05
    ):
        raise ValueError((name, before, fresh))
    for item, v in parts.items():
        assert abs(v - reference["grams_per_part"][item]) < 0.1, (
            item,
            v,
            reference["grams_per_part"][item],
        )
    shutil.copyfile(out, dest / raw.name)
    print(name, fresh, cfg.get("filament_colour"), flush=True)


def main():
    meshes = {p.stem: trimesh.load_mesh(p) for p in (ROOT / "print/stl").glob("*.stl")}
    reference = json.loads((ROOT / "sim/slice.json").read_text())
    for name in sorted(LAYOUTS, key=lambda n: (n != "04_claw_only", n)):
        with TemporaryDirectory(prefix="deskarm-kobra-") as folder:
            project(Path(folder), name, LAYOUTS[name], meshes, reference)


if __name__ == "__main__":
    main()
