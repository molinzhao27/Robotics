"""Single-material Kobra X layouts. Preserve each STL's original print orientation."""

import json
from pathlib import Path

from .plates import three_mf
from .print_setup import customize

# Bed XY centres in mm. The 00 series checks are separate from the long prints.
PACKED = {
    "00_black_fit": [
        ("00a", 79.0, 146.0),
        ("00b", 121.0, 146.0),
        ("00d", 159.0, 146.0),
        ("00c", 105.0, 174.0),
        ("00g", 150.0, 174.0),
        ("00f", 130.0, 105.0),
    ],
    "01_tpu_flex": [
        ("39", 95.0, 130.0),
        ("40", 149.0, 130.0),
        ("38", 178.0, 120.0),
        ("38", 178.0, 139.0),
        ("41", 94.0, 85.0),
        ("41", 155.0, 85.0),
        ("41", 94.0, 175.0),
        ("41", 155.0, 175.0),
    ],
    "02_petg_adjusters": [
        ("35", 93.0, 111.0),
        ("35", 93.0, 149.0),
        ("33", 131.0, 130.0),
        ("34", 165.0, 130.0),
    ],
    "03_petg_saddle": [("32", 130.0, 130.0)],
    "04_white_links": [
        ("07_forearm_L", 130.0, 74.0),
        ("06_upper_L", 115.0, 112.0),
        ("06_upper_R", 115.0, 150.0),
        ("07_forearm_R", 130.0, 188.0),
        ("20", 228.0, 134.0),
    ],
    "05_black_frame": [
        ("04", 90.0, 136.0),
        ("09", 143.0, 136.0),
        ("09", 181.0, 136.0),
        ("25", 181.0, 82.0),
        ("25", 149.0, 82.0),
        ("25", 117.0, 82.0),
        ("02", 110.0, 212.0),
        ("03", 172.0, 178.0),
        ("03", 172.0, 198.0),
        ("31", 226.0, 166.0),
        ("30", 74.0, 64.0),
    ],
    # Leave room for the support bases under the two jaws, including 36.
    "06_black_hand": [
        ("01", 91.2, 91.6),
        ("12", 161.0, 110.8),
        ("36", 154.0, 173.45),
        ("37", 65.8, 161.3),
        ("08", 158.0, 69.9),
        ("08", 207.3, 69.9),
        ("11", 219.0, 117.6),
        ("23", 161.5, 28.9),
        ("29", 102.0, 231.25),
    ],
}
COMBINED = {
    "02_petg_all": [
        ("35", 61, 111),
        ("35", 61, 149),
        ("33", 99, 130),
        ("34", 133, 130),
        ("32", 196, 130),
    ]
}


def resolve(coords, meshes):
    items = []
    for code, x, y in coords:
        (name,) = [k for k in meshes if k == code or k.startswith(code + "_")]
        w, d, h = meshes[name].extents
        margin = min(x - w / 2, y - d / 2, 260 - x - w / 2, 260 - y - d / 2)
        if margin < 8 - 1e-4 or h > 250:
            raise ValueError((name, margin))
        for other, ox, oy in items:
            ow, od, _ = meshes[other].extents
            gap = max(abs(x - ox) - (w + ow) / 2, abs(y - oy) - (d + od) / 2)
            if gap < 4.0 - 1e-4:
                raise ValueError((name, other, gap))
        items.append((name, x, y))
    return items


def overrides(items):
    options = {}
    for name, _, _ in items:
        o = {}
        if name not in ("36_cradle", "37_hook", "00g_tip_fit"):
            o["enable_support"] = "0"
        if name.startswith(("01_", "31_")):
            o["sparse_infill_density"] = "20%"
        if name.startswith("20_"):
            o["sparse_infill_density"] = "15%"
        if name.startswith("38_"):
            o["sparse_infill_density"] = "20%"
            o["wall_loops"] = "3"
        options[name] = o
    return options


def make_project(folder, name, items, meshes):
    from scripts.kobra_projects import run
    from scripts.slice_estimates import DEFAULT_APP, KOBRA, PROFILES, material_for, process_for

    folder = Path(folder).resolve()
    pr = DEFAULT_APP / PROFILES
    machine = pr / f"machine/{KOBRA}.json"
    raw = folder / ("sample_post.3mf" if name.startswith("test_") else "layout.3mf")
    three_mf(raw, items, meshes)
    profile = {
        "00_black_fit": "00_tip_fit",
        "06_black_hand": "04_black_claw",
        "01_tpu_flex": "01_tpu_liners",
        "02_petg_adjusters": "00_petg_adjusters",
        "03_petg_saddle": "01_petg_saddle",
        "02_petg_all": "01_petg_saddle",
        "test_petg": "00_petg_adjusters",
        "test_tpu": "01_tpu_liners",
    }.get(name, name)
    process = process_for(profile, pr)
    process.update(quality(name))
    filament = json.loads(
        (pr / f"filament/Anycubic {material_for(name)} @{KOBRA}.json").read_text()
    )
    filament["filament_colour"] = [
        "#EBEBE7" if "white" in name else "#57B86A" if "tpu" in name else "#272A2E"
    ]
    (folder / "process.json").write_text(json.dumps(process))
    (folder / "filament.json").write_text(json.dumps(filament))
    file = folder / (name + ".3mf")
    run(
        folder,
        [
            "--load-settings",
            f"{machine};{folder}/process.json",
            "--load-filaments",
            str(folder / "filament.json"),
            "--export-3mf",
            file.name,
            raw.name,
        ],
    )
    customize(file, name, items, overrides=overrides(items))
    return file


def quality(name):
    """Slow the initial layer and visible surfaces. Keep stock cooling and extrusion."""
    opts = {}
    if name not in ("00_black_fit", "03_petg_saddle", "06_black_hand", "test_pla"):
        opts.update(seam_position="nearest")
    if "tpu" in name:
        return opts
    petg = "petg" in name
    first, base, finish = (20, 30, 60) if petg else (25, 45, 85)
    opts.update(
        initial_layer_speed=str(first),
        initial_layer_infill_speed=str(base),
        top_surface_speed=str(finish),
        outer_wall_speed=str(finish),
        small_perimeter_threshold="8",
        small_perimeter_speed="50%",
    )
    return opts
