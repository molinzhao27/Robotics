"""Portable 3MF Core geometry only, with separate named objects. No printer G-code."""

from __future__ import annotations

from zipfile import ZIP_DEFLATED, ZipFile, ZipInfo

from deskarm.geometry import ROOT

# Coordinates are *centres* of laid-flat STLs in the Kobra X 260 x 260 bed.
# Rows are explicit, so a new parameter that breaks a plate fails loudly.
LAYOUTS = {
    "00_first_fit": [(105, [("00a", 1), ("00b", 1), ("00c", 1), ("00d", 1)]), (152, [("00f", 1)])],
    "01_black_base": [(130, [("01_", 1), ("31_", 1)])],
    "02_black_turntable": [(62, [("03_", 2), ("04_", 1)]), (186, [("02_", 1)])],
    "04_black_claw": [(71, [("11_", 1), ("12_", 1), ("29_", 1)]), (178, [("36_", 1), ("37_", 1)])],
    "05_black_trim": [(41, [("23_", 1)]), (130, [("30_", 1)]), (226, [("25_", 3)])],
    "00_petg_adjusters": [(130, [("33_", 1), ("34_", 1), ("35_", 2)])],
    "01_petg_saddle": [(130, [("32_", 1)])],
    "07_white_practice": [(130, [("20_", 1)])],
    "04_claw_only": [(130, [("36_", 1), ("37_", 1)])],
    "03_black_joints": [(130, [("09_", 2), ("08_", 2)])],
    "06_white_channels": [
        (55, [("06_upper_L", 1)]),
        (105, [("06_upper_R", 1)]),
        (155, [("07_forearm_L", 1)]),
        (205, [("07_forearm_R", 1)]),
    ],
    "00_tip_fit": [(130, [("00g_", 1)])],
    "01_tpu_liners": [(78, [("41_", 2)]), (130, [("39_", 1), ("40_", 1)]), (182, [("41_", 2)])],
    "04_tpu_tips": [(130, [("38_", 2)])],
}


def place(layout, mesh_by_name):
    result = []
    for y, row in layout:
        names = []
        for code, count in row:
            matches = [n for n in mesh_by_name if n.startswith(code)]
            if len(matches) != 1:
                raise ValueError(f"expected one mesh for {code}, found {matches}")
            names.extend(matches * count)
        x = 130 - (sum(mesh_by_name[n].extents[0] for n in names) + (len(names) - 1) * 8) / 2
        for name in names:
            w, depth, h = mesh_by_name[name].extents
            if min(x, 260 - x - w, y - depth / 2, 260 - y - depth / 2) < 8 or h >= 250:
                raise ValueError(f"{name} outside bed margin: {x=}, {y=}, {w=}, {depth=}, {h=}")
            for other, ox, oy in result:
                ow, od, _ = mesh_by_name[other].extents
                if abs(x + w / 2 - ox) < (w + ow) / 2 + 4 and abs(y - oy) < (depth + od) / 2 + 4:
                    raise ValueError(f"insufficient part separation: {name} and {other} at {x, y}")
            result.append((name, x + w / 2, y))
            x += w + 8
    return result


def three_mf(path, items, meshes):
    components = {n: i + 1 for i, n in enumerate(sorted({name for name, x, y in items}))}
    data = [
        '<?xml version="1.0" encoding="UTF-8"?>',
        '<model unit="millimeter" xml:lang="en-US" xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02">',
        f'<metadata name="Title">Deskarm / {path.stem}</metadata>',
        "<resources>",
    ]
    for name, key in components.items():
        m = meshes[name]
        data.append(f'<object id="{key}" type="model" name="{name}"><mesh><vertices>')
        data.extend(f'<vertex x="{x:.6f}" y="{y:.6f}" z="{z:.6f}"/>' for x, y, z in m.vertices)
        data.append("</vertices><triangles>")
        data.extend(f'<triangle v1="{a}" v2="{b}" v3="{c}"/>' for a, b, c in m.faces)
        data.append("</triangles></mesh></object>")
    data.append("</resources><build>")
    for name, x, y in items:
        data.append(
            f'<item objectid="{components[name]}" transform="1 0 0 0 1 0 0 0 1 {x:.5f} {y:.5f} 0"/>'
        )
    data.append("</build></model>")
    contents = {
        "[Content_Types].xml": '<Types xmlns="http://schemas.openxmlformats.org/package/2006/content-types"><Default Extension="rels" ContentType="application/vnd.openxmlformats-package.relationships+xml"/><Default Extension="model" ContentType="application/vnd.ms-package.3dmanufacturing-3dmodel+xml"/></Types>',
        "_rels/.rels": '<Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships"><Relationship Target="/3D/3dmodel.model" Id="rel0" Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel"/></Relationships>',
        "3D/3dmodel.model": "\n".join(data),
    }
    with ZipFile(path, "w", compression=ZIP_DEFLATED) as f:
        for k, v in contents.items():
            f.writestr(ZipInfo(k), v, compress_type=ZIP_DEFLATED, compresslevel=8)


ALTERNATES = {"04_claw_only": ()}


def plates(meshes):
    dest = ROOT / "print/plates"
    dest.mkdir(exist_ok=True, parents=True)
    placed = []
    for plate, layout in LAYOUTS.items():
        items = place(layout, meshes)
        path = dest if plate not in ALTERNATES else ROOT / "print/alternate"
        path.mkdir(exist_ok=True, parents=True)
        three_mf(path / (plate + ".3mf"), items, meshes)
        placed.extend(
            name
            for name, x, y in items
            if plate not in ALTERNATES or name.startswith(ALTERNATES[plate])
        )
    return placed
