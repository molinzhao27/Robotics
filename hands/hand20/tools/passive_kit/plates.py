"""Plan the two changed Kobra X projects from the actual upright and flat STLs.

All coordinates are millimetres. The STL bounding box is already centred in
XY with its bottom at Z zero. Only a translation is allowed at this stage.
"""
from __future__ import annotations

import argparse
import hashlib
import itertools
import json
from pathlib import Path

import numpy as np
import trimesh

PLATE4 = 'r120l8-plate4-thumb_PETG_L0.20.3mf'
TIPS = 'r120l8-tips-full-x5_PETG_L0.16.3mf'
LINKS = ('thumb_1_base', 'thumb_2_cross', 'thumb_3_proximal')
FULL = tuple(f'passive_{d}_tip' for d in ('index', 'middle', 'ring', 'little', 'thumb'))
BED_MM = 260.
PLATES = {
    PLATE4: (LINKS, (85, 130, 175), (3, 6, 3), .20, 'grid', 5, 5),
    TIPS: (FULL, (46, 88, 130, 172, 214), (6,) * 5, .16, 'gyroid', 6, 4),
}


def layout(kit: Path) -> dict:
    """Read all eight staged files back. Fail on wrong orientation or insufficient spacing."""
    plans = []
    for filename, (names, xs, brims, layer, pattern, top, bottom) in PLATES.items():
        objects, boxes = [], []
        for name, x, brim in zip(names, xs, brims, strict=True):
            path = kit / 'stl' / f'{name}.stl'
            m = trimesh.load(path, force='mesh')
            if not m.is_volume or m.body_count != 1 or not np.isfinite(m.vertices).all():
                raise ValueError(f'{name} must be a single closed positive mesh')
            if abs(m.bounds[0, 2]) > 1e-4 or np.abs(m.bounds.mean(0)[:2]).max() > 1e-4:
                raise ValueError(f'{name} is off bed or off centre')
            upright = name in FULL or name == 'thumb_2_cross'
            if upright != (m.extents[2] > 30):
                raise ValueError(f'{name} is in the wrong orientation')
            pos = [x, 130, 0]
            box = m.bounds[:, :2] + pos[:2] + np.array([[-brim], [brim]])
            if box.min() < 10 or box.max() > BED_MM - 10:
                raise ValueError(f'{name} is outside the bed margin')
            boxes.append(box)
            objects.append(dict(name=name, stl=path.relative_to(kit).as_posix(),
                                sha256=hashlib.sha256(path.read_bytes()).hexdigest(),
                                size_mm=m.extents.round(5).tolist(), translate_mm=pos,
                                orientation='upright' if upright else 'dorsal down',
                                outer_brim_mm=brim, faces=len(m.faces),
                                volume_mm3=round(float(m.volume), 4)))
        gaps = [float(np.linalg.norm(np.maximum(0, np.maximum(a[0] - b[1], b[0] - a[1]))))
                for a, b in itertools.combinations(boxes, 2)]
        if min(gaps) < 6.:
            raise ValueError(f'{filename} leaves too little room between brims')
        plans.append(dict(project=filename, layer_mm=layer, top_layers=top, bottom_layers=bottom,
                          infill_pattern=pattern, min_brim_gap_mm=round(min(gaps), 4), objects=objects))
    return dict(schema='hand20.passive_kit.reslice.v1', units='mm',
                build='HAND20 right R120 L8, unpowered 23-part fit hand',
                status='CAD inputs for Linux slicing and review only. No machine code.',
                printer='Anycubic Kobra X', bed_xy_mm=[BED_MM, BED_MM], nozzle_mm=.4,
                material='PETG', first_layer_mm=.20, first_layer_line_width_mm=.42,
                walls=4, wall_generator='classic', sparse_infill_percent=15, supports=False,
                scale=1., rotation_deg=[0, 0, 0],
                placement='Translate original, XY-centred STL by translate_mm. Do not reorient or auto-arrange.',
                notes=['Preserve separate object brims on Plate 4. T2 stands on both CMC ears.',
                       'Review T2 slot roof, stops, both tilted axle exits and nut pockets layer by layer.',
                       'Tips stay upright. Label index, middle, ring, little and thumb from left to right.',
                       'Check the stock 75 deg C bed setting against the actual spool before any physical print.'],
                plates=plans)


def write_plan(kit: Path, out: Path) -> None:
    out.write_text(json.dumps(layout(kit), indent=2) + '\n')


if __name__ == '__main__':
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('--kit', required=True, type=Path)
    cli.add_argument('--out', required=True, type=Path)
    args = cli.parse_args()
    write_plan(args.kit, args.out)
