"""Export the mold: STEP in the drive frame, STL in print pose, one trial plate."""
from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))

import cadquery as cq
import trimesh
from OCP.BRepCheck import BRepCheck_Analyzer

from qualification.thumb_pad_tool import tool

NAMES = {'block': 'thumb_pad_block', 'lid': 'thumb_pad_lid', 'slide': 'thumb_pad_slide', 'shoe': 'thumb_pad_shoe'}
POSE = {
    'block': 'Sole side down, cavity up. No support, no brim needed',
    'lid': 'Flat back down, recess up. No support, no brim needed',
    'slide': 'Standing on its pull tab, nose up. No support, 4 mm brim',
    'shoe': 'Floor side down, button seats up. No support',
}
GAP = 10.


def sha(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def step(shape: cq.Shape, path: Path) -> cq.Shape:
    """Write a STEP, read it back and refuse any change."""
    cq.exporters.export(cq.Workplane(obj=shape), str(path))
    back = cq.importers.importStep(str(path)).val()
    solids = back.Solids()
    if (len(solids) != len(shape.Solids()) or not BRepCheck_Analyzer(back.wrapped).IsValid()
            or abs(back.Volume() - shape.Volume()) > 5e-4 * shape.Volume()):
        raise ValueError(f'{path.name} did not survive the round trip')
    return solids[0] if len(solids) == 1 else back


def stl(shape: cq.Shape, path: Path) -> trimesh.Trimesh:
    shape.copy().exportStl(str(path), .01, .08)
    mesh = trimesh.load(str(path), force='mesh')
    f = mesh.faces                    # Corners that round to one point leave a zero-area triangle
    mesh.update_faces((f[:, 0] != f[:, 1]) & (f[:, 1] != f[:, 2]) & (f[:, 2] != f[:, 0]))
    mesh.export(str(path))
    mesh = trimesh.load(str(path), force='mesh')
    if not mesh.is_watertight or not mesh.is_winding_consistent or mesh.volume <= 0:
        raise ValueError(f'{path.name} is not a closed mesh')
    if abs(mesh.bounds[0][2]) > 1e-4 or abs(mesh.volume / shape.Volume() - 1) > .003:
        raise ValueError(f'{path.name} left the bed or lost volume')
    return mesh


def build(out: Path) -> dict:
    for d in ('step', 'stl', 'reference'):
        (out / d).mkdir(parents=True, exist_ok=True)
    solids, parts, beds = tool.tool(), {}, []
    for key, shape in solids.items():
        name = NAMES[key]
        back = step(shape, out / 'step' / f'{name}.step')
        bed = tool.on_bed(key, back)
        mesh = stl(bed, out / 'stl' / f'{name}.stl')
        beds.append(bed)
        parts[name] = {
            'step': f'step/{name}.step', 'stl': f'stl/{name}.stl', 'quantity': 1,
            'print_pose': POSE[key], 'bed_size_mm': mesh.extents.round(3).tolist(),
            'solid_volume_mm3': round(shape.Volume(), 2), 'triangles': len(mesh.faces)}
    x, placed = 0., []
    for bed in beds:                               # One row with safe gaps
        b = bed.BoundingBox(.01)
        placed.append(bed.translate((x - b.xmin, 0, 0)))
        x += b.xlen + GAP
    plate = cq.Compound.makeCompound(placed)
    b = plate.BoundingBox(.01)
    plate = plate.translate((-(b.xmin + b.xmax) / 2, 0, 0))
    mesh = stl(plate, out / 'stl' / 'thumb_pad_plate.stl')
    if mesh.body_count != len(beds):
        raise ValueError('plate parts touch')
    step(tool.source()['pad'], out / 'reference' / 'thumb_ip_pad_nominal.step')
    step(cq.Compound.makeCompound([*solids.values(), tool.source()['pad']]),
         out / 'reference' / 'closed_mold_with_pad.step')
    record = {'parts': parts, 'plate': {'stl': 'stl/thumb_pad_plate.stl', 'gap_mm': GAP,
                                        'bed_size_mm': mesh.extents.round(3).tolist()}}
    (out / 'build.json').write_text(json.dumps(record, indent=1) + '\n')
    return record


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--out', type=Path, required=True)
    print(json.dumps(build(p.parse_args().out), indent=1))
