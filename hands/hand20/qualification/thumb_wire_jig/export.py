"""Write STEP, print-ready STL, one plate STL and a manifest, then read them back.

python -m qualification.thumb_wire_jig.export --out DIR
"""
from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path

import cadquery as cq
import numpy as np
import trimesh

from qualification.thumb_wire_jig import jig
from slim.profile import CONFIG
from slim.wiring import simulate

HERE = Path(__file__).parent
# Middle of each print on the 260 x 260 bed.
BED = dict(plate=(95., 95.), fixed_post=(170., 80.), arm=(95., 160.), moving_post=(170., 125.),
           cap_1=(212., 80.), cap_2=(212., 105.), cutter=(170., 160.))
GRAMS = 1.27e-3


def mesh(shape):
    v, f = shape.tessellate(.02, .15)
    m = trimesh.Trimesh(np.array([p.toTuple() for p in v]), np.array(f))
    m.merge_vertices(digits_vertex=5)
    m.update_faces(m.nondegenerate_faces())
    m.remove_unreferenced_vertices()
    return m


def overhangs(m, layer=.2):
    """Downward faces off the bed and flatter than 45 degrees: total area and widest flat span."""
    low = m.triangles[:, :, 2].max(1) > layer / 2
    k = np.flatnonzero((m.face_normals[:, 2] < -np.cos(np.radians(44.))) & low)
    if not len(k):
        return dict(area_mm2=0., patches=[])
    part = m.submesh([k], append=True, repair=False)
    patches = []
    for p in part.split(only_watertight=False):
        lo, hi = p.bounds
        patches.append(dict(z=round(float(lo[2]), 2), size=[round(float(a), 1) for a in (hi - lo)[:2]], area=round(float(p.area), 1)))
    return dict(area_mm2=round(float(part.area), 1), patches=sorted(patches, key=lambda p: -p['area']))


def source_hash():
    h = hashlib.sha256()
    for f in ('jig.py', 'export.py'):
        h.update((HERE / f).read_bytes())
    return h.hexdigest()


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def export(out: Path):
    for d in ('stl', 'step'):
        (out / d).mkdir(parents=True, exist_ok=True)
    rows, meshes = {}, {}
    for name, s in jig.solids().items():
        step, stl = out / 'step' / f'{name}.step', out / 'stl' / f'{name}.stl'
        cq.exporters.export(cq.Workplane(s), str(step))
        back = cq.importers.importStep(str(step)).val()
        m = mesh(s)
        m.apply_translation(-np.r_[m.bounds.mean(0)[:2], m.bounds[0, 2]])
        m.export(stl)
        r = trimesh.load(stl)
        bed = r.triangles[:, :, 2].max(1) < 1e-4
        meshes[name] = m
        rows[name] = dict(
            count=jig.COUNT[name], size_mm=[round(float(v), 2) for v in m.extents],
            volume_cm3=round(s.Volume() / 1000, 2), solid_grams=round(s.Volume() * GRAMS, 1),
            step_ok=bool(back.isValid() and len(back.Solids()) == 1 and abs(back.Volume() / s.Volume() - 1) < 1e-6),
            stl_watertight=bool(r.is_watertight and r.is_winding_consistent and r.body_count == 1),
            stl_volume_error=float(f'{abs(r.volume / s.Volume() - 1):.0e}'),
            bed_contact_mm2=round(float(r.area_faces[bed].sum()), 1), overhangs=overhangs(r),
            stl_sha256=sha(stl), step_sha256=sha(step))
    placed = []
    for name, (x, y) in BED.items():
        m = meshes[name.split('_')[0] if name.startswith('cap') else name].copy()
        m.apply_translation((x, y, 0))
        placed.append(m)
    gap = min(float(np.linalg.norm(np.maximum(0, np.maximum(a.bounds[0] - b.bounds[1], b.bounds[0] - a.bounds[1])[:2])))
              for i, a in enumerate(placed) for b in placed[i + 1:])
    whole = trimesh.util.concatenate(placed)
    whole.export(out / 'stl' / 'plate_all_7.stl')
    asm = cq.Assembly()
    for name, s in {**jig.assembly(29), **jig.hardware(29)}.items():
        asm.add(s, name=name)
    asm.export(str(out / 'step' / 'assembly_29deg.step'))
    n = len(cq.importers.importStep(str(out / 'step' / 'assembly_29deg.step')).solids().vals())
    manifest = dict(
        schema='hand20.thumb_wire_jig.v1', status='CAD only. Not sliced, printed or tested.',
        source_sha256=source_hash(), wire_stamp=simulate.stamp(),
        skeleton_sha256=hashlib.sha256(json.dumps(CONFIG, sort_keys=True).encode()).hexdigest(),
        hardware={'M3x14 socket screw': 4, 'M3x18 socket screw': 3, 'M3 DIN 985 locknut': 6},
        free_length_mm=[round(float(v), 2) for v in jig.lengths()[0]],
        cut_length_mm=[round(float(v), 2) for v in jig.lengths()[1]],
        plate=dict(file='stl/plate_all_7.stl', sha256=sha(out / 'stl' / 'plate_all_7.stl'), smallest_gap_mm=round(gap, 1),
                   inside_bed=bool(whole.bounds[0, :2].min() > 8 and whole.bounds[1, :2].max() < 252)),
        assembly=dict(file='step/assembly_29deg.step', solids_read_back=n, sha256=sha(out / 'step' / 'assembly_29deg.step')),
        parts=rows)
    (out / 'manifest.json').write_text(json.dumps(manifest, indent=1) + '\n')
    return manifest


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--out', type=Path, required=True)
    m = export(p.parse_args().out)
    for name, r in m['parts'].items():
        print(name, {k: v for k, v in r.items() if 'sha' not in k})
    print(m['plate'], m['assembly'], m['cut_length_mm'])
