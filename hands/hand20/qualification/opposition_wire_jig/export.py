"""Write STEP, print-ready STL, one plate STL and a manifest, then read them back.

python -m qualification.opposition_wire_jig.export --out DIR
python -m qualification.opposition_wire_jig.export --out DIR --variant FILE     # new pin or cut data

FILE is JSON with any of route (eight numbers), trim_mm (off every wire), pin_hole_mm and note.
Its kit is always marked as not approved.
"""
from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path

import cadquery as cq
import numpy as np
import trimesh

from qualification.opposition_wire_jig import jig
from qualification.thumb_wire_jig import jig as shared
from qualification.thumb_wire_jig.export import GRAMS, mesh, overhangs, sha
from slim.profile import CONFIG
from slim.wiring import routes

HERE = Path(__file__).parent
# Middle of each print on the bed, 250 x 250 usable.
BED = dict(plate=(60., 64.), arm=(52., 148.), cutter=(48., 190.), fixed_post=(145., 36.), brace=(150., 80.),
           moving_post=(142., 112.), cap_1=(195., 36.), cap_2=(195., 60.))
RECIPE = dict(printer='Kobra X, 0.4 nozzle', material='PETG', layer_mm=.2, walls=4, infill='25 % gyroid', support=False, brim=False)
HOLD = 'legacy_hold'                              # folder for the old route, never on the plate


def source_hash():
    h = hashlib.sha256()
    for f in (HERE / 'jig.py', HERE / 'export.py', Path(shared.__file__)):
        h.update(f.read_bytes())
    return h.hexdigest()


def inputs():
    """What the jig takes from slim. Adopting the candidate in slim.wiring.routes does not change it."""
    return dict(wire_plane_x=round(routes.WIRE_X, 4), tap_face_x=round(jig.TOP, 4), limit_mm=round(jig.LIMIT, 4),
                wire_od=routes.OD, pitch=routes.PITCH, brace_edge=[list(p) for p in routes.BRACE_EDGE],
                brace_z=list(routes.BRACE_Z), second_motor=np.round(jig.second(), 4).tolist())


def write(out: Path, solids):
    """STEP and STL of each solid, read back. Returns what goes in the manifest, and the meshes."""
    for d in ('stl', 'step'):
        (out / d).mkdir(parents=True, exist_ok=True)
    rows, meshes = {}, {}
    for name, s in solids.items():
        step, stl = out / 'step' / f'{name}.step', out / 'stl' / f'{name}.stl'
        cq.exporters.export(cq.Workplane(s), str(step))
        back = cq.importers.importStep(str(step)).val()
        m = mesh(jig.as_printed(name, s))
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
    return rows, meshes


def export(out: Path, dress='candidate', note=None):
    rows, meshes = write(out, jig.solids(dress))
    trial = dress != 'candidate'
    old, _ = ({}, None) if trial else write(out / HOLD, {n: jig.solids('legacy')[n] for n in jig.ROUTED})
    (out / ('NOT_APPROVED.txt' if trial else f'{HOLD}/HOLD.txt')).write_text(
        'NOT APPROVED. Kit for other pin or cut data, for comparison on the bench only.\n' if trial else
        'ON HOLD. Parts for the old wire route, kept as a reference only. Do not print.\n')
    placed = []
    for name, (x, y) in BED.items():
        m = meshes['cap' if name.startswith('cap') else name].copy()
        m.apply_translation((x, y, 0))
        placed.append(m)
    gap = min(float(np.linalg.norm(np.maximum(0, np.maximum(a.bounds[0] - b.bounds[1], b.bounds[0] - a.bounds[1])[:2])))
              for i, a in enumerate(placed) for b in placed[i + 1:])
    whole = trimesh.util.concatenate(placed)
    whole.export(out / 'stl' / 'plate_all_8.stl')
    asm = cq.Assembly()
    parts = {**jig.assembly(85, dress), **jig.hardware(85, dress)}
    for name, s in parts.items():
        asm.add(s, name=name)
    path = out / 'step' / 'assembly_85deg.step'
    asm.export(str(path))
    look = out / 'stl' / 'review_assembly_85deg.stl'
    trimesh.util.concatenate([mesh(s) for s in parts.values()]).export(look)
    n = len(cq.importers.importStep(str(path)).solids().vals())
    manifest = dict(
        schema='hand20.opposition_wire_jig.v3', kit=dress, approved=False,
        status=('Variant, not approved. ' if trial else '') + 'CAD only. Not sliced, printed or tested. Safety and wiring holds stay.',
        note=note, recipe=RECIPE, printed_upside_down=list(jig.UPSIDE_DOWN), pin_hole_mm=jig.PIN_HOLE,
        release='p58', profile_sha256=sha(HERE.parents[1] / 'slim' / 'architecture' / 'profile.json'),
        source_sha256=source_hash(), brace_and_taps=inputs(),
        skeleton_sha256=hashlib.sha256(json.dumps(CONFIG, sort_keys=True).encode()).hexdigest(),
        hardware={'M3x14 socket screw': 6, 'M3x18 socket screw': 3, 'M3 DIN 985 locknut': 8},
        routes={d: dict(layout=list(vars(jig.route(d)).values()), on_hold=d != 'candidate', trim_mm=jig.TRIM[d],
                        step_gauges_mm=[round(v, 2) for v in jig.STEPS[d]], free_length_mm=[round(float(v), 2) for v in jig.lengths(d)[0]],
                        cut_length_mm=[round(float(v), 2) for v in jig.lengths(d)[1]]) for d in jig.ROUTES},
        plate=dict(file='stl/plate_all_8.stl', sha256=sha(out / 'stl' / 'plate_all_8.stl'), smallest_gap_mm=round(gap, 1),
                   inside_bed=bool(whole.bounds[0, :2].min() > 8 and whole.bounds[1, :2].max() < 242)),
        assembly=dict(file='step/assembly_85deg.step', solids=len(parts), solids_read_back=n, sha256=sha(path),
                      review_stl='stl/review_assembly_85deg.stl'),
        parts=rows, legacy_parts=old)
    (out / 'manifest.json').write_text(json.dumps(manifest, indent=1) + '\n')
    return manifest


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--out', type=Path, required=True)
    p.add_argument('--variant', type=Path)
    a = p.parse_args()
    if a.variant:
        new = json.loads(a.variant.read_text())
        if extra := set(new) - {'route', 'trim_mm', 'pin_hole_mm', 'note'}:
            raise SystemExit(f'Unknown entries in {a.variant}: {sorted(extra)}')
        m = export(a.out, jig.variant(new.get('route'), new.get('trim_mm', 0.), new.get('pin_hole_mm')), new.get('note'))
    else:
        m = export(a.out)
    for name, r in [*m['parts'].items(), *(('legacy ' + n, r) for n, r in m['legacy_parts'].items())]:
        o = r['overhangs']
        print(name, {k: v for k, v in r.items() if 'sha' not in k and k != 'overhangs'}, 'overhang', o['area_mm2'],
              [q for q in o['patches'] if q['area'] > 5])
    print(m['plate'], m['assembly'], m['routes'])
