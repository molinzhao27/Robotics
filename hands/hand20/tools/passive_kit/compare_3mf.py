"""Compare the R120 L8 fit-hand kit against the actual meshes and transforms in each 3MF."""
from __future__ import annotations

import hashlib
import itertools
import json
from pathlib import Path
from xml.etree import ElementTree as ET
from zipfile import ZipFile

import manifold3d as mf
import numpy as np
import trimesh

from .plates import FULL, LINKS, PLATE4, TIPS, layout

CORE = '{http://schemas.microsoft.com/3dmanufacturing/core/2015/02}'
PROD = '{http://schemas.microsoft.com/3dmanufacturing/production/2015/06}'
P0 = 'trial11-nowaste-plate0-test_PETG_L0.20.3mf'
PALM = 'mock212-palm_PETG_L0.20.3mf'
P2 = 'trial11-nowaste-plate2-index-middle_PETG_L0.20.3mf'
P3 = 'trial11-nowaste-plate3-ring-little_PETG_L0.20.3mf'
WRIST = 'true-cuff80-wrist-pair_PETG_L0.16.3mf'
STAND = 'trial11-nowaste-plate5-stand-only_PETG_L0.20.3mf'
COUPONS = 'true-cuff80-coupons_PETG_L0.16.3mf'
PLATE_PARTS = {
    P0: ('gauge', 'index_3_middle'),
    TIPS: FULL,
    PALM: ('palm',),
    P2: ('index_1_knuckle', 'index_2_proximal', 'middle_1_knuckle', 'middle_2_proximal', 'middle_3_middle'),
    P3: tuple(f'{d}_{s}' for d in ('ring', 'little') for s in ('1_knuckle', '2_proximal', '3_middle')),
    PLATE4: LINKS,
    WRIST: ('true_cuff_wrist_proximal', 'true_cuff_wrist_distal'),
}
OPTIONAL = {STAND: ('stand',), COUPONS: ('true_cuff_coupon_base', 'true_cuff_coupon_plug')}
ACTIVE_PLATES = tuple(PLATE_PARTS)


def _matrix(element):
    values = element.get('transform')
    mat = np.eye(4)
    if values is not None:
        mat[:3, :] = np.array(values.split(), float).reshape(4, 3).T
    if not np.isfinite(mat).all() or not np.allclose(mat[:3, :3], np.eye(3), atol=1e-7, rtol=0):
        raise ValueError('3MF changes the print orientation, scale or handedness')
    return mat


def read_plate(path: Path) -> dict[str, trimesh.Trimesh]:
    """One named printable body per object, in millimetres in the bed frame."""
    with ZipFile(path) as z:
        names_on_disk = [name.lstrip('/') for name in z.namelist()]
        if len(names_on_disk) != len(set(names_on_disk)):
            raise ValueError('duplicate members in 3MF')
        if z.testzip() or any('gcode' in name.lower() for name in z.namelist()):
            raise ValueError(f'{path.name} contains a corrupt payload or machine code')
        models = {name.lstrip('/'): ET.fromstring(z.read(name)) for name in z.namelist() if name.endswith('.model')}
        if any(m.get('unit', 'millimeter') != 'millimeter' for m in models.values()):
            raise ValueError('3MF must use millimetres')
        root = models['3D/3dmodel.model']
        names = {}
        if 'Metadata/model_settings.config' in z.namelist():
            settings = ET.fromstring(z.read('Metadata/model_settings.config'))
            for obj in settings.iter('object'):
                for meta in obj.findall('metadata'):
                    if meta.get('key') == 'name':
                        names[obj.get('id')] = meta.get('value')

    def resolve(where, oid, transform, name=None, depth=0):
        if depth > 4:
            raise ValueError('unexpected nested 3MF assembly')
        obj, = [o for o in models[where].iter(CORE + 'object') if o.get('id') == oid]
        name = name or names.get(oid) or obj.get('name')
        mesh = obj.find(CORE + 'mesh')
        if mesh is not None:
            if not name:
                raise ValueError('an object has no part name')
            v = np.array([[float(p.get(c)) for c in 'xyz'] for p in mesh.iter(CORE + 'vertex')])
            f = [[int(p.get(c)) for c in ('v1', 'v2', 'v3')] for p in mesh.iter(CORE + 'triangle')]
            m = trimesh.Trimesh(v, f, process=False).apply_transform(transform)
            if not np.isfinite(m.vertices).all() or not m.is_volume or m.body_count != 1:
                raise ValueError(f'{name} is not one closed solid')
            return name.removesuffix('.stl'), m
        child, = obj.iter(CORE + 'component')
        sub = child.get(PROD + 'path', where).lstrip('/')
        return resolve(sub, child.get('objectid'), transform @ _matrix(child), name, depth + 1)

    out = {}
    for item in root.iter(CORE + 'item'):
        if item.get('printable', '1') not in ('1', 'true'):
            raise ValueError('nonprinting instance')
        name, m = resolve('3D/3dmodel.model', item.get('objectid'), _matrix(item))
        if name in out:
            raise ValueError(f'duplicate {name}')
        if abs(m.bounds[0, 2]) > .001 or m.bounds[0, :2].min() < 0 or m.bounds[1, :2].max() > 260:
            raise ValueError(f'{name} is off bed')
        out[name] = m
    return out


def centred(m):
    return m.copy().apply_translation(-np.r_[m.bounds.mean(0)[:2], m.bounds[0, 2]])


def _solid(m):
    s = mf.Manifold(mf.Mesh(np.asarray(m.vertices, np.float32), np.asarray(m.faces, np.uint32)))
    if s.status() != mf.Error.NoError:
        raise ValueError(str(s.status()))
    return s


def _label_box(name):
    """Print-frame bounds of the shallow lettering. No bores or moving fits are inside."""
    if name == 'palm':
        return [-21.5, -23.5, 20.07], [10.6, -8., 20.75]
    if name == 'true_cuff_wrist_proximal':
        return [-7., -14.55, 8.], [7., -14.07, 14.]
    if not name.endswith(('_1_knuckle', '_2_proximal', '_3_middle', '_1_base', '_3_proximal')):
        return None
    side = 1 if name.startswith(('ring_', 'little_')) else -1
    if name.endswith('_1_knuckle'):
        side *= -1
    x0, x1 = sorted((side * 10.67, side * 11.25))
    return [x0, -4.5, 2. if name == 'thumb_1_base' else 4.8], [x1, 4., 12.2]


def measure(name, expected, placed, *, allow_lettering=False):
    """Symmetric material difference after undoing XY placement only.

    A 3MF vertex can be rounded at 0.0001 mm. Record the entire difference and
    the portion outside the label. No part rotations, mirroring, ICP or scaling.
    """
    plate = placed.copy()
    plate.apply_translation(-np.r_[placed.bounds.mean(0)[:2], 0.])
    extent_error = float(np.max(abs(plate.bounds - expected.bounds)))
    a, b = _solid(expected), _solid(plate)
    difference = [a - b, b - a]
    both = sum(abs(d.volume()) for d in difference)
    box = _label_box(name) if allow_lettering else None
    if box is not None:
        zone = mf.Manifold.cube(tuple(np.subtract(box[1], box[0]))).translate(tuple(box[0]))
        difference = [d - zone for d in difference]
    residual = sum(abs(d.volume()) for d in difference)
    # One equivalent 0.0001 mm shell accounts for decimal 3MF quantization.
    budget = float(expected.area) * .0001
    label_allowance = (50. if name == 'palm' else 5.) if box else 0.
    match = (expected.is_volume and expected.body_count == 1 and extent_error <= .0002
             and residual <= budget and both <= budget + label_allowance)
    return dict(name=name, match_ok=bool(match), bbox_error_mm=round(extent_error, 7),
                stl_volume_mm3=round(float(expected.volume), 5), project_volume_mm3=round(float(plate.volume), 5),
                symmetric_difference_mm3=round(both, 6), label_box_mm=box,
                outside_label_mm3=round(residual, 6), quantization_budget_mm3=round(budget, 6),
                project_center_xy_mm=placed.bounds.mean(0)[:2].round(5).tolist(),
                z_min_mm=round(float(placed.bounds[0, 2]), 7))


def checked_plan(kit: Path) -> dict:
    """Recompute both approved layouts from the bed-oriented input STLs."""
    plan = json.loads((kit / 'reslice.json').read_text())
    if plan != layout(kit):
        raise ValueError('stale layout or changed replacement inputs')
    return {p['project']: {o['name']: o for o in p['objects']} for p in plan['plates']}


def placement_error(m, planned):
    actual = np.r_[m.bounds.mean(0)[:2], m.bounds[0, 2]]
    return float(np.linalg.norm(actual - planned['translate_mm']))


def compare_against_plates(out_dir: Path, parts: list[dict], plate_dir: Path) -> dict:
    """Verify an exact 7-plate bill, including the independent gauge and every link once."""
    by_name = {r['name']: r for r in parts}
    plan = checked_plan(out_dir)
    rows, errors, hashes, extra = [], [], {}, []
    count = 0
    if len(parts) != 24 or set(by_name) != set(itertools.chain.from_iterable(PLATE_PARTS.values())):
        errors.append('kit inventory is not 23 prints plus gauge')
    for filename, wanted in PLATE_PARTS.items():
        path = plate_dir / filename
        if not path.is_file():
            errors.append(f'missing {filename}')
            continue
        hashes[filename] = hashlib.sha256(path.read_bytes()).hexdigest()
        bodies = read_plate(path)
        count += len(bodies)
        if set(bodies) != set(wanted):
            extra.extend(f'{filename}/{name}' for name in sorted(set(bodies) - set(wanted)))
            errors.append(f'unexpected inventory in {filename}')
        for name in wanted:
            if name not in bodies or name not in by_name:
                continue
            rec = by_name[name]
            stl = out_dir / rec['stl']
            if hashlib.sha256(stl.read_bytes()).hexdigest() != rec['stl_sha256']:
                errors.append(f'{name} STL digest changed')
            row = measure(name, trimesh.load(stl), bodies[name], allow_lettering=filename not in (PLATE4, TIPS))
            if filename in plan:
                delta = placement_error(bodies[name], plan[filename][name])
                row['placement_error_mm'] = round(delta, 6)
                if delta >= .001:
                    errors.append(f'{name} placement changed')
            rows.append(dict(plate=filename, **row))
            if not row['match_ok']:
                errors.append(f'{name} shape or scale changed')
    summary = dict(plates_checked=len(hashes), expected_plates=len(ACTIVE_PLATES),
                   stl_count=len(parts), threemf_body_count=count,
                   count_match=count == len(rows) == len(parts) == 24, mismatches=errors,
                   extra_3mf_bodies=extra, all_matched_ok=not errors and count == len(rows) == 24)
    return dict(schema='hand20.passive_kit.compare_3mf.v2', summary=summary, projects=hashes, parts=rows)
