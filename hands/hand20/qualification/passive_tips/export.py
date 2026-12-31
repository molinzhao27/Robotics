"""Export validated STEP, STL, and support-free Kobra X one-plate 3MF for passive_tips.

`python export.py --out DIR` writes:
  - DIR/stl/passive_<digit>_tip.stl   (upright print orientation, z_bed=0)
  - DIR/step/passive_<digit>_tip.step (local Slim distal joint frame)
  - DIR/plate_passive_tips.3mf        (plain core 3MF, transforms, no settings/gcode)
  - DIR/manifest.json                 (SHA-256 hashes, volumes, transforms, readback)
"""
from __future__ import annotations

import argparse
import atexit
import contextlib
import hashlib
import json
import pickle
import sys
import tempfile
from pathlib import Path
from xml.etree import ElementTree as ET
from zipfile import ZIP_DEFLATED, ZipFile, ZipInfo

import cadquery as cq
import numpy as np
import trimesh

HERE = Path(__file__).resolve().parent
HAND20 = HERE.parents[1]
if str(HAND20) not in sys.path:
    sys.path.insert(0, str(HAND20))

from qualification.passive_tips import cad as C
from slim import profile as P

WORK = HERE / '.work'
TOL, ANG = 0.03, 0.22
BED = 260.0
# 18 mm part-to-part gap guarantees >= 6.0 mm clear between 6 mm outer brims.
PART_GAP = 18.0
DENSITY = 1.27  # g/cc PETG

_EPHEMERAL_WORK: tempfile.TemporaryDirectory[str] | None = None


def _cleanup_ephemeral_work() -> None:
    global _EPHEMERAL_WORK
    td, _EPHEMERAL_WORK = _EPHEMERAL_WORK, None
    if td is not None:
        td.cleanup()


def _is_writable_dir(path: Path) -> bool:
    try:
        path.mkdir(parents=True, exist_ok=True)
        with tempfile.TemporaryFile(dir=path):
            pass
        return True
    except OSError:
        return False


def _resolve_work_dir(work_dir: Path | str | None = None) -> Path:
    global _EPHEMERAL_WORK
    if work_dir is not None:
        p = Path(work_dir)
        p.mkdir(parents=True, exist_ok=True)
        return p
    if _is_writable_dir(WORK):
        return WORK
    if _EPHEMERAL_WORK is None or not Path(_EPHEMERAL_WORK.name).is_dir():
        _EPHEMERAL_WORK = tempfile.TemporaryDirectory(prefix='hand20_passive_tips_')
        atexit.register(_cleanup_ephemeral_work)
    return Path(_EPHEMERAL_WORK.name)


@contextlib.contextmanager
def _scoped_work_dir(caller_out: Path | None = None, work_dir: Path | str | None = None):
    if work_dir is not None:
        p = Path(work_dir)
        p.mkdir(parents=True, exist_ok=True)
        yield p
        return
    if _is_writable_dir(WORK):
        yield WORK
        return
    parent = None
    if caller_out is not None:
        caller_out.mkdir(parents=True, exist_ok=True)
        parent = caller_out
    with tempfile.TemporaryDirectory(prefix='.work_', dir=parent) as td:
        yield Path(td)


NS = 'http://schemas.microsoft.com/3dmanufacturing/core/2015/02'
TYPES = ('<?xml version="1.0" encoding="UTF-8"?><Types xmlns="http://schemas.openxmlformats.org/package/2006/content-types">'
         '<Default Extension="rels" ContentType="application/vnd.openxmlformats-package.relationships+xml"/>'
         '<Default Extension="model" ContentType="application/vnd.ms-package.3dmanufacturing-3dmodel+xml"/></Types>')
RELS = ('<?xml version="1.0" encoding="UTF-8"?><Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships">'
        '<Relationship Target="/3D/3dmodel.model" Id="rel0" Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel"/></Relationships>')


def mesh(shape: cq.Shape) -> trimesh.Trimesh:
    v, f = shape.tessellate(TOL, ANG)
    m = trimesh.Trimesh(np.array([p.toTuple() for p in v]), np.array(f), process=True)
    m.merge_vertices(digits_vertex=5)
    m.update_faces(m.nondegenerate_faces())
    m.remove_unreferenced_vertices()
    return m


def kit(work_dir: Path | str | None = None) -> dict[str, dict]:
    """Build or load cached tip records keyed by digit."""
    work = _resolve_work_dir(work_dir)
    cache = work / f'tips-{C.source_hash()[:16]}.pkl'
    if cache.exists():
        return pickle.loads(cache.read_bytes())
    out = {}
    for d, p in C.build_all().items():
        p.shape.exportBrep(str(work / f'{p.name}.brep'))
        m = mesh(p.shape)
        out[d] = dict(name=p.name, digit=d, link=p.link, down=p.down, mark=p.mark,
                      volume=float(p.shape.Volume()), valid=bool(p.shape.isValid()),
                      v=m.vertices.copy(), f=m.faces.copy())
    for old in work.glob('tips-*.pkl'):
        old.unlink()
    cache.write_bytes(pickle.dumps(out))
    return out


def shape(digit: str, work_dir: Path | str | None = None) -> cq.Shape:
    work = _resolve_work_dir(work_dir)
    k = kit(work_dir=work)[digit]
    return cq.Shape.importBrep(str(work / f"{k['name']}.brep"))


def as_mesh(r: dict, T=None) -> trimesh.Trimesh:
    m = trimesh.Trimesh(r['v'], r['f'], process=False)
    return m if T is None else m.apply_transform(T)


def print_mesh(r: dict) -> trimesh.Trimesh:
    m = as_mesh(r, r['down'])
    m.apply_translation(-np.r_[m.bounds.mean(0)[:2], m.bounds[0, 2]])
    return m


def grams(r: dict, walls=4, bead=0.42, infill=0.15) -> float:
    m = as_mesh(r)
    shell = min(m.volume, m.area * walls * bead * 0.85)
    return float((shell + (m.volume - shell) * infill) * DENSITY / 1000.0)


def agree(a: trimesh.Trimesh, b: trimesh.Trimesh, tol=2e-3) -> bool:
    return bool(a.is_watertight and b.is_watertight and abs(a.volume / b.volume - 1.0) < tol
                and np.allclose(np.ptp(a.bounds, 0), np.ptp(b.bounds, 0), atol=0.02))


def pack_row(k: dict[str, dict]) -> dict[str, tuple[float, float]]:
    """Single clean row centered on the 260x260 Kobra X bed with 18 mm spacing."""
    order = ('index', 'middle', 'ring', 'little', 'thumb')
    sizes = {d: np.ptp(print_mesh(k[d]).bounds, axis=0) for d in order}
    total_w = sum(sizes[d][0] for d in order) + PART_GAP * (len(order) - 1)
    x = (BED - total_w) / 2.0
    pos = {}
    for d in order:
        w = float(sizes[d][0])
        pos[d] = (round(x + w / 2.0, 3), round(BED / 2.0, 3))
        x += w + PART_GAP
    return pos


def write_3mf(path: Path, items: list[tuple[str, trimesh.Trimesh, tuple[float, float]]]):
    obj, build = [], []
    for i, (name, m, (x, y)) in enumerate(items, 1):
        v = ''.join(f'<vertex x="{a:.4f}" y="{b:.4f}" z="{c:.4f}"/>' for a, b, c in m.vertices)
        t = ''.join(f'<triangle v1="{a}" v2="{b}" v3="{c}"/>' for a, b, c in m.faces)
        obj.append(f'<object id="{i}" type="model" name="{name}"><mesh><vertices>{v}</vertices>'
                   f'<triangles>{t}</triangles></mesh></object>')
        build.append(f'<item objectid="{i}" transform="1 0 0 0 1 0 0 0 1 {x:.3f} {y:.3f} 0"/>')
    model = (f'<?xml version="1.0" encoding="UTF-8"?><model unit="millimeter" xml:lang="en-US" xmlns="{NS}">'
             f'<resources>{"".join(obj)}</resources><build>{"".join(build)}</build></model>')
    with ZipFile(path, 'w', ZIP_DEFLATED) as z:
        for n, d in (('[Content_Types].xml', TYPES), ('_rels/.rels', RELS), ('3D/3dmodel.model', model)):
            z.writestr(ZipInfo(n, (2026, 1, 1, 0, 0, 0)), d, ZIP_DEFLATED)


def read_3mf(path: Path) -> dict[str, trimesh.Trimesh]:
    with ZipFile(path) as z:
        if z.testzip() or {n for n in z.namelist() if 'gcode' in n.lower() or 'metadata' in n.lower()}:
            raise ValueError(f'{path.name}: damaged or not plain core 3MF')
        root = ET.fromstring(z.read('3D/3dmodel.model'))
    q, out = '{' + NS + '}', {}
    objects = {o.get('id'): o for o in root.iter(q + 'object')}
    for item in root.iter(q + 'item'):
        o = objects[item.get('objectid')]
        v = np.array([[float(p.get(c)) for c in 'xyz'] for p in o.iter(q + 'vertex')])
        f = np.array([[int(t.get(c)) for c in ('v1', 'v2', 'v3')] for t in o.iter(q + 'triangle')])
        T = np.array(item.get('transform').split(), float).reshape(4, 3)
        out[o.get('name')] = trimesh.Trimesh(v @ T[:3] + T[3], f, process=False)
    return out


def export_all(out_dir: Path, work_dir: Path | str | None = None) -> dict:
    with _scoped_work_dir(out_dir, work_dir) as work:
        k = kit(work_dir=work)
        (out_dir / 'stl').mkdir(parents=True, exist_ok=True)
        (out_dir / 'step').mkdir(parents=True, exist_ok=True)
        pos = pack_row(k)
        rows, plate_items, plate_meshes = [], [], {}

        for d in C.DIGITS:
            r = k[d]
            name = r['name']
            pm = print_mesh(r)
            stl_path = out_dir / 'stl' / f'{name}.stl'
            pm.export(stl_path)
            back_stl = trimesh.load(stl_path)

            step_path = out_dir / 'step' / f'{name}.step'
            s = shape(d, work_dir=work)
            cq.exporters.export(cq.Workplane(obj=s), str(step_path))
            back_step = cq.importers.importStep(str(step_path)).val()
            step_ok = bool(back_step.isValid() and len(back_step.Solids()) == 1
                           and abs(back_step.Volume() / r['volume'] - 1.0) < 1e-4)

            x_bed, y_bed = pos[d]
            plate_items.append((name, pm, (x_bed, y_bed)))
            plate_meshes[name] = pm
            rows.append(dict(
                name=name, digit=d, slim_link=r['link'], mark=r['mark'],
                volume_cc=round(r['volume'] / 1000.0, 3),
                estimate_g=round(grams(r), 2),
                print_size_mm=np.round(np.ptp(pm.bounds, 0), 2).tolist(),
                triangles=len(pm.faces),
                stl_sha256=hashlib.sha256(stl_path.read_bytes()).hexdigest(),
                step_sha256=hashlib.sha256(step_path.read_bytes()).hexdigest(),
                stl_ok=agree(back_stl, pm),
                step_ok=step_ok,
                solid_ok=bool(r['valid']),
                plate_xy_mm=[x_bed, y_bed],
                rotation_3x3=np.round(r['down'][:3, :3], 6).tolist(),
            ))

    plate_path = out_dir / 'plate_passive_tips.3mf'
    write_3mf(plate_path, plate_items)
    back_plate = read_3mf(plate_path)
    plate_ok = set(back_plate) == set(plate_meshes) and all(agree(back_plate[n], plate_meshes[n]) for n in plate_meshes)
    B_all = np.array([m.bounds for m in back_plate.values()])
    # Compute minimum XY bounding-box gap between adjacent parts on the plate.
    b_list = list(back_plate.values())
    min_part_gap = min(
        float(np.linalg.norm(np.maximum(0.0, np.maximum(a.bounds[0, :2] - b.bounds[1, :2], b.bounds[0, :2] - a.bounds[1, :2]))))
        for i, a in enumerate(b_list) for b in b_list[i + 1:]
    )

    profile_bytes = (HAND20 / 'slim' / 'architecture' / 'profile.json').read_bytes()
    opt_c_path = HAND20 / 'verification' / 'fingertips' / 'data' / 'option_c_reference.json'
    manifest = dict(
        schema='hand20.passive_tips.manifest.v1',
        profile_mode='option_c' if C._is_option_c() else 'historic_s0p2',
        source_sha256=C.source_hash(),
        profile_sha256=hashlib.sha256(profile_bytes).hexdigest(),
        skeleton_sha256=hashlib.sha256(json.dumps(P.CONFIG, sort_keys=True).encode()).hexdigest(),
        option_c_reference_sha256=hashlib.sha256(opt_c_path.read_bytes()).hexdigest() if (C._is_option_c() and opt_c_path.is_file()) else None,
        printer='Anycubic Kobra X (0.4 mm nozzle, PETG, 0.20 mm layers, 4 walls, 15% infill, no supports, 6 mm outer brim)',
        slicer_status='NOT SLICED (separate Linux slicer owner)',
        plate=dict(
            file='plate_passive_tips.3mf',
            sha256=hashlib.sha256(plate_path.read_bytes()).hexdigest(),
            parts=[r['name'] for r in rows],
            readback_ok=bool(plate_ok),
            on_bed=bool(abs(B_all[:, 0, 2]).max() < 1e-3),
            inside_bed=bool(B_all[:, 0, :2].min() > 10.0 and B_all[:, 1, :2].max() < BED - 10.0),
            min_part_gap_mm=round(min_part_gap, 2),
            min_brim6_gap_mm=round(min_part_gap - 12.0, 2),
            estimate_g=round(sum(r['estimate_g'] for r in rows), 1),
        ),
        parts=rows,
    )
    (out_dir / 'manifest.json').write_text(json.dumps(manifest, indent=1) + '\n')
    bad = [r['name'] for r in rows if not (r['stl_ok'] and r['step_ok'] and r['solid_ok'])]
    if not (plate_ok and manifest['plate']['on_bed'] and manifest['plate']['inside_bed']):
        bad.append('plate_passive_tips.3mf')
    print(f"{len(rows)} tips exported to {out_dir}, {'FAILED ' + ', '.join(bad) if bad else 'all clean'} "
          f"(est {manifest['plate']['estimate_g']} g, min brim6 gap {manifest['plate']['min_brim6_gap_mm']} mm)")
    if bad:
        raise SystemExit(1)
    return manifest


if __name__ == '__main__':
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--out', type=Path, required=True)
    export_all(ap.parse_args().out.resolve())
