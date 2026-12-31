"""Write STL, STEP and unsliced 3MF plates, then read every file back.

`python export.py --out DIR` makes the whole release. Meshes are cached in
.work/ by source hash when the checkout is writable, or in a scoped private
temporary directory when running from a read-only checkout.
"""
from __future__ import annotations

import argparse
import atexit
import contextlib
import hashlib
import json
import os
import pickle
import tempfile
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
from xml.etree import ElementTree as ET
from zipfile import ZIP_DEFLATED, ZipFile, ZipInfo

import cadquery as cq
import numpy as np
import trimesh

import frames as K

WORK = K.HERE / '.work'
TOL, ANG = .03, .22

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
        _EPHEMERAL_WORK = tempfile.TemporaryDirectory(prefix='hand20_mockup_')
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


def source_hash():
    """Hash of everything that can change a shape. Poses and provenance cannot."""
    h = hashlib.sha256((K.HERE / 'cad.py').read_bytes() + (K.HERE / 'fit.json').read_bytes())
    shape_keys = ('lengths', 'spread_offset', 'cmc_offset', 'thumb_roll', 'tip_allowance', 'joints')
    payload = {k: K.DATA[k] for k in shape_keys}
    for opt in ('guard_xy', 'finger_dy', 'tip_profile_c'):
        if opt in K.DATA:
            payload[opt] = K.DATA[opt]
    h.update(json.dumps(payload, sort_keys=True).encode())
    return h.hexdigest()


def mesh(shape) -> trimesh.Trimesh:
    v, f = shape.tessellate(TOL, ANG)
    m = trimesh.Trimesh(np.array([p.toTuple() for p in v]), np.array(f), process=True)
    m.merge_vertices(digits_vertex=5)
    m.update_faces(m.nondegenerate_faces())
    m.remove_unreferenced_vertices()
    return m


def _make(name, work_dir: Path):
    import cad as C
    p = C.piece(name)
    p.shape.exportBrep(str(work_dir / f'{name}.brep'))
    m = mesh(p.shape)
    return name, dict(link=p.link, down=p.down, mark=p.mark, note=p.note, volume=p.shape.Volume(),
                      valid=p.shape.isValid(), v=m.vertices.copy(), f=m.faces.copy())


def _make_pair(args):
    name, work_dir = args
    return _make(name, work_dir)


def kit(jobs=int(os.environ.get('JOBS', 1)), work_dir: Path | str | None = None):
    """name -> piece record with link-local mesh. Solids are cached beside it."""
    work = _resolve_work_dir(work_dir)
    f = work / f'kit-{source_hash()[:16]}.pkl'
    if f.exists():
        return pickle.loads(f.read_bytes())
    import cad as C
    names = list(C.makers())
    if jobs > 1:
        with ProcessPoolExecutor(jobs) as pool:
            made = dict(pool.map(_make_pair, [(n, work) for n in names]))
    else:
        made = dict(_make(n, work) for n in names)
    out = {n: made[n] for n in names}
    for old in work.glob('kit-*.pkl'):
        old.unlink()
    f.write_bytes(pickle.dumps(out))
    return out


def shape(name, work_dir: Path | str | None = None) -> cq.Shape:
    work = _resolve_work_dir(work_dir)
    kit(work_dir=work)
    return cq.Shape.importBrep(str(work / f'{name}.brep'))


def as_mesh(r, T=None):
    m = trimesh.Trimesh(r['v'], r['f'], process=False)
    return m if T is None else m.apply_transform(T)


def print_mesh(r):
    m = as_mesh(r, r['down'])
    m.apply_translation(-np.r_[m.bounds.mean(0)[:2], m.bounds[0, 2]])
    return m


# ---- plates -----------------------------------------------------------------

BED, GAP = 260., 10.
PLATES = {
    'plate_0_test': ['gauge', 'index_3_middle', 'index_4_tip'],
    'plate_1_palm': ['palm', 'wrist'],
    'plate_2_index_middle': ['index_1_knuckle', 'index_2_proximal', 'middle_1_knuckle', 'middle_2_proximal',
                             'middle_3_middle', 'middle_4_tip'],
    'plate_3_ring_little': [f'{d}_{p}' for d in ('ring', 'little')
                            for p in ('1_knuckle', '2_proximal', '3_middle', '4_tip')],
    'plate_4_thumb': ['thumb_1_base', 'thumb_2_cross', 'thumb_3_proximal', 'thumb_4_tip'],
    'plate_5_optional': ['stand', *(f'{d}_4_short' for d in K.DIGITS)],
}


def pack(names, k):
    """Simple rows, tallest footprint first, centred on the bed."""
    size = {n: np.ptp(print_mesh(k[n]).bounds, axis=0) for n in names}
    x = y = row = 0.
    spot, width = {}, min(BED - 40, max(150., max(s[0] for s in size.values()) + 60))
    for n in sorted(names, key=lambda n: -size[n][1]):
        w, h = size[n][:2]
        if x and x + w > width:
            x, y, row = 0., y + row + GAP, 0.
        spot[n] = (x + w / 2, y + h / 2)
        x, row = x + w + GAP, max(row, h)
    lo = np.min([np.array(spot[n]) - size[n][:2] / 2 for n in names], axis=0)
    hi = np.max([np.array(spot[n]) + size[n][:2] / 2 for n in names], axis=0)
    if (hi - lo).max() > BED - 20:
        raise ValueError('plate does not fit')
    return {n: tuple(np.array(spot[n]) - (lo + hi) / 2 + BED / 2) for n in names}


NS = 'http://schemas.microsoft.com/3dmanufacturing/core/2015/02'
TYPES = ('<?xml version="1.0" encoding="UTF-8"?><Types xmlns="http://schemas.openxmlformats.org/package/2006/content-types">'
         '<Default Extension="rels" ContentType="application/vnd.openxmlformats-package.relationships+xml"/>'
         '<Default Extension="model" ContentType="application/vnd.ms-package.3dmanufacturing-3dmodel+xml"/></Types>')
RELS = ('<?xml version="1.0" encoding="UTF-8"?><Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships">'
        '<Relationship Target="/3D/3dmodel.model" Id="rel0" Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel"/></Relationships>')


def write_3mf(path, items):
    """Core 3MF only: named meshes and positions. No settings, plate name or G-code."""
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


def read_3mf(path):
    with ZipFile(path) as z:
        if z.testzip() or {n for n in z.namelist() if 'gcode' in n.lower() or 'metadata' in n.lower()}:
            raise ValueError(f'{path.name}: damaged or not plain')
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


# ---- release ----------------------------------------------------------------

DENSITY = 1.27          # g/cc PETG


def grams(r, walls=4, bead=.42, infill=.15):
    """Rough print mass from surface and volume. Not a slicer figure."""
    m = as_mesh(r)
    shell = min(m.volume, m.area * walls * bead * .85)
    return (shell + (m.volume - shell) * infill) * DENSITY / 1000


def agree(a, b, tol=2e-3):
    return a.is_watertight and b.is_watertight and abs(a.volume / b.volume - 1) < tol \
        and np.allclose(np.ptp(a.bounds, 0), np.ptp(b.bounds, 0), atol=.02)


def release(out: Path, steps=True, work_dir: Path | str | None = None):
    with _scoped_work_dir(out, work_dir) as work:
        k = kit(work_dir=work)
        for d in ('stl', 'step', 'plates'):
            (out / d).mkdir(parents=True, exist_ok=True)
        rows = []
        for n, r in k.items():
            m = print_mesh(r)
            f = out / 'stl' / f'{n}.stl'
            m.export(f)
            back = trimesh.load(f)
            row = dict(name=n, mark=r['mark'], slim_link=r['link'], optional=bool(r['note']),
                       volume_cc=round(r['volume'] / 1000, 2), estimate_g=round(grams(r), 1),
                       print_size_mm=np.round(np.ptp(m.bounds, 0), 1).tolist(), triangles=len(m.faces),
                       stl_sha256=hashlib.sha256(f.read_bytes()).hexdigest(),
                       stl_ok=bool(agree(back, m)), solid_ok=bool(r['valid']))
            if steps:
                g = out / 'step' / f'{n}.step'
                s = shape(n, work_dir=work)
                cq.exporters.export(cq.Workplane(obj=s), str(g))
                again = cq.importers.importStep(str(g)).val()
                row['step_ok'] = bool(again.isValid() and len(again.Solids()) == 1
                                      and abs(again.Volume() / r['volume'] - 1) < 1e-4)
            rows.append(row)
        plates = {}
        for p, names in PLATES.items():
            at = pack(names, k)
            meshes = {n: print_mesh(k[n]) for n in names}
            f = out / 'plates' / f'{p}.3mf'
            write_3mf(f, [(n, meshes[n], at[n]) for n in names])
            back = read_3mf(f)
            ok = set(back) == set(names) and all(agree(back[n], meshes[n]) for n in names)
            B = np.array([m.bounds for m in back.values()])
            plates[p] = dict(parts=names, readback_ok=bool(ok), on_bed=bool(abs(B[:, 0, 2]).max() < 1e-3),
                             inside_bed=bool(B[:, 0, :2].min() > 5 and B[:, 1, :2].max() < BED - 5),
                             estimate_g=round(sum(grams(k[n]) for n in names), 0))
        if steps:
            plates_ok = assembly(out / 'step' / 'assembled.step', work_dir=work)
        else:
            plates_ok = None
    report = dict(schema='hand20.mockup.manifest.v1', source_sha256=source_hash(), slim=K.DATA['source'],
                  assembled_step=plates_ok, parts=rows, plates=plates)
    (out / 'manifest.json').write_text(json.dumps(report, indent=1) + '\n')
    bad = [r['name'] for r in rows if not (r['stl_ok'] and r['solid_ok'] and r.get('step_ok', True))]
    bad += [p for p, r in plates.items() if not (r['readback_ok'] and r['on_bed'] and r['inside_bed'])]
    print(f"{len(rows)} parts, {len(plates)} plates, {'FAILED ' + ', '.join(bad) if bad else 'all files read back clean'}")
    return not bad


def assembly(path, work_dir: Path | str | None = None):
    """Neutral hand with its screws, one STEP with named and coloured parts."""
    import cad as C
    work = _resolve_work_dir(work_dir)
    a, F = cq.Assembly(name='hand20_fit_mockup'), K.frames('neutral')
    solids = 0
    for n, r in kit(work_dir=work).items():
        if n.endswith('short') or n == 'gauge':
            continue
        a.add(C.place(shape(n, work_dir=work), F[r['link']]), name=n, color=cq.Color(*(.95, .64, .29) if n[-1] != 'm' else (.9, .9, .86)))
        solids += 1
    for s in C.screws():
        bolt, nut = C.screw_solids(s)
        a.add(C.place(bolt, F[s.link]), name=s.name, color=cq.Color(.35, .37, .4))
        a.add(C.place(nut, F[s.link]), name=s.name.replace('screw', 'nut'), color=cq.Color(.6, .62, .65))
        solids += 2
    a.export(str(path))
    back = cq.importers.importStep(str(path))
    return dict(solids=solids, read_back=back.solids().size())


if __name__ == '__main__':
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--out', type=Path)
    ap.add_argument('--no-step', action='store_true')
    a = ap.parse_args()
    if a.out:
        raise SystemExit(0 if release(a.out, not a.no_step) else 1)
    for n, r in kit().items():
        m = as_mesh(r)
        print(f"{n:20s} {r['volume']/1000:6.2f} cc  faces {len(r['f']):6d} watertight {m.is_watertight} vol err {m.volume/r['volume']-1:+.4f}")
