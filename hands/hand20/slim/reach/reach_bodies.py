"""Collision bodies for the Slim reach checks, meshed once per named revision.

    python slim/reach/reach_bodies.py --root . --revision links --cache DIR

`ref`      published s0.2 reference solids (slim.architecture.reference)
`links`    bare rigid builders from slim.fingers, slim.thumb, slim.drives,
           slim.palm and rigid palm electronics (no moving looms or Plate
           covers; exposes the 2 mm nominal finger skin surrogate).
`covered`     `links` plus the real Plate distal outer tip contact cups, dorsal
              thumb cap, thumb MCP cover and all five nails from
              slim.mechanical_digits (replaces the 2 mm finger skin surrogate with
              actual outer pad contact, independent of internal cup wall clearance).
`full_plate`  `links` plus ALL Plate covers from slim.mechanical.build()
              (finger spread bridges, MCP/PIP phalanx backs & clamps incl.
              plate_ring_pip_clamp, distal cups & nails, thumb MCP/IP covers,
              and palm panels) and its four longer guard screws. Only the soft
              finger cups and cast thumb_ip_pad are 'soft'; all other covers
              (incl. TPU plate_thumb_ip_shell) stay 'hard'.

Every body keeps its part name, moving link and class:
  hard  solid that must never be touched
  tail  reserved wire space behind a motor, no actual wire modelled
  soft  actual elastomer part (only the thumb pad exists)
  plan  planned palm boxes from contract s0.2, not a designed part
"""
from __future__ import annotations

import os
for _v in ('OMP_NUM_THREADS', 'OPENBLAS_NUM_THREADS', 'MKL_NUM_THREADS', 'VECLIB_MAXIMUM_THREADS',
           'NUMEXPR_NUM_THREADS', 'TBB_NUM_THREADS', 'VTK_SMP_MAX_THREADS'):
    os.environ[_v] = '1'
import argparse
from hashlib import sha256
from importlib import import_module
from importlib.util import find_spec
import json
from pathlib import Path
import re
import sys

import numpy as np

# Absolute chord in mm. cadquery's tessellate() treats its tolerance as relative
# to edge length, so OpenCASCADE is called directly, on one thread.
LINEAR, ANGULAR = .02, .35
SAMPLES = 120                       # triangles per distinct shape measured against the exact solid
HERE = Path(__file__).resolve().parent
# Contract s0.2 "Palm limits". Boxes are world XYZ and proximal-drive XYZ.
MID_PALM = (-20., 42.), (2., 50.), (-10.5, 14.)
WRIST = (-30., 30.), (-20., 4.), (-13.5, 13.5)


def use_root(root):
    root = Path(root).resolve()
    if not (root / 'slim' / 'profile.py').is_file():
        raise SystemExit(f'{root} does not hold slim/profile.py, pass --root HAND20')
    if str(root) not in sys.path:
        sys.path.insert(0, str(root))
    return root


def source_hashes(root):
    files = sorted([*root.glob('slim/*.py'), root / 'slim/architecture/stack.py', root / 'slim/architecture/reference.py',
                    root / 'slim/architecture/profile.json', *root.glob('handcad/*.py')])
    return {str(f.relative_to(root)): sha256(f.read_bytes()).hexdigest() for f in files}


def one_thread():
    from OCP.BOPAlgo import BOPAlgo_Options
    from OCP.OSD import OSD_ThreadPool
    OSD_ThreadPool.DefaultPool_s(1).SetNbDefaultThreadsToLaunch(1)
    BOPAlgo_Options.SetParallelMode_s(False)


def mesh(shape):
    """Vertices, faces and the largest sampled distance from a triangle to the solid's surface."""
    import cadquery as cq
    from OCP.BRep import BRep_Builder
    from OCP.BRepBuilderAPI import BRepBuilderAPI_Copy
    from OCP.BRepExtrema import BRepExtrema_DistShapeShape
    from OCP.BRepMesh import BRepMesh_IncrementalMesh
    from OCP.TopoDS import TopoDS_Compound
    clean = cq.Shape.cast(BRepBuilderAPI_Copy(shape.wrapped, True, False).Shape())
    BRepMesh_IncrementalMesh(clean.wrapped, LINEAR, False, ANGULAR, False)
    v, f = clean.tessellate(1e9, 1e9)               # reads the existing mesh
    v, f = np.array([p.toTuple() for p in v]), np.array(f, np.int32)
    # Shells, not solids, so a point inside still measures to the surface.
    shell, make = TopoDS_Compound(), BRep_Builder()
    make.MakeCompound(shell)
    for x in shape.Shells():
        make.Add(shell, x.wrapped)
    # Long triangles over curved faces deviate most, so look at the largest ones.
    a, b, c = v[f[:, 0]], v[f[:, 1]], v[f[:, 2]]
    order = np.argsort(-np.linalg.norm(np.cross(b - a, c - a), axis=1), kind='stable')
    pick = np.r_[order[:SAMPLES // 2], order[SAMPLES // 2::max(1, len(order) // (SAMPLES // 2))]]
    error = 0.
    for p in ((a + b + c) / 3)[pick]:
        e = BRepExtrema_DistShapeShape(cq.Vertex.makeVertex(*p).wrapped, shell)
        error = max(error, e.Value())
    return v, f, float(error)


def station(name, joints):
    """Key and joint of a part that is the same solid at every drive, else None."""
    for j in joints:
        if j in name and re.search(r'^drive_|_(rotor|ear)_screw|_tail$|_(stator|rotor)$|^standin_', name):
            return name.replace(j, '@'), j


def _plan(P):
    """Boxes only where no real palm solid exists."""
    import cadquery as cq
    from handcad.core import place

    def box(x, y, z):
        return cq.Solid.makeBox(x[1]-x[0], y[1]-y[0], z[1]-z[0], (x[0], y[0], z[0]))
    yield 'plan_mid_palm', 'palm', 'plan', box(*MID_PALM)
    yield 'plan_wrist', 'palm', 'plan', box(*WRIST)
    lo, hi = P.drive_stack()
    for f in P.FINGERS:
        yield (f'plan_{f}_base', 'palm', 'plan',
               place(box((lo - 1.6, hi), (-8.9, 8.9), (-8.9, 8.9)), P.drive_frame(f'{f}_spread')))


def shapes(revision):
    """Yield (name, link, class, neutral world shape), then the missing list."""
    from handcad.core import place
    from slim import profile as P
    from slim.architecture import stack as S
    missing = []
    out = []
    if revision == 'ref':
        from slim.architecture.reference import assembly
        for name, (link, s) in assembly().items():
            out.append((name, link, 'tail' if name.endswith('_tail') else 'hard', s))
        missing = ['slim.palm (planned boxes)', 'slim.electronics', 'finger and thumb skins']
        return [*out, *_plan(P)], missing
    for module in ('fingers', 'thumb', 'drives', 'palm', 'electronics'):
        if find_spec(f'slim.{module}') is None:
            missing.append(f'slim.{module}')
            continue
        for p in import_module(f'slim.{module}').build():
            if module == 'electronics' and p.meta.get('role') in {'loom', 'wire', 'wire bundle', 'lead', 'flex tail', 'rear tap'}:
                continue                     # moving wires and rear taps are handled separately
            soft = p.process in ('cast', 'textile') or p.meta.get('deformable')
            out.append((p.name, p.link, 'soft' if soft else 'hard', p.shape))
    if revision == 'covered':
        if find_spec('slim.mechanical_digits') is None:
            missing.append('slim.mechanical_digits (Plate outer tip contact unavailable)')
        else:
            md = import_module('slim.mechanical_digits')
            for f in P.FINGERS:
                for p in md.tip_parts(f'{f}_dip'):
                    is_tpu = 'tpu' in str(getattr(p, 'material', '')).lower()
                    cls = 'soft' if (p.name.endswith('_cup') and (is_tpu or p.process in ('cast', 'textile') or p.meta.get('deformable'))) else 'hard'
                    out.append((p.name, p.link, cls, p.shape))
            for p in (*md._thumb_ip_parts(), *md._thumb_mcp_parts()):
                # Dorsal thumb cap (plate_thumb_ip_shell, whether PETG or TPU), thumb nail,
                # and thumb MCP cover stay 'hard' clearance bodies, distinct from cast thumb_ip_pad.
                out.append((p.name, p.link, 'hard', p.shape))
            missing.append('finger phalanx, spread, and palm Plate shells (handled separately; distal tip cups, dorsal thumb cap, thumb MCP cover, and all 5 nails included)')
    elif revision == 'full_plate':
        if find_spec('slim.mechanical') is None:
            missing.append('slim.mechanical (full Plate covers unavailable)')
        else:
            mech = import_module('slim.mechanical')
            # The cover brings its own four longer guard screws, under the same names (slim.assembly.FASTENERS).
            longer = import_module('slim.mechanical_palm').replacements()
            if set(longer) - {n for n, *_ in out}:
                raise ValueError('a cover fastener replaces a part that is not there')
            out = [(n, longer[n].link, c, longer[n].shape) if n in longer else (n, k, c, s) for n, k, c, s in out]
            for p in mech.build():
                is_tpu = 'tpu' in str(getattr(p, 'material', '')).lower()
                is_finger_cup = p.name.endswith('_dip_cup') and (is_tpu or p.process in ('cast', 'textile') or p.meta.get('deformable'))
                out.append((p.name, p.link, 'soft' if is_finger_cup else 'hard', p.shape))
    if 'slim.electronics' not in missing:
        missing.append('moving looms and rear taps (handled separately; motor rear tail keepouts retained)')
    names = {n for n, *_ in out}
    for j in P.joints():
        M = P.drive_frame(j.name)
        out.append((f'{j.name}_tail', j.parent, 'tail', place(S.tail_keepout(), M)))
        if j.parent == 'palm' and 'slim.palm' in missing:
            out.append((f'standin_{j.name}_seat', 'palm', 'hard', place(S.seat(), M)))
            out += [(f'standin_{j.name}_ear_screw_{i}', 'palm', 'hard', place(s, M))
                    for i, s in enumerate(S.ear_screws(), 1)]
    if 'slim.palm' in missing:
        missing += [f'palm_{d}_seat and ear screws (reference seat used)' for d in P.DIGITS]
        out += _plan(P)
    if not any(n.endswith(('_dip_pad', '_dip_cup')) for n in names):
        missing.append('finger pads and all skins (bare links revision; 2 mm nominal tip allowance used)')
    return out, missing


def build(root, revision, cache):
    root = use_root(root)
    cache = Path(cache) / revision
    record = cache / 'bodies.json'
    hashes = source_hashes(root)
    key = sha256(json.dumps([hashes, LINEAR, ANGULAR, Path(__file__).read_text()], sort_keys=True).encode()).hexdigest()
    if record.is_file() and json.loads(record.read_text())['key'] == key:
        return cache
    from slim import profile as P
    cache.mkdir(parents=True, exist_ok=True)
    rows, missing = shapes(revision)
    one_thread()
    arrays, meta, known = {}, [], {}
    for i, (name, link, cls, s) in enumerate(rows):
        if not s.isValid() or not s.Solids():
            raise ValueError(f'{name}: invalid solid')
        s.exportBin(str(cache / f'{i}.bin'))
        same = station(name, P.JOINTS)
        if same and same[0] in known:
            first, v, f, error, centre, volume = known[same[0]]
            T = P.drive_frame(same[1]) @ np.linalg.inv(P.drive_frame(first))
            move = lambda x: x @ T[:3, :3].T + T[:3, 3]
            if (np.linalg.norm(move(centre) - s.Center().toTuple()) < 1e-4
                    and abs(s.Volume() - volume) < 1e-3 * volume):
                v = move(v)
            else:
                v, f, error = mesh(s)               # not really the same part, mesh it
        else:
            v, f, error = mesh(s)
            if same:
                known[same[0]] = same[1], v, f, error, np.array(s.Center().toTuple()), s.Volume()
        arrays[f'v{i}'], arrays[f'f{i}'] = v, f
        meta.append(dict(name=name, link=link, cls=cls, deviation_mm=round(error, 5)))
    np.savez(cache / 'mesh.npz', **arrays)
    record.write_text(json.dumps(dict(
        key=key, revision=revision, contract=P.CONFIG['schema'], chord_mm=LINEAR,
        largest_deviation_mm=max(b['deviation_mm'] for b in meta), angular_rad=ANGULAR,
        bodies=meta, missing=missing, triangles=int(sum(len(v) for k, v in arrays.items() if k[0] == 'f')),
        source_sha256=hashes), indent=1))
    return cache


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--root', default=HERE.parents[1])
    p.add_argument('--revision', choices=('ref', 'links', 'covered', 'full_plate'), required=True)
    p.add_argument('--cache', required=True)
    a = p.parse_args()
    out = build(a.root, a.revision, a.cache)
    d = json.loads((out / 'bodies.json').read_text())
    print(a.revision, len(d['bodies']), 'bodies', d['triangles'], 'triangles, deviation', d['largest_deviation_mm'], d['key'][:12], 'missing', d['missing'])
