"""Independent material-surface observations on the cached production Plate solids.

Measure the actual CAD feature (face, edge or vertex) at each closest point,
including incident face normals. Project both complete shapes onto the exact
normal to test separation independently of the distance query. No pressure or
contact patch is inferred from the normal cone.
"""
import argparse
from hashlib import sha256
import json
from pathlib import Path
from tempfile import TemporaryDirectory

import reach_bodies as B
import numpy as np
from scipy.optimize import nnls

HERE = Path(__file__).resolve().parent


def check(yes, reason):
    if not yes:
        raise ValueError(reason)


def sha(path):
    return sha256(path.read_bytes()).hexdigest()


def interval(solid, n):
    """Optimal axis-aligned bounds after turning the witness axis onto X."""
    from OCP.Bnd import Bnd_Box
    from OCP.BRepBndLib import BRepBndLib
    from handcad.core import place
    y = np.cross(n, np.eye(3)[np.argmin(np.abs(n))])
    y /= np.linalg.norm(y)
    R = np.eye(4)
    R[:3,:3] = [n, y, np.cross(n,y)]
    box = Bnd_Box()
    BRepBndLib.AddOptimal_s(place(solid,R).wrapped,box,False,True)
    low, _, _, high, _, _ = box.Get()
    return [float(low),float(high)]


def feature(solid, support, point, outward):
    import cadquery as cq
    ref = cq.Shape.cast(support)
    kind = ref.ShapeType()
    faces = [ref] if kind == 'Face' else ref.ancestors(solid,'Face').Faces()
    check(bool(faces), 'unattached contact witness')
    normals = np.array([f.normalAt(tuple(point)).toTuple() for f in faces])
    normals /= np.linalg.norm(normals,axis=1)[:,None]
    check(np.isfinite(normals).all(), 'nonfinite surface normals')
    angles = np.degrees(np.arccos(np.clip(normals @ outward,-1.,1.)))
    separation = np.degrees(np.arccos(np.clip(np.min(normals @ normals.T),-1.,1.)))
    weights, residual = nnls(normals.T,outward)
    return dict(feature=kind, incident_surface_types=[f.geomType() for f in faces],
                outward_face_normals=normals.tolist(), angle_to_outward_witness_deg=angles.tolist(),
                largest_normal_change_deg=float(separation), cone_weights=weights.tolist(),
                normal_cone_residual=float(residual))


def measure(pair, shapes, hit):
    from OCP.BRepExtrema import BRepExtrema_DistShapeShape
    a,b = shapes
    calc = BRepExtrema_DistShapeShape()
    calc.SetMultiThread(False)
    calc.LoadS1(a.wrapped)
    calc.LoadS2(b.wrapped)
    calc.Perform()
    check(calc.IsDone() and calc.NbSolution() > 0 and not calc.InnerSolution(), 'unresolved or contained solids')
    points = np.array([calc.PointOnShape1(1).Coord(),calc.PointOnShape2(1).Coord()])
    gap = float(calc.Value())
    n = np.subtract(points[1],points[0])/gap
    check(0. < gap <= .25 and abs(np.linalg.norm(n)-1.) < 1.e-6
          and abs(gap-hit['exact_gap_mm']) < 1.e-6
          and np.allclose(points,hit['world_witness_mm'],rtol=0,atol=1.e-5), 'changed CAD witness')
    n /= np.linalg.norm(n)
    ia,ib = interval(a,n),interval(b,n)
    lower = ib[0]-ia[1]
    overlap = sum(float(s.Volume(1.e-6)) for s in a.intersect(b).Solids())
    check(0. < lower <= gap+1.e-5 and abs(overlap) < 1.e-8, 'nonseparated casting surfaces')
    return dict(pair=pair, gap_mm=gap, first_interval_mm=ia, second_interval_mm=ib,
                support_plane_gap_mm=lower, common_volume_mm3=overlap, extrema_count=calc.NbSolution(),
                finger=feature(a,calc.SupportOnShape1(1),points[0],n),
                thumb=feature(b,calc.SupportOnShape2(1),points[1],-n))


def retained_electronics(root, cache, record, plate, expected):
    """Re-export the twelve fixed electronic bodies from the actual native CAD cache."""
    import cadquery as cq
    from handcad.core import place
    from handcad.export_mesh import write_stl
    from reach_cache import KEPT
    from slim import profile as P
    manifest = plate/'manifest.json'
    check(sha(manifest) == expected, 'wrong Plate manifest')
    doc = json.loads(manifest.read_text())
    rows = {p['name']:p for p in doc['parts']}
    check(len(rows) == len(doc['parts']) == 443 and doc['variant'] == 'mechanical'
          and doc['pose'] == 'neutral' and not doc['errors'] and doc['diagnostic'] is False,
          'incomplete neutral Plate')
    provenance = cache/'selection.json'
    if provenance.exists():
        src = json.loads(provenance.read_text())
        check(set(src['fixed_electronics']) == KEPT and src['adapter'] == sha(HERE/'reach_cache.py')
              and src['electronics'] == sha(root/'slim/electronics.py')
              and src['reach_bodies'] == sha(Path(B.__file__))
              and set(src['fixed_inputs']) == {'slim/wiring/feeds.py','slim/wiring/wrist_feed.py'}
              and all(sha(root/name) == val == doc['sources_sha256'][name]
                      for name,val in src['fixed_inputs'].items()), 'changed electronics selection or sources')
    checked = {}
    frame = P.frames()['palm']
    with TemporaryDirectory(dir=cache.parent) as directory:
        for i,b in enumerate(record['bodies']):
            name = b['name']
            if name not in KEPT:
                continue
            p = rows[name]
            check(p['link'] == b['link'] == 'palm' and p['group'] == 'electronics'
                  and np.array_equal(p['world_from_stl'],frame), 'wrong electronics link '+name)
            shape = cq.Shape.importBin(str(cache/f'{i}.bin'))
            stl = Path(directory)/f'{i}.stl'
            local = place(shape,np.linalg.inv(frame))
            info = write_stl(stl,local,shape.Volume(1.e-6),p['printable'],frame)
            check(info['stl_sha256'] == p['stl_sha256'] == sha(plate/p['stl'])
                  and p['triangles'] == info['triangles'], 'retained mesh differs from Plate '+name)
            checked[name] = dict(stl_sha256=info['stl_sha256'],triangles=info['triangles'])
    check(set(checked) == KEPT, 'missing fixed electronics')
    return dict(plate_manifest_sha256=expected, exact_mesh_matches=checked)


def run(args):
    root = B.use_root(args.root)
    B.one_thread()
    import cadquery as cq
    from handcad.core import place
    from slim import profile as P
    cache = args.work / 'cache/full_plate'
    record = json.loads((cache/'bodies.json').read_text())
    check(record['source_sha256'] == B.source_hashes(root) and record['revision'] == 'full_plate',
          'stale or incomplete full Plate cache')
    verify = json.loads(args.verify.read_text())
    by_name = {b['name']:(i,b) for i,b in enumerate(record['bodies'])}
    check(len(by_name) == 418 and len(verify) == len({r['id'] for r in verify}) == 44, 'incomplete input')
    output = dict(schema='slim.reach.support/1', key=record['key'], verify_sha256=sha(args.verify),
                  method_sha256=sha(Path(__file__)), poses={},
                  limits='Unloaded positive clearance. A normal can lie between two edge face normals. '
                         'Pressure and contact area under load are unknown.')
    if args.plate or args.plate_sha256:
        check(args.plate and args.plate_sha256, 'give both Plate path and full digest')
        output['retained_electronics'] = retained_electronics(root,cache,record,args.plate,args.plate_sha256)
        print('Retained electronics match the Plate export byte for byte',flush=True)
    for d in P.FINGERS:
        delta = P.delta('pinch_'+d)
        hit = next(r for r in verify if r['id'] == 'rest>contact_'+d)['touchdown']
        pair = ['plate_'+d+'_dip_cup','thumb_ip_pad']
        check(hit['pair'] == pair, 'unexpected contact pair')
        bodies = []
        for name in pair:
            i,meta = by_name[name]
            check(meta['cls'] == 'soft', 'hard contact body')
            s = cq.Shape.importBin(str(cache/f'{i}.bin'))
            bodies.append(place(s,delta[meta['link']]))
        row = measure(pair,bodies,hit)
        output['poses'][d] = row
        print(d,row['finger']['feature'],row['thumb']['feature'],row['support_plane_gap_mm'],
              row['thumb']['largest_normal_change_deg'],row['thumb']['normal_cone_residual'],flush=True)
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(output,indent=1,allow_nan=False)+'\n')


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--root', type=Path, default=HERE.parents[1])
    p.add_argument('--work', type=Path, required=True)
    p.add_argument('--verify', type=Path, required=True)
    p.add_argument('--plate', type=Path, help='re-export every retained electronic part and compare its STL bytes')
    p.add_argument('--plate-sha256', help='independently supplied neutral Plate manifest digest')
    p.add_argument('--out', type=Path, required=True)
    run(p.parse_args())
