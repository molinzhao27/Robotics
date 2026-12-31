"""Register each printed Plate object to its own local CAD mesh without changing scale."""
import argparse
import itertools
from pathlib import Path
from xml.etree import ElementTree as ET
from zipfile import ZipFile

import numpy as np
from scipy.spatial import cKDTree
import trimesh

from evidence import CHECK, PLATE, published, read, require, sha, write

LIBRARY = '19f861566851158ea258ef13213c034d0421c5b765f46da3a7c9c5d60faa9300'
PLAN = 'd57d6b3a41f49ebcde969d8ec6bef6acbe86073c70ab7975ffadeb49e6d5f596'


def transform(node):
    values = node.get('transform','1 0 0 0 1 0 0 0 1 0 0 0')
    T = np.eye(4)
    T[:3] = np.fromstring(values,sep=' ').reshape(4,3).T
    R = T[:3,:3]
    require(np.linalg.det(R)>0 and np.allclose(R.T@R,np.eye(3),rtol=0,atol=1e-7),
            'scaled or mirrored project')
    return T


def parts(path):
    with ZipFile(path) as z:
        build = ET.fromstring(z.read('3D/3dmodel.model'))
        config = ET.fromstring(z.read('Metadata/model_settings.config'))
        require(build.get('unit')=='millimeter', 'project units')
        labels = {(o.get('id'),p.get('id')):(p.get('subtype'),p.find("metadata[@key='name']").get('value'))
                  for o in config.findall('object') for p in o.findall('part')}
        for item in build.findall('./{*}build/{*}item'):
            oid = item.get('objectid')
            require(item.get('printable')=='1', 'disabled part')
            obj = build.find("./{*}resources/{*}object[@id='%s']"%oid)
            for comp in obj.findall('./{*}components/{*}component'):
                cid = comp.get('objectid')
                kind, label = labels.pop((oid,cid))
                require(kind=='normal_part', label)
                entry, = [q.lstrip('/') for k,q in comp.items() if k.endswith('}path')]
                model = ET.fromstring(z.read(entry))
                require(model.get('unit')=='millimeter', 'component units')
                data = model.find("./{*}resources/{*}object[@id='%s']/{*}mesh"%cid)
                v = [[p.get(k) for k in ('x','y','z')] for p in data.find('{*}vertices')]
                f = [[p.get(k) for k in ('v1','v2','v3')] for p in data.find('{*}triangles')]
                m = trimesh.Trimesh(np.asarray(v,float),np.asarray(f,int),process=False)
                m.apply_transform(transform(item)@transform(comp))
                require(m.is_volume and m.body_count==1,label+' invalid shell')
                yield label.removesuffix('.stl'),m
        require(not labels, 'unpaired metadata')


def fit(a, b):
    """Principal axes give four proper orientations. Refine by rigid closest-point alignment."""
    ca, cb = a.center_mass,b.center_mass
    A, B = [np.linalg.eigh(x.moment_inertia)[1] for x in (a,b)]
    candidates = [B@np.diag(s)@A.T for s in itertools.product((-1,1),repeat=3)]
    tree = cKDTree(b.vertices)
    v = a.vertices[::max(1,len(a.vertices)//1000)]-ca
    R = min((x for x in candidates if np.linalg.det(x)>0),
            key=lambda r:np.mean(tree.query(v@r.T+cb,workers=1)[0]))
    t = cb-R@ca
    x = a.vertices
    for _ in range(4):
        d, idx = tree.query(x@R.T+t,workers=1)
        y = b.vertices[idx]
        u, _, vt = np.linalg.svd((y-y.mean(0)).T@(x-x.mean(0)))
        R = u@vt
        t = y.mean(0)-R@x.mean(0)
    require(np.isclose(np.linalg.det(R),1.), 'improper registration')
    T = np.eye(4)
    T[:3,:3], T[:3,3] = R,t
    aligned = a.copy().apply_transform(T)
    d, idx = tree.query(aligned.vertices,workers=1)
    equal = len(idx)==len(b.vertices)==len(np.unique(idx)) and len(a.faces)==len(b.faces)
    if equal:
        def faces(f):
            return set(map(tuple,np.sort(f,axis=1)))
        equal = faces(idx[a.faces])==faces(b.faces)
    return dict(source_to_bed=T.round(10).tolist(),source_faces=len(a.faces),project_faces=len(b.faces),
                same_connectivity=bool(equal),max_vertex_to_nearest_mm=float(d.max()),
                relative_volume_delta=float(b.volume/a.volume-1),
                bed_min_z_mm=float(b.bounds[0,2]),size_mm=b.extents.round(6).tolist())


def main(library, plate, plan, proof, cache):
    book = read(library/'MANIFEST.json',LIBRARY)
    held, = read(plan,PLAN)['kit_classifications']['partial_split_finger_plates_transferable']
    prior, _ = published(plate)
    results, files, covered = {}, {}, set()
    for row in book['files']:
        rel = row['path']
        if not (rel.startswith(('8b-','8c-','8d-','8e-')) and rel.endswith('.3mf')):
            continue
        path = library/rel
        require(sha(path)==row['sha256'],rel)
        files[rel] = row['sha256']
        for name,mesh in parts(path):
            p = prior[name]
            src = plate/p['stl']
            require(name not in results and p['printable'] and sha(src)==p['stl_sha256'],name)
            result = fit(trimesh.load_mesh(src),mesh)
            results[name] = dict(file=rel,link=p['link'],local_sha256=p['stl_sha256'],**result)
            if name in CHECK:
                covered.add(name)
            print(name,result['same_connectivity'],result['source_faces'],result['project_faces'],
                  round(result['max_vertex_to_nearest_mm'],7),flush=True)
        write(cache/'projects.json',results)
    required = {n for n,p in prior.items() if n.startswith('plate_') and p['printable']}
    require(required==results.keys() and len(results)==27 and covered==CHECK and len(files)==13,
            'cover inventory')
    flagged = [k for k,v in files.items() if any(v[:12] in x for x in held['withdrawn_thumb_plates_2'])]
    require(len(flagged)==2, 'held projects')
    write(proof/'projects.json',dict(library_manifest_sha256=LIBRARY,plate_manifest_sha256=PLATE,
          plan_sha256=PLAN,reviewed_holds=flagged,files_sha256=files,parts=results))


if __name__=='__main__':
    ap = argparse.ArgumentParser(description=__doc__)
    for key in ('library','plate','plan','proof','cache'):
        ap.add_argument('--'+key,type=Path,required=True)
    main(**vars(ap.parse_args()))
