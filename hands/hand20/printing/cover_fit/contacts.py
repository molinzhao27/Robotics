"""Measure intersections at fixed seats separately from the moving clearance criteria."""
import argparse
from pathlib import Path

import manifold3d as mf
import numpy as np
from slim.architecture import motion_guard as G

from evidence import read,require,write, published


def solid(tri):
    v, idx = np.unique(tri.reshape(-1,3),axis=0,return_inverse=True)
    body = mf.Manifold(mf.Mesh64(v,idx.reshape(-1,3).astype(np.uint64)))
    require(body.status()==mf.Error.NoError and body.volume()>0,'non-manifold part')
    return body


def measure(a,b):
    overlap = a ^ b
    require(overlap.status()==mf.Error.NoError,'seat intersection')
    result = {'mm3':overlap.volume()}
    if not overlap.is_empty():
        result['local_bounds_mm'] = list(overlap.bounding_box())
    return result


def run(plate,proof,cache):
    rows,_ = published(plate)
    items = {n:(plate/p["stl"],p) for n,p in rows.items()}
    hits = read(proof/'production.json')['anchors']['touching']
    bodies = {}
    rows = []
    for a,b in hits:
        for n in (a,b):
            if n not in bodies:
                source,meta = items[n]
                bodies[n] = solid(G._stl(source,meta['stl_sha256']))
        require(items[a][1]['link']==items[b][1]['link'],'different links')
        row = dict(pair=[a,b],**measure(bodies[a],bodies[b]))
        print(a,b,row['mm3'],flush=True)
        rows.append(row)
    a,b = 'plate_thumb_ip_nail','plate_thumb_ip_shell'
    with np.load(cache/'archive.npz',allow_pickle=False) as store:
        alt = measure(solid(store[a]),solid(store[b]))
    print('archive 8d',alt,flush=True)
    write(proof/'contacts.json',dict(plate_mesh=rows,kit8d_mesh=alt))


if __name__=='__main__':
    ap = argparse.ArgumentParser(description=__doc__)
    for key in ('plate','proof','cache'):
        ap.add_argument('--'+key,type=Path,required=True)
    run(**vars(ap.parse_args()))
