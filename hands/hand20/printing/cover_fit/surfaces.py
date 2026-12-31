"""Check the eight alternate triangulations in both directions on actual project surfaces."""
import argparse
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation
import trimesh

from evidence import REFERENCE, THUMB, published, read, require, rows as inventory, sha, write
from projects import parts


def orientation(n):
    if n=='plate_thumb_ip_nail':
        return np.eye(3)[[2,0,1]]
    if n=='plate_thumb_ip_shell':
        return Rotation.from_euler('y',90,degrees=True).as_matrix()
    x = {'plate_thumb_mcp_back':90-28, 'plate_little_mcp_clamp':-90,
         'plate_thumb_mcp_clamp':90}.get(n,180)
    return Rotation.from_euler('x',x,degrees=True).as_matrix()


def align(n,local,bed):
    """Keep the project axes fixed. Recover translation from coincident landmark vertices."""
    R = orientation(n)
    x, y = local.vertices@R.T,bed.vertices
    tree = cKDTree(y)
    t = bed.bounds.mean(0)-(x.min(0)+x.max(0))/2
    for _ in range(6):
        distance, idx = tree.query(x+t,workers=1)
        keep = distance<=np.quantile(distance,.25)
        t = np.median(y[idx[keep]]-x[keep],axis=0)
    distance, idx = tree.query(x+t,workers=1)
    same = distance<1e-4
    if same.sum()<4 or np.linalg.matrix_rank(x[same]-x[same].mean(0))<3:
        # When the two samplings differ, use the modal rigid translation.
        offsets = y[idx]-x
        options, freq = np.unique(np.round(offsets,4),axis=0,return_counts=True)
        selected = options[np.argmax(freq)]
        t = np.median(offsets[np.linalg.norm(offsets-selected,axis=1)<1e-4],axis=0)
        same = tree.query(x+t,workers=1)[0]<1e-4
    require(same.sum()>=4 and np.linalg.matrix_rank(x[same]-x[same].mean(0))==3,n+' rigid landmarks')
    T = np.eye(4)
    T[:3,:3],T[:3,3] = R,t
    return T,int(same.sum())


def surface(a,b):
    """Vertex, unique edge midpoint and face centre to nearest triangle on the other object."""
    from vtkmodules.vtkCommonCore import reference,vtkPoints
    from vtkmodules.vtkCommonDataModel import vtkCellArray,vtkCellLocator,vtkPolyData
    from vtkmodules.util.numpy_support import numpy_to_vtk,numpy_to_vtkIdTypeArray
    points, cells, poly = vtkPoints(),vtkCellArray(),vtkPolyData()
    points.SetData(numpy_to_vtk(np.asarray(b.vertices),deep=True))
    cells.SetData(3,numpy_to_vtkIdTypeArray(np.asarray(b.faces,np.int64).ravel(),deep=True))
    poly.SetPoints(points)
    poly.SetPolys(cells)
    loc = vtkCellLocator()
    loc.SetDataSet(poly)
    loc.BuildLocator()
    target, cell, sub, d = [0.,0.,0.],reference(0),reference(0),reference(0.)
    worst, count = -1.,0
    for group in (a.vertices,a.vertices[a.edges_unique].mean(1),a.triangles_center):
        count += len(group)
        for p in group:
            loc.FindClosestPoint(p,target,cell,sub,d)
            if float(d)>worst:
                worst, pos, near = float(d),p.tolist(),list(target)
    return dict(samples=count,maximum_mm=float(np.sqrt(worst)),source_mm=pos,nearest_mm=near)


def compare_local(reference,plate,project):
    """Use the reference only for a direct link-local mesh comparison. No registration."""
    current,_ = published(plate)
    previous = inventory(read(reference/'manifest.json',REFERENCE),443)
    differences = {}
    for n in project['parts']:
        a,b = previous[n],current[n]
        require(a['link']==b['link'] and a['body_from_stl']==b['body_from_stl'] and
                sha(plate/b['stl'])==b['stl_sha256']==project['parts'][n]['local_sha256'] and
                sha(reference/a['stl'])==a['stl_sha256'],n)
        if a['stl_sha256']==b['stl_sha256']:
            continue
        before,after = trimesh.load_mesh(reference/a['stl']),trimesh.load_mesh(plate/b['stl'])
        differences[n] = dict(reference_local_sha256=a['stl_sha256'],
            volume_delta_cad_mm3=b['volume_mm3']-a['volume_mm3'],previous_faces=len(before.faces),
            to_current=surface(before,after),to_reference=surface(after,before))
    require(differences.keys()==THUMB,'unexpected changed local meshes')
    project.update(reference_manifest_sha256=REFERENCE,local_mesh_differences=differences)


def refine(library,plate,proof,cache,reference):
    project = read(proof/'projects.json')
    prior, _ = published(plate)
    rows = project['parts']
    meshes = {}
    for file in sorted({r['file'] for r in rows.values() if not r['same_connectivity']}):
        require(sha(library/file)==project['files_sha256'][file],file)
        for n,bed in parts(library/file):
            row = rows[n]
            if row['same_connectivity']:
                continue
            path = plate/prior[n]['stl']
            require(sha(path)==row['local_sha256'],n)
            local = trimesh.load_mesh(path)
            T, count = align(n,local,bed)
            bed.apply_transform(np.linalg.inv(T))
            outward, inward = surface(local,bed),surface(bed,local)
            row.pop('max_vertex_to_nearest_mm',None)
            row.update(source_to_bed=T.round(10).tolist(),common_landmarks=count,
                       local_to_project=outward,project_to_local=inward)
            meshes[n] = bed.triangles
            print(n,count,outward['maximum_mm'],inward['maximum_mm'],flush=True)
            write(cache/'refined.json',project)
    require(len(meshes)==8,'alternate triangulation count')
    np.savez(cache/'archive.npz',**{n:meshes[n] for n in sorted(meshes)})
    project.update(landmark_match_mm=.0001,alternate_meshes=sorted(meshes),archive_sha256=sha(cache/'archive.npz'),
                   sampling='Both directions. All vertices, edge midpoints and face centres to the other triangle surface.')
    compare_local(reference,plate,project)
    write(proof/'projects.json',project)


if __name__=='__main__':
    ap = argparse.ArgumentParser(description=__doc__)
    for key in ('library','plate','proof','cache','reference'):
        ap.add_argument('--'+key,type=Path,required=True)
    refine(**vars(ap.parse_args()))
