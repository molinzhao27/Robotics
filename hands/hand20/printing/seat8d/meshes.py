"""Replay both registered 8d projects and certify the actual dry-fit mesh bytes."""
import gc
import json
from xml.etree import ElementTree as ET
from zipfile import ZipFile

import fcl
import manifold3d as mf
import numpy as np
import trimesh
from OCP.BRepTools import BRepTools
from handcad.export_mesh import _triangles
from slim.architecture.motion_audit import mesh_error

from audit8d import NAIL, CAP, PAIR, PINS, check, read, sha

BED = {NAIL:'8d_nail_PETG_cuticle_down.stl', CAP:'8d_cap_TPU95A_plusX_down.stl'}
FINE = {NAIL:(.001,.04), CAP:(.001,.6)}
CAP_PLANE_TOL_MM = .0006


def transform(node):
    t = np.eye(4)
    t[:3] = np.fromstring(node.get('transform','1 0 0 0 1 0 0 0 1 0 0 0'),sep=' ').reshape(4,3).T
    check(abs(np.linalg.det(t[:3,:3])-1.)<1e-7 and
          np.allclose(t[:3,:3].T@t[:3,:3],np.eye(3),rtol=0,atol=1e-7), '3MF non-rigid placement')
    return t


def archive(j, key, row):
    """Read the enabled object only, including its build and component transforms."""
    path = j.input('library/'+row['file'])
    with ZipFile(path) as z:
        doc = ET.fromstring(z.read('3D/3dmodel.model'))
        meta = ET.fromstring(z.read('Metadata/model_settings.config'))
        config = json.loads(z.read('Metadata/project_settings.config'))
        obj, = meta.findall('object')
        part, = obj.findall('part')
        label = part.find("metadata[@key='name']").get('value').removesuffix('.stl')
        check(label==key and part.get('subtype')=='normal_part', key+' 3MF label')
        item, = doc.findall('./{*}build/{*}item')
        check(item.get('printable')=='1' and item.get('objectid')==obj.get('id'), 'build')
        ref, = doc.findall("./{*}resources/{*}object[@id='%s']/{*}components/{*}component" % obj.get('id'))
        check(ref.get('objectid')==part.get('id'), '3MF component')
        target, = [v.lstrip('/') for k,v in ref.items() if k.endswith('}path')]
        raw = ET.fromstring(z.read(target))
        check(doc.get('unit')==raw.get('unit')=='millimeter', '3MF units')
        mesh = raw.find("./{*}resources/{*}object[@id='%s']/{*}mesh" % part.get('id'))
        v = np.array([[p.get(k) for k in ('x','y','z')] for p in mesh.find('{*}vertices')],float)
        f = np.array([[p.get(k) for k in ('v1','v2','v3')] for p in mesh.find('{*}triangles')],int)
    bed = trimesh.Trimesh(v, f, process=False)
    bed.apply_transform(transform(item)@transform(ref))
    check(bed.is_volume and bed.body_count==1 and len(f)==row['project_faces']
          and abs(bed.bounds[0,2])<1e-5, 'archived project')
    T = np.asarray(row['source_to_bed'])
    reference = np.eye(3)[[2,0,1]] if key==NAIL else np.array([[0,0,1],[0,1,0],[-1,0,0]])
    check(np.array_equal(T[:3,:3],reference), 'bed orientation')
    retain = ('layer_height','initial_layer_print_height','brim_width','brim_type','brim_object_gap',
              'wall_generator','enable_support','support_type','support_threshold_angle',
              'support_on_build_plate_only','filament_type','nozzle_diameter','wall_loops',
              'sparse_infill_density','support_style')
    return bed.apply_transform(np.linalg.inv(T)), {k:config[k] for k in retain}


def summary(m):
    check(m.is_volume and m.is_winding_consistent and m.is_watertight and m.body_count==1
          and m.euler_number==2 and m.volume>0 and np.all(m.area_faces>0), 'invalid mesh')
    return dict(faces=len(m.faces), volume_mm3=float(m.volume), box_mm=m.bounds, euler=m.euler_number,
                single=True, watertight=True, consistent_winding=True, min_face_mm2=float(m.area_faces.min()))


def body(m):
    solid = mf.Manifold(mf.Mesh64(np.ascontiguousarray(m.vertices,dtype=np.float64),
                                 np.ascontiguousarray(m.faces,dtype=np.uint64)))
    check(solid.status()==mf.Error.NoError and not solid.is_empty() and solid.volume()>0, 'Manifold mesh')
    return solid


def collision_mesh(m):
    model = fcl.BVHModel()
    model.beginModel(len(m.faces),len(m.vertices))
    model.addSubModel(m.vertices,m.faces)
    model.endModel()
    return fcl.CollisionObject(model, fcl.Transform())


def distance(a, b):
    out = fcl.DistanceResult()
    fcl.distance(a,b,fcl.DistanceRequest(enable_nearest_points=True),out)
    return dict(mm=max(0., float(out.min_distance)),
                nearest_mm=out.nearest_points if out.min_distance>0 else None)


def test(nail, cap):
    overlap = body(nail) ^ body(cap)
    check(overlap.status()==mf.Error.NoError, 'mesh intersection')
    pieces = sorted([dict(mm3=part.volume(), box_mm=part.bounding_box()) for part in overlap.decompose()
                     if part.volume()>0], key=lambda p: p['box_mm'][1])
    return dict(intersection_mm3=overlap.volume(), empty=overlap.is_empty(), components=pieces,
                distance=distance(collision_mesh(nail),collision_mesh(cap)))


def tess(s, controls):
    copy = s.copy()
    BRepTools.Clean_s(copy.wrapped)
    return _triangles(copy,*controls)


def stable_cap(raw):
    """Suppress tiny slivers in the mesh only. Keep the nominal CAD and bed pose unchanged."""
    simple=body(raw).simplify(CAP_PLANE_TOL_MM)
    check(simple.status()==mf.Error.NoError and len(simple.decompose())==1,
          'sliver reduction failed')
    x=simple.to_mesh64()
    m=trimesh.Trimesh(x.vert_properties[:,:3], x.tri_verts, process=False)
    summary(m)
    return m


def sampled_change(m,target):
    """Vertex, incident edge midpoint and triangle centre readback. No Hausdorff claim."""
    from vtkmodules.vtkCommonCore import vtkPoints, reference
    from vtkmodules.vtkCommonDataModel import vtkPolyData, vtkCellArray, vtkStaticCellLocator
    from vtkmodules.util.numpy_support import numpy_to_vtk
    points=vtkPoints()
    points.SetData(numpy_to_vtk(np.ascontiguousarray(target.vertices,dtype=np.float64),deep=1))
    faces=vtkCellArray()
    for ids in target.faces:
        faces.InsertNextCell(3,ids)
    poly=vtkPolyData()
    poly.SetPoints(points)
    poly.SetPolys(faces)
    locator=vtkStaticCellLocator()
    locator.SetDataSet(poly)
    locator.BuildLocator()
    dst=[0.,0.,0.]
    cell,sub,d2=reference(0),reference(0),reference(0.)
    witness, maximum, n = None, -1., 0
    for p in np.vstack([m.vertices,m.vertices[m.edges_unique].mean(1),m.triangles_center]):
        locator.FindClosestPoint(p,dst,cell,sub,d2)
        check(int(cell)>=0,'unmeasured sample')
        if float(d2)>maximum:
            maximum=float(d2)
            witness=(p,list(dst))
        n+=1
    return dict(samples=n,maximum_mm=float(np.sqrt(maximum)),witness_mm=witness)


def orientation_check(before, after):
    """Test every stored bed triangle against the mesh before binary export."""
    def cross(t):
        return np.cross(t[:,1]-t[:,0],t[:,2]-t[:,0])
    ref=cross(before)
    real=cross(after)
    def bad(a,b):
        return np.einsum('ij,ij->i',a,b)<=0
    out=dict(nonpositive_orientation=int(bad(ref,real).sum()), faces=len(ref), coordinate_grids=[])
    for decimals in (6,5,4,3):
        x=np.rint(after*10**decimals).astype(np.int64)
        normal=cross(x)
        out['coordinate_grids'].append(dict(grid_mm=10.**(-decimals),
                         nonpositive_vs_either=int((bad(normal,real)|bad(normal,ref)).sum())))
    return out


def load_bed(j, key):
    meta = read(j.proof/'meshes.json')['items'][key]
    stl = j.geo/meta['file']
    check(sha(stl)==meta['sha256'], 'mesh digest')
    return trimesh.load_mesh(stl).apply_transform(np.linalg.inv(meta['local_to_bed']))


def run(j):
    owner = read(j.input('owner/projects.json'))['parts']
    old = read(j.input('owner/contacts.json'))
    master = read(j.proof/'seat.json')
    stock = {k:trimesh.load_mesh(j.stl(k)) for k in PAIR}
    legacy, settings = {}, {}
    for key in PAIR:
        legacy[key], settings[key] = archive(j,key,owner[key])
    tests = dict(plate_original=test(stock[NAIL],stock[CAP]),
                 project_original=test(legacy[NAIL],legacy[CAP]))
    original, = [r['mm3'] for r in old['plate_mesh'] if set(r['pair'])==set(PAIR)]
    check(abs(tests['plate_original']['intersection_mm3']-original)<1e-8 and
          abs(tests['project_original']['intersection_mm3']-old['kit8d_mesh']['mm3'])<1e-8,
          'released controls')
    shapes = {NAIL: j.native(NAIL), CAP: j.candidate()}
    tests['coarse_updated'] = test(stock[NAIL],tess(shapes[CAP],(.018,.15)))
    # A fine chord alone does not guarantee a usable STL. At the registered bed position
    # a tight angular limit led to slivers at the extreme soft nose. Count the failed
    # faces directly, before any mesh repair or coordinate remapping.
    sliver = tess(shapes[CAP],(.001,.04)).apply_transform(np.array(owner[CAP]['source_to_bed']))
    sliver.apply_translation([0,0,-sliver.bounds[0,2]])
    negative = orientation_check(sliver.triangles,sliver.triangles.astype(np.float32).astype(float))
    negative.update(chord_mm=.001,angular_rad=.04)
    check(negative['nonpositive_orientation']>0, 'missing float precision control')
    del sliver
    items, actual = {}, {}
    for key in PAIR:
        raw = tess(shapes[key], FINE[key])
        local = stable_cap(raw) if key==CAP else raw
        T = np.asarray(owner[key]['source_to_bed'])
        bed = local.copy().apply_transform(T)
        dz = -float(bed.bounds[0,2])
        T[2,3] += dz
        bed.apply_translation([0,0,dz])
        path = j.geo/BED[key]
        path.write_bytes(bed.export(file_type='stl'))
        disk = trimesh.load_mesh(path)
        report = summary(disk)
        check(abs(disk.bounds[0,2])<1e-6 and len(disk.faces)==len(bed.faces), 'bed registration')
        check(len(body(disk).decompose())==1, 'bed topology')
        quality = orientation_check(bed.triangles,disk.triangles)
        check(quality['nonpositive_orientation']==0 and
              all(g['nonpositive_vs_either']==0 for g in quality["coordinate_grids"]),
              (key,'rounded triangles', quality))
        readback = disk.apply_transform(np.linalg.inv(T))
        error = np.max(np.linalg.norm(local.triangles-readback.triangles,axis=2))
        exact = master['nail' if key==NAIL else 'new_cap']['volume']['mm3']
        reduction = None
        if key==CAP:
            reduction=dict(plane_tolerance_mm=CAP_PLANE_TOL_MM, original_faces=len(raw.faces),
                           raw_to_file=sampled_change(raw,readback),
                           file_to_raw=sampled_change(readback,raw))
            print('Reduction',reduction)
            check(max(reduction[n]['maximum_mm'] for n in ('raw_to_file','file_to_raw'))<.0025,
                  'surface sensitivity')
        sag = mesh_error(shapes[key],readback.triangles)
        check(error<.00003 and abs(readback.volume/exact-1)<.001 and sag<.025,'mesh fidelity')
        items[key] = dict(file=BED[key], sha256=sha(path), project=owner[key]['file'],
                          chord_mm=FINE[key][0],angular_rad=FINE[key][1],orientation=quality, reduction=reduction,
                          project_sha256=PINS['library/'+owner[key]['file']], project_info=summary(legacy[key]),
                          prior_plate=summary(stock[key]), prior_settings=settings[key],
                          project_to_local=owner[key]['project_to_local'], source_to_bed=owner[key]['source_to_bed'],
                          local_to_bed=T, z_adjust_mm=dz, bed_mesh=report, local_readback=summary(readback),
                          max_coordinate_roundtrip_mm=error, sampled_brep_sag_mm=sag,
                          relative_volume_error=abs(readback.volume/exact-1))
        actual[key] = readback
        print(key, len(disk.faces), 'bed z correction', dz, 'sag', sag, 'roundtrip',error)
        del bed, local
        gc.collect()
    tests['new_pair'] = test(actual[NAIL],actual[CAP])
    tests['archived_nail_with_new_cap'] = test(legacy[NAIL],actual[CAP])
    tests['plate_nail_with_new_cap'] = test(stock[NAIL],actual[CAP])
    tests['fine_nail_stock_cap'] = test(actual[NAIL],stock[CAP])
    for k,r in tests.items():
        print(k, 'intersection',r['intersection_mm3'], 'gap',r['distance']['mm'])
        if k in ('new_pair','archived_nail_with_new_cap','plate_nail_with_new_cap'):
            check(r['empty'] and r['distance']['mm']>.005, k+' failed')
    check(tests['coarse_updated']['intersection_mm3']>0, 'coarse control')
    j.save('meshes',dict(units='mm', failed_angular_control=negative,
                         items=items, tests=tests, slicer_run=False))
