"""Check that STEP translation and STL bed placement retained the local 8b cut."""
import argparse
from pathlib import Path

import cadquery as cq
import fcl
import numpy as np
from slim.architecture import motion_guard as G

from evidence import PLATE, published, read, require, sha, write
from installation import bvh
from panel8b import NAME, STEP, STL, cover, palm, common


def run(plate,cache,proof,output):
    parts,_ = published(plate)
    info = read(proof/'panel8b.json')
    fit = read(proof/'installation.json')
    seats = [r for r in fit['near'].values() if 'max_common_mm3' in r]
    require(fit['orientation_sha256']==info['artifacts_sha256'][STL] and len(seats)==6 and
            all(r['max_common_mm3']==r.get('local_max_common_mm3',0)==0 for r in seats),
            'panel and grip installation seats')
    require(info['plate_manifest_sha256']==PLATE and all(
        sha(output/n)==digest for n,digest in info['artifacts_sha256'].items()),'input hashes')
    old,frame = [cq.Shape.importBrep(str(cache/(n+'.brep'))) for n in ('plate_palm','palm_frame')]
    for n,s in (('plate_palm',old),('palm_frame',frame)):
        require(s.isValid() and abs(s.Volume(1e-6)-parts[n]['volume_mm3'])<1e-5,n)
    (shape,label,location,_), = cq.Assembly.importStep(str(output/STEP),unit='MM')
    panel = shape.moved(location)
    require(label.split('/')[-1]==NAME and panel.isValid() and len(panel.Solids())==1,'STEP part')
    cove = palm._coves()[2]
    gap = panel.distance(cove)
    overlap = common(panel,frame)
    require(overlap==0 and abs(gap-info['target_clearance_mm'])<1e-6,'STEP seating')
    # Isolate the upper lips clear of the curved panel body. Check both individually.
    lost = []
    for a,b in cover.HOOK_X:
        mask = cq.Solid.makeBox(b-a,cover.PANEL_END-palm.SLOT_Y+cover.LIP_REACH,cover.LIP_T+cover.LIP_GAP,
               (a,palm.SLOT_Y-cover.LIP_REACH,cover.FLOOR_TOP))
        lost.append(common(mask,old)-common(mask,panel))
    require(abs(lost[0])<1e-6 and abs(lost[1]-info['removed_mm3'])<1e-6,'STEP lip volumes')
    # All cove faces are planes, so their triangulation represents the same boundary.
    require(all(f.geomType()=='PLANE' for f in cove.Faces()),'rib geometry')
    v,f = cove.tessellate(G.MESH)
    rib = bvh(np.array([p.toTuple() for p in v])[np.asarray(f)])
    mesh = G._stl(output/STL,info['artifacts_sha256'][STL])
    T = np.linalg.inv(info['bed_from_palm'])
    bed = bvh(mesh@T[:3,:3].T+T[:3,3])
    clearance = float(fcl.distance(bed,rib,fcl.DistanceRequest(),fcl.DistanceResult()))
    require(abs(clearance-gap)<=info['bed_rounding_mm'],'print mesh relief')
    report = dict(plate_manifest_sha256=PLATE,artifacts_sha256=info['artifacts_sha256'],
                  step_frame_overlap_mm3=overlap,step_lip_material_removed_mm3=lost,
                  step_rib_gap_mm=gap,bed_mesh_rib_gap_mm=clearance)
    write(proof/'readback.json',report)
    print(report)


if __name__=='__main__':
    ap = argparse.ArgumentParser(description=__doc__)
    for k in ('plate','cache','proof','output'):
        ap.add_argument('--'+k,type=Path,required=True)
    run(**vars(ap.parse_args()))
