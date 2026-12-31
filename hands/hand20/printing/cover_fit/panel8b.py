"""Standalone Kit 8b panel relief. No assembly builder, parent solid or published file changes."""
import argparse
from math import sqrt
from pathlib import Path

import cadquery as cq
import numpy as np
import trimesh
from handcad.export_mesh import write_stl
from handcad.export_step import write_step
from slim import mechanical_palm as cover, palm
from slim.mechanical_sweep import CLEAR

from evidence import PLATE, published, read, require, sha, write

NAME = 'plate_palm_8b_relief'
STL = NAME+'_distal_down.stl'
STEP = NAME+'.step'


def common(a,b):
    ix = a.intersect(b)
    require(ix.isValid(),'invalid intersection')
    return sum(s.Volume(1e-6) for s in ix.Solids())


def relief(panel):
    """Ease only the right lip underside at the 45 degree centre rib foot."""
    cove = palm._coves()[2]
    foot = cove.BoundingBox()
    x = cover.HOOK_X[1][0]
    y = palm.SLOT_Y-cover.LIP_REACH
    z = cover.FLOOR_TOP+cover.LIP_GAP
    # At the foot, x+z is constant. Offset normal to this face by the existing free clearance.
    plane = foot.xmax + cover.FLOOR_TOP + sqrt(2)*CLEAR
    dx = plane-x-z
    require(0<dx<cover.LIP_T and foot.ymax>y,'wrong rib')
    x0,y0,z0 = x-CLEAR, y-CLEAR, z-CLEAR
    y1 = foot.ymax+CLEAR
    section = cq.Wire.makePolygon([(x0,y0,z0),(plane-z0,y0,z0),(x0,y0,plane-x0)],close=True)
    straight = cq.Solid.extrudeLinear(section,[],(0,y1-y0,0))
    # Fade out at 45 degrees before the bearing end. The lip root retains its full section.
    taper = dx+CLEAR
    ramp = cq.Solid.extrudeLinear(section.translate((0,y1-y0,0)),[],(-taper,taper,0))
    tool = straight.fuse(ramp).clean()
    removed = panel.intersect(tool)
    b = removed.BoundingBox()
    require(b.xmin>=x-1e-5 and b.xmax<=x+dx+1e-5 and b.ymin>=y-1e-5 and
            b.ymax<palm.SLOT_Y and b.zmin>=z-1e-5 and b.zmax<=z+dx+1e-5,'relief scope')
    body = panel.cut(tool).clean()
    require(body.isValid() and len(body.Solids())==1 and not body.cut(panel).Solids(),'must only remove material')
    return body, cove, dict(target_clearance_mm=CLEAR,bevel_leg_mm=dx,
        removed_mm3=removed.Volume(1e-6),removed_bounds_mm=[[b.xmin,b.ymin,b.zmin],[b.xmax,b.ymax,b.zmax]],
        cove_gap_mm=body.distance(cove),hook_full_widths_mm=[r-l for l,r in cover.HOOK_X],
        full_reach_mm=cover.LIP_REACH,slide_mm=cover.HOOK_SLIDE)


def retention(panel,frame,grip):
    """Same blocking and driver checks as the palm drawing tests, applied to the relieved solid."""
    def hit(x,y,z):
        return common(panel.translate((x,y,z)),frame)
    steps = {'drop':(0,0,-.5),'press':(0,0,.5),'wrist':(0,-.5,0),'slide':(0,.5,0),
             'straight_lift_control':(0,0,-1.5)}
    block = {k:hit(*v) for k,v in steps.items()}
    require(min(block[k] for k in ('drop','press','wrist'))>.3 and block['slide']==0 and
            block['straight_lift_control']>1.,'retention directions')
    lips = []
    for l,r in cover.HOOK_X:
        clip = cq.Solid.makeBox(r-l,8,8,(l,palm.SLOT_Y-3,-12))
        lips.append(common(panel.translate((0,0,-.5)).intersect(clip),frame))
    require(min(lips)>1.,'each lip engages')
    tabs = {}
    for f in palm.fixings():
        if f.head!='cuff':
            continue
        x,y,z = f.point
        driver = cq.Solid.makeCylinder(1.85,cover.HEAD_Z+60,(x,y,-60))
        screw = f.locate(palm._screw(f.length,f.head).translate((0,0,f.grip)))
        tab = cq.Solid.makeCylinder(2,f.grip,(x,y,z-f.grip)).cut(cq.Solid.makeCylinder(1.2,30,(x,y,-30)))
        data = dict(axis_xy_mm=[x,y],driver_radius_mm=1.85,driver_z_mm=[-60,cover.HEAD_Z],
                    tool_hit_mm3=common(panel,driver)+common(grip,driver)+common(frame,driver),
                    screw_hit_mm3=common(panel,screw),
                    contact_mm2=common(panel.translate((0,0,-.1)),screw)/.1,
                    blocked_slide_mm3=common(panel.translate((0,.8,0)),screw),
                    tab_fraction=common(tab,panel)/tab.Volume())
        require(data['tool_hit_mm3']==data['screw_hit_mm3']==0 and data['contact_mm2']>3.
                and data['blocked_slide_mm3']>.3 and data['tab_fraction']>.99,f.name)
        tabs[f.name]=data
    require(len(tabs)==2,'cuff screws')
    trapped = [common(grip.translate((0,0,-.6)),panel),common(grip.translate((0,0,.3)),frame)]
    require(trapped[0]>5 and trapped[1]>5 and common(grip,panel)==0,'grip')
    foot = cq.Solid.makeBox(80,.05,20,(-40,cover.PANEL_END-.05,-20))
    bed = common(panel,foot)/.05
    require(bed>65 and all(abs(f.Center().y-cover.PANEL_END)<.01 or f.Area()<1.
        for f in panel.Faces() if f.geomType()=='PLANE' and f.normalAt().y>=.75),'distal print foot')
    return dict(retention_overlap_mm3=block,lip_overlap_at_0p5_mm_drop_mm3=lips,cuffs=tabs,
                grip_retention_mm3=trapped,distal_foot_mm2=bed)


def run(plate,cache,proof,output):
    current, sources = published(plate)
    inputs = ['plate_palm','palm_frame','plate_palm_grip']
    local = read(proof/'local.json')
    require(local['plate_manifest_sha256']==PLATE and local['exact']['palm panel and frame']['overlap_mm3']>0,
            'requires confirmed interference')
    old,frame,grip = [cq.Shape.importBrep(str(cache/(n+'.brep'))) for n in inputs]
    for n,s in zip(inputs,(old,frame,grip)):
        require(sha(plate/current[n]['stl'])==current[n]['stl_sha256'] and s.isValid()
                and abs(s.Volume(1e-6)-current[n]['volume_mm3'])<1e-5,n)
    panel,cove,info = relief(old)
    before,after = common(old,frame),common(panel,frame)
    require(before>0 and after==0 and info['cove_gap_mm']>=CLEAR-1e-6,'solid clearance')
    info.update(baseline_overlap_mm3=before,relieved_overlap_mm3=after,subset=True,
                plate_manifest_sha256=PLATE,baseline_sha256={n:current[n]['stl_sha256'] for n in inputs},
                source_sha256={k:sources[k] for k in ('slim/mechanical_palm.py','slim/palm.py','slim/mechanical_sweep.py')},
                generator_sha256=sha(Path(__file__)))
    print('Relief',info,flush=True)
    panel.exportBrep(str(cache/(NAME+'.brep')))
    write(cache/'relief.json',info)
    info.update(retention(panel,frame,grip))
    write(cache/'tested_panel.json',info)
    volume = panel.Volume(1e-6)
    output.mkdir(parents=True,exist_ok=True)
    item = dict(name=NAME,volume_mm3=volume,solids=1,color=current['plate_palm']['color'],
                center_mm=list(panel.Center().toTuple()))
    assy = cq.Assembly(name='optional_8b')
    assy.add(panel,name=NAME,color=cq.Color(item['color']))
    step = write_step(output/STEP,assy,[item])
    raw = cache/(NAME+'.stl')
    surface = write_stl(raw,panel,volume,True,np.eye(4))
    model = trimesh.load_mesh(raw,process=False)
    prior = read(proof/'projects.json')['parts']['plate_palm']
    T = np.asarray(prior['source_to_bed'])
    R = np.array([[1,0,0],[0,0,1],[0,-1,0]])
    require(np.allclose(T[:3,:3],R,atol=1e-7,rtol=0),'bed basis')
    T[:3,:3] = R
    T[2,3] = model.bounds[1,1]
    model.apply_transform(T)
    model.export(output/STL)
    reread = trimesh.load_mesh(output/STL)
    raw_bed = trimesh.load_mesh(output/STL,process=False)
    err = np.linalg.norm(raw_bed.triangles-model.triangles,axis=2).max()
    require(reread.is_volume and reread.body_count==1 and reread.bounds[0,2]==0.
            and len(reread.faces)==surface['triangles'] and err<2e-5,'bed readback')
    info.update(step=step,solid_volume_mm3=volume,local_mesh=surface,bed_from_palm=T.tolist(),
                bed_rounding_mm=float(err),bed_size_mm=reread.extents.tolist(),
                artifacts_sha256={k:sha(output/k) for k in (STL,STEP)},published_assembly_changed=False,
                slicing_verified=False,physical_test=False)
    write(proof/'panel8b.json',info)
    print(info['artifacts_sha256'],flush=True)


if __name__=='__main__':
    ap = argparse.ArgumentParser(description=__doc__)
    for k in ('plate','cache','proof','output'):
        ap.add_argument('--'+k,type=Path,required=True)
    run(**vars(ap.parse_args()))
