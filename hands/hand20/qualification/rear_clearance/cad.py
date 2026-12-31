"""Local CAD verification against the same production tap generator. No files exported."""
import argparse
import numpy as np
from pathlib import Path
from core import (
    NAMES, OD, PAIRS, R, RAD, SAG, curves, dist, identity, load, local, other, pair,
    plane, require, save, shapes, tube_axis
)
from trial import circle_metrics, solve, taps
from shoe import caught
from slim import electronics as E
from handcad.core import place
from slim.tests.test_moving_wire_cad import _inspect_edges
from OCP.BRepCheck import BRepCheck_Analyzer


def valid(shape):
    return (BRepCheck_Analyzer(shape.wrapped).IsValid() and len(shape.Solids())==1
            and all(s.Closed() for s in shape.Shells()))


def overlap(a,b):
    common=a.intersect(b)
    solids=common.Solids()
    return dict(volume_mm3=sum(s.Volume(1.e-7) for s in solids),
                solid_count=len(solids),
                valid=bool(BRepCheck_Analyzer(common.wrapped).IsValid()))


def model(n,q,x):
    w=shapes._tails(x)
    paths=[E.wire_path(v,moving=True)[0] for v in w]
    report=[_inspect_edges(p,tail_len=shapes.END) for p in paths]
    radii,length=circle_metrics(x)
    err_R=max(abs(v['min_R_mm']-r) for v,r in zip(report,radii))
    err_L=max(abs(v['total_len_mm']-2*shapes.END-l) for v,l in zip(report,length))
    require(err_R<1.e-6 and err_L<1.e-6,'CAD radius or length')
    max_jump=max(r['max_g1_jump_deg'] for r in report)
    require(max_jump<.05 and all(r['tail_is_straight'] for r in report),'CAD G1 tails')
    solids=[E.wire(v,moving=True) for v in w]
    require(all(valid(v) for v in solids),'shape')
    tool=[E.tap(n),place(E.tap(other(n)),R._relative(n,q))]
    require(all(valid(v) for v in tool),'tap')
    # OCC checks against complete sweeps. Distance alone cannot distinguish touching from penetration.
    return paths,solids,tool,dict(max_jump_deg=max_jump,radius_error_mm=err_R,length_error_mm=err_L,
                                  straight_tails=True,min_R_mm=min(radii),closed_valid_pipes=len(solids))


def qualify(n,q,x,loc,mode):
    paths,solids,tools,record=model(n,q,x)
    lines=curves(x)
    T=R._relative(n,q)
    evidence={}
    for key,body,v in zip((n,other(n)),tools,(lines,local(lines,T))):
        by_lane=np.array([p.distance(body)-RAD for p in paths])
        gap=min(by_lane)
        k=by_lane.argmin()
        g=dist(tube_axis(v),loc[key])-RAD
        actual=overlap(solids[k],body) if gap < -1.e-5 else None
        evidence[key]=dict(closest_lane=k+1,CAD_axis_minus_radius_mm=gap,
                           production_mesh_axis_minus_radius_mm=g,intersection=actual)
    gap,who=min((paths[i].distance(paths[j])-OD,[i+1,j+1]) for i,j in PAIRS)
    g1,_=pair(curves(x,sag=2.e-6))
    require(abs(gap-g1)<.00002,'G1 bundle mismatch')
    info=dict(lanes=who,axis_minus_diameter_mm=gap,g1_chords_minus_diameter_mm=g1)
    if gap<-.00001:
        info['intersection']=overlap(solids[who[0]-1],solids[who[1]-1])
    # Exact curve extrema in the two motor frames, independent of mesh tessellation.
    planes=[]
    for u,view in zip((np.eye(4),np.linalg.inv(T)),(lines,local(lines,T))):
        cad=min(place(p,u).BoundingBox().xmin for p in paths)-RAD-R.OUTER_X
        approx=plane(view)[0]
        require(abs(cad-approx)<SAG+2.e-6,'curve extrema')
        planes.append(dict(CAD_mm=cad,sampled_mm=approx))
    print(n,q,mode,'planes',np.round([r['CAD_mm'] for r in planes],5),
          'taps',np.round([v['CAD_axis_minus_radius_mm'] for v in evidence.values()],5),'pair',round(gap,6),flush=True)
    return dict(q=q,mode=mode,checks=record,terminals=evidence,jackets=info,planes=planes)


def run(root,n,folder):
    source=identity()
    loc=taps(root,n)
    nom=load(folder/'nominal.json')['arms'][n]['minima']
    trial=load(folder/('trial-'+n+'.json'))
    worst=nom['parent_plane']['q']
    data=[]
    for q in sorted({nom[k]['q'] for k in ['parent_foil','child_foil','rechecked_pair']}):
        data.append(qualify(n,q,shapes.crossing(n,q),loc,'bank'))
    best=trial['initial'][trial['best_index']]['case']
    x,r=solve(n,worst,best)
    require(r<=R.MAX_RESIDUAL,'slot solve')
    data.append(qualify(n,worst,x,loc,'slot'))
    x,v=caught(n,worst,{},loc)
    if v['converged']:
        data.append(qualify(n,worst,x,loc,'held'))
    return dict(source=source,joint=n,slot_case=best,held_converged=v['converged'],measures=data)


if __name__=='__main__':
    a=argparse.ArgumentParser()
    a.add_argument('working',type=Path)
    a.add_argument('joint',choices=NAMES)
    a.add_argument('proof',type=Path)
    z=a.parse_args()
    save(z.proof/('cad-'+z.joint+'.json'),run(z.working,z.joint,z.proof))

