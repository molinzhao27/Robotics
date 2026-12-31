"""Local stability of the palm witness when changing discretisation or removing one sheet."""
import argparse
import numpy as np
from pathlib import Path
from core import (
    OP, P, RAD, curves, dist, identity, move, require, save, shapes, tube_axis
)
from trial import assess, solve, taps
from cad import E, overlap, place, valid
from slim.tests.test_moving_wire_cad import _inspect_edges
from shoe import shoes
from exterior import Local
from slim import palm


def check(root):
    n=OP
    q=85.
    T=P.drive_frame(n,{n:q})
    scene=Local(root)
    key='palm_frame'
    mesh=scene.mesh(key)
    body=palm._frame(palm.fixings())
    require(valid(body) and abs(body.Volume(1.e-6)/scene.parts[key]['volume_mm3']-1)<.0002,'palm')
    all_sheets=shoes(n,q)
    results=[]
    for count,label,ids in [(87,'free',[]),(87,'both',[0,1]),(44,'parent only',[0]),(44,'child only',[1])]:
        g=[all_sheets[j] for j in ids]
        x,free=solve(n,q,{},nodes=count,iterations=750)
        w,pre=solve(n,q,{},nodes=count,extra=[o.backing() for o in g],seed=x,iterations=750)
        y,z=solve(n,q,{},nodes=count,extra=g,seed=w,iterations=750)
        v=assess(n,q,y,z,{},extra=g,loc=taps(root,n))
        v.update(press=label,nodes=count,initial_residual=free,placement_residual=pre)
        axes=move(curves(y,sag=2.e-6),T)
        gap,i=min((dist(tube_axis([pts]),mesh)-RAD,k) for k,pts in enumerate(axes))
        w=shapes._tails(y)[i]
        wire=place(E.wire(w,moving=True),T)
        path=place(E.wire_path(w,moving=True)[0],T)
        inspected=_inspect_edges(path,tail_len=shapes.END)
        require(valid(wire) and inspected['tail_is_straight'] and inspected['max_g1_jump_deg']<.05,'CAD')
        direct=path.distance(body)-RAD
        common=overlap(wire,body) if direct<-.00001 else None
        v.update(lane=i+1,palm_STL_mm=gap,palm_CAD_mm=direct,palm_common=common)
        print(label,count,q,free,pre,z,'planes',np.round(v['plane_mm'],4),'R',round(v['minimum_R_mm'],4),'CAD',direct,flush=True)
        results.append(v)
    return dict(source=identity(),mesh_sha256=scene.parts[key]['stl_sha256'],comparisons=results)


if __name__=='__main__':
    a=argparse.ArgumentParser()
    a.add_argument('working',type=Path)
    a.add_argument('result',type=Path)
    z=a.parse_args()
    save(z.result,check(z.working))

