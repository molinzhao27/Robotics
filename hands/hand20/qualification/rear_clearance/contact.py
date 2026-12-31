"""Recheck isolated-corner vs program contacts with real bodies, not their proxies."""
import argparse
import numpy as np
from pathlib import Path
import fcl
from core import (
    MANIFEST, OP, P, R, RAD, curves, dist, identity, move, poses, require, save, shapes,
    tube_axis
)
from shoe import caught
from cad import E, overlap, place, valid
from exterior import Local
from slim import palm,links


def check(root,n):
    loc=Local(root)
    if n==OP:
        key='palm_frame'
        body=palm._frame(palm.fixings())
        cases=[('isolated',P.pose({n:85.})),('pinch_little',P.pose('pinch_little'))]
    else:
        key='index_mcp_link'
        body=links.phalanx('index_mcp','index_pip')[0].shape
        cases=[('isolated',P.pose({n:-7.})),min(poses(),key=lambda v:v[1][n])]
    r=loc.parts[key]
    vol=body.Volume(1.e-6)
    require(valid(body) and abs(vol/r['volume_mm3']-1)<.0002,'body identity')
    results=[]
    for label,p in cases:
        q=p[n]
        D=P.delta(p)[r['link']]
        mesh=loc.mesh(key)
        mesh.setTransform(fcl.Transform(D[:3,:3],D[:3,3]))
        cad=place(body,D)
        T=P.drive_frame(n,p)
        for mode in ('bank','held'):
            if mode=='held':
                x,entry=caught(n,q,{})
                require(entry['converged'] and entry['placement_converged'],'hold')
            else:
                x=shapes.crossing(n,q)
            lines=move(curves(x,sag=2.e-6),T)
            gaps=[dist(tube_axis([v]),mesh)-RAD for v in lines]
            i=int(np.argmin(gaps))
            _,near=dist(tube_axis([lines[i]]),mesh,True)
            orig=(near[0]-T[:3,3])@T[:3,:3]
            child=R._relative(n,q)
            end=(orig-child[:3,3])@child[:3,:3]
            w=shapes._tails(x)[i]
            path=place(E.wire_path(w,moving=True)[0],T)
            tube=place(E.wire(w,moving=True),T)
            gap=path.distance(cad)-RAD
            require(valid(tube),'pipe')
            hit=overlap(tube,cad) if gap<-.00001 else None
            row=dict(label=label,q=q,mode=mode,broad_warnings=P.motion_warnings(p),
                     mesh_closest_lane=i+1,mesh_signed_mm=gaps[i],axis_and_mesh_xyz=near,
                     axis_point_plane_reserves_mm=[v[0]-RAD-R.OUTER_X for v in [orig,end]],
                     CAD_center_distance_less_radius_mm=gap,intersection=hit)
            print(n,q,label,mode,i+1,gaps[i],gap,hit,row['broad_warnings'],flush=True)
            results.append(row)
    return dict(source=identity(),manifest_sha256=MANIFEST,body=key,volume_mm3=vol,
                production_volume_mm3=r['volume_mm3'],registered_STL_sha256=r['stl_sha256'],
                notes='Signed clearances are path distance minus radius, not penetration depth when the axis crosses a surface. Selected lane per mesh.',
                tests=results)


if __name__=='__main__':
    a=argparse.ArgumentParser()
    a.add_argument('working',type=Path)
    a.add_argument('joint',choices=['middle_spread',OP])
    a.add_argument('result',type=Path)
    z=a.parse_args()
    save(z.result,check(z.working,z.joint))

