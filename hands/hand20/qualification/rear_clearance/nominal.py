"""Existing moving wires, both endpoints and the terminal surfaces the standard guard omits."""
import argparse
import numpy as np
from pathlib import Path
from core import (
    G, MANIFEST, NAMES, OD, P, R, RAD, SAG, curves, dist, foil, grid, identity, local,
    other, pair, plane, poses, require, save, scene, seat, shapes, take, tube_axis
)


def run(root):
    data=dict(source=identity(),manifest_sha256=MANIFEST,sag_mm=SAG,arms={})
    rows=scene(root)
    commands=poses()
    data['unique_snapshots']=len(commands)
    data['sign']='Positive is clearance. A small negative at a nominally seated point is recorded.'
    fitted=object.__new__(G.Guard)
    fitted.J=P._BY_NAME
    fitted._od=OD
    actual=shapes.world()
    for n in NAMES:
        name='loom_'+other(n)
        row=rows[name]
        require(row['meta']['crosses']==n and row['meta']['wire_od_mm']==OD,'nominal loom')
        T=np.asarray(row['world_from_stl'])
        require(np.max(abs(T-P.frames()[row['link']]))<1.e-6,'mesh placement')
        fitted.parts={name:(row['link'],G._stl(root/row['stl'],row['stl_sha256']) @ T[:3,:3].T+T[:3,3])}
        fitted._loom_fits(name,actual[name])
        fitted.parts.clear()
        qs=grid(n,commands)
        taps={end:rows['tap_'+end] for end in (n,other(n))}
        stls={end:seat(root,r) for end,r in taps.items()}
        worst={}
        station_touch={k:0 for k in taps}
        for angle in qs:
            q=float(angle)
            x=shapes.crossing(n,q)
            lines=curves(x)
            g,pair_ids=pair(lines)
            take(worst,'jackets',g,q=q,lanes=pair_ids)
            for key,lines0 in [(n,lines),(other(n),local(lines,R._relative(n,q)))]:
                prefix='parent' if key==n else 'child'
                m,k,xyz=plane(lines0)
                take(worst,prefix+'_plane',m,q=q,lane=k,xyz=xyz,radial_mm=np.linalg.norm(xyz[1:]))
                g,pts=dist(tube_axis(lines0),stls[key],True)
                take(worst,prefix+'_tap',g-RAD,q=q,axis_xyz=pts[0],tap_xyz=pts[1])
                station_touch[key]+=int(g-RAD < -SAG)
                for i,p in enumerate(lines0):
                    gaps=foil(p)
                    j=gaps.argmin()
                    take(worst,prefix+'_foil',gaps[j],q=q,lane=i+1,xyz=p[j])
        best=worst['jackets']
        fine=curves(shapes.crossing(n,best['q']),2.e-6)
        g,ids=pair(fine)
        worst['rechecked_pair']=dict(mm=g,lanes=ids,q=best['q'],sag_per_path_mm=2.e-6)
        qlo,qhi=P._BY_NAME[n].limits
        lohi={}
        for q in (qlo,qhi):
            x=shapes.crossing(n,q)
            T=R._relative(n,q)
            y=(x-T[:3,3])@T[:3,:3]
            lohi[str(q)]=dict(row_start_mm=x[:,0],arrival_mm=y[:,-1],
                              local_axes_dot=T[0,0],incoming_direction_in_start=R.heading(R.route(n).enter)@T[:3,:3].T)
        data['arms'][n]=dict(samples=len(qs),limits_deg=[qlo,qhi],loom_sha256=row['stl_sha256'],
                             tap_sha256={k:r['stl_sha256'] for k,r in taps.items()},registration=True,
                             stations_below_minus_sag=station_touch,minima=worst,extremes=lohi)
        print(n,len(qs),{k:round(v['mm'],7) for k,v in worst.items()},flush=True)
    return data


if __name__=='__main__':
    a=argparse.ArgumentParser()
    a.add_argument('working',type=Path)
    a.add_argument('result',type=Path)
    z=a.parse_args()
    save(z.result,run(z.working))

