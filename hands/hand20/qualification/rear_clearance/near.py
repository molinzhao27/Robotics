"""Local checks of the complete candidate spans in isolated configurations."""
import argparse
from pathlib import Path
from core import (
    MANIFEST, NAMES, P, R, curves, identity, load, move, require, save, shapes
)
from trial import solve, stations, taps
from shoe import caught
from exterior import Local


def verify(root,folder,n):
    loc=Local(root)
    info=load(folder/('trial-'+n+'.json'))
    src=identity()
    require(info['source']==src,'mismatched trial')
    choice=info['initial'][info['best_index']]['case']
    results=[]
    for q in stations(n):
        p=P.pose({n:q},check_limits=True)
        T=P.drive_frame(n,p)
        x,z=solve(n,q,choice)
        require(z<=R.MAX_RESIDUAL,'unsettled candidate')
        held,check=caught(n,q,{},taps(root,n))
        require(check['converged'] and check['placement_converged'],'unsettled hold')
        for mode,coords in [('bank',shapes.crossing(n,q)),('slot',x),('held',held)]:
            w=move(curves(coords),T)
            record=dict(q=q,mode=mode)
            for k,fn in [('rigid',loc.rigid),('loom',loc.wires_near)]:
                gap,key,raw=fn(w,n,p)
                record[k]=dict(other=key,raw_mm=raw,with_allowances_mm=gap)
            results.append(record)
    print(n,[(k,min(x[k]['with_allowances_mm'] for x in results)) for k in ['rigid','loom']])
    return dict(source=src,manifest_sha256=MANIFEST,span=n,slot_case=choice,stations=results,
                scope='Full wire per selected station in isolated configurations. Own two terminals and same-bundle neighbors separate. No added hardware in production scene.')


if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('working',type=Path)
    p.add_argument('joint',choices=NAMES)
    p.add_argument('proof',type=Path)
    a=p.parse_args()
    save(a.proof/('near-'+a.joint+'.json'),verify(a.working,a.proof,a.joint))

