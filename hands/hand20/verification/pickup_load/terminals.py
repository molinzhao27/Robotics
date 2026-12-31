"""Audit the native motion exclusion policy for the three changed reference parts.

This is topology accounting against the actual 412 parent, not a motion test.
The 416 path audit runs the native guard on the real moving meshes separately.
"""
import os
from pathlib import Path
from collections import Counter
from slim import profile as P
from slim.architecture import motion_guard as G
from tools.working_hand import core
from scene import OUT, BANK, check, digest, frozen, write
from thumb_refs import PARENT, STEP, TARGETS


def topology(m):
    chain={'palm':()}
    for j in P.joints():
        chain[j.name]=(*chain[j.parent],j.name)
    keys={}
    for p in m['parts']:
        name=p['name']
        if p['meta'].get('role')=='loom':
            end=name.removeprefix('loom_')
            carrier=P._BY_NAME[end].parent if end in P.JOINTS else 'palm'
            flex=carrier if carrier!='palm' else None
            link=P._BY_NAME[carrier].parent if flex else 'palm'
            key=(link,'loom',end)
        else:
            flex=None
            key=(p['link'],*G._cluster(name,p['meta'],p['group']))
        keys[name]=G._Body(key,[name],None,None,flex)
    check(len(keys)==len(m['parts'])==412,'bare identity')
    results={}
    for name in TARGETS:
        target=keys[name]
        fixed,exempt,single,multi=[],{},Counter(),[]
        for other,b in keys.items():
            if other==name:
                continue
            free=set(chain[target.link])^set(chain[b.link])
            free.update({target.flex,b.flex}-{None})
            if not free:
                fixed.append(other)
                continue
            why=G.Guard._exempt(target,b)
            if why:
                check(why=='wire on its own terminal','unexpected exemption')
                wire,tap=(name,other) if name.startswith('loom_') else (other,name)
                j=wire.removeprefix('loom_')
                check(wire.startswith('loom_') and tap in {'tap_'+j,'tap_'+P._BY_NAME[j].parent},'nonterminal')
                exempt[other]=why
            elif len(free)==1:
                single[free.pop()]+=1
            else:
                multi.append(other)
        check(len(fixed)+len(multi)+len(exempt)+sum(single.values())==411,'incomplete pair accounting')
        results[name]=dict(fixed=sorted(fixed),exempt=exempt,one_joint=dict(sorted(single.items())),
                          multiple_joints=len(multi),flex=target.flex,carrier=target.link)
    return results


if __name__=='__main__':
    frozen()
    root=Path(os.environ['R120_BARE'])
    m=core._parent(root,'mechanism',PARENT,'neutral')
    check(digest(root/'assembly.step')==STEP,'bare STEP')
    check({p['name']:digest(root/p['stl']) for p in m['parts'] if p['name'] in TARGETS}==TARGETS,'mesh bytes')
    rows=topology(m)
    for n,x in rows.items():
        print(n,'fixed',len(x['fixed']),'own terminals',list(x['exempt']),'tested separately',
              sum(x['one_joint'].values()),x['multiple_joints'])
    write(OUT/'terminals.json',dict(bare_manifest_sha256=PARENT,assembly_step_sha256=STEP,
          targets=TARGETS,wire_stamp=BANK,guard_sha256=digest(G.__file__),parts=412,peers_per_part=411,
          accounting=rows,note='Native pair eligibility per bare part, before body clustering. No clearance credit.'))
