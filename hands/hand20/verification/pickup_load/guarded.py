"""Native working-hand guard for commanded paths and measured path chords.

A clear chord result applies only to those interpolants. Report the achieved
trace error and retain all blocked legs. Only a matching production pin and
a completed native hinge set can supply clearance evidence.
"""
from __future__ import annotations
import argparse
from pathlib import Path
import numpy as np
from slim import profile as P
from slim.architecture import motion_guard as G
from tools.working_hand import motion as M
from scene import OUT, GID, BANK, SOURCE, digest, doc, write, check, rss, frozen, inputs


def reduce_path(mat, tol=.075):
    """Linear interpolation in time. Save the measured residual for every ordinate."""
    keep = {0,len(mat)-1}
    stack = [(0,len(mat)-1)]
    residual = 0.
    while stack:
        i,j = stack.pop()
        if j<=i+1:
            continue
        predicted = np.linspace(mat[i],mat[j],j-i+1)
        delta = np.max(abs(mat[i:j+1]-predicted),axis=1)
        peak = float(delta.max())
        if peak>tol:
            k = i+int(delta.argmax())
            keep.add(k)
            stack.extend(((i,k),(k,j)))
        else:
            residual = max(peak,residual)
    return sorted(keep),residual


def to_q(values):
    return dict(zip(P.JOINTS,np.asarray(values).ravel().tolist(),strict=True))


def framepath(key):
    trace=OUT/'traces'/(key+'.npz')
    r=doc(OUT/'screen'/(key+'.json'))
    spec=r['spec']
    tr=spec.get('oblique',spec)['trial']
    check(tr['geometry_id']==GID and r['dynamics_candidate'],'unqualified trial input')
    check(r['manifest_sha256']==doc(OUT/'model.json')['manifest_sha256'] and r['wire_stamp']==BANK,'origin')
    with np.load(trace) as log:
        actual=np.rad2deg(np.vstack((log['q'],log['q_final'])))
        cmd=np.rad2deg(log['controls'][:,:20])
        check(__import__('hashlib').sha256(log['controls'].tobytes()).hexdigest()==r['controls_sha256'],'commands')
    return tr,cmd,actual


def run(hand,key):
    tr,cmd,actual=framepath(key)
    pre=to_q(tr['pre'])
    opening=P.pose('open')
    path=OUT/'paths'/(key+'.json')
    record=dict(geometry_id=GID,wire_stamp=BANK,method=hand.method_sha256,trace=key,
        manifest_sha256=hand._pin['manifest_sha256'],
        trace_sha256=digest(OUT/'traces'/(key+'.npz')),checks={},
        limits='The guard audits the listed linear chords. Actual traces may differ by the reported joint interpolation residual. This is a separate safety screen.')
    def test(name,frames,**meta):
        r=hand.check(frames)
        record['checks'][name]=dict(poses_deg=frames,report=r.as_dict(),**meta)
        write(path,record)
        print(key,name,r.verdict,'legs',len(r.legs),r.reasons,'RSS KiB',rss(),flush=True)
        return r.accepted
    if not test('open_to_pre',[opening,pre]):
        mid={**opening, **{k:pre[k] for k in P.JOINTS if k.startswith('thumb_')}}
        test('staged_to_pre',[opening,mid,pre])
    # The synchronized box controller has one exact breakpoint. For the
    # sphere, fit the nonlinear time law and report the measured error.
    if tr['shape']=='box':
        spec=doc(OUT/'screen'/(key+'.json'))['spec']
        a=np.ravel(tr['pre'])
        b=np.ravel(tr['grip'])
        s=np.repeat(np.clip([spec['f_finger_touch'],spec['f_thumb_touch']],.1,.9),[16,4])
        test('command',[pre,to_q(a+s*(b-a)),to_q(b)],exact_joint_space=True)
    elif tr['shape']=='cylinder':
        test('command',[pre,to_q(tr['grip'])],exact_joint_space=True)
    else:
        ids,err=reduce_path(cmd)
        test('command',[to_q(cmd[i]) for i in ids],steps=ids,max_sample_error_deg=err)
    ids,err=reduce_path(actual)
    limits=np.array([j.limits for j in P.joints()])
    peak=np.maximum(np.maximum(0.,actual-limits[:,1]),limits[:,0]-actual).max(axis=0)
    record['achieved_limit_excess_deg']={k:float(x) for k,x in zip(P.JOINTS,peak) if x>1.e-9}
    if record['achieved_limit_excess_deg']:
        record['achieved_hold']='Achieved joint range exceeds the profile. No clipping or clearance credit.'
    else:
        test('achieved',[to_q(actual[i]) for i in ids],steps=ids,max_sample_error_deg=err)
    write(path,record)


def continuation(hand,key,phase):
    # Only the new leg is required after the already guarded pickup.
    # Release control diverges at 3.30 s. Placement diverges at 4.55 s.
    record=doc(OUT/phase/(key+'.json'))
    row=record['result']
    check(row['wire_stamp']==BANK and row['manifest_sha256']==hand._pin['manifest_sha256'],'provenance')
    trace=OUT/'paths_data'/(key+'.npz')
    with np.load(trace) as f:
        start=f['t'].searchsorted(record['metrics']['start_s'])
        actual=np.rad2deg(np.vstack((f['q'][start:],f['q_final'])))
        commands=np.rad2deg(f['controls'][start:,:20])
        check(__import__('hashlib').sha256(f['controls'].tobytes()).hexdigest()==row['controls_sha256'],'commands')
    ids,err=reduce_path(actual)
    frames=[to_q(actual[i]) for i in ids]
    limits=np.array([j.limits for j in P.joints()])
    peak=np.maximum(np.maximum(0.,actual-limits[:,1]),limits[:,0]-actual).max(axis=0)
    excess={k:float(x) for k,x in zip(P.JOINTS,peak) if x>1e-9}
    cmd=hand.check([to_q(commands[0]),to_q(commands[-1])])
    act=hand.check(frames) if not excess else None
    write(OUT/'paths'/phase/(key+'.json'),dict(phase=phase,trace_sha256=digest(trace),method=hand.method_sha256,
        manifest_sha256=hand._pin['manifest_sha256'],wire_stamp=BANK,
        achieved_limit_excess_deg=excess,start=int(start),steps=ids,max_sample_error_deg=err,
        command=cmd.as_dict(),achieved=act.as_dict() if act else None))
    print(phase,key,cmd.verdict,act.verdict if act else excess,flush=True)


class Hand(M.Hand):
    def _shape_loom(self,b,angle):
        # Keep a bounded memoization cache. Native code still builds all tubes.
        if len(self._tubes)>40:
            self._tubes.clear()
        super()._shape_loom(b,angle)


def exclusions(hand):
    from thumb_refs import TARGETS
    rows={p['name']:p['stl_sha256'] for p in hand.manifest['parts'] if p['name'] in TARGETS}
    check(rows==TARGETS,'T18, T19 or crossing drift')
    picked={n:next(b for b in hand.bodies if n in b.names) for n in TARGETS}
    check(picked['loom_thumb_mcp'].flex=='thumb_cmc','wrong crossing reference')
    report={}
    for n,b in picked.items():
        def peer(a,c):
            return c.names if a is b else a.names if c is b else []
        dropped=[dict(parts=peer(x,y),reason=z) for x,y,z in hand.exempt if peer(x,y)]
        check(all(x['reason']=='wire on its own terminal' for x in dropped),'unexpected exclusion')
        for exc in dropped:
            for other in exc['parts']:
                wire,tap=(n,other) if n.startswith('loom_') else (other,n)
                j=wire.removeprefix('loom_')
                check(tap in ('tap_'+j,'tap_'+P._BY_NAME[j].parent),'nonterminal exclusion')
        fixed=[o.names for o in hand.bodies if b is not o and
               not ((hand._depends(o)|hand._depends(b))-(set(hand.chain[o.link]) & set(hand.chain[b.link])))]
        multi=[peer(x,y) for x,y in hand.pairs if peer(x,y)]
        single=[peer(x,y) for ps in hand.single.values() for x,y in ps if peer(x,y)]
        check(len(multi)+len(single)+len(fixed)+len(dropped)==len(hand.bodies)-1,'pair accounting')
        bare=doc(OUT/'terminals.json')['accounting'][n]
        check(set(bare['exempt'])=={n for exc in dropped for n in exc['parts']},'terminal policy changed')
        check(set(bare['fixed']).issubset({n for group in fixed for n in group}),'fixed relation changed')
        report[n]=dict(sha256=rows[n],moving=b.flex,exempt=dropped,rigidly_related=fixed,
                       single_joint_pair_count=len(single),multi_joint_pair_count=len(multi))
    return report


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('cases',nargs='+')
    parser.add_argument('--phase',choices=['screen','place','drop'],default='screen')
    args=parser.parse_args()
    frozen()
    roots,pins=inputs()
    check(digest(M.INVENTORY)=='71d07a1f01666f4a07bf4c2ec65be07531f3fcea36b0f6877e2bbfc4969b4d00','inventory source')
    check(digest(M.ALLOWLIST)=='51c9f62bbb9c1e419bc4cd48a70728741cf1418ca8ad4c6d9f268b279426f099','production allowlist source')
    pin=M.pinned()
    approved=M.allowlist()
    check(pin['manifest_sha256']==pins['working'] and len(approved['hinges'])==20,'incomplete working hand')
    check(approved['scene_sha256']=='5b63a88b6dd3c76dfe92732b7817c44fc3d0c0e4086afbb5ee78637da8bf73c1','wrong scene')
    check(approved['method_sha256']=='166c4117d7058d1bfa3507548890986188dce09f4821f2969efbd5b555b07a59','wrong method')
    hand=Hand(roots['working'])
    check(hand.scene_sha256==approved['scene_sha256'],'scene')
    check(approved['method_sha256']==hand.method_sha256 and set(approved['hinges'])==set(hand.single),'method')
    hinges=hand.hinges()
    check(hinges==approved['hinges'] and len(hinges)==20 and all(v['state']=='clear' for v in hinges.values()),'hinges')
    write(OUT/'paths'/'method.json',dict(inventory=digest(M.INVENTORY),allowlist=digest(M.ALLOWLIST),
              method=hand.method_sha256,scene=hand.scene_sha256,wire_stamp=BANK,guard_sha256=digest(G.__file__),
              terminal_pairs=exclusions(hand),
              manifest_sha256=pins['working'],parts=len(hand.manifest['parts']),bodies=len(hand.bodies),
              multi=len(hand.pairs),single=sum(map(len,hand.single.values())),hinges=len(hinges)))
    for key in args.cases:
        if args.phase=='screen':
            run(hand,key)
        else:
            continuation(hand,key,args.phase)
