"""Run the stock 416-part audit and retain its full measured leg cache for timing checks.

The native run function uses its global Hand constructor rather than an argument.
For this single process only, lend it the already loaded and authenticated Working
scene. It uses the original unmodified hinge sweep, pose check and FCL leg solver.
The only geometry-cache change in Working is eviction of old wire BVHs to limit RAM.
All hinge and move checkpoints are created by tools.working_hand.motion.run.
"""
import argparse
from pathlib import Path
import resource
from slim.architecture import motion_audit as A, motion_guard as G
from slim.reach import paths
from tools.working_hand import motion as W
from .common import digest,read,require,write
from .guard import Working
from .native import TABLE,registered_positions,table_at
from .production import plan
from .sweep import vector


def key(a,b,pad):
    return vector(a).tobytes(),vector(b).tobytes(),((pad,) if pad else ())


def pad_for(i,last,meets):
    return (meets[0] if i==0 else None) or (meets[1] if i==last else None)


def capture(hand,work,proof):
    """Keep raw per-leg witnesses and cross-check them against the native operator's files."""
    directory=work/hand.method_sha256[:16]
    mine=dict(method_sha256=hand.method_sha256)
    hinges={}
    for joint in hand.single:
        row=A._stored(directory/f"hinge_{joint}.json",**mine)
        if row is None:
            break
        row.pop("method_sha256")
        hinges[joint]=row
    write(proof/"active.hinges.json",dict(identity=hand.identity,hinges=hinges))
    print("measured hinges",len(hinges),"sha256",digest(proof/"active.hinges.json"),flush=True)
    store=proof/"native.synchronized.json"
    rows={}
    for name,route,poses,meets in A._moves():
        file=directory/("move_"+name.replace(">","_to_")+".json")
        info=A._stored(file,**mine,waypoints_sha256=G._waypoint_sha(route),meets=meets)
        if info is None:
            break
        if info["verdict"]!="clear":
            print("HELD",name,info["cause"],info["reasons"],flush=True)
            rows[name]=dict(guard=info,legs=[])
            continue
        legs=[hand._legs[key(a,b,pad_for(i,len(poses)-2,meets))]
              for i,(a,b) in enumerate(zip(poses,poses[1:]))]
        # JSON serialization in the native writer converts witness pairs to lists.
        require(info["samples"]==sum(t["samples"] for t in legs) and
                info["smallest_sampled_gap"]==A._tight(legs),"native witnesses disagree "+name)
        rows[name]=dict(guard=info,legs=legs)
    write(store,dict(method=hand.method_sha256,scene=hand.scene_sha256,table=TABLE,
        hinge_sha256=digest(proof/"active.hinges.json"),rows=rows))
    print("native routes",len(rows),"sha256",digest(store),"cached directed legs",len(hand._legs),
          "max_rss_kib",resource.getrusage(resource.RUSAGE_SELF).ru_maxrss,flush=True)
    require(len(rows)==44 and len(hinges)==20,"incomplete native audit, use recorded SHA to resume")
    require(all(r["state"]=="clear" for r in hinges.values()) and
            all(t["guard"]["verdict"]=="clear" for t in rows.values()),"native motion hold")


def run(study,scene,proof,work,manifest_sha256,seconds,resume):
    table=table_at(paths.DEFAULT_TABLE,registered_positions(proof))
    print("planned native legs",len(plan(table)),flush=True)
    original=W.Hand
    hand=Working(study,scene,proof,manifest_sha256)
    require(isinstance(hand,original) and type(hand).check is G.Guard.check and
            type(hand).sweep_hinge is G.Guard.sweep_hinge and type(hand)._leg is G.Guard._leg and
            hand._hinges is None and not hand._legs,"guard has changed or was already used")
    folder=work/hand.method_sha256[:16]
    if resume:
        from .synchronized import restore
        restore(hand,proof,resume,work=work)
    else:
        require(not folder.exists() and not (proof/"active.hinges.json").exists()
                and not (proof/"native.synchronized.json").exists(),"nonempty native work, require explicit resume")
    def borrow(path):
        require(Path(path)==Path(scene),"unexpected native scene")
        return hand
    try:
        W.Hand=borrow
        W.run(scene,work,seconds)
    finally:
        W.Hand=original
    capture(hand,work,proof)


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    for name in ("study","scene","proof","work"):
        p.add_argument("--"+name,type=Path,required=True)
    p.add_argument("--manifest-sha256",required=True)
    p.add_argument("--seconds",type=int,default=1500)
    p.add_argument("--resume")
    run(**vars(p.parse_args()))
