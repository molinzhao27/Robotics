"""Match the tested program to native 416-part measurements without writing native results."""
from pathlib import Path
import argparse
from slim.architecture import motion_audit as A
from .assemble import package
from .common import read,require,write
from .production import checkpoint
from .synchronized import directed,measurements,reversed_leg


def compare(proof,stage,synchronized):
    meta=read(proof/"active.hinges.json")["identity"]
    native,cache=measurements(proof,synchronized,meta)
    require(native["method"]==stage["method"] and native["scene"]==stage["scene"],"foreign motion check")
    coverage={}
    groups={}
    sources={}
    for name,row,poses,meets in A._moves():
        result=native["rows"][name]
        registered=stage["routes"][name.replace("contact_","pinch_")]
        require(registered["waypoints_deg"]==poses and registered["standard"],"changed row "+name)
        for i,(x,y,entry) in enumerate(zip(poses[:-1],poses[1:],registered["legs"],strict=True)):
            edge=entry["edge"]
            expected=(meets[0] if i==0 else None) or (meets[1] if i==len(poses)-2 else None)
            require(entry["pad"]==expected,"different pad permission "+name)
            require(result["legs"][i]==cache[directed(x,y,expected)],"unmeasured native leg "+name)
            group=stage["edges"][edge]["group"]
            if group not in groups:
                groups[group]=read(checkpoint(proof,group))["checks"]
            doc=groups[group][edge]
            a,b=(y,x) if entry["reverse"] else (x,y)
            require((a,b)==(doc["q0"],doc["q1"]) and doc["passed"] is True and
                    doc["identifier"]==entry["evidence"] and doc["pad"]==expected,"wrong timed vector "+edge)
            key=directed(a,b,expected)
            backward=key not in cache
            leg=reversed_leg(cache[directed(b,a,expected)]) if backward else cache[key]
            require(leg==doc["synchronized"]["legs"][0],"different synchronized evidence "+edge)
            sources[edge]="reversed native" if backward else "native"
        guard=result["guard"]
        coverage[name]=dict(angles_sha256=guard["waypoints_sha256"],samples=guard["samples"],legs=registered["legs"])
    require(len(coverage)==44 and len(sources)==38,"incomplete native coverage")
    return dict(method_sha256=stage["method"],scene=stage["scene"],synchronized_sha256=synchronized,
        operator="tools.working_hand.motion.run",writer="tools.working_hand.motion.write",
        rule="Native checkpoints and their measured legs match the installed allowlist. "
             "The timing pass uses the same closed segments. Where only the other direction "
             "was measured, the saved sample fraction is 1 minus t.",
        directed_measurements=len(cache),edge_sources=sources,movements=coverage)


if __name__=="__main__":
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--proof",type=Path,required=True)
    cli.add_argument("--hinge",required=True)
    cli.add_argument("--synchronized",required=True)
    args=cli.parse_args()
    stage,profile=package(args.proof,args.hinge)
    trace=compare(args.proof,stage,args.synchronized)
    write(args.proof/"native_replay.json",trace)
    write(args.proof/"program256.json",stage)
    write(args.proof/"profile.overlay.json",profile)
    print(stage["summary"],trace["directed_measurements"],"native directed measurements")
