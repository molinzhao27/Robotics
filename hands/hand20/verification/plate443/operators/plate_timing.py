"""Per-leg ±10% plate check using the production timing and native FCL operators.

No results or hinge measurements from any other assembly are imported. The
immutable native Plate audit supplies only the synchronized portion of each
leg. The signed stress and no-permission controls run on the actual Plate.
"""
import argparse
from pathlib import Path
import time
import numpy as np
from slim import profile as P
from slim.architecture import motion_audit as A, motion_guard as G, motion_sources
from slim.reach import paths
from tools.working_program.common import HERE,digest,fingerprint,read,require,verify,write
from tools.working_program.evidence import clear
from tools.working_program.graph import expected_pad
from tools.working_program.native import registered_positions,leg_names,node,table_at
from tools.working_program.sweep import Sweep,vector
from tools.working_program.synchronized import directed,reversed_leg
from plate_native import METHOD,PIN,TABLE,load,rss,inherited

NATIVE="e3f1cbade53a02291f9b598f53d9a43d6bf6af6d659d4eec63ad0b3db707bf28"
SOFTWARE={
    "active.py":"0e082fb6f2dbe65c2eac2ff76398b5cceb3c4409281385ec3836f19ea727e6b3",
    "common.py":"bfc7b5be120a98c15a1ae0dcc71113febe327fce8cf1c5b9a73142f628426b4e",
    "export_check.py":"57892753b3d13cb5d0f7b8439e9151673175ac92155dcb02bd828cc45a955938",
    "graph.py":"16c9ba5f5098a0d69b844349d55d78cfb9ef6c4318d873b5d35919f01982bd79",
    "sweep.py":"c6c45e771f0f74d571366d76c9874cad6d93adbf46e18ec291eb73649a1373ba",
    "synchronized.py":"efc8194fbb3625e6db927650fc9f4a788beb843c9c26a755823eb4ac5c4ffde3",
    "evidence.py":"36344ac74799f042ebaa45c4fc66af332dd9c3983f0ab27e4774a75c18e6beca",
    "native.py":"cd0a93305e775cd771bac740dfd8f7b7f0951ff5260a6f78206e60c5ae7aece5",
    "production_files.py":"c875124a7558584865e923ec7d01e7bb1a15e912621e8bac187ac9679929c8a3",
}


def verify_code():
    verify(HERE,SOFTWARE)
    require(digest(Path(__file__).with_name("plate_native.py"))==NATIVE,"unexpected native operator")
    require(G.NEED==dict(rigid=.4,hinge=.2,loom=.1,loom_hinge=.02,pads=0.) and
            G.PLATE_CURL_GAP==2.2 and G.RATE_MARGIN==1.25 and G.SCREEN_STEP==1. and G.MESH==.025 and
            G.FEED_MESH==.06 and G.LOOM_MESH==.015 and G.MAX_SAMPLES==4000,"different guard settings")


def measure_keys(native,installed):
    """Bind every direction and pad permission to the actual installed native evidence."""
    require(native["operator_sha256"]==NATIVE and native["native_clear"]==native["native_total"]==44 and
            native["identity"]["method"]==installed["method_sha256"]==METHOD and
            native["identity"]["scene"]==installed["scene_sha256"] and
            native["identity"]["inventory_sha256"]==installed["inventory_sha256"]==PIN and
            installed["parts"]==native["identity"]["part_count"]==443 and
            installed["required_gap_mm"]==G.NEED and installed["evidence"]==G.EVIDENCE and
            installed["not_checked"]==list(G.LIMITS),"foreign proof")
    require(installed["hinges"]==native["hinges"] and set(native["hinges"])==set(P.JOINTS),"missing hinge")
    for rec in native["hinges"].values():
        clear(rec)
        require(rec["method_sha256"]==METHOD,"stale hinge method")
    require(list(native["rows"])==list(installed["moves"])==[m[0] for m in A._moves()],"move order or coverage")
    cache={}
    for name,row,poses,meets in A._moves():
        rec=native["rows"][name]
        legs=rec["legs"]
        require(len(legs)==len(poses)-1 and rec["guard"]==installed["moves"][name]==dict(
            verdict="clear",cause=None,reasons=[],method_sha256=METHOD,meets=meets,
            waypoints_sha256=G._waypoint_sha(row),smallest_sampled_gap=A._tight(legs),
            samples=sum(t["samples"] for t in legs)),"native witnesses differ "+name)
        for i,(a,b,leg) in enumerate(zip(poses[:-1],poses[1:],legs,strict=True)):
            clear(leg)
            pad=(meets[0] if not i else None) or (meets[1] if i==len(legs)-1 else None)
            key=directed(a,b,pad)
            require(cache.setdefault(key,leg)==leg,"contradictory measured legs")
    count=len(cache)
    for (a,b,pad),leg in list(cache.items()):
        if (b,a,pad) not in cache:
            cache[b,a,pad]=reversed_leg(leg)
    require(count==native["directed_legs"]==58 and len(cache)==76,"unexpected leg coverage")
    return cache


def restore(hand,meta,work,previous,save):
    original=read(save/"native443.json")
    directory=work/METHOD[:16]
    for n in ("readback.json","native443.json","checked_inputs.json"):
        require(digest(save/n)==digest(previous/n),"evidence mismatch "+n)
    inputs=read(save/"checked_inputs.json")
    require(original["identity"]==inputs["identity"]==meta and original["cache_parity"]==inputs["parity"]
            and inputs["parity"]["identical"] and inputs["parity"]["tube_cache"]["releases"]>0
            and original["retained"]==inputs["retained"]==inherited(directory),"wrong previous audit")
    checksums=original["checkpoint_sha256"]
    require(set(checksums)=={f.name for f in directory.glob("*.json")} and len(checksums)==64,"incomplete checkpoints")
    verify(directory,checksums)
    installed=G.allowlist()
    rd=read(save/"readback.json")
    require(rd["method"]==hand.method_sha256==METHOD and rd["scene"]==hand.scene_sha256 and
            rd["allowlist_file_sha256"]==digest(G.ALLOWLIST) and rd["phase"]=="readback" and
            rd["readbacks"]==88 and rd["clear"]==44 and rd["hinges"]==20 and rd["motor_approval"] is False
            and hand.hinges()==installed["hinges"] and not hand._legs,"wrong reader or cache")
    saved=measure_keys(original,installed)
    hand._legs.update(saved)
    print("Restored 58 measured directions plus 18 exact reversals from the native Plate.",flush=True)
    return original,saved


def schedule(hand,check):
    # Reconstruct coverage independently from all joint chains, including flex.
    # Re-timing cannot change a single-clock path relative to itself.
    finger,thumb=set(P.JOINTS[:16]),set(P.JOINTS[16:])
    require(all(n.startswith("thumb_") for n in thumb) and len(finger)==16,"unexpected clocks")
    mixed=[]
    for a,b in hand.pairs:
        deps=set(hand.chain[a.link])|set(hand.chain[b.link])|{c.flex for c in (a,b) if c.flex}
        require(deps and deps<=finger|thumb,"unidentified motion")
        if deps & finger and deps & thumb:
            mixed.append((a,b))
    require([(id(x),id(y)) for x,y in mixed]==[(id(x),id(y)) for x,y in check.mixed],"mixed pair mismatch")
    def names(pairs):
        return fingerprint([[a.names,b.names] for a,b in pairs])
    return dict(mixed=len(mixed),mixed_with_loom=sum(bool(x.loom or y.loom) for x,y in mixed),
        unchanged_one_clock=len(hand.pairs)-len(mixed),mixed_sha256=names(mixed),
        multi_sha256=names(hand.pairs),hinge_pairs_sha256={j:names(p) for j,p in hand.single.items()},
        exempt_sha256=fingerprint([[a.names,b.names,why] for a,b,why in hand.exempt]))


def compose(table,edges,q):
    routes={}
    for row in table["paths"]:
        names=[node(t["name"]) for t in row["waypoints"]]
        keys=[]
        for i,(a,b) in enumerate(zip(names,names[1:])):
            key=a+">"+b
            back=key not in edges
            if back:
                key=b+">"+a
            rec=edges[key]
            pad=(expected_pad(a) if i==0 else None) or (expected_pad(b) if i==len(names)-2 else None)
            require(rec["pad"]==pad and [rec["q0"],rec["q1"]][::-1 if back else 1]==[q[a],q[b]],
                    "uncovered pad, direction or waypoint "+row["id"])
            keys.append(dict(edge=key,reverse=back,pad=pad))
        routes[row["id"]]=dict(waypoints_sha256=G._waypoint_sha(row),legs=keys,
            clear_both_signs_and_reverse=all(edges[k["edge"]]["passed"] for k in keys))
    return routes


def negative_cases(q):
    for s in ("","+fan"):
        for src in ("open","personal","rest"):
            a="personal" if src=="personal" else src+s
            b="fist"+s
            yield a+">"+b,q[a],q[b],"contact"
        for digit in ("index","middle","ring","little"):
            a,b="near_"+digit+s,"pinch_"+digit+s
            yield a+">"+b,q[a],q[b],"below_target"


def run(scene,proof,previous,work,save):
    start=time.monotonic()
    verify_code()
    hand,meta=load(scene,proof,previous)
    record,cache=restore(hand,meta,work,previous,save)
    q=registered_positions(proof)
    table=table_at(paths.DEFAULT_TABLE,q)
    plan=leg_names(table)
    require(len(plan)==38,"wrong table")
    check=Sweep(hand)
    pairs=schedule(hand,check)
    print("Plate mixed-clock coverage",pairs["mixed"],"including",pairs["mixed_with_loom"],"wire pairs",flush=True)
    out=save/"signed443.json"
    require(not out.exists(),"existing timing checkpoint")
    edges={}
    negatives={}
    doc=dict(schema="hand20.plate.timing.v1",method=METHOD,scene=meta["scene"],native_sha256=digest(save/"native443.json"),
             inventory_sha256=PIN,allowlist_file_sha256=digest(G.ALLOWLIST),waypoints_sha256=TABLE,
             operator_sha256=digest(__file__),software_sha256=SOFTWARE,pairs=pairs,edges=edges,
             negative_controls=negatives,motor_approval=False,percent=10,signs=[-1,1],
             scope="Two specified thumb/fingers offsets on each leg with synchronized knots. Exact reverse swaps signs.",
             evidence=G.EVIDENCE,complete=False)
    for key in plan:
        t=time.monotonic()
        a,b=key.split(">")
        pad=expected_pad(b)
        require(not expected_pad(a) and directed(q[a],q[b],pad) in cache,"no matching Plate leg "+key)
        row=check.leg(q[a],q[b],pad)
        require(len(hand._legs)==len(cache) and row["synchronized"]["legs"][0]==cache[directed(q[a],q[b],pad)],
                "unexpected synchronized computation")
        edges[key]=row
        write(out,doc,indent=None)
        print("signed",key,row["passed"],round(time.monotonic()-t,2),"s",flush=True)
    doc["routes"]=compose(table,edges,q)
    for key,a,b,cause in negative_cases(q):
        require(directed(a,b,None) not in hand._legs,"negative is already present")
        rep=hand.check([a,b]).as_dict()
        negatives[key]=dict(q0=a,q1=b,guard=rep,expected_cause=cause)
        write(out,doc,indent=None)
        print("control",key,rep["verdict"],rep["cause"],flush=True)
    n=sum(r["clear_both_signs_and_reverse"] for r in doc["routes"].values())
    doc.update(complete=True,signed_clear=n,oriented_signs=4*n,peak_rss_kib=rss(),tube_cache=hand._tubes.stats(),
               elapsed_seconds=round(time.monotonic()-start,2))
    write(out,doc,indent=None)
    print("signed Plate",n,"of 44, peak KiB",rss(),"sha256",digest(out),flush=True)
    require(n==44 and len(negatives)==14 and all(r["guard"]["verdict"]=="blocked"
            and r["guard"]["cause"]==r["expected_cause"] for r in negatives.values()),"hold for timing or control")
    from plate_verify import validate
    validate(scene,proof,save)


if __name__=="__main__":
    cli=argparse.ArgumentParser()
    for k in ("scene","proof","previous","work","save"):
        cli.add_argument("--"+k,type=Path,required=True)
    run(**vars(cli.parse_args()))
