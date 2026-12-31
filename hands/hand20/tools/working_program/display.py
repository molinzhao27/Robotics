"""Retain the display pose, but settle its thumb before the final finger motion.

The original synchronized presentation is still measured. When the thumb lags
on its last segment the index cup touches the pad. The alternate staging below
changes only a display intermediate. No native waypoint or profile pose changes.
"""
from pathlib import Path
import argparse
import resource
import time
from .common import digest,read,require,write
from .graph import expected_pad
from .sweep import Sweep

ORIGINAL="84257813daa0d7c4399ff24659337e9807b23c29ea0ce258b4df57fe62f7b950"
ENTRY="ready_ok"
EXTRA=[n+">"+ENTRY for n in ("neutral","open","personal","rest")]
TERMINAL=ENTRY+">round_ok"
BATCH=[TERMINAL,*EXTRA]


def positions(q):
    held=q["near_ok"].copy()
    held.update({j:v for j,v in q["round_ok"].items() if j.startswith("thumb_")})
    require(len(held)==20 and held!=q["round_ok"] and held!=q["near_ok"],"wrong display staging")
    return q|{ENTRY:held}


def original(proof,q):
    path=proof/"active.viewer.json"
    require(digest(path)==ORIGINAL,"wrong original display evidence")
    row=read(path)["checks"]["near_ok>round_ok"]
    hit=row["signed"]["-1"]["stages"][1]["contact"]
    require(row["q0"]==q["near_ok"] and row["q1"]==q["round_ok"] and row["pad"]=="index" and
            row["synchronized"]["accepted"] is True and row["hard_target"]["state"]=="clear" and
            row["passed"] is False and hit["gap_mm"]==0 and hit["t"]==1. and
            set(hit["pair"])=={"plate_index_dip_cup","thumb_ip_pad"},"lost negative timing control")
    return row


def run(study,scene,proof,manifest_sha256,hinge,synchronized,resume):
    from .native import registered_positions
    from .guard import Working
    from .synchronized import restore
    q=positions(registered_positions(proof))
    original(proof,q)
    h=Working(study,scene,proof,manifest_sha256)
    h.bind_hinges(proof/"active.hinges.json",hinge)
    restore(h,proof,synchronized)
    sweep=Sweep(h)
    path=proof/"active.display.json"
    doc=dict(batch="display",scene=h.scene_sha256,method=h.method_sha256,hinge_sha256=hinge,
             checks={},controls={},original_sha256=ORIGINAL,display_sha256=digest(__file__))
    if resume:
        require(digest(path)==resume,"changed display checkpoint")
        prev=read(path)
        require(all(doc[k]==prev[k] for k in doc if k not in ("checks","controls")),"foreign display data")
        doc=prev
    else:
        require(not path.exists(),"display checkpoint already exists")
    if TERMINAL not in doc["controls"]:
        rec=h.check([q[ENTRY],q["round_ok"]]).as_dict()
        doc["controls"][TERMINAL]=dict(q0=q[ENTRY],q1=q["round_ok"],guard=rec)
        write(path,doc)
        require(rec["verdict"]=="blocked" and rec["cause"]=="below_target","lost no-permission control")
        print("display no permission",rec["verdict"],rec["reasons"],flush=True)
    for key in BATCH:
        a,b=key.split(">")
        if key in doc["checks"]:
            require(doc["checks"][key]["passed"],"held display leg "+key)
            continue
        t=time.monotonic()
        row=sweep.leg(q[a],q[b],expected_pad(b))
        doc["checks"][key]=row
        write(path,doc)
        print(key,row["passed"],row["synchronized"]["reasons"],
              {k:[v["state"] for v in s["stages"]] for k,s in row["signed"].items()},
              round(time.monotonic()-t,2),"s",digest(path),flush=True)
        require(row["passed"],"held display leg "+key)
    print("display",digest(path),"max_rss_kib",resource.getrusage(resource.RUSAGE_SELF).ru_maxrss,flush=True)


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    for name in ("study","scene","proof"):
        p.add_argument("--"+name,type=Path,required=True)
    for name in ("manifest-sha256","hinge","synchronized"):
        p.add_argument("--"+name,required=True)
    p.add_argument("--resume")
    run(**vars(p.parse_args()))
