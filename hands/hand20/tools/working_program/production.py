"""Single-stream, checkpointed R120 playback guard on the complete neutral reconstruction."""
from pathlib import Path
import argparse
import resource
import time
from .native import preflight, registered_positions, table_at, leg_names
from .common import digest,read,require,write
from .graph import expected_pad
from .guard import Working
from .sweep import Sweep

BATCHES={
    "viewer":["neutral>open","open>near_ok","neutral>near_ok","near_ok>round_ok"],
    "closure":["neutral>fold","fold>fist","open>fold","personal>fold","rest>fold"],
    "natural":["open>rest","open>personal","open>hero","rest>hero","open>spread","personal>near_ok","rest>near_ok"],
    "fan":["personal>open+fan","open+fan>rest+fan","rest>rest+fan","open+fan>fold+fan",
           "personal>fold+fan","rest+fan>fold+fan","fold+fan>fist+fan"],
    "block":["open>block_pre","block_pre>block_grip"],
}
for label,s in (("contacts",""),("contact_fan","+fan")):
    BATCHES[label]=[key for d in ("index","middle","ring","little") for key in
        (f"near_{d}{s}>pinch_{d}{s}",f"pregrasp_{d}{s}>near_{d}{s}",f"open{s}>pregrasp_{d}{s}")]
CONTROLS={
    "viewer":["near_ok>round_ok"],
    "closure":["neutral>fist","open>fist","personal>fist","rest>fist"],
    "fan":["open+fan>fist+fan","personal>fist+fan","rest+fan>fist+fan"],
    "contacts":["near_"+n+">pinch_"+n for n in ("index","middle","ring","little")],
}


def undirected(k):
    return tuple(sorted(k.split(">")))


def plan(table):
    standard=leg_names(table)
    tasks=[e for v in BATCHES.values() for e in v]
    require(len(tasks)==len(set(map(undirected,tasks))),"repeated edge")
    missing=set(map(undirected,standard))-set(map(undirected,tasks))
    require(not missing,"missing native legs "+str(missing))
    return set(map(undirected,standard))


def checkpoint(proof,batch):
    return proof/("active."+batch+".json")


def execute(h, proof, q, check, batch, hinge, resume=None):
    path=checkpoint(proof,batch)
    doc=dict(batch=batch,scene=h.scene_sha256,method=h.method_sha256,
             hinge_sha256=hinge,checks={},controls={})
    if resume:
        require(digest(path)==resume,"changed checkpoint")
        prev=read(path)
        require(all(doc[k]==prev[k] for k in ("batch","scene","method","hinge_sha256")),"stale checkpoint")
        doc=prev
    else:
        require(not path.exists(),"checkpoint exists, explicit resume SHA required")
    for key in CONTROLS.get(batch,()):
        a,b=key.split(">")
        if key in doc["controls"]:
            continue
        rec=h.check([q[a],q[b]]).as_dict()
        doc["controls"][key]=dict(q0=q[a],q1=q[b],guard=rec)
        write(path,doc)
        print(batch,"control",key,rec["verdict"],rec["reasons"],flush=True)
    for key in BATCHES[batch]:
        a,b=key.split(">")
        meet=expected_pad(b)
        if key in doc["checks"]:
            old=doc["checks"][key]
            require(old["q0"]==q[a] and old["q1"]==q[b] and old["pad"]==meet,"stale edge")
            continue
        t=time.monotonic()
        row=check.leg(q[a],q[b],meet)
        doc["checks"][key]=row
        write(path,doc)
        print(batch,key,row["passed"],row["synchronized"]["reasons"],
              {k:[v["state"] for v in s["stages"]] for k,s in row["signed"].items()},
              round(time.monotonic()-t,2),"s",flush=True)
    print("batch",batch,digest(path),"max_rss_kib",resource.getrusage(resource.RUSAGE_SELF).ru_maxrss,flush=True)


def run(study,scene,proof,table,batches,manifest_sha256,hinge=None,resume=None,broad=False,synchronized=None):
    if broad:
        q,tab=preflight(study,proof,table,broad=broad)
    else:
        q=registered_positions(proof)
        tab=table_at(table,q)
    standard=plan(tab)
    print("standard legs",len(standard),flush=True)
    h=Working(study,scene,proof,manifest_sha256)
    path=proof/"active.hinges.json"
    hinge=h.bind_hinges(path,hinge)
    if synchronized:
        from .synchronized import restore
        restore(h,proof,synchronized)
    check=Sweep(h)
    for label in batches:
        execute(h,proof,q,check,label,hinge,resume)
        resume=None


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    for name in ("study","scene","proof","table"):
        p.add_argument("--"+name,type=Path,required=True)
    p.add_argument("--manifest-sha256",required=True)
    p.add_argument("--hinge")
    p.add_argument("--resume")
    p.add_argument("--synchronized",help="SHA-256 of the native operator measured leg records")
    p.add_argument("--broad",action="store_true")
    p.add_argument("batches",nargs="+",choices=BATCHES)
    run(**vars(p.parse_args()))
