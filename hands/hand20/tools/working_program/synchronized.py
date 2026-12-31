"""Read measured native checkpoints and recover their exact, scene-local leg cache."""
from copy import deepcopy
from slim.architecture import motion_audit as A, motion_guard as G
from .common import digest,read,require
from .evidence import clear
from .native import TABLE
from .sweep import vector


def directed(a,b,pad):
    return vector(a).tobytes(),vector(b).tobytes(),((pad,) if pad else ())


def reversed_leg(row):
    """The closed segment is unchanged. Convert each saved sample time to the other direction."""
    clear(row)
    back=deepcopy(row)
    for rec in back["tight"].values():
        rec["t"]=round(1.-rec["t"],5)
    return back


def measurements(proof,sha,meta,*,work=None):
    """Reconcile every measured leg with its own native result, angles and pad permissions.

    The operator can stop between rows. Only an explicit resume in the original work
    directory permits a prefix. No inner leg can be imported from another method.
    """
    src=proof/"native.synchronized.json"
    hp=proof/"active.hinges.json"
    require(digest(src)==sha,"wrong native operator digest")
    record=read(src)
    pin=read(hp)
    require(record["method"]==meta["method"] and record["scene"]==meta["scene"] and
            record["table"]==TABLE and record["hinge_sha256"]==digest(hp) and pin["identity"]==meta,
            "wrong method, meshes, timing table or hinge data")
    method=meta["method"]
    rows=record["rows"]
    moves=list(A._moves())
    require(len(moves)==44 and list(rows)==[r[0] for r in moves[:len(rows)]],"foreign native moves")
    if work is None:
        from tools.working_hand import motion_reader as W
        installed=W.allowlist()
        require(installed["scene_sha256"]==record["scene"] and installed["method_sha256"]==method
                and len(rows)==44 and set(installed["moves"])==set(rows) and
                set(installed["hinges"])==set(pin["hinges"]) and len(pin["hinges"])==20,
                "unpublished or incomplete native records")
    else:
        folder=work/method[:16]
        expected={"hinge_"+n+".json" for n in pin["hinges"]}|{
                  "move_"+k.replace(">","_to_")+".json" for k in rows}
        require({p.name for p in folder.glob("*.json")}==expected,"unreconciled native checkpoint")
    for n,h in pin["hinges"].items():
        clear(h)
        observed=installed["hinges"][n] if work is None else read(folder/f"hinge_{n}.json")
        require(observed==dict(h,method_sha256=method),"different native hinge "+n)
    cache={}
    for name,row,poses,meets in moves[:len(rows)]:
        raw=rows[name]
        legs=raw["legs"]
        observed=installed["moves"][name] if work is None else read(folder/(
            "move_"+name.replace(">","_to_")+".json"))
        require(len(legs)==len(poses)-1 and raw["guard"]==observed==dict(
            verdict="clear",cause=None,reasons=[],method_sha256=method,meets=meets,
            waypoints_sha256=G._waypoint_sha(row),smallest_sampled_gap=A._tight(legs),
            samples=sum(t["samples"] for t in legs)),"native checkpoints disagree "+name)
        for i,(a,b,span) in enumerate(zip(poses[:-1],poses[1:],legs,strict=True)):
            clear(span)
            pad=(meets[0] if i==0 else None) or (meets[-1] if i==len(legs)-1 else None)
            key=directed(a,b,pad)
            require(cache.setdefault(key,span)==span,"inconsistent measured leg "+name)
    return record,cache


def restore(hand,proof,sha,*,work=None):
    """Preserve native directions on resume. Exact reverse reuse is for the later timing audit only."""
    require(not hand._legs,"nonempty leg cache")
    record,cache=measurements(proof,sha,hand.identity,work=work)
    hand._legs.update(cache)
    if work is None:
        for (a,b,pad),span in cache.items():
            if (b,a,pad) not in hand._legs:
                hand._legs[b,a,pad]=reversed_leg(span)
        require(len(hand._legs)==76,"native leg set changed")
    print("certified native cache",len(record["rows"]),"rows",len(cache),"measured directions",
          len(hand._legs)-len(cache),"exact reversals",flush=True)
