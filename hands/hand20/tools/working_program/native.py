"""Native Slim waypoint compatibility and a strict R120 reader for the complete table."""
import json
from hashlib import sha256
from pathlib import Path
import numpy as np
from slim import profile as P
from slim.architecture import motion_audit as A, motion_guard as G, motion_sources
from slim.reach import paths, reach_bodies as RB
from .active import ACTIVE, STAMP, SKELETON, contact_set, contacts, reference
from .common import digest, read, require, verify, write
from .graph import published
from .sweep import ramp, vector

GEOMETRY_KEY = "55246f209a0b5f165742d7a86aae989973b92efd29ecc894e9ee30917466ec93"
TABLE = "336cc44d7fbe7a389a02c7dca5e9532fbef9282ce88adf1fea571709bb6c78d8"
NATIVE = {
    "slim/architecture/motion_audit.py":"df3212d9a68251f62d21bdca832bc6594785262d748b413341e4b2bf7b7c5c18",
    "slim/reach/paths.py":"9e005eccc2b7a051427613e03975f4cb17a105a5c1d06694d760cf165e88ab3d",
    "slim/reach/reach_bodies.py":"537502ef056a66da020fde5e6530e62442b980518376c58c857df8e0d16a40c6",
    "tools/working_hand/motion.py":"befdb8aa9e935206cf94c053fb153cac9a6701f886967910d26fd71e4ce8d063",
    "tools/working_hand/motion_reader.py":"e910da9726d17ccaafe57b99bf71d309f3d0827fcc463681ff8c4bf5b7ca479d",
}
BASE_TARGETS = "0298e2cee4a26b6620abc289c5c8fdf6144002304634e0bc13aaed1b874a73be"


def registered_positions(proof):
    path=proof/"targets.json"
    require(digest(path)==BASE_TARGETS,"unknown hand positions")
    data=read(path)
    fixed={k:v["q"] for k,v in data.items()}
    require(all(P.pose(n)==fixed[n] for n in ("neutral","open","personal","rest","hero","spread","fist")),
            "changed natural poses")
    require(fixed["round_ok"]==read(proof/"round_ok.json")["joint_degrees"],"unregistered display position")
    return fixed | contacts(proof)


def node(name):
    if name == "personal+fan":
        return "personal"
    if name.startswith("pregrasp_") and name.removesuffix("+fan").endswith("_near"):
        return name.replace("_near","").replace("pregrasp_","near_")
    return name.removeprefix("via_").replace("contact_","pinch_")


def route_name(a,b,fan):
    s="+fan" if fan=="personal" else ""
    return (a+s+">"+b+s).replace("pinch_","contact_")


def native_key(root):
    parts = [RB.source_hashes(root), RB.LINEAR, RB.ANGULAR, Path(RB.__file__).read_text()]
    return sha256(json.dumps(parts,sort_keys=True).encode()).hexdigest()


def table_at(path, q):
    root=motion_sources.PROJECT
    verify(root, ACTIVE|NATIVE|{"slim/reach/results/contacts.json":"74e453d0499a321e2645542fbc68ec689218caa57317d8991ecb775a278d0f6f"})
    require(G.profile_sha()==SKELETON and native_key(root)==GEOMETRY_KEY, "wrong reach source")
    require(digest(path)==TABLE,"unregistered waypoint table")
    table = read(path)
    require(table==paths.load_table(path) and table["geometry_key"]==GEOMETRY_KEY,"reach table identity")
    A.check_table(table)
    names=[route_name(a,b,fan) for a,b,fan,standard in published() if standard]
    require(len(names)==44 and paths.list_paths(table)==names, "unexpected standard routes")
    for k,w in table["endpoints"].items():
        require(w==[q[node(k)][j] for j in P.JOINTS], "endpoint "+k)
    for row in table["paths"]:
        w=row["waypoints"]
        times=[t["s"] for t in w]
        require(times[0]==0 and times[-1]==1 and all(a<b for a,b in zip(times,times[1:])), "bad path progress")
        for t in w:
            n=node(t["name"])
            require(t["q_deg"]==[q[n][j] for j in P.JOINTS], "waypoint mismatch "+n)
        for i,k in ((0,1),(-1,-2)):
            n=w[i]["name"]
            require(table["endpoints"][n]==w[i]["q_deg"],"endpoint identity "+n)
            if n.startswith("contact_"):
                require(w[k]["name"].startswith("pregrasp_"+n[8:].removesuffix("+fan")+"_near") and
                        w[k]["q_deg"][16:]==w[i]["q_deg"][16:],"wrong approach")
        a,b=row["id"].split(">")
        fwd=paths.get_path(a,b,fan=row["fan"],table=table)
        rev=paths.get_path(b,a,fan=row["fan"],table=table)
        require(not fwd["reversed"] and rev["reversed"] and
                fwd["waypoints"]==w and [x["q_deg"] for x in rev["waypoints"]]==[x["q_deg"] for x in w[::-1]],
                "reader reversal "+row["id"])
    return table


def leg_names(table):
    edges={}
    for r in table["paths"]:
        seq=[node(w["name"]) for w in r["waypoints"]]
        for a,b in zip(seq,seq[1:]):
            if a.startswith("pinch_") or b=="open" and a in ("personal","rest"):
                a,b=b,a
            if b+">"+a not in edges:
                edges.setdefault(a+">"+b,[]).append(r["id"])
            else:
                edges[b+">"+a].append(r["id"])
    return edges


def preflight(study, proof, table_path, *, viewer=True, broad=False):
    src=reference(study,proof)
    _,spread=contact_set(proof)
    write(proof/"idle_spreads.json",spread)
    q=registered_positions(proof)
    table=table_at(table_path,q)
    report=dict(guard_sha256=digest(G.__file__),wire_stamp=STAMP,profile=G.profile_sha(),geometry_key=GEOMETRY_KEY,table_sha256=TABLE,
        wire_sha256=src["slim/wiring/shapes.npz"],paths=len(table["paths"]),directions=2,
        edge_users=leg_names(table),method="Native path reader, reach geometry key, endpoint and interior controls")
    if viewer:
        from viewer import build
        v=build.motion_data(P,motion_sources.PROJECT,table_path)
        peak=0.
        for native,packed in zip(table["paths"],v["paths"],strict=True):
            require(native["id"]==packed["id"],"viewer path order")
            for w,k in zip(native["waypoints"],packed["waypoints"],strict=True):
                require(w["name"]==k["name"] and w["s"]==k["s"] and
                    [round(float(x),5) for x in w["q_deg"]]==k["q"],"viewer waypoint")
                peak=max(peak,max(abs(x-y) for x,y in zip(w["q_deg"],k["q"],strict=True)))
        report["viewer"]=dict(source_sha256=digest(build.__file__),path_count=len(v["paths"]),
            fk_samples=len(v["samples"]),max_display_rounding_deg=peak,
            near_knots=sum("_near" in w["name"] for p in v["paths"] for w in p["waypoints"]))
    if broad:
        held={}
        for k,users in report["edge_users"].items():
            a,b=(vector(q[n]) for n in k.split(">"))
            for case,leg in ((0,[a,b]),(-1,ramp(a,b,-1)),(1,ramp(a,b,1))):
                for x,y in zip(leg,leg[1:]):
                    reason=G._screen_leg(x,y) or G._screen_leg(y,x)
                    if reason:
                        held.setdefault(k,[]).append(dict(stress=case*10,reason=reason))
        report["screen_holds"]=held
    write(proof/"consumer_check.json",report)
    print("consumer check",report["paths"],"moves",len(report["edge_users"]),"unique legs",
          report.get("viewer"),"screen",report.get("screen_holds"),flush=True)
    return q,table


if __name__=="__main__":
    import argparse
    p=argparse.ArgumentParser(description=__doc__)
    for name in ("study","proof","table"):
        p.add_argument("--"+name,required=True,type=Path)
    a=p.parse_args()
    preflight(a.study,a.proof,a.table,broad=True)
