"""Independent compatibility checks for the installed native path reader and viewer code."""
import argparse
import json
import os
from pathlib import Path
import subprocess
import numpy as np
from slim import profile as P
from slim.architecture import motion_guard as G, motion_sources
from slim.reach import paths
from slim.wiring import shapes
from .active import STAMP, WIRES, reference
from .common import HERE, digest, fingerprint, read, require, write
from .native import GEOMETRY_KEY,TABLE,node,registered_positions,table_at
from .sweep import vector

RULES = "8584b02e8d563ff606d6ea576551067f4bbb394a83b9b6975ed2c4c0fb450666"
CONTACT = "74e453d0499a321e2645542fbc68ec689218caa57317d8991ecb775a278d0f6f"


def contact_data(proof, q):
    path=paths.DEFAULT_TABLE.with_name("contacts.json")
    require(digest(path)==CONTACT,"foreign contact register")
    k=read(path)
    require(k["geometry"]==GEOMETRY_KEY,"foreign reach geometry")
    result={}
    for d in P.FINGERS:
        name="pinch_"+d
        for source,label in [("poses",name),("pregrasp","pregrasp_"+d),("near","near_"+d)]:
            require([x for n in P.DIGITS for x in k[source][name][n]]==vector(q[label]).tolist(),
                    "mismatched contact registration "+label)
        target=read(proof/"reach256.confirmed.json")["poses"][name]
        w=target["STEP"]
        projected=[]
        for tag in ("","+fan"):
            F=P.frames(q[name+tag])
            points=[(F[link]@[*w[n]["local_mm"],1.])[:3] for link,n in ((d+"_dip","finger"),("thumb_ip","thumb"))]
            err=float(np.max(abs(np.asarray(points)-w["world_mm"])))
            require(err<1e-9 and abs(np.linalg.norm(points[1]-points[0])-w["gap_mm"])<1e-9,
                    "unregistered pad frame "+name)
            projected.append(err)
        result[name]=dict(exact_gap_mm=w["gap_mm"],axis_reserve_deg=w["angle_reserve_deg"],
            nominal_approach_deg=target["approach_deg"],max_reprojection_mm=max(projected),
            support=w["support"],fan_preserves_active_pose=True)
    return result


def replay(table,packed,script,rig=None):
    require(digest(script)==RULES,"viewer source changed")
    js=[]
    for row in table["paths"]:
        a,b=row["id"].split(">")
        for x,y,rev in ((a,b,False),(b,a,True)):
            motion=paths.get_path(x,y,fan=row["fan"],table=table)
            w=motion["waypoints"]
            ts=[v["s"] for v in w]
            probes=sorted(set(ts+[(a+b)*.5 for a,b in zip(ts,ts[1:])]+[.01,.1,.25,.5,.75,.9,.99]))
            js.append(dict(start=x,end=y,fan=row["fan"],reversed=rev,names=[v["name"] for v in w],
                           s=ts,probes=[(s,paths.sample(motion,s)) for s in probes]))
    payload=dict(samples=js,packed=packed,rig=rig,
                 joints=[dict(name=j.name,digit=j.digit,parent=j.parent) for j in P.joints()])
    engine=subprocess.run(["node","--single-threaded","--v8-pool-size=1",str(HERE/"viewer_readback.mjs"),str(script)],
            input=json.dumps(payload),capture_output=True,timeout=25,text=True,env=dict(os.environ,UV_THREADPOOL_SIZE="1"))
    require(engine.returncode==0,"viewer JS readback "+engine.stderr)
    viewer=json.loads(engine.stdout)
    print("real viewer JS",viewer,flush=True)
    return viewer


def reader_test(study,proof):
    from viewer import build
    reference(study,proof)
    q=registered_positions(proof)
    table=table_at(paths.DEFAULT_TABLE,q)
    packed=build.motion_data(P,motion_sources.PROJECT,paths.DEFAULT_TABLE)
    script=Path(build.__file__).parent/"src/rules.js"
    viewer=replay(table,packed,script)
    contacts=contact_data(proof,q)
    readings={}
    for n,p in q.items():
        frames=P.frames(p)
        world=shapes.world(p)
        require(len(frames)==21 and all(np.isfinite(f).all() and
                abs(np.linalg.det(f[:3,:3])-1.)<1e-10 for f in frames.values()),"FK "+n)
        require(len(world)==25 and all(v.ndim==3 and v.shape[0]==4 and v.shape[2]==3 and
                np.isfinite(v).all() for v in world.values()),"solved loom nodes "+n)
        readings[n]=dict(angles_sha256=fingerprint(p),frame_count=len(frames),loom_count=len(world),
            nodes=sum(int(np.prod(v.shape[:2])) for v in world.values()),
            min_strip_mm=min(P.finger_gaps(p).values()),min_curl_mm=min(P.curl_gaps(p).values()),
            tips_mm={d:t.tolist() for d,t in P.tips(p).items()},warnings=list(P.motion_warnings(p)+G.plate_warnings(p)))
        require(not readings[n]["warnings"],"posture flags "+n)
    return dict(schema="hand20.r120l8.consumers.v1",guard_sha256=digest(G.__file__),waypoints_sha256=TABLE,source_sha256=RULES,
        contacts_sha256=CONTACT,stamp=STAMP,wire_inputs=WIRES,viewer=viewer,contact_readback=contacts,
        positions=readings,scope="Path and pose data, FK, solved nodes and viewer interpolation. No mesh clearance claim.",
        motor_approval=False)


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--study",type=Path,required=True)
    p.add_argument("--proof",type=Path,required=True)
    a=p.parse_args()
    data=reader_test(a.study,a.proof)
    write(a.proof/"runtime.json",data)
    print("poses",len(data["positions"]),"contacts",data["contact_readback"])
