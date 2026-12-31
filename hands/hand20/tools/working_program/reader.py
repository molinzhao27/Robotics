"""Strict read-only player. A leg belongs to this scene and these angle vectors only."""
from __future__ import annotations
import math
from pathlib import Path
import numpy as np
from slim import profile as P
from .common import HERE, TITLE, digest, fingerprint, read, require, verify
from .evidence import model
from .active import ACTIVE, STAMP
from .graph import PRESENTATION, expected_pad
from .sweep import ramp,vector

DEFAULT_PROOF = HERE.parents[2]/"proof"


def _name(value,fan):
    require(type(value) is str and value==value.strip() and value and ">" not in value, "pose name")
    require(fan in ("slim","personal"),"fan")
    name = value.removeprefix("contact_") if value.startswith("contact_") else None
    if name is not None:
        value="pinch_"+name
    value=PRESENTATION.get(value,value)
    if value.endswith("+fan"):
        require(fan=="personal","use personal fan for +fan endpoints")
        value=value[:-4]
    return value+("+fan" if fan=="personal" else "")


def _path(data,start,end,fan="slim",stress=0):
    require(type(stress) is int and stress in (-10,0,10), "only -10, 0 and +10 are checked")
    a,b = _name(start,fan),_name(end,fan)
    direct=a+">"+b
    key = direct if direct in data["routes"] else b+">"+a
    require(key in data["routes"],"no verified route "+direct)
    p = data["routes"][key]
    require(p["fan"]==fan,"route fan mismatch")
    rev = key!=direct
    ns = p["nodes"][::-1] if rev else p["nodes"]
    way = p["waypoints_deg"][::-1] if rev else p["waypoints_deg"]
    phases = [1.-v for v in p["progress"][::-1]] if rev else p["progress"]
    if rev and p["standard"]:
        phases = [round(v,5) for v in phases]
    legs=p["legs"][::-1] if rev else p["legs"]
    knots = [dict(name=ns[0],s=0.,q_deg=way[0])]
    permissions=[]
    sources=[]
    for k,(v,w) in enumerate(zip(way,way[1:])):
        u,t=phases[k:k+2]
        e=legs[k]
        edge=data["edges"][e["edge"]]
        require(edge["identifier"]==e["evidence"],"edge proof association")
        pad=(expected_pad(ns[k]) if k==0 else None) or (expected_pad(ns[k+1]) if k==len(legs)-1 else None)
        require(pad==e["pad"]==edge["pad"],"contact scope")
        if stress:
            points=ramp(vector(v),vector(w),stress//10)
            for f,x in zip((1/11,10/11),points[1:3]):
                knots.append(dict(name="timing",s=u+f*(t-u),q_deg=dict(zip(P.JOINTS,x.tolist(),strict=True))))
                permissions.append(pad)
                sources.append(e["edge"])
        knots.append(dict(name=ns[k+1],s=t,q_deg=w))
        permissions.append(pad)
        sources.append(e["edge"])
    return dict(id=direct,fan=fan,reversed=rev,stress_percent=stress,waypoints=knots,
                pad_permission_per_segment=permissions,checked_parent_leg=sources,
                motor_approval=False,physical_release=False,scope=data["scope"])


def sample(row,s):
    require(type(s) in (int,float) and math.isfinite(s) and 0.<=s<=1.,"progress must be finite and within [0, 1]")
    knots=row["waypoints"]
    for k in knots:
        if k["s"]==s:
            return dict(k["q_deg"])
    for a,b in zip(knots,knots[1:]):
        if a["s"] < s < b["s"]:
            u=(s-a["s"])/(b["s"]-a["s"])
            return {j:a["q_deg"][j]+u*(b["q_deg"][j]-a["q_deg"][j]) for j in P.JOINTS}
    raise ValueError("nonmonotone progress")


def transforms(q):
    from slim.architecture import motion_guard as G
    from slim.wiring import shapes
    # The neutral GLB is already assembled in world metres. With S mapping CAD
    # mm to glTF m, the only allowed rigid displacement is S*delta*S^-1.
    s=np.diag([-.001,.001,-.001,1.])
    inv=np.diag([-1000.,1000.,-1000.,1.])
    world=shapes.world(q)
    moving={"loom_"+j.name for j in P.joints() if j.parent!="palm"}
    require(len(moving)==15 and moving<=set(world) and len(world)==25, "wrong loom set")
    paths={}
    for name,strands in world.items():
        curve=G._moving_curve if name in moving else G._smooth
        paths[name]=[(curve(points)@s[:3,:3]).tolist() for points in strands]
    return dict(rigid_delta_gltf={k:(s@T@inv).tolist() for k,T in P.delta(q).items()},
                solved_loom_nodes_gltf={name:(xyz@s[:3,:3]).tolist() for name,xyz in world.items()},
                wire_centerlines_gltf=paths,moving_looms=sorted(moving),
                joints_deg=q,wire_stamp=STAMP,wire_od_m=.00063,
                wire_interpolation="Use the supplied centerline polylines. The 15 moving looms use G1 midpoint "
                  "arcs with straight clamped tails and at most 0.002 mm chord sag. The 10 static feeds "
                  "use chord-length cubic splines. Preserve each of the four strands in order.")


def load(proof=DEFAULT_PROOF):
    require((HERE/"pins.py").is_file(),"no completed 416-part motion release is installed")
    from .pins import MANIFEST_SHA256
    from .native import TABLE
    from .active import WIRES
    from tools.working_hand import motion_reader as W
    from slim.architecture import motion_sources
    proof=Path(proof)
    path=proof/"release.json"
    require(digest(path)==MANIFEST_SHA256,"unrecognized release")
    pins=read(path)
    verify(HERE,pins["software"])
    verify(proof,pins["evidence"])
    verify(motion_sources.PROJECT,pins["installed"])
    meta=model(proof,pins["evidence"]["active.hinges.json"])
    listed=W.allowlist()
    require(listed["scene_sha256"]==meta["scene"] and listed["method_sha256"]==meta["method"] and
            listed["not_checked"]==meta["limits"] and listed["inventory_sha256"]==meta["inventory_sha256"] and
            len(listed["moves"])==44 and all(r["verdict"]=="clear" for r in listed["moves"].values()),
            "unregistered native allowlist")
    program=read(proof/"program256.json")
    require(program["model"]==TITLE and program["wire_stamp"]==STAMP and
            program["wire_files"]==WIRES and program["waypoints_sha256"]==TABLE and
            program["manifest_sha256"]==meta["mesh_manifest_sha256"] and program["parents"]==meta["parents"] and
            program["inventory_sha256"]==meta["inventory_sha256"] and
            program["model_sha256"]==ACTIVE and program["scene"]==meta["scene"] and program["method"]==meta["method"]
            and program["joint_order"]==list(P.JOINTS) and program["motor_approval"] is False and
            program["physical_release"] is False,"misbound program")
    return Program(program)


class Program:
    def __init__(self, data):
        from .pins import PROGRAM_SHA256
        require(fingerprint(data)==PROGRAM_SHA256,"unverified program data")
        self._data=data
        self._hash=fingerprint(data)

    def _verify(self):
        require(fingerprint(self._data)==self._hash,"program changed in memory")

    def paths(self):
        self._verify()
        return list(self._data["routes"])

    def summary(self):
        self._verify()
        return self._data["summary"].copy()

    def provenance(self):
        self._verify()
        return {k:self._data[k] for k in ("model","scene","method","manifest_sha256","inventory_sha256",
                                          "wire_stamp","waypoints_sha256")}

    def measurements(self):
        import copy
        self._verify()
        return copy.deepcopy(self._data["measurements"])

    def path(self,start,end,fan="slim",stress=0):
        self._verify()
        import copy
        return dict(copy.deepcopy(_path(self._data,start,end,fan,stress)),provenance=self.provenance())

    def pose(self, name):
        self._verify()
        n=_name(name,"slim")
        require(n in self._data["targets"],"unregistered pose")
        require(any(n in (p["nodes"][0],p["nodes"][-1]) for p in self._data["routes"].values()),
                "no registered route for this pose")
        return dict(name=n,q_deg=self._data["positions"][n].copy(),provenance=self.provenance(),
                    motor_approval=False,physical_release=False)
