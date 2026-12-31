"""Playback and refusal tests against the installed, sealed production mesh scene."""
from pathlib import Path
from tempfile import TemporaryDirectory
import argparse
import shutil
import numpy as np
from slim import profile as P
from slim.reach import paths
from .active import WIRES
from .common import digest,read,require,write
from .controls import refused
from .evidence import check_sources
from .export_check import check_export
from .native import TABLE,node
from .reader import Program,load,sample
from .preflight import transform_check


def guarded_viewer(scene,proof,table):
    """Exercise native guard attachment and actual viewer playability rules without building a page."""
    from slim.architecture import motion_sources
    from tools.working_hand import motion as W
    from viewer import working as view
    from .runtime import replay
    source=motion_sources.PROJECT
    require(W.HERE.is_relative_to(source),"wrong installed audit")
    manifest,sha=view.load_hand(scene)
    packed=view.V.motion_data(P,source,paths.DEFAULT_TABLE)
    listed=view.attach_audit(packed,manifest,sha)
    require(listed["method_sha256"]==read(proof/"program256.json")["method"] and
            packed["summary"]["staged_pass"]==44,"native viewer did not accept every route")
    rig,chunk,live=view.V.wire_rig_data(P,source,{"mechanism":manifest["parts"]},packed)
    require(rig and len(live)==len(rig["bundles"])==15 and chunk and rig["od"]==.63,
            "missing viewer wire data")
    result=replay(table,packed,view.HERE/"src/rules.js",rig)
    near=next(w for r in packed["paths"] for w in r["waypoints"] if "_near" in w["name"])
    near["q"][0]+=.001
    try:
        view.attach_audit(packed,manifest,sha)
    except view.Rejected as exc:
        require("no complete result" in str(exc),"unexpected viewer failure")
        result.update(near_mutation_rejected=True,live_bundles=len(live),
            build_sha256=digest(view.V.__file__),attachment_sha256=digest(view.__file__))
        return result
    raise ValueError("accepted a changed viewer near position")


def playback(proof,study,scene):
    player=load(proof)
    actual=check_sources(proof,study,scene)
    native=paths.load_table()
    data=read(proof/"program256.json")
    scopes,positions,high,high_native=0,0,0.,0.
    measured={}
    for group in {edge["group"] for edge in data["edges"].values()}:
        measured.update(read(proof/("active."+group+".json"))["checks"])
    timed_legs=timed_segments=dwells=0
    for key in player.paths():
        row=data["routes"][key]
        fan=row["fan"]
        for x,y in (key.split(">"),key.split(">")[::-1]):
            for sign in (0,-10,10):
                fwd=player.path(x,y,fan=fan,stress=sign)
                rev=player.path(y,x,fan=fan,stress=-sign)
                require(fwd["pad_permission_per_segment"]==rev["pad_permission_per_segment"][::-1] and
                        fwd["checked_parent_leg"]==rev["checked_parent_leg"][::-1] and
                        sample(fwd,0)==data["positions"][node(x)] and sample(fwd,1)==data["positions"][node(y)],
                        "directions or pad scope "+key)
                knots=fwd["waypoints"]
                require(len(knots)==len(row["legs"])*(3 if sign else 1)+1,"missing subdivision "+key)
                # Compare every angle of the playback knots directly to the measured
                # timing case, independently of the interpolation code used by the reader.
                entries=row["legs"][::-1] if fwd["reversed"] else row["legs"]
                for i,entry in enumerate(entries):
                    edge=entry["edge"]
                    obs=measured[edge]
                    backward=bool(entry["reverse"])!=bool(fwd["reversed"])
                    require(obs["passed"] is True and obs["identifier"]==entry["evidence"] and
                            obs["pad"]==entry["pad"],"unmeasured playback "+edge)
                    if not sign:
                        a,b=(obs["q1"],obs["q0"]) if backward else (obs["q0"],obs["q1"])
                        require((knots[i]["q_deg"],knots[i+1]["q_deg"])==(a,b),"nominal knot drift "+edge)
                        continue
                    case=obs["signed"][str((-sign if backward else sign)//10)]
                    expected=case["q"][::-1] if backward else case["q"]
                    actual_knots=knots[3*i:3*i+4]
                    require([[w["q_deg"][j] for j in P.JOINTS] for w in actual_knots]==expected and
                            fwd["checked_parent_leg"][3*i:3*i+3]==[edge]*3 and
                            fwd["pad_permission_per_segment"][3*i:3*i+3]==[entry["pad"]]*3,
                            "timing mismatch on "+edge)
                    start,end=actual_knots[0]["s"],actual_knots[-1]["s"]
                    require(end>start and all(abs((w["s"]-start)/(end-start)-f)<1.e-12 for w,f in
                            zip(actual_knots,[0.,1/11,10/11,1.],strict=True)),"wrong timing knots "+edge)
                    timed_legs+=1
                    timed_segments+=3
                    dwells+=sum(a==b for a,b in zip(expected,expected[1:]))
                if row["standard"] and not sign:
                    native_row=paths.get_path(x,y,fan=fan,table=native)
                    require([k["s"] for k in knots]==[k["s"] for k in native_row["waypoints"]],"progress "+key)
                fractions=[k["s"] for k in knots]+[(a["s"]+b["s"])*.5 for a,b in zip(knots,knots[1:])]
                for t in fractions:
                    q=sample(fwd,t)
                    back=sample(rev,1.-t)
                    high=max(high,max(abs(q[j]-back[j]) for j in P.JOINTS))
                    if row["standard"] and not sign:
                        n=paths.sample(native_row,t)
                        high_native=max(high_native,max(abs(q[j]-n[j]) for j in P.JOINTS))
                    positions+=1
                scopes+=1
    require(scopes==336 and high<1.e-9 and high_native<1.e-10 and
            timed_legs==4*sum(len(r["legs"]) for r in data["routes"].values()),"playback drift")
    require(all(player.path(name,"round_ok")["waypoints"][1]["name"]=="ready_ok"
                for name in ("neutral","open","personal","rest")) and
            all("near_ok>round_ok" not in player.path(name,"round_ok")["checked_parent_leg"]
                for name in ("neutral","open","personal","rest")),"blocked approach exposed")
    display_frames=transform_check({"ready_ok":data["positions"]["ready_ok"]})
    require(player.pose("pinch")["q_deg"]==player.pose("contact_index")["q_deg"]!=player.pose("round_ok")["q_deg"]
            and player.pose("flat")["q_deg"]==P.pose("neutral") and player.pose("splay")["q_deg"]==P.pose("spread"),
            "wrong display aliases")
    records={}
    for label,call in (
        ("wrong_fan",lambda:player.path("open","fist","wrong")),
        ("unregistered_stress",lambda:player.path("open","fist",stress=5)),
        ("noninteger_stress",lambda:player.path("open","fist",stress=True)),
        ("unregistered_pair",lambda:player.path("round_ok","fist")),
        ("unknown_endpoint",lambda:player.path("open","near_index")),
        ("unknown_pose",lambda:player.pose("block_grip")),
        ("bad_progress",lambda:sample(fwd,1.1)),
        ("nan_progress",lambda:sample(fwd,float("nan"))),
        ("wrong_manifest",lambda:check_export("working",scene,"0"*64,WIRES["slim/wiring/shapes.npz"],proof)),
        ("wrong_bank",lambda:check_export("working",scene,actual["manifest_sha256"],"0"*64,proof)),
        ("working_as_plate",lambda:check_export("mechanical",scene,actual["manifest_sha256"],
                                                WIRES["slim/wiring/shapes.npz"],proof))):
        refused(records,label,call)
    modified=read(proof/"program256.json")
    modified["routes"]["open>fist"]["waypoints_deg"][1]["thumb_cmc"]+=1.e-10
    refused(records,"changed_angles",lambda:Program(modified))
    player._data["motor_approval"]=True
    refused(records,"mutated_program",lambda:player.path("open","fist"))
    with TemporaryDirectory() as t:
        root=Path(t)
        receipt=read(proof/"release.json")
        for name in ["release.json",*receipt["evidence"]]:
            shutil.copyfile(proof/name,root/name)
        load(root)
        for name in ("release.json","program256.json","active.hinges.json","active.viewer.json",
                     "active.display.json","active.contacts.json","native.synchronized.json","production_files.json",
                     "native_readback.json","round_ok.json"):
            with (root/name).open("ab") as h:
                h.write(b" ")
            refused(records,"altered_"+name,lambda:load(root))
            shutil.copyfile(proof/name,root/name)
        original=read(scene/"manifest.json")
        first=original["parts"][0]
        mesh=root/first["stl"]
        require(mesh.resolve().is_relative_to(root.resolve()),"unsafe test path")
        mesh.parent.mkdir(parents=True,exist_ok=True)
        shutil.copyfile(scene/"manifest.json",root/"manifest.json")
        shutil.copyfile(scene/first["stl"],mesh)
        with mesh.open("ab") as h:
            h.write(b" ")
        refused(records,"changed_native_mesh",lambda:check_export("working",root,actual["manifest_sha256"],
                WIRES["slim/wiring/shapes.npz"],proof))
        require(first["name"] in records["changed_native_mesh"]["reason"],"wrong rejection for changed STL")
        for label,edit in (("renamed_variant",lambda m:m.update(variant="mechanical")),
                           ("wrong_profile",lambda m:m.update(skeleton_sha256="0"*64)),
                           ("missing_loom",lambda m:m["parts"].remove(next(p for p in m["parts"] if p["meta"].get("role")=="loom"))),
                           ("repeated_part",lambda m:m["parts"].__setitem__(0,m["parts"][1]))):
            specimen=read(scene/"manifest.json")
            edit(specimen)
            write(root/"manifest.json",specimen)
            refused(records,label,lambda:check_export("working",root,digest(root/"manifest.json"),
                    WIRES["slim/wiring/shapes.npz"],proof))
    return dict(release_sha256=digest(proof/"release.json"),table=TABLE,sources=actual,
        native_attachment=guarded_viewer(scene,proof,native),
        signed_legs_compared=timed_legs,signed_segments_compared=timed_segments,dwells=dwells,
        ready_ok_frames=display_frames,blocked_timing_exposed=False,
        movement_cases=scopes,positions=positions,max_reversal_error_deg=high,
        max_native_player_error_deg=high_native,rejections=records,motor_approval=False)


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    for k in ("study","scene","proof"):
        p.add_argument("--"+k,type=Path,required=True)
    a=p.parse_args()
    result=playback(**vars(a))
    write(a.proof/"release_test.json",result)
    print("replay",result["movement_cases"],"positions",result["positions"],"rejections",len(result["rejections"]))
