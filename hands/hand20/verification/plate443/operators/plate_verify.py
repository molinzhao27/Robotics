"""Reconcile the Plate's measured checkpoints, installed native reader and timing data.

Run from the installed hand20 source root with that root on PYTHONPATH.
For an independent replay supply the published SHA-256 of verification.json.
"""
from copy import deepcopy
from pathlib import Path
from tempfile import TemporaryDirectory
import argparse
import json
import numpy as np
from slim import profile as P
from slim.architecture import motion_audit as A, motion_guard as G, motion_sources
from slim.reach import paths
from tools.working_program.common import digest,fingerprint,read,require,verify,write
from tools.working_program.evidence import clear
from tools.working_program.export_check import check_export,check_pin,readback
from tools.working_program.graph import expected_pad
from tools.working_program.native import registered_positions,leg_names,table_at
from tools.working_program.sweep import ramp,vector
from tools.working_program.synchronized import directed
from plate_native import METHOD,PIN,INVENTORY,FILES,TABLE,WIRES,PLATE,ORIGINAL
from plate_timing import SOFTWARE,NATIVE,compose,measure_keys,negative_cases,verify_code

HERE=Path(__file__).resolve().parent
BANK=WIRES["slim/wiring/shapes.npz"]
MANIFEST=PLATE["manifest.json"]
INDEX=("preflight.json","pinned.json","readback.json","checked_inputs.json","native443.json","signed443.json")
SCENE="2d0cb03c31f15ee5a79765d615679eb83c4164d2dcf0cc0dc676d9238eb5ab6e"


def replay_knots(table):
    count=0
    near=set()
    for row in table["paths"]:
        a,b=row["id"].split(">")
        for x,y in ((a,b),(b,a)):
            move=paths.get_path(x,y,fan=row["fan"],table=table)
            for w in move["waypoints"]:
                q=paths.sample(move,w["s"])
                require(np.allclose([q[j] for j in P.JOINTS],w["q_deg"],rtol=0,atol=1e-10),
                        "native interpolation misses a waypoint")
                if w["name"].startswith("pregrasp_") and "_near" in w["name"]:
                    near.add(w["name"])
                count+=1
    require(near=={"pregrasp_"+f+"_near"+suffix for f in P.FINGERS for suffix in ("","+fan")}
            and count==408,"incomplete interpolation coverage")
    return count


def clocks(a,b,sign):
    """Independent four-knot reference in normalised elapsed time (lag=±1/11)."""
    lag=sign/11.
    for t in (0.,abs(lag),1.-abs(lag),1.):
        w=np.clip(np.array([t-max(lag,0.)]*16+[t+min(lag,0.)]*4)/(1.-abs(lag)),0.,1.)
        yield a+w*(b-a)


def check_one(key,e,poses,cache,meta,pairs):
    x,y=key.split(">")
    q0,q1=poses[x],poses[y]
    pad=expected_pad(y)
    require(not expected_pad(x) and e["passed"] is True and e["pad"]==pad and e["q0"]==q0 and e["q1"]==q1
            and e["identifier"]==fingerprint([q0,q1,pad]),"foreign edge")
    body=e["synchronized"]
    require(body["legs"]==[cache[directed(q0,q1,pad)]] and body["accepted"] is True
            and body["verdict"]=="clear" and body["reasons"]==[] and body["cause"] is None
            and body["parts_checked"]==443 and body["meets"]==[None,pad]
            and body["required_gap_mm"]==G.NEED and body["motor_approval"] is False
            and body["scene_sha256"]==meta["scene"] and body["skeleton_sha256"]==G.profile_sha()
            and body["evidence"]==G.EVIDENCE and body["not_checked"]==list(G.LIMITS),"foreign synchronized result")
    clear(body["legs"][0])
    a,b=vector(q0),vector(q1)
    if pad:
        require(np.array_equal(a[16:],b[16:]) and e["hard_target_pairs"]>0 and e["hard_target_mm"]==.5,
                "unexpected contact leg or core gap")
        clear(e["hard_target"])
    else:
        require("hard_target" not in e,"added contact scope")
    single=np.array_equal(a[:16],b[:16]) or np.array_equal(a[16:],b[16:])
    require(not np.array_equal(a,b) and set(e["signed"])=={"-1","1"},"missing timing sign")
    samples=0
    for sign in (-1,1):
        rec=e["signed"][str(sign)]
        points=ramp(a,b,sign)
        require(np.array_equal(rec["q"],points) and np.array_equal(rec["q"],ramp(b,a,-sign)[::-1])
                and np.allclose(rec["q"],list(clocks(a,b,sign)),rtol=0,atol=1e-12)
                and rec["reverse_sign"]==-sign and rec["same_geometry_in_reverse"] is True
                and rec["mixed_pair_count"]==pairs["mixed"] and rec["mixed_wire_pairs"]==pairs["mixed_with_loom"]
                and len(rec["stages"])==3,"bad clock or reverse")
        for u,v,s in zip(points[:-1],points[1:],rec["stages"],strict=True):
            if single:
                require(s==dict(state="clear",source="same one-clock image",samples=0,
                                dwell=bool(np.array_equal(u,v))),"invalid one-clock reuse")
            else:
                clear(s)
                samples+=s["samples"]
    return samples


def check_controls(observed,poses,meta):
    expected=list(negative_cases(poses))
    require(len(expected)==len(observed)==14 and set(observed)=={c[0] for c in expected},"missing controls")
    for key,a,b,cause in expected:
        control=observed[key]
        body=control["guard"]
        require(control["q0"]==a and control["q1"]==b and control["expected_cause"]==cause
                and body["cause"]==cause and body["accepted"] is False and body["verdict"]=="blocked"
                and body["parts_checked"]==443 and body["scene_sha256"]==meta["scene"]
                and body["skeleton_sha256"]==G.profile_sha() and body["meets"]==[None,None]
                and body["motor_approval"] is False and body["required_gap_mm"]==G.NEED
                and len(body["legs"])==1 and body["reasons"],"false negative control "+key)
        leg=body["legs"][0]
        require(leg["state"]=="blocked" and leg["cause"]==cause and leg["samples"]>0,"invalid negative leg")
        if cause=="contact":
            require(leg["contact"]["gap_mm"]==0.,"missing contact witness")
        else:
            digit=key.split(">")[0].split("+")[0].removeprefix("near_")
            require(any(set(r["pair"])=={"plate_"+digit+"_dip_cup","thumb_ip_pad"} and
                        r["target_mm"]==G.NEED["rigid"] and r["gap_mm"]<r["target_mm"]
                        for r in leg["below_target"]),"missing pad witness")
    return len(expected)


def rejections(scene,proof,installed,cache,poses,edges,meta,pairs):
    results={}
    def reject(label,fn,exc,why):
        try:
            fn()
        except exc as error:
            require(why in str(error),"unexpected rejection "+label+" "+str(error))
            results[label]=why
        else:
            raise ValueError("accepted bad case "+label)
    reject("cross_variant",lambda:check_export("working",scene,MANIFEST,BANK,proof),ValueError,
           "wrong profile, variant, pose or guard")
    reject("unregistered_manifest",lambda:check_export("mechanical",scene,"0"*64,BANK,proof),
           ValueError,"wrong native manifest")
    reject("wire_bank",lambda:check_export("mechanical",scene,MANIFEST,"0"*64,proof),ValueError,
           "foreign wire bank")
    # Use separate files. The unmodified reader sees the bad data through
    # process-local file names. The installed files are always read-only.
    original_paths=G.ALLOWLIST,G.INVENTORY
    trusted=G.pinned()
    with TemporaryDirectory() as temp:
        # Deliberately damage only an isolated copy of the first real mesh.
        fixture=Path(temp)/"plate"
        fixture.mkdir()
        (fixture/"manifest.json").write_bytes((scene/"manifest.json").read_bytes())
        first=read(fixture/"manifest.json")["parts"][0]
        mesh=fixture/first["stl"]
        require(mesh.resolve().is_relative_to(fixture.resolve()),"bad fixture path")
        mesh.parent.mkdir(parents=True,exist_ok=True)
        data=bytearray((scene/first["stl"]).read_bytes())
        data[-1]^=1
        mesh.write_bytes(data)
        reject("altered_stl",lambda:check_export("mechanical",fixture,MANIFEST,BANK,proof),
               ValueError,"unsafe, stale or missing STL "+first["name"])
        for source in ("slim/architecture/motion_guard.py","slim/wiring/shapes.npz"):
            file=fixture/source
            file.parent.mkdir(parents=True,exist_ok=True)
            file.write_bytes((motion_sources.PROJECT/source).read_bytes())
            checked={source:(FILES|WIRES)[source]}
            verify(fixture,checked)
            with file.open("ab") as stream:
                stream.write(b" ")
            reject("altered_"+file.name,lambda:verify(fixture,checked),ValueError,"wrong or stale input "+source)
        try:
            G.ALLOWLIST=Path(temp)/"allowlist.json"
            G.INVENTORY=Path(temp)/"inventory.json"
            write(G.INVENTORY,trusted)
            write(G.ALLOWLIST,installed)
            require(G.allowlist()==installed,"fixture does not pass before mutation")
            for key,why in (("method_sha256","other gaps"),("scene_sha256","other gaps"),
                            ("inventory_sha256","another export"),("skeleton_sha256","another skeleton")):
                write(G.ALLOWLIST,dict(installed,**{key:"0"*64}))
                reject(key,G.allowlist,G.SceneError,why)
            write(G.ALLOWLIST,installed)
            stale=deepcopy(trusted)
            stale["sources_sha256"]["slim/thumb.py"]="0"*64
            write(G.INVENTORY,stale)
            reject("stale_geometry",G.allowlist,G.SceneError,"source files changed")
            write(G.INVENTORY,trusted)
            bad=deepcopy(installed)
            bad["moves"]["open>fist"]["waypoints_sha256"]="0"*64
            write(G.ALLOWLIST,bad)
            reject("route_hash",lambda:G.staged_move("fist","open"),G.SceneError,"waypoints changed")
            bad["moves"]["open>fist"]["verdict"]="blocked"
            write(G.ALLOWLIST,bad)
            reject("held_move",lambda:G.staged_move("open","fist"),KeyError,"checked and refused")
            altered=read(paths.DEFAULT_TABLE)
            altered["paths"][0]["waypoints"][1]["q_deg"][0]+=1e-7
            changed=Path(temp)/"test_table.json"
            write(changed,altered)
            reject("submicrodegree_change",lambda:table_at(changed,poses),ValueError,"unregistered waypoint table")
        finally:
            G.ALLOWLIST,G.INVENTORY=original_paths
    require(installed==G.allowlist(),"reader restoration")
    key=next(k for k,e in edges.items() if e["pad"]=="ring")
    def check_bad():
        check_one(key,case,poses,cache,meta,pairs)
    case=deepcopy(edges[key])
    case["pad"]=None
    reject("lost_pad_scope",check_bad,ValueError,"foreign edge")
    case=deepcopy(edges[key])
    case["hard_target_mm"]=.4
    reject("weakened_core",check_bad,ValueError,"unexpected contact leg or core gap")
    case=deepcopy(edges[key])
    del case["signed"]["-1"]
    reject("lost_sign",check_bad,ValueError,"missing timing sign")
    case=deepcopy(edges[key])
    case["signed"]["1"]["q"][1][0]+=.01
    reject("mutated_knot",check_bad,ValueError,"bad clock or reverse")
    case=deepcopy(edges[key])
    case["signed"]["1"]["reverse_sign"]=1
    reject("wrong_reverse",check_bad,ValueError,"bad clock or reverse")
    return results


def validate(scene,proof,save,receipt_sha=None):
    verify_code()
    if receipt_sha is not None:
        require(digest(save/"verification.json")==receipt_sha,"wrong verification receipt")
        frozen=read(save/"verification.json")
        verify(save,frozen["evidence_sha256"])
        verify(HERE,frozen["operators_sha256"])
    verify(scene,PLATE)
    verify(motion_sources.PROJECT,FILES|WIRES)
    verify(save,{"preflight.json":"ab27b6e79e46bcb407993411e964cf939e34c220aea6b746f9abbb06efb1a687",
                 "pinned.json":"b71a191eb2f502ba7875bd7f11b712a91a2b934a489d87a6e96d7ca77c6428b9"})
    m,table,report=check_export("mechanical",scene,MANIFEST,BANK,proof)
    require(m["step_readback"]["solids"]==658 and dict(report,phase="preflight")==read(save/"preflight.json"),
            "wrong neutral STEP or preflight receipt")
    reader,pin=check_pin(m,report)
    require(reader is G and G._sha(pin)==PIN and digest(G.INVENTORY)==INVENTORY and
            len(pin["sources_sha256"])==41 and dict(report,phase="pinned")==read(save/"pinned.json") and
            len(pin["mesh_allowance_mm"])==14 and max(pin["mesh_allowance_mm"].values())==.0696,"wrong inventory")
    native=read(save/"native443.json")
    meta=native["identity"]
    r=read(save/"readback.json")
    installed=G.allowlist()
    expected=dict(report,phase="readback",allowlist_file_sha256=digest(G.ALLOWLIST),method=METHOD,
                  scene=installed["scene_sha256"],hinges=20,clear=44,readbacks=88)
    require(r==expected and r["scene"]==SCENE and meta["native_sources"]==FILES|WIRES and meta["motor_approval"] is False and
            meta["counts"]==dict(parts=443,bodies=112,looms=25,flexible=15,multi=5010,hinges=20,
                                 hinge_pairs=820,factory_exemptions=50) and
            all(meta[k]==v for k,v in report.items()) and meta["mesh_allowances_mm"]==pin["mesh_allowance_mm"]
            and meta["requirements_mm"]==G.NEED and meta["evidence"]==G.EVIDENCE,"reader identity mismatch")
    if receipt_sha is not None:
        readback(reader,m,table,report)
        require(dict(report,phase="readback")==expected,"native replay differs")
    original=HERE/"inherited.sha256"
    require(digest(original)==ORIGINAL,"changed inherited index")
    inputs=read(save/"checked_inputs.json")
    require(inputs==dict(identity=meta,retained=native["retained"],parity=native["cache_parity"],operator_sha256=NATIVE)
            and native["retained"]=={v.split()[1]:v.split()[0] for v in original.read_text().splitlines()}
            and native["cache_parity"]["identical"] is True and
            native["cache_parity"]["samples"]==native["hinges"]["little_pip"]["samples"]==1025,"bad parity")
    from hashlib import sha256
    # motion_audit.run uses the default JSON separators and no final newline.
    checks={"hinge_"+j+".json":v for j,v in native["hinges"].items()}
    checks.update({"move_"+k.replace(">","_to_")+".json":v["guard"] for k,v in native["rows"].items()})
    fingerprints={k:sha256(json.dumps(v).encode()).hexdigest() for k,v in checks.items()}
    require(len(checks)==64 and fingerprints==native["checkpoint_sha256"] and
            all(fingerprints[k]==sha for k,sha in native["retained"].items()),"changed native checkpoint")
    cache=measure_keys(native,installed)
    timed=read(save/"signed443.json")
    require(timed["schema"]=="hand20.plate.timing.v1" and timed["method"]==METHOD
            and timed["scene"]==r["scene"] and timed["native_sha256"]==digest(save/"native443.json")
            and timed["inventory_sha256"]==PIN and timed["allowlist_file_sha256"]==r["allowlist_file_sha256"]
            and timed["waypoints_sha256"]==TABLE and timed["operator_sha256"]==digest(HERE/"plate_timing.py")
            and timed["software_sha256"]==SOFTWARE and timed["motor_approval"] is False
            and timed["percent"]==10 and timed["signs"]==[-1,1] and timed["complete"] is True
            and timed["signed_clear"]==44 and timed["oriented_signs"]==176,"timing receipt identity")
    poses=registered_positions(proof)
    pairs=timed["pairs"]
    require(pairs["mixed"]==1296 and pairs["mixed_with_loom"]==396 and
            pairs["mixed"]+pairs["unchanged_one_clock"]==meta["counts"]["multi"] and
            set(pairs["hinge_pairs_sha256"])==set(P.JOINTS),"wrong pair coverage")
    edges=timed["edges"]
    require(len(edges)==38 and list(edges)==list(leg_names(table)),"wrong edge set")
    n=[check_one(k,e,poses,cache,meta,pairs) for k,e in edges.items()]
    require(timed["routes"]==compose(table,edges,poses) and
            all(e["clear_both_signs_and_reverse"] for e in timed["routes"].values()),"incomplete timing map")
    controls=check_controls(timed["negative_controls"],poses,meta)
    tests=rejections(scene,proof,installed,cache,poses,edges,meta,pairs)
    raw={directed(a,b,(meets[0] if i==0 else None) or (meets[1] if i==len(ps)-2 else None))
        for name,row,ps,meets in A._moves() for i,(a,b) in enumerate(zip(ps,ps[1:]))}
    summary=dict(schema="hand20.plate.verification.v1",scene=r["scene"],method=METHOD,plate_sha256=PLATE,
            inventory_file_sha256=INVENTORY,allowlist_file_sha256=r["allowlist_file_sha256"],
            evidence_sha256={k:digest(save/k) for k in INDEX},
            operators_sha256={k:digest(HERE/k) for k in ("plate_native.py","plate_timing.py","plate_verify.py","inherited.sha256")},
            retained_hinges=10,hinges=20,moves=44,ordered_readbacks=88,interpolation_knots=replay_knots(table),
            signed_direction_cases=176,
            distinct_segments=len(edges),directed_native=len(raw),signed_segments_reswept=sum(bool(v) for v in n),
            one_clock_segments=n.count(0),hinge_samples=sum(h["samples"] for h in native["hinges"].values()),
            distinct_synchronized_samples=sum(cache[k]["samples"] for k in raw),signed_samples=sum(n),
            terminal_core_samples=sum(e["hard_target"]["samples"] for e in edges.values() if e["pad"]),
            controls_blocked=controls,rejections=tests,motor_approval=False)
    if receipt_sha is not None:
        require(summary==frozen,"replayed results differ")
    else:
        write(save/"verification.json",summary)
    print("VERIFIED 443 Plate, 20 hinges, 44 routes, 88 ordered reads, 176 signed cases,",
          controls,"negative controls,",len(tests),"rejections. SHA256",digest(save/"verification.json"),flush=True)


if __name__=="__main__":
    cli=argparse.ArgumentParser(description=__doc__)
    for k in ("scene","proof","save"):
        cli.add_argument("--"+k,type=Path,required=True)
    cli.add_argument("--receipt-sha",required=True)
    validate(**vars(cli.parse_args()))
