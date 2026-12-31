"""Read guard records as data and reject mismatched timing, graph edges or safety criteria."""
from pathlib import Path
import numpy as np
from slim import profile as P
from slim.architecture import motion_guard as G, motion_sources
from slim.wiring import shapes, simulate
from .common import GUARD, digest, fingerprint, inputs, read, require
from .active import SKELETON, STAMP, WIRES
from .sweep import ramp, vector


def model(proof, sha):
    from tools.working_hand import motion_reader as W
    from .common import HERE,verify
    from .active import ACTIVE,register
    from .native import TABLE,NATIVE
    from slim.reach import paths
    path=proof/"active.hinges.json"
    require(digest(path)==sha,"hinge digest")
    verified=read(path)
    meta=verified["identity"]
    require(set(meta["sweep_software"])=={"sweep.py","guard.py","production.py","operate.py"},"missing guard bindings")
    verify(HERE,meta["sweep_software"])
    root=Path(P.__file__).resolve().parents[1]
    verify(root,ACTIVE|WIRES|NATIVE)
    register(proof)
    require(meta["variant"]=="working" and meta["counts"]["parts"]==416 and
            meta["skeleton_sha256"]==G.profile_sha()==SKELETON and
            meta["guard_sha256"]==digest(G.__file__)==GUARD and
            meta["wire_stamp"]==simulate.stamp()==STAMP and meta["wire_files"]==WIRES and
            meta["targets_mm"]==G.NEED and meta["plate_curl_mm"]==G.PLATE_CURL_GAP and
            meta["evidence"]==G.EVIDENCE and meta["motion_sha256"]==digest(W.MOTION_FILE),
            "different model or guard")
    require(motion_sources.PROJECT==root and all(Path(module.__file__).resolve().is_relative_to(root)
            for module in (G,motion_sources,shapes,simulate,W,paths)), "mixed model modules")
    require(not motion_sources.changed(meta["sources_sha256"]), "stale geometry, wiring or source files")
    require(digest(shapes.SHAPES)==meta["sources_sha256"]["slim/wiring/shapes.npz"], "wrong wire array")
    info=read(shapes.SUMMARY)
    require(info["sources"]==simulate.sources() and info["stamp"]==STAMP and
            info["solver"]==simulate.solver_meta() and info["wire_od"]==.63, "wire metadata")
    require(digest(paths.DEFAULT_TABLE)==TABLE,"changed native waypoints")
    pin=W.pinned()
    require(pin["parents"]["wire_stamp"]==STAMP and pin["parents"]["skeleton_sha256"]==SKELETON and
            pin["parents"]["sources_table_sha256"]==G._sha(pin["sources_sha256"]),"mismatched parent receipts")
    require(meta["inventory_file_sha256"]==digest(W.INVENTORY) and meta["inventory_sha256"]==G._sha(pin) and
            meta["mesh_manifest_sha256"]==pin["manifest_sha256"] and meta["parents"]==pin["parents"] and
            meta["mesh_allowance_mm"]==pin["mesh_allowance_mm"] and meta["sources_sha256"]==pin["sources_sha256"]
            and meta["method"]==W._method_sha(meta["scene"],pin),"stale inventory, source or method")
    require(set(verified["hinges"])==set(P.JOINTS), "incomplete hinges")
    for h in verified["hinges"].values():
        clear(h)
    return meta


def clear(v):
    require(v.get("state")=="clear" and type(v.get("samples")) is int and v["samples"]>0 and
            v.get("cause") is None and v.get("below_target")==[] and "contact" not in v and
            "left" not in v, "missing or failing span")


def check_edge(row, q0, q1, pad, meta):
    require(row["q0"]==q0 and row["q1"]==q1 and row["pad"]==pad and
            row["identifier"]==fingerprint([q0,q1,pad]) and row["passed"] is True, "edge mismatch")
    body = row["synchronized"]
    require(body["verdict"]=="clear" and body["parts_checked"]==416 and body["accepted"] is True and
            body["cause"] is None and body["reasons"]==[] and len(body["legs"])==1 and
            body["scene_sha256"]==meta["scene"] and body["skeleton_sha256"]==SKELETON and
            body["meets"]==[None,pad] and body["motor_approval"] is False and
            body["required_gap_mm"]==G.NEED and body["evidence"]==G.EVIDENCE and
            body["not_checked"]==list(G.LIMITS), "synchronized proof")
    clear(body["legs"][0])
    if pad:
        require(row["hard_target_pairs"]>0 and row["hard_target_mm"]==.5, "hard target")
        clear(row["hard_target"])
    a,b=vector(q0),vector(q1)
    require(not np.array_equal(a,b) and set(row["signed"])=={"-1","1"}, "missing or degenerate timing case")
    single=np.array_equal(a[:16],b[:16]) or np.array_equal(a[16:],b[16:])
    for sign in (-1,1):
        r=row["signed"][str(sign)]
        pts = ramp(a,b,sign)
        require(np.array_equal(pts,r["q"]) and np.array_equal(pts,ramp(b,a,-sign)[::-1]) and
                r["same_geometry_in_reverse"] is True and r["reverse_sign"]==-sign and
                r["mixed_pair_count"]==1296 and r["mixed_wire_pairs"]==396 and len(r["stages"])==3,
                "signed projection or coverage")
        for x,y,z in zip(pts,pts[1:],r["stages"]):
            if single:
                require(z==dict(state="clear",source="same one-clock image",samples=0,
                                dwell=bool(np.array_equal(x,y))),"clock reuse")
            else:
                clear(z)


def check_sources(proof, study, scene):
    from .active import reference
    from .export_check import check_export,check_pin
    from .pins import MANIFEST_SHA256
    from .production_files import WORKING
    from .common import verify
    verify(scene,WORKING)
    require(digest(proof/"release.json")==MANIFEST_SHA256,"unknown source binding")
    receipt=read(proof/"release.json")
    meta=model(proof,receipt["evidence"]["active.hinges.json"])
    reference(study,proof)
    m,table,report=check_export("working",scene,meta["mesh_manifest_sha256"],
        WIRES["slim/wiring/shapes.npz"],proof)
    check_pin(m,report)
    require(report["parent_receipt_sha256"]==meta["parent_receipt_sha256"],"changed working parent receipt")
    items=[[p["name"],p["link"],p["stl_sha256"],np.round(p["world_from_stl"],9).tolist()] for p in m["parts"]]
    require(meta["scene"]==G._sha([SKELETON,items+[report["bank_sha256"]]]),"unregistered mesh frames")
    return dict(verified_meshes=416,solved_looms=len(shapes.world()),study_files=len(inputs()["study"]),
                manifest_sha256=report["manifest_sha256"],inventory_sha256=report["inventory_sha256"])
