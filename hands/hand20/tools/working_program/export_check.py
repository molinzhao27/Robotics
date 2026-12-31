"""Inspect the actual Plate or working export before pinning and after a native audit.

This command never writes either native inventory or allowlist. It requires the registered
waypoint table in its native location. Use motion_audit or working_hand.motion for pin/run/write.
"""
from pathlib import Path
import argparse
import numpy as np
from slim import profile as P
from slim.architecture import motion_guard as G, motion_sources
from slim.reach import paths
from slim.wiring import shapes,simulate,routes
from tools.tip_study.core import GUARD_SCREW_IDS, PLATE_GUARD_SCREW_SPEC, _matches_guard_spec
from tools.working_hand import motion_reader as W
from .active import ACTIVE, PAD_SHA, SKELETON, WIRES, STAMP
from .common import GUARD,digest,read,require,verify,write
from .native import GEOMETRY_KEY,TABLE,registered_positions,table_at
from .evidence import clear

PLATE_IDS=(443,"3915d6bb9ac1f23b6ad81ad3bd12b135a24dd0fd95c0b88c953852e85200deb3")


def check_export(variant, export, manifest_sha, bank_sha, proof):
    require(variant in ("mechanical","working"),"use a registered variant")
    plate=variant=="mechanical"
    require(digest(export/"manifest.json")==manifest_sha,"wrong native manifest")
    m=read(export/"manifest.json")
    require(m["schema"]=="hand20.export.v1" and m["variant"]==variant and m["pose"]=="neutral" and
            m["skeleton_sha256"]==G.profile_sha()==SKELETON and m["module"]=="all" and
            m["errors"]==[] and m["diagnostic"] is False and m["units"]=="mm" and
            m["profile"]=="slim" and m["joint_degrees"]==P.pose("neutral") and digest(G.__file__)==GUARD,
            "wrong profile, variant, pose or guard")
    parts=m["parts"]
    names={p["name"]:p for p in parts}
    require(len(names)==len(parts)==(443 if plate else 416),"incomplete or repeated names")
    if plate:
        require(W._part_ids(parts)==PLATE_IDS and not motion_sources.changed(m["sources_sha256"]) and
                all(_matches_guard_spec(names[n],PLATE_GUARD_SCREW_SPEC) for n in GUARD_SCREW_IDS),
                "wrong Plate parts, sources or guard screws")
    else:
        errors=W.identity_errors(m)
        require(not errors,"wrong working assembly "+str(errors))
    for p in parts:
        file=(export/p["stl"]).resolve()
        require(file.is_relative_to(export.resolve()) and digest(file)==p["stl_sha256"],
                "unsafe, stale or missing STL "+p["name"])
    require(names["thumb_ip_pad"]["stl_sha256"]==PAD_SHA,"fresh thumb pad not identified")
    contact=read(proof/"reach256.confirmed.json")["mesh_sources"]
    require(all(names[n]["stl_sha256"]==v for n,v in contact.items()),"changed contact meshes")
    b=read(shapes.SUMMARY)
    require(routes.OD==.63 and digest(shapes.SHAPES)==bank_sha==WIRES["slim/wiring/shapes.npz"] and b["stamp"]==simulate.stamp()==STAMP and
            b["sources"]==simulate.sources() and b["solver"]==simulate.solver_meta() and b["wire_od"]==.63,
            "foreign wire bank")
    wires={p["name"] for p in parts if p["meta"].get("role")=="loom"}
    require(set(shapes.world())==wires and len(wires)==25,"wrong loom inventory")
    verify(motion_sources.PROJECT,ACTIVE|WIRES)
    table=table_at(paths.DEFAULT_TABLE,registered_positions(proof))
    report=dict(variant=variant,part_count=len(parts),solved_looms=len(wires),wire_stamp=simulate.stamp(),
        bank_sha256=bank_sha,wire_metadata_sha256=digest(shapes.SUMMARY),manifest_sha256=manifest_sha,
        profile_sha256=SKELETON,waypoints_sha256=TABLE,reach_key=GEOMETRY_KEY,motor_approval=False)
    if not plate:
        receipt=read(export/"working_hand.json")
        parents=receipt["parents"]
        require(receipt["variant"]=="working" and receipt["manifest_sha256"]==manifest_sha and
                receipt["parts"]==416 and receipt["pose"]=="neutral" and
                receipt["proof"]["identical_to_bare"]==412 and receipt["proof"]["identical_to_plate"]==4 and
                receipt["proof"]["altered"]==receipt["proof"]["removed"]==0 and
                parents["wire_stamp"]==STAMP and parents["skeleton_sha256"]==SKELETON and
                parents["sources_table_sha256"]==G._sha(motion_sources.table()) and
                {n:item["stl_sha256"] for n,item in receipt["contacts"].items()}==contact,
                "wrong working parent or contact receipt")
        report.update(parents=parents,parent_receipt_sha256=digest(export/"working_hand.json"))
    return m,table,report


def check_pin(m, report):
    plate=report["variant"]=="mechanical"
    reader=G if plate else W
    pin=reader.pinned()
    parts=G.inventory(m)
    if not plate:
        require(pin["manifest_sha256"]==report["manifest_sha256"] and pin["parents"]==report["parents"],
                "unpinned working manifest or parents")
        parts={p["name"]:[*parts[p["name"]],p["process"],p["material"],p["sku"]] for p in m["parts"]}
    require(pin["variant"]==report["variant"] and pin["parts"]==parts,"native inventory mismatch")
    require(pin["sources_sha256"]==motion_sources.table(),"stale pin source list")
    report.update(inventory_file_sha256=digest(reader.INVENTORY),inventory_sha256=G._sha(pin))
    return reader,pin


def readback(reader,m,table,report):
    lst=reader.allowlist()
    moves=lst["moves"]
    require(lst["inventory_sha256"]==report["inventory_sha256"] and lst["parts"]==len(m["parts"]) and
            lst["skeleton_sha256"]==SKELETON and lst["required_gap_mm"]==G.NEED and lst["evidence"]==G.EVIDENCE
            and set(lst["hinges"])==set(P.JOINTS) and set(moves)==set(paths.list_paths(table)),
            "incomplete native proof")
    # The scene hash records order, transformation, STL and exact bank, independent of folder names.
    components=[[p["name"],p["link"],p["stl_sha256"],np.round(p["world_from_stl"],9).tolist()] for p in m["parts"]]
    require(lst["scene_sha256"]==G._sha([SKELETON,components+[report["bank_sha256"]]]),"other mesh scene")
    for h in lst["hinges"].values():
        clear(h)
        require(h["method_sha256"]==lst["method_sha256"],"foreign hinge")
    for row in table["paths"]:
        item=moves[row["id"]]
        require(item["verdict"]=="clear" and item["cause"] is None and item["reasons"]==[] and
                item["method_sha256"]==lst["method_sha256"] and item["waypoints_sha256"]==G._waypoint_sha(row)
                and item["samples"]>0,"native route held "+row["id"])
        a,b=row["id"].split(">")
        for x,y,sgn in ((a,b,1),(b,a,-1)):
            result=reader.staged_move(x,y,fan=row["fan"])
            require(result["guard"]==item and result["reversed"]==(sgn==-1) and
                    [(v["name"],v["q_deg"]) for v in result["waypoints"]]==
                    [(v["name"],v["q_deg"]) for v in row["waypoints"][::sgn]],"changed native readback")
    report.update(allowlist_file_sha256=digest(reader.ALLOWLIST),method=lst["method_sha256"],
                  scene=lst["scene_sha256"],hinges=len(lst["hinges"]),clear=len(moves),readbacks=2*len(moves))


def main():
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument("phase",choices=("preflight","pinned","readback"))
    cli.add_argument("variant",choices=("mechanical","working"))
    cli.add_argument("export",type=Path)
    cli.add_argument("--proof",type=Path,required=True)
    cli.add_argument("--manifest-sha256",required=True)
    cli.add_argument("--bank-sha256",required=True)
    cli.add_argument("--out",type=Path,required=True)
    a=cli.parse_args()
    m,table,report=check_export(a.variant,a.export,a.manifest_sha256,a.bank_sha256,a.proof)
    if a.phase!="preflight":
        reader,_=check_pin(m,report)
        if a.phase=="readback":
            readback(reader,m,table,report)
    report["phase"]=a.phase
    write(a.out,report)
    print(report,flush=True)


if __name__=="__main__":
    main()
