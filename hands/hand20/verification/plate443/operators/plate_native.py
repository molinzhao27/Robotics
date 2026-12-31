"""Resume the native Plate operator on its own unmodified Guard instance.

Only the memo table for generated loom BVHs has a shorter lifetime. Each stored
entry is the original object from _shape_loom. Live bodies retain their mesh.
All inventory, method, hinge, pair, collision and checkpoint operations remain
those of the installed slim.architecture modules.
"""
import argparse
from pathlib import Path
import resource
import time
from slim import profile as P
from slim.architecture import motion_audit as A, motion_guard as G, motion_sources
from tools.working_program.common import digest,read,require,verify,write
from tools.working_program.evidence import clear
from tools.working_program.export_check import check_export,check_pin
from tools.working_program.native import TABLE
from tools.working_program.production_files import PLATE
from tools.working_program.synchronized import directed
from tools.working_program.active import WIRES

METHOD="380b0c7f40708381fb2e24d090f6abd2419626435a3d613bd8bddb76a1e90b6e"
INVENTORY="70651fc6d7816723a3a92538cdae4f7d8f4bb44651e0ae6941eda622ed2d14db"
PIN="405d461e6aebccf8709c0ffe369ac374b29489d8ae1326203688a15cc87e475f"
ORIGINAL="68a305845d3e9ba906e4f5389dc07213838aa3738e9421e8d773ecced8adb8fc"
FILES={"slim/architecture/motion_audit.py":"df3212d9a68251f62d21bdca832bc6594785262d748b413341e4b2bf7b7c5c18",
       "slim/architecture/motion_guard.py":"0a9e0f6aac6856543f4c18e55f61b19af8159496b2817dd258590d6cd22af7a9",
       "slim/architecture/motion_sources.py":"ae3ba30d9e9868ec2497dd7fbfe41128dbfba89a42459e88df106a392ed44a3e",
       "slim/architecture/motion_inventory.json":INVENTORY,
       "slim/reach/results/waypoints.json":TABLE,
       "slim/reach/results/contacts.json":"74e453d0499a321e2645542fbc68ec689218caa57317d8991ecb775a278d0f6f"}

class Tubes(dict):
    limit=40
    drops=0
    peak=0
    inserts=0
    def __setitem__(self,k,v):
        if len(self)>=self.limit:
            self.clear()
            self.drops+=1
        super().__setitem__(k,v)
        self.peak=max(self.peak,len(self))
        self.inserts+=1

    def stats(self):
        return dict(max_entries=self.limit,peak=self.peak,releases=self.drops,insertions=self.inserts)


def inherited(directory):
    path=Path(__file__).with_name("inherited.sha256")
    require(digest(path)==ORIGINAL,"wrong prior checkpoint index")
    hashes={s.split()[1]:s.split()[0] for s in path.read_text().splitlines()}
    require(len(hashes)==10,"expected ten prior sweeps")
    verify(directory,hashes)
    for f in hashes:
        row=read(directory/f)
        require(row["method_sha256"]==METHOD,"prior method mismatch")
        clear(row)
    return hashes


def load(scene,proof,previous):
    root=motion_sources.PROJECT
    verify(root,FILES|WIRES)
    verify(scene,PLATE)
    require(digest(previous/"pinned.json")=="b71a191eb2f502ba7875bd7f11b712a91a2b934a489d87a6e96d7ca77c6428b9" and
            digest(previous/"preflight.json")=="ab27b6e79e46bcb407993411e964cf939e34c220aea6b746f9abbb06efb1a687",
            "unregistered pinned or preflight evidence")
    m,table,report=check_export("mechanical",scene,PLATE["manifest.json"],WIRES["slim/wiring/shapes.npz"],proof)
    require(dict(report,phase="preflight")==read(previous/"preflight.json"),"different preflight")
    reader,pin=check_pin(m,report)
    require(reader is G and dict(report,phase="pinned")==read(previous/"pinned.json") and
            G._sha(pin)==PIN and len(pin["mesh_allowance_mm"])==14,"different pin")
    g=G.Guard(scene)
    require(g.method_sha256==METHOD==G._method_sha(g.scene_sha256,pin) and g.manifest==m and g._pin==pin and
            len(g.parts)==443 and set(g.single)==set(P.JOINTS) and not g._legs and g._hinges is None,
            "unregistered Plate guard")
    g._tubes=Tubes(g._tubes)
    counts=dict(parts=len(g.parts),bodies=len(g.bodies),looms=sum(bool(b.loom) for b in g.bodies),
        flexible=sum(bool(b.flex) for b in g.bodies),multi=len(g.pairs),hinges=len(g.single),
        hinge_pairs=sum(map(len,g.single.values())),factory_exemptions=len(g.exempt))
    require(counts["looms"]==25 and counts["flexible"]==15 and counts["hinges"]==20,"missing looms or hinges")
    print("verified",g.scene_sha256,METHOD,counts,"rss_kib",rss(),flush=True)
    return g,dict(**report,scene=g.scene_sha256,method=METHOD,counts=counts,
        native_sources=FILES|WIRES,requirements_mm=G.NEED,plate_curl_mm=G.PLATE_CURL_GAP,
        mesh_allowances_mm=g._allow,evidence=G.EVIDENCE,not_checked=list(G.LIMITS))


def rss():
    return resource.getrusage(resource.RUSAGE_SELF).ru_maxrss


def run(scene,proof,previous,work,save):
    directory=work/METHOD[:16]
    originals=inherited(directory)
    require(set(f.name for f in directory.glob("*.json"))==set(originals),"new or unexpected result in resume folder")
    g,meta=load(scene,proof,previous)
    require(not G.ALLOWLIST.exists(),"isolated tree must not contain an earlier allowlist")
    require(list(g.single)[10]=="little_mcp" and {"hinge_"+n+".json" for n in list(g.single)[:10]}==set(originals),
            "unexpected starting hinge")
    # One non-writing parity check on a previously measured flexing joint.
    # Compare all witnesses, sample counts and clearance fields byte-for-byte
    # after native JSON roundtrip. Never write or replace a prior sweep.
    import json
    t=time.monotonic()
    compare="little_pip"
    fresh=dict(g.sweep_hinge(compare),method_sha256=g.method_sha256)
    require(json.loads(json.dumps(fresh))==read(directory/("hinge_"+compare+".json")) and g._tubes.drops>0,
            "memo eviction changed a native sweep or was not exercised")
    parity=dict(joint=compare,identical=True,samples=fresh["samples"],seconds=round(time.monotonic()-t,2),
                tube_cache=g._tubes.stats(),rss_kib=rss())
    print("cache parity",parity,flush=True)
    write(save/"checked_inputs.json",dict(identity=meta,retained=originals,parity=parity,
          operator_sha256=digest(__file__)))
    # The native operator has a constructor instead of a scene parameter. Lend it
    # this exact Guard once and restore its constructor before the first sweep.
    constructor=G.Guard
    def prepared(path):
        G.Guard=constructor
        require(path==g.root and type(g) is constructor,"wrong scene")
        return g
    began=time.monotonic()
    try:
        G.Guard=prepared
        A.run(scene,work,5100)
    finally:
        G.Guard=constructor
    require(inherited(directory)==originals,"original checkpoint changed")
    require(g._hinges is not None and set(g._hinges)==set(g.single),"operator incomplete")
    for name,row in g._hinges.items():
        require(row==read(directory/f"hinge_{name}.json") and row["method_sha256"]==METHOD,"hinge changed")
        clear(row)
    rows={}
    for name,r,poses,meets in A._moves():
        file=directory/("move_"+name.replace(">","_to_")+".json")
        rec=A._stored(file,method_sha256=METHOD,waypoints_sha256=G._waypoint_sha(r),meets=meets)
        require(rec is not None,"missing or stale native record "+name)
        legs=[]
        if rec["verdict"]=="clear":
            for i,(a,b) in enumerate(zip(poses,poses[1:])):
                pad=(meets[0] if i==0 else None) or (meets[-1] if i==len(poses)-2 else None)
                leg=g._legs[directed(a,b,pad)]
                clear(leg)
                legs.append(leg)
            require(rec["samples"]==sum(t["samples"] for t in legs) and rec["smallest_sampled_gap"]==A._tight(legs),
                    "different measured leg "+name)
        rows[name]=dict(guard=rec,legs=legs)
    require(len(rows)==44 and len(list(directory.glob("*.json")))==64,"incomplete native record")
    checksums={f.name:digest(f) for f in sorted(directory.glob("*.json"))}
    verified=sum(r["guard"]["verdict"]=="clear" for r in rows.values())
    write(save/"native443.json",dict(identity=meta,hinges=g._hinges,rows=rows,retained=originals,
        checkpoint_sha256=checksums,cache_parity=parity,operator_sha256=digest(__file__),
        native_clear=verified,native_total=len(rows),directed_legs=len(g._legs),peak_rss_kib=rss(),
        elapsed_run_seconds=round(time.monotonic()-began,2),tube_cache=g._tubes.stats()))
    print("native443",verified,"of",len(rows),"clear, directed legs",len(g._legs),"rss_kib",rss(),
          "sha256",digest(save/"native443.json"),flush=True)
    require(verified==44,"one or more native Plate rows held, inspect native443.json")


if __name__=="__main__":
    cli=argparse.ArgumentParser()
    for k in ("scene","proof","previous","work","save"):
        cli.add_argument("--"+k,type=Path,required=True)
    run(**vars(cli.parse_args()))
