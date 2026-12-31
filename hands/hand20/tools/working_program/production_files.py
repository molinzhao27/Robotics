"""Independent production handoff pins for the neutral working scene and both of its parents."""
from pathlib import Path
import argparse
from .active import SKELETON,STAMP,WIRES
from .common import digest,read,require,verify,write

WORKING={
    "manifest.json":"270d2c5e621987aa3de8211b20be5b6f5e727e3a252e9521e6b09a69179d7f2d",
    "working_hand.json":"0f2dccdf0235c0aad7e6f32da9d79d78d365fe7e12c9536486e8187547361afb",
    "assembly.step":"3c2bfec94d0f5ef0c38ff77b9272bb9f3b7638311201cb10ef64a5b23147d881",
    "assembly.glb":"441019c7d311b8a782b2dba4f17dd87bbaf0e0c53a344a59d22b83eb3edfdf91",
}
BARE={
    "manifest.json":"39f877d91d82c3597da06eaa818b31114043b6e7f816878cc392f2ac2c1dd816",
    "assembly.step":"3cd65e14718ad695230af568ea33a27ba798a1bec36ed782e13af9b7aef331bd",
}
PLATE={
    "manifest.json":"a74cb659f049cb3285a0efa7daf14679226228214810ba281d7ce270e9391e3f",
    "assembly.step":"5785cd47a8dd40da276a7cfeaf92ddce51aa45968c176ebd1a34ffed2c3461f9",
    "assembly.glb":"d33e9e51814a63a7a546360d17e4b6ea003cad6a18f2e4341b748805c2977c08",
}


def inspect_exports(scene,bare,plate,proof):
    from .controls import refused
    from .export_check import check_export
    from tools.working_hand import motion_reader as W
    exports={}
    refusals={}
    pin=W.pinned()
    receipt=read(scene/"working_hand.json")
    require(pin["manifest_sha256"]==WORKING["manifest.json"]==receipt["manifest_sha256"]
            and receipt["parents"]==pin["parents"] and pin["parents"]["wire_stamp"]==STAMP
            and pin["parents"]["bare_manifest_sha256"]==BARE["manifest.json"]
            and pin["parents"]["plate_manifest_sha256"]==PLATE["manifest.json"],
            "different production parents")
    for variant,root,files,count,solids in (
        ("mechanism",bare,BARE,412,627),("mechanical",plate,PLATE,443,658),("working",scene,WORKING,416,631)):
        verify(root,files)
        m=read(root/"manifest.json")
        require(m["variant"]==variant and m["pose"]=="neutral" and not m["diagnostic"] and not m["errors"]
                and m["skeleton_sha256"]==SKELETON and len(m["parts"])==count and
                m["step_readback"]["solids"]==solids,"foreign neutral assembly "+variant)
        exports[variant]=dict(files_sha256=files,step_readback=m["step_readback"],parts=count)
        if variant!="working":
            refused(refusals,variant+"_as_working",lambda:check_export(
                "working",root,files["manifest.json"],WIRES["slim/wiring/shapes.npz"],proof))
            require("wrong profile, variant, pose or guard" in refusals[variant+"_as_working"]["reason"],
                    "cross-variant rejection for the wrong reason")
    return dict(production=exports,wire_stamp=STAMP,skeleton_sha256=SKELETON,
                inventory_file_sha256=digest(W.INVENTORY),parents=pin["parents"],rejected=refusals,
                scope="File hashes verified here. Solid counts and deltas from the matching export receipts.")


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    for name in ("scene","bare","plate","proof"):
        p.add_argument("--"+name,required=True,type=Path)
    args=p.parse_args()
    result=inspect_exports(**vars(args))
    write(args.proof/"production_files.json",result)
    print("verified files",sum(len(x["files_sha256"]) for x in result["production"].values()),
          "wire stamp",STAMP,"rejected",list(result["rejected"]))
