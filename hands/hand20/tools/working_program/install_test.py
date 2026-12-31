"""Exercise the installed package as a file-only client. Run this script directly.

Run in a fresh process. Supply the source root already carrying the production
profile, wire bank, guard and contacts, and the program overlay plus proof. This
copies only the source and records needed by the player under a temporary root.
"""
import argparse
import contextlib
import hashlib
import io
import json
import os
from pathlib import Path
import shutil
import sys
from tempfile import TemporaryDirectory


def expect(condition,reason):
    if not condition:
        raise ValueError(reason)


def installed(root,source,overlay,proof):
    tree=root/"hand20"
    evidence=root/"proof"
    evidence.mkdir()
    # The installed reader needs the native source table and the pose and wiring
    # loaders. No assembly, CAD files from the exports or external viewer is copied.
    receipt=json.loads((proof/"release.json").read_text())
    inventory=json.loads((overlay/"tools/working_hand/motion_inventory.json").read_text())
    sources=set(inventory["sources_sha256"])|set(inventory["working_files_sha256"])|set(receipt["installed"])
    sources.update({"requirements.txt","slim/reach/__init__.py","slim/reach/paths.py",
                    "slim/architecture/__init__.py","slim/wiring/__init__.py"})
    for name in sorted(sources):
        if name.endswith("#cad"):
            continue
        f=overlay/name if (overlay/name).is_file() else source/name
        if name.endswith("/__init__.py") and not f.is_file():
            continue
        dest=tree/name
        expect(dest.resolve().is_relative_to(tree),"outside installed tree")
        dest.parent.mkdir(parents=True,exist_ok=True)
        shutil.copyfile(f,dest)
    shutil.copytree(overlay/"tools/working_program",tree/"tools/working_program",ignore=shutil.ignore_patterns("__pycache__"))
    for name in ["release.json",*receipt["evidence"]]:
        expect((evidence/name).resolve().is_relative_to(evidence),"outside evidence folder")
        shutil.copyfile(proof/name,evidence/name)
    # Import from the relocated tree. The checkout and all fallback overlays are absent.
    os.chdir(tree)
    sys.path[:]=[str(tree),*(p for p in sys.path if p and
                  (Path(p).resolve().is_relative_to(Path(sys.base_prefix)) or
                   Path(p).resolve().is_relative_to(Path(sys.prefix))))]
    expect(not ({"slim","tools.working_program","tools.working_hand","cadquery","fcl"} & set(sys.modules)),
           "run install_test.py as a script in a fresh process")
    from tools.working_program import __main__ as cli
    from slim.architecture import motion_sources as ms
    expect(Path(cli.__file__).resolve().is_relative_to(tree) and ms.PROJECT==tree,"not relocated")
    def command(argv,success=True):
        out,err=io.StringIO(),io.StringIO()
        with contextlib.redirect_stdout(out),contextlib.redirect_stderr(err):
            code=cli.main(argv)
        if success:
            expect(code==0 and not err.getvalue(),"refused installed case "+str(argv)+" "+err.getvalue())
            return json.loads(out.getvalue())
        expect(code==2 and not out.getvalue() and err.getvalue().startswith("Motion refused."),
               "did not fail closed on "+str(argv))
        return err.getvalue().strip().replace(str(root),".")
    base=command(["validate"])
    expect(base["summary"]["total_routes"]==56 and not base["physical_release"],"wrong route summary")
    expect(len(command(["list"])["routes"])==56,"missing route")
    expect(command(["pose","flat"])["name"]=="neutral","alias")
    case=["path","pinch_ring>rest","--fan","personal","--stress","10"]
    reverse=command(case)
    expect(reverse["reversed"] and reverse["pad_permission_per_segment"][:3]==["ring"]*3
           and set(reverse["pad_permission_per_segment"][3:])=={None},"reverse terminal permission")
    visual=command(["path","open>round_ok"])
    expect(visual["waypoints"][-1]["q_deg"]==json.loads((evidence/"round_ok.json").read_text())["joint_degrees"],
           "wrong display endpoint")
    fist=command(["path","open>fist","--stress","-10","--s",".4","--transforms"])
    expect(len(fist["transforms"]["wire_centerlines_gltf"])==25 and
           len(fist["transforms"]["moving_looms"])==15,"wrong wire rig")
    negative={}
    for name in ("slim/architecture/profile.json","slim/architecture/motion_guard.py",
                 "slim/architecture/motion_audit.py","slim/architecture/motion_sources.py","slim/thumb.py",
                 "slim/wiring/routes.py","slim/wiring/shapes.npz","slim/wiring/summary.json",
                 "slim/reach/personal_targets.json","slim/reach/results/waypoints.json",
                 "slim/reach/results/contacts.json","tools/working_hand/motion.py",
                 "tools/working_hand/motion_reader.py","tools/working_hand/motion_allowlist.json",
                 "tools/working_hand/motion_inventory.json","tools/working_program/sweep.py",
                 "tools/working_program/reader.py","tools/working_hand/core.py"):
        path=tree/name
        original=path.read_bytes()
        try:
            path.write_bytes(original+b" ")
            negative[name]=command(case,False)
        finally:
            path.write_bytes(original)
    expect(command(case)==reverse,"restoration did not recover identical movement")
    forbidden={"cadquery","fcl","viewer","tools.working_hand.motion"}&set(sys.modules)
    expect(not forbidden,"unexpected motion runtime imports "+str(forbidden))
    return dict(release_sha256=hashlib.sha256((evidence/"release.json").read_bytes()).hexdigest(),
        production_stamp=base["provenance"]["wire_stamp"],relocated=True,default_proof=True,
        loaded_from_export=False,native_collision_engine_loaded=False,verified_routes=56,positive_cli_cases=7,
        negative_cli_cases=negative,negative_stdout_bytes=0,restored_result_identical=True,
        reverse_pad_permission="ring only, first original leg",display_endpoint="round_ok",motor_approval=False)


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    for arg in ("source","overlay","proof"):
        parser.add_argument("--"+arg,type=lambda p:Path(p).resolve(),required=True)
    args=parser.parse_args()
    old=Path.cwd()
    with TemporaryDirectory() as temp:
        try:
            report=installed(Path(temp),args.source,args.overlay,args.proof)
        finally:
            os.chdir(old)
    (args.proof/"install_test.json").write_text(json.dumps(report,indent=2)+"\n")
    print("relocated package",report["verified_routes"],"routes",len(report["negative_cli_cases"]),"altered-file rejections")
