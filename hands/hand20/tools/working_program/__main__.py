"""Review the pinned R120 L8 overlay or return one checked movement as JSON."""
import argparse
import json
import sys
from pathlib import Path
from .common import digest,require
from .reader import DEFAULT_PROOF,load,sample,transforms


def main(argv=None):
    cli=argparse.ArgumentParser(description=__doc__)
    sub=cli.add_subparsers(dest="operation",required=True)
    for n in ("preflight","validate","list","path","pose"):
        p=sub.add_parser(n)
        p.add_argument("--proof",type=Path,default=DEFAULT_PROOF)
        if n=="preflight":
            p.add_argument("--study",type=Path,required=True)
        if n=="validate":
            p.add_argument("--study",type=Path)
            p.add_argument("--scene",type=Path)
        if n=="path":
            p.add_argument("route",help="from>to using registered pose names")
            p.add_argument("--fan",choices=("slim","personal"),default="slim")
            p.add_argument("--stress",type=int,choices=(-10,0,10),default=0)
            p.add_argument("--s",type=float,help="Single progress value in [0,1]")
            p.add_argument("--transforms",action="store_true",help="Return glTF displacements and all loom stations")
        if n=="pose":
            p.add_argument("name")
            p.add_argument("--transforms",action="store_true")
    a=cli.parse_args(argv)
    try:
        if a.operation=="preflight":
            from .preflight import inspect
            result=inspect(a.study,a.proof)
            print(json.dumps(result,indent=2,allow_nan=False))
            return 0
        player=load(a.proof)
        if a.operation=="validate":
            result=dict(verified=True,scope="registered nominal digital motion only",motor_approval=False,
                        physical_release=False,proof_sha256=digest(a.proof/"release.json"),
                        summary=player.summary(),provenance=player.provenance(),measurements=player.measurements())
            require(bool(a.study)==bool(a.scene),"supply both --study and --scene")
            if a.study:
                from .evidence import check_sources
                result.update(check_sources(a.proof,a.study,a.scene))
        elif a.operation=="list":
            result=dict(summary=player.summary(),routes=player.paths(),provenance=player.provenance())
        elif a.operation=="pose":
            result=player.pose(a.name)
            if a.transforms:
                result["transforms"]=transforms(result["q_deg"])
        else:
            require(a.route.count(">")==1,"use a single quoted 'start>end'")
            result=player.path(*a.route.split(">"),fan=a.fan,stress=a.stress)
            require(not a.transforms or a.s is not None,"--transforms requires --s")
            if a.s is not None:
                q=sample(result,a.s)
                result=dict(id=result["id"],s=a.s,stress_percent=a.stress,fan=a.fan,
                            provenance=result["provenance"],scope=result["scope"],
                            q_deg=q,motor_approval=False,physical_release=False)
                if a.transforms:
                    result["transforms"]=transforms(q)
        print(json.dumps(result,indent=2,allow_nan=False))
        return 0
    except (FileNotFoundError,OSError,ValueError,TypeError,KeyError,RuntimeError) as exc:
        print("Motion refused.",str(exc),file=sys.stderr)
        return 2


if __name__=="__main__":
    sys.exit(main())
