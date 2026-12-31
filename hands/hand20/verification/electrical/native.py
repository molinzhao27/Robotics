"""Native KiCad gate for the interposer study. Needs kicad-cli 9 or newer. Writes only to --out.

python3 -I native.py BOARD --out DIR [--cli "kicad-cli"]
"""
import argparse, collections, json, shlex, subprocess, sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

p = argparse.ArgumentParser(description=__doc__)
p.add_argument("board", type=Path)
p.add_argument("--out", type=Path, required=True)
p.add_argument("--cli", default="kicad-cli")
a = p.parse_args()
a.out.mkdir(parents=True, exist_ok=True)
trial = a.out / "trial.kicad_pcb"
print(subprocess.run([sys.executable, "-I", Path(__file__).with_name("route.py"), a.board, trial],
                     check=True, capture_output=True, text=True, timeout=30).stdout.strip())


def cli(*args):
    subprocess.run([*shlex.split(a.cli), "pcb", *map(str, args)], check=True,
                   capture_output=True, timeout=60)


def drc(board, name):
    path = a.out / f"{name}.json"
    cli("drc", "--severity-all", "--format", "json", "--units", "mm", "-o", path, board)
    d = json.loads(path.read_text())
    return {"kicad": d["kicad_version"], "unconnected": len(d["unconnected_items"]),
            "violations": dict(collections.Counter(v["type"] for v in d["violations"]))}


def placed():
    path = a.out / "smd.csv"
    cli("export", "pos", "--format", "csv", "--units", "mm", "--smd-only", "-o", path, a.board)
    return len(path.read_text().splitlines()) - 1


with ThreadPoolExecutor(3) as pool:
    study, routed, smd = (f.result() for f in (
        pool.submit(drc, a.board, "study"), pool.submit(drc, trial, "trial"), pool.submit(placed)))
print(json.dumps({"study": study, "route_trial": routed, "smd_parts_in_placement_file": smd}, indent=1))
