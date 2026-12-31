"""Arrange the proof or its three-cartridge index extension. macOS offline slice."""
import argparse
import json
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "printing"))

import geometry
import kobra


def plate(folder, out, label, copies=1, skip=()):
    cfg = json.loads((HERE.parent / "config/printer.json").read_text())
    groups = {False: [], True: []}
    for row in json.loads((folder / "manifest.json").read_text())["parts"]:
        if row["name"] in skip:
            continue
        path = folder / row["stl"]
        if kobra.sha(path) != row["stl_sha256"]:
            raise ValueError(f"Changed file {path}")
        for n in range(copies):
            name = row["name"] if copies == 1 else f"{row['name']}_{n + 1}"
            item = geometry.prepare(path, row | {"name": name}, "-z")
            groups[item.info["support_review"]].append(item)
    for support, items in groups.items():
        if not items:
            continue
        (packed, gap), = geometry.shelves(items)
        dest = out / (label + ("_support" if support else "") + ".3mf")
        result = kobra.slice_plate(packed, "PETG", cfg, support, dest)
        if result["errors"]:
            raise RuntimeError(result["errors"])
        result.update(physical_test=False, planned_gap_mm=gap,
                      objects=[item.info for item in packed])
        dest.with_suffix(".json").write_text(json.dumps(result, indent=2) + "\n")
        print(dest.name, result["grams"], "g", result["time"], flush=True)


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--out", type=Path, default=HERE / "plates")
    p.add_argument("--stage", choices=("joint", "extra", "links", "all"), default="all")
    args = p.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    if args.stage in ("all", "joint"):
        plate(HERE / "joint", args.out, "joint")
    if args.stage in ("all", "extra"):
        plate(HERE / "joint", args.out, "extra", copies=3, skip={"arm", "seat"})
    if args.stage in ("all", "links"):
        plate(HERE / "index", args.out, "links")
