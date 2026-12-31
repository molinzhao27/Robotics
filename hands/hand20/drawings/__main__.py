"""Build the HAND20 sheet set. Run from hands/hand20: python -m drawings"""
from __future__ import annotations

import argparse
import hashlib
import json
import os
import pickle
import sys
from dataclasses import fields
from importlib import import_module
from pathlib import Path

HERE = Path(__file__).resolve().parent
KEYS = ("ga", "wr", "fg", "fg2", "fg3", "tb", "tb2", "gp")


def _digest(root, slim):
    files = [*root.glob("handcad/*.py"), root / "config/skeleton.json"]
    if slim:
        files += [f for f in root.glob("slim/**/*") if f.suffix in (".py", ".json")]
    files = sorted(files)
    hashes = {str(f.relative_to(root)): hashlib.sha256(f.read_bytes()).hexdigest() for f in files}
    return hashes, hashlib.sha256(json.dumps(hashes).encode()).hexdigest()


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--sheet", nargs="+", choices=KEYS, help="default: every sheet of the profile")
    ap.add_argument("--source", type=Path, default=HERE.parent, help="directory holding handcad/ and config/")
    ap.add_argument("--out", type=Path, help="default sheets/, or sheets/slim/ for slim")
    ap.add_argument("--cache", type=Path, default=HERE / ".cache", help="projection cache, safe to delete")
    ap.add_argument("--profile", choices=("baseline", "slim"), default="baseline",
                    help="slim draws slim.assembly on slim.profile frames")
    ap.add_argument("--final", action="store_true", help="refuse an incomplete mechanism")
    args = ap.parse_args()
    os.environ.setdefault("OMP_NUM_THREADS", "1")
    from OCP.OSD import OSD_ThreadPool

    OSD_ThreadPool.DefaultPool_s(1)  # one kernel thread, only honoured before the first CAD call
    root = args.source.resolve()
    sys.path.insert(0, str(root))
    slim = args.profile == "slim"
    args.out = args.out or HERE / "sheets" / ("slim" if slim else "")
    assembly = import_module("slim.assembly" if slim else "handcad.assembly")

    from handcad.core import Part

    from .draft import Projector, write_pdf
    from .sheets import Model, arm_face_dxf

    def _plain(items):
        # Plain records: the Slim Part class cannot be pickled. Model poses them on its own rig.
        return [Part(**{f.name: getattr(p, f.name) for f in fields(Part)}) for p in items]

    hashes, digest = _digest(root, slim)
    store = args.cache / f"parts-{args.profile}-{digest[:24]}.pkl"
    if store.exists():
        parts, errors = pickle.loads(store.read_bytes())
    else:
        errors = []
        parts = _plain(assembly.collect(errors=errors))
        store.parent.mkdir(parents=True, exist_ok=True)
        store.write_bytes(pickle.dumps((parts, errors)))
    missing = [e.split(":")[0] for e in errors]
    if args.final and errors:
        sys.exit("incomplete mechanism:\n  " + "\n  ".join(errors))

    def _posed(pose_name):
        """Load pose-aware Slim geometry (deforming wires) from slim.assembly.build."""
        pstore = args.cache / f"parts-{args.profile}-{pose_name}-{digest[:24]}.pkl"
        if pstore.exists():
            posed_parts = pickle.loads(pstore.read_bytes())
        else:
            avail = [m for m in assembly.MECHANISM if m not in missing]
            posed_parts = _plain(assembly.build("mechanism", pose_name, avail))
            pstore.parent.mkdir(parents=True, exist_ok=True)
            pstore.write_bytes(pickle.dumps(posed_parts))
        return {p.name: p for p in posed_parts}

    kind = ({"rig": import_module("slim.profile"), "series": "H20S", "release": "SLIM",
             "rev": "P5", "status": "SLIM PROTOTYPE \u2014 BUILD HOLD", "pose_loader": _posed}
            if slim else {})
    model = Model(parts, missing, Projector(digest, args.cache), **kind)
    book = import_module(".slim_sheets" if slim else ".sheets", __package__)
    order = [k for k in book.SHEETS if k != "gp" or "personal" in model.rig.POSES]
    args.sheet = args.sheet or order
    if unknown := set(args.sheet) - set(order):
        ap.error(f"{args.profile} has no sheet {', '.join(sorted(unknown))}")
    args.out.mkdir(parents=True, exist_ok=True)
    bad, built = 0, []
    for key in args.sheet:
        if gap := book.NEEDS.get(key, set()) & set(missing):
            print(f"skipped {key}: {', '.join(sorted(gap))} not available")
            bad += 1
            continue
        sheet = book.SHEETS[key](model, order.index(key) + 1, len(order))
        suffix = "-partial" if "PARTIAL" in sheet.status else ""
        stem = args.out / f"{sheet.number}{suffix}"
        write_pdf(stem.with_suffix(".pdf"), [sheet])
        built.append(sheet)
        sheet.svg(stem.with_suffix(".svg"))
        if key == "wr":
            arm_face_dxf(model, args.out / f"{sheet.number}-arm-face.dxf")
        faults = sheet.faults()
        bad += len(faults)
        report = {"schema": "hand20.drawing.v1", "sheet": sheet.number, "paper": "A3 landscape",
                  "profile": args.profile, "status": sheet.status, "missing_modules": missing, "source_sha256": digest,
                  "source_files": hashes, "dimensions": sheet.measured,
                  "bom": getattr(sheet, "bom", []),
                  "scale_probe": getattr(sheet, "probe", None), "layout_faults": faults}
        stem.with_suffix(".json").write_text(json.dumps(report, indent=1) + "\n")
        print(stem.name, sheet.status, f"{len(sheet.measured)} dimensions", *faults, sep="\n  ")
    if len(built) == len(order):
        write_pdf(args.out / f"{model.series}-drawings{'-partial' if missing else ''}.pdf", built)
    sys.exit(bool(bad))


if __name__ == "__main__":
    main()
