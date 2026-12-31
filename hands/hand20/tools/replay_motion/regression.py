"""Run directly in a fresh interpreter. Test the real R120 L8 release in private copies."""
from __future__ import annotations

from argparse import Namespace
import json
from pathlib import Path
import shutil
from tempfile import TemporaryDirectory

import rebuild as replay


def check(tmp):
    # Relocate just the authenticated dependencies and restore the checkout state.
    source = tmp / "source with spaces"
    producer = tmp / "original producer"
    geo, release = replay.prepare(replay.ROOT, producer)
    shutil.copytree(producer, source)
    delta = json.loads((replay.ROOT / replay.DELTA).read_bytes())
    for name in [replay.DELTA, *delta]:
        target = source / name
        target.parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(replay.ROOT / name, target)
    original = {p.relative_to(source): p.read_bytes() for p in source.rglob("*") if p.is_file()}

    def change(name, raw):
        path = source / name
        if raw is None:
            path.unlink()
        else:
            path.write_bytes(raw)

    def reject_set(changes, reason, case):
        try:
            for name, raw in changes.items():
                change(name, raw)
            with TemporaryDirectory(dir=tmp) as sub:
                replay.prepare(source, Path(sub) / "bad")
        except ValueError as error:
            replay.require(reason == str(error), f"wrong refusal for {list(changes)}: {error}")
            print("Refused", ", ".join(changes), "with", case)
        else:
            raise AssertionError("accepted " + ", ".join(changes))
        finally:
            for name in changes:
                change(name, original.get(Path(name)))

    def reject(name, raw, reason, case="altered bytes"):
        reject_set({name: raw}, reason, case)

    # Check every file in the reconstructed working set. Require the specific
    # failure at its first binding, even when several records name one file.
    working = json.loads((source / "tools/working_hand/motion_inventory.json").read_bytes())
    installed = release["installed"].keys() | working["working_files_sha256"].keys()
    solver = {f"slim/reach/{name}" for name in ("reach.py", "reach_model.py", "reach_paths.py",
                                               "reach_targets.py", "contact_rules.py", "legacy_pinches.json")}
    for rel, raw in sorted(original.items()):
        name = rel.as_posix()
        reason = "changed input " + name
        if name == "requirements.txt":
            # Only CAD package pins contribute to this binding.
            reject(name, raw + b"\nnumpy==0\n", "changed motion dependencies", "changed CAD pin")
            continue
        if name not in installed:
            if name in working["sources_sha256"]:
                reason = "changed motion dependencies"
            elif name in geo["source_sha256"] or name in delta:
                reason = "unrecognized reach inputs " + name
            elif name in solver:
                reason = "changed reach method"
        reject(name, raw + b"\n", reason)

    for name, key, value in (("slim/wiring/summary.json", "stamp", "wrong"),
                             ("verification/plate443/signed443.json", "percent", 9),
                             ("slim/architecture/profile.json", "spread_offset", 23)):
        record = json.loads((source / name).read_bytes())
        replay.require(key in record and record[key] != value, "unchanged control")
        record[key] = value
        reject(name, json.dumps(record).encode(), "changed input " + name, "modified " + key)
    waypoints = "slim/reach/results/waypoints.json"
    record = json.loads((source / waypoints).read_bytes())
    record["paths"][0]["waypoints"][0]["q_deg"][0] += 0.000001
    reject(waypoints, json.dumps(record).encode(), "changed input " + waypoints, "modified joint angle")
    reject("slim/reach/reach_model.py", b"", "changed reach method", "empty solver")
    reject("tools/working_program/extra.py", b"", "changed working program file set", "addition")
    reject("handcad/extra.py", b"", "unrecognized reach inputs handcad/extra.py", "addition")
    pearl = {"handcad/organic.py", "handcad/organic_shape.py", "handcad/organic_nails.py",
             "handcad/organic_fit.py", "slim/organic.py"}
    seam = {"handcad/balanced.py", "handcad/balanced_shape.py", "slim/balanced.py", "slim/balanced_relief.py"}
    replay.require(set(delta) == pearl | seam, "unexpected cover set")
    previous = {}
    for name in delta:
        reject(name, None, "unrecognized reach inputs " + name, "deletion")
        previous[name] = None
        if name in geo["source_sha256"]:
            previous[name] = (producer / name).read_bytes()
            reject(name, previous[name], "unrecognized reach inputs " + name, "rollback")
    for group, names in (("Pearl", pearl), ("Seam", seam), ("both covers", pearl | seam)):
        reject_set({name: previous[name] for name in sorted(names)},
                   "unrecognized reach inputs " + ", ".join(sorted(names)), "full rollback of " + group)

    out = tmp / "rebuilt files"
    replay.replay(source, tmp / "private stage", Namespace(scene=None, working=None, bare=None, out=out))
    for name in ("program256.json", "profile.overlay.json"):
        replay.checked(out, name, release["evidence"][name])
    replay.require(original == {p.relative_to(source): p.read_bytes() for p in source.rglob("*") if p.is_file()},
                   "the relocated source changed")
    print("Verified a clean rebuild and unchanged relocated inputs.")


if __name__ == "__main__":
    with TemporaryDirectory(prefix="hand20-replay-check-") as directory:
        check(Path(directory).resolve())
