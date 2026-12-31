"""Rebuild the sealed R120 L8 motion program and optionally verify its neutral exports."""
from __future__ import annotations

import argparse
from hashlib import sha256
import json
from pathlib import Path
import runpy
import shutil
import sys
from tempfile import TemporaryDirectory

ROOT = Path(__file__).resolve().parents[2]
WORKING = "verification/working416"
PLATE = "verification/plate443"
REACH = "slim/reach"
DELTA = "tools/replay_motion/cover_delta.json"
RELEASE_SHA = "696bce0fa6a28483e06f910e1e8b3313f636890a8177af33b9cecbc9f815acf7"
PLATE_SHA = "e13f7d43bf224e8e04ee02d80a4548fd29f375f1c5794bf7a4aec4b08221b3a6"
GEOMETRY_SHA = "8f1a1859c20b5b6a6be14f323f637636a0151caf421d27bbd6d06f3177a46e2c"
CURRENT_KEY = "e31b58e8f612d3a837ca0b73b6d9ebda030f562fdc2ce570b8d967d3d571d1b4"
DELTA_SHA = "79963b9e7f539b89e7557bf9880c742e6c046debf87985098a29d666b62bb5b7"


def require(ok, message):
    if not ok:
        raise ValueError(message)


def checked(root, name, digest):
    path = root / name
    require(path.resolve() == path and path.is_file(), "missing or indirect input " + name)
    raw = path.read_bytes()
    require(sha256(raw).hexdigest() == digest, "changed input " + name)
    return raw


def restore(raw, edits):
    """Replace half-open spans of current UTF-8 lines, retaining the exact line endings."""
    lines = raw.decode("utf-8").splitlines(keepends=True)
    boundary = len(lines)
    for first, last, old in reversed(edits):
        require(0 <= first <= last <= boundary, "invalid cover delta")
        lines[first:last] = [old]
        boundary = first
    return "".join(lines).encode("utf-8")


def prepare(root, stage):
    """Build a private tree from the sealed inputs. Never edit or import the live tree."""
    stage.mkdir()

    def put(name, raw):
        path = stage / name
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_bytes(raw)

    def copy(name, digest):
        raw = checked(root, name, digest)
        put(name, raw)
        return raw

    def group(prefix, hashes):
        for name, digest in hashes.items():
            copy(prefix + name, digest)

    release = json.loads(copy(f"{WORKING}/release.json", RELEASE_SHA))
    receipt = json.loads(copy(f"{PLATE}/verification.json", PLATE_SHA))
    geo = json.loads(copy(f"{REACH}/results/geometry.json", GEOMETRY_SHA))
    delta = json.loads(checked(root, DELTA, DELTA_SHA))
    software = {path.name for path in (root / "tools/working_program").iterdir()
                if path.suffix in (".py", ".json", ".mjs") and path.name != "pins.py"}
    require(software == release["software"].keys(), "changed working program file set")
    group(f"{WORKING}/", release["evidence"])
    group("tools/working_program/", release["software"])
    group("", release["installed"])
    group(f"{PLATE}/", receipt["evidence_sha256"])
    group(f"{PLATE}/operators/", receipt["operators_sha256"])
    copy("tools/working_program/pins.py", "24ae1f1998319ac18b04f545e38bd61af80feb288164e81ee33acfb74c8e891a")
    copy(f"{REACH}/__init__.py", "1d515bd1ca28c3be82f694f3a0e38b290a7a44524273b3d6ddd563b82a9f859a")

    for name in ("inventory", "allowlist"):
        copy(f"slim/architecture/motion_{name}.json", receipt[name + "_file_sha256"])
    plate = json.loads((stage / "slim/architecture/motion_inventory.json").read_bytes())
    working = json.loads((stage / "tools/working_hand/motion_inventory.json").read_bytes())
    motion = working["sources_sha256"]
    require(plate["sources_sha256"] == motion, "motion inventories differ")
    require(not delta.keys() & (motion.keys() | working["working_files_sha256"].keys()),
            "cover delta overlaps the motion sources")
    group("", working["working_files_sha256"])
    # Scan the entire checkout first, including any newly imported project files.
    sources = runpy.run_path(str(stage / "slim/architecture/motion_sources.py"))
    require(sources["table"](root) == motion, "changed motion dependencies")
    group("", {k: v for k, v in motion.items() if k != "requirements.txt#cad"})
    put("requirements.txt", (root / "requirements.txt").read_bytes())

    bodies = runpy.run_path(str(stage / REACH / "reach_bodies.py"))
    original = geo["source_sha256"]
    current = original | {name: entry["current_sha256"] for name, entry in delta.items()}
    actual = bodies["source_hashes"](root)
    changed = sorted(k for k in current.keys() | actual.keys() if current.get(k) != actual.get(k))
    require(not changed, "unrecognized reach inputs " + ", ".join(changed))
    for name, digest in current.items():
        raw = checked(root, name, digest)
        if name not in original:  # A verified later addition has no producer file.
            continue
        if name in delta:
            raw = restore(raw, delta[name]["restore"])
        require(sha256(raw).hexdigest() == original[name], "wrong producer bytes " + name)
        put(name, raw)
    require(bodies["source_hashes"](stage) == original, "wrong producer source table")
    require(sources["table"](stage) == motion, "prepared motion dependencies differ")

    for name in ("contacts", "waypoints", "verify", "direct", "hinges", "controls", "landing", "support"):
        copy(f"{REACH}/results/{name}.json", geo[name + "_sha256"])
    landing = json.loads((stage / REACH / "results/landing.json").read_bytes())
    support = json.loads((stage / REACH / "results/support.json").read_bytes())
    group(f"{REACH}/", {"report.py": geo["report_sha256"], "audit.py": geo["audit_driver_sha256"],
                       "landing.py": geo["contact_method_sha256"], "refit.py": landing["source"]["refit_sha256"],
                       "support.py": support["method_sha256"]})
    # The method key also binds the solver files that assembly never imports.
    files = [f"{REACH}/{name}.py" for name in
             ("reach", "reach_bodies", "reach_model", "reach_paths", "reach_targets", "contact_rules", "paths")]
    files += ["slim/architecture/motion_guard.py", f"{REACH}/personal_targets.json", f"{REACH}/legacy_pinches.json"]
    solver = {name: (root / name).read_bytes() for name in files}
    require(sha256(b"".join(solver.values())).hexdigest() == geo["code_sha256"], "changed reach method")
    for name, raw in solver.items():
        if not (stage / name).exists():
            put(name, raw)
    return geo, release


def replay(root, stage, args):
    geo, release = prepare(root, stage)
    require(not {"slim", "handcad", "tools", "plate_verify", "plate_native", "plate_timing"} & sys.modules.keys(),
            "run the replay command in a fresh interpreter")
    sys.dont_write_bytecode = True
    # Keep site-packages even when the virtual environment lives in the checkout.
    exclude = {root, ROOT, Path(__file__).resolve().parent}
    sys.path[:] = [str(stage), str(stage / PLATE / "operators"),
                   *(p for p in sys.path if p and Path(p).resolve() not in exclude)]
    from slim.architecture import motion_sources
    from tools.working_program import assemble, common, native, reader, receipts

    require(motion_sources.PROJECT == stage and Path(common.__file__).is_relative_to(stage),
            "motion imports outside the prepared tree")
    require(native.native_key(root) == CURRENT_KEY, "wrong current reach key")
    require(native.native_key(stage) == geo["geometry_key"], "wrong prepared reach key")
    proof = stage / WORKING
    reader.load(proof)
    program, overlay = assemble.package(proof, release["evidence"]["active.hinges.json"])
    trace = receipts.compare(proof, program, release["evidence"]["native.synchronized.json"])
    require(trace == common.read(proof / "native_replay.json"), "working measurements differ")
    results = {}
    for name, value in (("program256.json", program), ("profile.overlay.json", overlay)):
        path = stage / name
        common.write(path, value)
        results[name] = path.read_bytes()
        require(results[name] == (proof / name).read_bytes(), "rebuild differs " + name)

    if args.scene:
        import plate_verify
        plate_verify.validate(args.scene, proof, stage / PLATE, PLATE_SHA)
    if args.working:
        from tools.working_program import active, export_check, production_files
        exports = production_files.inspect_exports(args.working, args.bare, args.scene, proof)
        require(exports == common.read(proof / "production_files.json"), "production receipts differ")
        manifest, table, report = export_check.check_export(
            "working", args.working, production_files.WORKING["manifest.json"], active.WIRES["slim/wiring/shapes.npz"], proof)
        guard, _ = export_check.check_pin(manifest, report)
        export_check.readback(guard, manifest, table, report)
        require(dict(report, phase="readback") == common.read(proof / "native_readback.json"),
                "working readback differs")
        print("Verified all three neutral exports and", report["readbacks"], "ordered working-hand reads.")
    # A cover module imported by a future assembler would invalidate this isolation.
    for name, module in tuple(sys.modules.items()):
        if name.startswith(("slim.", "handcad.", "tools.")) or name in ("plate_verify", "plate_native", "plate_timing"):
            require(Path(module.__file__).resolve().is_relative_to(stage), "external project module " + name)
            require(not name.rpartition(".")[2].startswith(("balanced", "organic")), "cover import " + name)
    if args.out:
        args.out.mkdir()
        for name, raw in results.items():
            (args.out / name).write_bytes(raw)
    print("Rebuilt 416 program and pose overlay byte for byte.",
          len(trace["movements"]), "measured routes and", len(trace["edge_sources"]), "native segments.")
    for name, raw in results.items():
        print(sha256(raw).hexdigest(), name)


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--scene", type=Path, help="check the exact neutral 443 Plate export")
    cli.add_argument("--working", type=Path, help="also check the exact neutral 416 export")
    cli.add_argument("--bare", type=Path, help="neutral 412 parent, required with --working")
    save = cli.add_mutually_exclusive_group()
    save.add_argument("--out", type=Path, help="new directory for the two rebuilt JSON files")
    save.add_argument("--stage", type=Path, help="retain the verified replay tree in a new external directory")
    args = cli.parse_args()
    if bool(args.working) != bool(args.bare) or (args.working and not args.scene):
        cli.error("use --working and --bare together with --scene")
    for name in ("out", "stage"):
        target = getattr(args, name)
        if target and (target.exists() or target.is_symlink()):
            cli.error(f"--{name} must be a new directory")
        if target and not target.parent.is_dir():
            cli.error(f"--{name} needs an existing parent directory")
    if args.stage and args.stage.resolve().is_relative_to(ROOT):
        cli.error("--stage must be outside the source tree")
    with TemporaryDirectory(prefix="hand20-replay-") as tmp:
        stage = Path(tmp).resolve() / "hand20"
        replay(ROOT, stage, args)
        if args.stage:
            # Only publish the isolated inputs after every requested check succeeds.
            shutil.copytree(stage, args.stage)


if __name__ == "__main__":
    main()
