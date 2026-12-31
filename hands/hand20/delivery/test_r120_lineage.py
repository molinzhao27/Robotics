"""Exercise the same provenance failures at staging and package recheck."""
from __future__ import annotations

import hashlib
import io
import json
import sys
import tempfile
import unittest
import zipfile
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import assemble_stage  # noqa: E402
import check  # noqa: E402
from test_delivery import release  # noqa: E402


def substituted_bank(bank: bytes) -> bytes:
    """Keep a valid NPZ and the exact stamp, but change a solved coordinate."""
    out = io.BytesIO()
    with zipfile.ZipFile(io.BytesIO(bank)) as src, zipfile.ZipFile(out, "w", zipfile.ZIP_DEFLATED) as dst:
        changed = next(k for k in src.namelist() if k.endswith(".nodes.npy"))
        for name in src.namelist():
            raw = src.read(name)
            if name == changed:
                raw = raw[:-8] + bytes([raw[-8] ^ 1]) + raw[-7:]
            dst.writestr(name, raw)
    return out.getvalue()


def exercise_lineage(root: Path) -> dict:
    """Only call on a disposable copy of the metadata and wire files."""
    variants = root / "dist/slim"
    bare, plate, working = (variants / v / "manifest.json" for v in ("mechanism", "mechanical", "working"))
    proof = working.with_name("working_hand.json")
    profile = root / "slim/architecture/profile.json"
    summary = root / "slim/wiring/summary.json"
    bank = root / "slim/wiring/shapes.npz"
    record = json.loads(proof.read_bytes())
    checks = {"stage": assemble_stage.validate_r120_stage_inputs,
              "release": lambda path: check.check_r120_only(path, {})}
    for reader, validate in checks.items():
        errors = validate(root)
        if errors:
            raise AssertionError((reader, "unmodified inputs", errors))

    rejected = {}

    def reject(label, expected, edits):
        before = {path: path.read_bytes() if path.exists() else None for path in edits}
        try:
            for path, data in edits.items():
                if data is None:
                    path.unlink()
                else:
                    path.parent.mkdir(parents=True, exist_ok=True)
                    path.write_bytes(data if isinstance(data, bytes) else json.dumps(data).encode())
            for reader, validate in checks.items():
                errors = validate(root)
                if not any(expected in error for error in errors):
                    raise AssertionError((reader, label, expected, errors))
                rejected.setdefault(label, {})[reader] = next(e for e in errors if expected in e)
        finally:
            for path, raw in before.items():
                if raw is None:
                    path.unlink(missing_ok=True)
                else:
                    path.write_bytes(raw)

    for path in (profile, bare, plate, working, proof, bank, summary):
        label = path.relative_to(root).as_posix()
        reject("missing " + label, label, {path: None})
    reject("substituted profile", "active R120 L8 profile", {profile: profile.read_bytes() + b"\n"})
    reject("malformed proof", "cannot read", {proof: b"{"})
    reject("false comparison", "proof counts", {proof: dict(record, proof=dict(record["proof"], altered=1))})
    reject("non-object parents", "malformed parents", {proof: dict(record, parents=[1])})
    for field in ("wire_stamp", "sources_table_sha256", "skeleton_sha256", "bare_manifest_sha256",
                  "plate_manifest_sha256"):
        parents = dict(record["parents"])
        value = parents.pop(field)
        reject("absent " + field, field, {proof: dict(record, parents=parents)})
        parents[field] = "9" * len(value)
        reject("wrong " + field, field, {proof: dict(record, parents=parents)})
    reject("wrong child hash", "manifest_sha256", {proof: dict(record, manifest_sha256="9" * 64)})
    reject("wrong wire summary", "wire_stamp", {summary: dict(json.loads(summary.read_bytes()), stamp="9" * 16)})
    reject("stale solver source", "routes.py", {bank.with_name("routes.py"): b"# changed\n"})
    reject("wrong render stamp", "wire_stamp", {root / "dist/renders/bad.json": {"wire_stamp": "9" * 16}})
    for path in (bare, plate, working):
        reject("contradictory stamp " + path.parent.name, "disagree on wire_stamp",
               {path: dict(json.loads(path.read_bytes()), wire_stamp="9" * 16)})
    data = json.loads(plate.read_bytes())
    reject("missing table", "malformed sources_sha256", {plate: dict(data, sources_sha256=None)})
    reject("malformed manifest", "expected a JSON object", {plate: b"[]"})
    # Update the table digest and the hash of its containing manifest. Agreement between documents
    # alone cannot distinguish a different bank carrying the original stamp.
    changed = substituted_bank(bank.read_bytes())
    reject("substituted NPZ", "shapes.npz", {bank: changed})
    sources = dict(data["sources_sha256"])
    sources["slim/wiring/shapes.npz"] = hashlib.sha256(changed).hexdigest()
    other = json.dumps(dict(data, sources_sha256=sources)).encode()
    parents = dict(record["parents"], plate_manifest_sha256=hashlib.sha256(other).hexdigest(),
                   sources_table_sha256=hashlib.sha256(json.dumps(sources, sort_keys=True).encode()).hexdigest())
    reject("substituted NPZ with updated table and proof", "approved solved bank",
           {plate: other, proof: dict(record, parents=parents), bank: changed})
    data = json.loads(bare.read_bytes())
    row = next(r for r in data["parts"] if r["name"].startswith("loom_"))
    row["stl_sha256"] = "9" * 64
    raw = json.dumps(data).encode()
    parents = dict(record["parents"], bare_manifest_sha256=hashlib.sha256(raw).hexdigest())
    reject("mixed bare loom with updated proof", "loom rows differ", {bare: raw, proof: dict(record, parents=parents)})
    return rejected


class TestR120Lineage(unittest.TestCase):
    def test_relocated_size_recheck_and_measurements(self):
        import build
        import package
        from common import load_config
        from test_delivery import put

        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory) / "hand20"
            release(root)
            config = load_config()
            for pdf in (root / "dist/print/size-check").glob("*.pdf"):
                put(root, "docs/size-check/" + pdf.name, pdf.read_bytes())
            sources = {"slim/palm.py": check.sha256(root / "slim/palm.py")}
            widths = put(root, "docs/size-check/widths.json", json.dumps({"status": "final", "sources": sources}))
            plate = check.sha256(root / "dist/slim/mechanical/manifest.json")
            evidence = {"schema": "hand20.size-check.recheck.v1", "sources": sources,
                        "widths_sha256": check.sha256(widths),
                        "robot_inputs": [{"variant": "mechanical", "manifest_sha256": plate}]}
            note = put(root, "docs/size-check/widths.recheck.json", json.dumps(evidence))
            ok, missing, errors, _ = build.build(root, config)
            self.assertTrue(ok, (missing, errors))
            archive = root.parent / "relocated.zip"
            ok, _, errors = package.create(root, archive, config)
            self.assertTrue(ok, errors)
            with zipfile.ZipFile(archive) as bundle:
                for path in (widths, note):
                    self.assertEqual(bundle.read("hand20/" + path.relative_to(root).as_posix()), path.read_bytes())
            ok, _, errors, _ = package.verify(archive, config, require_release=True)
            self.assertTrue(ok, errors)
            note.write_bytes(note.read_bytes() + b"\n")
            errors, _ = check.check(root, config)
            self.assertTrue(any("inventory.json no longer matches" in err for err in errors), errors)

    def test_shared_reader_rejects_broken_lineage(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            release(root)
            exercise_lineage(root)


if __name__ == "__main__":
    unittest.main()
