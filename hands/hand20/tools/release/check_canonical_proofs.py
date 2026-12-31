"""Read-only, dependency-free byte audit of the frozen R120 L8 evidence.

Run from any directory. This checks published SHA-256 identities; it does not
rebuild geometry, replay collisions/dynamics, or confer any release approval.
The trust roots below are the reviewed R120 L8 receipt digests, not signatures.
"""
from __future__ import annotations

import argparse
from hashlib import sha256
import json
import math
from pathlib import Path
import re

ROOT = Path(__file__).resolve().parents[2]
PREFIX = "verification/"
WORK = PREFIX + "working416/"
PLATE = PREFIX + "plate443/"
DRIVE = PREFIX + "drive_loss/"
CMC = PREFIX + "cmc_interference/"
SOFTWARE = "tools/working_program/"
RELEASE = "696bce0fa6a28483e06f910e1e8b3313f636890a8177af33b9cecbc9f815acf7"
PLATE_RECEIPT = "e13f7d43bf224e8e04ee02d80a4548fd29f375f1c5794bf7a4aec4b08221b3a6"
PINS = "24ae1f1998319ac18b04f545e38bd61af80feb288164e81ee33acfb74c8e891a"
GEOMETRY = "8f1a1859c20b5b6a6be14f323f637636a0151caf421d27bbd6d06f3177a46e2c"
COVER_DELTA = "79963b9e7f539b89e7557bf9880c742e6c046debf87985098a29d666b62bb5b7"
INDEXES = {
    PLATE: ("8f5fdf2317f3c6c905d4eafba7be5e61d6896f650f05b78d3c3443b7264f5a71", 24),
    DRIVE: ("fd470ffdc5a8fd6d3880c696b76307ed791c58e9cdf3abbfb6ccfcab0d8d04a8", 6),
    CMC: ("7174156ab79f8bfcf85d254da4f4c6fcda56c14363f39cafc8d8960a3da87cbd", 5),
}
HEX = re.compile(r"[0-9a-f]{64}")
KERNEL = {"cadquery", "cadquery-ocp", "numpy", "trimesh"}


def require(ok, why):
    if not ok:
        raise ValueError(why)


def relative(name):
    require(type(name) is str and bool(name) and "\\" not in name and ":" not in name
            and not any(p in ("", ".", "..") for p in name.split("/")),
            f"unsafe relative path: {name!r}")
    return name


def expected_hash(value):
    require(type(value) is str and HEX.fullmatch(value), f"malformed SHA-256: {value!r}")
    return value


def no_duplicates(pairs):
    result = {}
    for key, value in pairs:
        require(key not in result, f"duplicate JSON key: {key}")
        result[key] = value
    return result


def json_object(raw):
    def bad_constant(value):
        raise ValueError(f"nonfinite JSON constant: {value}")

    def finite_float(value):
        number = float(value)
        require(math.isfinite(number), f"nonfinite JSON number: {value}")
        return number

    result = json.loads(raw, object_pairs_hook=no_duplicates, parse_constant=bad_constant,
                        parse_float=finite_float)
    require(type(result) is dict, "expected a JSON object")
    return result


def digest_table(obj, count=None):
    require(type(obj) is dict and (count is None or len(obj) == count), "wrong digest table size/type")
    return {relative(name): expected_hash(sha) for name, sha in obj.items()}


def checksum_index(raw, count):
    table = {}
    for row in raw.decode("utf-8").splitlines():
        match = re.fullmatch(r"([0-9a-f]{64})  (.+)", row)
        require(match is not None, f"malformed checksum row: {row!r}")
        sha, name = match.groups()
        relative(name)
        require(name not in table, f"duplicate checksum path: {name}")
        table[name] = sha
    return digest_table(table, count)


def kernel_sha(raw):
    lines = [line.replace(" ", "") for line in raw.decode("utf-8").splitlines()
             if line.split("=")[0].strip() in KERNEL]
    require(len(lines) == len(KERNEL) and {line.split("=")[0] for line in lines} == KERNEL,
            "missing or duplicate CAD requirement pins")
    return sha256("\n".join(sorted(lines)).encode()).hexdigest()


def restore(raw, edits):
    require(type(edits) is list, "malformed cover delta")
    lines = raw.decode("utf-8").splitlines(keepends=True)
    boundary = len(lines)
    for first, last, old in reversed(edits):
        require(type(first) is int and type(last) is int and type(old) is str
                and 0 <= first <= last <= boundary, "invalid cover delta")
        lines[first:last] = [old]
        boundary = first
    return "".join(lines).encode("utf-8")


class Audit:
    """Never import project code before hashing; reject symlinks and conflicting pins."""

    def __init__(self, root):
        self.root = Path(root).resolve(strict=True)
        require(self.root.is_dir(), "HAND20 root is not a directory")
        self.checked = {}

    def file(self, name):
        path = self.root / relative(name)
        require(path.resolve() == path and path.is_file(), f"missing or indirect input: {name}")
        return path.read_bytes()

    def pinned(self, name, expected):
        expected_hash(expected)
        require(name not in self.checked or self.checked[name] == expected,
                f"conflicting input pins: {name}")
        raw = self.file(name)
        require(sha256(raw).hexdigest() == expected, f"changed input: {name}")
        self.checked[name] = expected
        return raw

    def group(self, prefix, table, count=None):
        for name, sha in digest_table(table, count).items():
            self.pinned(prefix + name, sha)

    def index(self, prefix, expected, count):
        table = checksum_index(self.pinned(prefix + "SHA256SUMS", expected), count)
        self.group(prefix, table, count)
        return table


def check(root=ROOT):
    audit = Audit(root)

    release = json_object(audit.pinned(WORK + "release.json", RELEASE))
    require(release.get("schema") == "hand20.r120l8.release.v1"
            and release.get("variant") == "working" and release.get("motor_approval") is False
            and release.get("physical_release") is False, "wrong working-release scope")
    audit.group(WORK, release["evidence"], 26)
    software = digest_table(release["software"], 27)
    actual = {p.name for p in (audit.root / SOFTWARE).iterdir()
              if p.suffix in (".py", ".json", ".mjs") and p.name != "pins.py"}
    require(actual == software.keys(), "changed working-program software file set")
    audit.group(SOFTWARE, software, 27)
    audit.group("", release["installed"], 18)
    audit.pinned(SOFTWARE + "pins.py", PINS)
    program = json_object(audit.pinned(WORK + "program256.json", release["evidence"]["program256.json"]))
    require(program.get("motor_approval") is False and program.get("physical_release") is False,
            "wrong working-program scope")

    indexes = {prefix: audit.index(prefix, expected, count)
               for prefix, (expected, count) in INDEXES.items()}
    plate = json_object(audit.pinned(PLATE + "verification.json", PLATE_RECEIPT))
    require(plate.get("schema") == "hand20.plate.verification.v1"
            and plate.get("motor_approval") is False and (plate.get("hinges"), plate.get("moves"),
            plate.get("ordered_readbacks"), plate.get("signed_direction_cases")) == (20, 44, 88, 176),
            "wrong Plate receipt scope or coverage")
    for name, sha in digest_table(plate["evidence_sha256"], 6).items():
        require(indexes[PLATE].get(name) == sha, f"Plate evidence index mismatch: {name}")
    for name, sha in digest_table(plate["operators_sha256"], 4).items():
        require(indexes[PLATE].get("operators/" + name) == sha, f"Plate operator index mismatch: {name}")
    inherited = checksum_index(audit.pinned(PLATE + "operators/inherited.sha256",
                                  plate["operators_sha256"]["inherited.sha256"]), 10)
    require(all(indexes[PLATE].get("original_hinges/" + name) == sha
                for name, sha in inherited.items()), "inherited Plate hinge index mismatch")

    drive = json_object(audit.pinned(DRIVE + "evidence/summary.json", indexes[DRIVE]["evidence/summary.json"]))
    require(drive.get("simulation_only") is True and drive.get("motor_or_safety_approval") is False,
            "wrong drive-loss scope")
    stop = json_object(audit.pinned(CMC + "stop.json", indexes[CMC]["stop.json"]))
    require(stop.get("action") == "HOLD" and all(stop.get(field) is False for field in
            ("grants_permission", "independent_jog_approved", "motor_approval",
             "load_qualified", "physical_release")), "CMC stop scope changed")
    sources = checksum_index(audit.pinned(CMC + "sources.sha256", indexes[CMC]["sources.sha256"]), 35)
    audit.group("", sources, 35)

    # The native motion inventories bind the actual CAD dependency files.
    plate_inventory = json_object(audit.pinned("slim/architecture/motion_inventory.json",
                                               plate["inventory_file_sha256"]))
    audit.pinned("slim/architecture/motion_allowlist.json", plate["allowlist_file_sha256"])
    working_inventory = json_object(audit.pinned("tools/working_hand/motion_inventory.json",
                                                release["installed"]["tools/working_hand/motion_inventory.json"]))
    require(plate_inventory.get("variant") == "mechanical" and working_inventory.get("variant") == "working"
            and plate_inventory.get("skeleton_sha256") == working_inventory.get("skeleton_sha256")
            == release["parents"]["skeleton_sha256"], "wrong inventory variant or skeleton")
    motion = digest_table(working_inventory["sources_sha256"], 41)
    require(plate_inventory["sources_sha256"] == motion, "motion source tables differ")
    require(working_inventory["parents"] == release["parents"], "working parent provenance differs")
    require(sha256(json.dumps(motion, sort_keys=True).encode()).hexdigest()
            == release["parents"]["sources_table_sha256"], "motion source-table digest differs")
    pins = dict(motion)
    require(kernel_sha(audit.file("requirements.txt")) == pins.pop("requirements.txt#cad"),
            "CAD package pins changed")
    audit.group("", pins, 40)
    working_sources = digest_table(working_inventory["working_files_sha256"], 7)
    audit.group("", working_sources, 7)

    # Reach used a wider source table; the reviewed cover-only delta restores its exact producer.
    geo = json_object(audit.pinned("slim/reach/results/geometry.json", GEOMETRY))
    delta = json_object(audit.pinned("tools/replay_motion/cover_delta.json", COVER_DELTA))
    original = digest_table(geo["source_sha256"], 51)
    require(geo.get("released") is False and len(delta) == 9
            and len(set(delta) - set(original)) == 1
            and not set(delta) & (set(motion) | set(working_sources)), "wrong cover overlay scope")
    for name in sorted(set(original) | set(delta)):
        if name not in delta:
            audit.pinned(name, original[name])
        else:
            item = delta[name]
            raw = audit.pinned(name, item["current_sha256"])
            if name in original:
                require(sha256(restore(raw, item["restore"])).hexdigest() == original[name],
                        f"cover producer reconstruction differs: {name}")
    return {
        "schema": "hand20.r120l8.byte_audit.v1",
        "status": "identity_verified",
        "scope": "raw-byte provenance only; no CAD, collision, dynamics, or physical replay",
        "unique_files": len(audit.checked),
        "working": {"release": 1, "evidence": 26, "software": 27, "installed": 18, "pins": 1},
        "plate_index_records": 24, "drive_loss_index_records": 6, "cmc_index_records": 5,
        "cmc_source_records": 35, "motion_source_records": 41, "working_source_records": 7,
        "reach_current_records": 52, "restored_cover_records": 8,
        "not_checked": ["export bytes/mesh geometry", "live runtime/dependency versions",
                        "discovery of newly added source files outside the checked sets",
                        "collision or dynamics reruns", "pickup_load external replay archive",
                        "other archive-dependent studies", "physical qualification"],
        "motor_approval": False, "physical_release": False,
    }


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", type=Path, default=ROOT, help="HAND20 source root")
    args = parser.parse_args(argv)
    try:
        result = check(args.root)
    except (OSError, ValueError, TypeError, KeyError, RuntimeError) as exc:
        parser.exit(2, f"R120 L8 byte audit refused: {exc}\n")
    print(json.dumps(result, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
