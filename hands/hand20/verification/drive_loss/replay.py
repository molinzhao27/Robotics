"""Validate the supplied HAND20 inputs or replay both numerical drive cutoffs."""
import argparse
import os
from pathlib import Path
import sys

HERE = Path(__file__).resolve().parent
HAND = HERE.parents[1]
PICKUP = HERE.parent / "pickup_load"
sys.path.insert(0, str(HERE))
from check import CASES, EVIDENCE, analyze, digest, read, require, verify

# Pin only the imported pickup implementation, its two commands and the neutral export identities.
PICKUP_FILES = {
    "scene.py": "9bd27b3499268f87e72e2217f0a9858d41c064485f48879d98efede3a230c753",
    "screen.py": "50b12eecc5a7a1229a020552eb33b4c5091e223ed821631d194b7fdbfcd4915f",
    "verify.py": "c0aaad21e6c58f651f775d01b1814cd69b1e9118c949cce72a2c6e307ca6cf6d",
    "fit_stop.json": "3d0ffb02827bdf566d948c9bbd5984fd7c7dddc595db9230d4c0af7fa9d95ab8",
    "fit_strip.json": "60c8a08afe44b4b4e3d21dd4a3b25a2ecb264bd89ee6854539c3d28643ed9847",
    "inputs.json": "9872a1eb0e9a3854c9761eb9c1ac40c58f2aa5cfb12470ba319f69f5c7272ecc",
}
PROFILE_FILES = {
    "fit_stop_75_nominal": "b9fcd15d6441829f75b31bfb00c36bb6b811e1ec54a6be8325f177966b5fda5a",
    "fit_strip_32_nominal": "2e312588d45aaddf90ba5ddee205fd59bdeec86faccb98a9c0dc848bf668d190",
}


def validate_sources(meta):
    for name, expected in PICKUP_FILES.items():
        require(digest(PICKUP / name) == expected, f"changed pickup file {name}")
    inventory = PICKUP / "native.sha256"
    require(digest(inventory) == meta["native_source_sha256"], "native inventory")
    files = {p:h for h,p in (line.split("  ", 1) for line in inventory.read_text().splitlines())}
    require(len(files) == 33 and set(meta["changed_files"]) <= files.keys(), "native coverage")
    # The receipt identifies the two exact newer modules present for the original fault run.
    files.update(meta["changed_files"])
    files.update(meta["additional_pins"])
    for name, expected in files.items():
        require(digest(HAND / name) == expected, f"changed model input {name}")


def validate_exports(roots, meta):
    pins = read(PICKUP / "inputs.json")
    require(pins["working"] == meta["manifest_sha256"] and
            pins["wire_stamp"] == meta["wire_stamp"], "different working hand")
    for name, path in roots.items():
        require(digest(path / "manifest.json") == pins[name], f"{name} manifest")
    for relative, expected in pins["files"].items():
        kind, name = relative.split("/", 1)
        require(digest(roots[kind] / name) == expected, f"changed export {relative}")
    require((roots["working"] / "SHA256SUMS").is_file(), "missing working export checksums")


def validate_pickups(proof, meta):
    require(digest(proof / "model.json") == meta["sealed_model_sha256"], "pickup model")
    status = read(proof / "summary.json")
    require(status["working_manifest_sha256"] == meta["manifest_sha256"] and
            status["wire_stamp"] == meta["wire_stamp"], "pickup summary identity")
    for name, grams, *_ in CASES:
        key = f"{name}_{grams}_nominal"
        record = read(EVIDENCE / (key + ".json"))
        approved = status["frozen_ladders"][name]["checked_pickup_g"]
        require((grams in approved) == record["native_pickup_checks"], "pickup check scope")
        require(digest(proof / "screen" / (key + ".json")) == record["source_screen_sha256"],
                f"different pickup record {key}")
        require(digest(proof / "traces" / (key + ".npz")) == record["source_trace_sha256"],
                f"different powered trajectory {key}")
        require(digest(proof / "profile_trace" / "screen" / (key + ".json")) == PROFILE_FILES[key],
                f"different joint profile {key}")


def replay(roots, proof, output, expected):
    require(not output.exists() and output.parent.is_dir(), "choose a fresh output directory")
    for base in [HERE, PICKUP, proof, *roots.values()]:
        require(base not in output.parents, "output must be separate from the inputs")
    # Configure the existing pickup modules before their first import.
    for name, path in roots.items():
        os.environ["R120_" + name.upper()] = str(path)
    os.environ.update(HAND20_ROOT=str(HAND), R120_SOURCE=str(HAND),
                      R120_PINS=str(PICKUP / "inputs.json"), R120_OUT=str(output / "scene"))
    for var in ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS",
                "NUMEXPR_NUM_THREADS", "BLIS_NUM_THREADS", "VECLIB_MAXIMUM_THREADS"):
        os.environ[var] = "1"
    sys.path[1:1] = [str(HAND), str(PICKUP)]
    from scene import Scene, OUT, write
    from _dynamics import run

    output.mkdir()
    scene = Scene()
    require(read(OUT / "model.json") == read(proof / "model.json"), "compiled hand changed")
    cases = []
    for case in CASES:
        name, grams = case[:2]
        run(scene, name, grams, proof, output)
        cases.append(analyze(output, *case))
        for ext in (".json", ".csv"):
            name_on_disk = f"{name}_{grams}_nominal{ext}"
            require(digest(output / name_on_disk) == digest(EVIDENCE / name_on_disk),
                    f"replay differs from original {name_on_disk}")
    require(cases == expected, "derived events differ")
    write(output / "comparison.json", dict(simulation_only=True, matched_records=4,
          original_receipt_sha256=digest(HERE / "SHA256SUMS"), trials=cases))
    print("Both replay histories and case records match the supplied evidence.")


def absolute(value):
    path = Path(value).expanduser()
    if not path.is_absolute():
        raise argparse.ArgumentTypeError("provide an absolute path")
    return path.resolve()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for kind in ("bare", "plate", "working"):
        parser.add_argument("--" + kind, required=True, type=absolute, help=f"neutral {kind} export directory")
    parser.add_argument("--pickup", required=True, type=absolute, help="upstream pickup proof directory")
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--check-inputs", action="store_true", help="check identities without constructing a scene")
    mode.add_argument("--output", type=absolute, help="run numerical replay into a new directory")
    args = parser.parse_args()
    roots = dict(bare=args.bare, plate=args.plate, working=args.working)
    try:
        expected = verify()
        meta = read(EVIDENCE / "inputs.json")
        validate_sources(meta)
        validate_exports(roots, meta)
        validate_pickups(args.pickup, meta)
        print("Validated the source inputs, neutral export identities and two upstream trajectories.")
        if args.output is not None:
            replay(roots, args.pickup, args.output, expected)
    except (OSError, ValueError, KeyError, TypeError, ImportError) as error:
        parser.exit(1, f"Drive-loss replay stopped — {error}\n")


if __name__ == "__main__":
    main()
