# Replay R120 L8 motion

Run from `hands/hand20` in the core environment from [the reproduction guide](../../docs/reproduce.md). Each command starts a fresh interpreter. The replay works offline with the checked-in sources. The export checks additionally need the exact neutral export directories.

```sh
# Rebuild and compare the checked-in 416 program and pose overlay.
python -B tools/replay_motion/rebuild.py

# Check the Plate export with the original verifier.
python -B tools/replay_motion/rebuild.py --scene dist/slim/mechanical

# Check all three neutral exports and both motion readers.
python -B tools/replay_motion/rebuild.py --scene dist/slim/mechanical \
  --working dist/slim/working --bare dist/slim/mechanism

# Change each input in turn and test incomplete and mixed source trees.
python -B tools/replay_motion/regression.py
```

Without a save option, the temporary tree is discarded. Use `--out "output/rebuilt motion"` to save just the two files below, or `--stage` to retain the prepared input tree and both rebuilt files. Use a new directory under an existing parent. The command checks every requested input and result before saving.

| Rebuilt file | Expected SHA-256 |
| --- | --- |
| `program256.json` | `2ac2b141c2a092dd7b45f3d02f0602f240517d315aa078c186094be82e7e30c0` |
| `profile.overlay.json` | `b27195b97130c57997623db35fee64ab4d797b29b651b91d0bba6117abff054d` |

## Inspect the prepared files

Put the stage outside the source tree. This example keeps it for an independent run of the unchanged Plate command. Creating and comparing the stage works without exports. Set `plate` to the absolute path of the exact neutral export before running the Plate check.

```sh
scratch=$(mktemp -d)
stage="$scratch/verified motion"
python -B tools/replay_motion/rebuild.py --stage "$stage"
cmp "$stage/program256.json" verification/working416/program256.json
cmp "$stage/profile.overlay.json" verification/working416/profile.overlay.json

plate="$PWD/dist/slim/mechanical"
(
  cd "$stage" || exit 1
  export PYTHONPATH="$PWD${PYTHONPATH:+:$PYTHONPATH}"
  python -B -m tools.working_program validate --proof verification/working416
  python -B verification/plate443/operators/plate_verify.py --scene "$plate" \
    --proof verification/working416 --save verification/plate443 \
    --receipt-sha e13f7d43bf224e8e04ee02d80a4548fd29f375f1c5794bf7a4aec4b08221b3a6
)
```

The stage contains only the authenticated replay inputs and outputs. Keep it separate from a CAD checkout and leave the installed audits intact.

## What is checked

The original reach key includes every direct Python file under `handcad/` and `slim/`, plus three architecture files. Seam changed three and added one after the reach audit. Pearl later changed five more. Neither motion inventory uses these nine files. The released reader still works on the current source. Direct `assemble.package` and `plate_verify.py` there correctly refuse with `wrong reach source`.

1. Replay verifies the working release, Plate receipt, reach geometry record, software, installed files, solver method and evidence. The original scanners must find all 52 current reach inputs and the same 41 motion dependencies in both inventories.
2. The current reach table must match the producer table with exactly the nine changes in [cover_delta.json](cover_delta.json). In a disposable copy, replay restores eight files and omits the verified later addition. All 51 producer hashes must then match `slim/reach/results/geometry.json`. The motion table must remain unchanged. Seam and Pearl modules must remain outside the imported motion code.
3. The original reader, assembler and measurement comparison verify the geometry key, wires, poses, contacts, hinge results and signed timing evidence. Replay compares both output files to the release bytes and the 44 native routes and 38 segments to the recorded measurements. The direct `near_ok>round_ok` leg stays rejected.
4. With `--scene`, replay calls the original `plate_verify.validate` with its frozen receipt. The other two export options also check the 412, 443 and 416 production files and the working export readback. A fresh export can have different hashes even at the same pose. Solid counts come from the authenticated receipts.

These checks cover nominal digital replay. They do not regenerate CAD, resweep collisions, measure a physical hand or confer motor or load approval.

## Reviewing a later cover update

Record both complete source tables before changing the replay package. Recover the original inputs from the last supported checkout using `--stage`. Compare the new checkout with that producer using the frozen `reach_bodies.source_hashes` and `motion_sources.table`. A change to either motion inventory, a motion dependency, an imported cover or the reach method needs a new engineering audit.

Pair each reviewed cover's exact producer hash from `geometry.json` with the new `current_sha256` in `cover_delta.json`. A new file has no producer entry or `restore` list. For replacements, split UTF-8 source into lines with endings retained and run `difflib.SequenceMatcher(None, current, producer, autojunk=False)`. Store every non-equal opcode as `[current_start, current_stop, producer_text]` in ascending order with zero-based half-open indices. Apply edits in reverse and verify the original bytes. Write paths in sorted order with two-space JSON indentation, `ensure_ascii=False` and a final LF.

Review the entire difference before updating `DELTA_SHA` and the single `CURRENT_KEY` from `native.native_key`. Keep the producer key, receipts and motion code unchanged. Rerun the checks above and verify that the old checkout, partial rollbacks and other mixed inputs are refused.
