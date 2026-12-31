# Working 416 Motion Program — Offline Verification & Playback (`verification/working416`)

This directory (`verification/working416/`) holds the exact 27 immutable proof files pinned by `tools/working_program/pins.py` (`release.json` + all 26 files in `release.json["evidence"]`) for the canonical **HAND20 R120 L8** (`-120°` roll, `+8°` seat cant) 416-part working hand (`skeleton_sha256 = f73037e5c20567623caaef7aa307417fd6bacef3d74b0de211ba2c0d6f29072e`, `wire_stamp = 0ba8aacb2a20a409`).

It allows offline validation and read-only trajectory/glTF wire playback directly from a clean source checkout **without** downloading multi-GB STEP/GLB exports or running a collision engine.

## Scope & Safety Limits
- **Nominal digital motion only:** `motor_approval: false`, `physical_release: false`. Not motor commands, not physical or load qualification.
- **`round_ok` is display-only:** Terminal thumb pitch exceeds the strict 80° contact limit; `open>round_ok` stages through `ready_ok` (`active.display.json`).
- **Negative timing & contact controls preserved:**
  - `active.viewer.json` preserves the original negative timing collision (`plate_index_dip_cup` vs `thumb_ip_pad`) that motivated `ready_ok` staging.
  - `input_tests.json` preserves all 28 negative timing/input rejections and signed-lag checks.
  - `tools/working_program` fails closed (exit `2`, `0` stdout bytes) if any of the 27 proof files, 18 installed repo files, or 27 software files is missing or altered.

## Reproducible Commands (Run from `hands/hand20`)

Always pass the explicit `--proof verification/working416` path in a source checkout. The frozen reader’s default refers to the earlier external proof location; do not modify the pinned reader or its seal to change that default.
```sh
# 1. Validate all 27 proof files, 18 installed files, 27 software files, and native allowlist parity
python3 -B -m tools.working_program validate --proof verification/working416

# 2. List all 56 verified routes (44 native + 12 display; 336 signed timing cases)
python3 -B -m tools.working_program list --proof verification/working416

# 3. Read a verified timed path (-10% / 0% / +10% stress)
python3 -B -m tools.working_program path 'open>round_ok' --stress -10 --proof verification/working416

# 4. Sample one progress point with rigid glTF transforms and all 25 solved wire centerlines
python3 -B -m tools.working_program path 'open>round_ok' --stress -10 --s 0.5 --transforms --proof verification/working416
```
