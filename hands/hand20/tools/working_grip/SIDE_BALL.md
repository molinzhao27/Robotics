# `tools.working_grip.side_ball` — Locked Option C SIDE Ball Pickup (`M4_side231` vs `M3_side230`)

> **Simulation-only research replay (`analysis_only_simulation: true`, `no_bench_or_hardware_claim: true`, `no_deformable_wire_claim: true`).** Not motor commands, not bench-tested hardware, and not a deformable moving-wire proof (full moving-wire replay runs separately on PC).

## What This Replays
- **Task:** Zero-tilt side pickup (`sphere_side`, `across = True`) of a `36 mm` (`r = 18 mm`, `32 g`) ball sitting on a `95 mm` stand, using the verified 416-part Option C working-hand export (`361` solids + `55` reference wires).
- **Effective Friction (Corrected from Upstream `mu = 0.35` Mislabel):** `M4_side231` (including the `24/24` holdout run and `nominal` `58.22581 mm` / `0.12126 N·m`) runs with `mu = None`, `soft_mu = None`, which inherits `contact.sliding_friction = 0.25` from `slim/simulation/assumptions.json`. In the compiled MuJoCo model, actual hand↔object pair contact friction is **`0.25`** (both soft pads and hard CAD geoms; `elastomer_friction = 0.55` is not applied unless `soft_mu` is explicitly passed), while stand/table↔object support friction is `0.65`. Earlier `mu = 0.35` citations in `side231`/`side-wires233`/`compare236` summaries were a wrong label for the `24/24` set; the smaller `r = 18 mm` ball and tighter `±1.2 mm` holdout box still differ from `r = 20 mm` `±2.2 mm` studies.
- **Winner (`M4_side231`, `fp = ae8bbc05a88ea74f…`):** Keeps the exact `M3_side230` finger/thumb joint angles and adds two simple open-loop fixes:
  1. **`-0.50 mm` tangential palm shift (`along`):** moves `plate_middle_dip_cup` clear of the stand rim during late close.
  2. **`+0.10 s` thumb close delay:** lets index and middle seat before the thumb opposes, preventing late-hold ball roll.
- **Preserved baseline & holdout set:** Keeps `M3_side230` recoverable alongside `M4_side231` and embeds the locked 24-case uniform stratified 3D holdout array (`seed = 231`, `±1.2 mm`, 3 per octant, `SHA-256 = 1c76e799268ce0dc…`). In `side231`, `M3` scored `22/24` (failing `h24_o0_+++_0` on stand graze and `h24_o4_-++_1` on `44.2°` roll) while `M4` scored `24/24` (`0` drops, max spin `4.7°`) and `5/5` physics controls (`half_step_dt0.0005`, `unpowered_limp`, `release`, `held_open`, `low_friction_mu0.08`).

## Commands
Fast equivalence check (`nominal` + the two `M3` failure cases `h24_o0_+++_0`, `h24_o4_-++_1`):
```bash
OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 NUMEXPR_NUM_THREADS=1 \
nice -n 15 python -B -m tools.working_grip.side_ball \
  --manifest <WORKING_416_DIR>/manifest.json \
  --expected-manifest-sha256 <64_HEX_MANIFEST_SHA256> \
  --expected-wire-stamp <WIRE_STAMP> \
  --mode equivalence \
  --out-dir <OUT_DIR>
```
Pass `--mode controls` for nominal + 5 physics controls, or `--mode full` for nominal + all 24 paired holdouts + all 5 controls. Add `--bare-parent/--bare-sha256/--plate-parent/--plate-sha256` for full parent cryptographic re-verification, and `--holdout24-lock <FILE>` to verify an external lock file against the embedded hash.

## Offline Unit Tests
```bash
pytest -q hands/hand20/tools/working_grip/test_side_ball.py
```
