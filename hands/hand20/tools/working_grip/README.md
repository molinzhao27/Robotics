# `tools.working_grip` — Self-Contained Deterministic Replay for the 416-Part Option C Working Hand

> **Analysis-only simulation (`analysis_only_simulation: true`, `eligible_or_publishable: false`, `controller_or_hardware_claim: false`).** Replays the two locked Option C simulated grips (`grip224` ball + `grip225` standing card-shaped block) verbatim against a verified 416-part `tools.working_hand` export. Not motor commands, and not a hardware, thermal, manufacturing, or certification claim.

## What Is Replayed (Deterministic Repeats of Locked Cases)
All cases are **deterministic repeats** of the original locked studies (not fresh unseen splits):
1. **Locked `grip224` ball (`fixed_dd+1.2_bi55_bm30`, `fp = f7717174…`):** nominal + **32** deterministic placements (`BLIND32_BALL_GRIP224`, `seed = 20261230224`, `SHA-256 = 9a561aa3…`, `[-2.2, +2.2]^3 mm`). Historical 412+4 reference: `30/32` clean (`2/32` drops preserved, `0/32` safety fails).
2. **Locked `grip225` standing `10×24×90 mm` (`32 g`) block (`optC_pinch2_c52_i-10_sq34_y10`, `fp = 36ba92f3…`):** nominal + **16** deterministic placements (`BLIND16_BLOCK_GRIP225`, `seed = 20261230225`, `SHA-256 = bf16832e…`, `[-2.0, +2.0]^3 mm`) with true moving 55-body reference wire/tap clearance across `START..CLOSE` and `START..END`. Historical 412+4 reference: `16/16` clean (`0/16` safety fails).
3. **Physics controls (run for BOTH ball and block):**
   - `unpowered_limp` (`disableactuator = 1`, `0.0 N·m`)
   - `zero_friction_mu0.001` (`mu = 0.001`)
   - `half_step_dt0.0005` (`dt = 0.0005 s`)

## Strict Verification Gates (No Silent Fallbacks)
- Requires a single unified `variant == "working"` **416-part** neutral export generated and proved by `tools.working_hand` (`working_hand.json` schema `hand20.working_hand.v2` + `SHA256SUMS`). Refuses `412+4` stitching, bare `mechanism`, Plate `mechanical`, or stale exports.
- Requires full 64-hex `--expected-manifest-sha256`, checks `skeleton_sha256` against the active checkout, verifies every STL SHA-256, verifies all 5 cast elastomer contacts (`plate_{index,middle,ring,little}_dip_cup` + `thumb_ip_pad`) classify as `soft_elastomer_pad`, and enforces exact `361/361` solid + `55` reference collision coverage.
- Preserves the `2.2 mm` self-curl guard (measured independently for static planned poses, commanded targets, and achieved simulated motion `q` + final post-step `q` for **both** ball and block), `<= 60°` powered `thumb_cmc` reserve, `hand_self_contacts` / `hand_fixture_contacts` fail-closed checks, and 55-body reference wire/tap clearance (vs object, table, and stand) on nominal, all 32 ball + 16 block cases, and all controls.
- **Sampling & wire-shape note:** Reference wire/tap clearances are sampled at `50 ms` during approach (`[START..CLOSE]`) and `150 ms` during `[CLOSE..END]` plus final step, using rigid neutral-exported reference meshes placed on link frames (not deformable moving-loom B-reps). Discrete sampling is not a continuous swept-volume proof. Preserves `mu = 0.25` nominal friction assumption (untested on hardware) and zero-thermal-model disclaimer.

## Precise Single-Thread PC Command
Run from the `hands/hand20` directory (or with `PYTHONPATH=<repo>/hands/hand20:<repo>/hands` + FCL overlay):

```bash
OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 NUMEXPR_NUM_THREADS=1 \
taskset -c 0 nice -n 15 python -B -m tools.working_grip \
  --manifest <WORKING_416_DIR>/manifest.json \
  --expected-manifest-sha256 <64_HEX_MANIFEST_SHA256> \
  --expected-wire-stamp <WIRE_STAMP> \
  --mode full \
  --out <REPLAY_OUT_DIR>
```

Optional full parent re-verification (calls `tools.working_hand.core.verify` before simulating):
add `--bare-parent <BARE_412_DIR> --bare-sha256 <64_HEX> --plate-parent <PLATE_443_DIR> --plate-sha256 <64_HEX>`.

## Fast Offline Unit Tests
```bash
pytest -q hands/hand20/tools/working_grip/test_working_grip.py \
  hands/hand20/tools/working_grip/test_cylinder.py \
  hands/hand20/tools/working_grip/test_pinch_tap.py
```

## Sibling Soft-Contact Pinch Tap & Release (`python -m tools.working_grip.pinch_tap`)
Audits bounded gentle pad-to-pad tap, hold, and release across all four stored pinch poses (`pinch_index`, `pinch_middle`, `pinch_ring`, `pinch_little`) on the verified 416-part working hand (`361` detailed CAD solids + `55` reference wires). Quantifies default capsule proxy false contact vs exact STL and MuJoCo slab gaps, enforces `<= 0.21 N·m` servo torque caps, profile joint limits, `2.2 mm` achieved self-curl guard, and `<= 60°` `thumb_cmc` reserve, runs held-open and unpowered-limp negative controls plus contact-stiffness / halved-`dt` sensitivity, compares gravity-sag `q_pre` release vs corrected `1.5 mm` open-back retreat, and optionally emits 4 compact 30 fps offline replay trajectory JSONs (`--trajectories-dir`). Analysis-only research tool (`no_motion_authorization: true`, `no_hardware_controls: true`).

```bash
OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 NUMEXPR_NUM_THREADS=1 \
taskset -c 0 nice -n 15 python -B -m tools.working_grip.pinch_tap \
  --manifest <WORKING_416_DIR>/manifest.json \
  --expected-manifest-sha256 <64_HEX_MANIFEST_SHA256> \
  --expected-wire-stamp <WIRE_STAMP> \
  --out-json <PINCH_TAP_OUT_DIR>/tap_results.json \
  --trajectories-dir <PINCH_TAP_OUT_DIR>/trajectories
```

## Sibling Cylinder Replay (`python -m tools.working_grip.cylinder`)
Replays the locked `stock227` 95 g cylinder winner (`s3_ease_hi_tilt10`, `fp = 180643c5a78ded22…`) alongside the adverse saturated baseline (`stock226_cyl_baseline`, `0.210 N·m` / `3.122 s` at cap / `3.05 N` `drive_thumb_mcp_stator`), both locked `stock227` check offsets (`ab2d1b28…`), 16 predeclared independent holdout offsets (`[-2.0, +2.0]^3 mm`, `seed = 20261230228`), and 5 mandatory controls (`held_open`, `unpowered_limp`, `release`, `low_friction_mu0.08`, `half_step_dt0.0005`). Explicitly distinguishes `soft_elastomer_pad`, `structural_finger_wrap`, and `unacceptable_contact` (never fakes `pad_only_clean`).

```bash
OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 NUMEXPR_NUM_THREADS=1 \
taskset -c 0 nice -n 15 python -B -m tools.working_grip.cylinder \
  --manifest <WORKING_416_DIR>/manifest.json \
  --expected-manifest-sha256 <64_HEX_MANIFEST_SHA256> \
  --expected-wire-stamp <WIRE_STAMP> \
  --mode full \
  --out <CYLINDER_REPLAY_OUT_DIR>
```

## Runtime Dependencies Required
- Python environment with `mujoco`, `numpy`, `scipy`, `trimesh`, `python-fcl` (`fcl`), and repo packages `handcad`, `simulation`, `slim`, `tools.working_hand`.
- A verified 416-part neutral `tools.working_hand` export directory (`manifest.json`, `working_hand.json`, `SHA256SUMS`, `stl/*.stl`, `reference/*.stl`).
