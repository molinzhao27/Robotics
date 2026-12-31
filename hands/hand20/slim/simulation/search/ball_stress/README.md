# `slim.simulation.search.ball_stress`

The R120 defaults use the byte-verified ballstop and the same commands and timing at zero tilt for comparison. `archived_winner_spec` and `archived_v2_spec` retain the previous fingerprints for provenance checks. Both are refused on R120. Older power-loss observations below apply only to their original experiments.


Source-only, reproducible, blinded 32-placement stress & power-loss audit runner (`ball_stress`).

> **Non-Release / Research-Only Notice:** `publishable` is hard-locked to `False`. Simulation stress screen only — no certification, manufacturing, or hardware claims. Any candidate CAD / Plate geometry change (`geometry_id` or `plate_manifest_sha256`) invalidates prior runs and forces retesting.

- **Predefined 32-placement cube (`CUBE32_SEED = 20261230194`, `SHA-256 = 982bc4d2b6fd92e4...`):** 4 uniform samples per octant across `[-2, +2]^3` mm (`up, along, depth`), disjoint from `TRAIN_AXIAL_2MM`, `SEALED_HELD_OUT_BALL180`, `SEALED_HELD_OUT_BALL183`, and `SEALED_HELD_OUT_12_BALL191`.
- **Paired zero-retuning protocol (no cherry-picking):** Evaluates both the frozen oblique candidate and paired `v2` control on all 32 identical placements, checks `half_step` (`dt = 0.0005 s`) on every nominal candidate failure, and enforces strict 32-vs-32 case alignment.
- **Mass & friction octant sweep (8 balanced octants per condition):** Evaluates `0.75×` (`24 g`) and `1.25×` (`40 g`) at `mu = 0.25`, and `mu ∈ {0.18, 0.14, 0.10}` at `32 g`. Note: coarse discrete `mu` points only bracket the simulated slip transition on those 8 placements — do not overclaim a sharp universal friction threshold or real-world elastomer `mu`.
- **CMC sag & power-loss audit:** Audits `actuators_free_t0` (`t = 0`), `power_loss_mid_hold_3.0s` (`t = 3.0 s`), and `power_loss_mid_raise_2.1s` (`t = 2.1 s`), distinguishing the `60°` planning guard from the `65°` physical model limit. All power-loss modes drop the ball and exceed `60°` (`actuators_free_t0` hits the `65°` model limit) — do not claim a powered stop or safe unpowered hold.
- **Provenance & stale-geometry guards:** Validates `spec_fingerprint`, `rig.geometry_id()`, and `plate_manifest_sha256` before running so stale geometry or silently changed tuples are rejected.

## Usage (1 CPU / 1 Thread, Portable Built-In Specs)
```bash
OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 NUMEXPR_NUM_THREADS=1 \
nice -n 15 python -m slim.simulation.search.ball_stress.run_stress \
  --plate-manifest <mechanical/manifest.json> \
  --out <out_dir> \
  --scratch <scratch_dir>
```
Optional `--ball191-summary` and `--ball188-v2-summary` flags override the built-in SHA-verified specs (use `--allow-cross-manifest` only when intentionally evaluating an older candidate against a new Plate manifest).
