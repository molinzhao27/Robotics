# `slim.simulation.search.ball_oblique`

For the current fixed R120 command, see [the sphere protocol](../ball_cmc60/README.md). The placement search uses the current hand and a matching horizontal control. Its older results below apply to the earlier hand only.


Research-only tilted-wrist + coupled-early-close palmar sphere search (`ball191`).

> **Research-Only Notice:** `publishable` is hard-locked to `False`. Simulation screen only — no release, certification, manufacturing, or hardware claims.

- **Two search levers (unchanged sphere, stand, gravity, `mu = 0.25`, `0.21 N·m` torque cap, `1000 Hz` `whole_pickup` rules, `thumb_cmc <= 60°` command & actual on powered runs):**
  1. **Mild wrist tilt (`tilt_x_deg ∈ {6°, 10°, 14°, 18°}` around world X):** Swings `plate_middle_dip_cup` clear of the `95 mm` stand cylinder while keeping the sphere centered (`du = 0, da = 0`) in the equatorial `index + middle + thumb` pocket.
  2. **Coupled balanced early close (`early_power ∈ {1.0, 0.65, 0.45}` inside `[CLOSE=0.75, PRELOAD=1.50]`):** Closes all 3 opposing digits together faster early and settles gently into preload.
- **Predeclared 12-point symmetric non-axis-aligned sealed held-out set:** `SEALED_HELD_OUT_12_BALL191` (8 octants `±1.15 mm` + 4 `up-depth` diagonals `±1.40 mm`, fixed SHA-256 `b2ece93b7d92c7f5...`), evaluated **once** on both the frozen winner and the same-scene frozen `v2` control baseline.
- **1000 Hz effort sidecars:** Exports `4,550`-step `1000 Hz` summary sidecars (`t_s`, per-step `max_abs_torque_step_Nm`, `thumb_cmc_cmd_deg`, `thumb_cmc_actual_deg`, `per_joint_peak_torque_Nm`, `calibration_key`, SHA-256 checksums) for both the winner replay and `v2` baseline replay.
- **Retained negative findings:** Under `unpowered` (`disableactuator = 1`) at `+18°` wrist tilt, passive gravity sag pulls `thumb_cmc` to `65.074°` (`> 60°` reserve, triggering `limits` and a stand brush); this is explicitly surfaced via `unpowered_exceeds_60deg_reserve` and never suppressed.

## Usage (1 CPU / 1 Thread, Portable Built-In Seeds)
```bash
OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 NUMEXPR_NUM_THREADS=1 \
nice -n 15 python -m slim.simulation.search.ball_oblique.search \
  --plate-manifest <mechanical/manifest.json> \
  --out <out_dir> \
  --scratch <scratch_dir>
```
Optional `--regrip158-summary` and `--v2-summary` flags override the built-in SHA-verified seeds (`palmar_p2`, `ball183_cmc585`).
