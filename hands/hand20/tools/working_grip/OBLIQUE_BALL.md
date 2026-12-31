# `tools.working_grip.oblique_ball` — Guarded `ball232` Oblique Ball Close (`eq_du0.0_dd0.0_sqA`)

> **Simulation-only replay (`analysis_only_simulation: true`, `not_a_full_solution: true`, `no_bench_or_hardware_claim: true`, `no_deformable_wire_claim: true`).** Retains the locked `grip224` baseline in `tools.working_grip.replay` completely untouched.

## What This Replays (Not a Full Solution)
- **Recipe (`eq_du0.0_dd0.0_sqA`, `fp = 317bc10cf766039f…`):** Same `pre`, `center_mm`, `tilt_x = 18°`, `th_lead = 0.0`, `40 mm` (`r = 20 mm`, `32 g`) ball on a `95 mm` stand, `mu = 0.25`, and `0.21 N·m` servo cap as `grip224`, adding only a small differential final squeeze (`index_pip +1.5°`, `index_dip +1.0°`, `thumb_mcp +1.0°`, `thumb_ip +1.0°`).
- **Honest score (`ball232` PC reference):**
  - **Untouched `ball231` blind `h32`:** **`30/32`** vs `28/32` (`grip224`) — recovers `h32_22_o6` & `h32_28_o4`, **`2/32` drops remain** (`h32_20_o4`, `h32_30_o6`, both `0` safety failures).
  - **Earlier `BLIND32_BALL_GRIP224` regression:** **`32/32`** vs `30/32` (`grip224`).
  - **Guards & controls:** `0` safety failures, `max_tq = 0.1807 N·m` (`0` saturations), `64/64` pass on separate `2 N / 5 N` soft-pad screen, `CMC <= 60°`, `curl >= 2.2 mm`, 55-body rigid reference wire clearances positive, `6/6` controls pass.

## Commands
Equivalence check (`nominal`, recovered `h32_22_o6` paired vs `grip224`, still-dropping `h32_30_o6`, and `unpowered_limp` negative control, emitting 30 fps JSON replays with fixture & coordinates):
```bash
OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 NUMEXPR_NUM_THREADS=1 \
nice -n 15 python -B -m tools.working_grip.oblique_ball \
  --manifest <WORKING_416_DIR>/manifest.json \
  --expected-manifest-sha256 <64_HEX_MANIFEST_SHA256> \
  --expected-wire-stamp <WIRE_STAMP> \
  --mode equivalence \
  --out-dir <OUT_DIR>
```
Pass `--mode controls` for all 6 controls or `--mode full` for paired `h32` + `BLIND32` + all 6 controls.

## Offline Unit Tests
```bash
pytest -q hands/hand20/tools/working_grip/test_oblique_ball.py
```
