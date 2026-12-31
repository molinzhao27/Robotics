# `hand20/contour/layout/step_envelopes` — Additive 16 Reference Envelopes for Complete 399-Solid STEP

Additive first-party module closing the 16-envelope gap between the 399-part Contour v4.2 GLB/BOM and the 383-solid mechanical-only STEP **without modifying `assemble.py`, `scene.py`, `palm_cad.py`, or any of the 383 canonical solids**.

## What Is Added (Strictly Reference-Only)
Recreated directly from `config/layout.json` using the exact same CadQuery primitives and transforms as `scene.py` `palm_motors()`:
- **`ref_env_pcb`** (`1` solid, `#1D5F63`): `46.0 × 30.0 × 1.2 mm` PCB keepout (`1656.0 mm³`), underside at `Z = 9.4 mm`, centre `(3.0, -2.0)`.
- **`ref_env_plug_J1`..`ref_env_plug_J10`** (`10` solids, `#F2F1EC`): `7.4 × 6.0 × 3.0 mm` connector keepouts (`133.2 mm³` each) at `J1..J10`.
- **`ref_env_loom_0`..`ref_env_loom_4`** (`5` solids, `#3A3F43`): true swept tilted cylinders (`R = 1.2 mm`, `L = 11.992 mm`, `54.250 mm³` each) from wrist face `Y = -29.0, Z = 11.0` to PCB rear `Y = -17.05, Z = 12.0`.

**Honest Anti-Claim:** These 16 solids are **unmeasured keepout/reference envelopes** (`role = "reference_envelope"`). They do **not** represent measured physical PCB components, pinouts, connector housings, or harness bend radii, and do not upgrade the 399-part count to 399 physically measured items.

## Running Checks (Positive, Negative, and Full Staged)
1. **Unit & negative-control `pytest` (no external build dir required):**
   ```bash
   python3 -B -m pytest -v hands/hand20/contour/layout/step_envelopes/test_step_envelopes.py
   ```
   Runs `test_clean_source` and `test_verify_audit_rejects_broken_stimuli` (proves pinion clash, duplicate dowel, solid-count drift, and envelope bbox drift all raise `AssertionError`), and explicitly reports `test_audit` as `SKIPPED` when `CONTOUR_STEP_ENVELOPES_OUT_DIR` is unset.
2. **Positive staged `pytest` (against an actual emitted `--out` directory):**
   ```bash
   CONTOUR_STEP_ENVELOPES_OUT_DIR=/path/to/all60/out \
   python3 -B -m pytest -v hands/hand20/contour/layout/step_envelopes/test_step_envelopes.py
   ```
   Runs all 3 tests (`3 passed, 0 skipped`), strictly verifying `results/step_envelopes_audit.json` (`399` solids, `383` unchanged canonicals, `16` `ref_env_*`, `0` gear dowels, `8` metal dowels, `8/8` pinions clear).
3. **Standalone CLI:**
   ```bash
   python3 -B hands/hand20/contour/layout/step_envelopes/test_step_envelopes.py --out /path/to/all60/out
   ```
4. **Full staged build, XCAF reload, GLB cross-check & test:**
   ```bash
   PY=/path/to/venv/bin/python \
   ONE_THREAD=/path/to/one_thread.py \
   MECH_STEP_DIR=/path/to/dedup50/out/step \
   GLB_DIR=/path/to/dedup50/out/glb \
   OUT_DIR=/path/to/all60/out \
   CORE=0 \
   ./hands/hand20/contour/layout/step_envelopes/reproduce_step_envelopes.sh
   ```
   Emits `step/contour_v42_envelopes_16_ref.step` (16-solid standalone overlay) and `step/contour_v42_{neutral,graceful}_complete399.step` (383 canonical solids preserved verbatim + 16 `ref_env_*` solids = 399 named B-Rep solids), then runs native XCAF reload + GLB cross-check (`results/step_envelopes_audit.json`) and `test_step_envelopes.py`.
