# HAND20 `wire225` Current-State Wiring Integration Note (Supersedes `PROTOTYPE_WIRE211.md`)

**Status:** **PROTOTYPE / BUILD HOLD** — regenerated 25-bundle Option C wire bank on the relieved `Y = 50` thumb brace + internal wrist duct-exit flare (`17.6 → 23.6 mm`) + wrist-flush `wrist_loom_band` (`wrist_feed.band_solid()`). **Not qualified for release, printing, fabrication, or flex-life approval.** No hardware, motor, or dynamic cycle testing has been performed.

## 1. Provenance & Stamp Integrity
- **Wire stamp:** `d2f6a8dfe4da8a88` (`slim/wiring/shapes.npz` SHA-256 `bdfbac37…`, `summary.json` SHA-256 `122ba580…`)
- **Pinned sources (unchanged from `base225`):** `profile.json` (`ece28c7a…`), canonical skeleton (`f9616ce1…`), `slim/palm.py` (`661e74ac…`), `wrist_feed.py` (`94cc5f56…`), `simulate.py` (`3c19042a…`).
- **Stamp independence of `slim/electronics.py`:** `simulate.stamp()` does not hash `slim/electronics.py`; updating `slim/electronics.py:_band()` to emit `wrist_feed.band_solid()` preserves exact stamp `d2f6a8dfe4da8a88` with zero manual edits to `shapes.npz` or `summary.json`.
- **Solver mode:** `obstacle_mode="free"`, `include_outer_x=false`, `include_bone_x=true` (`-9.60 mm`), `include_brace_box=false`, `nodes=44`, `step_deg=8.0` (`thumb_opp_step_deg=2.5`), `iters=4000`, `tol=1e-6`, `max_residual_guard=1e-5`, `moving_dtype="f8"`, algorithm hashes (`rod`, `routes`, `feeds`, `wrist_feed`, `simulate`) bound into `stamp()` and `solver_meta()`.

## 2. Actual Solid Interference vs Reference `-10.85 mm` Rear-Zone Target
1. **Zero physical solid interference (verified):**
   - **Thumb brace (`Y = 50`, full `85°` `thumb_opposition`):** all 4 real 3D swept `loom_thumb_cmc` conductors clear `palm_frame` (`>= +0.50 mm`, `+0.831 mm` at `85°`); negative control on old `Y = 46.5` brace fails (clashes at `85°`).
   - **Wrist `J1..J5` & emitted `wrist_loom_band`:** `slim/electronics.py:_band()` emits wrist-flush `wrist_feed.band_solid()` (`Y = 1.00..3.16` nom, `Z_top = 5.50`, `SLOT_Z = -2.00`); zero volumetric clash against `palm_frame` and all 5 wrist wire looms at both nominal (`2.16 mm`) and max (`2.39 mm`) Size 3 width, all 15 static bend readings `>= 4.0× OD` (`4.81×` / `3.347 mm` worst on `B1-S0`), `0.10 mm` feeler-gauge slip check at `Y = 1.00 mm` wall prescribed before closing `palm_guard`.
   - **Physical J1506 motor shell & retention:** **15 / 15 PASS** (`min analytic >= +0.382 mm`, `min BRep >= +0.500 mm`, `TAP_R = 7.80` margin `>= +0.195 mm`).
   - **Bend radius floor (`6.9 / 5.3 / 5.2 mm`):** **15 / 15 PASS**.
2. **Explicit `-10.85 mm` (`OUTER_X`) reference target misses (NOT waived):**
   - `slim/tests/test_wiring.py::test_wires_stay_inside_the_rear_zone` and `verification/wire_envelope/audit.py` remain **strictly FAILING on 6 / 15 crossings**:
     - Finger spreads (all inside `-11.25 mm` `rear_keepout_x[0]`): `index_spread` (`-0.3355`), `middle_spread` (`-0.0600`), `ring_spread` (`-0.0944`), `little_spread` (`-0.3022 mm`).
     - Thumb: `thumb_opposition` (`-0.4661 mm`, `-0.0661 mm` past `-11.25`), `thumb_cmc` (`-1.2020 mm`, `-0.8020 mm` past `-11.25`).
   - **9 / 15 PASS `-10.85 mm`:** all 4 `*_mcp`, all 4 `*_pip`, and `thumb_mcp` (`+0.1700 mm`).
