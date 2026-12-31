# HAND20 `wire211` Prototype Wiring Integration Note (NOT Release)

**Status:** **PROTOTYPE / BUILD HOLD** — provisional Option C wiring integration for skin-owner packaging only. **Not qualified for release, printing, fabrication, or flex-life approval.** No hardware, motor, or dynamic cycle testing has been performed.

## 1. Provenance & Solver Configuration
- **Stamp:** `d3426053e83318b7` (`slim/wiring/shapes.npz` SHA-256 `1d57480d…`, `summary.json` SHA-256 `185bde93…`)
- **Pinned sources:** `profile.json` (`ece28c7a…`), canonical skeleton (`f9616ce1…`), `slim/palm.py` (`d1dc6538…`)
- **Solver mode:** `obstacle_mode="free"`, `include_outer_x=false`, `include_bone_x=true` (`-9.60 mm`), `include_brace_box=false`, `nodes=44`, `step_deg=8.0` (`thumb_opp_step_deg=2.5`), `iters=4000`, `tol=1e-6`, `max_residual_guard=1e-5`, `moving_dtype="f8"`, algorithm hashes (`rod`, `routes`, `feeds`, `simulate`) bound into both `stamp()` and `solver_meta()`.
- **CAD reader verified:** `slim.wiring.shapes.world("neutral")` populates 25 looms / 100 wire polylines with zero stale-metadata errors.

## 2. Explicit Strict `OUTER_X = -10.85 mm` Hold (6 / 15 Outside)
The strict `OUTER_X = -10.85 mm` rear-zone gate (`slim/tests/test_wiring.py::test_wires_stay_inside_the_rear_zone` and `verification/wire_envelope/audit.py`) **remains active and FAILING** (`gates.passed = false`); zero thresholds were relaxed or waived.

- **9 / 15 PASS `OUTER_X (-10.85 mm)`:** all 4 `*_mcp`, all 4 `*_pip`, and `thumb_mcp` (all at `minX = -10.680 mm`, `+0.1700 mm` inside `OUTER_X`, `+0.5700 mm` inside `rear_keepout_x[0] = -11.25 mm`).
- **6 / 15 FAIL `OUTER_X (-10.85 mm)`:**

| Crossing | Worst `jacket_min_x` (mm) | Gap vs `OUTER_X` (`-10.85`) | Gap vs `rear_keepout_x[0]` (`-11.25`) | Worst angle |
|---|---:|---:|---:|---:|
| `index_spread` | `-11.185` | `-0.3355` | `+0.0645` | `-15.0°` |
| `middle_spread` | `-10.910` | `-0.0600` | `+0.3400` | `+7.0°` |
| `ring_spread` | `-10.944` | `-0.0944` | `+0.3056` | `+8.0°` |
| `little_spread` | `-11.152` | `-0.3022` | `+0.0978` | `+16.0°` |
| `thumb_opposition` | `-11.316` | `-0.4661` | `-0.0661` | `+85.0°` |
| `thumb_cmc` | `-12.052` | `-1.2020` | `-0.8020` | `+65.0°` |

**Implications for skin owners:** Finger `*_spread` crossings stay inside `-11.25 mm` (`+0.0645` to `+0.3400 mm`), but `thumb_opposition` (`-0.0661 mm`) and `thumb_cmc` (`-0.8020 mm`) protrude past `-11.25 mm` and require explicit cover clearance verification or subsequent thumb re-routing before any release signoff.

## 3. Bend Radius, Separation & Motor-Clearance Figures
- **Bend radius floor (`6.9 / 5.3 / 5.2 mm` hard-coded kinematic floor):** **15 / 15 PASS**
  - Finger MCP: `7.468–7.783 mm` (`+0.568` to `+0.883 mm`)
  - Finger PIP: `7.128–7.261 mm` (`+0.228` to `+0.361 mm`, tightest `little_pip = 7.128 mm`)
  - Finger spread: `8.612–10.380 mm` (`+1.712` to `+3.480 mm`)
  - Thumb: `thumb_opposition = 6.248 / 5.3` (`+0.948`), `thumb_cmc = 5.751 / 5.2` (`+0.551`), `thumb_mcp = 7.491 / 6.9` (`+0.591`)
- **Bundle separation (`slim.wiring.check`):**
  - Intra-digit (`> 0.35 mm` gate): **PASS** (`index 0.443`, `middle 0.453`, `ring 0.463`, `thumb 0.570`, `little 0.640 mm`).
  - Cross-digit across all named poses (`> 0.15 mm` gate): **PASS** (`min = 0.260 mm` in `neutral`).
- **Retention & motor clearances (`verification.wire_envelope --brep`):**
  - Tap containment (`TAP_R = 7.80`, margin `>= 0.15 mm`): **15 / 15 PASS** (`min = +0.195 mm` on finger MCPs).
  - Physical J1506 motor shell: **15 / 15 PASS** (`min analytic = +0.382 mm` on `thumb_opposition`, `min exact BRep = +0.500 mm`).
  - Conservative `0.50 mm` termination protection plane (`-10.05 mm`) and `BONE_X` (`-9.60 mm`) cheek: **15 / 15 PASS**.
- **Fixed wrist & palm feeds (`summary.json` voxel-field solve):**
  - All 5 feed residuals `<= 0.01` (`little.feed` converged to `0.01`, `min_radius = 4.17 mm`, `twist = -84.34°`; `ring.feed` `min_radius = 3.63 mm`, `twist = 161.62°`; `thumb/little.wrist` `min_radius = 3.06 mm`).

## 4. Connector Cold-Fit Status, `PLUG_PATHS` & Downstream Limitations (Held Open)
- **`slim/wiring/check.py` `PLUG_PATHS` & `OPEN_PLUG_PATHS` (live Option C `SLOT_Y = 39.25`, `GUARD_XY[3] = (30.0, 27.5)`):** Verified board-on against all 77 actual OCCT solids (`slim/wiring/test_plug_paths_rack_c.py` + `slim/tests/test_wiring_cad.py::test_bare_plug_passes_the_closed_palm_gaps` PASS):
  - `PLUG_PATHS` (`DF57H_MAX` / `DF57AH_MAX`): `middle 0.75 / 0.73 mm`, `ring 1.33 / 1.23 mm`, `little 0.65 / 0.55 mm` (all `> 0.30 mm`).
  - `OPEN_PLUG_PATHS`: `index 1.43 / 1.36 mm`, `thumb 2.11 / 2.05 mm`.
- **Board-down `J6..J10` `45°` low-slant cold-fitting check against live `wire211` (`d3426053e83318b7`, `2.0 mm` rigid tail, all adjacent plugs mated, `palm_guard` OFF, upright Pin 1 at `+X`):**
  - **3D clearance:** `0.416 mm` (`DF57H_MAX`) / `0.316 mm` (`DF57AH_MAX`) min gap to own header lip (`Z = 7.20`), `>= 2.47 mm` to already-mated neighbors during approach (`1.95 mm` seated), `0.325 / 0.225 mm` above PCB top (`Z = 4.20`). Recommended order: center-out `J8 → J7 → J9 → J6 → J10` (see `qualification/loom_fit/README.md`).
  - **Live `wire211` corridor slack (board bolted down `dz = 0`, keeping `J1..J5` wrist feeds positive):** `J10` passes as-is (`+2.83 mm` spare); bolted `J6..J9` need **`+0.98..+1.22 mm`** extra pre-mate slack (`J6 +0.98`, `J7 +1.22`, `J8 +1.03`, `J9 +1.12 mm`, all `<= +1.50 mm`). Raising the board `+5 mm` is **rejected** (over-extends `J1..J5` and `J6..J9`). Holding unbolted digits `+2–3 mm` `+Z` (`J7..J9`) or `−2–3 mm` `−Y` (`J6`) before fastening `10× M2×6` seat screws recovers slack with zero loom re-cut (handoff to `verification/assembly/SEQUENCE.md` owner).
  - **Separate physical hold:** No validated real fit is claimed; on current Option C `plate_palm` (`X/fit218`), `J9` ring clears `plate_palm` by **`1.13 mm` seated** and **`0.30 mm` during panel slide** (do not add palmar slack loops into the slide margin), and dynamic seat-drop pinch, wire stiffness, crimp pull-force, and OEM J1506 rear-tap termination remain under physical hold.
- **Fixed-feed exact BRep & wrist/J8 signoff:** `summary.json['fixed']` reflects the `0.4 mm` voxel `palm_field()` solve, not an exact BRep clearance proof; wrist/J8 insertion signoff remains open.
- **Downstream pins:** `electronics/budget.py`, `drawings`, `verification/tolerances`, `delivery`, and cover packages were intentionally not refreshed in this prototype commit.
