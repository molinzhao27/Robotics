# HAND20 · J1506 passive axial-tilt, free-play & repeatability fixture

A passive, unpowered one-sample bench metrology fixture for measuring **static axial tilt free play** and **axial free play** of a single Mosrac J1506 off the hand, **separating stator case / fixture flex from output-relative-to-case motion**.

![Multi-view fixture assembly, bar separation, cable tunnel, and Kobra X print plate](guide.png)

## Scope, uncertainty & hard limits

* **Why this exists:** Mosrac publishes 3 arcmin torsional backlash and 0.35 / 0.90 N·m output torque for the J1506, but publishes **no axial, radial, or overturning bearing capacity and no axial tilt free-play limit** (see [actuator evidence](../../docs/evidence/actuator.md) and [static load screen](../../engineering/loads/README.md)). HAND20's 20-axis layout cantilevers digit loads on the output flange, and the calibration study estimates that sensitive poses tolerate only **0.05°–0.09° of coupled rock per joint**.
* **No claim before repeatability trial:** At a 60 mm indicator lever arm, `0.05° = 0.0524 mm` and `0.09° = 0.0942 mm`. **This document does not claim that ordinary PETG, 3D printing, or a 0.01 mm dial indicator can resolve 0.05°–0.09°.** You must first run the mandatory zero-play repeatability trial on `rigid_dummy`. [`calculator.py`](calculator.py) computes the minimum resolvable angle (MRA, $k = 2$) and rejects any result as `inconclusive` if the setup cannot resolve the screen or if the 95% interval overlaps `[0.05°, 0.09°]`.
* **Vendor-authorized bounds only:** Unpowered, passive bench metrology only. Do **not** power the actuator, apply proof loads, invent screw tightening torques, assign load ratings, or treat a screening reading as device certification.
* **Separate workflows:** Screw length sorting and ear-front protrusion checks are owned separately; verify hardware against [G1](../GAUGES.md) before touching a real drive.

## How case/fixture flex is separated

Clamping a single indicator to the bench measures `stand flex + ear slip + stator tilt + output tilt` together. This fixture clamps a second rigid steel bar directly to the J1506 **stationary front housing** (`X = 4.65..8.85`, clear of the ears by `2.40 mm` and clear of the fixed shoulder / rotating flange by `0.60 / 0.70 mm`):

| Bar (DIN 6885 6 × 6 × 150 mm ground steel) | Attached to | Coordinates (drive frame, mm) |
| --- | --- | --- |
| Output metrology bar (`I_out`) | `output_hub` on Ø13.40 rotating flange (`X = 9.55`) | `Z = 0.0`, `X = 20.40..26.40`, `Y = ±75` |
| Stator reference bar (`I_case`) | `case_collar` on stationary Ø16 front barrel (`X = 4.65..8.85`) | `Z = +16.0`, `X = 6.25..12.25`, `Y = ±75` |

Because both bars are read simultaneously at the **same radial station** (`Y = +60.0 mm`, separated by `16.0 mm` in `Z` so two Ø8 mm indicator stems have `8.0 mm` clear gap), common-mode stand flex and stator-case tilt cancel in the difference:

$$\Delta_{\text{rel}} = (I_{\text{out},+} - I_{\text{case},+}) - (I_{\text{out},-} - I_{\text{case},-}), \qquad \theta_{\text{pp}} = \frac{180}{\pi}\arctan\!\left(\frac{\Delta_{\text{rel}}}{R}\right)$$

Steel keystock (`6 × 6 mm`, $E \approx 200\text{ GPa}$) bends `0.0017 mm` (`0.0016°`) at `60 mm` under a `0.5 N` touch, versus `0.159 mm` (`0.152°`) for an identical PETG bar, and provides a hard flat contact surface for the indicator stylus.

## Hardware & printed parts

### Printed PETG parts (Anycubic Kobra X, 0.4 mm nozzle, zero supports)

All six parts fit one Kobra X build plate (`plate.stl`, `140.4 × 168.0 × 40.0 mm`, inside `260 × 260 mm`). Print as exported: PETG, 0.4 mm nozzle, `0.20 mm` first layer × `0.42 mm` width, 4 walls, 40% infill, `3 mm` outer brim, **supports off**. Use `0.16 mm` layers for structural parts and `0.10 mm` layers for `rigid_dummy` (0.10 mm output step).

| Part | Job | Adjustable CLI parameter |
| --- | --- | --- |
| `base_arch` | Bench-clamped arch with shielded rear cable bay (`22.45 mm` headroom above bench) and `-Z` exit tunnel | — |
| `seat_plate` | Removable `2.50 mm` ear-datum plate (`X = +0.75`); reprint alone if barrel bore needs tuning | `--seat-bore` (default `16.40`) |
| `case_collar` | Split pinch collar on stationary front housing (`X = 4.65..8.85`) carrying stator reference bar | `--collar-bore` (default `16.20`) |
| `output_hub` | Output flange adapter (`Ø12.90` contact land clear of fixed rim, `3.10 mm` screw floors, `>= 1.18 mm` saddle webs, `+Z` blank notch) | `--bar-width`, `--bar-height` |
| `rigid_dummy` | Monolithic zero-play J1506 calibration surrogate (`X = 0.75..9.55`) with reinforced `1.075 mm` PETG ear rims around Ø1.85 mm holes on exact Ø19.20 PCD (reuses [G1](../GAUGES.md) for OEM ear-outline fit) | — |
| `station_jig` | Slip-on template to center both steel bars and scribe `Y = 0`, `±45 mm` (touch), `±60 mm` (DTI) | — |

### Standard hardware & metrology tools

| Qty | Item | Note |
| ---: | --- | --- |
| 2 | DIN 6885 `6 × 6 × 150 mm` ground steel keystock | Unmodified stock; parametric if using 1/4" (`6.35 mm`) |
| 4 | M1.6 × 4 socket head screw | Ears to `seat_plate` (`2.50 mm` land -> flush with `X = 2.25`). No published Mosrac torque; finger-snug only |
| 5 | M1.6 × 5 socket head screw (ISO 4762 or NBK SNZCXS) | `output_hub` to J1506 (`3.10 mm` floor -> `1.90 mm` reach `< 2.20 mm MAX`). Measure screw & floor before assembly |
| 5 | M1.6 × 12 screw + M1.6 hex nut | For bolting `output_hub` to `rigid_dummy` (never thread into PETG); plus 4× M1.6 hex nuts for `rigid_dummy` ears |
| 5 | M3 × 12 screw + M3 hex nut | 4× `seat_plate` to `base_arch`, 1× `case_collar` split pinch |
| 4 | M3 × 10 screw + M3 hex nut | Side-clamp both steel bars into `output_hub` and `case_collar` |
| 2 | Dial test indicator (DTI) or digital indicator + rigid stands | `0.001 mm` resolution strongly recommended for `0.05°–0.09°`; `0.01 mm` DTI must pass the repeatability gate |
| 2 | Bench F-/G-clamps (or M6 / 1/4" bolts) | Clamp both `base_arch` feet solidly to a flat bench |

## Step-by-step procedure

1. **Qualify printed fits with existing [G1](../GAUGES.md) first.**
   Trim all brim cleanly. Drop G1 (`g1_front + g1_rear`) into `seat_plate` (`+Z` blank aligned with the double V-notch). All four ears must sit flat with zero rock, and G1 must lift straight out. Slide `case_collar` onto G1's front barrel (`X = 4.65..8.85`); tighten the M3 pinch screw finger-snug until it seats without wobble. If either bore binds or is loose, reprint only `seat_plate` (`--seat-bore`) or `case_collar` (`--collar-bore`).
2. **Center and mark both steel bars.**
   Slip `station_jig` onto each `6 × 6 × 150 mm` steel bar with the bar end against the jig stop and scribe fine marks at `Y = 0` (center), `±45 mm` (gentle touch points), and `±60 mm` (indicator stations). Clamp each bar symmetrically into its saddle using the two side M3 screws + hex nuts.
3. **Run the mandatory `rigid_dummy` repeatability trial (zero-play control).**
   Bolt `rigid_dummy` to `seat_plate` (4× M1.6 screws + nuts), bolt `seat_plate` to `base_arch` (4× M3 screws + nuts), clamp `base_arch` firmly to the bench, fit `case_collar` + stator bar, and bolt `output_hub` + output bar onto `rigid_dummy` (5× M1.6 × 12 screws + nuts in the bottom hex pockets).
   * Position DTI 1 (`I_out`) vertically on the top ground face of the output bar at `Y = +60 mm, Z = 0`, and DTI 2 (`I_case`) vertically on the top ground face of the stator reference bar at `Y = +60 mm, Z = +16 mm`. Preload both styli lightly per indicator manual and zero them.
   * Apply a light, repeatable downward finger touch (or identical small gram weight, never exceeding gentle hand touch) at `Y = +45 mm`, record simultaneous `(out_pos_mm, case_pos_mm)`, then move to `Y = -45 mm` and record `(out_neg_mm, case_neg_mm)`. Repeat **at least 5 times** into a copy of [`measurements_template.csv`](measurements_template.csv) with `stage=rigid_dummy`, `mode=tilt_y`.
   * Record the nominal fixture position in `plane_deg` for both dummy and sample. Use `0` for `tilt_y` and `90` for `tilt_z`. Repeat the dummy trial in the 90° position with at least five distinct trials before evaluating that plane.
   * For `mode=axial`, move both indicators to `Y = 0` (`Z = 0` and `Z = +16 mm`) and record at least 5 gentle axial push/pull reversals.
   * Run `calculator.py`. **Stop if `resolves_screen_low` is `false`:** your indicator, bench clamp, or printed parts cannot resolve `0.05°` yet. Improve indicator resolution or clamping before testing a real actuator.
4. **HOLD — real sample mounting requires both the qualified dummy trial and a separately reviewed supplier-approved unpowered procedure.**

   Do not execute the real-motor steps below until these prerequisites are documented: actual filament spool/process and fit review, written supplier permissions for this sample and an approved restrained, disconnected procedure (especially Q1, Q7, Q8 and Q9; Q6 for contacts). A dummy trial alone does not authorize insertion or load. No electrical probing or energization. Qualify each corresponding tilt plane first; each stage/mode requires at least five valid independent trial IDs. See [Motor intake](../motor_intake/README.md).
   Keep the actuator **completely disconnected and unpowered**. Measure the actual `output_hub` screw floor and every M1.6 × 5 screw under-head length; verify `1.50 <= length - floor <= 2.05 mm` (strictly below `2.20 mm MAX`).
   * Attach the J1506 to `seat_plate` in open air using the 4× M1.6 × 4 ear screws (finger-snug only; confirm ear screws do not protrude into the `X = 4.65` collar zone).
   * Lower `seat_plate + J1506` onto `base_arch` while guiding the rear cable gently out through the open `-Z` tunnel (`22.45 mm` headroom above the bench, `4.0 mm` step above the bench so the cable is never pinched). Secure the cable with a loose hook-and-loop tie through the `-Z` tunnel slots so no pull reaches the rear pads. Fasten the 4× M3 screws and clamp `base_arch` to the bench.
   * Slide `case_collar` onto the stationary front housing (`X = 4.65..8.85`), finger-snug the M3 pinch screw, and verify `>= 0.5 mm` visual gap below the rotating output face.
   * Seat `output_hub` with its `+Z` notch aligned to the blank output station, start all 5× M1.6 × 5 screws finger-snug, verify no drag or contact with the fixed rim, then slide in and clamp the output steel bar.
5. **Record readings & evaluate uncertainty.**
   Repeat the exact gentle reversal sequence from step 3 for `stage=j1506`, `mode=tilt_y` ($\ge 5$ repeats), then unbolt `seat_plate`, rotate the motor `90°` on the symmetric 4-ear pattern to measure the orthogonal plane (`mode=tilt_z`, $\ge 5$ repeats), and `mode=axial` ($\ge 5$ repeats). Evaluate with:

```sh
python calculator.py --csv my_measurements.csv
```

## Rebuild & run tests

From `hands/hand20` (use single-thread OCCT if your environment requires it):

```sh
python qualification/play/fixture.py --out <staging_dir>
python qualification/play/drawing.py --staging <staging_dir> --out qualification/play/guide.png
PLAY_STAGING_DIR=<staging_dir> python -m pytest -v qualification/play/test_play.py
```

Set `J1506_STEP=/path/to/mosrac-j1506-motor-catalog.step` to include the direct 8-solid vendor STEP clearance cross-check.

## Sources & known limitations

* **Actuator geometry:** Mosrac J1506 outline `J01506-00000 V1.0` ([PDF](https://www.mosrac.com/uploads/pdf/mosrac-j1506-motor-catalog.pdf)), [J15 catalog](https://www.mosrac.com/uploads/pdf/lists/mosrac-j15-module-motor-catalog.pdf), and vendor STEP archive (`DQ1508` internal naming conflict unresolved; see [oem.json](../oem.json)).
* **Not yet verified physically:** No parts have been printed or measured, no J1506 sample has been mounted, and PETG creep/clamping repeatability has not been measured yet.
* **What remains outside this fixture:** Powered holding stiffness, dynamic backlash under load, combined axial+radial+moment life ratings, and thermal drift.
