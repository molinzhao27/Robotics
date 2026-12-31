# Slim s0.2 tolerance review

**Zero hard CAD clashes on live v1.3 links, r2 thumb, and v1.1 palm. All six previously tight fits and threads are now fixed in CAD and hold at ±0.20 printing and ±0.10 insert position, but still close under uncontrolled desktop printing (±0.50) or unscreened fasteners. Neighbouring-finger and pinch clearances cannot be guaranteed from part tolerances alone and require bench measurement and zero calibration.**

These worst-case limits cover live contract `s0.2 r1` geometry with the Ø13.14 land (`slim/links.py` v1.3, `slim/thumb.py` r2, `slim/palm.py` v1.1). Lengths are in mm, angles in degrees. All live CAD dimensions are read directly from the CAD sources; nothing here modifies CAD.

## Key findings (hard clashes vs. tolerance sensitivity)

1. **Zero hard clashes on real solids across all 20 motor joints, thumb tip, and palm.**
   - All 20 ear sets clear at nominal (`≥ 0.400 mm` to `4.00 mm` ear screws) and under `HELD` displacements (`≥ 0.250 mm` with `0.05 mm` ear-screw protrusion cap; `≥ 0.300 mm` to ears).
   - `palm_frame` clears motors by `1.700 mm`, `palm_guard` by `6.564 mm`.
   - `thumb_ip` internal blade/slot clearances are `0.400 mm` below and `0.400 mm` axial at the blade end (`19.6 mm` blade in `20.0 mm` slot) on real solids.
2. **Ear screws (`SNZCXS-M1.6-4`) require a `≤ 0.05 mm` ear-front datum gate and `≥ 1.25 mm` thread bite.**
   - NBK publishes no head or length tolerances (`Measured-only`, single-source). ISO 4759-1 Grade A `js15` (`3.76–4.24 mm`) is only a planning stand-in, not a vendor guarantee [S1].
   - At `4.24 mm`, 16 of 20 axes (all-axes exact-solid scope; compare `verification/assembly`'s 15 of 20 moving-link sweep subset) drop from `0.400` to `0.160 mm` nominal on exact solids (the other four are `middle_spread` `0.209` and thumb CMC/MCP/IP `0.469–1.205 mm`). With thin seat/ear and coarse link, the uncontrolled stack is `-0.340 mm` (`closes`).
   - Screening to `3.80–4.10 mm` (`3.80–4.05 mm` strict intersection with `assembly/README.md`) plus the **independent, governing ear-front straightedge check (`≤ 0.05 mm` proud)** preserves `0.250 mm` worst-case gap and `≥ 1.25 mm` thread bite (3.57 pitches).
3. **All six v1.0 tight fits/threads are now reconciled in live CAD and hold at `HELD`, but still fail at `OPEN`:**
   - `links.TAP_DEPTH = 3.20` (was 2.70): `0.700 mm` spare at `HELD` (`0.560 mm` at `OPEN`), clearing a 1.5P bottoming tap lead chamfer (`~0.525 mm`).
   - `links.SLIDE = 0.20` (was 0.12): `0.400 mm` total pocket (`0.150 mm` worst at `HELD`), `0.180 mm` worst tip-screw floor gap.
   - `thumb._BELOW = 0.40`, `_SIDE = 0.20`, `_BLADE_END = 19.6` / `_SLOT_END = 20.0`, `CBSST2-5` (`4.80–5.10 mm`): `0.150 mm` worst slot fit in all three directions at `HELD`; `0.100 mm` worst flat-floor bound (`0.4665 mm` real solid plastic clearance at `L=5.00`, `0.3842 mm` at `L=5.10` because the button counterbore opens directly under the screw tip). The nearest solid below the screw tip is the **soft elastomer pad button** (`0.250 mm` at `5.00`, `0.150 mm` at `5.10`, `-0.05 mm` worst soft kiss if roof prints 0.20 thin — harmless soft contact, not a hard clash).
   - `palm.TAB_FIT = 0.20` (was 0.10): `0.400 mm` total slot (`0.150 mm` worst at `HELD`).
   - `palm.seat` M2 holes `Ø2.40` (was Ø2.20): `0.084 mm` worst radial clearance at `HELD` (requires template-set inserts within `±0.10 mm`; closes to `-0.141 mm` at `±0.30 mm`).
   - `palm.CUFF_FIT = 0.35` (was 0.20): `0.150 mm` worst per side at `HELD`.
   - `palm_guard` M2×6 countersinks (`ISO 14581:2013`, `GUARD_RECESS = 0.10`): zero radial float; `±0.10 mm` insert error leaves heads flush (`0.00 mm`), `±0.30 mm` leaves heads `0.20 mm` proud.
4. **Angular play at worst `personal` pose and latest `pinch` poses (tolerance sensitivity):**
   - **`personal` pose (worst straight-finger neighbour):** `ring-little` is tightest (`0.927 → -1.444 mm` at `HELD`; `index-middle` `1.307 → -1.288`, `middle-ring` `1.641 → -0.961`). Every `1°` of bearing tilt at every joint costs `6.04–6.95 mm` of neighbour gap.
   - **Updated `pinch` poses (provisional pre-merge profile snapshot):** retuned pinches tighten active neighbour gaps (`pinch_index` `index-middle` `1.488 → -1.144`, `pinch_middle` `middle-ring` `0.892 → -1.668`, `pinch_ring` `ring-little` `0.617 → -1.708`, `hero` `2.459 → -0.202` to `2.618 → +0.276` at `HELD`). Combined thumb+finger tip-to-tip positional wander is **`2.81–3.12 mm` at `HELD`** (`34.8–38.7 mm` at `OPEN`), with **`7.81–8.67 mm/deg`** sensitivity to angular play / bearing tilt (thumb `4.84–4.89 mm/deg`, finger `2.96–3.78 mm/deg`).
   - **`results.json`** is locked to this commit's `hands/hand20` sources; rerun `tolerances.py --hand ../.. --cad` once the updated `profile.json` and tip revisions merge to integrated HEAD.

## Caliper, bring-up, and bench inspection (in order)

All incoming `Measured-only` screws (`SNZCXS-M1.6-3/-4`, `CBSST2-5` / `SLH0205`, `SSHS-M2-6-SD`) must be measured from **Datum A (under-head bearing plane)**, never from the top of the head.

| # | Stage | Measure | Accept | Tool | If it fails |
|---|---|---|---|---|---|
| 1 | Incoming | Motor output face to **front** of each ear (`7.30` nominal) | **≥ 7.25** | Height gauge, motor on output face | Reject motor; report to contract owner |
| 2 | Incoming | Motor ear thickness (`1.50` nominal) | **1.45 to 1.55** | Micrometer | Re-sort ear screws with measured thickness |
| 3 | Incoming | Link rotor land to inner step (`6.90` nominal) | **6.85 to 6.95** | Depth micrometer | Rework step deeper |
| 4 | Incoming | Ear screw `SNZCXS-M1.6-4` under head (sample `n≥10` head `≤ Ø2.55×0.53`) | **3.80 to 4.10** (`3.80–4.05` strict) | Step-anvil mic / blade caliper on Datum A | Shorten & deburr, or reject |
| 5 | Incoming | Thumb tip screw `CBSST2-5` / `SLH0205` under head (sample head `≤ Ø3.90×1.35`) | **4.80 to 5.10** | Caliper on Datum A | Reject; >5.10 risks slot floor / button contact |
| 6 | Bring-up | **Ear screw tip after tightening** | **≤ 0.05 past ear front**, thread bite **≥ 1.25** | Straightedge & 0.05 feeler on ear front | Swap screw. **This check governs, not #4** |
| 7 | Bring-up | Rotor screw `SNZCXS-M1.6-3` length minus root floor (`2.80–3.10` standalone) | **1.70 to 2.00** into flange, all five | Depth gauge | Swap screw. **Hard reject > 2.20** |
| 8 | Incoming | Root holes `1.80` | **1.80 to 1.85**, position Ø0.05 to land | Pin gauge, optical | Use centring cup, or reject > 1.94 |
| 9 | Bring-up | Root on motor, turned by hand through full range | **0.20** feeler at ear screws, **0.35** under collar | Feelers | Find cause before power |
| 10 | Bring-up | Straight bar across MCP, PIP, DIP root faces (`X 11.20`) | **≤ 0.10** gap | Ground bar & feeler | Reseat, check burrs, else reject link |
| 11 | Bench | **Each finished finger sideways error toward neighbours** (PIP, DIP, tip; straight & curled; light side load) | **≤ 0.20** | Dial indicator, palm seat as datum | Shim base seat or tighten finger limits |
| 12 | Bench | Joint zero after final tightening (witness-mark every root/motor) | **≤ 0.20°** | Bend zero bar / encoder cal | Recalibrate; recheck witness marks after first load |
| 13 | Bring-up | Printed tab slot, tip pockets, thumb core slot, cuff, guard countersinks | Free drop-in entry, guard heads flush | Real metal part + template-set inserts (`±0.10`) | File, re-set inserts, or reprint at ±0.20 coupon |

Two fingers at limit #11 use `0.40 mm` of the `0.50 mm` pose margin, leaving `0.10 mm`.

## Live CAD stack summary

Worst case at one motor before bearing play (`tilt left` = play remaining before `0.10 mm` metal / `0.15 mm` print reserve).

| Stack | Nominal | Open | Held | Tilt left (`Held`) |
|---|---:|---:|---:|---:|
| Inner step to ear screw tip | 0.400 | **-0.340** | 0.250 | 0.83° |
| Inner step to ear | 0.400 | 0.100 | 0.300 | 1.07° |
| Root land to fixed bezel, holes only | 0.409 | 0.060 | 0.156 | 0.49° |
| Root land to fixed bezel, cup used | 0.409 | 0.144 | 0.211 | 0.97° |
| Inner sleeve to motor barrel, holes only | 0.500 | 0.123 | 0.243 | 1.19° |
| Inner sleeve to motor barrel, cup used | 0.500 | 0.263 | 0.313 | 1.77° |
| Printed cheek to seat lug | 0.800 | 0.193 | 0.413 | 1.33° |
| Wire zone after joint and 0.80 wire | 0.400 | 0.200 | 0.300 | |
| Land wall beside rotor hole | 0.570 | 0.350 | 0.508 | |

Live v1.1/v1.2/v1.3 screw & fit stacks (`Open` = ±0.50 print, ±0.30 insert, ISO js15 screw stand-in; `Held` = ±0.20 print, ±0.10 insert, screened screws):

| Stack (live CAD dimension) | Nominal | Open | Held | Status (`Held`) |
|---|---:|---:|---:|---|
| Rotor screw to 2.2 depth limit (`L=3`, floor `1.10`) | 0.300 | **0.000** | 0.150 | holds (`1.65–2.05` engaged) |
| Cheek screw to end of tap (`TAP_DEPTH = 3.20`) | 1.000 | 0.560 | 0.700 | holds (`> 0.525` 1.5P chamfer) |
| Finger tip screw to pocket floor (`SLIDE = 0.20`) | 0.480 | 0.040 | 0.180 | holds |
| Thumb tip screw to slot floor (`_BELOW = 0.40`, `CBSST2-5`) | 0.400 | **-0.040** | 0.100 | holds (`2.80–3.20` in blade; `0.384` real plastic at `5.10`) |
| Thumb tip screw to pad button (**soft** elastomer) | 0.250 | -0.190 | -0.050 | soft contact only (not a hard clash) |
| Palm slot around seat tab, total (`TAB_FIT = 0.20`) | 0.400 | **-0.200** | 0.150 | holds (`0.650` loosest) |
| Finger tip pocket on tongue, total (`SLIDE = 0.20`) | 0.400 | **-0.200** | 0.150 | holds (`0.650` loosest) |
| Thumb core slot on 3.2 blade, below (`_BELOW = 0.40`) | 0.400 | **-0.200** | 0.150 | holds (`0.650` loosest) |
| Thumb core slot on 9.4 blade, sides total (`_SIDE = 0.20`) | 0.400 | **-0.200** | 0.150 | holds (`0.650` loosest) |
| Thumb core slot to blade end, axial (`20.0 - 19.6`) | 0.400 | **-0.200** | 0.150 | holds (`0.650` loosest) |
| Cuff tongue in wrist, per side (`CUFF_FIT = 0.35`) | 0.350 | **-0.150** | 0.150 | holds |
| Seat M2 holes to printed inserts (`Ø2.40`) | 0.200 | **-0.141** | 0.084 | holds (needs `±0.10` template-set inserts) |
| Guard M2 countersink flushness (`GUARD_RECESS = 0.10`) | 0.100 | **-0.200** | 0.000 | flush at `±0.10` insert (zero radial float) |
| Wrist stand holes on M3 (`Ø3.60`) | 0.300 | **-0.090** | 0.110 | holds (`1.06°` stand turn = `4.1 mm` at middle tip) |

## Unresolved risks & tooling traps

* **Motor uncertainty (Mosrac J1506):** The outline drawing [S4] has **no general tolerance note**, leaves ear front (`7.30`) and ear thickness (`1.50`) untoleranced, and publishes **no bearing tilt or radial/axial runout**. Every moving gap's `tilt left` (`0.49°` bezel holes-only, `0.83°` ear screw tip, `0.97°` bezel with cup) is directly consumed by unmeasured bearing play, and `1°` of bearing tilt consumes `6.0–7.0 mm` of neighbour gap and `7.8–8.7 mm` of pinch alignment. Measure sample J1506 units before cutting production metal.
* **Single-source M1.6 screw & `-ALK` tightening ceiling:** `SNZCXS-M1.6` is effectively single-source (NBK) with no published tolerances. Plain `SNZCXS-M1.6`'s `0.10 N·m` and nylon-patch `SNZCXS-M1.6-*-ALK`'s `0.05 N·m` are **maximum assembly tightening torque ceilings** (recess/head/patch limits), **not** fastener strength, guaranteed preload, or transmissible joint holding capacity (see [fasteners.md](../../docs/evidence/research/fasteners.md)). **Never substitute `-ALK` on rotor joints**: its `0.05 N·m` ceiling halves the tightening budget and prevailing patch torque obscures actual preload. Because unlubricated stainless-on-stainless `K` and interface friction `μ` are unmeasured, rotor slip capacity must be measured on hardware — mark every root and motor with a witness line and recheck after first loaded test.
* **Blind M1.6 cheek tapping (**PROPOSED, CONFIRM WITH ACTUAL TOOL**, [engineering/small_taps](../../engineering/small_taps/README.md), **BUILD HOLD**):** CAD `Ø1.60 × 3.20` is modeled geometry only (not full thread depth; `3.30 ±0.10` is too shallow for a `1.5P` tap). Proposed callout: `FULL THREAD 2.60 MIN`, `DRILL Ø1.25–1.30, FULL Ø DEPTH 3.50–4.10, POINT EXTRA` (or single-form thread mill `2.60 MIN` reach, `FULL Ø DEPTH 3.20–3.40`). **7075-T6:** `1.5P` spiral-flute cutting tap (`Yamawa SP` or equal); finish order `DRILL, TAP, DEBURR, INSPECT, MASK THREADS, ANODISE, UNMASK, GAUGE 6H`. **17-4PH H900:** cutting tap rated for actual hardness, shop to propose (`Yamawa SP` is not rated for 17-4PH). **NO FORM TAPS** (`OSG S-XPF` needs `Ø1.42–1.46` pilot). On `little_pip_link`, CAD wall to distal face is `0.158 mm` (`0.078 mm` at 6H limit before oversize cutting; proposed `0.958 ±0.05` axis-to-distal-face, tap before finishing distal face, report any opening). Tap end-form/centre length, anodise thickness, and scrap-coupon 6H gauging remain unproven until cut.
* **Driver tooling hazards:** Verify `Wiha 42477` (T4 MagicSpring) physically in `SNZCXS-M1.6`'s ~0.4 mm recess — keep plain `Wiha 26704` or `Wera 2067 TX 4` (Ø2.5×40) as baseline. `Wera 2054` (1.3 mm hex) has a Ø3.0 mm shank (exceeds Ø2.0 mm tip lane assumption). All stainless M1.6/M2 screws are non-magnetic.
* **Clocking & wrist stand:** Uncalibrated hole float allows `3.82°` (`Open`) / `3.47°` (`Held`) joint clocking — enough to crash a curled little finger into its own spread motor (`-3.45 mm` at `Open` vs `+0.33 mm` at `0.20°` calibrated). The wrist stand's Ø3.6 M3 holes allow `1.06°` (`4.1 mm` at middle tip); never use it as a finger measurement datum.
* **Not covered:** deflection under load, thermal drift, wear/creep, cosmetic skins, dynamic wires, paths between poses (e.g. `pinch_little` and `fist` require staged trajectories).

## Jigs & coupons

| Jig / Coupon | Sizes / Coverage | Missing / Action |
|---|---|---|
| Centring cup (`qualification/slim/cup_master`) | Barrel `16.04–16.06`, collar `14.64–14.66`, `0.03` runout; root collar `14.57–14.60` | Hold neck back (`-Y`) while tightening (`0.137 mm` shift vs `0.272 mm` toward `+Y`) |
| Ear screw gate | Flat steel strip 5 wide + `0.05` feeler on ear front | Add ear screws, ear front (`≥ 7.25`), ear thickness (`1.45–1.55`) to `qualification/measurements.csv` |
| Bend zero bar | Ground bar `5 × 130` on three Ø16 barrels (`X 3.5..8.5`); `0.05` feeler over `27` ≈ `0.1°` | Not yet in CAD; needed for #10–#12 |
| Slot / pocket combs (PETG) | Tab slot `14.70 / 14.90 / 15.10`; finger pocket `2.84 / 3.00 / 3.10`; thumb slot `3.35 / 3.60 / 3.70` | Proves ±0.20 print band on actual Kobra X |
| Insert template | Real metal seat + real `palm_guard` | Mandatory to hold `±0.10` insert position |

## Evidence & commands

* [tolerances.py](tolerances.py) reads live CAD constants from `slim/links.py`, `slim/thumb.py`, `slim/palm.py` and computes every stack; `--cad` runs single-threaded exact-solid checks across all 20 motor joints (`bezel`, `barrel`, `ears`, `screw 4.00`, `screw 4.24` + 8-direction `HELD` displacements) plus real-solid thumb tip and palm checks (verified against H900 MCP links + R0.30/R0.50 fillets).
* [calibration.py](calibration.py) evaluates deterministic error regimes (uncalibrated correlated `HELD` vs. post-calibration static vs. press-and-rock play vs. bench dial-indicator screening), tests safer alternative spread conventions without editing `profile.json`, and runs real 3D BRep FK on high-priority worst poses + perturbed negative controls (`calibration.json`).
* [results.json](results.json) and [calibration.json](calibration.json) store all computed stacks, source SHA-256 hashes, live `cad_dims`, 20-joint `cad` results, `cad_features`, and `brep_fk` comparisons.
* [limits.json](limits.json) documents every band and source (marking assumed `screen` values vs. published standards).
* [test_tolerances.py](test_tolerances.py) and [test_calibration.py](test_calibration.py) enforce negative/fault controls and regressions (zero-band nominal, legacy v1.0 failures vs. live CAD passes, wrong ear/rotor/thumb screws, coarse print & loose insert failures, uncalibrated `3.80°` BRep crash control, robust candidate invariants, and source-hash / exact-solid agreement).

## Kinematic calibration, robust pose subset & real BRep FK

Deterministic worst-case bounds only — no synthetic probabilities, no hardware-powering advice, and no edits to `slim/architecture/profile.json`. This separates **mechanical tolerance, bearing play, and runout** from **hard physical stops** and **closed-loop actuator control**.

### Three error regimes & false-precision guard

1. **Correlated uncalibrated (`HELD`):** all fixed part biases (`palm_lateral 0.10`, `palm_roll 0.16°`, `axis_step 0.15`, `axis_parallel 0.16°`, `zero 0.20°`) lean together. Closes every tight nominal pose (`personal` `-1.44`, `rest` `-1.48`, `fist` `-0.92`, `pinch_ring` `-1.71 mm`).
2. **Post-calibration static (`cal_zero = 0.10°`, `cal_lateral = 0.05 mm`):** fixed per-finger bias is measured on the bench (0.05 feeler over 27 mm zero bar + dial indicator) and absorbed into software zero offsets/limits. Every nominal pose turns positive (`personal +0.53`, `rest +0.59`, `fist +0.66`, `hero +2.03`, `pinch_ring +0.29 mm`), leaving only calibration residual plus **non-repeatable press-and-rock play** (`rock_deg` per joint).
3. **Direct bench screen (#11 press-and-rock):** measure each finished finger's static bias + half-play under light side load directly against the palm datum (`max_per_finger = nominal_gap / 2`, or `(nominal_gap - 0.20) / 2` with 0.20 reserve).
4. **False precision:** report toolmaker/bench targets at **`0.05 mm` / `0.05°`**; sub-0.01 mm CAD deltas are masked by 0.05 feeler resolution and unmeasured J1506 bearing tilt (`6.0–7.0 mm/deg`).

### Safer alternative spread conventions (tested, zero motion warnings)

Preserves default `personal` straight reach (`mcp=pip=dip=0`) and active pinching finger + thumb kinematics verbatim (spread offsets in degrees `[index, middle, ring, little]`, overlaid with `pose-final` `profile.json` `9ba904b4f243e4cc` for `hero` and final 5.5° CMC pinches):

| Pose / Candidate | Spread `[I, M, R, L]` deg | Nominal min | Uncal `HELD` | Cal static | Cal + `0.10°` rock | Max rock before contact | Real 3D BRep min |
|---|---|---:|---:|---:|---:|---:|---:|
| `personal` (default) | `[-0.15, 0.2, 0.09, 0.03]` | 0.93 | **-1.44** | +0.53 | **-0.08** | 0.09° | 2.65 |
| `rest` (default) | `[0, 0, 0, 0]` | 0.94 | **-1.48** | +0.59 | +0.01 | 0.10° | 2.67 |
| `fist` (default) | `[0, 0, 0, 0]` | 0.86 | **-0.92** | +0.66 | +0.32 | 0.16° | 2.58 |
| `pinch_ring` (default) | `[0, 0, 0.43, 0]` | 0.62 | **-1.71** | +0.29 | **-0.25** | 0.05° | 2.43 |
| `hero` (`wired19`) | `[-6.0, -2.0, 1.0, 4.5]` | 2.46 | -0.20 | +2.03 | +1.35 | 0.30° | 4.21 |
| `open` (existing) | `[-8.0, -2.0, 2.2, 6.9]` | 3.02 | **+0.43** | +2.58 | +1.88 | 0.37° | — |
| `spread` (existing) | `[-10.19, -2.96, 1.93, 9.01]` | 3.19 | **+0.61** | +2.75 | +2.06 | 0.40° | — |
| `personal_fanned` | `[-8.0, -2.0, 2.2, 6.9]` | 3.02 | **+0.43** | +2.58 | +1.88 | 0.37° | **4.80** |
| `rest_fanned` | `[-8.0, -2.0, 2.2, 6.9]` | 3.02 | **+0.35** | +2.63 | +1.96 | 0.39° | — |
| `fist_fanned` | `[-8.0, -2.5, 4.0, 10.0]` | 1.74 | -0.17 | +1.57 | +1.14 | 0.34° | **3.59** |
| `pinch_index_parked` | `[active, 4.5, 7.5, 12.5]` | 2.78 | **+0.10** | +2.36 | +1.68 | 0.35° | — |
| `pinch_middle_parked` | `[-6.0, active, 6.0, 10.5]` | 3.15 | **+0.60** | +2.78 | +2.16 | 0.44° | — |
| `pinch_ring_parked` | `[-9.0, -3.5, active, 6.5]` | 2.83 | **+0.19** | +2.45 | +1.77 | 0.36° | **4.64** |
| `pinch_little_parked` | `[-9.0, -3.5, 1.0, active]` | 2.87 | **+0.19** | +2.45 | +1.77 | 0.36° | — |

* **Real 3D BRep FK vs. `_outline()`:** Bare 3D BRep finger solids + distal motors clear by **`+1.70 to +1.81 mm` more** than `_outline()` (which reserves the `-X` wire tail). Under `0.50°` inward spread error in `personal`, `_outline()` drops to `-0.34 mm` (wire-tail zone entered) while bare BRep is `1.50 mm`; under uncalibrated `3.80°` clocking, real BRep solids crash to **`0.000 mm`** on both `index-middle` and `ring-little`. Under `0.50°` inward error in `personal_fanned`, `_outline()` stays `≥ 2.74 mm` and bare BRep `≥ 4.50 mm`.
* **Coupled pinch landing bound:** `7.81–8.67 mm/deg` combined sensitivity means keeping thumb-to-finger tip landing inside one `2.0 mm` soft-tip thickness requires **`≤ 0.23°–0.26°` coupled residual per joint** (after static zeroing, `0.10°` cal residual leaves `0.78–0.87 mm`, leaving `~0.13°` per joint for non-repeatable press-and-rock play).

* **Requalification `p58` (`b9375fb`, `poses62` `profile.json` `3fdec0ce035c`, `tip44` incl. `little42` + `1ab8d266`):**
  - All 20 motor joints (`bezel 0.4085`, `barrel 0.500`, `ears ≥ 0.400`, `screw 4.00 ≥ 0.400` / `≥ 0.250` displaced), sculpted thumb pad (`blade_to_slot_floor 0.400`, `screw_510_to_plastic_below 0.384`, `screw_510_to_pad_button 0.150`), and setup carrier (`setup/fixture.py`, zero 3MF/STL or datum change) hold with zero regression.
  - **Impact of `poses62` physical Plate-surface pinches:** All four unparked pinches tighten on `_outline()` (`pinch_index` `0.61 mm` / `-2.00` uncal `HELD` / `0.04°` rock; `pinch_middle` `0.62` / `-1.93` / `0.04°`; `pinch_ring` `0.62` / `-1.71` / `0.05°`; `pinch_little` lateral opposition `-0.53°` `0.57` / `-1.70` / `0.05°`). Because `index` (`+1.21°`) and `little` (`-0.53°`) sit close to the adjacent spread limits (`+8°` ring / `-7°` middle), `pinch_index_parked` (`[active, 5.6, 8.0, 14.0]`) and `pinch_little_parked` (`[-14.0, -7.0, -4.5, active]`) no longer clear uncalibrated `HELD` on `_outline()`, but **hold cleanly post-calibration** (`0.22°–0.30°` rock margin; `pinch_middle_parked` and `pinch_ring_parked` still clear even uncalibrated `HELD`).
  - **Proxy vs. real BRep:** `_outline()` remains strictly a conservative wire-tail proxy (`+1.72 to +1.85 mm` below bare 3D BRep across all 4 new pinches: `pinch_index 2.33`, `pinch_middle 2.47`, `pinch_ring 2.42`, `pinch_little 2.40 mm`; parked `3.76–4.64 mm`). Calibration thresholds (`0.10°` zero bar, `0.05 mm` dial) remain governed by the wire-tail proxy, not relaxed to bare BRep.
* **Narrower `HELD` vs. uncontrolled `OPEN` FDM & reset/backdrive:** All 6 live printed/drilled fits hold ONLY under `HELD` (`±0.20` coupon-verified FDM, `±0.10` template-set inserts, Datum A sorted screws) and **still close under uncontrolled `OPEN` desktop FDM (`±0.50`)** (`-0.20 mm` slots, `-0.15 mm` cuff, `-0.14 mm` seat holes, `-0.20 mm` proud guard heads). On **reset / manual backdrive**, joint zero is held purely by friction of 5× plain `SNZCXS-M1.6-3` (`1.20 N·m` at `0.10 N·m`, `0.84 N·m` at `0.07 N·m` vs `0.90 N·m` motor peak; `-ALK` drops to `0.60 N·m` and slips below peak) — always witness-mark every root/motor and re-verify zero on the bench carrier after any hard backdrive or reset.
* **Easy rerun for revised pinch endpoints:** Pass `--profile /path/to/new_profile.json` to `tolerances.py` or `calibration.py` (read-only in-memory overlay, no edits to `profile.json`).

```sh
python tolerances.py --hand ../.. [--profile NEW_PROFILE]            # numbers, ~1 s
python tolerances.py --hand ../.. --cad                              # plus 20-joint & tip/palm solids, ~1.5 min, one thread
python calibration.py --hand ../.. [--profile NEW_PROFILE]           # error regimes & robust pose candidates, ~1 s
python calibration.py --hand ../.. --cad                             # plus real 3D BRep FK comparison, ~25 s, one thread
HAND20=../.. python -m pytest -q test_tolerances.py test_calibration.py setup/test_setup.py
```

* [S1] ISO 4762:2004 / ISO 4759-1 Grade A `js15` length table (stand-in only; NBK `SNZCXS-M1.6` and Misumi `CBSST2-5` / Azuma `SLH0205` publish no length/head tolerances).
* [S2] [Hubs, dimensional accuracy of 3D printed parts](https://www.hubs.com/knowledge-base/dimensional-accuracy-3d-printed-parts/)
* [S3] [IS 1821:1987, Indian adoption of ISO 273](https://law.resource.org/pub/in/bis/S01/is.1821.1987.pdf)
* [S4] [Mosrac J01506-00000 V1.0](https://www.mosrac.com/uploads/pdf/mosrac-j1506-motor-catalog.pdf)
