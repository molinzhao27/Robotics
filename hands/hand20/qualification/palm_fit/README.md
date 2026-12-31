# HAND20 Slim Radial Palm & Guard Fit Trial (`qualification/palm_fit`)

> **R120 L8 nominal crop check only.** No physical measurement or authorization to print, heat inserts, or operate hardware follows from this test.
> The two radial crops and tab gauge total **6.258 cm³** in CAD, or **7.70 g** using the model’s PETG density. The crops isolate the slot and guard checks in rows 1 and 5. The open ±0.50 mm allowance is a design assumption.
> [The current report](report_r120_l8.json) checks the assumed Mosrac J1506 envelope. The motor, seats and printed coupons remain unmeasured. [The measurement sheet](measurements.csv) is blank.

The original [`report.json`](report.json) is archived evidence for an earlier profile. Its source hashes and results remain unchanged. The current CLI writes a separate check using the active profile and skeleton. The coupon volume is a CAD estimate. Kit 8a uses separate slicer figures and retains its physical holds.

## Six-Row `OPEN ±0.50` Coverage Map (Skip Duplicates)

| # | Live Fit ([tolerances](../../verification/tolerances/README.md)) | `HELD` vs `OPEN` Margin | Proposed check before any hardware trial |
|---|---|---|---|
| **1** | Palm slot around `14.50 mm` seat tab (`TAB_FIT = 0.20/side` → `14.90 mm`, flat + `20°` thumb) | `+0.150` vs **`-0.200 mm`** | **This coupon (`palm_frame_radial_crop` + `tab_gauge_14p50` / real seat)** |
| **2** | Finger tip pocket on `2.60 mm` tongue (`SLIDE = 0.20/side`, `-Y` mouth-down) | `+0.150` vs **`-0.200 mm`** | **Reuse real part:** print 1× actual `little_dip_tip` (`~1.2 g`, tightest `0.924 mm` wall, 0 inserts) |
| **3** | Thumb core slot on `3.20×9.40 mm` blade (`_BELOW = 0.40`, `-Y` mouth-down, `3.60 mm` bridge) | `+0.150` vs **`-0.200 mm`** | **Reuse real part:** print 1× actual `thumb_ip_tip` (`~2.1 g`, 0 inserts) + `CBSST2-5` dry-fit |
| **4** | Cuff tongue in palm wrist (`CUFF_FIT = 0.35/side`, `-Z` vs `-Y`) | `+0.150` vs **`-0.150 mm/side`** | **Reuse existing:** [cuff_release](../cuff_release/README.md) (`wrist_stub` `-Z` down + `glove_collar`) |
| **5** | Seat M2 `Ø2.40` & guard `90°` CSK over `RX-M2x4` inserts | Seat `+0.084` vs **`-0.141`**; CSK `0.000` vs **`-0.200 mm`** | **This coupon (`palm_frame_radial_crop` + `palm_guard_radial_crop`)** |
| **6** | Wrist stand M3 `Ø3.60` over `RX-M3x5.7` inserts | `+0.110` vs **`-0.090 mm`** | **Reuse existing:** [WF1_gauge](../wrist/README.md) |

## Parts & Print Hints (Linux Slicer Owner Slices Independently)

| Part | Mass (PETG) | Print Pose (`STL` at `Z = 0`) | Support | Bed Area | Features Extracted (Canonical `slim.palm`) |
|---|---:|---|---|---:|---|
| `palm_frame_radial_crop` | `6.57 g` | **`-Z` down** (matches `palm_frame`) | `part` (3 mm brim) | `124.3 mm²` | Flat `index_spread` `14.90 mm` slot (Option C `-3.50 mm` Y pullback) + `1.5 mm` cheeks + `2× RX-M2x4` pockets; `20°` tilted `thumb_opposition` slot + `2× RX-M2x4` pockets; `guard_1 (-22, 3.2)` & `guard_3 (-21, 44)` towers (`40.81 mm` pitch). |
| `palm_guard_radial_crop` | `0.72 g` | **`+Z` down** (`rx = 180°`, matches `palm_guard`) | `none` (3 mm brim) | `355.7 mm²` | Matching `guard_1` (tightest `0.40 mm` rim) & `guard_3` `Ø2.40` bores + `Ø4.0 × 90°` countersinks (`GUARD_RECESS = 0.10`, `40.81 mm` pitch, Option C `-3.50 mm` distal pullback). |
| `tab_gauge_14p50` | `0.41 g` | **`-Z` down** | `none` | `132.4 mm²` | Off-motor `14.50 × 2.50 mm` flat tab proxy with `2× Ø2.40` M2 holes (`10.6 mm` pitch). **Never trust unmeasured — caliper-verify to `14.45–14.55 mm` before use** (or use a real machined `palm_*_seat` / `14.50 mm` steel gauge block). |

Common Kobra X PETG recipe hints (`printing/production/recipes-slim.json`): `0.40 mm` nozzle, `0.16 mm` layers, `0.20 mm` first layer, **`0.42 mm` first-layer width**, 4 walls, 40% infill.

## Bench Checks (Record in [measurements.csv](measurements.csv))

1. **Caliper screen before dry-fit:** Measure `index` and `thumb` slot widths (`14.90` nominal, accept `14.65–15.15`), `Ø3.20` insert pockets (`3.00–3.25`), `guard_1 → guard_3` pitch (`40.81 ± 0.20`), and `tab_gauge_14p50` width (`14.50 ± 0.05` — reject/reprint if outside).
2. **Slot entry (off-motor):** Drop caliper-verified `tab_gauge_14p50` (or a real machined `palm_*_seat`) straight into both the flat `index` slot and the `20°` dressed `thumb` slot. Must enter freely without forcing the `1.5 mm` cheeks.
3. **Insert & guard countersink check (per supplier docs only):** When authorized to install `ruthex RX-M2x4` inserts (iron tip `≤ Ø3.7 mm` per `ruthex` supplier documentation), template-set inserts using the seat/`palm_guard_radial_crop`, re-verify slot width after cooling (check for boss swell), and check `ISO 14581 M2×6` head flushness (`0.00–0.20 mm` recess, zero proud head).

## Explicitly Unqualified (Do NOT Extrapolate From This Coupon)

* **Full-span `palm_frame` warping** across the `86.4 × 82.7 mm` Option C tray, ribs, wrist floor, and ulnar side (`guard_4` at `(30.0, 27.5)`, `SLOT_Y = 39.25` — outside this radial crop).
* **Actual heat-set insert pullout strength or thermal drift** across all 24 palm bosses.
* **Horizontal M3 wrist pocket droop** on `palm_frame` arm face (`Y = -25`).
* **Full-hand digit seat insertion, wiring clearance, and tool access** (`Wera 2054` / `T6` lanes on full assembly).
* **Any powered, motor, electrical, or load claim.** Passing this coupon proves only local feature printability on one spool/profile — never full assembly.

## Rebuild & Tests

From `hands/hand20` (single CPU thread):

```sh
python -m qualification.palm_fit.coupon --hand .
HAND20=. python -m pytest -v qualification/palm_fit/test_palm_fit.py
```
