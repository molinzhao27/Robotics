# HAND20 Slim Fastener Sorting & Ear-Front Protrusion Reference

Engineering verification kit for 100% incoming sorting of the **206 metal-threaded micro fasteners** across **3 lots** on Slim `s0.2 r1`, plus the governing **`≤ 0.05 mm` ear-front protrusion check**.

> [!IMPORTANT]
> **Do NOT depend on `0.05 mm` 3D-print accuracy.** Desktop PETG on a Kobra X holds `±0.20 mm` (coupon-qualified `HELD`) to `±0.50 mm` (`OPEN`) — `4×` to `10×` coarser than the `0.05 mm` ear-front limit. Here, PETG prints are **strictly workholding carriers**; every pass/fail decision uses a **verifiable metal reference face**, an **authentic measured zero (`zero_mm`)**, and an **explicit positive uncertainty bound (`bound_mm > 0`)**.
>
> **No tightening torque, preload, or transmission capacity is assumed or invented.** NBK's `0.10 N·m` (plain `SNZCXS-M1.6`) / `0.05 N·m` (`-ALK`) is a shallow-recess assembly ceiling—not fastener strength, not guaranteed preload, and not joint slip torque.

---

## 1. The 3 Lots & Narrowest Legitimate Bounds (206 Micro Fasteners)

All lengths are measured strictly from **Datum A (flat under-head bearing plane)** to the screw tip, never from the top of the head. All proprietary low-head screws below have **no published vendor head/length tolerances** (`Measured-only`).

| Lot | CAD IDs | Qty | Candidate (alt) | Standalone Datum-A Accept (mm) | Governing Assembled Gate |
|---|---|---:|---|---|---|
| **Lot 1** | `S1r` (rotor) | **100** | NBK `SNZCXS-M1.6-3` | **`2.80–3.10`** | Protrusion through actual metal root floor **`1.70–2.00 mm`** (**hard reject `> 2.20 mm`** — J1506 flange holes break through into reducer). Reject `-ALK`. |
| **Lot 2** | `S2e` (ear) + `S4t` (finger tip) | **88** (80 + 8) | NBK `SNZCXS-M1.6-4` | **`3.80–4.05`** *(strict `3.80` min vs `3.76` ISO `js15`; 100% inspection)* | **Ear (`S2e`, 80×):** straightedge + `0.05 mm` feeler (or dial indicator) directly on **metal motor ear front**: **`≤ 0.05 mm` proud** + **`≥ 1.25 mm`** (`≥ 3.5` pitches) thread engagement + `0.20 mm` feeler rotation check (`15/20` moving-link joints critical: 14 finger + `thumb_opposition`; `16/20` in tolerance sweep). **Finger tip (`S4t`, 8×):** aligned to `3.80–4.05` for `little_dip_link` pulled-down `SLIDE = 0.20 mm` stack (`slim/docs/tip_corners.md`: `-X` ligament drops to `0.515` nom / `0.480` 6H / `0.400` minus `0.08` CNC at `z = -1.22`); accepted `tip44` `print-review44` (`1ad55baa…`) slices T4 `Ø3.00` at **`2.84–2.85 mm`** (`2.64–2.65` at `-0.20` dia = `+0.14–0.15` over `Ø2.50` T4; `-0.20`/side binds) and M1.6 at **`1.73–1.74 mm`**. Run dry go/no-go `Ø2.50` T4 & `1.60` screw drop-through check on physical first article (unverified). |
| **Lot 2b** | `S3c` (cheek) | **16** | NBK `SNZCXS-M1.6-4` | **`3.80–4.10`** *(segregate `4.05 < L ≤ 4.10` strictly to cheek bin only — never `S2e` ear or `S4t` finger-tip bins)* | **`16× Ø3.04` cheek throats** (`1.80` floor; `print-review33` grouped 8-cheek plate `3.02 mm` sliced / `2.82 mm` at `-0.20` dia on closed PIP, U-slot on MCP/`little_pip`). Dry-check `Ø2.50` T4 blade on physical first article (unverified). |
| **Lot 3** | `S5th` (thumb tip) | **2** | Misumi `CBSST2-5` (verified PDF alt: Azuma `SLH0205`) | **`4.80–5.10`** | Dry-fit on `thumb_ip_blade` (zero hard contact with printed slot floor or pad button). |

Sample head screen (`n ≥ 10`/lot): `M1.6` (`SNZCXS`) `dk ≤ 2.55, k ≤ 0.53` (for `Ø2.65 × 0.55` recess); `M2` (`CBSST2-5` / `SLH0205`) `dk ≤ 3.90, k ≤ 1.35` (for `Ø4.30 × 1.40` recess).

---

## 2. What to Print vs. What Must Be Metal

Generated exports default to `.work/sorting29/` (see `manifest.json` for SHA-256 hashes and vendor-CAD interference checks).

| File | Material / Role | Print Orientation (Kobra X, 0.4 mm, PETG) | Why |
|---|---|---|---|
| `fastener_carrier.stl` | **PETG carrier** (3 segregated bays: 1 / 2 / 3 tactile V-notches) | Back wall down (`-Y` on bed, **0 supports, 0 overhangs**, 0.20 mm layers, 4 walls, 3 mm brim) | Keeps the 3 lots physically separated, holds each screw vertical, and opens a `66 × 21 × 5+ mm` front/bottom window for direct caliper jaws, micrometer, or dial indicator access. |
| `ear_protrusion_cradle.stl` | **PETG workholding cradle** (drive-local `+X` UP, `-X` DOWN) | Flat bench base down (**0 supports**, 0.20 mm layers, 4 walls, 3 mm brim) | Rests the **metal seat rear face (`X = -1.75`)** with zero clamping on the motor ears (`0.50 mm` below ears) and 360° unobstructed access to the `X = +2.25` metal ear-front plane. |
| `metal_datum_plate.step` | **STEP-only metal Datum-A strip** (`12.70 × 75.0 × 1.00 mm` steel shim/feeler leaf, drilled `Ø1.80 / Ø1.80 / Ø2.20`) | **NEVER PRINT** (no `.stl` emitted) | Provides a flat, rigid **metal Datum-A** bearing face on top of `fastener_carrier`. Alternative without drilling: lay two standard `12.7 mm` feeler leaves side-by-side in the pocket with a `1.70` / `2.10 mm` gap. |
| `sorting_plate.stl` | Combined 2-body print plate (`fastener_carrier` + `ear_protrusion_cradle`) | As exported, 0 supports | Prints both PETG carriers on one plate. |

---

## 3. Simple Step-by-Step Metrology Instructions

### A. Standalone 3-Lot Length Sorting (206 Screws)
1. **Segregate bins before opening bags:** Label 4 physical bins: `S1r (M1.6×3)`, `S2e/S4t (M1.6×4 EAR + FINGER TIP 3.80–4.05)`, `S3c (M1.6×4 CHEEK ONLY 3.80–4.10)`, and `REJECT`. Never place Baseline `M1.6×5` on the bench.
2. **Establish authentic zero (`zero_mm`) & error band (`bound_mm`):**
   - **Option 1 (Direct step-anvil micrometer / caliper outside jaws on Datum A — recommended):** Seat `metal_datum_plate` in `fastener_carrier`, drop screw into its matching bay (1/2/3 notches) so **Datum A (under-head flat)** rests on the steel strip, and measure from the **top of the steel strip** straight down to the **screw tip** through the open front/bottom window. Zero the instrument on closed jaws / gauge block (`zero_mm`) and record its authentic repeatability/resolution bound (`bound_mm`, e.g. `0.010` mic / `0.020` digital caliper).
   - **Option 2 (Depth rod / dial comparator from bench flat):** Rest `fastener_carrier` + `metal_datum_plate` on a flat glass/granite plate. Measure `H_zero` from the bench flat to the top of `metal_datum_plate` at that bay, then measure `D_tip` from the bench flat up to the screw tip; enter `reading_mm = H_zero - D_tip` (or `zero_mm = D_tip, reading_mm = H_zero`) with combined `bound_mm`. Printed carrier height cancels identically.
3. **Decide (fail-closed):**
   ```sh
   python3 hardware/sorting/decide.py length --lot S1r  --reading 2.950 --zero 0.000 --bound 0.015
   python3 hardware/sorting/decide.py length --lot S2e  --reading 3.920 --zero 0.000 --bound 0.015
   python3 hardware/sorting/decide.py length --lot S5th --reading 4.950 --zero 0.000 --bound 0.015
   ```
   Accept **only** `PASS` (exit 0). Any `UNRESOLVED` (exit 2 — error band straddles the limit) is **not a pass**: re-measure with a finer instrument or reject.

### B. Governing Ear-Front Protrusion Check (`≤ 0.05 mm` Proud, All 20 Motors)
A printed gauge **cannot** verify `0.05 mm`. Use a **metal straightedge + `0.05 mm` feeler gauge** or a **dial test indicator comparator**:
1. Fit the J1506 motor into its real metal seat (`+X → -X`), install all 4 sorted `S2e` screws from `-X` (zero washer, zero threadlocker lump under head), and set the seat rear face into `ear_protrusion_cradle` (`+X` output pointing UP).
2. **Metal straightedge + feeler setup:** Lay a hardened steel rule on edge (or `5 mm` wide ground steel strip) **tangent to the `Ø16.0` barrel across one metal ear front face (`X = +2.25`)** so it spans the tapped ear hole (`r = 9.60 mm`, clearing the `R = 8.00` barrel by `≥ 0.15 mm`). Do **not** bridge across two adjacent ear holes through the `Ø16` barrel. Attempt to slip a **`0.05 mm` feeler leaf** between the straightedge and the metal ear front face beside the screw: if the screw lifts the straightedge enough to admit `0.05 mm` (or visibly rocks), **FAIL**.
3. **Dial test indicator / comparator setup (preferred for quantitative log):** Zero a `0.01 mm` dial test indicator directly on the **metal ear front face (`X = +2.25`)** adjacent to the hole (`zero_mm`), sweep onto the screw tip (`reading_mm`), and evaluate with `decide.py` together with measured `seat_mm` and `ear_mm` to confirm `≥ 1.25 mm` thread engagement:
   ```sh
   python3 hardware/sorting/decide.py ear --protrusion 0.020 --zero 0.000 --bound 0.010 \
     --screw-length 3.920 --seat 2.500 --ear 1.500
   ```
4. Hand-rotate the assembled joint through its full range and confirm a **`0.20 mm` feeler** clears the ear screw tips.

### C. Batch Quality Worksheet
Copy [worksheet.csv](worksheet.csv), record every authentic measurement (`zero_mm`, `reading_mm`, `bound_mm > 0`, `instrument`), and run:
```sh
python3 hardware/sorting/decide.py worksheet path/to/filled_worksheet.csv
```
Exit `0` = all rows `PASS`; exit `1` = at least one `FAIL` / `HARD_FAIL`; exit `2` = any `UNRESOLVED`, missing field, or invalid `bound_mm <= 0`.

---

## 4. Rebuild & Verification Commands

From `hands/hand20` (single native thread, bounded, `nice -n 15`):

```sh
python3 hardware/sorting/fixture.py --out .work/sorting29

python3 -m pytest -v hardware/sorting/test_sorting.py
```
