# First prints on the Kobra X

Start with the 1:1 paper size sheet, the filament/process check ([kobra-filament.md](kobra-filament.md)), the first fit coupon (hole/slot ladder), and the **unpowered 23-part R120 L8 passive fit hand**. Always check **`dist/print/MANIFEST.json`** (or `ACTIVE_3MF_SHA256SUMS` inside the unpowered fit bundle `HAND20-R120-L8-unpowered-fit.zip`) for the current files and checksums. No motor, metal, or electronics are needed. **No physical hardware is available and all print packages remain under physical hold until you verify your filament spool and print process.**

The wider order is in the [build sequence](build-sequence.md). Shopping priorities and open holds are in [hardware decisions](hardware-decisions.md), and nominal digital checks are summarized in [verification.md](verification.md).

## Filament and print-process hold (read first)

Read [White PETG for HAND20 R120 L8 · Kobra X](kobra-filament.md) before slicing or printing:

* **Recommended spool:** buy **one** `eSUN PETG+ White`, `1.75 mm × 1 kg` wound spool (select White `#F6F6F6`, a colour identifier; no separate stock number verified). The eSUN PETG+ data sheet (p. 3) supports `230–250 °C` nozzle and `75–90 °C` on PEI, matching the `230 / 75 °C` embedded in all seven approved `.3mf` projects (whereas Anycubic PETG specifies `60–70 °C`).
* **All print packages remain under physical hold:** even with `75 °C` valid on paper for eSUN PETG+, embedded `300 / 350 mm/s` speed targets (before the `8 mm³/s` flow cap) and the `30%` fan minimum require a physical process check before printing full plates.
* **External optional eSUN process trial (gauge first, not a released profile):** the 7-project eSUN process trial is an **external optional supplement for external testing only**. Start with the Kobra X **gauge first** on a **copy** of Plate 0 (`Gauge` + `I3`, leaving the archived `.3mf` untouched): `240 °C` nozzle / `75 °C` bed, `50 / 50 mm/s` first layer, `<= 80 mm/s` later (keeping slower features, `30 mm/s` bridges, and the `8 mm³/s` cap), fan off on layer 1 then `50%` normal and `90%` overhangs. **Re-slice and inspect every changed project** — prior path checks cover unchanged settings only. Never mix trial and stock kits, and treat all trials and covers as unqualified. Preserve scale, placement, brims, and Plate 4's Arachne walls.

## Approved unpowered Kobra X order

| Order | What | Where |
| ---: | --- | --- |
| 1 | 1:1 size sheet, on paper at 100 % | [A4](size-check/hand20-size-check-A4.pdf) or [US Letter](size-check/hand20-size-check-Letter.pdf), with [guide](size-check/README.md) |
| 2 | First fit coupon (hole and slot ladder) | [01_ladder](../printing/kit/01_ladder_PETG_sample.3mf) or `dist/print/1-printer-check/` |
| 3 | White fingertip appearance sample (optional) | `dist/print/0-fingertip-sample/` ([about it](../qualification/profile_sample/README.md)) |
| 4 | **Plate 0** (`Gauge` + `I3`) and **R120 L8 full tips** first — test **one** flexion joint before printing the remaining five plates | `dist/print/2-passive-hand/` or `HAND20-R120-L8-unpowered-fit.zip` |
| 5 | Remaining five approved passive-hand `.3mf` projects (`23` printed parts + `59` M3 hardware = `82` solids, fit gauge separate) | `dist/print/2-passive-hand/` or `HAND20-R120-L8-unpowered-fit.zip` |

### Approved seven `.3mf` projects (`v40` library verified; physical hold active)

The `v40` print library (`hand20.r120l8.v40`) ships `19` kits / `48` projects in the full release and `14` kits / `34` projects in the unpowered release (`dist/print/MANIFEST.json`), with zero G-code and verified A4/Letter size-check PDF parity. Inside `2-passive-hand/` (and the standalone `HAND20-R120-L8-unpowered-fit.zip` bundle), **these exact seven `.3mf` projects** cover the unpowered R120 L8 passive hand (no earlier thumb or tip projects enter this kit):

| Project label | Path in `2-passive-hand/` | Contents | Effective layers & walls |
| --- | --- | --- | --- |
| **Plate 0** | `trial11-nowaste-plate0-test_PETG_L0.20.3mf` | Fit gauge and `I3` (once) | `0.20 mm` Classic |
| **mock212 palm** | `mock212-palm_PETG_L0.20.3mf` | One palm (preset label says `0.16 mm`; effective `0.20 mm`) | `0.20 mm` Classic |
| **Plate 2** | `trial11-nowaste-plate2-index-middle_PETG_L0.20.3mf` | `I1–I2` and `M1–M3` | `0.20 mm` Classic |
| **Plate 3** | `trial11-nowaste-plate3-ring-little_PETG_L0.20.3mf` | `R1–R3` and `L1–L3` | `0.20 mm` Classic |
| **R120 L8 Plate 4** | `r120l8-plate4-thumb_PETG_L0.20.3mf` | `T1`, `T2`, `T3` (`3 / 6 / 3 mm` outer brims) | `0.20 mm` **Arachne** — do not reset to stock Classic |
| **R120 L8 full tips** | `r120l8-tips-full-x5_PETG_L0.16.3mf` | Index, middle, ring, little, sculpted thumb (`6 mm` outer brims) | `0.16 mm` Classic |
| **True cuff pair** | `true-cuff80-wrist-pair_PETG_L0.16.3mf` | Both wrist halves (no brim) | `0.16 mm` Classic |

* **No G-code and no print automation:** Projects carry geometry and slicer settings only, with **no G-code, no machine code, and no Mac slicer scripting**. Open and slice each project by hand.
* **Withdrawn, held, external, and fit-only items:**
  * Kits **`4b` (thumb CMC wire jig)** and **`4d` (opposition wire jig)** are **withdrawn** — do not print or use them. Kit **`4c-thumb-stencil-aid`** is an independent `thumb_ip_tip` alignment aid & `P4a+P4b` 1:1 mask only (zero dependency on `4b`/`4d`; no adhesive selected).
  * **Original `8b` panel & `8d` nail holds:** exact CAD confirmed that the original `8b` panel clashes with the frame at its right lip by `0.001125 mm³` and the original `8d` PETG nail intersects its TPU cap in two solids totalling `0.01390653 mm³` inside `thumb_ip` (hold both originals). Separate standalone isolated relief components (`8b` relief, A2 `working_little_relief`) are unqualified trials and **must never silently replace production**.
  * **Cover print molds & sleeve bench:** `10c-cast224-pad-molds` are experimental pad molds (cast cups on hold; unrelieved little mold blocked) and **do not substitute for a matching sleeve**. The Seam matching-sleeve bench supplement (`10` STLs) remains on hold.
  * **PETG yoke fit surrogate vs machined metal yoke:** the standalone R120 L8 CMC yoke PETG surrogate (`dist/fit-only/R120_L8_CMC_yoke_UNPOWERED_mm.stl`) is **strictly for unpowered, unloaded fit practice** (excluded from Kit 8). Powered use requires machined **`17-4PH H900` steel** (`dist/machining/R120_L8_CMC_yoke_17-4PH_H900_mm.step`).
* **Regenerate raw passive CAD:** To regenerate raw unpowered passive hand STLs and STEPs from a checkout (without slicing), run `python -m tools.passive_kit --out dist/passive_kit` ([guide](../tools/passive_kit/README.md)). See the [passive hand guide](../slim/mockup/README.md) for assembly order and M3 hardware.

Optional separate unpowered benches (never mix hardware with the 23-part passive hand or powered kits):

| What | Where |
| --- | --- |
| Hand-turned overtravel gauge rig (separate screw kit: `1× M3×16` + `1×` locknut + `3× M1.6×6` ISO 4762) | `dist/print/2c-overtravel-gauge/` ([overtravel notes](../engineering/overtravel/README.md)) |
| Open test collar & groove gauge bench | `dist/print/2d-open-collar-bench/` |
| Dummy drive, seat, and friction arm | [02_fixture](../printing/kit/02_fixture_PETG_sample.3mf) |
| Flexible bend strip (TPU 95A) | [03_strip](../printing/kit/03_strip_TPU_95A_sample.3mf) |
| Archived baseline passive joint (optional practice only, wider links) | [joint](../prototype/plates/joint.3mf) ([guide](../prototype/INDEX.md)) |

Do not mix archived baseline or superseded pre-R120 parts with the HAND20 R120 L8 hand. Files in an export's `reference/` folder are not for printing. Motor gauges are a [separate step](#gauges-for-a-motor-purchase).

## Open projects by hand

* Confirm the **0.4 mm hardened steel nozzle** and clean, dry textured PEI plate are fitted.
* Start Anycubic Slicer Next yourself, then open one `.3mf` as a project. On macOS, do not run repository slicing scripts and leave project plates unnamed.
* If the slicer closes unexpectedly, import raw STL files into a new project and enter settings by hand. Regenerate current passive STLs with `python -m tools.passive_kit --out dist/passive_kit` (do not print archived s0.2 files in `slim/mockup/stl/`). Coupon STLs live in [qualification/exports](../qualification/exports/) and [prototype/joint](../prototype/joint/).

## Checkpoint A, the first fit coupon (ladder)

Let it cool, remove the brim, and follow [the ladder instructions](../qualification/README.md):

1. Measure the plate (nominal `50 × 41 × 4 mm`).
2. Try gauges or the real screw and pin in each hole, largest first. Do not cut threads into the plastic.
3. Record the smallest repeatable free fit in [measurements.csv](../qualification/measurements.csv), with spool, settings, and print date.

**Continue when** the labels read cleanly, walls are complete, and hole fit repeats.

## Checkpoint B, one passive joint (trial ONE first)

**Unpowered 23-part passive fit hand hardware (`82` solids total = `23` printed parts + `59` separate M3 hardware pieces; fit gauge separate — buy a small one-joint starter set first before the full `59`-piece kit):**

* `17 × M3×18` fully threaded ISO 4762 / DIN 912 socket head cap screws (`15` finger/thumb flexion + `2` split wrist)
* `5 × M3×14` fully threaded ISO 4762 / DIN 912 socket head cap screws (`5` spread/opposition)
* `22 × DIN 985 M3` nylon-insert locknuts
* **Default `15 × DIN 433 / ISO 7092 M3` small washers** (`3.2 × 6 × 0.50 mm`; ID `3.20–3.38`, OD `5.70–6.00`, thickness `0.45–0.55 mm`) — **one under each of the 15 flexion socket HEADS only**, never under the nut, none on wrist or spread. Regular DIN 125 (`OD 7 mm`) washers will **not** fit the `6.20 mm` counterbore.

Start with **Plate 0** (`Gauge` + `I3`, or your optional Plate 0 copy trial) and **R120 L8 full tips**. Check the gauge's `6.8 mm` slot, `3.4 mm` bore, and `5.7 mm` nut pocket across flats. Join `I3` (`index_3_middle`) to the full index tip with **one** `M3×18` screw, **one** `DIN 433` washer under the socket head, and **one** `DIN 985 M3` locknut ([joint test](../slim/mockup/README.md)). Check all four before printing the remaining plates:

1. **Loose washer drop & flat seat.** The `DIN 433` washer must drop freely into the printed `6.20 mm` counterbore and seat flat under the screw head. If it wedges or tilts, **stop** — do not force it.
2. **Nylon grip & free motion.** The nut must fully engage with verified prevailing nylon drag, and the joint must turn smoothly by hand from straight to `80°` three times with no binding, cracks, or whitening.
3. **Measure tail protrusion before moving.** Tail must be **`<= 0.25 mm` proud** on bare flexion joints, and **flush or recessed (`<= 0 mm`)** if any sleeve or cover will be fitted. If over, swap for a shorter measured screw or reject — no tape substitute and no default trimming.
4. **Conditional bare-fit fallback only.** If `DIN 433` washers wedge or ride the head fillet, a washer-free `M3×18 / M3×14` fallback is permitted for **bare fit only** under the exact same caliper (`<= 0.25 mm` proud) and nylon-drag checks.

When you later evaluate **R120 L8 Plate 4**, inspect `T2`'s slot roof, thin ledges, `3.42 mm` overhang reach at `Z 15.8 mm`, and inclined bore exits before assembling.

## Checkpoint C, build the passive hand

With neighbouring fingers on the palm, five finger flexion screws cannot be reached with a straight `2.5 mm` hex key (all three flexion joints of middle, plus knuckle and middle of ring). Follow this sequence:

* [ ] **1. 15 off-palm flexion joints first (with washers).** Build all five digit chains off the palm (`15 × M3×18`, `15 × DIN 433` under-head only, `15 × DIN 985` locknuts). Verify washer seating, nylon drag, free motion, and caliper protrusion (`<= 0.25 mm` bare; `<= 0 mm` if covered) on every joint ([steps](../slim/mockup/README.md)).
* [ ] **2. Seat digit chains via the palmar normal, then 5 dorsal spread/opposition screws.** Fasten from the dorsal side with `5 × M3×14` screws (**no washers**) and `5 × DIN 985` locknuts.
* [ ] **3. Fit the split wrist last.** Drop `2 × DIN 985` locknuts into the palm slots, fit both split wrist halves ([true_cuff guide](../qualification/true_cuff/README.md)), and fasten with `2 × M3×18` screws (**no washers**).
* [ ] **4. Manual posing rule (unpowered passive hand only).** Confirm all 20 joints move freely. **Move the thumb first with the fingers straight, then curl the fingers, and stop at first touch or resistance.** Keep this manual dry-fit rule strictly separate from named powered CAD paths (which route through `fold`) and from viewer-only **`round_ok`** (`81.305°` thumb pitch, staged via `ready_ok`, no shortcut, rigid tips overlap — never conflate with physical contact or use passive posing for motor control).

This kit is an **unpowered** fit-and-motion trial only (`82` solids). It does **not** qualify purchase of actuators, nor does it test motor torque, strength, wiring, or real-motor fit ([passive assembly](../verification/passive_assembly/README.md)).

## Gauges for a motor purchase

These belong to the motor intake gates in the [build sequence](build-sequence.md#gates), not to the passive hand.

| Gauge | Packaged kit (`dist/print/MANIFEST.json`) | Loose files in git (no slicer settings) |
| --- | --- | --- |
| G1 form gauge | `6-motor-gauges` | [front](../qualification/gauges/g1_front.stl), [rear](../qualification/gauges/g1_rear.stl), [reserve](../qualification/gauges/g1_reserve.stl) |
| Slim one-motor coupons | `6-motor-gauges` | [combined plate](../qualification/slim/exports/plate.stl) ([guide](../qualification/slim/README.md)) |
| G2 cup (archived baseline only) | `12-baseline-bench` | [g2_trial](../qualification/gauges/g2_trial.stl) |

If slicing from loose files, print flat side down without supports at **0.10 mm layers** for G1 and the Slim coupons ([gauge guide](../qualification/GAUGES.md)). `_master` files are for machining. Printed gauges are for unpowered fit practice only — always measure a delivered motor separately.
