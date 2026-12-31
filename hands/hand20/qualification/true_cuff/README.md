# HAND20 Slim — Swappable Split Wrist at Real Cuff Station (`qualification/true_cuff`)

> **ACTIVE v15 UNPOWERED KIT COMPONENT — CAD & SLICER VERIFIED, NOT PHYSICALLY PRINTED.**
> Replaces **only** the legacy one-piece `trial11` passive `wrist` (`Y in [-25.0, +3.2 mm]`)
> with a two-piece split PETG wrist (`true_cuff_wrist_distal` upper half + `true_cuff_wrist_proximal`
> lower half marked `TC-P`) so a removable cuff ring can seat at the **real `slim/palm.py::cuff_tongue()`
> cuff station (`Y in [-3.8, +3.2 mm]`, `0.00 mm` axial offset)** — superseding the legacy
> `-30.70 mm` offset shoe in [qualification/passive_dressing](../passive_dressing/README.md).
> **Cuts, bonds, physical prints, and passive glove fit remain unproved.** No adhesive, no heat,
> and no powered-hand or load claims.

## Active v15 23-Piece Hand & Print Budget

Together with `palm` + 15 digit links (`slim/mockup/`) and the 5 swept tips ([qualification/passive_tips](../passive_tips/README.md)), this split wrist forms the **active 23-piece unpowered hand** (+ optional desk stand and wrist coupon), using default **`17× M3×18`** (`15` flexion + `2` wrist) + **`5× M3×14`** (`5` spread/opp) full-thread ISO 4762/DIN 912 screws, **`22× DIN 985 M3`** locknuts, and **`15× DIN 433 / ISO 7092 M3`** (`3.2×6.0×0.50`) washers under the 15 flexion socket **HEADS only** (**no washers on wrist or spread**; +`4× M3×12` & `4` locknuts for optional stand). Sliced budget for the two wrist halves is **`24 g`, `1 h 14 min`** (optional coupon: `9 g`, `28 min` before printing the wrist).

## Wrist Access, Dressing & Partial Removability Hazards

* **Key slot is thumb-side (`-X`) ONLY:** align the cuff ring's single anti-rotation key with the **thumb-side (`-X`)** key slot; orient `TC-P` on the lower half toward the **back of the hand (`+Z`)**.
* **A 55 mm stiff cuff ring will NOT pass over a 93 mm palm:** never force a bonded closed cuff ring over the assembled hand (`55.0 × 24.0 mm` inner bead vs `93.7 mm` knuckle breadth). Always fit and remove a stiff cuff ring **from the wrist end (`-Y`)** with the lower wrist half removed.
* **Assembly & partial removal order:**
  1. Push 2 M3 locknuts into the square palm-side slots (nylon side toward the fingers).
  2. Slide the cuff ring onto the upper half (`true_cuff_wrist_distal`) from the wrist end (`-Y`), key in the **thumb-side (`-X`)** slot.
  3. Bring the lower half (`true_cuff_wrist_proximal`, `TC-P` facing back of hand) up so its raised boss enters the pocket and captures the bead in the groove.
  4. Hold the stack to the palm and run in the **2× M3×18** screws (no washers; `2.50 mm` axial cavity clearance in `palm`; legacy `M3×16` audit repro only) from the wrist end, alternating a few turns at a time (**heads sit 18 mm deep** — use the long arm of a 2.5 mm hex key). Stop when the split line closes all round; the ring should still have a little play.
  5. **Removing the ring:** undo **only the 2× M3×18** wrist screws (reachable right through the optional desk stand). Keep split faces, boss/pocket, bead groove, and key slot clean of brim/strings — no glue, paint, or tape (gaps are `0.20–0.55 mm`).
* **Glove fit caveat:** cuts, bonds, and passive glove fit are **still unproved**; a glove cut for the motor hand sits differently on this rigid PETG stand-in.

## Compatibility with Already-Sliced Plates

* **Zero rework to all 21 other sliced parts:** `palm`, `stand`, all 15 digit links,
  and all 5 swept tips (`qualification/passive_tips`) remain **100% compatible**.
  `slim/palm.py::cuff_tongue()` clears stock `palm` (`Z in [-10.5, +10.2]`) with
  `0.000 mm³` clash (`2.40 mm` palmar clearance under `palm` at the screw pads, flush
  at `Y = +3.20`).
* **Zero new hardware:** Reuses the exact existing **2× M3×16** `wrist_screw_a/b`
  (at `(±14, 0)`), **4× M3×12** `stand_screw_*` (at `(±18, ±8)`), and all existing
  side-entry M3 locknut slots (`Y in [-20.6, -16.2]`, `6.85 mm` below `SHOULDER_Y = -4.15`).

## Why Split at `Y = -2.60 mm` (Mid-Bead Plane)?

1. A rigid closed-ring `cuff_tongue()` (inner bead `55.0 × 24.0 R7.0`) cannot pass
   over the `60.0 × 29.0` wrist from `-Y` or the `~90 mm` palm from `+Y`.
2. Splitting at `Y = -2.60 mm` (center of the OEM bead `Y in [-3.10, -2.10]`):
   * `true_cuff_wrist_proximal` (`Y in [-25.0, -2.60]` + centering spigot to `-0.60`)
     withdraws cleanly `-Y` out of `cuff_tongue()` (`0.000 mm³` clash).
   * Once `proximal` is removed, `cuff_tongue()` withdraws cleanly `-Y` off
     `true_cuff_wrist_distal` (`0.000 mm³` clash) without crossing the bead.
   * Re-clamping with the existing 2× M3×16 `wrist_screw_a/b` seats `proximal` and
     `distal` on the flush `Y = -2.60` **axial datum** and centers them on the
     `44 × 15 R4.5` **radial datum spigot** (`0.20 mm` explicit FDM radial slip fit,
     `0.30 mm` pocket-bottom clearance).
3. **Support-free PETG printing:** `proximal` stands on `Y = -25.0` and `distal` prints
   upside-down on `Y = +3.20`, so every outer groove step goes inward (`0` islands,
   `0.0 mm` overhang reach on `distal`, `2.85 mm` nut-slot bridge on `proximal`).

## Explicit FDM Clearances & Calibration Coupon

Instead of a tight `0.035 mm` nominal gap, all mating surfaces carry explicit FDM offsets:
* Neck radial clearance: `0.55 mm` to rim bore (`0.35 mm` to palmar screw pads)
* Bead radial clearance: `0.45 mm` per side; bead axial groove clearance: `0.30 mm` per side
* `-X` anti-rotation keyway clearance: `0.45 mm` per side
* `proximal ↔ distal` spigot radial slip fit: `0.20 mm` per side (`0.30 mm` axial bottom gap)

Print **`true_cuff_coupon_base.stl`** (`+0.15 / +0.20 / +0.25 mm` labeled sockets + M3 bore +
bead channel) and **`true_cuff_coupon_plug.stl`** first to verify slip fit on your PETG profile.

## Re-Run Commands (Single CPU, Bounded)

```sh
# From a hand20 checkout (or with PYTHONPATH pointing to read-only hand20 snapshot):
OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 nice -n 15 taskset -c 0 python -B qualification/true_cuff/verify.py --out out/verify.json
OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 nice -n 15 taskset -c 0 python -B qualification/true_cuff/export.py --out out/
```
