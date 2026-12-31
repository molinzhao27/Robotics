# HAND20 Slim Wrist Routing & Internal Duct-Exit Flare (`wrist223` / `wrist225-robust`)

**Status:** Pre-integration nominal CAD/solver geometry only (**BUILD HOLD** — no physical bench build, lacing trial, manufacturing release, or certification claims).

## 1. Internal Duct-Exit Flare (`slim/palm.py:_wrist_cuts()`)
- From `Y = -26.0` through `Y = -5.0 mm`, the wrist duct remains unchanged at `17.6 mm` width (preserving `2.000 mm` left / `1.296 mm` right wall stock to `_hollow`, `17.6 × 12.0 mm` arm mouth, external wrist outline, cuff tongue/groove, PCB, guard, and all M2/M3 inserts).
- Between `Y = -5.0` and `Y = +1.0 mm`, the duct flares internally to `23.6 mm` (`X ∈ [-8.8, +14.8]`), removing `105.34 mm³` (`~0.13 g` PETG) with zero added saddle comb or guide part.

## 2. Unconstrained Wrist Dressing (`slim/wiring/wrist_feed.py`)
- **Arm-side organizer (`ARM_CLAMP`, `Y = -25.0 mm`, outside the `17.6 mm` duct):**
  - Alternating 2-deck vertical grouping: `J1, J3, J5` lower deck `Z = -0.40 mm`; `J2, J4` upper deck `Z = +3.60 mm`; intra-row vertical pitch `0.78 mm` (`0.15 mm` air gap for `0.63 mm` OD).
  - Quarter-turn clocking: `J1..J3` `+90°` (Pin 1 bottom → Pin 4 top), `J4..J5` `-90°` (Pin 1 top → Pin 4 bottom) → zero net twist into upright (`+Z`, Pin 1 `-X`) `J1..J5` headers.
- **Lacing strap (`A-A-52081-C-3` Size 3, unconfirmed supply; bench fit on HOLD):**
  - `SLOT_Z = -2.00 mm`, `LEGS = (-10.25, 16.85) mm`, `TAPE_Z_CAD = 5.50 mm` (`LEGS_SOLVE = (-9.90, 16.45)`, `GAP = 0.65`).
  - As-modeled strap & solver datum is **wrist-flush against the existing `Y = 1.00 mm` tie-slot wall** (`TAPE_Y_SOLVE = (1.00, 3.39)` max Size 3 envelope; nominal Size 3 `(1.00, 3.16)`): zero-clash contact at the `Y = 1.00 mm` front wall, `0.40 mm` slot-floor clearance, `> 0.30 mm` side-leg clearance, `0.000000 mm³` wire-to-band clash across all 5 rows at both nom and max Size 3 width.

## 3. Assembly Cut-Length Datum & Wrist-Flush Lacing Control (Supersedes J1 One-Sided Cut)
- **Cut-length tolerance (all 5 rows `J1..J5`):** Standard symmetric **`±0.20 mm`** around nominal `wrist223` cut lengths (no asymmetric `J1` offset required; not proven physical).
- **Mandatory lacing placement (`Y = 1.00 mm` wrist-side tie-slot ledge):** Seat the single-pass Size 3 strap **flush against the `Y = 1.00 mm` wrist-side wall** of the existing `3.00 mm` tie slot (`Y = [1.00, 3.16]` nom / `[1.00, 3.39]` max) before tying the flat knot (`KNOT` envelope on the little-finger side). Across symmetric and opposing `±0.20 mm` cuts (including `-0.20 mm` short `J1`), all 15 bend readings hold **`4.75×–6.24×`** (`≥ 3.305 mm`), exact BRep inter-row gaps hold **`0.344–0.672 mm`**, and wire-to-band clash is **`0.0000 mm³`**.
- **Distal strap slip limit & pre-close bench check (`J1..J5` wrist only):** Under max-width (`2.39 mm`) strap + `-0.20 mm` all-short cuts, `+0.10 mm` slip still passes (`3.047 mm` / `4.34× OD`, `0.619 mm` BRep adj), whereas `+0.20 mm` slip fails (`2.832 mm` vs `2.835 mm`, `3.995× OD`) and `+0.25 mm` also fails (`2.708 mm`). Prescribe **`0.00 ≤ slip < 0.10 mm`**: reject if a **`0.10 mm` feeler gauge** fits between the strap's wrist-side edge and the `Y = 1.00 mm` wall at either exposed flank (`X ∈ [-10.25, -8.80]`, `[+14.80, +16.85]` dorsally with `palm_guard` off, or palmward along the open `Y = 1.00..4.00 mm` slot) just before closing `palm_guard`. No universal tolerance claims.
