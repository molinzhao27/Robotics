# HAND20 Slim — LEGACY Offset Wrist Shoe & 22-Piece Integration (`passive_dressing` / `passive78`)

> **LEGACY / SUPERSEDED FOR NEW BUILDS:** The `-30.70 mm` offset `passive_cuff_shoe` in this folder was an earlier bolt-on add-on for the legacy one-piece `trial11` wrist. **For the active v15 23-piece unpowered hand**, use the true-station two-piece split wrist in [qualification/true_cuff](../true_cuff/README.md) (`0.00 mm` axial offset at `Y ∈ [-3.8, +3.2 mm]`) together with the 5 swept tips in [qualification/passive_tips](../passive_tips/README.md).
>
> **Legacy hardware.** The `M3×16`, `M3×12` and `M3×25` sizes below belong to this superseded cuff shoe and are kept only to reproduce the older audit. For a new build use [the current passive hand hardware](../../hardware/passive_fasteners.md).
>
> **Status: CAD & Hardware Verified — Not Physically Printed Yet.** Cuts, bonds, and passive glove fit remain **unproved**. No glove drape assumptions; no physical prototype, load, grip, or powered-hand claims.

> **Dressing & stiffness hazard (all wrist versions):** A stiff `55.0 × 24.0 mm` cuff ring **will NOT pass over the `93.7 mm` palm** — never force a bonded closed cuff ring over the assembled hand. The cuff key slot is **thumb-side (`-X`) ONLY**, and the 5 swept tips have **no engraved marks** (use the full-size 1:1 outlines on Sheet 1 of the passive guide).

---

## 1. What Is Included (Staged to `--out`, No Giant Assets in Git)

- **Assembled STEP (75 solids each: 22 hand parts w/ 5 swept tips + `passive_cuff_shoe` + 26 M3 screws & 26 M3 locknuts):**
  - `assembled_neutral.step`
  - `assembled_hero.step`
  - `assembled_near_fist.step` (staged manual near-fist step 3, thumb outside fingers)
- **Named, multicolor PBR GLB with real hinge hardware (75 named nodes each, `1.7 MB`):**
  - `assembled_neutral.glb`, `assembled_hero.glb`, `assembled_near_fist.glb`
- **Removable wrist cuff shoe CAD & Kobra X bed layout (not yet sliced; separate Linux owner):**
  - `stl/passive_cuff_shoe.stl`, `step/passive_cuff_shoe.step`, `plate_passive_cuff.3mf`, `manifest_cuff.json`
- **Visual proofs & assembly figure:**
  - `exploded_assembly.png`, `integrated_poses.png`, `cuff_detail.png`

---

## 2. Removable Wrist Cuff Attachment (`passive_cuff_shoe`) — Zero Glue, Zero Heat, Zero Rework

**Question:** Can the existing `trial11` passive wrist holes take a removable cuff shoe/clip to match the `trial74/76` knit `Seam` cuff without glue, heat, or rework on released parts?

**Answer: Yes — via the existing 4-hole `(±18, ±8)` arm pattern on `wrist` (`Y = -25.0 mm`), with one explicit axial-station caveat.**

- **How it mounts:** `passive_cuff_shoe` (`60 × 29 × 13.0 mm`, `Y ∈ [-38.0, -25.0 mm]`, est. **`13.1 g` PETG**) bolts directly to the released `trial11` passive `wrist` bottom face using the existing 4× `(±18, ±8)` M3 bores and side-entry M3 locknut slots:
  - **Standalone (no stand):** **4× M3×16** socket screws seated in the `Ø6.2` counterbores at `Y = -31.4` (`10.8 mm` grip, **`+1.20 mm`** thread past locknut, `4.40 mm` bore-end margin, `0.000 mm³` clash — reuses the same M3×16 screw size already in `slim/mockup/bom.csv`).
  - **Stacked with optional `stand`:** **4× M3×25** socket screws through `stand` (`Y = -43.0..-37.0`) and `passive_cuff_shoe` into `wrist` (`19.0 mm` grip, **`+1.00 mm`** thread past locknut, `4.60 mm` bore-end margin, `0.000 mm³` clash).
  - **Hex-key access preserved:** 2× `Ø6.2 mm` pass-through bores at `(±14, 0)` keep `wrist_screw_a/b` reachable with a 2.5 mm hex key without removing the cuff shoe (`0.000 mm³` clash).
- **How it retains the knit `Seam` cuff:** reproduces the exact Slim `cuff_tongue()` mating neck (`56.5 × 25.5 R7.75`), 45° self-supporting bead groove (`54.3 × 23.3 R6.65`), lower capture lip (`60 × 29 R9.5`), and `-X` anti-rotation keyway.
  - Real `slim/palm.py::cuff_tongue()` dry-fits onto `passive_cuff_shoe` shifted by `Y = -30.70 mm` (`Y ∈ [-34.5, -25.2 mm]`) with **`0.000 mm³` clash** against both `passive_cuff_shoe` and `wrist` (`0.035 mm` min gap).
  - For unbonded knit dressing trials, the knit hem stretches over the `60 × 29` wrist and retains cleanly in the bead groove with a removable elastic band or silicone O-ring (no glue or heat on PETG).
- **Explicit geometric caveat (flagged honestly):** Because the released `trial11` passive `wrist` is solid `60 × 29 mm` over `Y ∈ [-25.0, +3.2 mm]` with no groove, `passive_cuff_shoe` places the cuff bead groove **`30.70 mm` proximal** to the powered Slim palm's `Y = -3.8..+3.2 mm` cuff station. A `Seam` glove already permanently bonded to a rigid `cuff_tongue()` at `Y = -3.8` cannot slide past `Y = -25.0` onto the solid `trial11` wrist; this add-on is for glue-free dressing trials / hem retention without reprinting `wrist`.
- **Printability (0.20 mm layers, flat on `Y = -38.0`):** `0` air-start islands, `1.40 mm` max sacrificial counterbore bridge reach, `1481.2 mm²` flat bed contact, `0` thin layers — support-free, no brim needed.

---

## 3. Legacy Assembly Order & Hardware BOM (older audit only)

1. **Bench-build the 4 fingers with the 4 swept finger tips (`passive_{index,middle,ring,little}_tip`):** join `1–2`, `2–3`, and `3–tip` using **12× M3×16** socket screws + **12× M3 nylon locknuts**. Do the knuckle (`1–2`) screw on the bench before mounting to the palm. Tighten until each link holds its own weight and turns smoothly by hand — stop there.
2. **Bench-build the thumb with `passive_thumb_tip`:** join `T1–T2`, `T2–T3`, and `T3–tip` using **3× M3×16** + **3× M3 locknuts** (marked end of `T2` takes `T1`).
3. **Bolt `wrist` to `palm`:** **2× M3×16** + **2× M3 locknuts** dropped into the square palm-side slots.
4. **Slide the 5 digits onto the palm shelves:** push an M3 locknut into each knuckle pocket, slide each digit up so the curved peg enters the groove, and fasten from the back with **5× M3×12** screws (any order works).
5. **Bolt `passive_cuff_shoe` to `wrist` bottom (`Y = -25.0`):** drop **4× M3 locknuts** into the wrist side slots (flat hex faces parallel to the slot walls) and fasten with **4× M3×16** (standalone) or **4× M3×25** (stacked with optional `stand`).

**Hardware totals (with standalone cuff shoe):** `21× M3×16`, `5× M3×12`, `26× M3 nylon locknuts` (all 26 screws verified `0.000 mm³` clash, positive thread projection past locknut).

---

## 4. Genuine Fit Differences vs Powered 412 Slim CAD

| Area | Integrated Passive Dressing Mockup | Powered 412 Slim CAD | Practical Effect |
|---|---|---|---|
| Knuckle & phalanx cross-section | `22.4 × 17.8 mm` rigid PETG (knuckle breadth `93.7 mm`) | `19.1–20.8 × 15.4–17.8 mm` bare (`92.1 mm` bare; `~22.45 mm` with wire reserve) | Slightly full hard stand-in; never flatteringly undersized |
| Fingertips & nails | Rigid one-piece PETG swept Panel A contour (`0.026 mm` palmar RMS) + `+0.14 mm` integral `nail67` relief; exact `L3` reach | Machined 7075-T6 `tip44`/`little42` cores + cast elastomer cups/pad + separate glued PETG nails | Matches approved exterior silhouette & reach, but zero elastomer squash (`pinch_index/middle/ring` kiss `1.1–7.3 mm³` at 100 %) |
| Wrist cuff station | Removable `passive_cuff_shoe` at `Y ∈ [-38.0, -25.0 mm]` (`-30.7 mm` shift) | Integral palm cuff groove at `Y ∈ [-3.8, +3.2 mm]` | Zero rework on released `trial11` wrist, but bonded `cuff_tongue()` sits `30.7 mm` lower than powered palm |
| Motion & clearance | `0` hits in `neutral`, `hero`, and all 3 `near_fist` waypoints (`≥ 20 mm` cuff-to-digit clearance) | 20 motorized axes + looms + coupled `feasible_pose` limiter | Manual shape/reach/dressing proxy only — not powered inference |

---

## 5. Re-Run Procedure (Single CPU, Bounded)

From `hands/hand20/`, with single-threaded OCCT env vars (`OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 VTK_SMP_MAX_THREADS=1 TBB_NUM_THREADS=1`):

```sh
python -B qualification/passive_dressing/verify.py --out qualification/passive_dressing/data/results.json
python -B qualification/passive_dressing/build.py --out /path/to/out
python -B qualification/passive_dressing/render_proof.py --out /path/to/out
python -B -m pytest -v qualification/passive_dressing/test_passive_dressing.py
```
