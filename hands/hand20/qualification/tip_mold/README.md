# HAND20 Slim (s0.2) — Removable Fingertip Sleeve Split-Mold Kit (`tip_mold`)

> **Status: Unvalidated Passive Process Demo.** This is a CAD/manufacturing bench tool for trial-forming a thin, removable 1:1 flexible fingertip sleeve/cap over an unpowered solid version of the actual printed middle `tip44` core. It makes **no** cure-recipe, material-compatibility, mechanical-retention, skin-durability, or safety claims; always follow the technical datasheet (TDS) and safety data sheet (SDS) of whichever casting elastomer and mold release agent you choose.

---

## Geometry Reuse & Zero-Sculpting Guarantee

- **Outer sleeve cavity (`y ∈ [12.30, 26.187] mm`):** Built directly from the built-in SHA-256-verified `hands/hand20/verification/fingertips/data/approved_curves.json` (`L3 = 26.187 mm`, apex `z = +4.000 mm`, `R_lip = 1.484 mm`, asymmetric superellipse `exp_dorsal = 2.18`, `exp_palmar = 2.05`). Zero edits to Panel A.
- **Inner mandrel (`y ∈ [12.30, 24.187] mm`):** Built directly from `slim.tipshape.finger_tip_form(26.187)` — the exact outer surface of the actual printed middle `tip44` hard core, **without** the internal tongue pocket or `Ø3.00 mm` dorsal M1.6 screw counterbores so liquid elastomer cannot enter or mechanically lock into screw holes.
- **Non-destructive release:** The `±X` split at `x = 0` has zero undercuts on the convex outer superellipse and exposes exact Panel A on the flat parting face; `finger_tip_form(26.187)` tapers monotonically along `+Y` so the cured flexible sleeve slips off without undercut locking.

---

## True 3D Formation-Gap Audit & Elastomer Volume Estimate

Evaluated via true 3D signed distance from `tip44_mandrel` (`y > 12.6 mm`) to the frozen approved outer sleeve cavity:

| Region | Min 3D Gap (mm) | p05 (mm) | Median (mm) | Max (mm) | Worst Point `(x, y, z)` mm |
|---|---:|---:|---:|---:|---|
| **Palmar corners (`|x|>3, z<-1`)** | **0.811** | 0.841 | 0.929 | 1.931 | `(-5.27, 17.26, -3.91)` |
| Lateral (`|z|≤2, y≤22.5`) | 0.850 | 0.857 | 1.018 | 1.975 | `(-4.85, 20.11, -1.84)` |
| Dorsal (`z>2`) | 0.852 | 0.946 | 1.369 | 2.267 | `(6.92, 13.15, +2.09)` |
| Palmar center (`|x|≤3, z<-1`) | 0.852 | 0.852 | 1.012 | 1.700 | `(-2.98, 13.15, -5.94)` |
| Distal apex (`y>22.5`) | 1.161 | 1.208 | 1.371 | 2.267 | `(3.15, 22.75, +0.84)` |
| **Overall sleeve** | **0.811** | **0.856** | **1.312** | **2.267** | `(-5.27, 17.26, -3.91)` |

- **Estimated elastomer fill volume (CAD exact):**
  - Net sleeve cavity (`outer_cavity - tip44_core`): **`0.80 mL` (`803.8 mm³`)**
  - Pour channel + gate + apex/dorsal vents: **`~0.22 mL`**
  - **Total mold fill:** **`~1.02 mL`** (mix `3–5 mL` per bench trial to cover mixing-cup retention and syringe dead volume per your elastomer TDS).

---

## Parts, Registration Relief & Void-Wall Audit (`cast57` Revision)

All parts are exported bed-clear (`z_bed = 0`) with **zero supports** (`0.0 mm²` overhang > 45°) and **`≥ 1.40 mm` solid PETG wall** between every pair of negative voids (cone sockets, M3 clamp holes, mandrel pockets, sleeve cavity, pour channel, vents, and exterior faces — resolving the proximal cone-socket/clamp-hole breakout found on legacy `cast49`):

| Part | Print Orientation | BBox (mm) | Key Features |
|---|---|---|---|
| `tip44_mandrel` | Upright on flat `y = 0` base (`z_bed = 0`), apex UP | `22.0 × 18.0 × 24.19` | Exact unpowered `tip44` outer form (`y = 12.30–24.187`), keyed `+Z` dorsal `2.0 mm` chamfered shank (`y = 4–12.3`), `0.35 mm` base chamfer |
| `mold_half_pos` | Flat on outer back (`x = +16`), cavity & `x = 0` parting face UP | `37.0 × 34.0 × 18.00` | 4 tapered registration cones (`Ø4.8 → 2.4 mm`, `h = 2.0 mm`), `Ø3.0 mm` bottom-up pour channel + `Ø6.0 mm` top syringe/pour cup, `Ø1.7 mm` apex riser vent, `1.3 mm` planar dorsal bleeder, 4 × `Ø3.4 mm` M3 clamp holes |
| `mold_half_neg` | Flat on outer back (`x = -16`), cavity & `x = 0` parting face UP | `37.0 × 34.0 × 16.00` | 4 matching conical sockets (**`+0.20 mm` radial, `+0.40 mm` depth, `0.35 mm × 45°` mouth lead-in chamfer**) and mirrored channels |
| `plate` | Combined 3-part trial plate (`8.0 mm` XY gaps, ~37.8 cm³ PETG) | `112.0 × 34.0 × 24.19` | Ready for isolated PC slicing (`0.40 mm` nozzle, `0.12–0.16 mm` PETG, 4 walls, 25% gyroid, no supports/brim) |

### 0.40 mm Nozzle Seating Relief Review
- **Parting-face cone seating:** FCL checks the closed halves at a `0.02 mm` numerical plane separation solely because the flat `x = 0` faces are coplanar; on a real `0.40 mm` PETG printer, top-layer corner swell at the base of the 4 conical bosses can bind a tight `0.15 mm` socket. `cast57` relieves the sockets to **`+0.20 mm` radial clearance**, **`+0.40 mm` depth clearance**, and a **`0.35 mm × 45°` mouth lead-in chamfer** so the halves seat flush on `x = 0`.
- **Mandrel registration fit:** Axial shoulder relief is increased to **`+0.15 mm`** (`y = 4.00` step), while radial shank clearance is intentionally held at **`+0.15 mm`** (snug slip fit; light sanding if tight) so lateral mandrel play does not erode the `0.811 mm` palmar-corner wall.

---

## Dry Checks, Process Outline & Fit/Retention Limits

1. **Dry vent, seal & registration checks (mandatory before any elastomer):**
   - Lightly deburr first-layer edges and lap the flat `x = 0` parting faces on fine sandpaper on a flat block.
   - Insert `tip44_mandrel` into `mold_half_neg` (dorsal `2.0 mm` chamfers toward `+Z` / apex vent side), close `mold_half_pos` onto the 4 cones, and clamp with 4 × M3 bolts (or heavy rubber bands / C-clamp).
   - **Dry seal check:** Hold the clamped seam up to a bright light — no daylight should pass along the `x = 0` parting seam around the cavity, and the mandrel base must sit flush with zero rocking.
   - **Dry vent check:** Gently blow air (or pass a soft `Ø0.8–1.0 mm` nylon filament/wire) through the `Ø6.0 mm` pour cup and confirm unobstructed airflow out of BOTH the `Ø1.7 mm` distal apex riser and the `1.3 mm` dorsal bleeder vent.
2. **Trial casting (follow your chosen elastomer TDS/SDS):**
   - Stand clamped mold upright on the flat `y = 0` base. Apply an elastomer-compatible mold release if specified by your TDS, and test a drop on scrap PETG first for cure inhibition or sticking.
   - Fill slowly via the `Ø6.0 mm` top pour cup (gravity or Luer-slip syringe) until elastomer reaches both the apex riser and dorsal bleeder vents (`~1.02 mL` total fill). Trim the three small sprue/vent tails after demolding.
3. **Fit, retention & castability limits (passive process demo — no mechanical retention claim):**
   - The unpowered mandrel omits the real `tip44`'s `0.35 mm` proximal perimeter groove and screw pockets so the sleeve demolds without tearing; consequently, a sleeve cast in this tool is a **friction slip-on appearance/form trial** with no mechanical retention claim under finger loads.
   - The **`0.811 mm` palmar-corner minimum** is the governing castability limit: PETG XY shrinkage or mandrel play `> 0.15 mm` can thin a palmar corner below `0.65 mm`, risking voids or demold tearing.

---

## Rebuild & Verification

From the `Robotics` repository root:

```sh
python hands/hand20/qualification/tip_mold/build.py --out /path/to/out
python hands/hand20/qualification/tip_mold/verify.py --dir /path/to/out
python hands/hand20/qualification/tip_mold/render_review.py --dir /path/to/out
python hands/hand20/qualification/tip_mold/manifest.py --dir /path/to/out
pytest -q hands/hand20/qualification/tip_mold/test_tip_mold.py
```
