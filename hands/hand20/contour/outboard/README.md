# HAND20 Contour 399 — DIP Outboard Bearing Packaging, Stiffness & 12 N Relief Audit

Concrete 3D packaging, elastic load-sharing, and coaxial misalignment overconstraint audit for an outboard support bearing on the 4 palm-mounted J1506 DIP drums of the frozen 399-part Contour palm (`contour_fitted_neutral.glb` + `contour/cable/inputs/layout.json`), evaluated separately against the `12 N/strand` lower-preload alternative.

> **Experimental NO-GO Study & Claim Boundary:** Static elastic beam/bearing model bounds and 399-part geometric clearance audit only; no CAD parts, baseline preload, or stiffness changes are applied. J1506 internal bearing radial/axial/moment ratings and stiffnesses are **UNKNOWN** — all unmeasured bearing load figures (`25 N` / `50 N`, `77 N·mm`, etc.) are **illustrative model bounds only**. No hardware safety assurance, fatigue life, or bearing-life proof is claimed.

## 1. Engineering Decision (Rigorous Hold Over Tenuous Retrofit)

- **PRIMARY RECOMMENDATION — Adopt `12 N/strand` Lower-Preload Path Immediately (NO outboard bearing retrofit on baseline 399 palm):**
  - **`0.0 mm` packaging impact**, zero modification to palm/cables/20 axes/reach, zero `middle_dip` lead clash, and **zero coaxial overconstraint risk**.
  - Guarantees **`-52%` permanent 24/7 J1506 radial load** (`50.0 → 24.0 N`) and **`-52%` overturning moment** (`227.5 → 109.2 N·mm` at 3 mm internal pivot), completely independent of unknown J1506 internal stiffness, while simultaneously cutting curled `tip_pair_bare` capstan drag by `52%` (taut at `3 N` pinch, `μ = 0.15`).
- **OUTBOARD BEARING RETROFIT VERDICT — NO-GO for un-recessed external bearing on all 4 bays; CONDITIONAL HOLD for recessed `MR63ZZ`:**
  - Every bay is blocked well short of an un-recessed `2.5 mm` bearing + `1.5 mm` bridge (`0.80–3.00 mm` actual clearance).
  - On a **rigidly bolted drum** (`5× M1.6` screws on `R = 5.1 mm` BC), an aligned recessed `MR63ZZ` (`3×6×2.5 mm`, catalog `C_0r = 71 N`, `0.60 mm` radial wall to M1.6 screw heads) provides **only `7.5%–45%` radial relief (`21.3%` mid-stiffness)** — NOT 100% moment relief — and a **`20–50 µm` radial coaxial misalignment** spikes bearing load to **`74–168 N`**, exceeding `MR63ZZ` `C_0r` (`71 N`) and **amplifying J1506 load up to `2.4×` worse than a pure cantilever**!

## 2. Actual 399-Part Palm Clearances (No Adjacent Parts Omitted)

Measured by multi-ray 3D intersection (`r <= 3.0 mm` on drum axis) directly on `contour_fitted_neutral.glb` (all 399 solids incl. `palm_frame`, `palm_lid`, `pcb`, `plug_J1..J10`, `loom_0..4`, `lead_ring_dip`, `wire_harness_ring_dip`, `thumb_seat`, motors, and cables):

| DIP Bay | Open Drum Face `X` (mm) | Out Dir | Clear Space to 1st Part (mm) | First Blocking Part | Un-recessed Bearing (`4.2 mm`) | Recessed `MR63ZZ` (`3×6×2.5`) on Existing Wall |
|---|---:|---|---:|---|---|---|
| **`middle_dip`** | `+0.20` | `+X` | **`1.40`** | **`lead_ring_dip`** (`+1.50` `wire_harness_ring_dip`, `+3.10` `motor_ring_dip`) | **NO-GO** | **BLOCKED** (thin strap in `1.4 mm` gives only `2%` relief) |
| `index_dip` | `-22.00` | `-X` | **`1.04`** | `thumb_seat` (solid, angled) | **NO-GO** | Geometrically fits via pin in `thumb_seat` (high align risk) |
| `ring_dip` | `+25.50` | `+X` | **`3.00`** | `palm_frame` (`2.62 mm` solid wall) | **NO-GO** | Geometrically fits cleanly (align/overconstraint still applies) |
| `little_dip` | `+32.10` | `+X` | **`0.80`** | `palm_frame` (`1.40 mm` wall) | **NO-GO** | Tight pin boss (`1.40 mm` wall needs steel insert) |

* **Drum hub ligament check (`5× M1.6` SHCS on `R = 5.1 mm`, head `Ø3.0 mm`):**
  - `MR63ZZ` (`3×6×2.5`, `C_0r = 71 N`) and `MR63` open (`3×6×2.0`, `C_0r = 65 N`): **`0.60 mm`** radial wall to M1.6 screw head (`1.25 mm` to Ø1.7 bore) — **marginal minimum**.
  - `MR74ZZ` (`4×7×2.5`, `C_0r = 102 N`) and `683ZZ` (`3×7×3.0`, `C_0r = 137 N`): **`0.10 mm`** wall to M1.6 head — **FAILS** (would require smaller bolt circle or counterbore clash).
  - `MR52ZZ` (`2×5×2.5`, `C_0r = 42 N`): `1.10 mm` wall, but `C_0r = 42 N` is below `50 N` static load.

## 3. Elastic Load Sharing & Coaxial Misalignment Overconstraint (`25 N` vs `12 N`)

| Case (Static `25 N` or `12 N`/strand) | J1506 `R_mot` (N) | Outboard `R_out` (N) | J1506 Pivot Moment (N·mm) | Radial Relief | Pivot Moment Relief |
|---|---:|---:|---:|---:|---:|
| `25 N` cantilever baseline (`k_out = 0`) | **50.0** | 0.0 | **227.5** | `0.0%` | `0.0%` |
| **`12 N` cantilever (Path 1 lower preload)** | **24.0** | 0.0 | **109.2** | **`52.0%` (by load)** | **`52.0%` (by load)** |
| `25 N` + `middle_dip` thin strap (`k_out = 0.3 kN/mm`) | 49.0 | 1.0 | 222.7 | `2.0%` | `2.1%` |
| `25 N` + rigid wall (`k_out = 4`, stiff motor `50 kN/mm`) | 46.3 | 3.7 | 209.4 | `7.5%` | `8.0%` |
| `25 N` + rigid wall (`k_out = 4`, mid motor `15 kN/mm`) | 39.3 | 10.7 | 175.8 | `21.3%` | `22.7%` |
| `25 N` + rigid wall (`k_out = 4`, soft motor `5 kN/mm`) | 27.5 | 22.5 | 118.5 | `45.0%` | `47.9%` |
| `25 N` + rigid wall **with `-50 µm` misalignment** (`0 µm` clr) | **-118.0** | **+168.0** (`> C0r`) | **overconstrained** | **WORSE (`-136%`)** | **WORSE** |
| `25 N` + rigid wall **with `-50 µm` misalignment** (`20 µm` slip) | **-55.0** | **+105.0** (`> C0r`) | **overconstrained** | **WORSE (`-10%`)** | **WORSE** |

## 4. Most Practicable Local Change (If Bench Tests Ever Require Outboard Support)

1. **Hold point 1 (mandatory before any CAD change):** Obtain published Mosrac J1506 radial/axial/moment bearing ratings first; **do not** apply unrated `25–50 N` radial overloads to a sample motor without vendor limits or an approved sacrificial fixture test plan. All load figures above are illustrative model bounds only.
2. **If J1506 fails at `24 N` (`12 N` preload):** Do **NOT** bolt a rigid drum onto a single recessed pin. Instead:
   - **On `middle_dip`:** Re-clock `motor_ring_dip` rear lead (`lead_ring_dip` / `wire_harness_ring_dip`) radially toward `-Z`/`+Y` to clear the `X = +0.20..+3.10 mm` gap, freeing `2.3 mm` for a rigid bridge web.
   - **Decouple radial load cleanly:** Replace the rigid `5× M1.6` drum-to-rotor bolt pattern with a **stationary palm-anchored shaft + dual bearings** (or `MR63ZZ` + compliant pin-slot/Oldham torque dog to J1506 rotor) so coaxial misalignment cannot fight the J1506 internal bearing. Note: this requires ~`2–3 mm` extra axial drum stack (local palm-bay redesign, outside base 399 release).

## 5. Reproducibility & Inspectables

```sh
export OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
pytest contour/outboard/test_outboard.py -v
python -m contour.outboard.audit_palm --glb <NEUTRAL_399_GLB> --layout contour/cable/inputs/layout.json --out <OUT>
```
- Standalone tests run directly on in-repo `contour/cable/inputs/layout.json` and the compact SHA-256-bound clipped 399-part bay mesh fixture `contour/outboard/bay_neighborhood_399.json` (`54.5 KB`, verified `0.00 mm` raycast parity against the full 399-part GLB) with zero out-of-tree `../out` dependencies.
- Small inspectable 3D CAD: `out/middle_dip_outboard_concept.step` & `out/middle_dip_outboard_concept.glb` (shows `middle_dip` recessed `MR63ZZ` + `Ø3` pin directly against real `lead_ring_dip`, `wire_harness_ring_dip`, and `motor_ring_dip`).
- Sectional & stiffness plots: `out/outboard_sections.png`, `out/outboard_stiffness.png`, and `out/outboard_report.json`.
