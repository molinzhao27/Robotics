# HAND20 Slim (s0.2) Fingertip Numerical Fidelity Audit

Read-only technical metrology for HAND20 Slim fingertip sculpts, hard-tip caps, metal tongues/blades, M1.6/M2 fasteners, and connected outer glove/nail covers. No modeling changes.

## Design Authority & Frozen Target

The frozen numeric drawing source for Panel A/B/C of the approved middle-finger profile is preserved verbatim in `data/` (`middle.csv`, `hard.csv`, `approved_curves.json`) and verified on every run by SHA-256 digest (`approved.py`):

- **Coordinate frame (drive-local mm):** origin at DIP/IP pivot, `+X` lateral/output, `+Y` distal toward fingertip, `+Z` dorsal (UP), `-Z` palmar (DOWN).
- **Outer glove (middle, `middle.csv`):** `L3 = 26.187 mm`, apex `(26.187, +4.000 mm)`, osculating apex radius `R_lip = 1.484 mm`.
- **Dorsal nail (`middle.csv`):** `Y ∈ [9.80, 25.50] mm`, `+0.140 mm` proud above outer dorsal curve (`0.687 mm` distal reveal).
- **Formed hard core (`hard.csv`):** `Y ∈ [12.30, 24.187] mm`, apex `(24.187, +3.200 mm)`, `R_hard = 1.304 mm`.

## What Is Measured

1. **Actual 2D Planar Sections (no schematic approximations):**
   - `X = 0` medial section of exterior hard tip, separated from its internal pocket cavity loop.
   - `X = 0` machined metal tongue (`_link` / `thumb_ip_blade`) and cast thumb pad (`thumb_ip_pad`).
   - Actual M1.6 / M2 screw cross-sections sliced on each screw's own `X` plane (`X = ±3.0 mm` fingers, `X = -2.4, +3.2 mm` thumb), plotted separately from `X = 0`.
   - Connected outer glove exterior and nail medial trace (`X = 0`) plus orthographic dorsal plan envelopes (`±X(Y)`).
2. **True 3D Metrology (2D sections do NOT prove full 3D clearance):**
   - **True 3D PETG wall thickness:** Euclidean 3D distance from internal tongue-pocket and 46° roof cavity faces to exterior hard-tip faces (checked against `≥ 0.85 mm`, `2 × 0.42 mm` beads).
   - **True 3D cover clearance:** Signed 3D distance from hard-tip exterior to the connected outer glove mesh (flags poke-through `< 0 mm` and thin cover wall `< 1.20 mm`).
   - **Printability / undercut screening:** Overhang angle relative to `print_up_local = [0, 1, 0]`.

## Usage

Run from `hands/hand20` with single-threaded OCCT:

```sh
# Unit tests & negative controls (zero-error reference, blunt baseline, pose invariance, shifted solid, digest check)
python -m unittest -v verification.fingertips.test_fingertips

# Live Slim CAD + shell.py outer glove baseline audit
python -m verification.fingertips --shell-glove --out .work/fingertip-audit

# Audit a frozen export directory + candidate glove/nail .npz meshes
python -m verification.fingertips \
  --export-dir /path/to/export \
  --glove-npz /path/to/glove.npz \
  --nails-npz /path/to/nails.npz \
  --out /path/to/profile-audit --strict
```

Outputs `audit.json` (complete structured metrics, checks, caveats, digests) and `audit.html` (standalone 728pt report with equal-scale 1:1 mm local inline SVG charts).

## Option C Reference (`option_c.py`, Distinct From Historical Panel A)

The user-selected longer **Option C** fingertip study (`index/middle/ring/little` `L3 = 28.110 / 29.687 / 27.607 / 25.455 mm`) is stored separately in `data/option_c_reference.json` and `data/option_c_middle.csv` and loaded via `verification.fingertips.option_c`. Historical Panel A (`approved.py`, `data/middle.csv`, `data/hard.csv`, `L3 = 26.187 mm`) remains completely frozen and untouched.

- **Coordinate frame:** Drive-local mm, `Y = 0` at true DIP axis, `+Y` distal to exact apex `L3`, `+Z` dorsal.
- **Explicit region semantics (no invented segments):** Stations in `Y ∈ [0, ~6.71]` are tagged `exposed_dip_drum_opening` with `null` / `NaN` contours; flank wrap (`~6.71..9.22 mm`), `proximal_dorsal_collar` (`~9.22..12.31 mm` on middle), `nail_bed`, and `distal_free_edge_apex` are separated cleanly.
- **Viewer / audit consumption:**
  ```python
  from verification.fingertips import approved, option_c
  hist = approved.load_approved()                   # historical Panel A (L3 = 26.187 mm)
  ref_c = option_c.load_option_c_reference("middle") # Option C (L3 = 29.687 mm)
  zd, zp = ref_c.eval_sagittal(y_mm)                # NaN in exposed DIP opening
  nz, nw = ref_c.eval_nail(y_mm)                    # NaN outside [nail_root_y, nail_tip_y]
  ```
- **Unit tests:** `python -m pytest -q verification/fingertips/test_option_c_reference.py`
