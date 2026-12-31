# HAND20 Slim (s0.2) — 1:1 Passive Fingertip Profile Sample Kit

Independent, small, passive 1:1 physical appearance check for judging the user-approved middle-finger tip shape in hand at actual size on an **Anycubic Kobra X** (`0.40 mm` nozzle, `0.12–0.16 mm` white PETG, **no supports**).

- **Passive appearance check only:** no motors, no fasteners, no internal tongue pockets, no fake functional CAD, and **no glove material claims**.
- **Distinct from baseline & powered parts:** standalone under `hands/hand20/qualification/profile_sample/`; zero edits to baseline shapes, powered tips, or assembly folders.
- **No duplicate numeric data in git:** reads the frozen `approved_curves.json` (`hand20.approved_tip_profile.v1`) via `--reference <path>` (or default `hands/hand20/verification/fingertips/data/approved_curves.json` / `HAND20_APPROVED_CURVES`).

---

## Parts & Print Orientation (Zero Supports)

All parts are exported in **print-ready orientation** (`z_bed = 0` on build plate). Combined plate `plate.stl` fits in **`~116 × 35 × 26.2 mm`** with **`8.0 mm`** XY part spacing (~11.3 cm³ PETG total).

| Part | Role | Print Orientation | BBox (mm) | Key Offsets / Features |
|---|---|---|---|---|
| `tip_positive` | 1:1 solid detailed middle fingertip to hold in hand | Standing upright on flat DIP face (`y = 0` on bed, `+Y` distal UP, dorsal facing `+Y_bed`) | `22.8 × 19.2 × 26.19` | True `L3 = 26.187 mm`, apex `z = +4.000 mm`, `R_lip = 1.484 mm`; printable nail sulcus groove (`R = 0.22 mm`, depth `0.20 mm`) ending `y = 25.50 mm` (`0.687 mm` reveal); `0.35 mm × 45°` DIP elephant-foot chamfer |
| `medial_silhouette_gauge` | Stand-up 1:1 medial (`Y-Z`) negative silhouette template | Flat on bed (`4.0 mm` thick; stands upright on desk on flat bottom edge) | `34.0 × 32.0 × 4.0` | `+0.20 mm` radial negative clearance outward from frozen `outer_closed_loop`; `1.5 mm` DIP lead-in; `0.30 mm` bottom elephant-foot relief; V-notches at `y = 9.80, 17.50, 25.50, 26.187` and `z = 0.00, +4.00` |
| `plan_silhouette_gauge` | Flat 1:1 dorsal plan (`X-Y`) negative silhouette gauge + shrinkage tab | Flat on bed (`3.2 mm` thick) | `43.0 × 35.0 × 3.2` | `+0.20 mm` radial negative clearance outward from `±half_width_mm(y)`; `1.5 mm` DIP lead-in; `0.30 mm` bottom relief; V-notches at `y = 9.80, 17.50, 25.50, 26.187`; integrated **`20.00 × 10.00 mm`** caliper shrinkage tab |
| `plate` | Combined 3-part print plate | Flat on bed (`z_bed = 0`, `8.0 mm` gaps) | `~116 × 35 × 26.2` | All three parts ready for offline slicing on PC |

### Recommended Slicer Settings (Offline Slicing Team — Kobra X)
- **Nozzle:** `0.40 mm` hardened steel (stock Kobra X)
- **Material:** White PETG (dry filament)
- **Layer height:** **`0.12 mm`** recommended (`0.12–0.16 mm` range; `0.12 mm` preserves the `R_lip = 1.484 mm` apex and `0.20 mm` nail sulcus cleanly)
- **First layer:** `0.20 mm` (no elephant-foot compensation needed beyond the built-in `0.35 mm` / `0.30 mm` chamfers, or light `0.05–0.10 mm` if bed runs hot)
- **Walls / Infill:** 4 perimeters (`~1.68 mm`), 20–25% gyroid infill, 5 top/bottom layers
- **Supports / Brim:** **None** (`0.0 mm²` overhang > 45° on all parts; flat DIP base is `22.8 × 19.2 mm` with strong bed adhesion)
- **Seam:** Back/palmar aligned seam on `tip_positive` so the dorsal nail sulcus and lateral silhouette stay clean

---

## Geometry Authority & What Is Interpolated

1. **Frozen authority (unchanged, read directly from `approved_curves.json`):**
   - Medial (`x = 0`) dorsal and palmar profiles (`y ∈ [0.000, 26.187]`, apex `(26.187, +4.000 mm)`, `R_lip = 1.484 mm`).
   - Dorsal plan half-width `half_width_mm(y)` (`11.40 mm` at DIP `y = 0` to `0.0` at `y = 26.187`).
   - Broad rounded squoval nail planform (`plan.nail_squoval_loop`, `y ∈ [9.80, 25.50]`, `0.687 mm` distal reveal).
   - Transverse cross-section stations at `y = 17.5 mm` and `y = 23.5 mm`.
2. **Explicitly interpolated surfaces:**
   - The **3D lateral skin surfaces** between the medial plane (`x = 0`) and lateral silhouette (`z = z_c(y)`) at all intermediate `y ∈ (0, 26.187)` are lofted from the frozen asymmetric superellipse family (`exp_dorsal = 2.18`, `exp_palmar = 2.05`), driven directly by the frozen `(z_d(y), z_p(y), hw(y))` curves and verified at `y = 17.5` and `y = 23.5 mm` (`≤ 0.15 mm`).
   - The **nail boundary** on `tip_positive` is cut as a fine rounded sulcus groove (`R = 0.22 mm`, `0.20 mm` deep, `~0.44 mm` surface width) projected along `+Z` onto the dorsal surface from the exact frozen `nail_squoval_loop`. Rather than adding a sharp `+0.14 mm` step that risks knife edges or indistinct layer steps in white PETG at `0.40 mm` nozzle, the sulcus groove marks the exact approved nail outline cleanly on the true outer contour.

---

## First-Layer, Shrinkage & Inspection Procedure

Record all measurements in [measurements.csv](measurements.csv) before judging appearance:

1. **Print scale sheet (`printable_1to1_sheet.pdf`):** Print at **100% / Actual Size** (disable Fit-to-Page). Measure the `100.0 mm` horizontal and `50.0 mm` vertical calibration bars with calipers; accept within `±0.3 mm`.
2. **Shrinkage & XY calibration (`plan_silhouette_gauge`):** Measure the integrated **`20.00 × 10.00 mm`** distal tab with calipers (above the first layer). Compute `shrinkage_% = (meas - nom) / nom × 100`. Typical PETG shrinkage is `-0.2%` to `-0.5%` (`-0.04` to `-0.10 mm` over `20 mm`).
3. **First-layer check:** Inspect the bottom `0.35 mm` chamfer on `tip_positive` and `0.30 mm` cutout relief on both gauges. If any brim or first-layer flare remains, lightly deburr before fitting into the gauges.
4. **Positive metrology (`tip_positive`):**
   - Overall length (flat DIP base to distal apex): **`26.187 mm`** nominal (`±0.20 mm` PETG print target).
   - Proximal DIP width (`y ≈ 1 mm`, above chamfer): **`~22.5 mm`**; dorsal-palmar depth: **`~19.0 mm`**.
   - Nail sulcus groove: visually continuous, ending cleanly at `y = 25.50 mm` with `~0.7 mm` distal skin reveal.
5. **Silhouette gauge checks:**
   - Stand `medial_silhouette_gauge` upright on a flat desk and slide `tip_positive` into the opening from the `y = 0` DIP edge. With `+0.20 mm` radial clearance, it should enter smoothly without forcing and show an even hair-thin daylight gap around the dorsal arch, `+4.0 mm` apex, and palmar peel-up.
   - Repeat with `plan_silhouette_gauge` to confirm the dorsal plan taper and rounded distal oval.

---

## Rebuild & Verification

From the `Robotics` repository root (passing `--reference` if `hands/hand20/verification/fingertips/approved_curves.json` is not yet present):

```sh
python hands/hand20/qualification/profile_sample/build.py \
  --reference /path/to/approved_curves.json \
  --out /path/to/output_dir

python hands/hand20/qualification/profile_sample/verify.py \
  --reference /path/to/approved_curves.json \
  --dir /path/to/output_dir

python hands/hand20/qualification/profile_sample/render_sheet.py \
  --reference /path/to/approved_curves.json \
  --dir /path/to/output_dir

python hands/hand20/qualification/profile_sample/manifest.py \
  --dir /path/to/output_dir

HAND20_APPROVED_CURVES=/path/to/approved_curves.json \
  pytest -q hands/hand20/qualification/profile_sample/test_profile_sample.py
```

Every verification run independently re-imports the exported `.step` files (`cq.importers.importStep`) and `.stl` meshes (`trimesh`), checks BRep validity, STL watertightness, CAD/mesh section alignment against `approved_curves.json`, gauge negative clearance, calibration tab dimensions, plate spacing, and overhangs.
