# `contour.tip_fit` (core71 — 399-Part Pre-Cover Assembly Bundler for `tip70`)

First-party portable bundler that swaps the four `contour.tip` (`tip70`) alternate distal cores into the 399-part Contour v4.2 assemblies without modifying v4.2 sources or duplicating `contour.tip` geometry. Zero host or local paths embedded.

## Outputs Produced
- `out/glb/contour_fitted_{neutral,rest,graceful,fist,pinch_index}.glb`: 5 aligned 399-node GLBs with positive outward winding on all 4 replaced tips and `0.0 mm` bit-for-bit parity on all 395 unchanged bodies.
- `out/step/contour_fitted_{neutral,graceful}_complete399.step`: 2 analytic 399-solid XCAF B-Rep STEPs (383 mechanical + 16 `ref_env_*` placeholders; no meshes to STEP), reimported and verified for `0.0000 mm³` world-pair B-Rep overlap against actual `metal_*_tip_screw`, `metal_*_distal_fork`, `c03_*_side_plate`, and `c03_*_tension_screw` solids.
- `out/BOM_fitted_399.csv` & `out/bom_fitted_399.json`: Consumes `bom68` corrected bucket counts and `HOLD` flags verbatim, updating only the 4 `distal_tip` rows with `tip70` verified metrics.
- `out/glb_parity.json`, `out/step_parity.json`, `out/parity_and_regression_report.json`, `out/SUPPLEMENTAL_CORES_NOTE.txt`.

## Portable CLI Usage
```bash
# 1. Assemble 5 fitted 399-part GLBs
PYTHONPATH="<core71-root>/hand20" python -m contour.tip_fit.assemble_glb \
  --dedup-dir "<dedup-out>" \
  --tip-out-dir "<tip70-out>" \
  --out-dir "<core71-root>/out"

# 2. Assemble 2 fitted 399-solid analytic B-Rep STEPs + world-pair B-Rep overlap QA
PYTHONPATH="<core71-root>/hand20" python -m contour.tip_fit.assemble_step \
  --complete-step-dir "<v42-complete-step-dir>" \
  --layout-dir "<layout-root>/hand20" \
  --tip-repo-dir "<tip70-root>/hand20" \
  --out-dir "<core71-root>/out"

# 3. Update BOM from bom68 + run 5-pose parity, GLB-vs-STEP parity, and misplaced-part negative control
PYTHONPATH="<core71-root>/hand20" python -m contour.tip_fit.update_bom_and_verify \
  --bom-dir "<bom68-dir>" \
  --tip-out-dir "<tip70-out>" \
  --tip-repo-dir "<tip70-root>/hand20" \
  --layout-dir "<layout-root>/hand20" \
  --out-dir "<core71-root>/out"
```
