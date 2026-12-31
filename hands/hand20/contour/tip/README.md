# `contour.tip` (tip70 — True 3D & Assembled-STEP B-Rep Verified Alternate Distal Core)

First-party portable B-Rep generator and verifier for the four Contour v4.2 alternate `metal_{index,middle,ring,little}_distal_tip` cores. Zero host or local paths embedded.

## Key Properties
- **External glove-bearing surface:** Identical to `tip68` (`middle` keeps frozen Panel A black outer curve 100% unchanged; `index`/`middle`/`ring` clear pure 3D Panel A by `>= +0.74 mm` with zero step at `Y_SPLIT = 16.20 mm`; `little` keeps `L3 = 21.45 mm` reach with `>= 0.889 mm` 3D socket corner wall and documented fair C2 local palmar/lateral outer glove relief).
- **Localized internal countersink repair (`tip70`):** Registers the `90°` countersink (`r_head = 1.60 mm`, `head_h = 0.75 mm`, `r_shank = 0.85 mm`) directly to the modeled `metal_*_tip_screw` cylindrical rim + `90°` cone start (`SCREW_X_HEAD[digit] - 0.10 mm`), yielding **`0.0000 mm³`** pairwise B-Rep Boolean overlap against the actual assembled 399-solid STEP `metal_*_tip_screw`, `metal_*_distal_fork`, `c03_*_side_plate`, and `c03_*_tension_screw` solids on all 4 digits.
- **Honest fastener & manufacturing notes:** Modeled `metal_*_tip_screw` fasteners are non-stock lengths (`4.345 / 5.785 / 5.790 / 6.143 mm`, `r_head = 1.500 mm`, `0.100 mm` rim + `0.700 mm` `90°` cone) marked `HOLD` in `bom68`. An intentional smooth rounded mouth relief at `Y_SPLIT = 16.20 mm` avoids a fragile 20-micron feather sliver while keeping the cylindrical shank bore `+0.70 mm` clear of `Y_SPLIT`. No ISO load guarantees are claimed prior to bench testing.

## Portable CLI Usage
```bash
# 1. Build closed B-Rep STEPs, local GLBs, and 5-pose positive-winding world GLBs
PYTHONPATH="<tip70-root>/hand20" python -m contour.tip.build_tips \
  --out-dir "<tip70-root>/out" \
  --layout-dir "<layout-root>/hand20"

# 2. Run TRUE 3D + assembled-STEP B-Rep pairwise Boolean QA (incl. 4 negative controls)
PYTHONPATH="<tip70-root>/hand20" python -m contour.tip.verify_tips \
  --out-dir "<tip70-root>/out" \
  --layout-dir "<layout-root>/hand20" \
  --dedup-dir "<dedup-out>" \
  --complete-step "<complete399-neutral-step>"
```
