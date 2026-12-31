# HAND20 Slim (Historical Pre-C `p58` `26.187 mm`) — Seated Sleeve Split-Mold Specimen Kit

> **Historical Pre-C Archive (`cast173`):** This directory is the pre-C (`p58` `26.187 mm`, `34 mm` block) solid-core geometry specimen kit and fails closed on live Option-C lengths. For the live Option-C production cups (`28.110 / 29.687 / 27.607 / 25.455 mm`), use [`qualification/production_tip/`](../production_tip/README.md).

**Status:** Historical pre-C unvalidated passive process demo only. No curing recipes, bonding, mechanical retention, or hardware approval claims.

## Scope & Common Architecture
Parameterized across all four p58 crescent-mouth finger cups (**`index`, `middle`, `ring`, `little`**; thumb `plate_thumb_ip_shell` is a soft TPU95A dorsal cap and is intentionally excluded):

- **Live CAD derivation:** Every cup cavity, nail seat (`NAIL_GAP`, `TAPE`, `CWRAP_SHOULDER_INSET_MM`, `z_skirt`), nail solid, and hard core (`tip44` / `little42`) is derived live from `slim/mechanical_digits.py` and `slim/tipshape.py`. Re-running the generator after wider-nail edits immediately updates all STEP/STL exports, audits, and manifests.
- **Shared compact block & hardware:** All four finger molds reuse the exact same `34 × 37 × 16 mm` outer mold half block, `4× M3` clamp hole pattern, `4×` chamfered registration cones (`+0.20 mm` radial / `+0.35 mm` depth, `worst_wall >= 1.40 mm`), and keyed 6-DOF mandrel base/shank (`y in [0.0, 8.70]`). One set of 4× M3×35 bolts/nuts clamps any finger mold.
- **Per-digit live scaling:** Mandrel crescent neck (`y in [8.70, 12.35]`) scales from `_tip_sizes(length)` (`tip44` on index/middle/ring, `little42` on little); pour gate, apex riser, and dorsal cuticle bleeder stay on the `x = 0` parting plane and adapt to each digit's live length and `z_scale`.

## One-Command Repeatable Generator (All 4 Fingers)
```bash
PYTHONPATH="<fcl_overlay>:." nice -n 15 python -B one_thread.py \
  hands/hand20/qualification/seated_tip/run_collection.py \
  --out <staging_dir> \
  --digits index,middle,ring,little \
  --stage-status preflight_current_widths_before_wider_nails
```
Outputs per digit (`<staging_dir>/<digit>/`):
- Neutral `.step` and print-oriented `.stl` for `<mandrel>`, `seated_mold_half_pos`, `seated_mold_half_neg`, `nail_<digit>_on_edge`, `plate`, and `seated_sleeve_nominal_ref`
- `build_summary.json`, `verification_report.json`, `manifest.json` (with SHA-256 bindings), and solid-filled release/plate cards
- Top-level `manifest.json`, `preflight_summary.json`, and `p58_4finger_preflight_card.png`

## Legacy Middle-Only CLI (Preserved)
```bash
python hands/hand20/qualification/seated_tip/build.py --out <out> --cast-out <lean_out>
python hands/hand20/qualification/seated_tip/verify.py --dir <out>
python hands/hand20/qualification/seated_tip/render_proof.py --dir <out> --cast-out <lean_out>
python hands/hand20/qualification/seated_tip/manifest.py --dir <out> --cast-out <lean_out>
```

## Hard Verification Gates (Per Digit)
- Void-to-void PETG wall `>= 1.25 mm` (`1.40 mm` worst pair)
- Independent STEP BRep valid + watertight STL + `vol_diff < 0.8%` + `zmin = 0`
- Cast sleeve `genus = 0`, watertight, **under-nail floor `>= 0.50 mm`**, nail-to-metal `>= 0.85 mm`
- Per-digit `±X` side-pull peel depth & area assessment + early `wall_risk_flags` (`< 0.60 mm` floor, `< 0.85 mm` cuticle bridge, `> 0.70 mm` lateral peel)
- FCL zero-interference assembled registration (`>= 0.08 mm` mandrel clearance, `0.02 mm` cone check)
- Support-free Kobra X `0.4 mm` PETG orientation (`0.12–0.16 mm` layers, `8.0 mm` plate gaps, `3 mm` brim on nail only)
