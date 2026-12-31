# HAND20 Supplemental Tip Study (`tools/tip_study`)

Builds one derived inspection GLB + `hand20.tip_study.v1` metadata JSON combining:
- All unmodified bare Slim mechanism parts from a validated `--mechanism` export (open MCP/PIP, bare `palm_guard`, drives, screws, wires), and
- Only the 10 removable fingertip parts from a same-pose validated `--mechanical` (Plate) export (`plate_{index,middle,ring,little}_dip_{cup,nail}` and `plate_thumb_ip_{shell,nail}`), with palette-only overrides for dark graphite tips (`#262A2E`) and satin dark nails (`#3A4046`).

All other Plate parts (`plate_shield`, `plate_palm`, `plate_palm_grip`, phalanx shields, spread caps) and the 4 longer Plate `ISO 14581 M2x8` palm-guard screws (`palm_guard_{1..4}_screw`) are strictly excluded; the 4 bare `ISO 14581 M2x6` guard screws and all remaining 408 bare parts are retained unchanged from `--mechanism`. No geometry is modified, scaled, or rebuilt.

## Usage
```sh
python -m tools.tip_study \
  --mechanism path/to/mechanism \
  --mechanical path/to/mechanical \
  --out path/to/out \
  --name p58_bare_with_graphite_tips
```

## Retention & Feasibility Assumptions
- **Four fingers:** `0.15 mm` slip-fit elastomer cup over bare `*_dip_tip` hard core (`>= 0.42 mm` continuous dorsal seat floor); peels off without tools to access the two `M1.6` tip screws; clears open DIP rotor and wires. Satin PETG nail seats flush in the cup bed with removable `3M 9731` PSA.
- **Thumb:** Soft TPU 95A dorsal cap (`plate_thumb_ip_shell`, clearance body) over bare `thumb_ip_tip`, meeting bare `thumb_ip_pad` flush. Retained solely by removable `3M 9731` PSA (no mechanical undercut/clip; ASTM D3330 coupon peel/shear check required before production).
- **Not a released variant:** Supplemental exposed inspection study only (`study_exposed=true`, `no_clearance_claims=true`, `no_motion_claims=true`, actual protrusions unmodified); does not alter CAD, variants, viewer, or renderer.
