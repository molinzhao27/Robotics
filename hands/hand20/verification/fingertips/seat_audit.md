# Plate Fingertip Nail-Pocket Seat Audit (`seat_audit.py`)

Reproducible positive/negative QA check for the Plate fingertip elastomer cups (`plate_{index,middle,ring,little}_dip_cup`) and thumb dorsal shell (`plate_thumb_ip_shell`) against their respective PETG nails and `tip44` hard cores.

## Purpose & Method

1. **Continuous seat vs. true through-window classification:**
   - Projects a `0.15 mm` XY grid across the actual exported PETG nail footprint in the digit drive frame (`+Y` distal, `+Z` dorsal).
   - Evaluates the cup/shell mesh **alone (WITHOUT the PETG nail)** using bidirectional ray casting (`±Z`) to detect whether the elastomer cup has solid material (`CONTINUOUS_SEAT`) or zero material (`THROUGH_WINDOW`) beneath each nail footprint point.
   - Separates the nail footprint into **central pocket floor** (`> 1.0 mm` inside perimeter) vs. **lateral/proximal retention rim** (`≤ 1.0 mm` from perimeter), and distinguishes intentionally open proximal sleeve mouths / thumb palmar split (`Z < 3.25 mm`) from unintended dorsal-pocket breakthroughs.
2. **Load-bearing floor thickness (excluding PETG nail):**
   - Measures true 3D Euclidean nearest-surface distance from the nail-bed floor (`Z_nail_bottom`) to the inner cavity (`tip44` core + `0.15 mm` slip clearance) at every nail footprint sample, reporting `min / p05 / p10 / median / max` across all samples, solid-only samples, center, and lateral rim.
   - Evaluates tolerance & process sensitivity: nominal flush (`0.15 mm` slip), `-0.10 mm` worst-case inward shift, `+0.10 mm` outward shift, and cast-in-place (`0.00 mm` slip) control.
3. **Reconciliation against `total_room`:**
   - Measures `outer_to_core_over_nail` (`outer nail surface → tip44 core`) alongside `petg_nail_thickness` to explicitly separate total radial budget from remaining elastomer seat thickness.

## Usage

```bash
# Run positive/negative synthetic control tests
pytest -v hands/hand20/verification/fingertips/test_seat_audit.py

# Run audit on an exported mechanical CAD directory
python -m verification.fingertips.seat_audit \
  --export-dir <path/to/export/mechanical> \
  --out <path/to/output_dir>
```

## Baseline Findings (`04d807c7` / `tip44` + `nail55`)

- **Was the oval pocket-floor hole intentional? No.** All 4 finger cups (`index`, `middle`, `ring`, `little`) have **two symmetric unintended dorsal-lateral through-windows** (`11.5–13.0%` of nail footprint, `8.91–17.21 mm²`, `Y ≈ 12.9–19.6 mm`, `|X| ≈ 3.8–6.4 mm`, `Z ≈ 4.05–5.69 mm`) where the `tip44` core's proximal superellipse dorsal shoulder (`+5.60 mm` + `0.15 mm` slip = `+5.75 mm`) breaks through the recessed `1.25–1.35 mm` nail pocket floor.
- **Thumb (`plate_thumb_ip_shell`):** `3.98 mm²` (`2.48%`) localized through-window at two proximal-lateral core-void corners (`Y ≈ 21.1–23.5 mm`) and a distal-tip sliver (`Y ≈ 26.8–27.6 mm`) where the dorsal shell tapers to the `Z = 3.25 mm` palmar-pad split plane.
- **Why prior `total_room` looked larger:** Prior `total_room` (`0.88–0.95 mm` min, `1.85–1.90 mm` median over the finger nail footprint) measured from the **outer nail surface** to the `tip44` core, **including** the `~1.32 mm` thick recessed PETG nail. Subtracting the nail pocket (`~1.25–1.35 mm`) + `0.15 mm` slip leaves `0.40–0.47 mm` median elastomer floor along the centerline and `0.00 mm` (breakthrough) over the dorsal-lateral shoulders.

## Adjustment Constraints for Next Sculpt (Do Not Alter Approved Exterior)

Keep the approved Panel A outer silhouette and `tip44` T4 screw access (`y = 14.6–16.4 mm`, `x = ±3.0 mm`, `z = +2.98..+5.60 mm`) fixed. Choose one explicit architecture:

1. **Continuous elastomer seat (`≥ 0.45 mm` floor everywhere under nail):**
   - Reduce finger nail recess depth over `Y = 13.0–20.0 mm` from `1.25 mm` to `0.65–0.75 mm` (raise `nail_under` by `+0.50 mm` for `|X| > 3.5 mm, Y < 20.0 mm`), OR use a surface-bonded thin satin nail cap (`0.65–0.80 mm`) over a shallow `0.50 mm` step.
   - Note: `0.65–0.75 mm` local thickness still satisfies 0.4 mm FDM Arachne if lateral edges remain blunted (`≥ 0.65 mm` vertical/rounded edge).
2. **Intentional framed dorsal retention window (if nail must stay `≥ 1.20 mm` thick):**
   - Replace the unintended shoulder breakthroughs with a deliberate, chamfered central dorsal window (exposing the two M1.6 tip screw heads for service) framed by a continuous `≥ 1.2 mm` wide × `≥ 0.60 mm` thick elastomer perimeter retention rim. Keep the nail's blunted lateral skirt above `Z = 4.8 mm` (or limit internal lip drop to `0.45 mm` over `Y = 13.0–19.5 mm`).
3. **Thumb (`plate_thumb_ip_shell`):**
   - Raise `nail_under` by `+0.35 mm` for `Y > 25.5 mm` and fillet/trim `core_void` corners at `Y = 21.0–23.5 mm` to eliminate the `3.98 mm²` (`2.48%`) corner/tip breakthroughs and maintain `≥ 0.55 mm` continuous floor.
