# HAND20 Slim Distal Tongue Bevels & Fingertip Corner Ligaments

Nominal CAD specification for the four finger distal 7075-T6 tongues (`slim/tipshape.py:distal_tongue`) and their adaptive PETG slide-on pockets (`slim/tipshape.py:finger_tip_pocket`, `SLIDE = 0.20 mm`). **All values are nominal CAD geometry; no machined tongue, tap, fastener, or PETG print has been physically measured or torque-tested here.**

## 1. Geometry & Slide-On Contract
Each finger distal tongue (`z ∈ [-1.30, +1.30]`, `2.60 mm` thick, through-tapped `2 × M1.6×0.35` at `x = ±3.00 mm`) carries nonfunctional 45° palmar bevels and plan chamfers matched by exact `0.200 mm` perpendicular offsets in the printed PETG pocket:
- All `+X` edge bevels are uniform along `Y`, and all distal `+Y` bevels/chamfers shrink monotonically toward `+Y`, guaranteeing straight `-Y` slide-on installability with zero undercut and an exact `0.200 mm` B-rep clearance.
- Each pocket closes past `tongue_end + 0.20 mm` via `0.30 mm` 45° relief ramps into a short flat bridge (`1.20–2.40 mm` span, shorter than `thumb_ip_tip`'s `3.60 mm` bridge) for nose-up (`+Y`) support-free PETG printing.

| Digit | `L3` (mm) | `tongue_end` (mm) | `screw_y` (mm) | Bevels (`end / +X / plan+X / plan-X` mm) | Min 3D PETG Wall (mm) | Upper Tap Ligament `z ∈ [-0.60, +1.25]` (mm, `r=0.800`) |
|---|---:|---:|---:|---|---:|---:|
| `index` | 24.610 | 19.010 | 15.605 | `1.50 / 0.65 / 2.80 / 2.35` | 1.020 | 1.040 |
| `middle` | 26.187 | 20.587 | 16.394 | `1.60 / 0.65 / 2.95 / 2.40` | 1.072 | 1.040 |
| `ring` | 23.857 | 18.257 | 15.229 | `1.20 / 0.65 / 2.60 / 2.25` | 1.032 | 1.039 |
| `little` | 21.455 | 16.405 | 14.600 | `0.55 / 0.00 / 1.45 / 1.45` | 0.924 | 0.795 (`-X`), 0.851 (`+X`) |

## 2. `little_dip_link` Tap Ligament Profile (`z = -1.22 .. +1.25 mm`)
Measured on `little_dip_link` (`x = ±3.00, y = 14.60`, `2.60 mm` through-tap) from nominal major (`r = 0.800 mm`), ISO 6H cut major allowance (`r = 0.835 mm`), and an assumed `±0.08 mm` combined CNC positional/profile tolerance:

| `z` (mm) | Physical Reference | `-X` Nominal (`r=0.800`) | `-X` Cut 6H (`r=0.835`) | `-X` Minus `0.08` CNC |
|---:|---|---:|---:|---:|
| `+1.25` | Dorsal entry (`Ø2.00` csk leaves `0.595 mm`) | 0.795 mm | 0.760 mm | 0.680 mm |
| `-0.60 .. +1.00` | Upper 5.8 engaged pitches | 0.795 mm | 0.760 mm | 0.680 mm |
| `-0.90` | Mid-lower engaged thread | 0.795 mm | 0.760 mm | 0.680 mm |
| `-1.02` | Nominal `M1.6×4` screw tip (`2.98 - 4.00`) | 0.715 mm | 0.680 mm | 0.600 mm |
| `-1.10` | Lower exit transition | 0.635 mm | 0.600 mm | 0.520 mm |
| `-1.22` | `M1.6×4` screw pulled down by `SLIDE = 0.20` | 0.515 mm | 0.480 mm | 0.400 mm |

## 3. First-Article Verification Items (Nominal CAD Caveats)
- **Fastener length sort:** Keep `SNZCXS-M1.6-4` sorted to the governing **`3.80–4.05 mm`** under-head interval per [hardware/CHECKLIST.md](../../hardware/CHECKLIST.md) (`3.80 mm` conservative hardware lower bound for thread engagement rather than the `3.76 mm` ISO js15 lower bound; `4.05 mm` upper bound keeps tips above the lower exit taper at `z >= -1.07` nominal, `-1.27` pulled down, tighter than the general `3.80–4.10 mm` cheek/tip sort).
- **Entry countersink control:** Limit dorsal tap entry chamfer on `little_dip_link` to `<= 0.20 × 45°` (`Ø2.00 mm` max, leaving `0.595 mm` nominal to the `1.45 mm` plan chamfer).
- **Sample check:** Confirm clean 7075-T6 through-tapping without exit-edge distortion on first-article `little_dip_link` before drawing torque or service-life conclusions.
