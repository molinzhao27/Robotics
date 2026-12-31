# Anycubic Kobra X Printer & Slicing Evidence (HAND20)

Verified date: `2026-12-30`  
Scope: Documentation and local slicer configuration verification for **Anycubic Kobra X** only (no other Kobra models), supporting **HAND20** (printable robotic hand with white removable skins). No printing, no device communication, and no material safety claims without authoritative sourcing.

---

## 1. Core Hardware & Usable Volume

| Parameter | Manufacturer Spec (Product Page / Manual) | Local Slicer Profile (`AnycubicSlicerNext 2.0.0.3`) |
|---|---|---|
| Model | Anycubic Kobra X | `Anycubic Kobra X.json` (`model_id: Anycubic Kobra X`) |
| Architecture | Open-frame bedslinger, Direct Drive (short distance extrusion) | Open-frame (`auxiliary_fan: 0`, no chamber temp control) |
| Firmware / G-code | Kobra OS | `gcode_flavor: klipper` |
| Nominal Build Volume | **260 × 260 × 260 mm³** | `printable_area: 0x0..260x260`, `printable_height: 260` |
| Bed Exclude Area | Not specified in manual | `bed_exclude_area: []` (empty) |
| Build Plate | PEI Spring Steel Build Plate | `support_multi_bed_types: 1` (textured PEI default in presets) |
| Leveling | LeviQ 3.0 Auto-leveling, automatic Z-Offset, Area Leveling | Start G-code invokes `G9111` |
| Multi-Color System | Native **4-color** (ACE GEN 2 integrated top-mounted 4-spool holder + 4 PTFE tubes); expandable to **19 colors** (4× ACE 2 Pro + three 8-color hubs + one 2-color hub) | `single_extruder_multi_material: 1`, `purge_in_prime_tower: 0` |
| Active Filament Drying | **Not supported** natively (requires optional ACE 2 Pro) | N/A |
| Machine Dimensions | 455.4 × 445.3 × 461.3 mm³ (product page); 441.5 × 448.8 × 451.3 mm³ (manual); max envelope with spool holder & bed travel: 450 × 540 × 680 mm (manual) | N/A |
| Net Weight / Power | ~9.5 kg; 1450 W, 110V~ 60Hz (manual) | N/A |

**Usable Volume Note:** Both manufacturer docs and `Anycubic Kobra X 0.4 nozzle.json` specify `260 × 260 × 260 mm` with `bed_exclude_area: []`. In `hands/personal/printing/check_slicing.py`, `BED = 260.0 mm` with `GAP = 8.0 mm` and `3 mm` outer brims is proven to slice cleanly inside `[0, 260]` on X/Y. Extruder clearance in `Anycubic Kobra X 0.4 nozzle.json` is `65 mm` radius (`60 mm` in 0.25/0.6/0.8 profiles), `30 mm` height to rod, and `250 mm` height to lid.

---

## 2. Nozzle Assumptions & Print Limits

### Supported Nozzles
Per the official Kobra X product page (Specs & FAQ Q7) and local machine profiles in `/Applications/AnycubicSlicerNext.app/Contents/Resources/profiles/Anycubic/machine/`:

| Diameter | Material | Pre-installed | Slicer Layer Height Range | Local Profile & Version |
|---|---|---|---|---|
| **0.4 mm** *(assumed default for HAND20)* | **Hardened Steel** | Yes | **0.08 – 0.28 mm** | `Anycubic Kobra X 0.4 nozzle.json` (`1.3.2609.02`) |
| 0.25 mm | Brass | Optional | 0.05 – 0.18 mm | `Anycubic Kobra X 0.25 nozzle.json` (`1.3.2601.17`) |
| 0.6 mm | Hardened Steel | Optional | 0.12 – 0.42 mm | `Anycubic Kobra X 0.6 nozzle.json` (`1.3.2601.17`) |
| 0.8 mm | Hardened Steel | Optional | 0.16 – 0.56 mm | `Anycubic Kobra X 0.8 nozzle.json` (`1.3.2601.17`) |

*Note:* The hardened steel 0.4 mm factory nozzle supports abrasive filaments (`PLA-CF`, `PETG-CF`) without a nozzle swap, whereas the optional 0.25 mm brass nozzle is not hardened.

### Thermal & Kinematic Limits
- **Hotend Max Temperature:** `300 °C`
- **Heated Bed Max Temperature:** `100 °C`
- **Manufacturer Rated Speed / Accel:** Recommended `300 mm/s` (max `600 mm/s`); recommended `10,000 mm/s²` (max `20,000 mm/s²`).
- **Slicer Machine Limits (`Anycubic Kobra X 0.4 nozzle.json`):**
  - Max speed: X/Y `450 mm/s`, Z `12 mm/s`, E `250 mm/s`
  - Max acceleration: X/Y `10,000 mm/s²`, Z `1,000 mm/s²`, E `6,500 mm/s²`, extruding `6,500 mm/s²`, retracting `6,500 mm/s²`, travel `10,000 mm/s²`
  - Max jerk: X/Y/Z `20 mm/s`, E `1 mm/s`
  - Default retraction: `0.8 mm` at `30 mm/s` retract / `30 mm/s` deretract, `0.4 mm` Slope Lift Z-hop.

---

## 3. Supported Materials & Bundled Slicer Presets

### Manufacturer Claims (Product Page & Manual)
- **Specs Table (`store.anycubic.com/products/kobra-x`):** `PLA / PETG / TPU / PVA / PLA-CF / PETG-CF / ASA`
- **FAQ Q2 (`store.anycubic.com/products/kobra-x`):**
  - Single-material printing: `PLA, PETG, TPU (95A / 64D / 68D), PVA, ABS`
  - Multi-material printing: `PLA + TPU (68D), PLA + PVA, TPU (68D) + TPU (68D)`
- **User Manual (`kobra-x-handbook_EN.pdf`, p. 6):** `PLA / TPU / PETG / ABS etc.`

*Discrepancy noted:* The product page spec table lists `ASA`, `PLA-CF`, and `PETG-CF` but omits `ABS`, while FAQ Q2 lists `ABS` and specific TPU hardnesses (`95A / 64D / 68D`).

### Bundled Local Profiles (`AnycubicSlicerNext 2.0.0.3`)
`/Applications/AnycubicSlicerNext.app/Contents/Resources/profiles/Anycubic/` contains **5** Kobra X machine presets, **24** process presets, and **47** filament presets (verified identical in count and version to `~/Library/Application Support/AnycubicSlicerNext/system/Anycubic/`). Key 0.4 mm filament presets:

| Local Preset Name (`@Anycubic Kobra X 0.4 nozzle.json`) | Version | Nozzle (Init/Print) | Textured Bed | Max Vol. Speed | Retraction | Flow / PA | Notes / Quirks |
|---|---|---|---|---|---|---|---|
| `Anycubic PLA` | `1.3.2609.02` | 215 / 205 °C | 60 °C | 13 mm³/s | 1.3 mm | 0.96 / 0.036 | Default material |
| `Anycubic PLA+` | `1.3.2512.05` | 215 / 205 °C | 60 °C | 18 mm³/s | 0.8 mm | 0.98 / 0.05 | Higher flow |
| `Anycubic PETG` | `1.3.2601.17` | 230 / 230 °C | 75 °C | 8 mm³/s | machine (0.8 mm) | 0.96 / 0.04 | Triggers `bed_temperature_too_high_than_filament` (`75 °C > 60 °C` vitrification); open-frame printer |
| `Generic PETG` | `1.3.2601.30` | 230 / 230 °C | 75 °C | 8 mm³/s | machine (0.8 mm) | 0.96 / 0.04 | Same temps/flow as Anycubic PETG |
| `Anycubic TPU 95A` | `1.3.2511.07` | 215 / 205 °C | 60 °C | **3.2 mm³/s** | machine (0.8 mm) | 1.0 / PA off | Single-material soft TPU |
| `Anycubic TPU for ACE` | `1.3.2512.05` | 215 / 205 °C | 60 °C | **8 mm³/s** | 1.2 mm | 0.98 / 0.04 | Identical to Anycubic TPU 68D |
| `Anycubic PVA` | `1.3.2512.05` | 215 / 205 °C | 60 °C | 5 mm³/s | 0.8 mm | 0.98 / 0.045 | Soluble support (`filament_soluble: 1`) |
| `Anycubic PLA-CF` | `1.3.2605.29` | 215 / 205 °C | 65 °C | 8 mm³/s | 0.8 mm | 1.0 / 0.056 | Hardened steel nozzle compatible |
| `Anycubic PETG-CF` | `1.3.2605.29` | 230 / 230 °C | 75 °C | 8 mm³/s | machine (0.8 mm) | 0.94 / 0.1 | Stock nozzle temp (230 °C) is below preset range low (240 °C) |
| `Anycubic ABS` | `1.3.2601.17` | **215 / 205 °C** | 100 °C | 10 mm³/s | machine | 0.92 / 0.036 | **Preset anomaly:** 205 °C nozzle is below its own 230–280 °C range, with 80–100% fan on open frame |
| `Anycubic ASA` | `1.3.2601.17` | **215 / 205 °C** | 100 °C | 8 mm³/s | machine | 0.94 / 0.036 | **Preset anomaly:** same 205 °C nozzle / 80–100% fan issue as ABS |

---

## 4. Flexible Filament Path (Relevance to HAND20 White Removable Skins)

Anycubic distinguishes two very different TPU tiers for the Kobra X:

1. **Anycubic TPU 68D (labeled `"TPU for ACE"`):**
   - **Authoritative equivalence:** Per `store.anycubic.com/products/tpu-68d`, *"Labeled 'TPU for ACE' identical to TPU 68D."*
   - **Feed Path:** Officially engineered to feed through **ACE 2 Pro** and supports multi-material printing (`PLA + TPU (68D)` and `TPU (68D) + TPU (68D)`). Also works on direct-drive printers.
   - **Properties & Color:** Shore **68D** (semi-rigid/tough elastomer, significantly firmer than 95A); available in **White (`#F1F0ED`)**. Requires drying before use; recommended nozzle `≥ 0.4 mm`; manufacturer nozzle range `210–250 °C`, bed `35–60 °C`, speed `40–250 mm/s`.
   - **Slicer Preset:** `Anycubic TPU for ACE @Anycubic Kobra X 0.4 nozzle.json` (`8 mm³/s` max volumetric speed, `205 °C` print / `215 °C` first layer, `60 °C` bed, `1.2 mm` retraction, PA `0.04` enabled).

2. **Anycubic TPU 95A (formerly `"TPU"`):**
   - **Feed Path:** Officially supported for **single-material** printing on Kobra X (FAQ Q2), **not** listed for ACE multi-material printing. Anycubic's official TPU 95A FAQ explicitly warns: *"Bubbles may form from friction between TPU 95A and the Teflon tube during feeding; try spreading the filament or feeding it directly into the extruder to resolve the issue."* Therefore, for TPU 95A, bypass ACE 2 Pro and minimize PTFE tube drag (direct top/short feed into the direct-drive extruder).
   - **Properties & Color:** Shore **95A** (soft, rubber-like, `≥ 697%` elongation); available in **Milky White (`#E9E9E7`)**. Requires drying before use; recommended nozzle `≥ 0.4 mm`; manufacturer nozzle range `200–230 °C`, bed `30–65 °C`, speed `40–210 mm/s`.
   - **Slicer Preset:** `Anycubic TPU 95A @Anycubic Kobra X 0.4 nozzle.json` (`3.2 mm³/s` max volumetric speed, `205 °C` print / `215 °C` first layer, `60 °C` bed, PA disabled).

3. **Anycubic TPU 64D:** Listed in Kobra X FAQ Q2 under single-material printing, but **no dedicated preset** exists in `AnycubicSlicerNext 2.0.0.3`.

**Material Safety Notice:** No biocompatibility, skin-contact, or toxicity claims are made here. Both Anycubic TPU product pages list downloadable `MSDS`, `TDS`, `REACH`, and `RoHS` files; authoritative safety verification must be performed against those documents if human-contact or regulatory safety is required.

---

## 5. Proven Local CLI Slicing Setup

Verified from `/Applications/AnycubicSlicerNext.app` (`Info.plist`: `CFBundleShortVersionString = 2.0.0.3`) and `hands/personal/printing/check_slicing.py` (with `report.json` showing `all_checks_pass: true` across 5 plates / 22 parts):

- **Binary:** `/Applications/AnycubicSlicerNext.app/Contents/MacOS/AnycubicSlicerNext`
- **Offline Isolation:** Run under macOS `sandbox-exec -p '(version 1)(allow default)(deny network*)'` with a fresh temporary `--datadir` so the slicer cannot reach a printer or read saved user accounts.
- **Timeout:** `240 s` per CLI invocation.
- **Proven CLI Arguments:**
  ```text
  --debug 1 --datadir <tmp>/data --slice 0 --outputdir <tmp>
  --load-settings "<machine.json>;<process.json>"
  --load-filaments "<filament.json>"
  --load-filament-ids "<1,1,...>"
  --arrange 0 --export-3mf "<plate>.3mf" <part1.stl> ...
  ```
- **Proven Structural PETG Baseline (`check_slicing.py`):**
  - Machine: `machine/Anycubic Kobra X 0.4 nozzle.json` (`1.3.2609.02`)
  - Process: `process/0.16mm Standard @Anycubic Kobra X 0.4 nozzle.json` (`1.3.2512.05`) with overrides: `layer_height=0.16`, `wall_loops=4`, `sparse_infill_density=40%`, `brim_type=outer_only`, `brim_width=3`, `enable_prime_tower=0`, `support_on_build_plate_only=1` (`enable_support` toggled per plate; stock `support_type` is `tree(auto)`, threshold `25°`).
  - Filament: `filament/Anycubic PETG @Anycubic Kobra X 0.4 nozzle.json` (`1.3.2601.17`)
- **Known Non-Fatal Slicer Warnings:** `bed_temperature_too_high_than_filament` (from stock PETG `75 °C` bed vs `60 °C` vitrification) and `not_support_traditional_timelapse`.
- **Clean `.3mf` Export:** `check_slicing.py` strips `.gcode` and `model_settings.config.rels`, checks for zero personal paths/hostnames/printer connection fields, and re-slices the clean `.3mf` to confirm mass parity (`< 2%` delta).

---

## 6. Distinct Unknowns & Verification Gaps

1. **Physical Printer Nozzle State:** Assumed factory `0.4 mm` hardened steel nozzle; not verified against the user's physical machine.
2. **ACE 2 Pro Ownership:** Unverified whether an optional ACE 2 Pro active dryer/multi-material box is attached to the user's Kobra X (base Kobra X has no active drying, which both TPU 95A and TPU 68D require).
3. **Physical Bed Edge Margin:** Slicer allows `0..260 mm` with `bed_exclude_area: []`, but exact physical keep-out for firmware `G9111` prime/probe lines on hardware is not documented in the manual.
4. **TPU 95A Path Reliability on Kobra X Top Mount:** Whether TPU 95A feeds reliably through the Kobra X's top-mounted 4-tube PTFE routing or requires direct extruder bypass (per Anycubic's TPU 95A bubble/friction FAQ) is unverified on hardware.
5. **TPU 64D & Softer Elastomers (< 95A):** TPU 64D has no bundled slicer preset; < 95A (e.g., 85A) is not listed in official Kobra X specs or presets.
6. **Skin Material Selection for HAND20:** Whether Shore 68D (`White #F1F0ED`, firmer, ACE-compatible) or Shore 95A (`Milky White #E9E9E7`, softer, single-material path) meets HAND20's removable skin compliance and tear requirements must be tested physically.
7. **ABS / ASA on Open-Frame Kobra X:** Warping/draft sensitivity without an enclosure is untested, and stock 0.4 mm ABS/ASA presets contain an apparent `205 °C` nozzle / `80–100%` fan configuration bug.
8. **Authoritative Material Safety:** MSDS, REACH, RoHS, and skin-contact suitability are not verified here.

---

## 7. Sources

### Manufacturer Online Documentation
- Anycubic Kobra X Official Product Page (Specs, Packing List, FAQs): https://store.anycubic.com/products/kobra-x
- Anycubic Kobra X User Manual (English PDF, linked from product page): https://cdn.shopify.com/s/files/1/0245/5519/2380/files/kobra-x-handbook_EN.pdf?v=1768270601
- Anycubic TPU 68D ("TPU for ACE") Official Product Page: https://store.anycubic.com/products/tpu-68d
- Anycubic TPU 95A Official Product Page: https://store.anycubic.com/products/tpu-filament
- *(Note: No Kobra X-specific wiki article was indexed on `wiki.anycubic.com` as of 2026-12-30.)*

### Local Software, Profiles & Repo Files
- `/Applications/AnycubicSlicerNext.app/Contents/Info.plist` (`AnycubicSlicerNext 2.0.0.3`)
- `/Applications/AnycubicSlicerNext.app/Contents/Resources/profiles/Anycubic/machine/Anycubic Kobra X.json`
- `/Applications/AnycubicSlicerNext.app/Contents/Resources/profiles/Anycubic/machine/Anycubic Kobra X 0.4 nozzle.json` (`1.3.2609.02`)
- `/Applications/AnycubicSlicerNext.app/Contents/Resources/profiles/Anycubic/machine/Anycubic Kobra X 0.25 nozzle.json` (`1.3.2601.17`)
- `/Applications/AnycubicSlicerNext.app/Contents/Resources/profiles/Anycubic/machine/Anycubic Kobra X 0.6 nozzle.json` (`1.3.2601.17`)
- `/Applications/AnycubicSlicerNext.app/Contents/Resources/profiles/Anycubic/machine/Anycubic Kobra X 0.8 nozzle.json` (`1.3.2601.17`)
- `/Applications/AnycubicSlicerNext.app/Contents/Resources/profiles/Anycubic/process/0.16mm Standard @Anycubic Kobra X 0.4 nozzle.json` (`1.3.2512.05`)
- `/Applications/AnycubicSlicerNext.app/Contents/Resources/profiles/Anycubic/filament/Anycubic PETG @Anycubic Kobra X 0.4 nozzle.json` (`1.3.2601.17`)
- `/Applications/AnycubicSlicerNext.app/Contents/Resources/profiles/Anycubic/filament/Anycubic TPU 95A @Anycubic Kobra X 0.4 nozzle.json` (`1.3.2511.07`)
- `/Applications/AnycubicSlicerNext.app/Contents/Resources/profiles/Anycubic/filament/Anycubic TPU for ACE @Anycubic Kobra X 0.4 nozzle.json` (`1.3.2512.05`)
- `hands/personal/printing/check_slicing.py`
- `hands/personal/printing/README.md`
- `hands/personal/printing/report.json`
