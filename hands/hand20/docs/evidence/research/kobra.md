# Anycubic Kobra X (Stock 0.4 mm) & Filament Reference

**Verified date:** `2026-12-30` | **Source register:** [sources/kobra.csv](sources/kobra.csv) | **Baseline printer evidence:** [printer.md](../printer.md)

> [!IMPORTANT]
> All print parameters below are **indicative for manual review**—nothing has been physically printed or hardware-measured here. Never conflate slicer preset temperatures with a material's Technical Data Sheet (TDS) limits, nor assume properties transfer across different white SKUs or Shore grades.

---

## 1. Three-Layer Separation: Machine vs. Feed Path vs. Material TDS

1. **Machine envelope (stock `0.4 mm` hardened steel quick-release nozzle):** Open-frame direct-drive bedslinger with ACE GEN 2 adaptive extrusion, `260 × 260 × 260 mm` nominal build volume, `300 °C` max hotend, `100 °C` max PEI spring-steel bed, `10,000 mm/s²` firmware/default travel acceleration cap (vs `20,000 mm/s²` lab spec), 49-point strain-gauge leveling, upper-left silicone nozzle wiper, no enclosure, and no built-in active drying ([Product Page][SRC-01], [User Manual][SRC-02] p. 6, [Kobra X Wiki FAQ][SRC-03]).
2. **Feed path:**
   - **Direct-drive single-material short/bypass feed:** Required for soft Shore `95A` TPU; Anycubic warns PTFE-tube friction can stretch/bubble `95A` TPU ([Product Page][SRC-01], [TPU 95A Page][SRC-17]).
   - **Integrated top 4-spool holder + 4 PTFE tubes:** Native 4-color rigid/adaptive path ([Manual][SRC-02] pp. 12–13); `95A` TPU drag through top tubes is unverified on hardware.
   - **Optional ACE 2 Pro (5–19 colors + active drying):** Supports `PLA + TPU (68D)`, `PLA + PVA`, `TPU (68D) + TPU (68D)` ([SRC-01], [SRC-03], [5–19 Color Guide][SRC-06]). **Not** compatible with `95A` TPU, and does **not** document `PETG + PVA` or `PETG + PLA`.
3. **Exact material TDS:** Bed temperature, `Tg`/`HDT`, drying schedule, and modulus differ dramatically by SKU. Do not treat "PETG" or "TPU 95A" as interchangeable across vendors, and do not assume molded/test-bar TDS numbers match thin-wall prints.

**Relevant firmware notes ([Firmware Update Log][SRC-04]):** `V1.1.5` removed scribing lines near PEI positioning pillars; `V1.1.5.3–V1.1.5.7` updated TPU/PVA strategies; `V1.2.0.2` disabled bed-mesh fade-out; `V2.0.1.9` updated third-party filament/ACE handling (Slicer Next `2.0.0.2+` recommends firmware `≥ V2.0.0`, [SRC-07]); `V2.0.2.2` fixed hotbed scraping on monochrome files without `T` commands; `V2.0.3.0` fixed fan jumping to `100%` after pause/resume.

---

## 2. Verified White PETG & TPU SKUs (Non-Abrasive, 0.4 mm Nozzle)

| Exact SKU | White / Shore | Feed Path | TDS Nozzle / Bed / Dry | Key Verified TDS Properties |
|---|---|---|---|---|
| [Anycubic PETG][SRC-14] (TDS V3.0) | White (`#EFF0F1`) | Single, 4-tube, or ACE 2 Pro | `230–250 °C` / **`60–70 °C`** / `55–65 °C, 6–8 h` | `Tg 74.1 °C`, `VST 72 °C`, `HDT 69 °C` (`0.45 MPa`); Tensile XY `52±1`, Z `31±3 MPa`; Modulus `1850 MPa`. |
| [Bambu Lab PETG HF][SRC-19] (TDS V1.0) | White (matte) | Single / 4-tube / ACE | `230–260 °C` / `65–75 °C` (+ glue) / `65 °C, 8 h` | `Tg 66 °C`, `VST 70 °C`, `HDT 69 °C`; Tensile XY `34`, Z `23 MPa`; low-ooze matte finish for `0.20 mm` hinge clearances. |
| [Polymaker PolyLite PETG][SRC-20] (TDS V5.4) | White | Single / 4-tube / ACE | `230–260 °C` / `70–80 °C` / `65 °C, 6 h` | **`Tg 81 °C`, `VST 84 °C`, `HDT 78 °C`**; Tensile XY `50.8`, **Z `42.8 MPa`**; highest thermal headroom above `75 °C` bed. |
| [Prusament PETG][SRC-21] (TDS V1.1) | Signal White | Single / 4-tube / ACE | `250±10 °C` / `80±10 °C` | `1.75 ± 0.02 mm` tight diameter tolerance; `HDT 68 °C`; Yield `47/50 MPa`; `0.07%` 24 h moisture. |
| [Anycubic TPU 68D][SRC-16] ("TPU for ACE", TDS V3.0) | White (`#F1F0ED`) / `68D` | **ACE 2 Pro** & direct drive | `210–250 °C` / `35–60 °C` / `65–75 °C, 6–8 h` | Semi-rigid elastomer: Young's modulus **`2200 MPa`**, elong. `650%`, Izod `132 kJ/m²`. |
| [Bambu TPU for AMS][SRC-23] (TDS V1.0) | White / `68D` | ACE-class & direct drive | `220–240 °C` / `30–35 °C` (+ glue) / `70 °C, 8 h` | Young's modulus **`1190 MPa`** (Z `600 MPa`), elong. `>650%`; ~half stiffness of Anycubic 68D. |
| [Anycubic TPU 95A][SRC-18] (TDS V3.0) | Milky White (`#E9E9E7`) / `95A` | **Direct drive only** (not ACE) | `195–230 °C` / `50–60 °C` / `70–80 °C, 8–12 h` | Compliant rubbery elastomer: Young's modulus **`50.2 MPa`**, elong. `697%`, `HDT 52 °C`, max vol `3.2 mm³/s`. |
| [Bambu TPU 95A HF][SRC-22] (TDS V1.0) | White / `95A` | **Direct drive only** | `220–240 °C` / `30–35 °C` (+ glue) / `70 °C, 8 h` | Young's modulus **`9.8 MPa`** (Z `7.4 MPa`), elong. `>650%`—far softer initial modulus than Anycubic 95A. |
| [Polymaker PolyFlex TPU95-HF][SRC-24] (TDS V5.4) | White / `95A` | **Direct drive only** | `200–230 °C` / `25–50 °C` / `70 °C, 8 h` | UV-resistant Covestro Addigy; reduce TDS `3–6 mm` bowden retraction to `~0.8–1.2 mm` for direct drive. |

*Note:* `TPU 64D` is mentioned in Kobra X FAQ Q2 ([SRC-01]) for single-material printing, but no Anycubic TDS or bundled Slicer Next `2.0.0.3` preset was found. Elastomers softer than `95A` are not listed in official Kobra X specs.

---

## 3. Slicer Warnings, Versions & 3MF Interoperability

- **Stock PETG `75 °C` bed vs. `bed_temperature_too_high_than_filament`:** The stock Kobra X preset sets `75 °C` bed against `temperature_vitrification = 60 °C`, triggering the Orca-inherited warning. Comparing against [Anycubic PETG TDS V3.0][SRC-14] confirms a genuine mismatch: Anycubic's own PETG specifies **`60–70 °C` bed** (`HDT 69 °C`, `VST 72 °C`, `Tg 74.1 °C`). For Anycubic PETG, testing `65–70 °C` reduces first-layer softening on `0.20 mm` passive hinge clearances; higher-`Tg` PETGs ([PolyLite][SRC-20], [Prusament][SRC-21]) legitimately use `75–80 °C`.
- **`"Exclusion triangle"` warning & physical bed keep-out:** Stock Kobra X profiles set `bed_exclude_area: []`, causing Orca/Slicer Next ([GitHub mirror][SRC-12]) to log `"Exclusion triangle"` even on a simple cube. This empty polygon does **not** prove zero physical keep-out: the [G9111 Customization Guide][SRC-10] explicitly states Kobra X does not support `G9111` (despite stock start G-code calling it), the [Print Volume Limits Guide][SRC-11] omits Kobra X, and [SRC-03] places a silicone nozzle wiper at the upper-left bed corner. Keep edge margins until hardware-verified.
- **Slicer Next `2.0.0.3` vs `2.0.0.7` & `plater_name`:** Public release notes ([Update Record][SRC-07]) list Kobra X high-speed/translucent PETG presets, flushing-volume updates, sequential bed-temp fixes, and tiny-bridge slowdown fixes in `V2.0.0.7`, with **no vendor mention** of any CLI named-plate crash. Source inspection ([SRC-12], `PartPlate.cpp` L1874–1910) shows `PartPlate::generate_plate_name_texture()` calls GUI/wxWidgets texture routines. Keep `plater_name` blank in automated project `.3mf` files (or use plain core `.3mf` without `Metadata/model_settings.config`) as a local portability invariant.

---

## 4. Direct Practical Checks on Hardware

1. **Machine & firmware state:** Confirm installed `0.4 mm` hardened steel nozzle alignment ([Nozzle Guide][SRC-05]), firmware version (`≥ V2.0.0`; `V2.0.3.0` latest logged [SRC-04]), and whether an ACE 2 Pro dryer is attached.
2. **Bed edge & wiper clearance:** Observe homing, probing, and upper-left silicone wiper clearance on the physical `260 × 260 mm` PEI plate before placing parts near edges.
3. **PETG hinge & support coupons:** Print a `0.20 mm` clearance hinge/nut gauge in the chosen white PETG SKU at `65–70 °C` vs `75 °C` bed, and test single-material tree-support release in wrist tunnels (`Local Support` / build-plate-only).
4. **White TPU feed & skin test:** Verify `95A` direct-drive bypass feeding (no PTFE drag/bubbles) and compare `95A` vs `68D` thin-wall coupons; audit vendor SDS/RoHS/REACH independently if prolonged skin contact is required.

[SRC-01]: https://store.anycubic.com/products/kobra-x
[SRC-02]: https://cdn.shopify.com/s/files/1/0245/5519/2380/files/kobra-x-handbook_EN.pdf?v=1768270601
[SRC-03]: https://wiki.anycubic.com/en/fdm-3d-printer/anycubic-kobra-x/faq
[SRC-04]: https://wiki.anycubic.com/en/fdm-3d-printer/anycubic-kobra-x/firmware-update-guide
[SRC-05]: https://wiki.anycubic.com/en/fdm-3d-printer/anycubic-kobra-x/quick-release-nozzle-replacement-guide
[SRC-06]: https://wiki.anycubic.com/en/fdm-3d-printer/anycubic-kobra-x/5-19-color-installation-guide
[SRC-07]: https://wiki.anycubic.com/en/software-and-app/new-page-anycubic-slicer-beta(orca-version)/anycubic-slicer-next-(orca-version)-update-record
[SRC-10]: https://wiki.anycubic.com/en/software-and-app/new-page-anycubic-slicer-beta(orca-version)/g9111-command-customization-guide
[SRC-11]: https://wiki.anycubic.com/en/software-and-app/new-page-anycubic-slicer-beta(orca-version)/print-size-range-restrictions
[SRC-12]: https://github.com/ANYCUBIC-3D/AnycubicSlicerNext
[SRC-14]: https://cdn.shopify.com/s/files/1/0698/1235/5357/files/ANYCUBIC_TDS_PETG_V3.0.pdf?v=1757584046
[SRC-16]: https://cdn.shopify.com/s/files/1/0245/5519/2380/files/ANYCUBIC_TDS_TPU_for_ACE_V3.0_2.pdf?v=1780294462
[SRC-17]: https://store.anycubic.com/products/tpu-filament
[SRC-18]: https://cdn.shopify.com/s/files/1/0245/5519/2380/files/ANYCUBIC_TDS_TPU_V3.0.pdf?v=1758535420
[SRC-19]: https://store.bblcdn.com/ce12d65176a94f1086e6aefa238e62e2.pdf
[SRC-20]: https://cdn.shopify.com/s/files/1/0548/7299/7945/files/PolyLite_PETG_TDS_EN_V5.4.pdf?v=1731954068
[SRC-21]: https://storage.googleapis.com/prusa3d-content-prod-14e8-wordpress-prusament-prod/2023/10/9f8d2165-tds_prusament-petg_n_en.pdf
[SRC-22]: https://cdn.shopify.com/s/files/1/0584/7236/6216/files/Bambu_TPU_95A_HF_Technical_Data_Sheet.pdf
[SRC-23]: https://cdn.shopify.com/s/files/1/0584/7236/6216/files/Bambu_TPU_for_AMS_Technical_Data_Sheet.pdf
[SRC-24]: https://cdn.shopify.com/s/files/1/0548/7299/7945/files/PolyFlex_TPU95_HF_TDS_EN_V5.4.pdf
