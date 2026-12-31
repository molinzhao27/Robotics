# Standalone Unpowered Trial & 1:1 Cut-Reference Kit (`qualification/nail_retention`)

**Status: STILL HOLD.** No adhesives are selected (`UNRESOLVED`). Cold-flow/squeeze-out, 2D mask compliance, liner transfer stretch, sub-mm (`0.55 mm` / `0.85 mm`) cutting repeatability, and peel/shear retention are **unproven** and require physical inspection. Check bare parts and dry fit before any material. **No assembled hardware, certification, manufacturing, or retention claims.**

---

## 1. Offered Trial Geometries (Integrated BRep P1 + Calibrated P4 Precision-Cut Trial)

| Coupon ID | Interface | Size (`W × L`, mm) | Area (`mm²`) | Center `(X, Y)` (mm) | Reconciled BRep & Calibration Basis |
|---|---|---:|---:|---|---|
| **`P1_finger_nail_center`** | **(a)** 4 PETG finger nails → cast `40–60A` urethane OR silicone cup | **`3.5 × 6.0`** | **`21.0`** | idx `(0.44, 16.49)`, mid `(0.06, 16.40)`, ring `(-0.49, 15.92)`, lit `(-0.46, 15.01)` | **Reconciled integrated BRep 3D:** **`min 0.111–0.115 mm`**, **`med 0.131–0.137 mm`**, `max 0.139–0.149 mm` (dry wings `0.018–0.019 mm`; cuticle setbacks `+3.3 / +3.3 / +2.8 / +1.5 mm`). Coarse exporter mesh (`0.018/0.15`) inflates curved gaps by `+0.006–0.024 mm` and causes `≤ 0.020 mm` triangulation wing-dip artifacts. A `0.130–0.132 mm` film still exceeds the `0.111–0.115 mm` local min and can preload center before dry wings seat (`HOLD-2`). |
| **`P2_thumb_nail_center`** | **(b)** PETG thumb nail → printed `TPU 95A` cap (`plate_thumb_ip_shell`) | **`10.0 × 11.0`** | **`110.0`** | `(1.00, 19.31)` | Cuticle & tip setbacks `2.61 mm`; BRep 3D gap **`0.132–0.146 mm`** (`med 0.138 mm`). Avoid `3M 9731` silicone backside. |
| **`P4a_precision_8p60x0p85`** | **(c)** P4 C1 `.925` `TPU 95A` hood → PETG thumb tip (**Precision-Cut Trial ONLY**) | **`8.60 × 0.85`** | **`7.31`** nom (`6.84` min) | **`(+0.40, 13.625)`** (`Y ∈ [13.20, 14.05]`) | **Replaces rejected `8.60 × 1.05` trim.** Analytical continuous min both-edges margin **`+0.0481 mm`** under calibrated `±0.15 mm XY`, `±1°`, `+0.05 mm` cut about common peg `(+0.40, 17.00)` / distal `(+0.40, 23.40)` datums. Independent 27-state BRep: `100.0%` in-band, `[0.1322, 0.1469] mm`, bore clear `+0.729 mm`. **NEVER trim or place by eye.** |
| **`P4b_precision_5p20x0p55`** | **(c)** P4 C1 `.925` `TPU 95A` hood → PETG thumb tip (**Precision-Cut Trial ONLY**) | **`5.20 × 0.55`** | **`2.86`** nom (`2.58` min) | **`(+0.40, 21.100)`** (`Y ∈ [20.825, 21.375]`) | **Replaces rejected `6.00 × 0.75` trim.** Continuous min both-edges margin **`+0.0536 mm`** under calibrated envelope; 27-state BRep: `94.5%` in-band, `[0.1226, 0.1443] mm`, bore clear `+1.604 mm`. **Combined `10.17 mm²` nom / `9.42 mm²` min**, `7.475 mm` c/c, `6.775 mm` dry gap. Dry screw band `Y ∈ [14.35, 20.55]` entirely clear in 2D. **NEVER trim or place by eye.** |
| **`NEG1_liner_control`** | Chemical-free failed control | **`10.0 × 11.0`** | **`110.0`** | Flat scrap | Leave factory non-adhering PET release liner covering bond face (no sprays/chemicals). Must separate effortlessly vs `P1`/`P2` (`HOLD-4`). |

### Printable Tooling Truth & Mask Coordination (`qualification/thumb_stencil/`)
- **Uncalibrated tooling FAILS:** Uncalibrated FDM cradle + thin 2D mask has `±0.40 mm` worst-case slop and fails the continuous common-datum envelope. Only a caliper-verified cradle + distal nose stop + indexed thin 2D mask approaches `±0.15 mm` worst-case.
- **Mask window agreement (`qualification/thumb_stencil/`):** Both `qualification/nail_retention/` and `qualification/thumb_stencil/` are aligned on **`P4a: 8.60 × 0.85 mm` at `(+0.40, 13.625)`** and **`P4b: 5.20 × 0.55 mm` at `(+0.40, 21.100)`** (`6.775 mm` dry gap); outer-only `0.40 mm` finger nail shoulder walls preserve all five nail undersides and clearances.

---

## 2. Primary-Source OEM PSA Reference (No Substrate Qualification Inferred)

| SKU | Primary OEM Doc (Rev / Date, Pages) | Installed Caliper | Liner Caliper & Type | Carrier / Orientation | Unsupported / Unlisted Substrates | Removal Risk |
|---|---|---:|---|---|---|---|
| **3M 9731** | 3M 9731 TDS (July 2011, pp. 2–3) | **`0.14 mm`** (`5.5 mil`) | `0.17 mm` 58# PCK + `0.07 mm` fluoropolymer PET | `0.025 mm` inextensible PET; `0.041 mm` 350 acrylic + `0.07 mm` silicone | **Omits cured silicone rubber**, cast urethane, printed PETG, printed TPU 95A | High peel risks tearing `0.509–0.516 mm` cup floors; rigid PET lifts on `0.018–0.019 mm` wings |
| **3M 468MP** | 3M 468MP TDS (Sept 2023, pp. 1–3); 467MPR/468MPR (Feb 2002, pp. 1–3) | **`0.13 mm`** (`5.2 mil`) | `0.11 mm` (`4.2 mil`) 58# PCK | **Carrierless** `200MP` acrylic transfer tape | **NOT for cured silicone / LSE** (p. 3 Note 4); omits cast urethane, PETG, TPU 95A | Carrierless acrylic leaves residue; heat risks warping PETG (`HDT 69–78 °C`) |
| **3M 96042** | 3M 91022 / 96042 TDS (Jan 2011, pp. 1–2) | **`0.13 mm`** (`5.0 mil`) | `0.05 mm` (`2.0 mil`) white PET | `0.025 mm` inextensible PET; `0.05 mm` silicone both sides | Lists Silicone `9.7 N/25 mm` (24 h RT, Al backing); **omits cast urethane, PETG, TPU 95A** | Rigid PET carrier lifts on `0.018–0.019 mm` wings; peel risks tearing thin cup floors |
| **3M 91022** | 3M 91022 / 96042 TDS (Jan 2011, pp. 1–2) | **`0.05 mm`** (`2.0 mil`) | `0.05 mm` (`2.0 mil`) white PET | **Carrierless** silicone transfer tape | Lists Silicone `9.7 N/25 mm`; omits urethane, PETG, TPU 95A; **floats in `0.131–0.149 mm` crown** | Carrierless residue; insufficient thickness for `0.131–0.149 mm` crown |
| **3M 9472LE** | 3M 9472LE (300LSE) TDS (pp. 1–2) | **`0.132 mm`** (`5.2 mil`) | `0.107 mm` (`4.2 mil`) 58# PCK | **Carrierless** `300LSE` acrylic transfer tape | **Incompatible with cured silicone**; omits cast urethane, PETG, TPU 95A | Carrierless high-tack acrylic leaves residue; heat risks PETG |

---

## 3. Unpowered Bench Procedure & Holds

```bash
python -m qualification.nail_retention.kit --out /path/to/out
```
1. **Bare-part & dry-fit check first:** Inspect all bare printed/cast parts and verify clean dry fit before touching any adhesive material.
2. Print `nail_retention_template_1to1.svg` at **`100%` scale** (A4/Letter, NO Fit-to-Page) and verify `100.0 mm` / `20.0 × 20.0 mm` bars (`HOLD-5`).
3. **P4 precision-cut trial:** Caliper-verify the positioning tooling (`±0.15 mm XY`, `±1°`, `+0.05 mm` cut). **Never trim or place `8.60 × 0.85` / `5.20 × 0.55` by eye.** Inspect sub-mm cut quality, transfer, and any adhesive squeeze-out into `Y ∈ [14.35, 20.55]` under magnification.
4. Prepare `P1`, `P2`, `P4a+P4b`, and chemical-free `NEG1_liner_control`; dwell `24 h` at room temperature, flex `10×` by hand, and log in `nail_retention_measurements_blank.csv`. **Maintain `HOLD-1..5`.**
