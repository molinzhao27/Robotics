# HAND20 External Engineering Reference Integration

**Verified date:** `2026-12-30`  
**Scope:** Portable, primary-source engineering reference pages and source registers supporting HAND20 (Baseline and planned Slim configurations). All figures come from public manufacturer drawings, datasheets, standards previews, and peer-reviewed literature checked on `2026-12-30`. **No physical motor, connector, wire, fastener, tendon, gear, bearing, skin, or print sample has been measured here.** Do not treat published catalog ratings as hardware qualification, operational safety, or release approval.

Companion project evidence: [actuator.md](../actuator.md), [printer.md](../printer.md), [hardware-decisions.md](../../hardware-decisions.md), [actuator-evidence.json](../../../config/actuator-evidence.json).

---

## Navigation

| Domain | Engineering Reference | Source Register (CSV) | Key Decision Focus |
|---|---|---|---|
| **Actuator** | [motor.md](motor.md) & [motor-supplier-questions.md](motor-supplier-questions.md) | [sources/motor.csv](sources/motor.csv) | Mosrac J1506 public documentation ceiling, DQ1508 / CD-1606-100-2 lineage differences, `SUS304` title-block callout, unsent bilingual supplier questionnaire |
| **Connectors** | [connectors.md](connectors.md) | [sources/connectors.csv](sources/connectors.csv) | Hirose DF57 / DF57H / DF57AH, `0.1 mm` stencil vs PCB approval boundary, `+75 °C` / `29 V` UL/C-UL ceilings, loose-socket threading bounds, crimp tooling |
| **Loom Wire** | [loom.md](loom.md) | [sources/loom.csv](sources/loom.csv) | 28–34 AWG single-lead candidates, inner bend-radius reality at `R = 3.18–4.30 mm`, DF57 crimp-vs-flex conflict, conductor resistance, flex-fatigue test protocol |
| **Fasteners** | [fasteners.md](fasteners.md) | [sources/fasteners.csv](sources/fasteners.csv) | M1.6 / M2 ultra-low-head procurement, tightening-torque vs strength/preload limits, untoleranced catalogs, datum-first lot inspection, 1.5P taps & drivers |
| **Covers & Skins** | [glove.md](glove.md) | [sources/glove.csv](sources/glove.csv) | Seamless/warp-knit gloves, cast Pt-cure silicone (Dragon Skin / Ecoflex), thin elastomer sheets, RT adhesives, cure inhibition, coupon test plan |
| **Printer & Materials** | [kobra.md](kobra.md) | [sources/kobra.csv](sources/kobra.csv) | Anycubic Kobra X (stock `0.4 mm` nozzle), feed-path separation, PETG/TPU TDS vs slicer presets, non-abrasive white SKUs, slicer warnings & 3MF metadata |
| **Tendons** | [tendons.md](tendons.md) | [sources/tendons.csv](sources/tendons.csv) | Stranded tungsten, 316 SS, Vectran, UHMWPE; `D_root/d` vs `R`; MBL vs WLL vs CBOS fatigue; compact terminations & bench falsifiers |
| **Gearing & Bearings** | [gearing.md](gearing.md) | [sources/gearing.csv](sources/gearing.csv) | `m0.5 z20` miter gear custom-manufacture requirement, bevel axial thrust, `MR106` static/moment/end-play limits, plain bushings & DIN 988 shim tolerances |

---

## Cross-Cutting Engineering Guardrails

1. **Scoped negative findings only:** Where a specification, protocol manual, or off-the-shelf part was not found, the claim is strictly scoped to the surveyed catalogs, manufacturer sites, and standards checked on `2026-12-30`—never a universal claim that none exist anywhere.
2. **Tightening torque is not strength or transmissible joint torque:** Manufacturer maximum tightening torque (e.g., NBK `SNZCXS-M1.6` `0.10 N·m` plain / `0.05 N·m` `-ALK`) is an assembly limit governed by recess/head/patch constraints—not bolt tensile strength, not guaranteed clamping force, and not additive into transmissible joint torque (`5 × 0.10 N·m` does not equal joint slip torque).
3. **Ultimate strength is not fatigue life:** Static Minimum Breaking Load (MBL), ultimate tensile strength (UTS), and elongation at break do not establish cyclic bend-over-sheave (CBOS) fatigue life, cyclic working strain, or fretting/abrasion endurance.
4. **Stencil thickness is not PCB approval:** Confirming that Hirose `EDC-343906-21-04` calls out `0.1 mm` metal-mask (stencil) thickness removes a legacy `1.0 mm` catalog conflict, but does **not** constitute manufacturer approval of a `1.2 mm` PCB; warpage (`≤ 0.02 mm`) and lead-temperature reflow profiling remain mandatory.
5. **No extrapolation of rated currents:** Component free-air current ratings (e.g., Hirose DF57 `1.5 A/pin` in 4-pos UL test) and ambiguous actuator ratings (J1506 `1.5 A` unspecified DC bus vs phase) cannot be extrapolated to bundled, enclosed-palm harnesses or higher 2-of-4-pin limits.
6. **Separate print temperature from TDS material limits:** Slicer presets (e.g., Kobra X stock PETG `75 °C` bed or ABS/ASA `205 °C` nozzle) can conflict with the material's own Technical Data Sheet (TDS) and cannot be carried across different SKUs or Shore grades.
7. **Distinguish nominal dimensions from tolerances:** Parenthesized drawing values (e.g., J1506 `(19.10)`), untoleranced proprietary screw/wire catalogs, and nominal connector housings (`5.9 × 1.2 × 4.6 mm`) must never be treated as worst-case bounds without explicit tolerance or lot measurement.
8. **No spec transfer across motor revisions:** Mosrac J1506 shares mechanical family lineage with bare DQ1508 (`A17015`), but uses different STEP part revisions and incompatible current/speed ratings; never claim matched internals, transfer DQ1508 specs to J1506, or claim operational safety.

---

## Validation & Source Hygiene

- Run `python3 hands/hand20/docs/evidence/research/check.py` (read-only, standard library only) to verify Markdown headings, relative links, absence of naked URLs in prose, portability (no local machine paths or internal metadata), and CSV schema integrity.
- Original vendor PDFs and archives are **not** redistributed in this repository; each CSV row records the public URL, printed page/section locator, document revision, access date, SHA-256 hash (where deterministically fetched), and verification status.
