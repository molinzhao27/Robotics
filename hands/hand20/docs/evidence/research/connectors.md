# Hirose DF57 / DF57H / DF57AH Connector Reference

**Verified date:** `2026-12-30` | **Source register:** [sources/connectors.csv](sources/connectors.csv) | **Related:** [loom.md](loom.md), [hardware-decisions.md](../../hardware-decisions.md)

> [!IMPORTANT]
> Ratings below are manufacturer component specifications measured under standard free-air test conditions. They do **not** approve an enclosed-palm harness, validate J1506 motor pinout, or certify a `1.2 mm` PCB stackup without reflow/warpage verification.

---

## 1. Key Engineering Decisions & Corrections

1. **Stencil thickness vs. PCB approval (legacy `1.0 mm` note resolved carefully):** The current header 2D drawing [EDC-343906-21-04 Rev 0][S02] (p. 1) specifies **`RECOMMENDED METAL MASK (FREE) THICKNESS : 0.1 mm`** (`100%` aperture ratio in [Dec 2026 Catalog][S01] p. 9) and states **no `1.0 mm` PCB thickness limit** (legacy 2014/2018 catalogs [S19], [S20] p. 4 printed `(Thickness: 1.0mm)` under the land pattern). **Do not conflate a stencil callout with PCB approval:** the absence of a `1.0 mm` limit removes that legacy conflict, but using a `1.2 mm` FR-4 interposer still requires meeting Hirose's **`≤ 0.02 mm` board warpage** across the connector span and verifying the lead-temperature reflow profile (`250 °C max ≤ 10 s`, `≥ 220 °C ≤ 60 s`, `2` cycles max) ([S01] p. 9, [S02] p. 2).
2. **UL/C-UL operating temperature cap is `+75 °C` (not `+85 °C`), including current rise:** All three official spec sheets ([ELC-343906-21-01][S03], [ELC4-343901-00][S05], [ELC-387994-00-01][S07] p. 1) cap UL/C-UL operation at **`−35 °C to +75 °C` (including current self-heating)** versus `−35 °C to +85 °C` Hirose general rating. Inside a closed PETG palm near 20 motors, `+75 °C` is a primary thermal constraint.
3. **UL/C-UL voltage conflict — `29 V AC/DC` governs:** Header spec [S03] p. 1, [Catalog][S01] p. 2, and [UL Report E52653][S18] p. 6 rate 1.2 mm pitch at **`29 V AC/DC`** (UL/C-UL), whereas socket specs [S05] and [S07] print `50 V AC/DC` in their UL box. Treat **`29 V AC/DC`** as binding for the mated pair—leaving tight margin above a `24 V` nominal bus under motor backdrive/regeneration transients.
4. **Assumed nominal vs. toleranced loose-socket threading bounds:**
   - `DF57H-4S-1.2C` ([EDC3-343901-00][S04] p. 1): **`5.9 ±0.15 × 4.6 ±0.2 × 1.2 ±0.15 mm`** → worst-case max **`6.05 × 4.80 × 1.35 mm`**.
   - `DF57AH-4S-1.2C` ([EDC-387994-00-01][S06] p. 1): **`5.9 ±0.15 × 4.6 ±0.2 × 1.4 ±0.15 mm`** → worst-case max **`6.05 × 4.80 × 1.55 mm`**.
   - Nominal `5.9 × 1.2 × 4.6 mm` (or conflated `5.9 × 1.6 mm` mated height) omits both housing tolerances and the straight rear wire exit behind the `4.80 mm` body.
5. **No factory pre-crimped leads & hand-tool constraints:** Hirose lists `Cable Assembly: No` ([S21]). In the [current DF57 catalog][S01] (p. 7 Note 2), hand tool `HT305/DF57-2830HC` (`CL0902-4635-0-00`) is approved **only** for `DF57-2830SCF` with `UL1571` thin wire (`28–30 AWG`), and no hand tool is listed for `DF57-2628SCF(41)`. Plan for press-applicator (`AP105`) contract harnessing.
6. **Current rating must not be extrapolated:** Individual contact sheets rate up to `2.5 A` (`2830SCF` 28 AWG [S09]) or `3.0 A` (`2628SCF` 26 AWG [S11]), but in a **4-position** housing Hirose and UL derate **all** 4-pos circuits to **`1.5 A/pin`** (`26` or `28 AWG`; `1.0 A` @ 30 AWG, `0.8 A` @ 32 AWG, `0.5 A` @ 34 AWG; [S01] p. 2, [S18] p. 6). Even though HAND20 uses 2 power + 2 RS485 pins per connector, Hirose publishes no higher rating for 2-active-of-4 pins, and UL's `+15.3–16.0 °C` rise test ([S18] p. 8) was performed in free air—not on five headers at `8.0 mm` pitch inside an enclosed palm.

---

## 2. Series & Part Compatibility Matrix

| Role | Part No. & HRS Code | Current Docs & Revisions | Key Verified Specs & Compatibility |
|---|---|---|---|
| **Legacy `DF57` (avoid)** | `DF57-*P-1.2V` / `*S-1.2C` | Legacy [S19], [S20] p. 8; omitted from [S01] | No insert guide key; legacy header cannot mate with `DF57H` socket. |
| **Header** | `DF57H-4P-1.2V(21)` (`CL0666-0106-2-21`) | [EDC-343906-21-04][S02] Rev 0 (`2023-11-20`); [ELC-343906-21-01][S03] Rev 2 (`2020-02-20`) | Tin `1 µm` min over `0.5 µm` Ni on brass, black LCP (`(51)` is gold—do not mix plating). Body `6.5 ±0.3 × 4.35 ref × 1.4 ±0.15 mm` (max `6.80 × 4.35 × 1.55 mm`). Mates with both `DF57H` and `DF57AH` sockets. |
| **Socket Option A (Slim)** | `DF57H-4S-1.2C` (`CL0666-0101-9-00`) | [EDC3-343901-00][S04] Rev 0 (`2012-03-19`); [ELC4-343901-00][S05] Rev 1 (`2014-06-13`) | `28–34 AWG` (`DF57-2830SCF` / `3234SCF`). Loose `1.2 ±0.15 mm`; mated `1.4 mm` nom (`~1.55 mm` max). White PBT (un-suffixed). |
| **Socket Option B (Baseline)** | `DF57AH-4S-1.2C` (`CL0666-0113-0-00`) | [EDC-387994-00-01][S06] Rev 0 (`2019-05-27`); [ELC-387994-00-01][S07] Rev 3 (`2022-06-16`) | `26–28 AWG` (`DF57-2628SCF(41)`). Loose `1.4 ±0.15 mm`; mated `1.6 mm` nom (`~1.75 mm` max). Black PBT. **Never mix Option A/B contacts and housings.** |
| **Contact Option A** | `DF57-2830SCF` (`CL0666-0001-4-00`) | [EDC3-322918-00][S08] Rev 2; [ELC-322918-00-00][S09] Rev 3; [ETAD-H1041-00][S14] Rev 1 | Tin `1 µm` min, phosphor bronze. `28–30 AWG`, jacket `Ø0.50–0.63 mm`. Crimp tensile `≥ 16 N` (28 AWG), `≥ 8 N` (30 AWG). |
| **Contact Option B** | `DF57-2628SCF(41)` (`CL0666-0013-3-41`) | [EDC3-332439-02][S10] Rev 0; [ELC4-332439-02][S11] Rev 0; [Crimp Table Ver.2][S15] | Tin `1 µm` min, phosphor bronze. `26–28 AWG`, jacket `Ø0.88 mm` max (exceeds Slim `0.80 mm` tail limit). Tensile `≥ 12 N` (26 AWG), `≥ 10 N` (28 AWG). Note clerical typo `CL666-0003-3-41` on [S10] reel label. |

---

## 3. Land Pattern, Crimp Qualification & Service Rules

- **Land pattern ([EDC-343906-21-04][S02] p. 1):** Signal pads `0.6 +0.05/0 × 0.85 +0.05/0 mm` (`1.2 ±0.05` pitch, `3.6 ±0.05` span); hold-downs `0.7 +0.05/0 × 0.8 ±0.05 mm` (`3.75 ±0.05` Y-pitch); overall span `6.60 × 4.60 mm`; no-conductor keepout `4.9 min × (1.5) mm` under body (keep `F.Cu` clear rather than relying on resist).
- **Qualified wire vs. robotic flex wire:** Hirose crimp tables ([S14], [S15]) qualify only 7-strand tin-plated soft copper hook-up wires (`7/0.127 mm` UL1571/UL3767 for `2830SCF`; `7/0.16 mm` UL3302 for `2628SCF`, while [S01] p. 7 lists UL3610/UL1061). Strip length is `1.0–1.4 mm` ([ETAD-H0404-00][S16] p. 1). Hirose prohibits solid wire, polyester-thread wires, overcoated wire, and double-crimping two wires in one terminal ([S01] p. 8). Any fine-strand robotic wire requires custom crimp-height and pull-force qualification.
- **Mating, durability & extraction ([ETAD-H0652][S12], [ETAD-H0421-00][S13], [ETAD-H0249][S17]):**
  - Seat **cable side first** at a slight angle, then press the center of the lever; unmate by lifting the **inboard lever center** straight up—never pull by wires, never mate/unmate energized ([S18] p. 8), and never mate an unmounted header ([S01] p. 9).
  - Durability: **`30` mating cycles** (`10 mΩ max` initial, `20 mΩ max` post-test; `24.0 N max` insertion, `1.2 N min` extraction; [S03] p. 1).
  - **Never reuse a housing after contact extraction** with `DF-C-PO(B)` ([S13] p. 4, [S17] p. 1).

---

## 4. Direct Practical Checks & Known Access Notes

1. **Cold-fit threading & lever access coupon:** Thread a real `DF57H-4S-1.2C` with 4 crimped `28 AWG` leads through the tightest palm slot (including straight wire exit behind `4.80 mm` body) and verify inboard lever unlatching at `8.0 mm` header pitch without side-loading the swing-lock.
2. **Crimp & 4-wire resistance qualification:** For any non-7-strand wire, verify [ETAD-H0404-00][S16] crimp geometry, `≥ 16 N` pull strength (`28 AWG`), and 4-wire contact resistance before and after `30` mating cycles.
3. **Enclosed-palm thermal soak:** After J1506 supply current is measured, run all 5 lanes under worst-case load inside the closed palm and verify `T_connector ≤ 75 °C` and transient voltage `< 29 V`.
4. **Source access notes:** Hirose `/product/download/?...` endpoints redirect to `/product/download?...` (trailing slash stripped) and require standard browser `User-Agent` and `Referer` headers; Hirose general guideline `ETAD-H1023` ([S24]) is not exposed on the public DF57 API; distributor pricing/stock for `HT305/DF57-2830HC` ([S25]) is search-summary only.

[S01]: https://www.hirose.com/product/download/?distributor=mouser&type=catalogue&lang=en&num=DF57AH-6S-1.2C
[S02]: https://www.hirose.com/product/download/?distributor=all&type=2d&lang=en&num=DF57H-4P-1.2V(21)
[S03]: https://www.hirose.com/product/download/?distributor=all&type=specSheet&lang=en&num=DF57H-4P-1.2V(21)
[S04]: https://www.hirose.com/product/download/?distributor=all&type=2d&lang=en&num=DF57H-4S-1.2C
[S05]: https://www.hirose.com/product/download/?distributor=all&type=specSheet&lang=en&num=DF57H-4S-1.2C
[S06]: https://www.hirose.com/product/download/?distributor=all&type=2d&lang=en&num=DF57AH-4S-1.2C
[S07]: https://www.hirose.com/product/download/?distributor=all&type=specSheet&lang=en&num=DF57AH-4S-1.2C
[S08]: https://www.hirose.com/product/download/?distributor=all&type=2d&lang=en&num=CL0666-0001-4-00
[S09]: https://www.hirose.com/product/download/?distributor=all&type=specSheet&lang=en&num=DF57-2830SCF
[S10]: https://www.hirose.com/product/download/?distributor=all&type=2d&lang=en&num=CL0666-0013-3-41
[S11]: https://www.hirose.com/product/download/?distributor=all&type=specSheet&lang=en&num=DF57-2628SCF(41)
[S12]: https://www.hirose.com/api/v1/products/CL0666-0106-2-21/documents/items/020975fc-891a-4576-84be-b22c50713b55/content?lang=EN
[S13]: https://www.hirose.com/api/v1/products/CL0666-0106-2-21/documents/harness_procedure/content?lang=EN
[S14]: https://www.hirose.com/api/v1/products/CL0666-0001-4-00/documents/items/def1ccdc-703d-4692-aead-6009242a6229/content?lang=EN
[S15]: https://www.hirose.com/api/v1/products/CL0666-0013-3-41/documents/items/d43c98df-43cf-4391-a7e6-8393709ea82e/content?lang=EN
[S16]: https://www.hirose.com/api/v1/products/CL0666-0001-4-00/documents/items/8dbe8922-08e3-4cea-887e-39a95d2602e9/content?lang=EN
[S17]: https://www.hirose.com/api/v1/products/CL0666-0001-4-00/documents/items/7695ac81-93b4-4ede-9af9-d084f463c2ce/content?lang=EN
[S18]: https://www.hirose.com/api/v1/products/CL0666-0106-2-21/documents/certification_ul_cul/content
[S19]: https://www.farnell.com/datasheets/3047263.pdf
[S20]: https://media.digikey.com/pdf/Data%20Sheets/Hirose%20PDFs/DF57_catalog.pdf
[S21]: https://www.hirose.com/en/product/p/CL0666-0106-2-21
[S24]: https://www.hirose.com/en/product/series/DF57
[S25]: https://www.digikey.com
