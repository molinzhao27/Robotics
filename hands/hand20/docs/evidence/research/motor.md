# Mosrac J1506 Actuator Reference

**Verified date:** `2026-12-30` | **Source register:** [sources/motor.csv](sources/motor.csv) | **Unsent questionnaire:** [motor-supplier-questions.md](motor-supplier-questions.md) | **Baseline evidence:** [actuator.md](../actuator.md), [actuator-evidence.json](../../../config/actuator-evidence.json)

> [!IMPORTANT]
> No sample has been measured. No manufacturing, procurement, or power-on safety assurance is established. Bare **DQ1508** specifications must **never** be transferred to **J1506**, and matched internals are **not** claimed.

---

## 1. Key Findings Beyond `actuator.md`

1. **Public documentation ceiling (checked sources only):** Across [Mosrac EN][S07], [Mosrac CN][S08], both XML sitemaps ([S20]), the 76-page [Frameless Motor & Encoder Selection Manual][S14], the [Hollow Integrated Servo Robot Joint Module Catalogue][S15], the [Cycloidal Bearing Reducer brochure][S16], sibling dexterous-hand extracts (`K1406`, `BS14`), and English/Chinese web searches checked `2026-12-30`, **no public RS485 protocol manual, register map, SDK, electrical datasheet, bearing load table, or thermal derating curve was found for J1506.**
2. **Honest lineage vs. difference between J1506 and DQ1508 (`S05`, `S10`, `S13`):**
   - Outline drawings [J01506-00000 V1.0][S01] (`2026-11-28`) and [DQ1508-00000 V1.0][S10] (`2026-11-12`) were authored 16 days apart by the same draftsman.
   - Decoding the ISO-10303-21 `PRODUCT` entities inside the live [J1506 STEP archive][S05] (`2026-12-02`, byte-identical on EN and CN) versus the [bare DQ1508 STEP archive][S13] (`2026-11-12`) shows that J1506 is **not** an unmodified standalone DQ1508:
     - **Bare DQ1508 STEP:** `前端盖 A17015000QDG-Y2611`, `转轴 A170150000ZZ-Y2611`, `后盖 A170130000HG-Y2611`.
     - **J1506 STEP:** Top assembly `DQ1508电机带减速器外形图` ("DQ1508 motor with reducer outline") combines revised part numbers (`A17015000QDG-Y2613`, `A170150000ZZ-Y2613`, `A170150000HG-Y2620`) with cycloidal reducer subassembly `CD-1606-100-2(1)` (`1-输出法兰`, `2-外壳`, `3-填球块` [ball-filling plug], `7-偏心轴` [eccentric shaft], `13-输入法兰`).
   - **Why internals cannot be assumed matched:** Although both share `A17015` family lineage and a Ø16 OD drawing envelope, J1506 uses different part revisions and carries incompatible published electrical/speed ratings (`1.5 A` rated and `20,000` motor rpm at `200 rpm` output × `100:1`, versus bare DQ1508 `0.72 A` rated and `18,000 rpm` no-load). Bare DQ1508 specs (`14-bit` magnetic encoder, `12–36 V`, `0.72 A` / `2 A` stall, `8.4 W`) **do not apply to J1506**.
3. **Additional verified callouts on `J01506-00000 V1.0` (`S01`, `S05`):**
   - **Housing material:** Title block specifies **`SUS304`** (austenitic stainless steel), relevant to thermal conduction, mass distribution, and stainless-on-stainless `M1.6` thread galling risk.
   - **Integral bearing hint (still unrated):** STEP subassembly `CD-1606-100-2(1)` includes `3-填球块.stp` (ball-filling plug), indicating an integral ball-bearing raceway in the reducer housing, but **zero** radial, axial, or overturning load limits are published.
   - **EN/CN byte identity:** EN and CN URLs serve byte-identical J1506 drawing PDFs (`0a5d1894...`) and STEP ZIPs (`6213b7c5...`). Both catalog extracts ([S03], [S04]) are single-page extracts stamped printed page `8` (same template reused on `K14`, `BS14`, `DQ15`).

---

## 2. Specification Verification Matrix (J1506 Only)

| Parameter | Status | Authoritative J1506 Evidence | Open Gaps / Decision Impact |
|---|---|---|---|
| **Communications** | Physical layer only | `RS485` listed on [J01506-00000 V1.0][S01] and [EN catalog extract][S03]. | No framing, baud rate, protocol (Modbus vs proprietary), addressing, CRC, turnaround time, or confirmation of an integrated servo driver. |
| **Control modes & telemetry** | Unpublished | None for J1506 (larger Mosrac `P`-series CAN2.0A specs in [S15] are non-transferable). | No mode list (position/velocity/torque/limit), telemetry fields, bus rate with 4 axes, or watchdog/fault behavior. |
| **Encoder** | Unpublished | None for J1506 (`0.7 arcmin` accuracy on [S01] does not establish encoder bits; bare DQ1508 14-bit spec is non-transferable). | Type, resolution, motor- vs output-side location, and power-off absolute retention/homing unknown. |
| **Rear contacts & polarity** | Labels only | [S01] rear view shows 2 rows of 4 circles: upper L→R green `485−`, yellow `485+`, black `power−`, red `power+`; lower row reversed. | Contact type (pad/pin/connector), pitch, whether rows are internally shorted for daisy-chain pass-through, pass-through ampacity, internal termination/bias, and wire exit height are unpublished. |
| **Voltage & current** | Ambiguous | `24 VDC`, `1.5 A` rated ([S01], [S03]). | Voltage min/max, regen clamp limit, idle draw, peak/stall current, and whether `1.5 A` is **DC bus** or **motor phase** current are unpublished. Do not extrapolate bus ampacity from `1.5 A`. |
| **Torque, speed & duty** | Separate table values | Rated `0.35 N·m`, `150 rpm`; instantaneous `0.9 N·m`; max speed `200 rpm` ([S01], [S03]). | No speed–torque curve, no duration limit for `0.9 N·m`, no confirmation of simultaneous `0.35 N·m @ 150 rpm`, and no duty/thermal derating. |
| **Bearing & moment load** | Unpublished | `3-填球块.stp` in [S05] and `SUS304` in [S01]. | Zero radial, axial, or overturning-moment ratings or reference plane. Critical gate for cantilevered finger spread joints (`~0.32–0.54 N·m` under 2–3 N tip load). |
| **Backdrive** | Unpublished | `Gear Ratio: 100`, `Brake: No` ([S01]). | High-ratio cycloidal stages may have high breakaway torque or self-lock; neither ratio nor lack of brake proves safe passive backdriving. |
| **Threads & tolerances** | Partially toleranced | Output: `5 × M1.6 × 0.35`, `2.2 MAX` depth (STEP holes break through into reducer). Stator ears: `4 × M1.6` through (`1.50 mm` thick). Toleranced: body `Ø16 +0/−0.01`, flange `Ø13.40 +0/−0.005`, projection `0.1 +0.005/−0.040`, front `5 +0/−0.07`, shoulder-to-seam `14.8 ±0.1`, output PCD `Ø10.20 ±0.01`, ear PCD `Ø19.2 ±0.01`. | Untoleranced/reference: overall length `(19.10)`, square `(16)`, ear thickness `1.50`, ear station `7.20`, min usable output thread depth, runout, zero-clocking angle, and `SUS304` tightening torque limit. |

---

## 3. Vendor Documentation Errata & Inaccessible Links

- **Nominal OD/length contradiction:** Web headings ([S07], [S08]) state `15 × 6`, tables state `16 × 19` and overall height `19.1`, and [S08] lists `L1 = 5 mm` core height. Drawing [J01506-00000 V1.0][S01] governs envelope (`Ø16 +0/−0.01`, `(19.10)` reference length).
- **Catalog typos:** Both [EN][S03] and [CN][S04] 1-page extracts misprint `2.2AMX` instead of `2.2MAX` (correct on [S01]). Sibling DQ15 EN catalog ([S11]) shifts four table rows and prints `0.000145 kg·cm²` vs drawing `0.000145 kg·m²` ([S10])—treat Mosrac catalog tables as secondary to drawings and physical measurements.
- **Inaccessible / redirected vendor URLs (recheck if needed):** `mosracmotor.cn` ([S21]) fails HTTPS TLS verification (expired certificate); `mosrac.cn/support/downloads/` ([S22]) redirects to `/public/errpage/404.html`.

---

## 4. Direct Practical Checks (Before Tooling, Metal Roots, or Power)

1. **Written supplier confirmation:** Send the reviewed bilingual questions in [motor-supplier-questions.md](motor-supplier-questions.md) to confirm shipping part number/revision, RS485 protocol manual, integrated driver, `1.5 A` definition, rear contact geometry, and bearing overturning-moment limits.
2. **Incoming mechanical audit (on 2–4 samples):** Measure overall length, flange projection, runout, ear thickness/station, zero clocking, and **usable full-thread depth** in all five `M1.6` output holes with a depth gauge before tapping or machining metal roots (never allow a screw to exceed `2.20 mm` penetration).
3. **Unpowered & electrical bench checks:** Before connecting to any hand board, verify rear contact continuity/pass-through and polarity on a bench supply with current limit; measure idle/loaded DC current, backdrive breakaway/running torque in both directions (power off and torque disabled), and case temperature rise in an unventilated enclosure.

[S01]: https://www.mosrac.com/uploads/pdf/mosrac-j1506-motor-catalog.pdf
[S03]: https://www.mosrac.com/uploads/pdf/lists/mosrac-j15-module-motor-catalog.pdf
[S04]: https://www.mosrac.cn/uploads/pdf/lists/j15-module-motor-catalog.pdf
[S05]: https://www.mosrac.com/uploads/pdf/mosrac-j1506-motor-catalog.zip
[S07]: https://www.mosrac.com/products/dexterous-hand-modules/j15-series-cycloidal-module.html
[S08]: https://www.mosrac.cn/products/cycloidal-module/J15-series-module.html
[S10]: https://www.mosrac.com/uploads/pdf/mosrac-dq1508-motor-catalog.pdf
[S11]: https://www.mosrac.com/uploads/pdf/lists/mosrac-dq15-pmsm-motor-catalog.pdf
[S13]: https://www.mosrac.com/uploads/pdf/mosrac-dq1508-motor-catalog.zip
[S14]: https://www.mosrac.com/uploads/pdf/torque-motors-brochure.pdf
[S15]: https://www.mosrac.com/uploads/pic/product/module/mosrac-integrated-servo-robot-joint-module-catalogue.pdf
[S16]: https://www.mosrac.cn/uploads/pdf/j-motor-catalog.pdf
[S20]: https://www.mosrac.com/sitemap.xml
[S21]: https://www.mosracmotor.cn/
[S22]: https://www.mosrac.cn/support/downloads/
