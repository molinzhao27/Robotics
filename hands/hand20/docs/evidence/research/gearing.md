# Miter Gearing, Bearings, Bushings & Shims Reference

**Verified date:** `2026-12-30` | **Source register:** [sources/gearing.csv](sources/gearing.csv) | **Related:** [motor.md](motor.md), [tendons.md](tendons.md)

> [!IMPORTANT]
> **Assumed `0.55 N·m` load cap (`0.90 N·m` peak) is unqualified.** Stocked `m0.5 z20` miter gears in surveyed catalogs are unhardened and far below `0.55 N·m`; single-row `MR106` bearings have no published moment rating and approach or exceed static capacity `C_0r` under cantilevered peak load. No gear, bearing, or shim has been tested here.

---

## 1. Key Findings

1. **Custom manufacture required for `m0.5 z20` hardened miter pair:** Across surveyed stock gear catalogs ([KG Stock Gears][SRC-02], [KHK][SRC-07], [SDP-SI][SRC-11]), no stocked hardened-steel `m0.5 z20` miter gear was found. Stocked `m0.5 z20` parts are unhardened (`S45C`, MIM `SUS304L`, brass, or POM), have a `Ø3` bore (vs `Ø6` pinion journal / `Ø5.6` shaft), `11 mm` mounting distance (vs `5.85 / 6.40 mm` Contour envelope), and full 360° rings (vs 7–8 tooth sector). Reboring `Ø3` to `Ø5.6–6.0` leaves only `1.0–1.2 mm` radial hub wall and cannot fix mounting distance or strength ([KG KG3001][SRC-01], [KHK miter-tech][SRC-06]).
2. **Stocked `m0.5 z20` ratings vs. `0.55 N·m`:** KG unhardened `S45C` `M50S 20-1103` (`b = 2.5 mm`, [SRC-02] p. 376) is rated for only **`~0.14–0.15 N·m`** continuous JGMA bending (`1.5 W @ 100 rpm`, `15.5 W @ 1000 rpm`) with **no surface durability rating**. Even KHK's 2×-larger `m1.0 z20` `SM1-20` (`b = 5 mm`, [SRC-08]) rates only `0.89 N·m` bending and `0.084 N·m` unhardened / `0.37 N·m` hardened surface durability (in `100 cSt @ 50 °C` oil bath—not open grease). Full ISO 10300 / AGMA 2003 bending, pitting, and scuffing analysis is required for custom hardened steel.
3. **Bevel axial thrust & floating `MR106` outer ring:** For `m0.5 z20`, `α = 20°`, `δ = 45°`, `b = 2.3 mm` (`r_m = 4.187 mm`), mesh loads are:
   - Tangential `F_t`: **`131.4 N`** @ `0.55 N·m` (**`215.0 N`** @ `0.90 N·m`).
   - Radial `F_r` = Axial thrust `F_a` (pushing both gears away from apex): **`33.8 N`** @ `0.55 N·m` (**`55.3 N`** @ `0.90 N·m`).
   - Resultant radial `F_rad = √(F_t² + F_r²)`: **`135.7 N`** @ `0.55 N·m` (**`222.0 N`** @ `0.90 N·m`), before overhang amplification.
   - **Hazard:** A sliding `Ø10 H6` outer ring with no rear housing lip cannot react `33.8–55.3 N` axial thrust—dumping it directly into the unrated J1506 motor bearing.
4. **Stocked `Ø3 × Ø4.5` plain bushings start at `3.0 mm` width:** [SKF `PCM 030403 E/VB055`][SRC-10] (printed p. 33 / PDF p. 34), `GGB 0303 DU`, and `igus GSM-0304-03` have **`3.0 mm` minimum width**; `1.2 mm` and `2.2 mm` lengths are custom/modified.
5. **DIN 988 shim tolerance vs. `0.02–0.04 mm` backlash goal:** Normal backlash shifts with single-gear axial error as `Δj_n ≈ 0.484 · ΔA` (both gears `0.967 · ΔA`; [KHK miter-tech][SRC-06] p. 5). A standard `DIN 988` `3 × 6 × 0.20 mm` shim has **`0.16–0.20 mm` (`−0.04/0`)** thickness tolerance ([SRC-13]), shifting backlash by `~0.019 mm` from shim tolerance alone—consuming nearly the entire `0.02–0.04 mm` band.

---

## 2. Stocked Miter Gear & Bearing Reference Tables

### Miter Gear Benchmarks (90°, 1:1, 20° PA, Straight Teeth)

| Source / Code | Mod / `z` | Material / Hardness | `d` / `b` / `A` (mm) | Bore / Hub | Published Rating & Basis |
|---|---|---|---|---|---|
| [KG `M50S 20-1103`][SRC-02] | `m0.5 / 20` | `S45C`, unhardened | `10 / 2.5 / 11.0` | `Ø3 H8` / `Ø8` | `~0.143–0.148 N·m` JGMA bending (`100–1000 rpm`); surface durability unrated. |
| [KG `M50SUM 20*1103`][SRC-04] | `m0.5 / 20` | MIM `SUS304L`, unhardened | `10 / 2.5 / 11.0` | `Ø3 H8` / `Ø8` | `~0.048–0.053 N·m` JGMA bending; surface durability unrated. |
| [KHK `DM0.5-20`][SRC-07] | `m0.5 / 20` | Duracon POM | `10 / 2.5 / 11.0` | `Ø3` / `Ø8` | `0.082 N·m` Lewis bending (`0–0.30 mm` backlash). |
| [KHK `SM1-20`][SRC-08] (benchmark) | `m1.0 / 20` | `S45C` (2× too large) | `20 / 5.0 / 20.0` | `Ø6 H7` / `Ø16` | `0.89 N·m` bend; `0.084` unhard. / `0.37 N·m` hard. surface (`100 cSt` oil, `>10⁷` cyc). |
| [KG `M1.5S 20-2810H`][SRC-05] (benchmark) | `m1.5 / 20` | `S45C`, HRC 47–53 (3× too large) | `30 / 6.8 / 28.0` | `Ø10 H8` / `Ø24` | Smallest stocked induction-hardened straight miter in KG catalog. |

### Pinion Bearing Ratings (`6 × 10 × 2.5` Open / `6 × 10 × 3.0` ZZ)

| Designation | Material / Shield | Dynamic `C_r` (N) | Static `C_0r` (N) | Moment Rating | Key Constraints |
|---|---|---:|---:|---|---|
| [NSK `MR 106` / `MR 106 ZZ1`][SRC-09] (E126h p. 18) | Chrome steel `SUJ2`, Open (`2.5`) / ZZ (`3.0`) | `495` | `218` | **Not published** | At `0.55 N·m` w/ `~3 mm` overhang (`P_0 ≈ 165–176 N`), `f_s ≈ 1.24–1.32` (`< 1.5` NSK precision guideline, p. 9). At `0.90 N·m` peak (`P_0 ≈ 265–290 N > C_0r`), **brinelling risk (`f_s < 0.85`)**. |
| [NMB `DDL-1060` / `ZZ`][SRC-12] *(404; search-index only)* | 440C-eq. stainless, Open / ZZ | `457` | `194` | **Not published** | Lower `C_0r` (`194 N`); **recheck against live NMB PDF catalog** before design reliance. |

- **Internal clearance & axial end play ([NSK E126h][SRC-09] Table 7.6, p. 13):** Standard `MC3` radial clearance (`5–10 µm`) yields `~0.05–0.10 mm` unpreloaded axial end float—exceeding the `±0.02 mm` single-gear axial stackup budget for `0.02–0.04 mm` backlash unless axially located/preloaded.
- **Housing fit & contamination:** [NSK E126h][SRC-09] Table 7.2 (p. 12) notes stationary loose-fit outer rings are *"usually bonded"* when axial location is required. An open `2.5 mm` `MR106` adjacent to greased miter teeth is exposed to wear debris.

---

## 3. Direct Engineering Checks Before Detailing

1. **Resolve pinion axial thrust path & `f_s`:** Either add a rear housing lip / retaining ring / qualified retaining compound on the `MR106` outer ring, or obtain verified J1506 axial/radial bearing ratings. Compute exact 2-bearing span reactions; if `P_0 > C_0r / 1.5` (`145 N` NSK), cap torque or step up bearing size (e.g., `MR126` `C_0r = 292 N` or `686A` `C_0r = 440 N`, [SRC-09] p. 18).
2. **Custom gear qualification:** Run full ISO 10300 / AGMA 2003 bending + pitting + scuffing calculations for custom `m0.5 z20 b=2.3` hardened steel under boundary grease lubrication and reversing loads; include material, case depth, tooth finish, runout, and sector geometry in vendor RFQs.
3. **Shims, bushings & pins:** Replace single nominal `0.20 mm` `DIN 988` shims with selective precision-ground shims (`±0.005 mm` steps) and check thrust-washer PV wear under `33.8–55.3 N` axial load. Reconcile cheek bushing (`3.0 mm` stocked vs custom `1.2/2.2 mm`), torque dowel (`Ø1.5` vs `Ø2` + `7075-T6` hub bearing stress), and journal pin (`M2` tail stress concentration) before freezing tolerances.
4. **Source recheck notes:** `shop.sdp-si.com` ([SRC-11]) is Cloudflare-gated and `product.minebeamitsumi.com/.../DDL-1060.html` ([SRC-12]) returned HTTP 404—verify both against official distributor/manufacturer PDF catalogs if selected.

[SRC-01]: https://www.kggear.co.jp/wp-content/uploads/KG3001_web_0009.pdf
[SRC-02]: https://www.kggear.co.jp/en/wp-content/uploads/2017/11/MiterGears_Straight_C45_KG2003_KGSTOCKGEARS.pdf
[SRC-04]: https://www.kggear.co.jp/en/wp-content/uploads/2017/11/MiterGears_Straight_MIM_SUS_KG2003_KGSTOCKGEARS.pdf
[SRC-05]: https://www.kggear.co.jp/en/wp-content/uploads/2017/11/MiterGears_Straight_C45_Hardened_KG2003_KGSTOCKGEARS.pdf
[SRC-06]: https://khkgears.net/pdf/miter-tech.pdf
[SRC-07]: https://khkgears.net/pdf/dm.pdf
[SRC-08]: https://khkgears.net/pdf/sm.pdf
[SRC-09]: https://www.nsk.com/content/dam/nsk/common/catalogs/ctrgPdf/bearings/e126h.pdf
[SRC-10]: https://cdn.skfmediahub.skf.com/api/public/0901d19680090e01/pdf_preview_medium/0901d19680090e01_pdf_preview_medium.pdf
[SRC-11]: https://shop.sdp-si.com/catalog/product/?id=A_1C_4MYK05020
[SRC-12]: https://product.minebeamitsumi.com/en/product/search/bearing/rollerbearing/detail/DDL-1060.html
[SRC-13]: https://www.westfieldfasteners.co.uk/
