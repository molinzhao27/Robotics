# Fasteners, Tolerances & Micro-Tooling Reference

**Verified date:** `2026-12-30` | **Source register:** [sources/fasteners.csv](sources/fasteners.csv) | **Related:** [motor.md](motor.md), [hardware-decisions.md](../../hardware-decisions.md)

> [!IMPORTANT]
> **Critical mechanical distinctions:**
> 1. **Maximum tightening torque is NOT fastener strength:** NBK's `0.10 N·m` (plain `SNZCXS-M1.6`) and `0.05 N·m` (`-ALK` nylon patch) are maximum assembly tightening torques limited by the shallow T4 recess / head / patch—not tensile proof load, not fatigue strength, and not guaranteed preload.
> 2. **The sum of screw tightening torques is NOT transmissible joint torque:** Five screws tightened to `0.10 N·m` do **not** sum to `0.50 N·m` (or any fixed `1.2 N·m`) of joint holding capacity. Friction slip torque is `T_slip = n · μ · F_p · r_pcd` where `F_p = T / (K · d)` (`r_pcd = 5.10 mm` for J1506). Because torque coefficient `K` varies widely in unlubricated stainless-on-stainless (`SUSXM7` in `SUS304`, galling risk) and interface friction `μ` is unmeasured, rotor slip torque must be measured on hardware, not inferred from tightening torque.
> 3. **Do not infer ISO 4762 / ISO 4759-1 tolerances onto untoleranced proprietary low-head catalogs.**

---

## 1. Key Findings & Catalog Survey Scope

1. **M1.6 × 0.35 ultra-low head (`Ø2.4 × 0.5 mm`, T4):** Across the surveyed catalogs ([MISUMI][F03], [Azuma Neji][F08], [Accu][F17], [SAIMA / Wilco][F18]), ultra-low lines start at `M2` (`Ø4.0 × 0.5` or `1.1 mm`); only [NBK `SNZCXS-M1.6`][F11] was found at `M1.6` (note: NBK pages returned HTTP 403 and require direct vendor datasheet confirmation). Do **not** substitute nylon-patch `-ALK` (`0.05 N·m` max tightening torque, single-sided patch for `L < 4 mm`) on rotor joints where tightening torque budget is halved and prevailing torque obscures preload.
2. **Baseline 22 unresolved M2 positions (`M2×6` [6], `M2×14` [6], `M2×16` [10]; required `≤ Ø3.8 × 1.1`, `1.3 hex`, full thread):** No exact off-the-shelf match was found in the surveyed US, EU, and JP catalogs ([MISUMI][F01], [Azuma Neji][F06], [NBK][F12], [Accu][F17], `DIN 7984` / `ISO 7380-1` start at `M3`).
   - Closest verified catalog part across all three lengths: **Azuma Neji [`EH0206` / `EH0214` / `EH0216`][F06]** (`SCM435` black oxide, `k = 1.1 mm`, `1.3 hex`), which exceeds only head diameter (`dk = 4.0 mm` vs `≤ 3.8 mm`, `+0.1 mm` radial). Stainless `SEH` ([F07]) stops at `L = 12`.
   - Closest ISO-toleranced stainless option across all three lengths: **[ISO 14580:2011][F15]** (`A2/A4`, `dk = 3.62–3.80 mm`, `T6`), which exceeds head height (`k = 1.41–1.55 mm`, `+0.45 mm`) and changes drive to `T6`.
   - For the 6 `M2×6` positions only, [NBK `SSHS-M2-6-SD`][F12] (`Ø3.2 × 1.1`, `1.3 hex`, `SUSXM7`) fits nominally with reduced bearing area on PETG (`0.45 mm`/side over `Ø2.3` hole).
3. **Thumb `CBSST2-5` (`M2 × 5`, stainless, `≤ Ø3.8 × 1.3`, `1.3 hex`) has a verified PDF second source:** [MISUMI `CBSST2-5`][F02] (`1.4567` A2-50, `t max = 1.0`) and **Azuma Neji [`SLH0205`][F05]** (A2 stainless, shallower hex `t = 0.8`) match nominally; [NBK `SLHS-M2-5`][F13] is a third nominal match (HTTP 403). None publish head or length tolerances → all are **Measured-only**.
4. **Slim palm guard (`ISO 14581:2013 M2×6`, 4×):** Standard-governed tolerances verified in [ISO 14581:2013][F09] (`dk = 3.50–3.80`, `k = 1.20 max`, `T6`, `l = 5.76–6.24` Grade A `js15`, reduced loadability). Because `k max = 1.20 mm` exceeds a `0.9 mm` CAD countersink depth, verify flushness on a real printed guard.

---

## 2. Candidate Classification Matrix

*Classification:* **Provisional** = standard-governed tolerances, pending sample fit; **Measured-only** = nominal match with **no** published vendor tolerances (or HTTP 403), requiring 100% lot screening; **Unsuitable** = fails envelope/length/drive without CAD change.

| Position / Group | Classification | Part / Standard | Key Verified Specs | Critical Caveats |
|---|---|---|---|---|
| **Slim rotor (100×)** | Measured-only | [NBK `SNZCXS-M1.6-3`][F11] | `M1.6×0.35`, `L=3`, `D1=2.4`, `L1=0.5`, T4, `SUSXM7`, max tighten `0.10 N·m` | No published tolerances; HTTP 403. **Never mix with `L=4`/`L=5`** (J1506 hole is `2.2 MAX` open-through). |
| **Ear / Slim cheek / tip** | Measured-only | [NBK `SNZCXS-M1.6-4`][F11] | `M1.6×0.35`, `L=4`, `D1=2.4`, `L1=0.5`, T4, `SUSXM7`, max tighten `0.10 N·m` | Protect `0.40 mm` Slim running gap: sort `3.76–4.05 mm` + mandatory ear-front straightedge gate (`≤ 0.05 mm` proud). |
| **Baseline rotor (100×)** | Measured-only | [NBK `SNZCXS-M1.6-5`][F11] | `M1.6×0.35`, `L=5`, `D1=2.4`, `L1=0.5`, T4, `SUSXM7` | `3.1 mm` stack → `1.9 mm` nominal into motor; verify depth never `> 2.20 mm`. |
| **Rotor (nylon patch)** | Unsuitable | [NBK `SNZCXS-M1.6-*-ALK`][F11] | Max tighten drops to **`0.05 N·m`**; single-sided patch `L < 4` | Halves tightening torque ceiling; uncontrolled prevailing torque. |
| **M1.6 reference cap** | Unsuitable | [ISO 4762:2004 M1.6][F10] | `dk = 2.86–3.00` (`3.14` knurled), `k = 1.46–1.60`, `1.5 hex` | Fails `Ø2.65 × 0.55` recess. Note: even for Passive `M3`, knurled ISO 4762 head reaches `Ø5.68` (`> Ø5.5`). |
| **Thumb `M2×5`** | Measured-only | [MISUMI `CBSST2-5`][F02] / [Azuma `SLH0205`][F05] | `A/dk=3.8`, `E/k=1.3`, `1.3 hex`, A2 stainless (`500 MPa` static UTS—not fatigue) | No published head/length tolerances. Screen `4.80–5.10 mm` under head. |
| **Baseline `M2×6/14/16`** | Unsuitable (closest) | [Azuma `EH0206`/`14`/`16`][F06] | `dk=4.0`, `k=1.1`, `1.3 hex`, `SCM435` black oxide | Only surveyed catalog part with `L=14, 16` at `k=1.1` & `1.3 hex`. Needs pocket widened `≥ Ø4.2`. |
| **Baseline `M2×6/14/16`** | Unsuitable (ISO alt) | [ISO 14580:2011][F15] | `dk=3.62–3.80`, `k=1.41–1.55`, `T6`, A2/A4 | Needs `k ≤ 1.60` height & `T6` driver clearance. |

---

## 3. Datum-First Lot Inspection & Micro-Tooling Checks

### Lot Inspection Protocol (All Measured-Only Fasteners)
1. **Reference Datum A (under-head bearing plane):** Measure length strictly from the flat under-head face (step-anvil micrometer or precision gauge plate), never from head top.
2. **Sample head & drive screen (`n ≥ 10`/lot):** Verify `SNZCXS-M1.6` head fits `≤ Ø2.55 × 0.53 mm` (for `Ø2.65 × 0.55` recess) and `CBSST2-5`/`SLH0205` fits `≤ Ø3.90 × 1.35 mm` (for `Ø4.3 × 1.4` recess); check under-head fillet/incomplete thread seating and bit engagement without cam-out.
3. **100% functional length sort & mating-datum gates:**
   - **Slim Rotor `M1.6×3`:** Standalone `2.80–3.10 mm`; depth gauge through actual root floor `1.70–2.00 mm` protrusion (**hard reject `> 2.20 mm`**).
   - **Slim Ear `M1.6×4`:** Standalone `3.76–4.05 mm`; straightedge on **motor ear front face** `≤ 0.05 mm` proud with `≥ 1.25 mm` (`≥ 3.5` pitches) thread engagement, plus `0.20 mm` feeler rotation check.
   - **Thumb `M2×5`:** Standalone `4.80–5.10 mm`; dry-fit on tip blade to confirm zero contact with slot floor or pad button.

### Bottoming Taps & Precision Drivers
- **Shallow blind `M1.6` / `M2` cutting taps (`1.5P` chamfer):** Use spiral-flute **[Yamawa `SP 1.5P`][F20]** (`SY1.6DPNEBA`, pilot `Ø1.30 mm`, `~0.525 mm` chamfer; `SY2.0EPNEBA`, pilot `Ø1.65 mm`) or rigid-CNC carbide `OSG OTT-1.5P` (`EDP 22801`). **Do not substitute thread-forming taps** (e.g., `OSG S-XPF`, which requires `Ø1.42–1.46 mm` pilot).
- **T4 drivers (`ISO 10664` No. 4 [F16]):** [Wiha `42477`][F19] (`T4 × 40`, `Ø2.5` blade) includes **MagicSpring** retention—test physically in `SNZCXS-M1.6`'s `~0.4 mm` recess to confirm it does not bottom out; keep plain-tip `Wiha 26704` or `Wera 2067 TX 4` (`05118039001`, `Ø2.5 × 40`) as baseline. Avoid `MISUMI CMM-4` (`Ø3.0` L-wrench [F03]) in `Ø2.8` Slim recesses.
- **1.3 mm hex drivers:** `Wera 2054` (`05118064001`, `1.3 × 40`) has a **`Ø3.0 mm` shank** ([F19]), which exceeds `Ø2.0 mm` tip-lane assumptions; verify blade OD before ordering. Austenitic stainless screws (`SUSXM7`/`A2-50`) are non-magnetic.

[F01]: https://uk.misumi-ec.com/pdf/fa/p2_0183.pdf
[F02]: https://uk.misumi-ec.com/pdf/fa/p2_0189.pdf
[F03]: https://uk.misumi-ec.com/pdf/fa/p2_0191.pdf
[F05]: https://www.azumaneji.co.jp/images/products/lowHead/spec-slh.pdf
[F06]: https://www.azumaneji.co.jp/images/products/lowHead/spec-eh.pdf
[F07]: https://www.azumaneji.co.jp/images/products/lowHead/spec-seh.pdf
[F08]: https://www.azumaneji.co.jp/images/products/lowHead/spec-ssh.pdf
[F09]: https://cdn.standards.iteh.ai/samples/56219/1ae60f07e2a24bb691e8e71ff0a064f4/ISO-14581-2013.pdf
[F10]: https://cdn.standards.iteh.ai/samples/34460/06335046afaf46fb8e84d91a3eda001d/ISO-4762-2004.pdf
[F11]: https://www.nbk1560.com/en-US/products/specialscrew/nedzicom/miniaturescrew/SNZCXS/SNZCXS-M1.6/
[F12]: https://www.nbk1560-chn.com.cn/products/specialscrew/nedzicom/lowsmallheadscrew/SSHS-SD/SSHS-M2-SD/
[F13]: https://www.nbk1560-chn.com.cn/products/specialscrew/nedzicom/lowsmallheadscrew/SLHS/SLHS-M2/
[F15]: https://standards.iteh.ai/catalog/standards/sist/bcd81a37-2874-4787-bb8b-0c1ddf25a4f3/iso-14580-2011
[F16]: https://standards.iteh.ai/catalog/standards/sist/a0b3cd00-7d7d-4263-af0d-5452e67210fe/iso-10664-2014
[F17]: https://www.accu.co.uk
[F18]: https://www.saima.co.jp/
[F19]: https://www.wiha.com/gb/en/tools/screwdrivers/wiha-picofinish/slim-and-precise/928/fine-screwdriver-picofinish-torx-magicspring?c=10435
[F20]: https://www.yamawa.com/en/products/search/detail/?code=SY1.6DPNEBA
