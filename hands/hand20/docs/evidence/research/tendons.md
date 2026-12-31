# Tendon Material, Geometry & Termination Reference

**Verified date:** `2026-12-30` | **Source register:** [sources/tendons.csv](sources/tendons.csv) | **Related:** [gearing.md](gearing.md), [hardware-decisions.md](../../hardware-decisions.md)

> [!IMPORTANT]
> **Ultimate breaking strength (MBL) is NOT cyclic fatigue life.** Dynamic pulley-drive guidelines typically limit Working Load Limit (WLL) to `≤ 20% MBL` (`5:1` static factor), while actual fatigue life is governed by `D_root/d`, individual filament bending stress `E·(d_w/D)`, reversing S-bends, sliding-shoe abrasion, lubrication, and termination efficiency. **No tendon assembly has been built or cycle-tested here.**

---

## 1. Geometry Discipline (`D_root/d` vs `R`) & Solid-Wire Prohibition

- **Pulley ratio definition:** Manufacturer `D:d` ratios use **groove root/tread diameter** (`D_root = D_pitch − d = 2R − d`), **not** radius `R` and **not** pitch diameter `D_pitch` ([Carl Stahl Ed. 7][S01] p. 40, [Cablecraft/CMA][S04] p. 1). Note vendor nuance: Carl Stahl bases `D_root` on **uncoated** rope diameter (`42×` for `6×7-WSC`, `25×` for `6×19-WSC`) with groove radius `0.53·d_coated`, whereas CMA bases `D:d` on bare or coated nominal diameter.
- **At narrow-finger wheel pitch radius `R = 5.3–5.5 mm` (`D_pitch = 10.6–11.0 mm`):**
  - `0.35 mm` stranded tungsten: `D_root/d = 29.3–30.4` (at `7×7` absolute floor `30:1`; comfortably above `7×19` preferred `24–25:1`).
  - `0.45 mm` stainless steel: `D_root/d = 22.6–23.4` (**violates** `7×7` `30:1` abs / `42:1` pref; sits just below `7×19` preferred `24–25:1`, above `18:1` abs).
  - `0.54 mm` stainless steel: `D_root/d = 18.6–19.4` (**violates** `7×7`; borderline `7×19` `18:1` abs floor).
  - Remote-distal pulleys (`R = 4.5 / 5.0 / 6.0 mm` with `0.5 mm` cord): `D_root/d ≈ 17.0 / 19.0 / 23.0`.
- **Never substitute solid tungsten wire for stranded cable:** Outer-fiber bending stress is `σ_b ≈ E · (d_w / D)` ([Fort Wayne Metals][S03] p. 7). Solid `0.35 mm` tungsten (`E = 405 GPa`, `D = 10.6 mm`) hits `σ_b ≈ 13,370 MPa` (`~3×` UTS → immediate brittle fracture). Stranded `0.35 mm` tungsten lowers `σ_b` to `~1,486 MPa` (`7×7`, `d_w = 38.9 µm`) or `~890 MPa` (`7×19`, `d_w = 23.3 µm`).

---

## 2. Candidate Material & Construction Comparison

Reference force targets from remote-distal/narrow-finger architecture notes: `58 N` rated, `80 N` motor-limited, `150 N` peak.

| Candidate | Construction | Bare OD `d` (mm) | Published MBL (N) | 20% WLL (N) | Modulus `E` (GPa) | Min `D_root/d` | `D_root/d` @ `R=5.3–5.5` | Creep & Supply Status |
|---|---|---:|---:|---:|---:|---|---|---|
| **Stranded Tungsten** | `7×19` (pref) or `7×7` | `0.35` nom | **No stock SKU MBL** *(must test)* | Unverified | `400–410` ([S09]) | Metal rules: `7×19` 18–25; `7×7` 30–42 | `29.3–30.4` | Negligible (W-K doped ASTM F288 1A). **Custom OEM RFQ only** across surveyed makers ([S02], [S03], [S11], [S12]). |
| **316 SS** (`SE000004` / `CB-0014-707`) | `7×7` RRL | `0.36` | `96` ([S01]) / `93` ([S02]) | `19` | `~193` | `42` pref / `30` abs | `28.4–29.6` | Negligible; **far below 58–80 N**. |
| **316 SS** (`SE000005` / `CB-0018-707`) | `7×7` RRL | `0.45` | `151` ([S01], [S02]) | `30` | `~193` | `42` pref / `30` abs | `22.6–23.4` (**FAILS**) | **Do not use `7×7` at `R=5.3–5.5`.** `80 N = 53%` MBL; `150 N = 99%` MBL. |
| **316 SS** (`SE000022` / `CB-0018-719`) | `7×19` RRL | `0.45` | `145` ([S01]) / `147` ([S02]) | `29` | `~193` | `24–25` pref / `18` abs | `22.6–23.4` | Low-cost control only; `145 N` MBL requires lower tendon force caps than `80 N`. |
| **316 SS** (`SE000006`) | `7×7` RRL | `0.54` | `235` ([S01]) | `47` | `~193` | `42` pref / `30` abs | `18.6–19.4` (**FAILS**) | Violates `7×7` `D_root/d`. (`7×19` `0.533 mm` `CB-0021-719`: `200 N` 316 / `227 N` 304, borderline `18:1`.) |
| **[Cortland Vectran 12-Strand][S05]** | 12-strand hollow braid, PU | `0.419` (`0.0165"`) | `222` spliced / `249` ISO | `44–50` | `75` HT / `108` UM ([S07]) | Thermal/abrasion limited | `24.3–25.3` | **Zero fiber creep** ([S05], [S07]); needs smooth/low-friction guides against abrasion. |
| **[Cortland Vectran 12-Strand][S05]** | 12-strand hollow braid, PU | `0.584` (`0.023"`) | `512` spliced / `569` ISO | `102–114` | `75` HT / `108` UM | Same as above | `17.2–17.8` | Zero fiber creep; check clearance against `0.17–0.30 mm` inter-cord gaps. |
| **[Dyneema UHMWPE][S06]** | Mini braid (`SK75/78/99/DM20`) | `0.40–0.50` | **No verified industrial SKU ≤0.5 mm** | Unverified | `94` DM20 – `155` SK99 | High flex durability | `20.2–26.5` | **High creep in SK75/Spectra;** low-creep DM20/SK78 standard titers start at `1760 dtex` ([S06] p. 2). |

*Note:* 316 SS MBLs cross-check within `0.1–2.7%` between [Carl Stahl][S01] and [Strand Products][S02]. Never mix opposing lay directions in series (halved fatigue life in [Summers 2010][S08] p. 32).

---

## 3. Cyclic Fatigue (CBOS), Coating & Termination Reality

- **Direct test evidence (do not extrapolate across scale):**
  - **[Summers (2010)][S08]** (Tables 3–5, `D:d = 15`): At `2.5 mm 7×49`, pure tungsten lasted `~4.4–4.5×` longer than unlubricated `2.38 mm 7×49` SS (`~68,000` vs `~15,600` CTF at `30% MBL`), and lubricating `7×19` SS increased life `>13×` (`>518,400` vs `~36,000` CTF at `27% MBL`). Vectran `3.18 mm` reached `66k–273k` CTF at `20% MBL` before internal frictional heating (`149 °C` LCP limit). **Do not extrapolate `2.5 mm 7×49` cycle counts to `0.35 mm 7×7`/`7×19`.**
  - **[Horigome & Endo (2018)][S14]** (citation verified; full PDF gated): `7×19` SS and high-wear UHMWPE retained strength over small pulleys, whereas bare Vectran/aramid degraded by abrasion unless protected.
  - **[Bridgwater et al. (2012, Robonaut 2)][S15]** & **[Palli et al. (2012, DEXMART)][S16]** (citations verified): Robonaut 2 rejected Spectra due to creep and used a custom `1.2 mm` Vectran+PTFE hybrid over leaded bronze with Krytox; DEXMART confirmed polymeric viscoelasticity/creep requires pre-tensioning and drift compensation.
- **Reversing S-bends, R5 sliding shoes & PA12 coating:** Reversing bends cut wire-rope fatigue life roughly in half; fixed R5 sliding shoes add severe external abrasion. PA12 coating ([S01] p. 18) traps lubricant (`+0.09–0.16 mm` OD growth: `0.45 → 0.61 mm`), which encroaches on `0.17–0.30 mm` cord clearances and compresses radially under load ([S08] p. 12).
- **Compact terminations:**
  - **Stainless:** Factory-swaged Carl Stahl C-Type SS ball `Ø1.5 ±0.3 mm` (`KU000015`/`KU000016`, [S01] p. 23; **not sold loose**, factory-assembled only [S01] p. 24). Field loop sleeves (`KL000034`, `7 mm` long) are bulky inside fingertips.
  - **Tungsten:** Requires custom micro-hypotube swage + laser weld/seal ([S11], [S12]). **Never torch-cut tungsten**—unconstrained cut ends immediately unravel/birdcage ([S08] p. 56).
  - **Vectran:** Hand-splicing `0.42 mm` 12-strand is impractical and adds `15–25 mm` buried tail; adhesive-only or bare metal crimps slip under cyclic load ([S08] pp. 57–58). Use **≥ 2–3 turn capstan wraps** plus low-profile anchor clamp/figure-8 (~80% MBL).

---

## 4. Direct Bench Tests & Falsifiers

1. **T1 — Static break & termination pull-out (`n ≥ 5`):** Reject if min assembly break `< 3.0 × F_motor_limit` (e.g., `< 240 N` at `80 N` limit) or `< 1.5 × F_peak`, or if termination slips below `75%` bare MBL.
2. **T2 — Reversing-bend CBOS + R5 shoe fatigue (`n ≥ 3`, dry & lubricated):** Cycle over actual `R = 5.3 mm` grooved wheels with S-crossover and R5 shoe under intermittent grasp duty. Reject on first outer-wire break (metal), `> 15%` residual strength loss / fray (synthetic) before target cycle gate, or `> 0.05 mm` shoe/groove wear.
3. **T3 — Bedding-in & creep:** Pre-cycle `50×` to `F_motor_limit`, then hold `F_rated` for `24 h` (`7 d` synthetics) at `25 °C` and `45 °C`. Reject if post-bedding creep exceeds half the tensioner stroke or causes `> 2°` zero drift.
4. **T4/T5 — Axial stiffness & loaded OD audit:** Measure full-finger `EA` + radial hysteresis and post-1,000-cycle flattened OD/fuzzing against `0.17–0.30 mm` clearance gaps.

[S01]: https://www.carlstahl-technocables.com/fileadmin/Resources/Public/Downloads/TechnocablesEdition7.pdf
[S02]: https://strandproducts.com/wp-content/uploads/2016/11/smcables.pdf
[S03]: https://fwmetals.com/media/kc3lexte/strands_and_cables_configurator_2026.pdf
[S04]: https://cablecraft.com/wp-content/uploads/2024/03/introducing-pulleys-into-cable-systems-cable-suppliers-whitepaper.pdf
[S05]: https://cortlandinternational.com/wp-content/uploads/CI_RT_034_1125_Vectran_12S_and_12x12_rope_tech_sheet_hres.pdf
[S06]: https://fibrxl.com/wp-content/uploads/2020/07/FibrXL-PDS-performance-0720-DEF-Dyneema.pdf
[S07]: https://fibrxl.com/wp-content/uploads/2020/07/FibrXL-PDS-performance-0720-DEF-Vectran.pdf
[S08]: https://mime.engineering.oregonstate.edu/research/drl/_documents/summers_2010a.pdf
[S09]: https://fwmetals.com/what-we-do/materials/high-performance-alloys/tungsten
[S11]: https://filmecc.com/medical-part/product/wire-rope/
[S12]: https://strandproducts.com/standard-cables-2/
[S14]: https://doi.org/10.1109/LRA.2018.2800129
[S15]: https://doi.org/10.1109/ICRA.2012.6224772
[S16]: https://doi.org/10.1109/TRO.2011.2171610
