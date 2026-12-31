# Glove, Silicone & Minimal Pad Materials Reference

**Verified date:** `2026-12-30` | **Source register:** [sources/glove.csv](sources/glove.csv) | **Related:** [kobra.md](kobra.md), [hardware-decisions.md](../../hardware-decisions.md)

> [!IMPORTANT]
> Elongation at break (`450–1000%`) and ultimate tensile strength are **single-pull failure metrics**, not cyclic working strain, hysteresis, or tear endurance. None of the checked TDS sheets publish gripper coefficient of friction (`ASTM D1894`). No biocompatibility or skin-contact certification is claimed for assembled hardware.

---

## 1. Slim Clearance Anchors

Target Slim clearances (nominal CAD, unmeasured on hardware): inter-finger gap `0.96–1.70 mm` at zero pose (`0.64 mm` min in ring pinch); outer side wall budget `0.6 mm` per side (`93.8 mm` hard → `95.0 mm` covered); fingertip pad stack `2.0 mm` assumed; wrist crease `63.5 × 31.8 mm` for non-destructive wrist removal.

---

## 2. Covering Architecture Options

### Option A — Taut White Knitted Glove (Wrist-Removable)

| Benchmark | Verified Primary Specs | Decision Relevance & Gaps |
|---|---|---|
| [Ansell HyFlex 11-600][S01] (pp. 1–2) | White, 15G seamless nylon, PU palm-dipped, knitwrist, EN 388 `3121A`. | Off-the-shelf white seamless baseline; **omits thickness, weight, biaxial stretch, and COF**. |
| [Ansell HyFlex 11-618][S02] (p. 2) | 18G seamless nylon, **`0.8 mm`** PU palm coat (black only). | Shows even an 18G coated liner takes `~0.8 mm`/side (`1.6 mm` across facing fingers `> 0.64–0.96 mm` gap). |
| [SHOWA 381][S03] (pp. 1–2) | Seamless microfiber, `19 g/glove`, **`0.84 mm` finger thickness** (grey only). | Confirms uncoated thin white knit (`≤ 0.5 mm`/side) is required to clear Slim inter-finger gaps. |
| [Eurojersey Sensitive Classic][S15] / [Fit][S16] | White 4-way warp-knit: `75% PA / 25% EA` (`164 g/m²`) or `68% PA / 32% EA` (`213 g/m²`). | Run-resistant cut-edge stock; **public pages omit thickness under pressure, modulus, and recovery** (gated TDS). |
| [Bemis Sewfree 3415][S14] (p. 1) | Clear ester-PU seam film, `25/50/75 µm`, `96–97%` recovery after 100% strain. | Avoids overlock seam bulk, **requires `120–130 °C` heat press (`2.8–4.2 bar`)**—off-hand fabrication only. |

**Why gauge and GSM cannot predict fit:** Knitting *gauge* is needle pitch (needles/inch) independent of yarn denier and loop length; *GSM* is areal mass only. Neither predicts compressed wall thickness (`ASTM D1777`/`ISO 5084`), joint-flex drag, or cyclic bagging (`ASTM D2594`).

### Option B — Cast White Platinum-Cure Silicone (Pearl Alternative)

| Candidate (7 d @ 23 °C) | Shore | 100% Modulus | Ultimate Tensile / Elong. | Tear (Die B) | Visc. / Pot / Cure |
|---|---|---:|---|---:|---|
| [Smooth-On Ecoflex 00-50][S05] (p. 1) | `00-50` | `0.083 MPa` (`12 psi`) | `315 psi` / `980%` | `8.8 kN/m` (`50 pli`) | `8,000 cps` / `18 min` / `3 h` |
| [Smooth-On Ecoflex 00-30][S05] (p. 1) | `00-30` | `0.069 MPa` (`10 psi`) | `200 psi` / `900%` | `6.7 kN/m` (`38 pli`) | `3,000 cps` / `45 min` / `4 h` |
| [Smooth-On Dragon Skin 10 Medium][S04] (p. 1) | `10A` | `0.152 MPa` (`22 psi`) | `475 psi` / `1000%` | `17.9 kN/m` (`102 pli`) | `23,000 cps` / `20 min` / `5 h` |
| [Smooth-On Dragon Skin 20][S04] (p. 1) | `20A` | `0.338 MPa` (`49 psi`) | `550 psi` / `620%` | `21.0 kN/m` (`120 pli`) | `20,000 cps` / `25 min` / `4 h` |

- **Avoid `Ecoflex 00-10`:** Cures with a tacky surface ([S05] p. 1). Adding Silicone Thinner (`≤ 10 wt%`) lowers viscosity but proportionally reduces tear and tensile strength ([S04] p. 2, [S05] p. 2).
- **White pigment limit:** [Smooth-On Silc Pig White][S06] (pp. 1–2) is strictly **`0.001%–3%` of total `(A+B)` weight**; exceeding `3%` causes cure inhibition. Premix into Part A first.
- **Pt-cure inhibition:** Poisoned by latex (use nitrile/vinyl gloves), sulfur clays, tin-cure silicone, and leached SLA/DLP phosphine-oxide photoinitiators ([Smooth-On Curing Issues][S17]; [Venzac et al. 2021][S18]—metadata/abstract only, full article gated). Use UV + thermal post-cure, acrylic barrier + Ease Release 200, and a mandatory witness-drop test ([S04] p. 2).
- **Stiffness vs. tear trade-off:** [Bos & Plettenburg (2017)][S19] documented substantial viscoelastic stiffness and hysteresis in `2.2–3.0 mm` prosthetic silicone gloves. Thinning joint webs below `0.6 mm` lowers drag but elevates nick-tear risk during donning/doffing, favoring `Dragon Skin 10` (`102 pli`) over `Ecoflex` (`38–50 pli`) if continuous skin is attempted.

### Option C — Minimal Elastomer Pads & Room-Temperature Bonding

- **Thin sheet/film benchmarks (none are opaque white):** [Rogers BISCO HT-6210][S08] (`61 Shore OO`, `0.254–3.175 mm`, gray); [BISCO HT-6220][S09] (`20A`, `0.250–3.18 mm`, black); [Wacker ELASTOSIL Film 2030][S10] (`27A`, `20–400 µm ±5%`, transparent, `10 kN/m` tear). Do not conflate TPU film with silicone: [Covestro Platilon U073][S13] (`87A` resin spec, `5–7 MPa` at 50% strain, `60 kN/m` tear) is `~30–80×` stiffer at low strain.
- **Room-temperature adhesives & tapes:**
  - **[DOWSIL 3145 RTV Clear][S11]** (neutral alkoxy, non-corrosive, `2.32 MPa` unprimed Al lap shear): best metal-safe permanent bond for pads on `7075-T6` / `17-4PH`.
  - **[Smooth-On Sil-Poxy][S07]** (`100 ppi` silicone-to-silicone peel, tintable): best flexible silicone-to-silicone/fabric bond; no published metal lap-shear data.
  - **[3M Double Coated Tape 9731][S12]** (`0.14 mm` acrylic/PET/silicone PSA): best non-destructive removable mount for rigid-backed pads; inextensible PET carrier is unsuitable over moving joints, and **peel on cured silicone rubber is not in the TDS**.
  - **Avoid acetoxy RTVs** ([DOWSIL 732][S12b], [Momentive RTV108][S13b]) near metal/electronics (acetic acid corrosion). **[Loctite 770 + CA][S14b]** omits cured-silicone shear data and forms a brittle bondline.

---

## 3. Direct Coupon Checks Before Committing

1. **Compressed thickness (`ASTM D1777` / `ISO 5084`):** Measure uncoated white knits and cast silicone at `0.5 kPa` and `2.0 kPa` (screen `≤ 0.50 mm`/side at joints; `2.0 ± 0.15 mm` at fingertip pads).
2. **Cyclic working stretch & hysteresis (`ASTM D2594` / cyclic `D412`):** Cycle wale and course (or cast strips) `100×` to `30%` and `50%` strain; log force, hysteresis, and permanent growth after `60 s` and `1 h`.
3. **Nick-tear (`ASTM D624`) & COF (`ASTM D1894`):** Test `0.4 mm` / `0.6 mm` pigmented `Dragon Skin 10` vs `Ecoflex 00-50` tear resistance, and measure static/kinetic COF against anodized aluminum, glass, and matte polymer at `0.5–5 N`.
4. **RT bond & cure-inhibition witness:** Run `90°` peel (`ASTM D3330`) and lap-shear (`ASTM D1002`) checks for `DOWSIL 3145`, `Sil-Poxy`, and `3M 9731` on actual `7075-T6`, `17-4PH`, silicone, and knit coupons; dispense `0.5 g` pigmented silicone witness drops on actual post-cured/sealed molds (`24 h @ 23 °C`) before any full pour.

[S01]: https://m.media-amazon.com/images/I/C1BkKnuYRiL.pdf
[S02]: https://docs.rs-online.com/7ad4/A700000006625545.pdf
[S03]: https://docs.rs-online.com/eaae/A700000015981141.pdf
[S04]: https://www.smooth-on.com/tb/files/DRAGON_SKIN_SERIES_TB.pdf
[S05]: https://www.smooth-on.com/tb/files/ECOFLEX_SERIES_TB.pdf
[S06]: https://www.smooth-on.com/tb/files/Silc_Pig_Pigments.pdf
[S07]: https://www.smooth-on.com/tb/files/Sil_Poxy_Silicone_Adhesive.pdf
[S08]: https://www.rogerscorp.com/-/media/project/rogerscorp/documents/elastomeric-material-solutions/bisco/english/data-sheets/180-090-bisco-ht-6210-extra-soft-solid-silicone-data-sheet.pdf
[S09]: https://www.rogerscorp.com/-/media/project/rogerscorp/documents/elastomeric-material-solutions/bisco/english/data-sheets/180-091-bisco-ht-6220-soft-solid-silicone-data-sheet.pdf
[S10]: http://media.hiscoinc.com/Volume2/d110001/medias/docus/218/Wacker%20Chemical%20Corporation-54764_60099664-TDS_VD.pdf
[S11]: https://www.farnell.com/datasheets/3283105.pdf
[S12]: https://marianinc.com/wp-content/uploads/2020/03/3M-Double-Coated-Tape-9731.pdf
[S12b]: https://bac-online.com/content/PDF/RTV732_TDS.pdf
[S13]: https://www.covestro.com/en/products/platilon-u073-natural-pe-00805131
[S13b]: https://dcproducts.com.au/img/cms/T108RTV108.pdf
[S14]: https://zoneenterprisesusa.com/tapesandadhesives/wp-content/uploads/2015/11/3415-Bemis-Heat-Activated-Sewfree-Data.pdf
[S14b]: https://www.farnell.com/datasheets/514775.pdf
[S15]: https://www.sensitivefabrics.it/fabrics/sensitive-classic/
[S16]: https://www.sensitivefabrics.it/fabrics/sensitive-fit/
[S17]: https://www.smooth-on.com/learning-articles/curing-issues/
[S18]: https://doi.org/10.1021/acs.analchem.0c04944
[S19]: https://pmc.ncbi.nlm.nih.gov/articles/PMC5553851/
