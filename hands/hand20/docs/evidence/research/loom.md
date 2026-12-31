# Slim Loom Wire & Continuous-Flex Reference

**Verified date:** `2026-12-30` | **Source register:** [sources/loom.csv](sources/loom.csv) | **Related:** [connectors.md](connectors.md), [hardware-decisions.md](../../hardware-decisions.md)

> [!IMPORTANT]
> None of the checked single-conductor `28–34 AWG` hookup wire datasheets publish continuous-flex fatigue life at `R ≈ 3.18–4.30 mm`. Published multi-core cable cycle counts are non-binding reference values, and **no permissible load current or thermal margin is established** while J1506 supply current remains unmeasured.

---

## 1. Key Engineering Findings

1. **Public single-lead flex-life ceiling (checked sources):** Surveyed ultra-fine single-lead catalogs ([Cooner Wire][S01], [Daburn #2671][S02], [Fisk Alloy P28/P24][S04]) list stranding and nominal OD, but omit jacket OD tolerances (except bare alloy conductors), minimum dynamic bend radii, reverse-bend rules, and cycle-life data. Industrial continuous-flex references ([OKI ORP-30F][S03], [LAPP A2-1][S08], [igus CF890][S10]) test jacketed multi-core cables at **`7.5× d` to `15× d`** and mark values as non-binding reference data ([S03] p. 1 fn. 2, [S08] p. 2).
2. **Inner-surface bend radius at Slim target radii (`3.18 mm` thumb opposition, `4.30 mm` other feeds):** Industry convention defines minimum bend radius as **inner surface radius** `R_inner = R_c − d/2` ([LAPP T0][S07] p. 2).
   - A `0.61 mm` thin-wall 28 AWG lead (`CZ 1105`) at `R_c = 3.18 mm` runs at `R_inner = 2.88 mm` (**`4.7× d`**); an `0.80 mm` max-envelope lead runs at **`3.5× d`**. Both are far below the moving/swinging test radii (`8×–15× d`).
   - **No fixed-bend limit for a single lead of this size is on file.** [igus CF890][S10] lists `7× d` fixed, but only for its own jacketed multi-core cable. The `5× d` static figure for [Alpha 6710][S13] belongs to a larger `0.864 mm` lead that does not fit here. The [OKI ORP-30F][S03] sheet lists moving tests only and gives no fixed limit. Where HAND20 uses `4× d`, it is our own provisional screen, not a published floor. The current static wrist readings are in [wiring.md](../../../slim/docs/wiring.md).
   - **These target radii are historic, and moving bends are on HOLD.** The exported wires now read as tight as `4.05 mm` at `thumb_cmc`. See [wiring.md](../../../slim/docs/wiring.md).
   - At `R_c = 4.30 mm`, `0.61 mm` wire reaches **`6.5× d`**—still below `8×–15× d` swinging/reverse-bend margins.
   - **Reverse (S-bend) and torsion penalty:** [OKI ORP-30F][S03] p. 1 tests `±90°` swinging at `8× d` (28–22 AWG) and `15× d` (34–30 AWG), showing finer gauges need larger `R/d` multipliers under load; its `±180°` torsion test uses a `500 mm` span, whereas HAND20 inter-joint spans (`~60–120 mm`) concentrate `4×–8×` higher twist per unit length.
3. **Slim OD (`≤ 0.80 mm`) and DF57 (`0.50–0.63 mm`) filter out standard 10-mil silicone & 600 V mPPE:** `AS155-28` (`0.889 mm`), `AS155-30` (`0.813 mm`) ([S01] p. 11), `Daburn #2671/28` (`0.889 mm`) ([S02] p. 1), and [Alpha EcoWire 6710][S13] (`0.864 ± 0.051 mm`) all exceed both `0.80 mm` and `0.63 mm`. Only thin-wall `3–5 mil` FEP/PVC/ETFE fits both bounds at 28–30 AWG—and **nominal OD must be verified with measured lot tolerances**.
4. **Crimp-vs-flex conflict at `DF57-2830SCF`:** [Hirose DF57 Catalog][S06] (pp. 7–8) qualifies `DF57-2830SCF` on **7-strand tin-plated soft copper** (`7/0.127 mm` 28 AWG; `7/0.102 mm` 30 AWG, UL1571/UL10584), prohibits polyester-thread tinsel and double-crimping, and warns that crimp height changes with stranding at identical cross-section. Ultra-fine 40–65 strand bare-Cu or Cu-alloy leads require destructive crimp qualification ([TE 65780-4][S11] p. 1) or a static Hirose-qualified pigtail transition on the stationary palm side.
5. **Conductor resistance & current non-extrapolation:** Real 28 AWG DC resistance is **`≥ 0.20–0.24 Ω/m`** at 20 °C (`0.35–0.37 Ω/m` for 30 AWG; Cu alloys at 85–90% IACS add ~11–18% resistance). Connector UL ratings (`1.5 A/pin` 28 AWG, `1.0 A/pin` 30 AWG, `0.8 A/pin` 32 AWG, `0.5 A/pin` 34 AWG; [S06] p. 2) are **not** bundled wire ampacity ratings and must not be extrapolated.

---

## 2. Candidate Wire Families (28–34 AWG)

`NP` = Not published in verified primary document. Note that [Fisk Alloy P28][S04] and [P24][S05] PDFs are dynamically generated on download (non-deterministic SHA-256 across fetches; content verified).

| Family / Part No. | AWG & Stranding | Conductor / Insulation | Nom. OD & Tol. (mm) | DC Res. (Ω/m @20 °C) | Slim `≤0.80` / DF57 `0.50–0.63` Fit & Caveats |
|---|---|---|---:|---:|---|
| [Cooner `CZ 1105`][S01] (p. 24) | 28 (`65/46`) | Bare Cu / 3–4 mil FEP | `0.610` (Tol: NP) | `~0.197` | Fits both nominally. Bare Cu, slick FEP grip, non-7-strand crimp; zero flex data. |
| [Cooner `CZ 1320`][S01] (p. 24) | 30 (`40/46`) | Bare Cu / 3–4 mil FEP | `0.559` (Tol: NP) | `0.361` | Fits both nominally. High resistance; same bare-Cu/FEP crimp caveats. |
| [Cooner `CZ 1322` / `1321`][S01] (p. 24) | 32 (`64/50`) / 34 (`40/50`) | Bare Cu / 3–4 mil FEP | `0.406` / `0.356` (Tol: NP) | `0.558` / `0.886` | Fits `DF57-3234SCF` (`0.32–0.54 mm`). Signal-only resistance; fragile 50 AWG strands. |
| [Cooner `NUF29` / `NUF30`][S01] (p. 10) | 29 (`51/46`) / 30 (`41/46`) | Bare Cu / 5 mil PVC | `0.610` / `0.559` (Tol: NP) | NP | Fits both nominally. Bare Cu, no OD tol, no flex data, PVC cold-stiffening. |
| [Cooner `AS155-28/-30/-32`][S01] (p. 11) | 28 / 30 / 32 (`46–50 AWG`) | Ag-Cu / 10 mil Silicone | `0.889` / `0.813` / `0.737` | NP | **28 & 30 fail `≤0.80` and DF57.** Soft silicone tears in open-barrel crimp grips. |
| [Daburn `#2671/28-/32`][S02] (p. 1) | 28 (`42/44`) / 30 / 32 | Bare Cu / Flex PVC | `0.889` / `0.762` / `0.584` | NP | **28 fails `≤0.80`**, 30 fails `0.63`. Zero published flex or resistance data. |
| [Alpha EcoWire `6710`][S13] | 28 (`7/36`) | Tin-Cu / 9.5 mil mPPE | `0.864 ± 0.051` | NP | **Fails `≤0.80` and DF57.** Static `5× d` benchmark only. |
| [Fisk `Percon 28`][S04] / [`Percon 24`][S05] | 28 (`19/40`) to 34 (`19/46`) | ASTM B624 Cu alloy (85% / 90% IACS), Ag/Ni | Bare cond. `0.372 ± 0.012` (28 AWG) | `0.238` / `0.224` (28 AWG max) | **Uninsulated conductor**—strongest custom thin-wall ETFE/FEP extrusion candidate (`48.1 N` / `35.8 N` min break at 28 AWG); needs crimp qualification. |
| [OKI `ORP-30F`][S03] (pp. 1–2) | 28 (`49/0.05`) to 34 (`12/0.05`) | Tin-Cu / special elastomer core + PVC jacket | Core `0.60–0.40`; cable `2.1–5.5` | NP | Multi-core jacketed cable (**not single leads**); `49/0.05 mm` tin-Cu + elastomer core (`0.60 mm`) is the strongest verified industrial construction template. |

**Disqualified alternatives:** Textile-core tinsel wire is ruled out for power and DF57 crimping (polyester threads prohibited by [S06] p. 8; solder wicking creates brittle hinges). Dynamic flex circuits ([Minco AA24][S12] p. 11, IPC-2223 `≥ 100×` thickness) require `R ≥ 7.5 mm` even at `0.075 mm` stackup and tear under multi-axis edgewise bending/torsion.

---

## 3. Decision Constraints & Bench Qualification Checks

1. **Geometry before wire claims:** Increase thumb-opposition loop radius toward `R_inner ≥ 4.8 mm` (`≥ 8× d` for `0.60 mm` wire) or convert into a distributed rolling loop without S-bend reversal. Keep individual leads unbundled with controlled slip in moving zones and anchored strain relief on both sides ([LAPP T3][S09] p. 1).
2. **Incoming OD & crimp gate:** Measure actual spool OD (min/max/ovality) at 10 points against `0.50–0.63 mm` (DF57) and `≤ 0.80 mm` (Slim tail). Qualify candidate wire + `DF57-2830SCF` crimp height, `≥ 16 N` pull strength (`28 AWG`), and metallurgical cross-section (zero severed strands, [S11] p. 1).
3. **Flex-fatigue coupon rig:** Cycle `n ≥ 5` coupons per candidate at `≤ 30–45 cpm` across exact `R_c = 3.18 mm` and `4.30 mm` unidirectional, `±90°` reverse S-bend, and `60–120 mm` combined bend+torsion fixtures with continuous 4-wire Kelvin resistance logging and `> 100 mΩ` / `> 1 µs` glitch detection. Fail on any open/glitch, permanent `ΔR/R0 > +10%`, insulation breach, or crimp pull-out.
4. **Loaded thermal & RS-485 check (post-J1506 measurement):** Verify steady-state temperature of a 4-wire bundled coupon inside a covered finger/palm mockup stays below the lowest-rated element (DF57 `+75 °C` UL ceiling, wire jacket, PETG), and measure RS-485 signal integrity if considering 30–32 AWG for the data pair.

[S01]: https://www.coonerwire.com/wp-content/uploads/2024/04/cooner_catalog_rev9-8.pdf
[S02]: https://www.daburn.com/specs/2671_Spec_Sheet_12-07-2012.pdf
[S03]: https://www.okidensen.co.jp/jp/prod/cable/robot/pdf/orp30f_20210727.pdf
[S04]: https://fiskalloy.com/products/specifications/alloy-conductor/P28.pdf
[S05]: https://fiskalloy.com/products/specifications/alloy-conductor/P24.pdf
[S06]: https://www.hirose.com/en/product/series/DF57/documents?path=%2Fapi%2Fv1%2Fseries%2FDF57%2Fdocuments%2Fproduct_series_catalog%2Fcontent%3Flang%3DEN
[S07]: https://contentmedia.lappcdn.com/e/lapp/ujrekEyFpg2cp9X-6tTrUg~~
[S08]: https://t3.lappcdn.com/fileadmin/catalog/en_A_pdf/A2_1_Cables_for_use_in_power_chains__Bending_cycles_and_operation_parameters_en.pdf
[S09]: https://contentmedia.lappcdn.com/e/lapp/r8KwQSJD1erl7Jknjqb6_w~~
[S10]: https://igus.widen.net/content/jcofbv1ill/pdf/chainflex_CF890_USen.pdf?u=ueracz
[S11]: https://www.boersig.com/en/news/downloads/downloadlink/te-crimp-quality-guidelines
[S12]: http://www.temflexcontrols.com/pdf/aa24.pdf
[S13]: https://www.alphawire.com/products/wire/ecogen/ecowire/6710
