# HAND20 Slim — Mosrac J1506 Unpowered One-Sample First-Article Intake

Concise, print-friendly **3-page A4 / US Letter** unpowered intake record and blank editable CSV ([j1506_first_article_intake.csv](j1506_first_article_intake.csv)) covering everything a builder starting with no hardware must verify on **one disconnected Mosrac J1506 sample** before buying twenty motors, machining metal, or energizing a bench.

> [!IMPORTANT]
> **Unpowered external intake only.**
> - **NO electrical power, NO tests on people, NO external contact, NO made-up acceptance limits.**
> - **NO probing of unknown motor holes (not even smooth pins or screws)** and **NO DMM probing of rear electrical contacts (no ohms, no continuity, no diode mode, no insulation tester, no arbitrary "safe" voltage)** until written supplier permissions and procedures (`Q6` and `Q9`) are received.
> - All dimensions and hashes are read live from canonical repo sources (`config/actuator-evidence.json`, `qualification/oem.json`, `handcad/drives.py`, `slim/drives.py`, `slim/architecture/profile.json`).

## Layout (3 Pages on Both A4 & US Letter, ID-for-ID Match with CSV)

- **Page 1 — Identity Header, Annotated CAD Datum Views & "What to Verify on One Sample":**
  - Blank sample & `0.001 mm` micrometer / optical gauge header.
  - Three vector CAD datum views drawn directly from live repo coordinates:
    1. **Side section (`+X` output right, `-X` rear left):** unambiguous **fixed front housing shoulder (`X = +9.45`) vs output extremity (`X = +9.55`, `0.10` proj)**; both published toleranced axial dimensions (**`5.00 +0/-0.07`** and **`14.80 ±0.10`** from fixed shoulder); `7.20` ear station from fixed shoulder (`7.30–8.80` derived from output); `10.30` bare rear-of-ear + `<= 1.30` max termination = `<= 11.60` (`0.40` running gap inside `1.70` Slim tail reserve); `2.20 MAX` conservative engagement limit (STEP shows `2.40` through-flange with no floor; whether actual holes are blind or through and min usable full thread are unknown — **NO probing**); First-Angle viewing arrows.
    2. **Output face (looking `-X`: `+Y` right, `+Z` up):** arrowheads on axes, `5× M1.6×0.35` on `Ø10.20 ± 0.01` PCD, **`BLANK (+Z)`** clear outside rim, `4× M1.6` ears on `Ø19.20 ± 0.01` PCD.
    3. **Rear face (looking `+X`: `+Y` LEFT, `+Z` up):** arrowheads on axes, `handcad/drives.py::PAD_CENTRES` (`Z = ±5.3`, `Y = +3, +1, -1, -3 mm`, `Ø1.0` — marked **`CAD MODEL PADS ONLY`**) with leader callouts clear of the barrel ring (`Green 485-`, `Yellow 485+`, `Black P-`, `Red P+` upper L→R; reversed lower L→R; clocking vs `+Z` blank and pass-through marked **UNCONFIRMED**).
  - Plain-language **"What to Verify on One Sample"** table separating Published Drawing Facts (incl. title block `SUS304` material, `100:1` ratio), CAD/STEP Assumptions, and Unconfirmed/Blocked items, plus 5 handling rules.
- **Page 2 — Unpowered External Measurements & Visual Checks (`ID-01..02`, `DIM-01..10`, `SLIM-01..04`, `ELEC-01..02`, `CTRL-01`):**
  - 19 spacious pen-friendly rows (`Reading 1`, `Reading 2`, `Reading 3`, `±Uncert.`, `Result`), clearly highlighting `DIM-09` (`2.2 MAX` output holes), `ELEC-02` (electrical probing), and `CTRL-01` (bus-control prerequisite) as **HOLD**.
- **Page 3 — Nine Mandatory Written Supplier Questions (`SUP-01..09`), Six Hold Gates (`GATE-01..06`), Disposition Sign-Off & Cross-Links:**
  - Exact 1-to-1 `item_id` parity with [j1506_first_article_intake.csv](j1506_first_article_intake.csv) (34 rows total), commercial `Q10` noted separately, separated fastener sorting gates (`S1r 2.80–3.10`, `S2e/S4t 3.80–4.05`, `S3c 3.80–4.10`, ear `<= 0.05`, `S8/S8p`), and cross-links to existing repo forms.
  - Disposition options (`HOLD`, `READY FOR SUPPLIER REVIEW`, `READY FOR SEPARATE BENCH REVIEW (NO power)`) explicitly state that this unpowered intake alone **never** clears a 20-unit order or energization — all gates are prerequisites only.

The outline calculator (`oem.py --log`) reports individual bands/screens and exits incomplete while Q9 is held. A passing axial lead budget is not a route, fit or motor approval.

## Generate & Verify

From `hands/hand20`:

```sh
python -m qualification.motor_intake.form --out OUT --png --dpi 150
python -m pytest -v qualification/motor_intake/test_motor_intake.py
```

Generated PDFs and PNGs are not committed to git; only the portable generator, tests, and blank editable CSV live here.
