# Contour Under-Nail Fingertip Fastener Candidate Sizing (`contour/tip_fasteners`)

**Candidate Sizing Only — No Approval or Physical Qualification Implied.**
Reconciled to the final Opus dorsal-tang fingertip joint (`hands/hand20/contour/fork_revision`, merged at `004dcacc` / `b1809453`). **No physical fastener lot, PA12-on-7075-T6 coupon test, tightening torque cap, or threadlocker/adhesive recipe is established or approved.**

---

## 1. Verified ISO 4762 / DIN 912 `M1.6 × 3` Envelope

Directly verified via HTTP 200 engineering tables ([Aramfix ISO 4762 Datasheet PDF](https://www.aramfix.com/content/files/i762caill/datasheet%20iso%204762.pdf), [Fuller Fasteners ISO 4762/12474](https://fullerfasteners.com/tech/iso-4762-12474-specifications-hex-socket-cap-screws/), [Fasten.it DIN EN ISO 4762](https://www.fasten.it/en/norms/norm/din_en_iso_4762)):

- Thread: `M1.6 × 0.35`, full thread at `l = 3 mm`
- Length `l`: `2.80–3.20 mm` (`3.00 ± 0.20 mm`, ISO 4759-1 Product Grade A)
- Head OD `d_k`: `2.86–3.00 mm` plain / **`3.14 mm` max knurled/grooved**
- Head height `k`: `1.46–1.60 mm`
- Under-head fillet diameter `d_a max`: **`2.00 mm`**
- Bearing face diameter `d_w min`: **`2.72 mm`**
- Hex socket `s`: `1.50 mm` nominal (`1.52–1.58 mm`), depth `t_min = 0.70 mm`, wall `w_min = 0.55 mm`
- **Unresolved on supplier pages (inspect on physical lot):** under-head incomplete thread runout (`a_max`) and ISO 4753 screw point chamfer.

---

## 2. Candidate Supplier Listings (`candidates.json`)

| Candidate | Supplier & Part Number | Material / Finish | Verification Status | Direct Link |
|---|---|---|---|---|
| **Aspen A4** | Aspen Fasteners `ME242-016035X3-001000` | A4 Stainless, uncoated | **HTTP 200 direct verified** (`M1.6×0.35×3`, `dk=2.86–3.0`, `k=1.46–1.6`, `s=1.52–1.56`, `t=0.7`) | [Aspen ME242](https://www.aspenfasteners.com/m1-6-0-35-x-3mm-din-912-iso-4762-metric-hex-socket-head-cap-screws-a4-stainless-steel/) |
| **Aspen 12.9** | Aspen Fasteners `ME266-016035X3-00200` | Class 12.9 Steel, plain | **HTTP 200 direct verified** (same verified dimensions; uncoated corrosion & torque unqualified) | [Aspen ME266](https://www.aspenfasteners.com/m1-6-0-35-x-3mm-din-912-iso-4762-metric-hex-socket-head-cap-screws-class-12-9-steel-plain/) |
| **MISUMI NBK Steel** | MISUMI / NBK `SNS-M1.6X3` | Steel | **HTTP 200 partial (JS shell)** — SKU & `M1.6` confirmed; dimensions unresolved via static HTTP | [MISUMI SNS-M1.6X3](https://us.misumi-ec.com/vona2/detail/221000236376/?HissuCode=SNS-M1.6X3) |
| **MISUMI NBK SS** | MISUMI / NBK `SNSS-M1.6X3` | Stainless Steel | **HTTP 200 partial (JS shell)** — SKU & `M1.6` confirmed; dimensions unresolved via static HTTP | [MISUMI SNSS-M1.6X3](https://us.misumi-ec.com/vona2/detail/221000348314/?HissuCode=SNSS-M1.6X3) |
| **Accu (unverified)** | Accu `SSCF-M1.6-3-A2` / `A4` / `A2-BL` | A2 / A4 (search-indexed only) | **HTTP 403 bot-blocked** — canonical URLs resolved from search only; manual browser check required | [Accu 3780-SSCF-M1-6-3-A2](https://www.accu.co.uk/metric-cap-head-screws/3780-SSCF-M1-6-3-A2) |

---

## 3. Independent CAD Measurement & Retained Limits (All 4 Digits)

Measured directly from final Opus STEP exports (`metal_{index,middle,ring,little}_{distal_fork,distal_tip,tip_screw}.step`, identical across all four digits; `0.000 mm³` solid overlap on all pairs):
- **Tip (`distal_tip`, PA12-MJF assumed):** `Ø3.30 mm` counterbore (`2.125–2.325 mm` deep), `z = 3.80 mm` seat (`1.10 mm` bearing floor), `Ø1.80 mm` clearance hole with **`0.20 × 45°` top break (`Ø2.20 mm` mouth)** confirmed present.
  - **Worst-case radial fit:** `Ø3.30` vs knurled `d_k max = 3.14 mm` gives `+0.16 mm` diametral (`+0.08 mm` radial) clearance.
  - **Head fillet & bearing land:** `Ø2.20 mm` mouth clears `d_a max = 2.00 mm` by `+0.20 mm` diametral while retaining **`2.009 mm²`** flat bearing land at `d_w min = 2.72 mm` (`0.260 mm` radial; `1.835 mm²` / `0.235 mm` radial if clearance hole is `Ø1.85 mm`).
- **Fork (`distal_fork`, 7075-T6 assumed):** tang top `z = 2.70 mm`, `0.20 × 45°` top lead-in, **`2.20 mm` usable `Ø1.60 mm` thread zone** (`z = 0.50`), and **`2.55 mm` flat `Ø1.25 mm` blind pilot** (`z = 0.15`). *(Note: the printed PETG `fit_test_little_block.step` uses a single `Ø1.35 × 2.65 mm` hole for fit-checking only.)*
  - **Limited thread-end manufacture:** Nominal `l = 3.00` (`eng = 1.90 mm`) leaves `+0.30 mm` to the `2.20 mm` step and `+0.65 mm` to the `2.55 mm` pilot bottom. At ISO `l_max = 3.20 mm` (`eng = 2.10 mm`; `2.15 mm` at `floor = 1.05 mm`), a literal `2.20 mm` thread stop with a `0.30 mm` thread-mill dead zone binds (`-0.20 mm`). Standard Form C (`2.5P`) taps bind even at nominal `3.00 mm`. Thread-mill full depth into the `2.55 mm` flat pilot (or screen screw lengths to `l <= 3.05 mm` with a Form E bottoming tap).
  - **Near-tensioner wall:** `0.66 mm` nominal (CNC 7075-T6 only; inspect on first-article coupon).
- **Swept `+Z` Driver Access & Service:** True 3D OCCT sweep along `+Z` from socket bottom (`z = 4.70 mm`) clears `distal_tip` and `distal_fork` with `0.000 mm³` overlap for a `1.50 mm` hex key and cylindrical driver shafts up to `Ø3.20 mm` (`Ø3.40 mm` negative control caught). Service requires removing or folding back the fingertip nail/glove cover (`1.615–2.094 mm` dorsal cover above `z = 5.40 mm`).
- **Torque & Adhesive Hold:** **UNQUALIFIED.** Tightening torque in `1.10 mm` PA12-MJF over a blind `M1.6` 7075-T6 hole and any threadlocker/adhesive require physical coupon strip, creep, and compatibility tests.

---

## 4. Reproducible Audit Command

```sh
python3 hands/hand20/contour/tip_fasteners/audit.py
```
Writes `audit_results.json` and verifies all 7 real-dimension parametric negative controls (`NC1–NC7`).
