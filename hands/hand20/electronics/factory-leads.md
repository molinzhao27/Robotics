# Optional Factory-Leaded Motor Path (No User Soldering)

**Status: OPTIONAL ARCHITECTURE & TRIAL SCREENING NOTE — HOLD PENDING ONE J1506 SAMPLE & WRITTEN SUPPLIER REPLY (`Q4`, `Q6`, `Q10`).**
All clearance numbers below are **preliminary hand-specific trial constraints** (not OEM data, not an accepted safe part, and not mandatory procurement restrictions). No connector SKU, pinout, wire gauge, grommet offset, axial exit projection, or built-in sensor specification is inferred from product photos.

## 1. Evidence Update vs. Current CAD Model

- **User-provided J15 product page photos:** Hero image (`15 mm` heading, `J1506` `16 × 19` table) shows a pre-attached single 4-wire pigtail (red/black/yellow/green) ending in a small white 4-position inline plug. Rear thumbnail shows a closed, smooth circular rear end with a small dark cable grommet set off-center near the rim (unscaled — do not infer dimensions, pin order, or exit angle).
- **Gross envelope vs. usable space:** The frozen Slim CAD model (`slim/drives.py`, `slim/wiring/`) reserves `1.70 mm` axial behind the rear face and `R ≤ 7.95 mm` radially as a **gross envelope only**. At `R 7.95 × 1.30 mm`, the little-DIP envelope leaves only `0.396 mm` to a moving pad before mesh allowance.
- **No claim of compliance:** There is no claim that the photographed motor meets the trial screens below or that the full electrical run fits without physical sample measurement.

## 2. Preliminary Hand-Specific Trial Constraints (Intact Hoop & Detached-Carrier Assembly)

- **Robust fixed-exit screen (including measurement uncertainty):** Screen a fixed rear exit/boot to outer radius **`≤ 7.60 mm`** and total rear projection **`≤ 1.30 mm`** (including uncertainty), retaining the existing `tail_gauge`. Across all 44 supplied motion paths, this maintains a `≥ 1.400 mm` local obstruction floor after `0.40 mm` gap, mesh, and trajectory bounds. Any larger measured sample requires individual CAD checking.
- **Why an axial boot or bundle is a major hold:** A `0.63 mm` trial lead starting `0.70 mm` behind the rear face with `1 mm` straight exit and a `4× OD` inner bend budget requires **`4.85 mm`** axial projection.
- **Preferred detached closed-carrier assembly (no hoop cut):** Pass the intact motor plug **through the detached yoke BEFORE the motor** with the plug's long axis parallel to local `X` (along the bore), park the plug well behind, and hold leads straight through cheek assembly. All 16 actual bores provide `≥ 8.044 mm` radial room.
- **Plug transverse diagonal screen:** **`≤ 14.80 mm`** when recentered (covers `R 7.95 mm` + `0.25 mm` centering + `0.30 mm` handling per side), or **`≤ 13.94 mm`** without recentering if inline.
- **Little-DIP inward side-exit flat pigtail screen (little-DIP local `YZ`):**
  - Exit **inward across the rear face** from the `+Y` rim toward `-Y`: single protected strip **`≤ 4.00 mm` wide × `≤ 0.70 mm` thick** (including wrap), center `0.86 ± 0.05 mm` behind rear, origin radius `6.00–6.50 mm` at `+Y ± 12°`, heading inward within `±3°`.
  - Across 44 stock paths, the first `17.25 mm` flat has `≥ 0.432 mm` rigid clearance after motion and mesh allowance.
  - **Clocking sensitivity:** Opposite clocking clips the moving pad by `2.264 mm³` at `contact_little`; an outward-facing `3 mm` straight exit hits the uncut seat. Confirm clocking in an unambiguous rear-view drawing relative to a mounting ear.
  - **Temporary detached assembly:** `3 mm` straight + `Rc 3.25 mm` quarter-turn toward `-X` + `12.5 mm` axial requires a `20.61 mm` free lead and OEM approval.

## 3. How to Retain Factory Plugs & Avoid User Soldering

Keep the existing **20 motors in 5 independent branches of 4** (`B1` thumb, `B2` index, `B3` middle, `B4` ring, `B5` little; 4 conductors per branch: `SUPPLY`, `RETURN`, `LINE1`, `LINE2`) and avoid hand-soldering by using an outsourced connectorized branch harness:

```
Bench box -> Palm interposer (J1-J5 -> J6-J10) -> Outsourced 4-wire branch harness
  -> Mating inline connector (supplier-confirmed SKU) <-> J1506 factory pigtail plug
```

- **Zero motor-through current assumptions:** Each motor taps off its branch trunk in parallel via the outsourced harness; do **not** assume internal rear contacts or factory pigtails support daisy-chain pass-through current.
- **Zero guessed connector SKUs:** Specify the mating connector only after Mosrac confirms the exact factory plug part number, pin order, and ratings in writing (`Q6`).
- **Outsourced crimping:** Have a contract harness house build the 5 branch harnesses once lengths and SKUs are verified.

## 4. Why a 20-Motor Star Home-Run Crowds & Stiffens the Fingers

Each of the 5 digits has **4 motors** (1 base motor in the palm + 3 moving distal motors: `MCP`, `PIP`, `DIP` for fingers; `CMC`, `MCP`, `IP` for thumb).

| Topology | Conductors crossing finger base (3 moving motors) | Conductors per finger total (all 4 motors) | Total conductors at palm/wrist (20 motors) | Practical effect |
|---|---:|---:|---:|---|
| **Shared 4-wire parallel trunk (current)** | **4 wires** (1 bundle) | **4 wires** (1 branch) | **20 wires** (5 branches) | Baseline fit; already tight in `1.35 mm` cheek chase (`6/15` crossings on `OUTER_X` HOLD). |
| **Star home-run (separate 4-wire lead per motor)** | **12 wires** (3× trunk) | **16 wires** (4× trunk) | **80 wires** (4× trunk) | Crowds the base joint 3×–4×, adds bending stiffness/drag across spread & MCP, and exceeds the current `17.6 mm` wrist duct and `10`-header interposer. |

**Recommendation:** Keep the **5 shared 4-wire trunks** (one per digit) rather than running 20 individual star home-runs back to the palm/wrist.

## 5. FAQ: Do I Need to Buy External Magnetic Encoders Now?

**No — do not order external magnetic encoders yet.**

- **What public Mosrac sources actually state:**
  - Mosrac's general dexterous-hand overview (`https://www.mosrac.com/index.html`) mentions integrated sensing and control across the broader hand-module range.
  - The specific J1506 drawing `J01506-00000 V1.0` (`https://www.mosrac.cn/uploads/pdf/j1506-motor-catalog.pdf`) lists `100:1`, `24 V`, and `RS485`, but **omits all encoder/sensor specifications**.
  - The magnetic-encoder recommendation on the J15 series page (`https://www.mosrac.com/products/dexterous-hand-modules/j15-series-cycloidal-module.html`) explicitly discusses **direct-drive** configurations, not J1506's internal sensing.
- **Do not infer feedback from indirect clues:** Never assume built-in magnetic sensing or usable closed-loop position readback from published accuracy/backlash numbers, product photos, or 4-wire lead count.
- **Action:** Wait for Mosrac's written reply to `Q4` (closed-loop angle commands and measured position readback over RS485 without an external encoder, sensor type, motor- vs. output-side location, power-off absolute recovery vs. homing, resolution, and update rate) and verify on 1 evaluation sample before deciding whether any external sensing is needed.
