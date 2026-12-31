# Single-Finger Spread-Zero Alignment & Setup Fixture (Unpowered)

**Holds any removed Slim finger module (`index`, `middle`, `ring`, `little`) on its machined `palm.seat()` datum so spread zero can be measured to `≤ 0.07°` (within the `0.10°` calibration budget) and tightened through all `5 × M1.6×3` spread rotor screws on the bench — before a motor is ever energized.**

* **Distinct scope:** This is a single-finger spread-zero carrier for removed bench-built digits (Phase B of `verification/assembly/SEQUENCE.md`). It is separate from the single-J1506 lateral-play fixture and screw-sorting gauge plate.
* **No print-as-datum claim:** The Kobra X PETG carrier **only holds the finger**. Every precision reference is **metal-to-metal** against the machined `palm.seat()` (`+X = +8.90 mm` flat and `+7.25 mm` tab step) and the machined `MCP`/`PIP`/`DIP` `+X = +11.20 mm` output root faces.
* **Immune to tip & cheek changes:** Printed fingertips (`*_dip_tip`) and printed cheeks (`*_cheek`, on `-X`) are never touched (`≥ 13.19 mm` clear of carrier) and never used as datums.

## Carrier & Bench Hardware

| Item | Spec | Role / Clearance |
|---|---|---|
| **Printed carrier** | `spread_setup_carrier.stl` / `.step` (PETG, Kobra X, `-Z` flat down, **zero supports**, `~7.0 cm³`) | Holds `palm.seat()` at `Z = -1.75`; max `+X = +8.30` stays **`0.60 mm` inboard** of `palm.seat()` `+8.90` flat. `1.40 mm` (`3.3` beads) wall around inserts. |
| **Inserts (2×)** | `ruthex RX-M2x4` at `(±5.30, -15.20)` | Same pattern as `palm_frame`; press flush with `≤ Ø3.7 mm` tip. |
| **Seat bolts (2×)** | `M2×6` (`SLH-M2-6`) + `Wera 2054` (1.3 hex Ø3.0) | Clamps `palm.seat()` flush to `Z = -1.75` (`2.50 mm` clear of carrier). |
| **Rotor driver** | `Wiha 26704` or `Wera 2067 TX 4` (Ø2.5 × 40, plain tip) | 100% open `+Z` access to all `5 × M1.6×3` spread rotor screws (`13.18 mm` clear of carrier). |
| **External Datum A** | Surface plate + ground steel parallel (`≥ 18 mm` tall, `150 mm` long) | Registers directly against machined `palm.seat()` `+X = +8.90` flat (`0.000 mm` contact, `0.60 mm` clear of print). |
| **Primary instrument** | `0.01 mm` Dial Test Indicator (DTI) on surface gauge | Sweeps `palm.seat()` datum (`+8.90` / `+7.25`) and `MCP`/`PIP`/`DIP` `+X = +11.20` faces. |
| **Go/No-Go alt** | `2.30 mm` gauge block (or `2.00 + 0.30` feeler stack) + `0.05 mm` feeler | Spaces ground parallel from `palm.seat()` `+8.90` to nominal `+11.20` plane; `0.05 mm` feeler = NO-GO. |

## Unpowered Bench Procedure

1. **Mount finger:** Bolt the removed finger's `palm.seat()` onto the carrier (`2 × M2×6`, `Wera 2054`). All 4 ear screw heads (`2.01 mm` clear), spread motor (`2.00 mm` clear), and rear wire tail (`1.25 mm` clear) hang freely in the open bay; hanging base loom exits `-X`.
2. **Register external parallel to Datum A (metal-to-metal):** Set the carrier on a surface plate (clamp via the two `-X` M4 holes or 1-2-3 block). Slide the ground steel parallel against the machined `palm.seat()` `+X = +8.90` flat (`0.60 mm` clear of print). Verify with the `0.01 mm` DTI that `seat(Y=+6.0) − tab(Y=-14.5) = 1.65 ± 0.01 mm` (`20.5 mm` span → `≤ 0.056°` datum error).
3. **Hold finger straight:** Rest the `130 mm` ground bend-zero bar across the three Ø16 barrels (`MCP`, `PIP`, `DIP`) so bend angles stay at zero.
4. **Sweep machined `+X = +11.20` root faces:** Traverse the DTI along the external parallel to `MCP` (`Y = 24.0`), `PIP` (`Y = 55.2–74.0`), and `DIP` (`Y = 77.7–101.3`).
   - Nominal step from `palm.seat()` `+8.90` to `MCP`/`PIP`/`DIP` `+11.20` is **`+2.30 mm`**.
   - **Spread zero error:** `θ_spread = atan((x_DIP − x_MCP) / L_MCP_DIP)` and `θ_total = atan(((x_DIP − x_seat) − 2.30) / Y_DIP)`.
   - **Link straightness check:** `x_PIP` should lie within `±0.05 mm` of the `MCP → DIP` line.
5. **Adjust & lock on the bench:** With the 5× plain `SNZCXS-M1.6-3` spread rotor screws lightly snugged (never `-ALK`), nudge the yoke within its hole float until `|x_DIP − x_MCP| ≤ 0.05 mm` and `|(x_DIP − x_seat) − 2.30| ≤ 0.05 mm`. Torque all 5 screws to `0.10 N·m` from `+Z` (`Wiha 26704` / `Wera 2067 TX 4`), re-sweep to confirm zero shift, and apply a witness mark.

## Deterministic Uncertainty Budget (All 4 Fingers)

No synthetic probabilities. Based on `0.01 mm` DTI (`0.02 mm` worst-case difference) and `20.5 mm` two-step machined seat registration (`0.056°`). Report bench readings at realistic `0.05 mm` / `0.05°` resolution.

| Finger | `Y_DIP` (mm) | `MCP→DIP` span | DTI total worst (`deg`) | `0.10°` signal at DIP | `3.80°` uncal fault at DIP | `0.05 mm` feeler equiv |
|---|---:|---:|---:|---:|---:|---:|
| `index` | 95.30 | 71.31 | **0.068°** (≤ 0.10°) | 0.166 mm | 6.32 mm | 0.040° |
| `middle` | 101.30 | 77.30 | **0.067°** (≤ 0.10°) | 0.177 mm | 6.72 mm | 0.037° |
| `ring` | 95.27 | 71.27 | **0.068°** (≤ 0.10°) | 0.166 mm | 6.32 mm | 0.040° |
| `little` | 77.74 | 53.74 | **0.071°** (≤ 0.10°) | 0.136 mm | 5.16 mm | 0.053° |

### What Is Explicitly NOT Achievable
* **Printed Kobra X go/no-go gauge:** `±0.20 mm` PETG tolerance gives **`0.48°`** over the 24 mm yoke and **`0.15°`** over the 77 mm middle chord — fails the `0.10°` budget.
* **Plain handheld digital caliper:** lacks square registration to `palm.seat()` and introduces `≥ 0.10 mm` jaw-yaw error (`> 0.24°`).

## Commands & Staged Outputs

```sh
PYTHONPATH="hands/hand20/verification/tolerances/setup:." \
  python3 -m fixture --hand hands/hand20 --cad --stage .work/zero29

HAND20=hands/hand20 PYTHONPATH="hands/hand20/verification/tolerances/setup:." \
  python3 -m pytest -v hands/hand20/verification/tolerances/setup/test_setup.py
```

Staged CAD exports (`STEP`/`STL` + `setup_results.json`): `.work/zero29/`.
