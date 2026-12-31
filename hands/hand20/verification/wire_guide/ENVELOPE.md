# 3D Finite-Width Flat Sleeve Envelope Verification (`ENVELOPE.md`)

> **Exploratory Study (Pre-New-Plate Geometry, Unqualified):** Evaluated on earlier `plate_*_mcp_back` / `plate_*_mcp_clamp` geometry (`base100`, prior to newer Plate cover updates). Nominal CAD/wire-model envelope study only — **no physical print, bench dry-fit, or qualification is claimed.**

Evaluates the actual 3D finite-width envelope of a `0.06 mm` (`2.4 mil`) PTFE/Kapton flat floating sleeve around 4× `Ø0.63 mm` round wires (`PITCH = 0.75 mm`, open ends at `s ∈ [0.15, 0.85]`) inside the `1.350 mm` Slim MCP chase (`-10.850` to `-9.500 mm`), screened across all 4 MCP crossings (`0°, 45°, 76°, 80°, 95°`) against real adjacent rigid metal, cheeks, screws, motors, taps, mechanical covers, and other wires.

## Cross-section & seam specs tested
- **Tube + `-X` lap seam (`SPEC_TUBE_LAP`):** `wall = 0.06 mm`, internal ease `0.03 mm` X / `0.08 mm` Y–Z per side, `-X` lap `0.06 mm` → **`total_X = 0.87 mm`**, nominal `total_YZ = 3.16 mm` (expands dynamically up to **`4.75 mm`** when wires fan in Y–Z!).
- **Lateral heat-seal pinch seam (`SPEC_PINCH_SEAM`):** adds `+0.40 mm` lateral flange per edge → nominal `total_YZ = 3.96 mm` (even wider under Y–Z fan-out).

## Key 3D findings & deficiencies exposed
1. **3D mechanical cover interference (`plate_*_mcp_back` / `plate_*_mcp_clamp`):**
   - `middle_mcp`: **`0.0000 mm` direct contact/clash** with `plate_middle_mcp_back` (both `nominal` and `alt ±0.10 mm`)!
   - `index_mcp`: `0.0166 mm` (`plate_index_mcp_back`); `ring_mcp`: `0.0353 mm` (`plate_ring_mcp_back`); `little_mcp` (`alt ±0.10`): `0.0172 mm` (`plate_little_mcp_clamp`).
2. **Dynamic Y–Z ribbon fan-out (`3.84 mm` wire span → `4.75 mm` sleeve width) & `52.8°` twist:**
   - The 4 wires do not stay at a fixed `2.25 mm` center-to-center width during flexion; they fan out to `3.84 mm` (`+1.59 mm` wider than nominal!) and twist `52.8°` over `s ∈ [0.15, 0.85]`. A tight `3.16 mm` flat tube will laterally pinch/constrict the strands unless enlarged, which worsens cover contact.
3. **Discrete cheek `0.40 mm` target vs intentional seat/termination contacts:**
   - With `0.03 mm` internal ease + `0.06 mm` film (`+0.09 mm` cheek-side intrusion), `nominal` holds `0.430–0.460 mm` across all 4 MCPs, **but `middle_mcp` `alt ±0.10 mm` drops to `0.3872 mm` (`< 0.40 mm`)**.
   - **Counterexample (`alt ±0.20 mm`, kicked):** drops to **`0.2618 mm` at `80°`** and **`0.2407 mm` at `95°`** against `middle_mcp_cheek`.
   - **Adjacent rigid metal / bores / screws / other wires:** All clear (`>= 1.386 mm` metal on `little_mcp` to `ring_mcp_link`, `> 1.50 mm` on index/middle/ring and all other wires).
4. **Free-to-slide vs locked longitudinal slip:**
   - `middle_mcp` requires **`2.900 mm` of relative longitudinal slip** between wire 0 and wire 3 across `0 → 95°`.
   - Locking strands to equal length collapses `min_R` from `8.54 mm` → **`3.89 mm`**, doubles outer-jacket strain from `3.69%` → **`8.10%`**, and drives residual to `0.390` (severe kinking).

## Reproduce
```sh
timeout 600 nice -n 15 taskset -c 0 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 python -B -m verification.wire_guide.envelope \
  --out out/sleeve_envelope_report.json --stl out/middle_mcp_sleeve_mockup.stl
timeout 180 nice -n 15 taskset -c 0 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 python -B -m unittest -v verification.wire_guide.test_wire_guide verification.wire_guide.test_envelope
```

## What to measure cold on the bench
1. Actual OD of candidate 28 AWG wire (`<= 0.63 mm`?) and actual flattened thickness + seam step of candidate PTFE/Kapton tubing (`<= 0.81 mm` seamless / `<= 0.87 mm` lap).
2. Cold dry-fit inside `plate_middle_mcp_back` at `0°, 45°, 80°, 95°` (check for `-X` cover rub or pinch).
3. Manual pull-force / slip check on wire 0 vs wire 3 through the sleeve at `45°` and `95°` to verify `>= 2.9 mm` free longitudinal slip without snagging at `s = 0.15 / 0.85` open ends.
4. Lateral lumen width (`3.16 mm` vs `4.75 mm` fan-out) to verify whether a fixed `~3.2–3.5 mm` tube causes wire-over-wire riding inside the sleeve during bend.
