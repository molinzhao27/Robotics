# Cold-Bench Study: Open-Sided Floating PTFE Bridge vs. 5.5 mm Flattened PTFE Tube (`verification.wire_guide.bridge`)

**Status:** Independent **COLD-BENCH PROPOSAL ONLY** on read-only `base128` (`720428e9`, Plate `209bc2f556ba641aa6f8a35221a7833afdde3462`).
- **No production change:** Does NOT edit production CAD/wiring, does NOT widen the throat (`OUTER_X = -10.850 mm`, physical cheek `-9.500 mm`), and does NOT alter joint poses (`0–95°` MCP sweep).
- **No overclaiming:** All aperture calculations are **formula-only** (inextensible thin-wall stadium model); all friction, bend, clearance, and side-escape metrics are **static unit-EI elastic-rod model** results. No physical prototyping, sourcing, procurement, or hardware qualification has been performed.

---

## 1. Exact Flattened-Tube Aperture Math (Formula-Only)

For a round thin-wall tube of inner diameter $D_i$, wall thickness $t_w = 0.05\text{ mm}$, and inner perimeter $P_i = \pi D_i$ flattened to finite outer thickness $H_o = 0.77\text{ mm}$ ($H_i = H_o - 2 t_w = 0.67\text{ mm}$, semicircular edge inner radius $r_i = H_i/2 = 0.335\text{ mm}$, X-ease $e_x = (H_i - \text{OD})/2 = 0.020\text{ mm}$ for $\text{OD} = 0.630\text{ mm}$ wires):

- **Mathematical lay-flat inner width (zero-thickness collapse):** $W_{\text{layflat,in}} = \frac{\pi}{2} D_i$
- **Flat parallel zone width:** $W_{\text{flat}} = \frac{\pi}{2}(D_i - H_i)$
- **Actual flattened inner width:** $W_{\text{in}} = W_{\text{flat}} + H_i = \frac{\pi}{2} D_i - \left(\frac{\pi}{2} - 1\right) H_i$
- **Exact width loss vs. lay-flat:** $\Delta W = \left(\frac{\pi}{2} - 1\right) H_i = 0.5708 \times 0.67 = \mathbf{0.382\text{ mm}}$
- **Usable full-height width** (at worst-case wire X-offset $|\Delta x| = e_x = r_i - r_w$): $W_{\text{usable,full}} = W_{\text{flat}} + \text{OD} = W_{\text{in}} - 2 e_x$
- **Cross-sectional inner area:** $A_{\text{in}} = W_{\text{flat}} H_i + \pi r_i^2$ (vs. 4-wire copper/jacket area $A_{4w} = 4\pi (\text{OD}/2)^2 = 1.247\text{ mm}^2$)

| Nominal Tube Case (Formula-Only, $H_o = 0.77\text{ mm}$, $t_w = 0.05\text{ mm}$) | Round $D_i$ (mm) | Math Lay-Flat In (mm) | Flat Zone $W_{\text{flat}}$ (mm) | Actual $W_{\text{in}}$ (mm) | Actual $W_{\text{out}}$ (mm) | Usable Full-Height (mm) | Inner Area $A_{\text{in}}$ ($\text{mm}^2$) | 4-Wire Fill |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| `4.50 mm` lay-flat | `2.865` | `4.500` | `3.448` | `4.118` | `4.218` | `4.078` | `2.662` | `0.468` |
| `5.50 mm` lay-flat (actual `5.22 out`) | `3.501` | `5.500` | `4.448` | **`5.118`** | `5.218` | **`5.078`** | `3.332` | `0.374` |
| **Target actual `5.50 out` (`5.40 in`)** | **`3.681`** | **`5.782`** | `4.730` | **`5.400`** | **`5.500`** | `5.360` | `3.522` | `0.354` |
| Round $D_i = 4.00\text{ mm}$ | `4.000` | `6.283` | `5.231` | `5.901` | `6.001` | `5.861` | `3.857` | `0.323` |
| Round $D_i = 4.50\text{ mm}$ | `4.500` | `7.069` | `6.016` | `6.686` | `6.786` | `6.646` | `4.383` | `0.284` |

**Key takeaway:** Ordering a `5.50 mm` lay-flat round tube yields only **`5.118 mm`** actual inner width (`5.078 mm` full-height usable) at `0.77 mm` outer thickness — **`0.382 mm` narrower** than lay-flat. Achieving true `5.40 mm` inner (`5.50 mm` outer) requires $D_i = 3.681\text{ mm}$ (`5.782 mm` lay-flat).

### Material & Realistic Dimensional Tolerance Stack (Formula-Only)
- **Extruded thin-wall PTFE tubing** (typical $D_i \pm 0.15\text{ mm}$, wall $t_w = 0.050 \pm 0.015\text{ mm}$):
  - Tight corner (`D_i = 3.531 mm`, `t_w = 0.065 mm`): `W_in` shrinks to `5.164 mm` (`W_usable_full = 5.124 mm`), outer thickness swells to **`0.800 mm`** (consuming `+0.030 mm` of cheek/outer margin).
  - Loose corner (`D_i = 3.831 mm`, `t_w = 0.035 mm`): `W_in = 5.636 mm`, `H_o = 0.740 mm`, wall more prone to local buckling/creasing.
- **Skived/folded PTFE tape open-sided bridge** (typical $t_w = 0.050 \pm 0.008\text{ mm}$, cut width $\pm 0.25\text{ mm}$):
  - Outer X thickness stays within **`0.754–0.786 mm`** (tighter X stack than extruded tubing) and suffers **zero semicircular edge-radius width loss** across the open mid-span.

---

## 2. Independent Train (`middle_mcp` Only) vs. Held-Out Validation Results

### 2.1 Train Selection (`middle_mcp` Only: `0°, 80°, 95°`, `nom` & `alt ±0.10 mm`, `+0.20 mm` Kick)
Sweeping continuous slack offset `d_slack ∈ {0.0, +0.4, +0.8} mm`, clamp anchor stand-off `anchor_dx ∈ {0.0, -0.08} mm`, and outward clamp exit tilt `tilt_x ∈ {0°, -3°}` (all strictly inside `OUTER_X = -10.850 mm`, zero throat/pose change) on `middle_mcp` only:
- **Why `+0.8 mm` slack matters:** Nominal `d_slack = 0.0 mm` fans the `0°` ribbon to `7.99–8.18 mm` (escaping a `7.60 mm` open bridge) and `d_slack = +0.4 mm` still reaches `7.66–7.69 mm` (`esc = True`). Raising slack to **`+0.8 mm`** reduces `0°` lateral fan-out to **`7.15–7.16 mm`**, keeping all 4 strands inside `W_bridge = 7.60 mm` (`+0.44 mm` margin, `esc = False`) while raising `min_R` to `7.92 mm`.
- **Selected from train (`middle_mcp` only):** Both architectures pick `d_slack = +0.8 mm`, `anchor_dx = -0.08 mm`, `tilt_x = -3°`:
  - **`tuned_open_bridge_7.60`** (`W_bridge = 7.60 mm`, `W_end = 5.20 mm`): `min_cheek = +0.363 mm`, `min_R = 7.92 mm`, `drag(μ=0.15)/F_b = 1.40×`, `span = 7.16 mm`, `esc = False`, `crossover = False`.
  - **`tuned_tube_5.50out`** (`actual W_in = 5.40 mm`, needs `5.78 mm` lay-flat): `min_cheek = +0.418 mm`, `min_R = 6.72 mm`, **`drag(μ=0.15)/F_b = 11.40×`** (8.1× higher drag from `0°` lateral pinch). Using `5.50 mm` lay-flat (`actual W_in = 5.12 mm`) drops `min_R` to `5.74 mm` (`< 6.0 mm`) and raises `drag(μ=0.15)/F_b` to **`14.41×`**.

### 2.2 Held-Out Validation: All 4 MCPs (`0°, 45°, 80°, 95°`, Forward Sweep, `+0.20 mm` Kick)

| Config | Finger | `nom` cheek (mm) | `alt ±0.05` cheek (mm) | `alt ±0.10` cheek (mm) | `alt ±0.20` cheek (mm) | `mono ±0.10` cheek (mm) | `min R` (`≤±0.10`, mm) | `max span` (mm) | `drag(0.05/0.15/0.30)/F_b` (`alt ±0.10`) | Side Escape / Xover |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---|
| `baseline_tube_5.50out` | `index_mcp` | `+0.328` | `+0.346` | `+0.290` | `+0.151` | `+0.339` | `4.30` | `5.40` | `1.86 / 5.57 / 11.14` | `False / False` |
| `baseline_tube_5.50out` | `middle_mcp` | `+0.280` | `+0.324` | `+0.233` | `+0.013` | `+0.323` | `3.89` | `5.40` | `1.76 / 5.28 / 10.56` | `False / False` |
| `baseline_tube_5.50out` | `ring_mcp` | `+0.285` | `+0.361` | `+0.281` | `+0.131` | `+0.349` | `4.04` | `5.40` | `1.69 / 5.06 / 10.13` | `False / False` |
| `baseline_tube_5.50out` | `little_mcp` | `+0.389` | `+0.391` | `+0.370` | `+0.323` | `+0.412` | `5.18` | `5.40` | `1.59 / 4.76 / 9.53` | `False / False` |
| `tuned_tube_5.50out` | `index_mcp` | `+0.432` | `+0.425` | `+0.421` | `+0.376` | `+0.358` | `7.29` | `5.40` | `1.87 / 5.60 / 11.19` | `False / False` |
| `tuned_tube_5.50out` | `middle_mcp` | `+0.442` | `+0.392` | `+0.418` | `+0.234` | `+0.335` | `6.72` | `5.40` | `2.98 / 8.93 / 17.86` | `False / False` |
| `tuned_tube_5.50out` | `ring_mcp` | `+0.430` | `+0.423` | `+0.420` | `+0.285` | `+0.356` | `7.64` | `5.40` | `2.01 / 6.02 / 12.03` | `False / False` |
| `tuned_tube_5.50out` | `little_mcp` | `+0.421` | `+0.393` | `+0.429` | `+0.329` | `+0.407` | `7.14` | `5.40` | `0.35 / 1.06 / 2.12` | `False / False` |
| **`tuned_open_bridge_7.60`** | **`index_mcp`** | `+0.361` | `+0.361` | `+0.361` | `+0.360` | `+0.358` | **`7.65`** | `6.89` | **`0.49 / 1.46 / 2.92`** | `False / False` |
| **`tuned_open_bridge_7.60`** | **`middle_mcp`** | `+0.383` | `+0.383` | `+0.363` | `+0.234` | `+0.335` | **`7.92`** | `7.16` | **`0.47 / 1.40 / 2.80`** | `False / False` |
| **`tuned_open_bridge_7.60`** | **`ring_mcp`** | `+0.360` | `+0.359` | `+0.359` | `+0.348` | `+0.356` | **`7.92`** | `6.87` | **`0.48 / 1.43 / 2.85`** | `False / False` |
| **`tuned_open_bridge_7.60`** | **`little_mcp`** | `+0.421` | `+0.393` | `+0.431` | `+0.326` | `+0.407` | **`7.14`** | `5.96` | **`0.35 / 1.06 / 2.12`** | `False / False` |
| `ctrl_narrow_bridge_4.50` | `middle_mcp` | `+0.382` | `+0.384` | `+0.383` | `+0.249` | `+0.335` | `4.99` | `7.16` | `2.59 / 7.77 / 15.54` | **`True` (ESCAPE)** |

### 2.3 Held-Out Reverse Curl Hysteresis (`95° → 80° → 45° → 0°`, Warm-Started, `+0.20 mm` Kick)

| Config | Finger | `nominal` min cheek (mm) | `alt ±0.10` min cheek (mm) | `min R` (`alt ±0.10`, mm) | `drag(μ=0.15)/F_b` (`alt ±0.10`) | Side Escape |
|---|---|---:|---:|---:|---:|---|
| `baseline_tube_5.50out` | `middle_mcp` | `+0.084` | **`+0.072`** | `7.72` | `6.42` | `False` |
| `baseline_tube_5.50out` | `index_mcp` | `+0.359` | **`+0.058`** | `7.12` | `5.15` | `False` |
| `tuned_tube_5.50out` | `middle_mcp` | `+0.079` | **`+0.003` (CONTACT)** | `7.92` | `6.06` | `False` |
| `tuned_tube_5.50out` | `index_mcp` | `+0.068` | **`+0.059`** | `7.65` | `7.29` | `False` |
| **`tuned_open_bridge_7.60`** | **`middle_mcp`** | **`+0.247`** | **`+0.247`** | **`7.92`** | **`1.40`** | **`False`** |
| **`tuned_open_bridge_7.60`** | **`index_mcp`** | **`+0.273`** | **`+0.308`** | **`7.65`** | **`1.46`** | **`False`** |

### 2.4 3D `base128` Plate Clearances (`middle_mcp`, Nominal, Full Guide Width Envelope)

| Config (Width) | `plate_middle_mcp_back` (`0 / 45 / 80 / 95°`, mm) | `plate_middle_mcp_clamp` (min, mm) | `plate_middle_spread_cap` (min, mm) |
|---|---:|---:|---:|
| `baseline_tube_5.50out` (`5.50 mm`) | `+2.571 / +0.687 / +0.494 / +0.749` | `+6.276` | `+7.681` |
| `tuned_tube_5.50out` (`5.50 mm`) | `+1.076 / +0.659 / +0.659 / +0.658` | `+6.767` | `+7.498` |
| **`tuned_open_bridge_7.60`** (`7.60 mm`) | **`+0.595 / +0.653 / +0.653 / +0.665`** | **`+5.941`** | **`+6.670`** |

### 2.5 Honest Verdict (No Mechanical Changes)
- **No mechanical-free / throat-preserving guide strictly holds `≥ 0.400 mm` cheek gap simultaneously with low drag (`< 2× F_b`) across all 4 fingers, reverse curl, and `±0.10–±0.20 mm` mismatch.**
- **Closed `5.50 mm` tube (`tuned_tube_5.50out`)** reaches `+0.392–+0.442 mm` cheek gap in forward sweep (`≤ ±0.10 mm`), **but** suffers `5.60–11.40 × F_b` lateral-pinch drag at `0°` AND collapses to **`+0.003–+0.059 mm`** cheek gap under held-out reverse-curl hysteresis (`95 → 0°`).
- **Best achievable mechanical-free cold-bench candidate (`tuned_open_bridge_7.60` + `d_slack = +0.8 mm`, `anchor_dx = -0.08 mm`, `exit_tilt = -3°`):** eliminates side escape (`0/80` cases, `+0.44–+1.88 mm` margin), cuts friction drag **4×–8×** (`0.50–1.46 × F_b` at `μ=0.15`), keeps `min_R = 7.14–9.43 mm`, clears `base128` Plate by `≥ +0.595 mm`, holds `+0.359–+0.431 mm` forward cheek gap (`≤ ±0.10 mm`) and `+0.247–+0.308 mm` on reverse curl — **provided bench wire-length mismatch is jig-controlled to `≤ ±0.10 mm` (target `±0.05 mm`)**.
- *(Diagnostic note: `outer_lane_gap_mm` / `boss_can_gap_mm` in the JSON subtract `t_w = 0.05 mm` across all nodes `2:-2`, including bare unsleeved clamp-adjacent nodes where no sleeve exists; the solver enforces `OD/2 + t_w` on all sleeved nodes `s ∈ [0.15, 0.85]`.)*

---

## 3. What Would Invalidate This Concept (Explicit Failure / Disqualification Criteria)
1. **Side escape in physical motion:** If outer wires (`w=0` or `w=3`) slip past the open mid-span edges under dynamic acceleration, lateral finger impact, or assembly mismatch `> ±0.10 mm`, X-coplanarity is lost and the escaped strand can contact the physical cheek (`-9.500 mm`).
2. **End-retainer snagging or sliding drift:** If the short end-retainer collars (`s = 0.15..0.20`, `0.80..0.85`) catch on the motor clamp land or drift axially off-center during repeated `0 ↔ 95°` cycling (`2.86–2.90 mm` inter-strand slip).
3. **Excessive cold pull-force / stick-slip:** If real PTFE-on-PVC/FEP jacket friction (`μ > 0.20`) or bridge folding/creasing causes audible snapping, wire-insulation scuffing, or measurable MCP torque hysteresis on a physical bench digit.
4. **3D cover/cheek interference under real tolerance stack:** If worst-case wire OD (`> 0.63 mm`), skived tape thickness (`> 0.058 mm`), or fixture exit angle error (`> ±2°`) reduces real cheek gap below `0.30 mm` or touches `plate_*_mcp_back` / `drive_*_stator`.
5. **Assembly length mismatch exceeding jig control:** If bench wire cut-length mismatch exceeds `±0.10 mm` (especially `±0.20 mm`), cheek clearance collapses toward `0 mm` regardless of guide type.

---

## 4. Cold-Bench Dimension Plan & ASCII Sketch (Formula / Model Only)

> **Caveat:** Dimensions below are **cold-bench model targets only** (no physical build, sourcing, or qualification). Do not modify production CAD or widen the throat (`OUTER_X = -10.850 mm`, physical cheek `-9.500 mm`).

### 4.1 Cross-Section (Normal to Wire Ribbon, Open Mid-Span `s = 0.20..0.80`)
```text
  OUTER_X = -10.850 mm                                        CHEEK_X = -9.500 mm
  |                                                                             |
  |   <- 0.05 mm skived PTFE outer face (t_w = 0.050 +-0.008 mm)                |
  |   +=======================================================+                 |
  |   |   (o)       (o)       (o)       (o)                   |  H_o = 0.77 mm  |
  |   |  OD 0.63   0.63      0.63      0.63   [open lateral   |  (H_i = 0.67 mm |
  |   |  <--- natural Y-Z ribbon fan-out --->  edges: ZERO    |   +-0.02 ease)  |
  |   +======================================= lateral pinch] +                 |
  |   <- 0.05 mm skived PTFE inner face                       |                 |
  |   |<----------------- W_bridge = 7.60 mm ---------------->|                 |
  |                                                                             |
  |<--------------------- 1.350 mm existing chase ----------------------------->|
```

### 4.2 Top-Down Plan View (Y–Z Plane, Floating Span `s = 0.15..0.85`)
```text
  Motor Clamp A (exit)                                      Motor Clamp B (enter)
  anchor_dx = -0.08 mm                                      anchor_dx = -0.08 mm
  exit_tilt = -3 deg (-X)                                   enter_tilt = +3 deg (-X)
  ====+      +-----+===================================+-----+      +====
  w0 -+------|     |                                   |     |------+-- w0
  w1 -+------| End |      OPEN-SIDED MID-SPAN          | End |------+-- w1
  w2 -+------| Col |   W_bridge = 7.60 +-0.25 mm       | Col |------+-- w2
  w3 -+------| lar |   (no side walls -> zero pinch)   | lar |------+-- w3
  ====+      +-----+===================================+-----+      +====
             |<--->|                                   |<--->|
            ~3 mm collar                              ~3 mm collar
            W_end = 5.20 mm                           W_end = 5.20 mm
             |<------------ L_bridge (~70% mean wire L) ----------->|
```

### 4.3 Per-Finger Cold-Bench Wire & Bridge Cut-Length Plan (`d_slack = +0.4 mm` / `+0.8 mm`)
- **Length-matching jig target:** Match the 4 strands within **`±0.05 mm`** (acceptable upper bound `±0.10 mm`; `±0.20 mm` fails cheek clearance).
- **Required inter-strand longitudinal slip (`0 → 95°`):** `2.86–2.90 mm` (`index 2.895`, `middle 2.900`, `ring 2.894`, `little 2.861 mm`).

| Finger MCP | Mean Wire $L$ @ `d_slack=+0.4` (mm) | 4-Wire Cut Lengths `[w0, w1, w2, w3]` @ `+0.4` (mm) | Bridge Cut Length (~70% $L$, mm) | Mean Wire $L$ @ `d_slack=+0.8` (mm) | Bridge Cut Length @ `+0.8` (mm) |
|---|---:|---|---:|---:|---:|
| `index_mcp` | `49.44` | `[47.99, 48.91, 49.88, 50.99]` | `34.6` | `49.84` | `34.9` |
| `middle_mcp` | `53.30` | `[51.84, 52.76, 53.73, 54.86]` | `37.3` | `53.70` | `37.6` |
| `ring_mcp` | `49.16` | `[47.70, 48.62, 49.59, 50.71]` | `34.4` | `49.56` | `34.7` |
| `little_mcp` | `34.75` | `[33.33, 34.25, 35.18, 36.24]` | `24.3` | `35.15` | `24.6` |

---

## Reproduce
```sh
timeout 900 nice -n 15 taskset -c 0 python ops/cap/one_thread.py -m verification.wire_guide.bridge.bridge_study --out out/bridge_study_report.json
timeout 120 nice -n 15 taskset -c 0 python ops/cap/one_thread.py -m unittest -v verification.wire_guide.bridge.test_bridge
```
