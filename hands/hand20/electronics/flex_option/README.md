# HAND20 Slim MCP-to-PIP Dynamic Flex (FPC) Candidate Study

**Status: CANDIDATE FEASIBILITY STUDY ONLY — BUILD HOLD MAINTAINED. NO PRODUCTION GERBERS, NO FABRICATION OR PROCUREMENT APPROVAL.**
Scope: `hands/hand20/electronics/flex_option/` only (preserves canonical wiring and existing boards unchanged). Reproducible calculations: [calc.py](calc.py), [options.csv](options.csv), [check.py](check.py), and 1:1 bench coupon outline [coupon_1to1.svg](coupon_1to1.svg).

---

## 1. Executive Verdict: Why a Dynamic FPC Cannot Drop Into the Frozen `1.35 mm` Slim Chase

The `wire-qc92` audit showed that four loose `0.63 mm` round wires inside the `1.350 mm` MCP-to-PIP chase (`X = -10.850` to physical cheek wall `BONE_X = -9.500 mm`) exhibit bistable planar vs. 2-layer X-stacked equilibria: on `middle_mcp`, forward curl from straight (`-5° → 80°`) can kick even `0.00 mm`-error wires into two layers and rub the `-9.500 mm` cheek wall.

Evaluating a real dynamic polyimide FPC across all four MCP-to-PIP crossings (`index_mcp`, `middle_mcp`, `ring_mcp`, `little_mcp` on post-brace Option C, `summary.json` stamp `d2f6a8dfe4da8a88`, `profile_sha256` `ece28c7a…`, `skeleton_sha256` `f9616ce1…`, `palm_sha256` `661e74ac…`) reveals an even tighter **hard geometric-vs-electrical conflict**:

1. **In-plane (`Y-Z`) ribbon (`F1`, `W = 2.88 mm`):** **GEOMETRICALLY INFEASIBLE.** Both `*_mcp` and `*_pip` rotate strictly around local `+X` (`axis_dot = 1.000000`, `dx = 0.000 mm`, `dz = 0.000 mm`, `dy = 31.165–49.956 mm`). A ribbon lying in the `Y-Z` plane (flat face normal `+X`) would have to bend **edgewise** in its own plane (`ΔL = W · Δθ = 5.03 mm` across `-5°..95°`, `4.02 mm` across `0°..80°`; edgewise stiffness `(W/h)² ≈ 1,296×` flatwise stiffness). It will immediately buckle into the `-9.500 mm` cheek or tear at the inner edge.
2. **Flatwise (`X`-width) 1-layer FPC inside the frozen `1.35 mm` chase (`F2`, `W = 0.95 mm` for `0.40 mm` cheek gap):** Rotating the ribbon `90°` so its width runs along `+X` makes MCP-to-PIP a **pure planar flatwise bend** (`ΔL = 0.00 mm`, zero twist, zero X-stacking). However, after commercial edge margins (`2 × 0.15 mm`), 3 spaces (`3 × 0.075 mm`), and 2 signal traces (`2 × 0.075 mm`), each power trace is only **`0.135 mm` wide** (`0.0024 mm²` at `18 µm` Cu — **3% of 28 AWG**). DC resistance is `7.10 Ω/m` @ 20 °C (`8.63 Ω/m` @ 75 °C), dissipating **`0.48–0.58 W`** in a single `52.93 mm` `middle_mcp` span at `0.80 A` — **electrically infeasible**.
3. **Flatwise 2-layer stacked FPC inside `1.35 mm` chase (`F3`, `W = 1.05 mm`, `0.15 mm/side`):** Stacking SUPPLY+LINE1 on L1 and RETURN+LINE2 on L2 (`0.45 mm × 18 µm` power = `10%` of 28 AWG, `2.13–2.59 Ω/m`) raises total thickness to `h ≈ 0.120 mm`. Under IPC-2223, a 2-layer dynamic flex requires **`100–150 × h = 12.0–18.0 mm`** bend radius — **violating** all four Option C MCP radii (`middle_mcp` `7.47 mm`, `index_mcp` `7.57 mm`, `ring_mcp` `7.58 mm`, `little_mcp` `7.78 mm`) and placing copper off the neutral plane (`ε = 0.408%` at `7.47 mm`, I-beam fatigue risk per Minco AA24).
4. **Flatwise 1-layer RA-Cu dynamic FPC (`F4`, `W = 3.20 mm`, `18 µm` RA Cu, `h = 0.080 mm`; and `F4b`, `12 µm` RA Cu, `h = 0.074 mm`):** On Option C `wire211`, **all four MCP radii dropped below `8.00 mm`** (`middle_mcp` is now tightest at `7.47 mm`), so `F4`'s IPC-2223 `100 × h = 8.00 mm` **now violates `middle_mcp` (`7.47 mm`, `ε = 0.121%`) in addition to breaching the frozen `1.350 mm` chase by `1.85 mm`** and requiring a static `90°` fold onto the unverified J1506 rear face (`X = -9.55 mm`). Only the thinner `12 µm` `F4b` (`100 × 0.074 = 7.40 mm ≤ 7.47 mm`, `ε = 0.080%`) still clears IPC-2223 by `0.07 mm`, at 1.5× higher resistance (`0.097–0.118 W` @ `0.80 A`), while still breaching the `1.350 mm` chase by `1.85 mm`.

**Recommendation:** Preserve canonical 4-wire routing (noting `6 / 15` crossings still fail `OUTER_X = -10.85 mm` on HOLD; no release or ranking implied) and pursue the parallel **4-wire sliding keeper** (or `OD ≤ 0.45 mm` wire for low-current/signal paths) for the frozen Slim `1.35 mm` chase. Any widened-chase (`≥ 3.6 mm`) 1L RA-Cu flex candidate remains strictly a future revision gated by bench coupon testing and one-sample J1506 characterization.

---

## 2. Quantitative Trade Table (`middle_mcp` `52.93 mm` Span, `0.80 A` Screen, `middle_mcp` `R = 7.47 mm` / `little_mcp` `R = 7.78 mm`)

All currents are hypothetical DC inputs on a `24 V` bus (binding UL caps: `29 V AC/DC`, `+75 °C` incl. self-heating; J1506 `1.5 A` DC vs. phase remains `TBD`). Return-leg drop equals `0.5 × loop drop` (RS-485 common-mode shift). Full CSV: [options.csv](options.csv).

| Option | Plane / Layers | Width × `h` (mm) | Power Trace (mm × µm) | `R` @ 20 °C / 75 °C (Ω/m) | `middle_mcp` Loop Drop @ `0.80 A` (20 / 75 °C) | `middle_mcp` Heat @ `0.80 A` (20 / 75 °C) | IPC-2223 Min `R` (mm) | Cu Strain @ `7.47 / 7.78 mm` | Fits `1.35 mm` Chase? | Verdict |
|---|---|---:|---|---:|---:|---:|---:|---:|---|---|
| **F1** | `Y-Z` edgewise / 1L | `2.88 × 0.080` | `0.90 × 18` | `1.06 / 1.29` | `0.090 / 0.110 V` | `0.072 / 0.088 W` | `8.00` (flat only) | Edgewise `ΔL = 5.03 mm` | No | **Infeasible (edgewise bend)** |
| **F2** | `X` flatwise / 1L | `0.95 × 0.080` | `0.135 × 18` | `7.10 / 8.63` | `0.601 / 0.731 V` | `0.481 / 0.585 W` | `8.00` (`> 7.47`) | `0.121% / 0.116%` | Yes (`0.40 mm` gap) | **Infeasible (`I²R` / drop)** |
| **F3** | `X` flatwise / 2L | `1.05 × 0.120` | `0.45 × 18` | `2.13 / 2.59` | `0.180 / 0.219 V` | `0.144 / 0.175 W` | **`15.0`** (`125× h`) | **`0.408%`** / `0.392%` | Yes (`0.15 mm`/side) | **Violates IPC-2223 2L `R`** |
| **F4** | `X` flatwise / 1L | `3.20 × 0.080` | `1.00 × 18` | `0.96 / 1.17` | `0.081 / 0.099 V` | `0.065 / 0.079 W` | `8.00` (**`> 7.47`**) | `0.121% / 0.116%` | **No (+1.85 mm)** | **Breaches chase & `7.47 mm` `R`** |
| **F4b** | `X` flatwise / 1L | `3.20 × 0.074` | `1.00 × 12` | `1.44 / 1.75` | `0.122 / 0.148 V` | `0.097 / 0.118 W` | `7.40` (`≤ 7.47`) | `0.080% / 0.077%` | **No (+1.85 mm)** | **Clears `7.47 mm` `R`, breaches chase** |
| **REF** | 4 loose 28 AWG (`Percon 28`) | `0.63 OD` | `0.081 mm²` | `0.24 / 0.29` | `0.020 / 0.025 V` | `0.016 / 0.020 W` | N/A | N/A | Bistable X-stack | **Canonical (needs keeper)** |

*Thermal sensitivity note:* Even on **F4** (`1.00 mm × 18 µm` Cu), single-span `I²R` heat (`0.079 W` @ `0.80 A`, `75 °C`) is **4× higher** than 28 AWG (`0.020 W`), and rises to `0.277 W` at `1.5 A` (connector ceiling) in just `52.93 mm` (`5.2 mW/mm` inside a covered PETG finger). Thermal derating inside the covered finger remains unverified until measured.

---

## 3. Commercial Stackup, Manufacturability & Packaging Constraints

Grounded in public primary references: **IPC-2223** (sectional design standard for flexible printed boards), **DuPont Pyralux AP** (IPC-4204/11 adhesiveless all-polyimide laminate, UL File `E124294`, `25 µm` PI + `18 µm` RA Cu `AP 8515R` class or `12 µm` 1/3 oz RA Cu), and **Minco Application Aid #24** (`p. 11`, dynamic single-layer neutral-axis & tear-stop rules):

* **Rolled-Annealed (RA) copper mandatory:** Electrodeposited (ED) copper fractures under cyclic flex; specify RA copper with **rolling grain direction parallel to the flex length** (perpendicular to the `+X` bend axis).
* **Single-layer neutral-axis rule:** Adhesiveless `25 µm` PI + `18 µm` (1/2 oz) or `12 µm` (1/3 oz) RA Cu + `12.5 µm` PI / `15 µm` acrylic/epoxy coverlay (`h ≈ 0.074–0.080 mm`) centers copper near the neutral plane. Avoid plated-through holes, vias, stiffener edges, or solder fillets inside the dynamic bend zone.
* **Commercial FPC manufacturing limits:** Standard prototype houses hold `≥ 0.10 mm` (`4 mil`) trace/space (`0.075 mm` premium), `≥ 0.15–0.20 mm` copper-to-outline margin, `±0.10 mm` laser/die-cut outline tolerance, and `R ≥ 1.5–2.0 mm` internal corner tear-stop fillets (plus optional copper tear-stop guards).
* **Terminal, `90°` fold & rear-pad packaging blocker:**
  * A flatwise (`X`-width) ribbon must transition **`90°` onto the motor rear face (`X = -9.55 mm`)**. Folding a `3.20 mm` ribbon `90°` requires a static fold zone (`≥ 4.5 × 4.5 mm` radial footprint on the Ø16 rear face) with adhesive/clamp restraint so zero dynamic strain reaches the crease or solder pads.
  * **Motor rear termination is unknown:** J1506 rear pad size, pitch, polarity, pass-through continuity, and allowed solder/connector process remain unverified (`one-unknown-sample-first` gate). Additionally, 7 PIP/DIP drives sit `3.60 mm` from PETG cheeks (requiring off-hand pre-termination or Kapton/metal heat shielding). No FPC-to-motor landing can be designed before measuring a physical J1506 sample.
  * **Differential signal integrity:** Placing `LINE1`/`LINE2` (`0.15 mm` wide, `0.15 mm` gap) coplanar between `SUPPLY` and `RETURN` on a 1-layer FPC has no controlled `120 Ω` reference plane; verify RS-485 reflections/eye on the bench (or use slower-edge `ISO1410` if baud permits).

---

## 4. Proposed Bench Coupon & Validation Protocol (No Production Gerbers)

[coupon_1to1.svg](coupon_1to1.svg) provides a **true 1:1 mm-scaled vector outline** (`110 × 56 mm` canvas with `10.00 mm` print calibration bar) for an unpowered/powered bench evaluation coupon of **Option F4**:
* **Cut geometry:** `82.0 mm` overall length (`53.0 mm` dynamic `middle_mcp` neck × `3.20 mm` wide, `R 2.0 mm` tear-stop fillets into two `12.0 × 12.5 mm` stiffened Kelvin pad tabs).
* **Stackup:** 1-layer adhesiveless `25 µm` PI + `18 µm` (1/2 oz) RA Cu (grain parallel to length) + `12.5 µm` PI / `15 µm` adh coverlay (`h = 0.080 mm`); `0.20 mm` PI or `0.40 mm` FR-4 stiffener on both tabs terminating `1.5 mm` **before** the `R 2.0 mm` transition.
* **Conductors in neck:** `SUPPLY` (`1.00 mm`), `LINE1` (`0.15 mm`), `LINE2` (`0.15 mm`), `RETURN` (`1.00 mm`), `0.15 mm` spaces, `0.225 mm` outer edge margins; 4-wire Kelvin Force+Sense pads (`1.27 mm` pitch) on both tabs. No motor pinout assumed.
* **Bench validation gates:**
  1. **Incoming:** Measure thickness (`h ≤ 0.085 mm`), trace width, and 4-wire Kelvin baseline `R0` at `20–25 °C` (`~0.051 Ω` per `53 mm` power trace).
  2. **Dynamic flex cycling ($n \ge 5$ coupons):** Cycle through `middle_mcp` (`-5°..95°`, `R_min = 7.47 mm`) and `little_mcp` (`R_min = 7.78 mm`) at `≤ 30–45 cycles/min` with continuous 4-wire Kelvin logging and hardware glitch detection. Fail on any open/spike `> 100 mΩ` or `> 1 µs`, permanent `ΔR/R0 > +10%`, coverlay delamination, or edge tear.
  3. **Loaded thermal soak (post-J1506 characterization):** Pass measured RMS branch current inside a covered finger mockup with K-type thermocouples to verify `T ≤ 75 °C` (UL connector / PETG softening ceiling).
