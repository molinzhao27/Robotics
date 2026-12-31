# Electrical limits and what the numbers mean

These are sensitivity cases and published-resistance bounds, with no measured J1506 waveforms. The high cases deliberately exceed the compact path and must stay on paper. Do not assume Mosrac's listed `1.5 A` is DC supply current or that all 20 motors draw simultaneously. Any actual design must account for measurement error, hot resistance (`+21.6%` at the `+75 °C` UL connector cap), ageing, tolerances, ambient temperature, bundled wires, fault energy and repetitive peaks.

## Current, power and loss (prior hypothetical comparison preserved)

[Power cases](power.csv) repeat a four-load vector on all five branches at a 24 V source. Currents are assumed constant DC at the motor input, not winding currents. Controller, field logic and source losses are additional. The screen excludes any scenario above 0.8 A per digit, a deliberately conservative planning choice below the [four-way header's 1.5 A rating](https://www.hirose.com/en/product/p/CL0666-0106-2-21) (26–28 AWG). It does not imply that all wires, taps, the enclosed palm or the drive tolerate even 0.8 A.

| Assumed per digit | A/digit | Hand DC input | Voltage at last tap, prior high R | Path heat per digit, prior high R |
|---|---:|---:|---:|---:|
| 4 × 40 mA (`quiet`) | 0.16 | 19.2 W | 23.90 V | 0.015 W |
| 3 × 40 mA + distal 550 mA (`one_distal`) | 0.67 | 80.4 W | 23.52 V | 0.314 W |
| 4 × 200 mA (`four_light`) | 0.80 | 96 W | 23.48 V | 0.386 W |
| 4 × 600 mA (`four_moderate`, reject) | 2.40 | 288 W | 22.45 V | 3.47 W |
| 4 × 1.5 A if DC (`if_1.5A_is_DC`, reject) | 6.00 | 720 W | 20.13 V | 21.71 W |

Use one-way lengths `0.50` (`S0` tether), `0.12` (`S1`), `0.08` (`S2`), `0.08` (`S3`), `0.06 m` (`S4`) — `0.84 m` total, `0.34 m` of it inside the hand. These are legacy study allowances. The canonical R120 L8 fabricator schedule (wire bank `0ba8aacb2a20a409`) gives sums of individual S1–S4 span extrema of about `133–177 mm` across digits (longest upper bound on thumb). These are not one proven continuous route or cut length; motor tails, tap tails and terminations remain unmeasured. The legacy `0.34 m` allowance is about `1.9–2.6×` those sums. Both first spans carry all four loads. Subtract each tap's load before the next span. Segment loop resistance is twice length times single-conductor resistance plus lumped losses. Each segment drops `I·R` and dissipates `I²R`. On `S0` include both poles at both mated headers (`4 × R_contact`) and one shared resistance for box, electronics, other connections and copper. Add a tap loop before each motor on `S1–4`. The last node excludes motor-tail loss. Measure actual milliohms after crimping, repeated flex and thermal soak.

| Prior hypothetical path (preserved) | Ω/m each wire | mΩ per mated pole | mΩ shared per branch | mΩ per tap loop |
|---|---:|---:|---:|---:|
| `low_R` (hypothetical) | 0.13 | 15 | 50 | 10 |
| `high_R` (hypothetical) | 0.18 | 40 | 120 | 40 |

**Critical correction:** every real 28–34 AWG conductor exceeds the prior `0.13–0.18 Ω/m` hypothetical bracket. Those two rows are retained strictly as historical comparison inputs.

## Published 28–34 AWG resistance, voltage drop, return and contact losses

[AWG bounds](awg_bounds.csv) reruns the exact segment model with **credible published 20 °C single-conductor DC resistances** from verified manufacturer sheets (`Cooner Wire Rev 9.8` `CZ` bare Cu; `Fisk Alloy Percon 24` 90% IACS and `Percon 28` 85% IACS high-strength Cu alloys), Hirose's end-of-life contact resistance limit (`20 mΩ max` per mated pole after 30 cycles/environmental tests per `ELC-343906-21-01`; `10 mΩ max` initial), and a `75 °C` hot-conductor check (`× 1.216` at the UL connector ceiling). Return-leg voltage drop (`return_drop_V`, half of loop drop for symmetric power/return) shifts distal ground relative to box star return and directly consumes RS-485 common-mode margin.

### Non-simultaneous load (`one_distal`: 3 × 40 mA + distal 550 mA = 0.67 A/digit) & screen edge (`four_light`: 0.80 A/digit)

| Path (published 20 °C unless noted) | AWG | Ω/m (S0 / hand) | DF57 4-pos max | `one_distal` distal V / loop / return drop | `one_distal` wire / 10-plug / total heat | `four_light` (0.80 A) loop drop / total heat | Screen |
|---|---|---:|---:|---|---|---|---:|
| `awg28_cu_20C` (`CZ 1105`) | 28 | 0.197 / 0.197 | 1.5 A | 23.67 V / 0.33 V / 0.16 V | 0.140 / 0.180 / 0.214 W | 0.36 V / 0.269 W | `study_only` |
| `awg28_p24_20C` (`Percon 24`) | 28 | 0.224 / 0.224 | 1.5 A | 23.60 V / 0.40 V / 0.20 V | 0.160 / 0.180 / 0.261 W | 0.43 V / 0.324 W | `study_only` |
| `awg28_p28_20C` (`Percon 28`) | 28 | 0.238 / 0.238 | 1.5 A | 23.51 V / 0.49 V / 0.25 V | 0.170 / 0.180 / 0.319 W | 0.52 V / 0.386 W | `study_only` |
| `awg28_p28_75C` (at UL `+75 °C` cap) | 28 | 0.289 / 0.289 | 1.5 A | 23.45 V / 0.55 V / 0.27 V | 0.206 / 0.180 / 0.356 W | 0.58 V / 0.431 W | `study_only` |
| `awg28_detached_S0_20C` (22 AWG `S0` + 28 AWG hand) | 22/28 | 0.053 / 0.238 | 1.5 A | 23.75 V / 0.25 V / 0.12 V | 0.086 / 0.180 / 0.160 W | 0.26 V / 0.187 W | `study_only` |
| `awg30_p28_20C` (`Percon 28`) | 30 | 0.371 / 0.371 | 1.0 A | 23.36 V / 0.64 V / 0.32 V | 0.264 / 0.180 / 0.414 W | 0.68 V / 0.503 W | `study_only` |
| `awg32_p28_20C` (`Percon 28`) | 32 | 0.598 / 0.598 | 0.8 A | 23.12 V / 0.88 V / 0.44 V | 0.426 / 0.180 / 0.576 W | 0.94 V / 0.703 W | `study_only` (0 margin @ 0.8 A) |
| `awg34_p28_20C` (`Percon 28`) | 34 | 0.952 / 0.952 | **0.5 A** | 22.73 V / 1.27 V / 0.64 V | 0.678 / 0.180 / 0.828 W | 1.36 V / 1.015 W | **`exceeds_df57_pin_rating`** |

*Note: `10-plug` heat is `5 × (I² × 4 × 20 mΩ)` across all five digits (`0.180 W` at `0.67 A`, `0.256 W` at `0.80 A`, excluding unmeasured crimp/PCB/tap losses); per-digit wire and total heat are for one branch. At `quiet` (`0.16 A/digit`), total path heat is `0.011–0.041 W/digit` across 28–34 AWG.*

Key takeaways from the bounded distributions:
1. **34 AWG is disqualified for power** at `0.67–0.80 A/digit` (exceeds Hirose's `0.5 A/pin` 4-pos rating and drops `1.1–1.4 V` loop / `0.56–0.68 V` return). **32 AWG** sits at its `0.8 A/pin` connector ceiling with zero margin and doubles wire heat over 28 AWG.
2. **28 AWG is the minimum credible power gauge** for the Slim `DF57H-4S-1.2C` + `DF57-2830SCF` envelope (`0.50–0.63 mm` OD). Even at 28 AWG alloy (`0.238 Ω/m` @ 20 °C, `0.289 Ω/m` @ 75 °C), `0.80 A/digit` drops `0.52–0.58 V` loop (`0.26–0.29 V` return shift) and dissipates `0.39–0.43 W/digit` in the path alone.
3. **Detached 22 AWG tether (`S0`) + 28 AWG hand (`S1–S4`)** cuts loop drop from `0.52 V` to `0.26 V` and cuts wire heat by >50% (`0.210 W` → `0.091 W` at `0.80 A/digit`), making a wrist-breakout or detached bench harness a high-leverage fallback if dropout or wire heating bites.
4. **High-current rejection unchanged:** At a hypothetical 6 A per branch (`4 × 1.5 A` if DC simultaneous) and 3% drop budget (`0.72 V`), allowable loop resistance is only `0.12 Ω`, which even four `40 mΩ` interfaces exceed. Raising supply voltage to compensate is unsafe (violates the **29 V UL connector ceiling**).

At the listed torque and speed, `0.35 × 150 × 2π/60 ≈ 5.50 W` mechanical output per axis **if simultaneous**. Four axes at rated output would deliver `22.0 W` mechanical, which the `0.8 A` screen (`19.2 W` electrical input at `24 V`) rules out **at any efficiency**. The `36 W` electrical product assumes `1.5 A` DC at the same point; neither efficiency nor `30.5 W` of heat can be inferred without matched measurements. At static hold mechanical output is zero, so sustained positive drive input becomes heat. Log signed DC voltage and current together with output motion and torque. Use RMS current for wire heating and measured peak current and duration for protection (e.g., a `0.8 A` pulse at 25% duty with `0.16 A` otherwise has `0.32 A` mean and `0.423 A` RMS—averaging understates wire heating by 75%).

## Flex bend-radius ratios (R120 L8 Option C `0ba8aacb2a20a409` Slim geometry vs. static & historical stress cases)

Using the industry inner-surface bend radius `R_inner = R_c - d/2` (`LAPP T0`), separate **R120 L8 Option C pose-aware moving crossings** (`slim/wiring/summary.json` stamp `0ba8aacb2a20a409`, `profile_sha256` `065c7ac1…`, `skeleton_sha256` `f73037e5…`, `palm_sha256` `661e74ac…`, modelled at `0.63 mm` OD; `thumb_opposition` converged at `2.5°` continuation step; **note: confirmed 5/15 crossings remain outside strict `OUTER_X = -10.85 mm` packing allowance on HOLD — `index_spread` `+0.33379 mm`, `middle_spread` `+0.05931 mm`, `ring_spread` `+0.09366 mm`, `little_spread` `+0.30097 mm`, `thumb_opposition` `+0.46408 mm`; `thumb_cmc` is fully inside at `-10.680 mm`**), **static fixed-install feeds** (widened-duct wrist wires `loom_j1..j5` and palm feeds, non-moving, see the three static readings below), and **historical stress cases** (`3.18 / 4.30 mm` coarse-step/early-feed; superseded `5.79 / 3.30 mm` prior `5°` provisional):

| Documented Wire OD `d` (mm) | Source / Candidate Class | Moving `thumb_cmc` `R_c = 5.56 mm` | Moving `thumb_opp` `R_c = 6.25 mm` (`2.5°` conv.) | Moving `little_pip` `R_c = 7.13 mm` | Static wrist (`B1-S0`), solver `3.47` / exported `3.36` / stored points `3.47 mm` | Historical stress `3.18 / 4.30 mm` |
|---:|---|---:|---:|---:|---:|---:|
| 0.450 | 32 AWG core (`OKI ORP-30F` nom) | `5.33 mm` (**11.8×**) | `6.02 mm` (**13.4×**) | `6.90 mm` (**15.3×**) | **7.2×** / **7.0×** / **7.2×** | **6.6× / 9.1×** |
| 0.559 | 30 AWG (`CZ 1320` / `NUF30` nom) | `5.28 mm` (**9.4×**) | `5.97 mm` (**10.7×**) | `6.85 mm` (**12.3×**) | **5.7×** / **5.5×** / **5.7×** | **5.2× / 7.2×** |
| 0.580 | 28 AWG `7/0.127` (`UL 1571`, `ETAD-H1041-00`) | `5.27 mm` (**9.1×**) | `5.96 mm` (**10.3×**) | `6.84 mm` (**11.8×**) | **5.5×** / **5.3×** / **5.5×** | **5.0× / 6.9×** |
| 0.600 | 28 AWG (`ORP-30F` core / `UL 3767` nom) | `5.26 mm` (**8.8×**) | `5.95 mm` (**9.9×**) | `6.83 mm` (**11.4×**) | **5.3×** / **5.1×** / **5.3×** | **4.8× / 6.7×** |
| 0.610 | 28 AWG (`Cooner CZ 1105` / `NUF29` nom) | `5.25 mm` (**8.6×**) | `5.94 mm` (**9.7×**) | `6.82 mm` (**11.2×**) | **5.2×** / **5.0×** / **5.2×** | **4.7× / 6.5×** |
| 0.630 | 28 AWG max `DF57-2830SCF` jacket (`slim/wiring` OD) | `5.24 mm` (**8.3×**) | `5.93 mm` (**9.4×**) | `6.81 mm` (**10.8×**) | **5.0×** / **4.8×** / **5.0×** | **4.5× / 6.3×** |
| 0.800 | Slim hard OD ceiling (breaches `DF57-2830SCF`) | `5.16 mm` (**6.4×**) | `5.85 mm` (**7.3×**) | `6.73 mm` (**8.4×**) | **3.8×** / **3.7×** / **3.8×** | **3.5× / 4.9×** |

*Finger crossings span `7.13–10.38 mm` (`thumb_mcp` `7.49 mm`); static palm base-motor feeds span `3.63–5.48 mm` in the solver (`ring.feed` `3.63 mm` solver / `3.61 mm` exported = `5.2× d` at `0.63 mm` OD; `little.feed` `4.17 mm` solver / `4.18 mm` exported = `6.1× d`). Full span-by-span lengths, `J1–J5` `±0.20 mm` + `A-A-52081-C-3` Finish C elastomer strap (`0.10 mm` feeler) rules, `thumb_cmc` `+0.05..+0.20 mm` (`nom+0.125 ± 0.075 mm`, reject `< +0.05 mm`; nominal at `+2°` tilted exit fails `R = 4.46 mm`) rules, and four finger-spread (`B2..B5-S2`) `±0.10 mm` cut rules (`-0.20 mm` fails `R = 5.74 mm` on `little_spread`, sample `little` first via direct metrology) are tabulated in [wiring_schedule.md](wiring_schedule.md) and [fabricator_schedule.csv](fabricator_schedule.csv).*

**Static wrist bend, on HOLD (widened duct `Y = -5..+1`, `palm 661e74ac`).** The wrist wires are a one-time fixed installation, separate from the moving joints. The same released route gives three readings, and none is a measurement of a real wire.

| Reading | Covers | Tightest `R_c` | Inner radius over `0.63 mm` max OD |
|---|---|---:|---:|
| Solver, `slim/wiring/summary.json` | Wrist run to `J1..J5` | `3.47 mm` (`J1`), `4.33 mm` (`J5`) | `5.0×` |
| Nominal exported CAD arcs | Whole wrist span | `3.36 mm` (`J1`), `4.37 mm` (`J5`) | `4.8×` |
| Three-point fit at the stored wire points | Whole wrist span | `3.47 mm` (`J1`), `4.33 mm` (`J5`) | `5.0×` |

Use `3.36 mm` (`B1-S0` exported) for nominal screening, and enforce the `X/wrist225-robust/ADDENDUM.md` bench rule on `J1–J5` only: max `2.39 mm` (nom `2.16 mm`) Size 3 strap seated flush against `Y = 1.00 mm` (max-width solve `res = 0.0091`, nominal `3.347 mm` / `4.81× OD`), `±0.20 mm` cut tolerance, reject if a `0.10 mm` feeler fits at either exposed flank before closing guard (`+0.10 mm` slip + `-0.20 mm` all-short = `3.047 mm` / `4.34× OD` / `0.619 mm` gap PASS; `+0.20 mm` slip = `2.832` vs `2.835 mm` FAIL). The tightest palm feed is `ring.feed` at `3.63 mm` in the solver and `3.61 mm` exported (`5.2×`; `little.feed` is `4.17 / 4.18 mm`).

**Nominal vs. moving and required physical qualification:**
* **Where `4×` comes from:** `4×` is **our own provisional screening goal** for fixed bends. It is not a supplier or standard limit, and passing it approves nothing. At `0.63 mm` it needs `R_c ≥ 2.835 mm`. All five widened-duct wrist runs (`J1–J5`) and all five palm feeds pass it at nominal, but every span remains on HOLD until physical wire/strap/crimp qualification is complete.
* **What the suppliers say:** The [OKI ORP-30F sheet](https://www.okidensen.co.jp/jp/prod/cable/robot/pdf/orp30f_20210727.pdf) gives **no fixed-bend figure**. It lists moving tests of jacketed multi-core cable at about `10×` (sliding) and `8×` or `15×` (swinging, by gauge) the finished cable diameter, as reference values without guarantee. [igus CF890](https://igus.widen.net/content/jcofbv1ill/pdf/chainflex_CF890_USen.pdf?u=ueracz) gives `7×` fixed for its own multi-core cable. Neither covers a single 28 AWG lead. Get a fixed-bend figure from the supplier of the chosen wire before release.
* **Nominal CAD fit ≠ fatigue rating:** The elastic-rod solver (`slim/wiring/rod.py`) checks static geometric fit only (zero friction, torsion stiffness, plastic set, or strand fatigue), and **confirmed `5 / 15` crossings** (`index/middle/ring/little_spread` + `thumb_opposition`) still breach the `OUTER_X = -10.85 mm` packing allowance (`HOLD`, distinct from physical collision; `thumb_cmc` is fully inside at `-10.680 mm`). Separately, `B1-S3` (`thumb_cmc`) dynamic lines (`53.281922/55.271130/57.294061/59.347933 mm` free design lengths; `shapes._tails` adds `2 × 2.600 mm` visible tail once — do NOT double-apply; solder prep unknown; never reuse archived `jig.py` `3.20 mm`/end or old `T19` order; `T19` physical row reversed with no vendor lead inference) carry the `+0.05..+0.20 mm` (`nom+0.125 ± 0.075 mm`, applied once on free lengths, reject `< +0.05 mm`) build study target, noting early R120 L8 rod trials show a `±2°` strip relocation cannot be installed as drawn in the original fixed cap. Although moving ratios (`8.3–9.4× d` on thumb, `10.8×+` on fingers) improve over the historical `3.18–4.30 mm` stress cases, **no public single-conductor 28–34 AWG wire datasheet certifies continuous-flex life at these radii**, short spans (`~27–59 mm`) combine bending, reverse bending, and twist, and real cut/clamp tolerances can tighten bends toward the historical stress cases.
* **Measured qualifications required:** incoming OD (min/max/ovality), `DF57-2830SCF` crimp height / cross-section / `≥ 16 N` pull-force, 4-wire Kelvin `R0`, motorized unpowered flex coupons (`slim/wiring/coupon.py`) at both nominal (`5.56 / 6.25 mm`) and historical stress-case (`3.18 / 4.30 mm`) radii with online glitch detection (`> 100 mΩ` / `> 1 µs`, `ΔR/R0 > +10%`), and post-sample loaded thermal & RS-485 tests.

## Heat, UL +75 °C connector ceiling and returned energy

[Heat cases](heat.csv) assume one isolated equivalent thermal mass of `12 J/K` per drive: `ΔT(t) = P·θ·(1 − exp(−t/(12·θ)))`. Legacy `10` and `30 K/W` rows are preserved as historical sensitivity endpoints (`10 K/W` requires forced air or heat sinking). Still-air rows **`45 K/W`** (quarter of a covered finger) and **`75 K/W`** (bare Ø16 × 19.1 mm drive in still air) are now included:

* At `1 W/drive` (`20 W` hand + harness/controller losses), 600 s rise is `9.9 K` (`10 K/W`), `24.3 K` (`30 K/W`), **`30.2 K`** (`45 K/W`), and **`36.5 K`** (`75 K/W`), with steady rises of `10 / 30 / 45 / 75 K`.
* **Binding connector temperature cap:** Hirose's UL/C-UL ceiling is **`+75 °C` including current self-heating** (`ELC-343906-21-01`, tighter than `+85 °C` general), alongside PETG softening (~70–80 °C). From a `25 °C` ambient, total allowable rise at `J1–J10` is **`≤ 50 K`** before measurement uncertainty and cover insulation. Fit measured heating and cooling traces separately for bare and covered configurations. No duty cycle is approved.

A coasting or backdriven mechanism may return energy after the source opens. For lossless charging, `V_final = √(V_initial² + 2E/C)`. Just `50 mJ` returned into a hypothetical `470 µF` at `24 V` gives **`28.08 V`**, and **`62.3 mJ`** reaches the binding **`29.0 V` UL connector ceiling** (`ELC-343906-21-01` / UL `E52653`). ESR, cable inductance and local isolation can increase peaks. Establish energy from measured simultaneous braking, externally driven loads and all disconnect states, and assess a load-side sink for every branch. [Kollmorgen's DC bus discussion](https://www.kollmorgen.com/en-us/developer-network/akd2g-low-voltage-dc-operation) and [ODrive's clamp example](https://newdocs.odriverobotics.com/v/latest/hardware/regen-clamp-datasheet.html) describe the mechanism for other drives; neither establishes J1506 protection.

## Polling scenarios

[Timing cases](timing.csv) assume one combined request and one reply per node, 16 + 24 bytes total on wire including overhead, 10 bits per byte and **100 µs combined** processing, guard and turnaround per exchange. A bus scan takes `N × (400/baud + 0.0001)` seconds. Five lanes run concurrently, so the slowest lane sets the whole-hand update interval. With 30% time reserved, four nodes at 115,200 baud allow about 49 Hz, four at 1 Mbaud allow 350 Hz and twenty on one such bus allow 70 Hz. At 1 Mbaud and 100 Hz, all five lanes together move 80,000 serial bytes/s. This excludes the host transport, timestamps, retries and additional telemetry transactions. A 1 kHz full-hand loop is unsubstantiated even at the 3 Mbaud scenario and 70% occupancy.

Use nonblocking per-lane queues, timestamp command and feedback per node, bound skew, discard expired requests and never wait on a broken lane before servicing healthy ones. Measure actual processing, idle intervals, host jitter, timeouts and error rate under motor noise. A 100 Hz outer loop is a bench goal only if the measured worst case meets the accepted age and stopping budgets. Keep any fast effort loop local to verified drive electronics. No baud, frame, response timing or control capability is assumed to be supported.

## Reproduce offline

From this directory with Python 3.12, use `python3 -B check.py` for reproducibility and numerical invariants. To include the KiCad parser, install kiutils 1.4.8 in a disposable environment. In an integrated HAND20 checkout, this command also builds the companion CadQuery assembly for comparison.

```sh
PYTHONPATH=.. timeout 90 uv run --no-project --python 3.12 --with kiutils==1.4.8 --with cadquery==2.8.0 python -B check.py --pcb --cad
```

Omit `--cad` in a standalone electronics checkout. Parsing verifies structure and assignments only. Native KiCad load, DRC and fabrication review remain outstanding. Edit [design.py](design.py) and [budget.py](budget.py) as the source of truth. Running each with `--write` replaces the generated board and CSV outputs. Save any interactive layout experiments or as-built records under separate names.
