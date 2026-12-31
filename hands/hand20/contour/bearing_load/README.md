# HAND20 Contour 399 — 3D Free-Body DIP Motor Bearing & Tendon Load Audit

Portable first-party mechanical analysis (`contour.bearing_load`) evaluating the real 3D force vectors, lever arms, overturning moments, tendon redirect loads, friction/slack sensitivity, and load-relief packaging bounds on the 4 palm-mounted J1506 DIP motors of the Contour 399 mechanism.

> **Claim Boundary & Anti-Claims:** Static 3D rigid-body free-body and capstan friction analysis on frozen `precision58` (`contour/cable/inputs/{layout,profile,poses}.json`) and `contour-opposition74` (`fitted71/tip_pair_poses.json`) coordinates. **J1506 internal bearing radial, axial, and overturning-moment ratings are UNKNOWN (not published by the manufacturer).** No hardware safety assurance, bearing-life proof, fatigue qualification, or operating certification is made.

## 1. Verdict on Reviewer's ~50 N Permanent DIP Motor Load Concern

**CONFIRMED — with a critical 3D overturning-moment and routing-sign finding missed by 1D `2*T`:**
- Each DIP drum (`DRUM_R = 9.5 mm`) is **cantilevered** directly onto the J1506 output face (`5× M1.6` screws, **no outboard bearing**), with dorsal (`D`) and palmar (`P`) grooves at **`0.95 mm`** (motor side) and **`2.15 mm`** (open side) overhang from the output face.
- Because the spread eyelets sit at `|Z| = 8.9 mm` ahead of the `R = 9.5 mm` drum, the dorsal and palmar departure vectors `u_D` and `u_P` are separated by only **`1.13°–2.36°`** (with `0.06°–2.03°` fleet angle in neutral).
- Consequently, at the documented `25.0 N/strand` nominal pretension (`contour/cable/src/params.py`), **all four DIP motors carry `49.97–49.99 N` (`1.999–2.000 × T_pre`) PERMANENT 24/7 static radial load** even at rest, plus **`77.3–77.6 N·mm` permanent overturning moment at the output face** (**`227.3–227.5 N·mm`** at an internal bearing pivot `3.0 mm` inside the face, per `contour/gears/loads.py` convention).
- **Contrast with documented bevel-driven motors (`contour/gears/loads.py`):** MCP/PIP bevel motors see **`0 N` static radial load at rest** and offload active radial gear forces (`81–126 N` at `0.35 N·m`) onto a dedicated **`MR106` bearing** (`C_0r = 194–218 N`), leaving only `0–45 N` transient side load on the motor. The DIP motors carry `~50 N` **permanently** with **no outboard bearing**.

## 2. Task, Routing-Sign, Friction & Slack Matrix

| Scenario | Digit / Pose | `T_pre` (N) | `T_D / T_P` at Drum (N) | `F_rad` (N) | `M_tilt` Face (N·mm) | `M_tilt` 3 mm Pivot (N·mm) | Slack? | `T_mot` Req (N·m) |
|---|---|---:|---|---:|---:|---:|---|---:|
| Permanent static (all 4 DIP) | `index..little` / `neutral` | 25 | `25.0 / 25.0` | **49.97–49.99** | **77.3–77.6** | **227.3–227.5** | No | `0.000` |
| Static spread extreme (`±12.4°`) | `index, little` / `spread` | 25 | `25.0 / 25.0` | 49.86–49.93 | 77.7–78.0 | 227.4–227.6 | No | `0.000` |
| `3 N` pinch (`tip_pair_bare`, `μ=0.15`) | `index` / `tip_pair_bare` | 25 | `19.7 / 30.6` | 50.26 | 71.6 | 222.4 | No | `0.104` |
| **`3 N` pinch (12 N relief, `μ=0.15`)** | `index` / `tip_pair_bare` | **12** | **`7.1 / 17.2`** | **24.27** | **31.7** | **104.5** | **No** | **`0.096`** |
| Rated `0.21 N·m` DIP **flexion (+)** | `middle` / `fist` | 25 | `10.4 / 39.6` | 49.92 | **95.8** | **245.5** | No | `0.277` |
| Rated `0.21 N·m` DIP **extension (-)** | `middle` / `fist` | 25 | `39.6 / 10.4` | 49.90 | **62.4** | **212.1** | No | `0.277` |
| Rated `0.21 N·m` flex (`μ=0.15`) | `middle` / `fist` | 25 | `10.1 / 40.9` | 50.92 | **98.5** | **251.3** | No | `0.293` (>0.277) |
| Rated `0.21 N·m` flex (`μ=0.15`, shoe) | `little` / `pinch_little` | 25 | `9.7 / 42.6` | **52.11** | 66.0 | 222.3 | No | `0.313` (>0.277) |
| Unlimited J1506 stall (`0.90 N·m`) | `middle` / `fist` | 25 | `0.0 / 94.7` | **94.59** | **209.4** | **493.2** | **Yes** | `0.900` |

* **Routing-sign asymmetry:** Because the active flexion strand (`P`) sits on the **far** open-side groove (`2.15 mm` overhang) on `middle_dip`, flexion increases face overturning moment by **`+24%`** (`77.3 → 95.8 N·mm`), whereas extension loads the near groove (`0.95 mm`) and drops it **`-19%`** (`62.4 N·mm`).
* **External `±5 N` side load:** Acts parallel to the DIP hinge axis (`X`) and imparts `~0 N·m` to the DIP tendon loop (carried by MCP/PIP cheeks and bevels); its only DIP drum effect is shifting `q_spread` to its limit (`±12.4°`), changing axial fleet thrust `F_ax` by up to `~2.5–3.5 N`.
* **Downstream redirects & `360°` idler wrap:** Rolling MCP/PIP idler wheels cancel the palmar strand's extra `360°` wrap radially (only net bend `|a ± q|` loads the idler bearing), **provided the idler rolls freely**; if a palmar idler ever seizes/slides at `μ = 0.15`, the `360°` wrap multiplies capstan drag by `exp(2π·0.15) = 2.57×`. The distal `90°` static tensioner guide (`R = 4.0 mm`) carries `√2 · T_D` (`35.4 N` static at `25 N`).

## 3. Practical Load-Relief Paths & Measured Packaging Impact

1. **Path 1 — Right-Size Static Preload (`25 N → 10–12 N/strand`):**
   - **Packaging impact:** **`0.0 mm`** (zero CAD change; immediate test-stand parameter).
   - **Load relief:** Cuts permanent 24/7 J1506 radial load by **`52–60%`** (`49.99 → 19.8–23.8 N`) and static face tilt moment by **`52–60%`** (`77.5 → 30.7–36.9 N·mm`).
   - **Synergy with `contour-opposition74`:** Keeps `3 N` opposed pinch (`tip_pair_bare`, `μ = 0.15`) **taut** (`T_D = 7.1 N`, zero slack) while cutting curled capstan preload drag (`contour-opposition74/out/SUMMARY.md` bottleneck) by `52–60%`.
   - **Tradeoff:** Caps slack-free bidirectional DIP torque at `~0.09–0.11 N·m` (`~4–5 N` pinch); above that, the passive strand goes slack (requires groove retention check).
2. **Path 2 — Recessed Outboard Stub-Shaft Bearing (`MR63ZZ` `3×6×2.5`, `C_0r = 71 N` or `MR74ZZ` `4×7×2.5`, `C_0r = 102 N`):**
   - **Load relief:** Simply-supported span (`L = 2.60–5.60 mm` depending on internal pivot assumption) **eliminates ~100% of motor overturning moment** and offloads **`60–81%` of radial load** onto the outboard bearing, dropping permanent J1506 radial load at `25 N` preload to **`9.5–20.0 N`** (and combined with `12 N` preload, to **`4.5–9.6 N`**; `MR74ZZ` static SF = `2.52–3.40` at `25 N`).
   - **Measured real palm X-clearances (`layout.json`):** `middle_dip` open drum face (`x = +0.20 mm`) vs `ring_dip` motor rear (`x = +3.30 mm`) leaves **`3.10 mm` axial gap** — tight, requiring a `1.5 mm` counterbore in the open drum face + `1.5 mm` palm bridge web. `index_dip` (`-22.00`), `ring_dip` (`+25.50`), and `little_dip` (`+32.10`) face palm outer walls (`+1.5–2.5 mm` outboard bridge or `1.5 mm` inboard drum shift).
3. **Path 3 — Rear Stationary Palm Idler (`180°` Opposed Wrap):** Adds `+12 mm` palm length and `+180°` bend/friction — **not recommended**.

## 4. Negative Controls & Reproducibility

Verified by `test_bearing_load.py`: `180°` U-turn (`F_rad = 2.000000·T`, err `< 1e-12`), `0°` opposed exit (`F_rad = 0.0`, pure torque `2·T·R`), zero-preload slack detection (`True`), `90°` capstan analytical check (`exp(0.15·π/2) = 1.2657`), moment-shift equilibrium `< 1e-10 N·mm`, and zero private paths in source.

```sh
export OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
python -m contour.bearing_load.model --config-dir <CABLE_INPUTS_DIR> --extra-poses <TIP_PAIR_POSES_JSON> --out <OUT>/bearing_load_report.json
python -m contour.bearing_load.plot_bearing --report <OUT>/bearing_load_report.json --out <OUT>/bearing_load_summary.png
CONTOUR_BEARING_OUT=<OUT> pytest hand20/contour/bearing_load/test_bearing_load.py -v
```
