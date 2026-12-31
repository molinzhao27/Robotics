# HAND20 Contour 399 — Real Winding & Feasible DIP Pretension Window Audit

Independent winding-length, stiffness, bedding/creep, tensioner-travel, and capstan-friction feasibility audit (`contour.preload`) evaluating whether `12 N/strand` is physically viable before changing any baseline CAD or settings, and whether a single physical T1 coupon can span `12 N .. 25 N` on the `3.20 mm` `+X` side adjuster.

> **Claim Boundary (Model Assumptions Only):** Static 3D winding-length and elastic-loop model on frozen `base78` (`a45dd2f9`, `poses62`) and fitted opposed-pinch poses (`tip_pair_bare`, `tip_pair_cover`). All material stiffness (`EA`), bedding/creep percentages, tensiometer targets, pre-cycle loads (`55 N`), and motor radial load values (`12–25 N/strand` → `24–50 N` radial) are **model assumptions only — NEVER instructions to overload an unrated motor specimen**. Obtain published Mosrac J1506 bearing ratings before applying radial loads to hardware. **No baseline CAD or preload settings are modified; no safety, manufacturing, cycle-life, or energized hardware operating claim is made.**

## 1. Honest Verdict on `12 N/strand` vs `25 N/strand`

- **Unconditional replacement of `25 N` by `12 N`:** **NO-GO.**
  1. **Fails full `0.21 N·m` rated bidirectional DIP torque:** `ΔT/2 = 14.58 N > 12 N`, so the passive strand always goes slack even at `0%` bedding and `μ = 0`.
  2. **Post-setup bedding/creep cliff:** On `ss045` (`EA = 9.19 kN`), every **`0.10%`** of un-retensioned post-setup elongation (bedding/creep/swage seating) drops loop tension by **`9.19 N`**, collapsing `12 N` to **`2.8 N`** — **immediately causing slack under `3 N` pinch (`ΔT/2 = 4.72 N`)**! On `w035` (`EA = 16.21 kN`, unverified custom OEM), `0.10%` bedding drops tension by **`16.21 N`**, collapsing `12 N` to **`0.0 N` (total slack)** even at rest!
- **Conditional reduced-torque bench-trial role (`ss045` ONLY):** **CONDITIONAL PASS** for **free motion and `<= 3 N` pinch (`τ_dip <= 0.068 N·m`)** **IF AND ONLY IF**:
  1. Strands are **pre-cycled `50×` to `55 N`** on the proof fixture before final cut/swage, AND
  2. Strands are **re-tensioned after initial settle** (verified by tensiometer/load cell) so residual un-compensated bedding stays **`<= 0.05%` (`<= 4.6 N` drop)**.
- **Practical per-axis guidance (`ss045`, verified stock SKU, all 4 digits):**
  - **Reduced-load bench trials (`<= 3 N` pinch, cutting permanent J1506 radial load to `24–32 N`):** **`12–16 N/strand`** (`12 N` requires `<= 0.05%` post-retension bedding; **`16.5 N`** survives `0.10%` un-retensioned bedding at `3 N` pinch).
  - **Full `0.21 N·m` bidirectional slack-free operation:** **`20–25 N/strand`** remains required (`21.8 N` at `0.05%` bed; `26.4 N` at `0.10%` bed).

## 2. Feasible `ss045` Pretension Lower Bounds (Exact 3D `δ_sum` + `2 N` Anti-Slack Guard)

Worst measured 3D geometric loop shortening across all 4 digits, all named poses (`neutral`, `rest`, `fist`, `graceful`, `spread`, `open`, `pinch_*`, `tip_pair_bare`, `tip_pair_cover`), and all allowed joint-limit corners: `little` (`δ_sum = -0.0291 mm` → `0.69 N` loss); `index` (`-0.0198 mm`); `ring` (`-0.0116 mm`); `middle` (`-0.0062 mm`).

| Task Level (`ss045`, `EA = 9.19 kN`) | `ΔT/2` at DIP (N) | `T_min` (`0%` bed) | `T_min` (`0.05%` bed) | `T_min` (`0.10%` bed) | `12 N` Passes (`0 / 0.05 / 0.10%`) |
|---|---:|---:|---:|---:|---|
| Free motion (`0 N·m`) | `0.00` | `2.6 N` | `7.2 N` | `11.8 N` | `Yes / Yes / Yes` |
| `3 N` pinch (`0.068 N·m`, `tip_pair`) | `4.72` | `7.3 N` | `11.9 N` | **`16.5 N`** | **`Yes / Yes / NO (slack)`** |
| Reduced (`0.12 N·m`) | `8.33` | `10.9 N` | `15.5 N` | `20.1 N` | `Yes / NO / NO` |
| Rated (`0.21 N·m`) | `14.58` | `17.2 N` | `21.8 N` | `26.4 N` | **`NO / NO / NO`** |

## 3. Single Physical T1 Tensioner Coupon Evaluation (`3.20 mm` Adjuster)

- **Can ONE physical `ss045` coupon per digit span both `12 N` and `25 N` on the `3.20 mm` `+X` side adjuster without re-swaging?**
  - **YES — IF pre-cycled `50×` to `55 N`, cut to `±0.25 mm/strand` (`±0.50 mm/loop`), and installed unstressed at `slide = 0.40 mm`:**

| Digit (`ss045`) | `L_loop` (mm) | Stretch `12 N / 25 N` (mm) | Worst-Short `@ 12 N` (mm, `>=0.05`) | Worst-Long `@ 25 N + 0.1%` (mm, `<=3.15`) | Spans `12..25 N`? | Neg Ctrl (Un-prestretched `0.5%` + loose) |
|---|---:|---|---:|---:|---|---:|
| `index` | `486.1` | `0.635 / 1.322` | `0.535` | `2.708` | **YES** | `5.15 mm` (**OVERFLOW**) |
| `middle` | `542.7` | `0.709 / 1.476` | `0.609` | `2.919` | **YES** | `5.59 mm` (**OVERFLOW**) |
| `ring` | `521.4` | `0.681 / 1.418` | `0.581` | `2.840` | **YES** | `5.43 mm` (**OVERFLOW**) |
| `little` | `386.6` | `0.505 / 1.052` | `0.405` | `2.338` | **YES** | `4.38 mm` (**OVERFLOW**) |

- **Model-only T1 bench-protocol considerations (not an overload instruction):**
  1. Treat `ss045` vs `w035` sensitivity as a model assumption first (do **not** assume `12 N` holds on `w035` without measured `< 0.03%` post-bedding creep).
  2. Any future strand pre-cycling (`50×` to `55 N` on an offline fixture, off-motor) or tensiometer step check (`12 → 16 → 25 N`) must stay within vendor-published J1506 bearing limits (never apply unrated radial loads to a motor specimen).

## 4. Negative Controls & Reproducibility

All 5 negative controls verified in `test_preload.py`: wrong spread sign (`little` drift `1.475°` vs `0.001°`), frozen-zero drum in `fist` (`|ΔL| > 25 mm`), zero-preload slack (`True`), un-prestretched `0.5%` travel overflow (`4.38–5.59 mm > 3.20 mm`), and `w035` `12 N` bedding collapse (`T_eff = 0.0 N`).

```sh
export OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
pytest contour/preload/test_preload.py -v
python -m contour.preload.analyze --cable-src contour/cable/src --cable-inputs contour/cable/inputs --out <OUT>/preload_window_report.json
python -m contour.preload.plot_preload --report <OUT>/preload_window_report.json --out <OUT>/preload_window.png
```
