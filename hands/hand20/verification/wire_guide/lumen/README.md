# Lateral-Lumen Confinement & Friction-Sensitivity Study (`verification.wire_guide.lumen`)

**Status:** Independent **PROPOSAL ONLY** on read-only `base128` (`720428e9`, Plate `209bc2f556ba641aa6f8a35221a7833afdde3462`, updated `slim/mechanical_digits.py` `90885498f75b9407`). Not an adopted part, not a procurement recommendation, and not a power/hardware qualification.

## What This Study Adds Over `guide110`
Prior studies checked X-coplanarity without lateral Y–Z walls even though the unrestrained 4-wire ribbon fans to `6.6–9.0 mm`. Here we add:
- **Zero-sum floating Y–Z lateral lumen confinement** (`W_out = 3.50, 4.50, 5.50 mm`, `t_wall = 0.05 mm`, `total_X = 0.77 mm` with realistic `±0.02 mm` X-rattle deadband) and zero phantom walls (physical cheek `-9.500 mm` and `OUTER_X = -10.850 mm` only).
- **Deterministic controls:** `ctrl_no_sleeve` (bare wire) and `ctrl_impossible_2.20in` (`W_in = 2.20 mm < 4 × 0.63 = 2.52 mm`, forced jam/overlap).
- **Transparent Coulomb friction sensitivity proxy:** `drag_proxy = μ · (Σ|F_lat| + Σ|F_x|)` vs elastic bending scale `F_b = EI / min_R²` for `μ ∈ {0.05 (PTFE/PTFE), 0.15 (PTFE/PVC), 0.30 (aged/contaminated)}`.
- **3D signed clearances against actual `base128` Plate (`plate_middle_mcp_back`), physical cheek (`middle_mcp_cheek`), and drive boss (`drive_middle_mcp_stator`).**

## Measured Results (`middle_mcp`, `+0.20 mm` Kick, Physical Cheek `-9.500 mm`)

| Config | `q=80°` nom / `alt±0.10` cheek (mm) | `q=95°` nom / `alt±0.10` / `alt±0.20` cheek (mm) | `min_ww` gap (mm) | `max F_lat` (`EI/mm²`) | `drag(μ=0.15)/F_b` | `min R` @ 95° (mm) | 3D `base128` Plate (`0/80/95°`, mm) |
|---|---:|---:|---:|---:|---:|---:|---:|
| `ctrl_no_sleeve` | `+0.264` / `0.000` | `+0.069` / `0.000` / `0.000` | `0.000` | `0.00` | `0.0` | `4.79–8.71` | n/a |
| `ctrl_impossible_2.20in` | `-0.001` / `-0.005` | `+0.183` / `-0.007` / `-0.002` | **`-0.538` (JAM)** | **`865.0`** | **`527.4` (JAM)** | **`0.48–1.79`** | n/a |
| `tube_3.50out` (`3.40 in`) | `+0.280` / `+0.237` | `+0.122` / `+0.208` / `0.000` | `-0.037` (`0°`) | `5.68–11.66` (`all4`) | `1.8–4.5` | `3.77–6.35` | `+3.78 / +0.636 / +0.550` |
| `tube_4.50out` (`4.40 in`) | `+0.280` / `+0.264` | `+0.263` / `+0.243` / `0.000` | `-0.002` (`all4`) | `2.56–8.36` (`all4`) | `2.6–7.3` | `4.44–7.95` | `+3.33 / +0.537 / +0.528` |
| **`tube_5.50out` (`5.40 in`)** | `+0.280` / `+0.343` | **`+0.450` (PASS)** / `+0.239` / `0.000` | `-0.001` (`all4`) | `0.00` (`95°`), `0.55–1.62` (`0°`) | `0.3` (`95°`), `3.6–5.5` (`0°`) | `4.44–8.57` | **`+2.68 / +0.506 / +0.671`** |

- **No wire crossovers (`crossover_detected = False`)** in `3.50–5.50 mm` tubes; drive boss (`drive_middle_mcp_stator`) stays `+0.398 to +0.482 mm` clear across `0–95°`.
- **All 4 MCPs (`0°, 80°, 95°`):** `3.50 mm` and `4.50 mm` tubes pinch the neutral `0°` slack ribbon (`min_cheek = -0.004 to 0.000 mm`, `max F_lat = 2.6–11.7 EI/mm²`), whereas `5.50 mm` keeps `min_cheek = +0.239 to +0.389 mm` across all 4 fingers (`+0.450 mm` at `middle_mcp 95°` nominal).

## What Merits a Physical Cold Trial (and What Does Not)
- **Reject `3.5 mm` and `4.5 mm` flat tubes:** Lateral pinching at `0°` neutral slack drives cheek contact (`0.000 mm`) and high Coulomb drag (`drag015/Fb = 1.8–7.3×`, likely slip jam).
- **Cold bench trial candidate 1 (stock tubing):** **`5.5–6.0 mm` lay-flat width** (`~Ø3.5–3.8 mm` nominal round thin-wall `0.05 mm` / `2 mil` PTFE tubing flattened to `~5.5–6.0 × 0.77 mm`, cut length `~35–38 mm` for index/middle/ring and `~24 mm` for little, `2.86–2.90 mm` longitudinal travel). Clears actual `base128` Plate by `≥ +0.506 mm` (`+0.671 mm` at `95°`), **but realistic `±0.02 mm` X-rattle + `0°` neutral fan-out still yields `0.24–0.39 mm` cheek gap under `+0.20 mm` kick and `drag015/Fb = 3.6–5.5×` at `0°`**.
- **Cold bench trial candidate 2 (alternative open architecture):** If `5.5–6.0 mm` tubing drags at `0°` or under `alt ±0.10 mm` mismatch, trial an **open-edge floating PTFE/Kapton bridge** (open lateral Y–Z edges → zero lateral pinch) or evaluate against the parallel true-FPC study.

## Reproduce
```sh
timeout 600 nice -n 15 taskset -c 0 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 python -B -m verification.wire_guide.lumen.lumen_study --out out/lumen_study_report.json
timeout 180 nice -n 15 taskset -c 0 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 python -B -m unittest -v verification.wire_guide.lumen.test_lumen
```

## Limitations
- Unit-stiffness inextensible elastic rod model (`OD = 0.63 mm`); Coulomb drag is a transparent normal-force proxy (`μ · N / (EI/R²)`), not a dynamic stick-slip simulation. Real PTFE tube wall buckling/ovalization, jacket abrasion, and cold pull-force must be measured on a physical digit before any procurement or adoption decision.
