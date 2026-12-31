# HAND20 Contour Opus Fork Revision — Quantitative Strength & Susceptibility Audit

Analytic cross-section brackets, fulcrum/sign-reversal reconciliation, and bounded 1-CPU 3D linear-elastic `C3D10` FEA on the actual Opus revised `distal_fork` + `distal_tip` + `ISO 4762 M1.6×3` joint (`snapshots/k30/opus-fork/out/brep/metal_{little,middle}_distal_fork.brep`, DIP joint-local coordinates).

> **Claim Boundary:** Static continuum and hand-bracket bounds only. **No press rating, thread-forming assumption, tightening torque, creep life, print-layer peel strength, or safety certification is claimed.** The smooth cylindrical bore FEA does **not** model helical M1.6 (`0.35 mm` pitch) thread-root stress concentrations or tapping breakout on the `0.443 mm` pilot-to-bay web.

## 1. Reconciliation of Opus's `~25.7 N` Screw Reaction at `10 N` Static Press

Opus's `walls.py::screen()` uses `F_screw = F * (y_load - y_heel) / (SCREW_Y - y_heel)` with **`y_load = 19.30 mm`**, `y_heel = 13.25 mm`, `SCREW_Y = 15.60 mm` (`back = 2.35 mm`, zero nose credit) → `25.74 N` for **all four fingers**.
- **On `little` (`cap_end = 20.291 mm`):** `y = 19.30` is near the tip pad (`25.7 N`), rising to **`30.0 N`** at the tip end (`20.29 mm`).
- **On `middle` (highest lever arm, `cap_end = 24.170 mm`):** the identical `10 N` palmar press drives **`39.4 N`** at `y = 22.50 mm` (pad center) and **`46.5 N`** at `y = 24.17 mm` (**`+61%` to `+81%` higher** than Opus's `25.7 N`!).
- **Sign reversal (`-Z` dorsal hook/pull at `10 N` on `middle` end `24.17 mm`):** If the cap pivots on the split face (`y = 16.20 mm`, `back = 0.60 mm`) before the `0.10 mm` nose clearance closes, external screw tension spikes to **`132.8 N`**; once the nose end (`y = 17.30 mm`, `back = 1.70 mm`) engages, it drops to **`40.4 N`**.

## 2. Polymer Cap Susceptibility (`2.009 mm²` Seat, `1.10 mm` Floor, Lateral Shear)

Separating external task load from unknown clamp preload (`A_seat = 2.009 mm²` at `d_w min = 2.72 mm`, `0.20×45°` CSK mouth `Ø2.20 mm`; `1.10 mm` cap floor):

| Case (`10 N` tip end, `middle` `46.5 N` ext / `little` `30.0 N` ext) | `2.009 mm²` Seat Bearing (MPa) | `1.10 mm` Floor Punch Shear (MPa) | M1.6 Axial Stress (MPa) | 7075 Thread Shear `1.70 / 1.40 mm` (MPa) |
|---|---:|---:|---:|---:|
| `0 N` preload (external only) | `23.1` / `14.9` | `4.9` / `3.2` | `36.6` / `23.6` | `7.3 / 8.8` (mid) |
| `+40 N` assumed clamp preload | **`43.1`** / `34.8` | `9.2` / `7.4` | `68.1` / `55.1` | `13.5 / 16.4` (mid) |
| `+80 N` Opus 40 MPa clamp ref | **`63.0`** / `54.7` | `13.5` / `11.7` | `99.6` / `86.6` | `19.8 / 24.0` (mid) |

* **Governing susceptibility is the printed polymer cap, NOT the 7075 metal fork:** At `10 N` palmar press on `middle` + even moderate `40 N` clamp preload, the `2.009 mm²` bearing ring reaches **`43.1 MPa`** (exceeding nominal FDM PETG `~35 MPa` and SLS PA12 `~40 MPa` compressive yield, with unmodeled creep and Z-layer peel risk). `little` additionally has only `1.027 mm` skin-to-nose-socket wall.
* **Lateral shear (`±10 N` X at `middle` end `24.17 mm`):** Tang side couple = **`23.8 N`** (`33.8 N` split-plane cheek reaction); `1.47 mm` cap pocket side walls see `6.8 MPa` bending; if `0.08 mm` tang air gap slips, M1.6 screw shear = `7.9 MPa` and `1.10 mm` cap hole bearing = `5.1 MPa`.

## 3. Bounded 3D `C3D10` Linear-Elastic FEA on Actual 7075-T651 Metal Forks

Two mesh refinements (`h_glob = 0.80 / 0.55 mm`, `h_loc = 0.22 / 0.16 mm` around `Ø1.60` tap & `0.443 mm` bay web), fixture `y < 4.0 mm` with `1.5 mm` exclusion zone (`y >= 5.5 mm`), force equilibrium `< 1e-11`, linearity control `2.0000×`, CAD-vs-mesh volume error `0.26%–0.44%`:

| Fork (`7075-T651`, min yield `372 MPa`) | Mesh (`DOFs`) | `10 N` Palmar Tap Wall (MPa) | `10 N` Palmar `0.443 mm` Web (MPa) | `10 N` Palmar Arm (MPa) | `10 N` Lateral Shear (MPa) |
|---|---|---:|---:|---:|---:|
| `little` coarse / fine | `136k` / `293k` | `15.5` / **`18.8`** | `13.9` / **`15.6`** | `44.8` / **`45.3`** | `7.3` / **`7.0`** |
| `middle` coarse / fine | `141k` / `306k` | `16.0` / **`17.9`** | `14.7` / **`15.7`** | `66.6` / **`68.1`** | `8.7` / **`9.0`** |

* **Finding:** The 7075-T651 metal fork continuum has ample static margin (`yield/peak = 5.46` on `middle` arm at `68.1 MPa`; `15.7 MPa` on the `0.443 mm` pilot-to-bay web). However, machining/tapping a blind flat-bottom M1.6 thread `0.443 mm` from the tensioner bay (`0.624 mm` beside thread) still requires first-article machining & pull-out coupon verification.

## 4. Reproducibility

```sh
export OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
python -m contour.fork_strength.fea_fork --brep-dir <OPUS_FORK_BREP_DIR> --out <OUT>/fork_strength_report.json
python -m contour.fork_strength.plot_fork --report <OUT>/fork_strength_report.json --out <OUT>/fork_strength_summary.png
CONTOUR_FORK_STRENGTH_OUT=<OUT> pytest hand20/contour/fork_strength/test_fork_strength.py -v
```

---

# `contour.fork_strength` (`seat-review92` Reconciled Developer Tools)

Portable, corrected analytic lever/seat-bearing tools and regression tests reconciling `fork-strength82` vs `seat-reinforce91` across all 4 digits (`little`, `ring`, `index`, `middle`). Zero host or local paths embedded.

## Key Corrections
- Fixes `fork-strength82`'s prose contradiction (`39.36 N` ≈ `39.4 N` at middle pad `y = 22.50 mm`, **NOT** `41.5 N`).
- Includes the **`132.83 N` (`~133 N`) reverse dorsal pull** (middle cap end `y = 24.17 mm`, split-face fulcrum `y = 16.20 mm` pre-contact) in ALL seat bearing and floor punch-shear screens.
- Clearly labels all material properties as **ASSUMED DESIGN INPUTS ONLY** (`lab_validated = False`, `creep_verified = False`, `manufacturing_approved = False`, `hardware_exists = False`). **NO `10 N` rating is issued.**

## Portable CLI Usage (Single-Threaded via `one_thread.py`)
```bash
PYTHONPATH="<seat-review92-root>/hand20" python "<ops-root>/cap/one_thread.py" \
  -m contour.fork_strength.seat_study \
  --brep-dir "<opus-fork-brep-dir>" \
  --fea-report "<fork-strength82-report-json>" \
  --out-dir "<seat-review92-root>/out"

PYTHONPATH="<seat-review92-root>/hand20" python "<ops-root>/cap/one_thread.py" \
  -m contour.fork_strength.seat_plot \
  --report "<seat-review92-root>/out/seat_review92_report.json" \
  --out-png "<seat-review92-root>/out/seat_review92_reconciled_comparison.png"

PYTHONPATH="<seat-review92-root>/hand20" \
  SEAT_REVIEW92_REPORT="<seat-review92-root>/out/seat_review92_report.json" \
  pytest -q "<seat-review92-root>/hand20/contour/fork_strength/test_fork_strength.py" \
            "<seat-review92-root>/hand20/contour/fork_strength/seat_test.py"
```
