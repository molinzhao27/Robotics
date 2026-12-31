# HAND20 Contour Tendon Hand — Bounded 3D FEA Feasibility Screen

**Archive:** `layout50/hand20` (commit `a6df58474e82bfc7728e8b720796c2861b5be3ef`, 399-part deduplicated v4.2 assembly).  
**Independent feasibility screen only — NOT a hardware or full-strength certification.**  
Date: 2026-12-30. Units: **mm, N, MPa, N·mm** (N·m noted where compared with drive torque).

## Gap Addressed & Governing Weak-Link Selection

Prior Contour docs already provide 1D analytical screens for `m0.5 z20` gear tooth Hertz/root stress, `MR106` bearing `P_0`, `M2` face-coupling preload (`contour/gears/README.md`), and `ss045` `0.45 mm` 316 SS tendon tension (`54.2 N` rated / `119.7 N` stall vs `145 N` MBL, `contour/cable/contour-cable.md`). **Zero 3D FEA existed on the machined load-carrying drive supports.**

To fill that gap without false benefits from an idealized gear-tooth mesh, this study screens the two governing actual B-Rep metal supports of the longest (`middle`) finger:
1. **`middle_mcp_cap` (`17-4PH H900`, `1181.36 mm³`):** Carries both the `MR106` pinion bearing (`1.20 mm` thin nose, `Ø10 H6` lipless bore) under analytical bevel-gear forces (`0.35 / 0.55 / 0.90 N·m`) and the two `Ø4.5` cheek bush bores (`1.20 mm` wire-side cheek / `2.20 mm` gear-side cheek) under `5 N` straight fingertip press and side loads (`103.5 mm` lever), reacting into `4× M1.6` side-screw legs on `7075-T6` `carrier_body`.
2. **`middle_bridge_dorsal` (`17-4PH H900`, `275.04 mm³`, with v4.2 `_spread_fan_cut`):** Carries the `Ø6` spread pivot journal under `5 / 7 N` press overturning (`30.6 / 42.9 N` journal couple across `20.8 mm` Z-span) and `5 N` sideways spread torque (`79.7 N` on the `8.0 mm` dorsal rod-pin crank arm) into `2× M1.6` foot screws and a `1.0 mm` key.

## Quantitative Results & Mesh/Fixture/Material Sensitivity

### 1. `middle_mcp_cap` (3 Mesh Levels: `268k → 523k → 1,095k` DOFs, `h = 0.25 / 0.18 / 0.13 mm`)

| Case (`bonded_legs`, 17-4PH H900) | `h = 0.25` (MPa) | `h = 0.18` (MPa) | **`h = 0.13` (MPa)** | Candidate yield / peak | Max disp. (mm) | Governing zone |
|---|---:|---:|---:|---:|---:|---|
| `gear_035Nm` (bench cap: `84.5 N` `F_t`, `21.8 N` `F_ax/F_rad`) | 91.3 | 94.4 | **88.8** | 12.42 | **0.0187** | Front web / nose `[-4.2,-9.0,-5.6]` |
| `tip_side_5N` (`517.4 N·mm` overturning across cheeks) | 43.5 | 45.7 | **47.9** | 23.04 | **0.0090** | `1.20 mm` wire cheek `[-9.4,-3.0,-2.0]` |
| `tip_press_5N_with_gear` (`0.517 N·m` gear + `5 N` shear) | 135.5 | 140.0 | **131.7** | 8.37 | **0.0277** | Front web / nose |
| `gear_090Nm_stall` (uncapped motor peak) | 234.9 | 242.8 | **228.4** | **4.83** | **0.0482** | Front web / nose |

* **Fixture sensitivity (`h = 0.18`, `screws_only` / `bonded_legs` / `rigid_rear`):** `gear_035Nm` `83.2 / 94.4 / 104.8 MPa`; `tip_side_5N` `45.7 / 45.7 / 46.0 MPa` (`< 1%` sensitivity on the thin wire cheek); `gear_090Nm_stall` `213.8 / 242.8 / 269.5 MPa`.
* **Material sensitivity (`17-4PH H900` vs `7075-T651`, `h = 0.18`):** `7075-T651` hits `243.3 MPa` at `0.90 N·m` (`yield/peak = 1.53`), **but increases elastic deflection `2.68×` (`0.050 mm` at `0.35 N·m`, `0.074 mm` at `5 N` press + gear, `0.129 mm` at stall) — unacceptable against the `0.030 mm` bevel-gear backlash budget.** Keeping `mcp_cap` in **17-4PH H900** is mandatory for gear-mesh stiffness.
* **Hand-calc & CalculiX 2.24 cross-checks:** 1D wire-cheek bending gives `30.4 MPa` (`47.9 MPa` in 3D FEA, `K_t ≈ 1.58` at the `R0.6` cheek corner). Independent CalculiX 2.24 (`h = 0.25`, 268k DOFs, `tip_side_5N`) agrees within **`0.0009%`** (`43.5323` vs `43.5321 MPa` wire cheek; `21.8356` vs `21.8354 MPa` gear cheek; displacement L2 diff `7.64e-7`). Every solve has equilibrium error `< 3e-11`, residual `< 1e-10`, volume error `< 0.002%`.

### 2. `middle_bridge_dorsal` (v4.2 `_spread_fan_cut`, `157k → 404k` DOFs, `h = 0.20 / 0.13 mm`)

| Case (17-4PH H900) | `screws_plus_key` `h = 0.20 / 0.13` (MPa) | `screws_only` `h = 0.20` (MPa) | v4.2 fan-relief zone (MPa) | Candidate yield / peak | Max disp. (mm) |
|---|---:|---:|---:|---:|---:|
| `spread_press_5N` (`30.6 N` journal couple) | 23.6 / **27.0** | 63.2 (foot 80.8) | 22.3 | 40.8 (17.4 screws-only) | 0.0006 |
| `spread_press_7N` (`42.9 N` journal couple) | 33.0 / **37.9** | 88.5 (foot 113.2) | 31.3 | 29.1 (12.5 screws-only) | 0.0009 |
| `spread_side_5N_rod_pin` (`79.7 N` on `8.0 mm` crank) | 168.1 / **169.9** | 167.7 (foot 144.9) | **48.3–53.5** | **6.49** | 0.0058 |

* **Finding:** The v4.2 `_spread_fan_cut` relief stays `<= 53.5 MPa` under all loads and does not compromise bridge strength. Tight engagement of the `1.0 mm` key matters: without key load-sharing (`screws_only`), foot-screw zone stress rises `2.3×` (`63.1 → 144.9 MPa`) under 5 N sideways load.

## Honest Failure Cases & Actionable Evidence (What Actually Governs Contour)

1. **Machined H900 drive supports (`mcp_cap`, `bridge_dorsal`) are NOT the governing failure mode** (`yield/peak >= 4.8` even at `0.90 N·m` stall).
2. **True governing Contour limits (must be bench-validated before full-hand build):**
   * **Bevel-gear mesh stiffness vs `0.030 mm` backlash:** `mcp_cap` alone deflects `0.019 mm` at `0.35 N·m` (`0.028 mm` at `5 N` press + `0.52 N·m`, `0.048 mm` at `0.90 N·m`) before adding `7075-T6` `carrier_body` compliance, bearing end-play, and shaft bending. **Keep the `0.35 N·m` bench torque cap** and verify mesh backlash under load on a one-joint cassette.
   * **`MR106` bearing static brinelling & lipless Loctite 609/680 thrust retention:** Nominal Loctite bond shear is low (`0.23 / 0.36 / 0.59 MPa` at `0.35 / 0.55 / 0.90 N·m` over `94.2 mm²`), but completely sensitive to oil contamination, diametral clearance, and thermal cycling; `MR106` `P_0 > C_0r` (`f_s < 1.0`) at `0.90 N·m`.
   * **`ss045` `0.45 mm` 316 SS tendon (`119.7 N = 82.6%` MBL at stall)**, custom `m0.5 z20` hardened gear contact/fatigue, `M2` face-coupling preload (`617 N` at `0.55 N·m`), and `M1.6` tapped threads in `7075-T6` `carrier_body`.

## Reproducibility

```sh
export OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MPLBACKEND=Agg
python -m pytest contour/strength
python -m contour.strength.study mcp_cap --brep-dir MESH --h 0.13 --fixture bonded_legs --out RUNS
python -m contour.strength.study bridge --brep-dir MESH --h 0.13 --fixture screws_plus_key --out RUNS
python -m contour.strength.study ccx --brep-dir MESH --h 0.25 --ccx ccx --out RUNS
python -m contour.strength.report --runs RUNS --here contour/strength --out OUT
```

Numerical evidence: [results.json](results.json), [materials.json](materials.json). Larger report figures (`mcp_cap_stress.png`, `contour_checks.png`) are written under `out/`.
