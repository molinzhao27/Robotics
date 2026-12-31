# HAND20 Contour MCP Differential Gear-Mesh Deflection Audit

Portable first-party analysis extracting differential 6-DOF rigid-body transforms between the `MR106` pinion bearing seat and the two `Ø4.5` MCP cheek bush bores on `middle_mcp_cap`, and re-evaluating the actual CAD `index_mcp` bevel-gear pair (`pinion` + `joint_gear`) under those measured FEA frames.

> **Scope & Disclaimer:** Evaluates linear-elastic housing deflection of `middle_mcp_cap` only, projected onto rigid CAD bevel-gear solids. It does **not** certify gear strength, fatigue life, or system-level clearance. Unmodeled series compliances (carrier elasticity, floating `MR106` bearing internal clearance/Hertzian contact, shaft/dowel bending, and as-machined datum/shim stackup) are explicitly separated below.

## 1. Method & Coordinate Convention

1. **Unaltered FEA Reuse (`extract.py`):** Reuses the verified quadratic-tet (`C3D10`) meshes and boundary/load builders from `contour.strength` on `middle_mcp_cap` (`h = 0.25, 0.18, 0.13 mm`; `bonded_legs`, `screws_only`, `rigid_rear`; `17-4PH H900` and `7075-T651`).
2. **Differential 6-DOF Fit:** Fits separate least-squares rigid-body transforms (small-angle linearized Kabsch/SVD, audited against full `SE(3)` rotation) to:
   - the `MR106` bearing seat bore nodes (`T_seat`), and
   - the combined `+Z`/`-Z` `Ø4.5` MCP cheek bush bore nodes (`T_cheek`),
   both expressed at the bevel-gear cone apex `O = (0, 0, 0)`.
   The relative transform of the pinion frame with respect to the gear frame is `ΔT = T_cheek^{-1} · T_seat`, with projection audit error `< 1.2e-6 mm` and force equilibrium residual `< 6e-11` across all 36 runs.
3. **Physical Sign Convention:**
   - `dy > 0`: pinion moves along `+Y` **toward** cone apex `(0,0,0)`.
   - `dx_g = +Δt_x > 0`: equivalent to gear moving along `-X` **toward** cone apex (`dx_g < 0` **opens** the mesh away from apex).
   - `dz`: hypoid axis offset (`±Z`).
   - `rz > 0`: shaft angle **closing** (`90° - rz`, swinging `-Y` pinion axis toward `+X` gear axis).
4. **Actual CAD Gear-Pair Evaluation (`gear_eval.py`):** Loads the exact `index_mcp` `pinion` and `joint_gear` solids from `contour/gears/miter.py`, tessellates to `0.5 µm` chord error (`manifold3d`), rolls both gears to flexion angle `q` (`rot_Y(-q)` on pinion, `rot_X(-q)` on gear), applies the full 6-DOF relative rigid transform `ΔT` to the pinion, and rocks the gear in `rot_X(-e)` to find exact free play `[lo, hi]` and remaining normal heel backlash (`R_heel = 5√2 mm`, `α = 20°`, `δ = 45°`):
   - `CLEAR`: zero overlap at nominal phasing `e = 0`, positive free rock.
   - `SINGLE_FLANK_ENGAGEMENT`: overlap at `e = 0`, but a shifted free window exists (elastic tooth windup / transmission-error shift, **not** a jam).
   - `BILATERAL_JAM`: no free rock angle exists across `[-1.5°, +1.5°]` (simultaneous two-flank binding).

## 2. Regression & Negative Controls (`q = 45°`)

Exact OCCT B-rep nominal centered clearance at `q = 45°`: **`0.010027 mm`** (zero overlap), matching the independent Mac gear check (`0.00984 mm`) within `0.19 µm`.

| Control Case (`q = 45°`) | Classification | Free Rock (deg) | Normal Heel Backlash (µm) | `e = 0` Overlap (mm³) | Notes |
| --- | --- | ---: | ---: | ---: | --- |
| Unloaded nominal (`ΔT = I`) | `CLEAR` | `0.3698` | `30.33` | `0.00e+00` | Matches Mac `30.0 µm` nominal |
| Mac pinion `+0.0319 mm` toward apex | `BILATERAL_JAM` | `0.0000` | `0.00` | `4.68e-07` | Exact axial jam threshold |
| Mac gear `-0.0385 mm` toward apex | `BILATERAL_JAM` | `0.0000` | `0.00` | `1.11e-06` | Exact axial jam threshold |
| Mac both `0.0222 mm` toward apex | `BILATERAL_JAM` | `0.0000` | `0.00` | `9.23e-07` | Exact axial jam threshold |
| Mac closing angle `+0.3662°` | `BILATERAL_JAM` | `0.0000` | `0.00` | `1.99e-06` | Exact angular jam threshold |
| Opening angle `-0.3662°` | `CLEAR` | `0.7507` | `61.56` | `0.00e+00` | Confirms `rz` sign convention |
| Mac hypoid `dz = +0.0115 mm` | `SINGLE_FLANK_ENGAGEMENT` | `0.3192` | `26.18` | `2.73e-07` | First-flank shift, **not** bilateral jam |
| Mac hypoid `dz = -0.0115 mm` | `SINGLE_FLANK_ENGAGEMENT` | `0.3159` | `25.91` | `1.17e-06` | First-flank shift, **not** bilateral jam |
| Negative control: hypoid `dz = +0.025 mm` | `SINGLE_FLANK_ENGAGEMENT` | `0.2428` | `19.91` | `7.44e-03` | Large windup, still `19.9 µm` free rock |
| Negative control: both `+0.035 mm` | `BILATERAL_JAM` | `0.0000` | `0.00` | `3.28e-03` | Confirmed axial bilateral jam |
| Negative control: closing `+0.60°` | `BILATERAL_JAM` | `0.0000` | `0.00` | `1.07e-02` | Confirmed angular bilateral jam |

## 3. Measured FEA Differential Deflections & Gear-Pair Results (`q = 45°`)

Mesh convergence from `h = 0.25 → 0.18 → 0.13 mm` (`268k → 523k → 1.095M` DOFs) is `< 0.5%` on all 6-DOF relative components.

| Run | Load Case | `dy` (µm) | `dx_g` (µm) | `dz` (µm) | `rz` (deg) | Cheek Non-Rigid RMS (µm) | CAD Status | Heel Backlash (µm) | Mult. to 1st-Flank / Jam |
| --- | --- | ---: | ---: | ---: | ---: | ---: | --- | ---: | --- |
| `17-4PH` `h=0.13` `bonded_legs` | `+0.35 N·m` | `+0.27` | `-7.46` | `+2.53` | `+0.0057` | `4.07` | `CLEAR` | `31.60` | `>100× / >100×` |
| `17-4PH` `h=0.13` `bonded_legs` | `-0.35 N·m` | `-1.22` | `-7.85` | `-3.15` | `+0.0076` | `4.13` | `CLEAR` | `32.52` | `>100× / >100×` |
| `17-4PH` `h=0.13` `bonded_legs` | `+5 N` side | `-0.26` | `-2.57` | `-0.21` | `+0.0051` | `2.46` | `CLEAR` | `30.94` | `>100× / >100×` |
| `17-4PH` `h=0.13` `bonded_legs` | `-5 N` side | `+0.26` | `+2.57` | `+0.21` | `-0.0051` | `2.46` | `CLEAR` | `29.04` | `15.1× / 16.8×` |
| `17-4PH` `h=0.13` `bonded_legs` | `5 N` tip + gear | `+0.35` | `-11.06` | `+3.57` | `+0.0085` | `6.03` | `CLEAR` | `32.15` | `>100× / >100×` |
| `17-4PH` `h=0.13` `bonded_legs` | `0.90 N·m` stall | `+0.70` | `-19.18` | `+6.51` | `+0.0145` | `10.45` | `CLEAR` | `33.08` | `>100× / >100×` |
| `17-4PH` `h=0.18` `screws_only` | `+0.35 N·m` | `+0.29` | `-7.75` | `+2.81` | `+0.0058` | `4.27` | `CLEAR` | `31.62` | `22.2× / >100×` |
| `17-4PH` `h=0.18` `screws_only` | `-5 N` side | `+0.33` | `+3.01` | `+0.21` | `-0.0066` | `2.64` | `CLEAR` | `28.83` | `13.3× / 14.2×` |
| `17-4PH` `h=0.18` `screws_only` | `0.90 N·m` stall | `+0.75` | `-19.93` | `+7.23` | `+0.0149` | `10.99` | `CLEAR` | `33.02` | `8.66× / >100×` |
| `17-4PH` `h=0.18` `rigid_rear` | `-5 N` side | `+0.12` | `+1.88` | `+0.10` | `-0.0034` | `1.76` | `CLEAR` | `29.43` | `20.3× / 22.9×` |
| `7075-T651` `h=0.18` `bonded_legs` | `+0.35 N·m` | `+0.76` | `-20.04` | `+6.76` | `+0.0150` | `10.80` | `CLEAR` | `33.17` | `>100× / >100×` |
| `7075-T651` `h=0.18` `bonded_legs` | `-5 N` side | `+0.66` | `+6.84` | `+0.58` | `-0.0135` | `6.56` | `CLEAR` | `26.50` | `5.66× / 6.32×` |
| `7075-T651` `h=0.18` `bonded_legs` | `5 N` tip + gear | `+0.98` | `-29.71` | `+9.53` | `+0.0228` | `16.02` | `CLEAR` | `34.48` | `>100× / >100×` |
| `7075-T651` `h=0.18` `bonded_legs` | `0.90 N·m` stall | `+1.95` | `-51.53` | `+17.37` | `+0.0387` | `27.77` | `CLEAR` | `36.48` | `>100× / >100×` |

## 4. Engineering Interpretation, Risks & Open Data

1. **No Housing-Driven Bilateral Jam in `17-4PH H900`:** Across all 36 runs (`q = 45°` and `q = 0°`), the elastic deflection of `middle_mcp_cap` alone **never** causes bilateral jamming or even first-flank contact. Under all gear-torque cases (`±0.35 N·m`, `5 N tip + gear`, `0.90 N·m stall`), the gear separating force pushes the cheek bores in `+X` (`dx_g < 0`), **opening** the mesh and slightly increasing backlash (`30.3 → 31.6–33.1 µm` in steel).
2. **Only Backlash-Closing Load Direction (`-5 N` Lateral Side Load):** Pushing the finger in `-X` toward the cone apex reduces backlash by `1.3–1.5 µm` in `17-4PH H900` (`13–17×` margin to contact/jam) and `3.8 µm` in `7075-T651` (`5.7–6.3×` margin).
3. **Why `7075-T651` Cap Is Still Undesirable at High Torque:** Even though `7075-T651` does not jam (it opens the mesh to `36.5 µm` at `0.90 N·m` stall), its `dx_g = -51.5 µm`, hypoid `dz = +17.4 µm`, and non-rigid cheek spread (`27.8 µm` RMS) are `2.7×` larger than `17-4PH H900` and will shift tooth contact strongly toward the heel/edge under peak torque.
4. **Unmodeled Compliance & Floating Bearing Caveats (Open Data):**
   - **Carrier & Fastener Joint Compliance:** `middle_mcp_cap` is mounted onto the `7075-T651` palm/carrier. `screws_only` vs `bonded_legs` bounds cap-leg flexibility (`~10–15%` change in `dx_g`/`dz`), but elastic compliance of the carrier itself and screw-joint micro-slip are not in this single-body FEA.
   - **Floating `MR106` Bearing Setup:** Radial/axial internal play and Hertzian raceway deflection of the floating `MR106` bearing are unmodeled. Do **not** assume bearing play is large enough to absorb tight machining stackup, and do **not** assume zero radial/axial runout under reversing loads.
   - **Shaft / Dowel / Bushing Compliance & Machining Stackup:** Pinion shaft bending, `Ø4.5` bush bore clearance, and as-machined datum tolerances consume the static `30 µm` backlash budget directly (since `22–38 µm` axial closure causes bilateral jam). Benchtop shimming and feeler/dial-indicator backlash verification at `q = 0°, 45°, 90°` under `±5 N` side load remain required.

## 5. Reproducibility

Run in single-thread mode (`OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1`):

```bash
# 1. Extract 6-DOF relative FEA transforms (requires FEA env + contour.strength on PYTHONPATH)
python -m contour.deflection.extract --brep-dir <MESH_DIR> --out <OUT_DIR>

# 2. Evaluate actual CAD bevel-gear pair (requires cadquery + manifold3d env)
python -m contour.deflection.gear_eval --gears-dir <GEARS_DIR> --transforms <OUT_DIR>/fea_transforms.json --out <OUT_DIR>/gear_deflection_audit.json

# 3. Generate summary figure
python -m contour.deflection.plot_deflection --transforms <OUT_DIR>/fea_transforms.json --audit <OUT_DIR>/gear_deflection_audit.json --out <OUT_DIR>/deflection_audit.png

# 4. Run verification tests
CONTOUR_DEFLECTION_OUT=<OUT_DIR> pytest hand20/contour/deflection/test_deflection.py -v
```
