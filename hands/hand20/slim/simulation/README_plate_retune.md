# HAND20 Slim Plate Contact-Quality Retune (`plate-retune57`, Merge On Top of `plate-physics53`)

Reproducible controls study and bounded contact-quality retune on the actual `layout50` Strict Plate CAD (`--variant mechanical --final`, 446 parts, `867.384 g`, `provisional=False`; no CAD or material edits, no 2 mm stand-in substitution, no tuning on holdout).

> **Exploratory `layout50` study only — NOT proof of a robust final grasp:** Friction and material values are assumed (uncalibrated in hardware), and contact hygiene remains rejected/constrained on multiple trials (`sphere_side` **47.3%** `drive_index_dip_stator` wedging — **DISQUALIFIED** as clean pad grasp, `cylinder` **10.4%** `drive_thumb_mcp_stator`, `sphere`/tripod **47.4%** `plate_thumb_ip_shell`). Full re-sweep on the frozen profile (`poses35`) and revised cover/nail geometry will supersede.

## Files Added (Merge On Top of `plate-physics53/hand20/slim/simulation/`)
- `grasps_plate.json`: Retuned Strict Plate command set (all 4 trials verified against joint limits, `slim.fingers.feasible`, and `thumb_cmc >= 5°` during `thumb_opposition ∈ [20°, 70°]`).
- `plate_retune.py`: Bounded Plate-first planner (`plan`) and reproducible evaluator (`evaluate`) with explicit penalties for dorsal/backing/stator/nail/screw contact, `plate_thumb_ip_shell` flank hijack, and servo torque clipping (`0.21 N·m`).

## Material & Assumption Caveat
- **Assumed baseline (`baseline_mu0.25`, not physically calibrated):** uniform sliding friction `mu = 0.25`, rigid contact `solref = 6 ms`, zero torsional friction (`condim = 3`), torque cap `0.21 N·m`.
- **Assumed rubber (`assumed_95A_mu0.55`):** simulation-only `soft_mu = 0.55` on elastomer/TPU parts (`plate_*_dip_cup`, `plate_palm_grip`, `thumb_ip_pad`) only. Currently modeled as TPU 95A (cast elastomer plausible for thin walls); **real friction and compliance are unmeasured**, and cover geometry revisions are still in progress.

## Prior (`grasps_pads.json`) vs Retuned (`grasps_plate.json`) on Strict Plate (`mu = 0.25`)

All runs achieved `force_on_real_surface = 1.0`, `0.0%` screw-head contact, `0.0%` nail contact, and `0.00 s` fixture brushing. All negative (`held_open`, `unpowered`) and `release` controls passed (`True`).

| Trial | Command Set | Nom. Ret. | Lift (mm) | Slip (mm) | Rot (deg) | Peak τ (N·m) [Cap s] | ±2 mm Stress | ±3 mm / Diag Holdout (Unseen) | Pad Share | Shell / Backing Contact & Hygiene Verdict |
|---|---|---:|---:|---:|---:|---|---:|---:|---:|---|
| `cylinder` | Prior (`pads53`) | PASS | 59.50 | 1.36 | 0.7 | 0.210 [3.12 s] | 6/6 | 8/8 | 41.4% | `plate_thumb_mcp_back` **35.3%** (dorsal), `index_mcp_clamp` 23.4% |
| `cylinder` | **Retuned (`plate57`)** | PASS | 61.28 | 1.65 | 2.1 | 0.210 [3.26 s] | 6/6 | 8/8 | **59.7%** | `plate_thumb_mcp_back` **0.0%** (`2.0%` soft), **but `drive_thumb_mcp_stator` 10.4%** |
| `lateral` | Prior / Kept | PASS | 53.62 | 2.36 | 13.3 | 0.118 [0.00 s] | 6/6 | 5/8 | **99.2%** | `plate_thumb_ip_shell` 0.8%, **0.0% backing/stator** (cleanest grasp) |
| `sphere` | Prior (`pads53`) | PASS | 59.12 | 0.98 | 1.8 | 0.181 [0.00 s] | 4/6 | 5/8 | 52.5% | `plate_thumb_ip_shell` **47.5%**, 0.0% backing/stator |
| `sphere` | **Retuned (`plate57`)** | PASS | 56.47 | 3.27 | 6.2 | 0.210 [0.16 s] | **6/6** | **7/8** | 52.6% | `plate_thumb_ip_shell` **47.4%** (0.0 s cap at `mu=0.55`); shell lip limits pure pad contact |
| `sphere_side` | Prior (`pads53`) | FAIL | -95.04 | 961.5 | 180.0 | 0.210 [0.55 s] | 0/6 | 1/8 | 50.3% | Dropped at `1.92 s`; `plate_thumb_ip_shell` 49.7% dorsal ejection |
| `sphere_side` | **Retuned (`plate57`)** | PASS* | 60.59 | 3.28 | 12.9 | 0.210 [3.19 s] | 5/6 | 3/8 | 36.8% | **DISQUALIFIED as clean pad grasp:** `drive_index_dip_stator` **47.3%** wedging (`slick_mu0.08` falsely holds via stator wedge) |

## Reproducible Commands

From the HAND20 root (after merging on top of `plate-physics53/hand20/slim/simulation/`):

```sh
python -m slim.simulation.plate_retune evaluate \
  --manifest <path/to/strict-mechanical/manifest.json> \
  --prior slim/simulation/grasps_pads.json \
  --retuned slim/simulation/grasps_plate.json \
  --jobs 2 --out .work/plate-eval
```
