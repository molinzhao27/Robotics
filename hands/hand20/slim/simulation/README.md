# HAND20 Slim Plate Physics & Contact Simulation (`slim/simulation`)

## Current primary R120 L8

`grasps.json` supplies four horizontal proxy trials at the current geometry ID. `grasps_pre_r120.json` preserves the former file unchanged. The historical Option C and earlier trials are still bound to their own geometry. The loaders reject any stale ID, including a startup file from another hand. The ID covers joint frames, limits, axes, lengths, motor stations, drive stack and mass. It does not cover poses, surface meshes or wiring. Verify those inputs independently.

```sh
python -m slim.simulation.plan --trial sphere --workers 1 --replay-seed --out .work/replay
python -m slim.simulation.plan --trial sphere --workers 1 --from-preset --seconds 30 --out .work/plan
python -m slim.simulation.search.ball_cmc60.r120 --out .work/oblique.json
```

The first command uses the unrounded horizontal trial and reports the nominal and all six 2 mm errors. An early drop during optimization is replayed in full for output. A failed nominal pickup exits unsuccessfully after writing its measurements. The second command refines that seed with the existing worst-placement objective. `--start` reads a saved plan for the same rig and object. Without any starting file or preset, the solver still starts from statics.

The cylinder uses an R120 wrap with revised finger squeeze. The key uses a thumb contact re-solve and a small index and center adjustment. Their proxy contacts can include housings. The two-finger side sphere is a fresh R120 statics solve and a real spin/drop regression. These tests do not demonstrate a soft-only pickup. The three-finger sphere carries the exact ballstop angles. Its tilted motion, timing, true CAD test and parked-release negative are documented in [the R120 sphere protocol](search/ball_cmc60/README.md).

The remaining studies describe older geometries and their original files. Their success rates do not transfer to R120.


## Real-CAD Plate Contact Adapter (`--variant mechanical --final`)

Portable 20-axis CPU MuJoCo 4.2.0 simulation adapter supporting **actual Plate cover CAD (`--variant mechanical --final`) as the primary grasp model**, while preserving strict bare mechanism (`--variant mechanism --final`) and nominal 2 mm fingertip stand-in (`standin --from-manifest`) as separate controls.

**Scope & Caveats (Engineering Screen Only):**
- **Prior-layout / exploratory friction qualifier:** Current Plate contact configuration targets `layout50` / prior nail seat (predating `nnail55` nail-seat blunting) and uses **exploratory assumed TPU/elastomer friction** (`0.25` hard / `0.55` soft, rigid contact `solref = 6 ms`, `condim = 3`, `0.21 N·m` torque-capped servos) — **do not cite as a measured elastomer, textile, or payload rating**. No generated `out/` sweep artifacts are committed here; a full re-sweep on the frozen profile (`poses35`) and revised tips/nails will supersede.
- **Strict input validation:** `inertia.py` accepts strict exports (`slim.build --variant mechanical --final` and `--variant mechanism --final`, `provisional=False`), skips the 55 `reference` electronics/wiring parts (connector keepouts, rear taps, deformable looms) from rigid inertia, and refuses deformed cover snapshots (`organic`, `balanced`, or non-rigid cover/link parts). `check.py --expect-variant mechanical|mechanism` enforces variant matching.
- **Palm `wrist_loom_band` (`A-A-52081`) density design estimate:** `inertia.py` resolves CID `A-A-52081` flat braided polyester (PET) lacing tape (`wrist_loom_band`, `53.869 mm³`, palm-mounted) strictly on the `a-a-52081` spec token (never on `"waxed"`) at **`1.38 g/cm³`** (solid PET, yielding **`0.0743 g`** on the modeled CAD volume). This is a **conservative design estimate** for solid PET over the modeled volume — **not** a guaranteed mass maximum for filled, knotted, or untrimmed assemblies (lot-weighing the cut-and-knotted spool sample is required). **Finish-text advisory:** CID `A-A-52081` Finish **C** specifies `7–17 wt%` synthetic rubber/elastomer, whereas Finish **B** specifies microcrystalline wax (primary references: DLA ASSIST/Quick Search [`https://quicksearch.dla.mil/`](https://quicksearch.dla.mil/) for CID `A-A-52081` / superseded `MIL-T-43435 Type II`; polyester lacing tape manufacturers Atkins & Pearce [`https://www.atkinsandpearce.com/`](https://www.atkinsandpearce.com/) and Western Filament [`https://www.westernfilament.com/`](https://www.westernfilament.com/)); BOM strings pairing `"waxed"` with `"A-A-52081-C"` carry conflicting finish wording. Because `wrist_loom_band` is fixed to the position-controlled palm (`0.034–0.037%` of palm mass, `< 0.01%` of total hand mass), it introduces zero gravitational load on the 20 digit actuators and no material effect on pickup results. Unspecified `"waxed"` strings remain strictly rejected.
- **Concave Plate decomposition & contact hygiene:** `replay.py` applies finer `2.5 mm` convex slicing (`FINE_SLAB_MM`) to concave Plate cups, nails, shells, clamps, backs, and `thumb_ip_pad` (`4.0 mm` elsewhere) with `surface_fidelity()` against exported STL triangles. `audit.py` checks `force_on_real_surface` and classifies held contacts into `pad`, `nail`, `flank_or_shell`, `backing_or_hardware`, `screw_head`, and `fixture`, plus link-local `sole` / `flank` / `dorsal` normal shares.
- **Truthful controls:** `held_open`, `unpowered`, `release` (`3.30–3.75 s`), `half_step`, `slick`, mass/friction sweeps, and `geometry_id` compatibility (note: `geometry_id` hashes frames/axes/lengths/limits/stations, NOT tip underside mesh contours — always re-run `check` after tip/cup/nail edits).

### Portable Plate / Bare / 2 mm Control Revalidation Commands
From `hands/hand20/`:
```sh
python -m pytest -q slim/simulation/tests
python -m slim.simulation.revalidate --out .work/plate-reval --with-2mm-control --jobs 2
python -m slim.simulation.revalidate --out .work/plate-reval --full --with-2mm-control --jobs 2
```

---

## Historical Contact & Retuned Pad Study (`contact-delivery`, preserved)

Headless 20-axis CPU MuJoCo 4.2.0 simulation of the HAND20 Slim hand addressing:
1. Distinct retuned closure strategy for trial 2 mm fingertip pads ([grasps_pads.json](grasps_pads.json)), respecting all joint limits, `slim.fingers.feasible`, and `thumb_cmc >= 5°` during `thumb_opposition ∈ [20°, 70°]`.
2. Preventing trapped `drive_index_dip_stator` / `index_mcp_cheek` contact (both on pads and bare [grasps_bare_retuned.json](grasps_bare_retuned.json)).
3. Held-out perturbation sweeps (`±3 mm` and diagonal offsets outside `plan.py`'s `±2 mm` stress set), mass/friction sensitivity, early drop/saturation diagnostics (`first_drop_s`, `first_cap_s`, `peak_torque_joint`), and truthful controls (`held_open`, `unpowered`, `release`, `half_step`).
4. Clearly separated **exploratory integral white glove** sensitivity (`EXPLORATORY_INTEGRAL_GLOVE`, referencing `style.md` A Seam / B Pearl compliance targets without inventing CAD dimensions).

**This is an engineering screen, not a hardware measurement or payload rating.**

## Provenance & Provisional Status

- **Base composite:** `core17/hand20` (`release13` + `delta14` palm v1.0 & poses) + `delta15/hand20/slim` (`electronics.py` + `wiring/`). All rigid mechanical and electronics parts are identical to `wired19/hand20/slim` (which updates `assembly.py` and deformable `wiring/*` reference looms; deformable looms are intentionally excluded from static rigid FK).
- **Provisional mass caveat:** 357 rigid solid parts are included (`775.21 g` bare, `778.88 g` with 4 trial 2 mm pads); 55 `reference` connector keepouts, rear taps, and deformable wire looms are excluded (`provisional: true`). Do not quote as strict final hardware mass.
- **Trial 2 mm pads label:** `standin.py --pads` adds 4 trial 2 mm polyurethane elastomer fingertip soles (`standin: true`, `trial_pads: true`, +3.67 g, *"Trial 2 mm sole, not a designed part"*).
- **Geometry fingerprint (`geometry_id`):** `317bffc4d07710d720f77f6e46e536e359cfd0bef1cf82840a48412fc79f0c79`.

## Raw vs Retuned Closure Strategy (`slab`, 4 mm CAD slices, calibrated `mu = 0.25`)

| Config | Trial | Case | Ret. | Lift (mm) | Max Slip (mm) | Rot (deg) | Peak τ (N·m) [Joint] | At Cap (s) | Drop (s) | Pad Share | Non-Pad Contact |
|---|---|---|---:|---:|---:|---:|---|---:|---:|---:|---|
| Bare (`grasps.json`) | `cylinder` | `baseline` | **PASS** | 59.63 | 0.72 | 0.3 | 0.162 [`thumb_opposition`] | 0.000 | — | 90.13% | `index_mcp_cheek` 9.87% |
| Bare (`grasps.json`) | `lateral` | `baseline` | **PASS** | 61.98 | 0.33 | 0.6 | 0.176 [`thumb_opposition`] | 0.000 | — | 76.93% | `drive_index_dip_stator` 23.07% |
| Bare Retuned (`grasps_bare_retuned.json`) | `lateral` | `baseline` | **PASS** | 52.76 | 0.43 | 1.0 | 0.117 [`index_mcp`] | 0.000 | — | 94.96% | `drive_index_dip_stator` 5.04% |
| Bare (`grasps.json`) | `sphere` | `baseline` | **PASS** | 56.66 | 3.03 | 3.5 | 0.165 [`middle_mcp`] | 0.000 | — | 100.0% | none |
| Bare (`grasps.json`) | `sphere_side` | `baseline` | FAIL | 58.86 | 1.51 | 71.3 | **0.210** [`index_mcp`] | 3.183 | — | 100.0% | none (`rotation`) |
| Pads Raw (`grasps.json`) | `lateral` | `baseline` | PASS | 62.86 | 0.74 | 1.6 | **0.210** [`thumb_opposition`] | 3.149 | — | 79.06% | `drive_index_dip_stator` 20.94% |
| Pads Raw (`grasps.json`) | `sphere` | `baseline` | FAIL | -95.04 | 808.36 | 179.9 | **0.210** [`middle_mcp`] | 1.523 | 2.938 | 100.0% | dropped (over-clamped) |
| Pads Raw (`grasps.json`) | `sphere_side` | `baseline` | FAIL | -37.94 | 108.53 | 126.2 | **0.210** [`index_mcp`] | 3.053 | 4.350 | 100.0% | dropped (over-clamped) |
| **Pads Retuned (`grasps_pads.json`)** | `cylinder` | `baseline` | **PASS** | 60.22 | 0.92 | 2.1 | 0.178 [`thumb_opposition`] | 0.000 | — | **93.14%** | `index_mcp_cheek` 6.86% |
| **Pads Retuned (`grasps_pads.json`)** | `lateral` | `baseline` | **PASS** | 58.48 | 0.47 | 2.0 | 0.202 [`index_mcp`] | 0.000 | — | **99.35%** | `drive_index_dip_stator` 0.65% (`0.0%` soft) |
| **Pads Retuned (`grasps_pads.json`)** | `sphere` | `baseline` | **PASS** | 58.52 | 1.46 | 2.1 | 0.176 [`thumb_cmc`] | 0.000 | — | **100.0%** | none |
| **Pads Retuned (`grasps_pads.json`)** | `sphere_side` | `baseline` | FAIL | 61.44 | 2.69 | 47.1 | **0.210** [`index_mcp`] | 3.167 | — | 100.0% | none (`rotation`) |

## Held-Out Perturbations (`±3 mm` & Diagonals) & Mass/Friction Sensitivity

- **Held-out perturbations (8 cases/trial outside `plan.py`'s `±2 mm` set: `up/along/depth ±3 mm`, `diag_up+2_along+2`, `diag_up-2_depth+2`):**
  - `bare_calibrated`: `cylinder` **8/8**, `lateral` **7/8** (fails `along_-3mm` approach), `sphere` **2/8** (drops `up_-3mm` at `2.179 s`, `depth_+3mm` at `2.169 s`, `depth_-3mm` at `3.223 s`), `sphere_side` **1/8**.
  - `pads_retuned_cmd`: `cylinder` **8/8**, `lateral` **6/8** (fails `along_±3mm` approach), `sphere` **6/8** (3× improvement over bare; drops `up_-3mm` at `2.162 s`, `diag_up-2_depth+2` at `4.043 s`), `sphere_side` **1/8**.
- **Mass & friction sensitivity (`1.25x..2.0x` mass; `mu = 0.08..0.55`):**
  - `cylinder`: bare passes up to `1.5x` (`142.5 g`) and `mu >= 0.15`; **retuned pads pass up to `2.0x` (`190 g`) and `mu >= 0.12`**.
  - `lateral`: both pass up to `2.0x` (`64 g`) and `mu >= 0.08` (flat normal clamping; drops on `release`).
  - `sphere`: bare passes up to `2.0x` (`64 g`) and `mu >= 0.20`; **retuned pads pass up to `2.0x` (`64 g`) and `mu >= 0.12`**.
  - `sphere_side`: **0/9** on both bare and retuned pads at rigid `solref=6ms`, `condim=3` (unresolved negative result: 2-finger smooth sphere pinch without torsional resistance spins `> 25°` and saturates `index_mcp` at `0.210 N·m`).

## Exploratory Integral White Glove Sensitivity (`EXPLORATORY_INTEGRAL_GLOVE`)

Clearly separated from calibrated bare and trial 2 mm pads: uses `pads` CAD + `grasps_pads.json` with compliant contact `solref = [0.012 s, 1]` (representing Shore 00-50–10A / knit+foam compliance per `style.md`), uniform glove friction `mu ∈ {0.25, 0.35, 0.45, 0.55}`, and finite-patch torsional friction `torsion ∈ {0.0, 0.2, 0.4} mm` (`condim = 4` when `> 0`). No CAD dimensions were invented.

- **`cylinder`, `lateral`, `sphere`:** **12/12 retained** across all `mu` and `torsion` values.
- **`sphere_side`:**
  - `mu = 0.25`: **FAIL** (drops).
  - `mu = 0.35`: **PASS (3/3)** (`lift 62.5–62.6 mm`, `slip 3.25–3.36 mm`, **`rot 8.9–11.2°`** — down from `47.1°` rigid!). Note `index_mcp` still peaks at `0.210 N·m`.
  - `mu = 0.45–0.55`: holds with `rot 9.2–12.0°` and `slip 1.86–2.22 mm`, **but truthfully fails the `< 1 mm` rigid `penetration` gate** under `solref = 12 ms` compliance + `0.210 N·m` clamping (documented, not hidden).
- **Exploratory glove release control (`mu=0.55, torsion=0.4 mm, solref=12 ms`):** **4/4 dropped cleanly** (`end_normal_N = 0.00 N`), proving zero fake sticking.

## Controls, Contact Hygiene & Design Alerts

- **Controls:** `negative_controls: True`, `release_controls: True`, `exploratory_glove_release_controls: True`.
- **Contact hygiene:** **0.0% screw-head contact**, **0.00 s fixture brushing**, **0 new cross-link part clashes** across all nominal runs.
- **Unresolved / Design Alerts:**
  1. `delta14` named poses `pinch_middle` (`thumb_cmc = 4.84°`) and `pinch_ring` (`4.39°`) still violate `thumb_cmc >= 5°` during opposition `20–70°`. All `grasps*.json` trajectories obey the rule.
  2. `sphere_side` remains unresolved at rigid `condim=3` (saturates `index_mcp` at `0.210 N·m` and spins `47.1°` pads / `71.3°` bare). Resolving 2-finger sphere orientation physically requires either a 3-point tripod grasp (`sphere`) or compliant elastomer/glove torsional patch resistance (which must be measured on hardware, not assumed).

## Repeat / Rerun After Final Release

From any HAND20 root (e.g., `wired19/hand20` or final release) with `slim/simulation` installed:

```sh
python -m pytest -v slim/simulation/tests
python -m slim.simulation.standin --out .work/bare
python -m slim.simulation.standin --pads --out .work/pads
python -m slim.simulation.study \
  --bare-manifest .work/bare/manifest.json \
  --pads-manifest .work/pads/manifest.json \
  --bare-grasps slim/simulation/grasps.json \
  --pads-grasps slim/simulation/grasps_pads.json \
  --provisional --jobs 2 --out .work/study
python -m slim.simulation.check --manifest .work/pads/manifest.json --grasps slim/simulation/grasps_pads.json --provisional --surface slab --jobs 2 --out .work/check-pads-retuned
```

## Option C (`geometry_id = 3e7b1111...`) Stock Horizontal-Wrist Grasps & Archived Pre-C Files

- **Active default (`grasps.json`, `SHA-256 = bcc7d9ccbfeed9a2...`):** Retuned on Option C (`3e7b1111...`) stock horizontal-wrist kinematic stand-in proxies (`models.hand` capsules/boxes — **NOT** full 416-part or 443-part CAD proof):
  - `cylinder`, `lateral`, and `sphere` pass all stock proxy gates + negative controls (`held_open`, `unpowered` limp `0 N·m`, `release`).
  - **`sphere_side` (known adverse failure):** Still fails the `rotation` gate (`179.98°` spin, `retained = False`), retained explicitly as an adverse test in `tests/test_simulation.py` and **never** counted as a pass.
- **Optional non-default oblique preset (`grasps_option_c.json`):** Contains the `+18°` tilted-wrist `grip224` working-416 sphere preset (`load_presets(rig)`); not labeled as the stock horizontal-wrist default.
- **Archived pre-C datasets (`geometry_id = 317bffc4...`):** `grasps_pre_c.json`, `grasps_pads.json`, `grasps_bare_retuned.json`, and `grasps_plate.json` are preserved verbatim for pre-C reproduction and fail closed (`ValueError: tuned for another geometry`) on active Option C. Full CAD slab controls (`grasps_pads`, `grasps_bare_retuned`, `grasps_plate`) require fresh Option C CAD solves after real 412/416/443 exports land.
