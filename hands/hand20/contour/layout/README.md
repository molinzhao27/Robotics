# `hand20/contour/layout` — Drop-In Contour Layout v0.4 / v4.2-Ready Package

Portable drop-in package designed to sit directly at **`hand20/contour/layout/`** alongside `hand20/contour/{gears,cable,metal}` with **zero name conflicts, zero private paths, zero peer overlays, and zero logs in source**.

## Named Interface Files
- `config/profile.json` — Frozen Contour v0.1 kinematics, 20-axis drive map, joint limits, wrist & PCB datums.
- `config/layout.json` — Derived palm motor transforms, drum centres, spread rods, palm wire tangents, PCB plugs.
- `config/poses.json` — 11 verified target poses including `neutral`, `rest`, `graceful` (index/middle open, ring/pinky curled), `fist`, and 4 pinches.
- `config/adapter_contract.json` — Peer manifest schema (`contour.subassembly.v0.2`) and frozen datums for `gears`, `cable`, `metal`, `glove`.
- `config/fairing_datums.json` — Outer envelope, wrist interface, spread-rod exit keepout, `+X` side tensioner access window, thumb keepout, and `precision25/approved` tip curve reference for future fairing / Opus sculpt.
- `frames.py`, `layout.py`, `palm_cad.py` — First-party kinematic frames, palm datums, and Palm v0.4 B-Rep builder (13 structural solids + 4 internal DIP harnesses w/ `[D1]` `Z = 5.2` fix + 12 retained spread linkage solids).
- `assemble.py` & `reproduce.sh` — Cold reproducible 20-axis integrator & multi-pose + bridge + path + thumb + wall-feather auditor with explicit `--out`.
- `tests/test_layout_v42.py` — Portable regression test suite.

## Cold Reproducible Recipe (Single-Core, `nice -n 15`, Explicit `--out`, 399 Deduplicated Parts)
Copy `hand20/contour/layout/` alongside `hand20/contour/{gears,cable,metal}` (or pass explicit `CONTOUR_{CABLE,METAL,GEARS,CORE34}_DIR`), then run:
```bash
PY=/path/to/venv/bin/python \
ONE_THREAD=/path/to/one_thread.py \
CONTOUR_CABLE_DIR=/path/to/cable \
CONTOUR_METAL_DIR=/path/to/metal \
CONTOUR_GEARS_DIR=/path/to/gears \
CONTOUR_CORE34_DIR=/path/to/core34/hand20 \
OUT_DIR=/path/to/out \
./reproduce.sh
```
* **Exact inventory (`399` hand parts):** `assemble.py` and `manufacture/export_kobra.py` pass `exclude=('dowel',)` to `gears.miter.drive()` so `metal` v4.2 (`Ø1.990 mm` clearance fit + `M2.5` grub) is sole owner of the 8 torque dowels (`407 -> 399`).
* **Gear phase alignment:** Both GLB and STEP emitters use `gears.miter.pinion_angle(joint, q_deg, mirror=mirror)` (`+q` for YZ-mirrored `index`/`middle`/`ring`, `-q` for native `little`), guarded by `assemble.py` and `tests/test_layout_v42.py` (including a negative sign-inversion check).
* All cold caches (`.cold_metal_cache`), logs (`logs/`), STEPs (`step/`), GLBs (`glb/`), renders (`renders/`), and audit JSON (`results/v42_audit.json`) are written exclusively under `--out`.

## Thumb Rule (Contour Distinct — Not Borrowed From Slim)
Contour retains its own validated thumb rule: **`thumb_cmc >= -5°` when `thumb_opposition >= 40°`**, and **`thumb_opposition <= 83.5°`** (distinct from Slim's `CMC >= +5°` for `opp ∈ [20°, 70°]`). The live reshaped `core34/hand20/slim/thumb.py` geometry is built cold and validated directly against Contour Palm v0.4 and `c0.3 ss045` strands across all named poses and interior path samples.

## Which Export Files to Open & Why (`383` vs `399`)
- **Open `glb/contour_v42_{neutral,rest,graceful,fist,pinch_index}.glb` (399 parts)** for full visual inspection, pose review, and complete BOM identity (`399` hand parts = `1-to-1` match with `BOM.csv` / `bom_399_verified.json`, `8` `metal_*_dowel`, `0` `gear_*_dowel`).
- **Open `step/contour_v42_{neutral,graceful}.step` (383 solids)** for exact mechanical B-Rep CAD inspection, machining, and gear-mesh checks. The **16** parts present in the 399-part GLB/BOM but omitted from the 383-solid mechanical STEP are mesh-only palm electronics envelopes (`pcb`, `plug_J1..plug_J10`, `loom_0..loom_4`). A supplemental all-399 STEP is tracked separately.
- **Open `print_stl/*_kobra.stl` / `print_step/*_kobra.step`** ONLY for Kobra X geometric/fit prototype shells (start with `contour_kobra_fit_coupon`; never print gears, bearings, bushes, or fasteners).
- **Nominal gear margin (`0.010 mm`) vs physical limits:** Re-imported STEPs verify `0.00985–0.01003 mm` nominal centred half-backlash across all 8 miter meshes (zero clash). This is a **nominal CAD geometry check only** — not a manufacturing tolerance or fatigue qualification (`0.006 mm` single-pitch quote, `±0.005 mm` selective shims, `MR106` axial thrust/`MC3` end-play, `1.2/2.2 mm` custom bushes, `0.35 N·m` gear bench cap, and `ss045` tendon T1/T2 tests remain open).

## Honest Caveats & Print Feather Audit
- Rigid `palm_v04` `< 0.8 mm` print feathers are measured by VTK raycast in `results/v42_audit.json` (`palm_frame` median `1.50 mm`, `~1.1%` area `< 0.8 mm` at local wrist/thumb corner fillets; `palm_lid` median `1.50 mm`, `~0.2%` area `< 0.8 mm` at wrist-boss cutouts — non-structural local fillet corners; blend externally during fairing/print prep without shifting internal datums).
- **No hardware built, loaded, or measured.** Component qualification blockers remain open for `ss045` bare `0.45 mm` SS `7×19` under uncapped `0.90 N·m` stall (`119.7 N` = `82.6%` MBL; `w035` `0.35 mm` stranded tungsten is special-order test only), custom `m0.5 z20` hardened miter gears, `MR106` axial thrust/`C_0r`/`MC3` end-play, non-stock `1.2 / 2.2 mm` cheek bushes, and selective `±0.005 mm` shims.
