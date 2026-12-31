# Contour `fab75` — Support-Friendly Passive PETG Distal Floor Correction (Full `0°–83.5°` Thumb Sweep)

> **Scope & Qualification Notice:** RP-only passive PETG geometric/fit prototype against frozen `precision58` (`b9375fb566b6a17155fe768b14605068514f4afc`, 399-part Contour v4.2 geometry). **NOT** load-qualified; **NO** printing, physical load, or slicer-pass claims prior to isolated Linux slicing; real physical fit remains unverified. Preserves `v57` files intact and replaces **ONLY** `distal_floor` (`contour_rp_v75_distal_floor.{stl,step}`).

## 1. Negative Control (`v57`) vs `v75` Arch-Corrected `distal_floor` (`234`-Pose Coupled 3D FCL Sweep)

Tested across 234 coupled poses (`thumb_opposition` in `0°..83.5°` × `thumb_cmc` in `-15°..65°` × coupled `mcp/ip` in `{(0,0), (45,45), (75,80)}°`; rule-valid = `cmc >= 5°` when `opp >= 20°`):

| Model | Rule-Valid Clashes (234 poses) | Min 3D Swept Gap (Rule-Valid) | Exact B-Rep Overlap (`opp=55°`) | Exact B-Rep Overlap (`opp=70°`) | Exact B-Rep Overlap (`opp=83.5°`) |
|---|---:|---:|---|---|---|
| `raw_v04_monolith` (baseline) | **`0`** | **`+0.4975 mm`** | `0.000 mm³` | `0.000 mm³` | `0.000 mm³` |
| `v57_distal_floor` (**negative control**) | **`96`** | **`0.0000 mm`** | `2.81 mm³` (`cmc_stator`) | `12.94 mm³` (`opp_yoke` + `cmc_stator`) | `23.48 mm³` (`opp_yoke` + `cmc_stator`) |
| **`v75_distal_floor` (arch-corrected)** | **`0`** | **`+0.4352 mm`** | **`0.000 mm³`** | **`0.000 mm³`** | **`0.000 mm³`** |

- *Unconstrained hyperextension note (`cmc = -15°` at `opp >= 40°`, violating the `cmc >= 5°` opposition rule):* Both `raw_v04_monolith` (at `opp >= 60°, cmc = -15°`) and `v75` touch thumb yokes when `cmc` is hyperextended to `-15°`. Within the rule-valid `0°–83.5°` coupled workspace (`cmc >= 5°` for `opp >= 20°`), `v75` achieves **`0` clashes** and **`+0.4352 mm` minimum 3D swept gap**.

## 2. Geometry & Silhouette-Hidden Dual-Pier 45° Arch

- Strictly contained inside `P.outer().translate((0, 0, -6.2))` and `X <= -21.9` (`0.30 mm` clear of `lane_guard` at `X = -21.6`) — **100% hidden inside the expected `-X` palm silhouette**.
- **Proximal bed pier:** `Y = [21.8, 25.2] mm`, `X = [-23.1, -21.9] mm` (`1.20 mm` thick, `>= 0.80 mm` clear of thumb `X <= -23.90`), grounded flat at `Z = -14.2 mm` (`bed_z = 0.0`), with 45° outer flare up to `Z = -7.8 mm`.
- **Distal bed pier:** `Y = [50.5, 53.5] mm`, `X = [-25.4, -21.9] mm` (`3.0 mm × 3.5 mm`), grounded flat at `Z = -14.2 mm` (`bed_z = 0.0`).
- **45° arched bridge (`Y = [25.2, 50.5] mm`):** rises at 45° from both grounded piers to an anchored `14.5 mm` bridge ceiling at `Z = -8.8 mm` (`bed_z = 5.40 mm`, `Y = [30.6, 45.1] mm`) directly above the open build plate (zero trapped support).
- **Exact B-Rep overlaps** (`v75` floor + `v52` wrist/shelves vs each other & 47 palm/hardware/loom solids): **`0 []`** (`0.000 mm³`).
- **Preserved pilot/mate/key features:** `SPLIT_Y = 16.60 mm`, `SPLIT_Z = +0.60 mm`, `+X` open rabbet & floor keys (`0.15 mm` clearance), 2× `Ø1.50 mm` pins / `Ø1.80 mm` sockets, 4× M3 wrist teardrop bores (`R = 2.10 mm`), 4× little yoke M2 bores (`R = 1.10 mm`, `1.10 mm` `+X` skin).
- **Volume delta:** raw v0.4 monolith `21580.7 mm³` → `v75` 3-piece sum `22479.7 mm³` (`+899.0 mm³` vs raw; `-219.7 mm³` vs `v57`).

## 3. Plate Setup Instructions for Isolated Linux Slicing (Kobra X, PETG, `0.4 mm` Nozzle, `0.16 mm` Layers)

| Part | Status | Exact Bed BBox (mm) | `z_min` (mm) | Bed Contact | Overhang >45° | Recommended Slicer Mode | 2D Z-Slice Screen (`0.16 mm`, `0.44 mm`) |
|---|---|---|---:|---:|---:|---|---|
| `contour_rp_v52_distal_shelves.stl` | Retained byte-identical (`884ab5819ead…`) | `57.70 × 40.60 × 12.60` | `0.000000` | `628.4 mm²` | `1.08%` | `none` (support-free, accepted `print-review52`) | `0` slivers (`max = 0.000 mm²`) |
| `contour_rp_v52_wrist.stl` | Retained byte-identical (`82078ffeefa0…`) | `68.22 × 46.51 × 31.26` | `0.000000` | `663.9 mm²` | `14.24%` | `part`-snug (accepted `print-review52`) | Accepted in `print-review52` |
| **`contour_rp_v75_distal_floor.stl`** | **New (`v75`)** | **`60.60 × 40.60 × 29.95`** | **`0.000000`** | **`323.5 mm²`** | **`15.33%`** | **`bed`-snug** (or test `none` for `14.5 mm` arch bridge) | **`0` slivers `>= 0.08 mm²`** (1 single-layer `0.060 mm²` corner at `z_bed=1.64`) |

- All parts are pre-oriented (`rot_xyz_deg = [0, 0, 0]`, palmar-down, `mesh_zmin_mm = 0.000000`). Do not re-orient on the plate.

## 4. Reproducible Command & Test

```bash
HAND20_ROOT=/path/to/precision58/hand20 \
PY=/path/to/venv/bin/python \
ONE_THREAD=/path/to/one_thread.py \
bash hand20/contour/layout/manufacture/reproduce_fab75.sh

PY=/path/to/venv/bin/python
"$PY" hand20/contour/layout/manufacture/test_fab75.py
```
