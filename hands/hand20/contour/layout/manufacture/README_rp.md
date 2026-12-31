# Contour `fab58` — Standalone Cold-Verified 3-Piece RP-Only Palm Frame (`precision58`, `v57` Floor Retained as Negative Control)

> **Superseded Floor Note:** The `v57` distal floor (`rp_frame_v57.py`) is retained here as a negative control; see [README_rp_v75.md](README_rp_v75.md) (`rp_frame_v75.py`) for the `v75` add-on correction.

> **Scope & Qualification Notice:** RP-only geometric/fit prototype for Kobra X (`0.4 mm` nozzle, `0.16 mm` layers, PETG). **NOT** load-qualified, makes **NO** claim of powered load capability or slicer success prior to isolated PC slicing, and **real physical fit remains unverified** until printed and assembled.
> **Reference Count Distinction:** The `precision58` Slim baseline (`b9375fb566b6a17155fe768b14605068514f4afc`) is **412** real mechanism parts (preceding cover-only **446**-part refinement passes); the deduplicated Contour assembly is **399** real CAD parts (metal v4.2 owns the 8× `Ø1.990 mm` torque dowels; duplicate gear dowels excluded).

## Cold Standalone Reproducibility (No `--v52-out` Required)

From inside any `hand20` checkout (zero external layout paths or prior `--v52-out` required):
```bash
PY=/path/to/venv/bin/python \
ONE_THREAD=/path/to/one_thread.py \
bash hand20/contour/layout/manufacture/reproduce_fab57.sh
```

### Cold vs Prior Approved Split RP Comparison (`fab58` Cold vs `fab52`/`fab57`)
- **`contour_rp_v52_wrist.stl`:** **100% byte-identical** (`82078ffeefa0aac7431dd3956e16b107d8e67c6eb81d0131a65fab0c347206aa`, `0.000000 mm³` vol diff, `0.000000 mm` bbox diff, `z_min = 0.000000`). STEP differs only in OCCT `FILE_NAME` timestamp / translator index (`0.000000 mm³` geometric delta).
- **`contour_rp_v52_distal_shelves.stl`:** **100% byte-identical** (`884ab5819ead1ef0512041a4ca92117d03134fa794b62a4a9ae578dfe573efab`, `0.000000 mm³` vol diff, `0` 2D slivers, `z_min = 0.000000`). STEP differs only in OCCT `FILE_NAME` timestamp / translator index.
- **`contour_rp_v57_distal_floor.stl`:** **100% byte-identical** (`4d9a38d9edb335286cba2e4c73baa2145b5f2f5d392571d33cd1f544d2d3310e`, `0.000000 mm³` vol diff, `0` witness hits, `0` slivers `>= 0.08 mm²`, `z_min = 0.000000`). STEP differs only in OCCT `FILE_NAME` timestamp / translator index.

## Mate Dimensions, Boundaries & Unpowered Assembly Order (399-Part Contour)

- **Split planes:** `Y = 16.60 mm` (`wrist` ↔ `distal_floor`) and `Z = +0.60 mm` (`distal_floor` ↔ `distal_shelves`).
- **Mating keys (`wrist` → `distal_floor`):** `+X` open-side rabbet (`X=[33.05, 34.05], Z=[-8.0, -3.5]`) and floor key (`X=[10.5, 17.5], Z=[-13.95, -13.05]`), `0.90 mm` Y-protrusion, `0.15 mm` nominal clearance.
- **Locating pins (`distal_floor` → `distal_shelves`):** 2× integral `Ø1.50 mm` pins into `Ø1.80 mm` sockets (`0.15 mm` radial clearance, `1.40 mm` engagement) at `XY = (-14.0, 37.5)` and `(14.0, 35.5)`.
- **Pilot hardware bores:** 4× M3 wrist teardrop bores (`R = 2.10 mm`, `0.60 mm` radial clearance) and 4× little yoke M2 bores (`R = 1.10 mm`, `1.10 mm` outer `+X` skin).
- **Exact B-Rep clearance vs 47 palm/hardware/loom solids (399-part Contour):** **`0 []`** (`0.000 mm³`) across all 3 RP pieces, motors, drums, 5 looms, PCB, `board_tray`, `palm_lid`, `lane_guard`, harnesses, and retained `spread_linkage`.
- **Unpowered RP assembly order:** (1) Mate `wrist` + `distal_floor` along `+Y` on the two keys; (2) seat `board_tray`, `lane_guard`, palm DIP/spread motors, and 4× yokes; (3) drop `distal_shelves` onto the 2× `Ø1.5 mm` pins along `-Z`; (4) install `palm_lid` and wrist M3 / yoke M2 fasteners.

## Honest Limitation Discovered Against `precision58` Contour Thumb

- **Thumb frame registration (`precision58` `slim/{thumb,drives,profile}.py` vs Contour `frames.py`, 200 random poses):** **`0.00e+00 mm`** (unchanged Contour thumb).
- **Neutral & `graceful` (`thumb_opposition <= 40°, cmc = 20°`):** **`0.000 mm³` overlap** across all 3 RP pieces.
- **Deep opposition (`thumb_opposition >= 55°`):** The RP-only `-X` bed-grounding skirt (`neg_x_skirt`, `Y=[21.8, 53.5], Z=[-14.2, -7.5]`) on `contour_rp_v57_distal_floor` overlaps `thumb_opposition_yoke` and `drive_thumb_cmc_stator` at deep opposition (`2.81 mm³` at `55°`, `12.94 mm³` at `70°`, `23.48 mm³` at `83.5°`), whereas the powered `raw_frame` monolith remains **`0.000 mm³` clear** across the full `83.5°` travel. This is documented without altering the approved `fab57` STL geometry; if full `70°–83.5°` thumb opposition testing is required on the RP fit frame, a `v58` arch relief under `neg_x_skirt` (`Y=[28.0, 46.5], Z=[-14.2, -10.5]`) is needed and would require fresh isolated slicing.

## Scoped Portable Patches Staged Here (`contour-fab58`)

- `__init__.py` — exports `build_399_bom` (removes stale `build_407_bom` default export).
- `reproduce_fab57.sh` — fixes default `OUT_DIR` to `$HERE/../../../../out` and defaults to standalone cold execution.
- `rp_frame_v57.py` — standalone cold build using enclosing `hand20` tree (`CONTOUR_LAYOUT_DIR` optional) + live `hand20/slim` thumb registration & opposition clearance audit.
- `slice_screen.py` & `README_rp.md` — portable, zero host paths, zero stale references.
