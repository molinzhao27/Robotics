# HAND20 Slim Neutral Appearance Comparison Assembly (`tools.freecad_layers`)

Supplemental macro-free FreeCAD assembly builder and verifier for side-by-side
engineering appearance review of the four Slim neutral variants:
`mechanism` (bare), `balanced` (Seam), `organic` (Pearl), and `mechanical` (Plate).

## Design & Guarantees
- **ONE shared common core:** All unchanged mechanism parts exist once under
  `Common_Core` → `Core_Mechanism` (visible by default), with datum `App::Part`
  subassemblies for `Palm` and all 20 links and `App::Link` deduplication of
  repeated fasteners/drives under hidden `Shared_Part_Definitions`.
- **Togglable physical cover groups (macro-free):** `Cover_Balanced_Seam`,
  `Cover_Organic_Pearl`, and `Cover_Mechanical_Plate` are native `App::Part`
  containers, all **hidden by default**. Select one cover and press **Space** to
  toggle it on/off.
- **Plate-only 4× M2×8 S8p screw replacement & fail-closed shared core:**
  - **Fail-closed on all other shared solids:** Every mechanism-group solid in
    `balanced` (Seam) and `organic` (Pearl), and every mechanism-group solid
    outside `palm_guard_{1..4}_screw` in `mechanical` (Plate), **must** match
    the bare `mechanism` export identically or the build fails closed.
  - **Plate S8p hardware swap:** When `mechanical` replaces all four bare
    `ISO 14581 M2x6` S8 screws (`palm_guard_{1..4}_screw`) with four Plate
    `ISO 14581 M2x8` S8p screws, the 4 bare S8 screws are isolated into
    `Core_Guard_Screws_S8_M2x6` (`Visibility=True`, correct default for bare,
    Seam, and Pearl), while the 4 Plate S8p screws are placed as four distinct
    objects (`palm_guard_{1..4}_screw__plate_s8p`) inside
    `Plate_Guard_Screws_S8p_M2x8` under hidden `Cover_Mechanical_Plate`.
    Partial swaps (1–3 screws) or wrong SKUs fail closed. Zero coincident
    duplicates are ever shown simultaneously.
- **Strict validation & embedded-only:** Refuses diagnostic, errored, non-neutral,
  incomplete-module, or mismatched `skeleton_sha256` / `drive_interface` /
  `world_from_body` / `joint_limits_degrees` exports. Zero Python macros/scripted
  objects; zero external file references or local machine paths inside `.FCStd`.
- **Honest reference layers:** `Core_Wiring` (neutral deformable looms) and
  `Core_Reference` (keepouts & drive sub-envelopes) are hidden by default.

## Headless Color & Visibility Note
FreeCAD 26.3 AppImage ignores `QT_QPA_PLATFORM` and requires
`FREECAD_QT_QPA_PLATFORM=offscreen` to start `FreeCADGui.showMainWindow()`
without an X server or GPU. With `FREECAD_QT_QPA_PLATFORM=offscreen`, FreeCAD
writes full native `GuiDocument.xml` (preserving both `ShapeColor` and
`Visibility` states on reopen).

## One-Command Final `--release` Rerun Recipe (All 4 Variants)
Once all four complete neutral exports (`mechanism`, `balanced`, `organic`,
`mechanical`) exist under `<SLIM_EXPORTS_DIR>` with matching `skeleton_sha256`:

```bash
FREECAD_QT_QPA_PLATFORM=offscreen QT_QPA_PLATFORM=offscreen \
OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 TBB_NUM_THREADS=1 NUMEXPR_NUM_THREADS=1 \
CUDA_VISIBLE_DEVICES="" DISPLAY="" PYTHONDONTWRITEBYTECODE=1 \
PYTHONPATH=<HAND20_ROOT> \
taskset -c 4 nice -n 15 timeout -k 20 300 \
  <FREECAD_APPRUN> python -m tools.freecad_layers build \
  <OUT_DIR>/hand20-slim-layers.FCStd \
  <SLIM_EXPORTS_DIR>/mechanism \
  <SLIM_EXPORTS_DIR>/balanced \
  <SLIM_EXPORTS_DIR>/organic \
  <SLIM_EXPORTS_DIR>/mechanical \
  --revision <REV> --release --report <OUT_DIR>/build_report.json && \
FREECAD_QT_QPA_PLATFORM=offscreen QT_QPA_PLATFORM=offscreen \
OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 TBB_NUM_THREADS=1 NUMEXPR_NUM_THREADS=1 \
CUDA_VISIBLE_DEVICES="" DISPLAY="" PYTHONDONTWRITEBYTECODE=1 \
PYTHONPATH=<HAND20_ROOT> \
taskset -c 4 nice -n 15 timeout -k 20 300 \
  <FREECAD_APPRUN> python -m tools.freecad_layers check \
  <OUT_DIR>/hand20-slim-layers.FCStd \
  <SLIM_EXPORTS_DIR>/mechanism \
  <SLIM_EXPORTS_DIR>/balanced \
  <SLIM_EXPORTS_DIR>/organic \
  <SLIM_EXPORTS_DIR>/mechanical \
  --release --report <OUT_DIR>/check_report.json
```

For a labeled subset trial (e.g. `mechanism` + `mechanical`), pass `--subset`
instead of `--release` and supply only the available export directories.
