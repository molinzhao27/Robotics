# HAND20 on the Kobra X

Open these **as projects** in Anycubic Slicer Next. Check the fitted 0.4 mm nozzle, textured PEI plate, selected spool and full layer preview before use. These are offline slicing trials. Nothing has been printed or connected to a printer.

| Order | Material | Estimated time | Estimated mass |
|---|---|---:|---:|
| [1 · Hole and slot ladder](kit/01_ladder_PETG_sample.3mf) | PETG | 31m 25s | 7.58 g |
| [2 · Dummy, seat and arm](kit/02_fixture_PETG_sample.3mf) | PETG | 51m 04s | 15.68 g |
| [3 · Optional bend strip](kit/03_strip_TPU_95A_sample.3mf) | TPU 95A | 3m 35s | 0.75 g |

Use [the kit instructions and measurement log](../qualification/README.md). Cool and peel the outer brim, leave bores untouched for measurement and stop if thin webs split, holes close or pegs bind. Fit the loose dummy first. Witness holes are visual references only. For hand parts, clear supports and strings from cable and insert pockets before dry assembly. Check inserts on scrap, fit hardware without forcing it and verify unpowered range with leads clear before adding covers.

Use one material per plate. [Anycubic lists 95A for single-material printing](https://store.anycubic.com/products/kobra-x). [Dry TPU before use and check for feed friction](https://store.anycubic.com/products/tpu-filament). Compare the strip's three 15 mm sections (0.8, 1.2 and 1.6 mm nominal thickness) for stringing, adhesion, tearing and recovery. Actual thickness depends on layer rounding. This does not qualify a wearable material.

## Rebuild

From hands/hand20 with Python 3.12, NumPy, Trimesh, NetworkX, Shapely 2 and manifold3d. The strip needs CadQuery 2.8. Install Anycubic Slicer Next in Applications for slicing. Use a fresh output folder per run.

```sh
python printing/plan.py --kit --flex --slice --out printing/runs/kit
python build.py --variant mechanism --out output
python printing/plan.py --export output --slice --out printing/runs/hand
```

Omit `--slice` for arranged plate STLs and a JSON manifest alone. Use `--kit PATH` for a rebuilt kit. The archive here keeps only the editable 3MFs and [verification evidence](kit/manifest.json), including a comparison run using `--stock-first-width` that intentionally fails the seat check. Each CLI call has a fresh temporary home, a 240 s timeout and macOS sandbox networking denied. Temporary toolpaths are discarded. Only projects that pass the checks and reopen for a second slice are retained.

**Keep plate names empty for CLI slicing.** On macOS, Anycubic Slicer Next 2.0.0.3 can crash when a 3MF has a non-empty `plater_name` in `Metadata/model_settings.config`. Label the file or its objects. HAND20 checks each 3MF before launch. After a crash or timeout, the planner marks the run failed and skips slicing the remaining plates. Manual slicing is still available. [Offline project check](production/README.md#if-the-slicer-crashes)

## What to review

* Stock Kobra X 0.4 machine and matching filament profiles, 0.16 Standard, 0.20 first layer, four classic walls, 40% infill, 3 mm outer brim, by layer. **First-layer line width 0.42 mm.** At stock 0.50 all four 0.45 mm web midpoints missed extrusion on layer one. At 0.42 all four were covered in all 25 layers. The 20 ladder hole centres and five slot midpoints stayed open. These are distances to extrusion segments using reported bead widths. Actual shrinkage, web continuity and load capacity need bench tests.
* Slicer 2.0.0.3 emitted a bed-temperature warning on each plate and logged an exclusion-triangle error despite successful exits. Verify spool limits and actual bed keep-outs. Applied nozzle/bed settings were PETG 230/75 °C and TPU 215 then 210/60 °C. See [printer evidence](../docs/evidence/printer.md). Checks cover model extrusion layers, XY envelopes and spacing, excluding firmware setup and travel.
* Only strict export records marked for printing enter the planner. Separate groups use material, colour and support needs. Accepted presets are PETG, PLA and TPU 95A. For fit trials only, explicitly map an exact material name with e.g. `--trial-material PA12=PETG`. Such plates are marked trial. Verify physical colour separately.
* The planner scores axis and large-face orientations for contact and steep undersides. Override a local face using e.g. `--down palm_frame=-y`. The 260 mm bed reserves 12 mm edges and 14 mm part gaps. Inspect poor contact, isolated starts, bridges, weak layer directions and trapped tree supports. Bed-only support is requested for isolated starts or over 1 mm² of projected steep undersides. Support coverage needs visual review.
* Thin-area flags sample XY sections where erosion and expansion lose material under one or two nominal 0.42 mm lines. Corners can trigger flags and local details can escape sampling. Flag boxes use the oriented part minimum as origin. Use the bed transform and labelled project objects to locate parts.
