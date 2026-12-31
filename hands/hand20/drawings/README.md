# HAND20 drawings

A3 landscape sheets projected from the released solids. Third angle, millimetres, wrist origin. All are preliminary. No motor, fastener or fit has been measured yet.

There are two separate sets. Never read a size from one for the other hand.

- **Baseline**, numbers H20- (Rev P1, preliminary): [full set](sheets/H20-drawings.pdf)
- **Slim**, numbers H20S- (Rev P5, Option C prototype / build hold, 412-part mechanism): [full set](sheets/slim/H20S-drawings.pdf)

## Baseline sheets

| Sheet | Shows | Scale |
| --- | --- | --- |
| [H20-GA01](sheets/H20-GA01.pdf) | Dorsal and thumb-side arrangement, envelope, 20 joint datums, fingertip reach | 1:1 |
| [H20-WR01](sheets/H20-WR01.pdf) | Arm face, cable path A-A, cable gate B-B, interposer bay | 2:1 |
| [H20-FG01](sheets/H20-FG01.pdf) | Middle finger exploded, parts keyed to the BOM, PIP seat and MCP output plate | 1.5:1, 2:1 |
| [H20-TB01](sheets/H20-TB01.pdf) | Thumb base exploded, section through its drive, base seat, opposition offsets | 1.5:1, 2:1, 5:1 |
| [H20-GA02](sheets/H20-GA02.pdf) | The same arrangement in the `personal` pose | 1:1 |

## Slim sheets

| Sheet | Shows | Scale |
| --- | --- | --- |
| [H20S-GA01](sheets/slim/H20S-GA01.pdf) | Dorsal and thumb-side arrangement, 412-part mechanism, 20 joint datums, fingertip reach | 1:1 |
| [H20S-WR01](sheets/slim/H20S-WR01.pdf) | Arm face, cable path A-A, cable gate B-B, interposer bay, guard/feed/strain-relief cautions | 2:1 |
| [H20S-FG01](sheets/slim/H20S-FG01.pdf) | Middle finger exploded, metal and printed parts keyed to the BOM, fit order and cautions | 1.5:1, 1:1 |
| [H20S-FG02](sheets/slim/H20S-FG02.pdf) | Section through one joint stack (R0.30 land / rolled R0.50 arm fillet & R1.35 runout), H900 spread yoke, base seat, screw table | 5:1, 2:1 |
| [H20S-FG03](sheets/slim/H20S-FG03.pdf) | H900 MCP link (R0.50/R1.35), Ø3.04 cheek, wire trough, beveled 2.60 mm distal support + 0.20 slide-fit tip section, eight-bone table | 2:1, 4:1 |
| [H20S-TB01](sheets/slim/H20S-TB01.pdf) | Thumb exploded (H900 CMC yoke, sculpted pad, CBSST2-5 tip screws), parts keyed to the BOM, fit order | 1.75:1 |
| [H20S-TB02](sheets/slim/H20S-TB02.pdf) | Three thumb yokes, revised tip/pad section, axis offsets, wire and machining cautions | 2:1, 4:1 |
| [H20S-GA02](sheets/slim/H20S-GA02.pdf) | The same 412-part arrangement in the `personal` pose (pose-aware wiring) | 1:1 |

Slim Rev P5 (Option C prototype — prior P4 set is historical) is projected directly from the integrated 412-part Option C bare mechanism (longer sculpted fingertips `+3.50/+3.50/+3.75/+4.00 mm` on `L3` with matching proximal MCP/spread Y shift, beveled `2.60 mm` distal tongues including little finger with adaptive `0.20 mm` slide-fit pockets, `Ø3.04` cheek driver throats, dorsal `Ø3.00` fingertip screw throats, sculpted thumb core/pad, rolled `R0.50` arm fillets with `R1.35` palmar runout, `17-4PH H900` spread/MCP/thumb-CMC vs `7075-T6` PIP/DIP/seats, updated `palm_frame` thumb brace & wrist slot with `guard_4` at `(30, 27.5)`, Size 3 `wrist_loom_band` seated flush at `Y = 1.00 mm` with `0.10 mm` flank-feeler tightness check, and pose-aware `slim.electronics`). Fastener length gates separate `SNZCXS-M1.6-4` cheek screws (`3.80–4.10 mm`, segregate `> 4.05`) from fingertip screws (`3.80–4.05 mm`) and ear screws (`3.80–4.05 mm`, `≤ 0.05` proud); `palm_guard` uses `4× ISO 14581 M2×6` (`S8`) on bare/working/Seam/Pearl and `4× ISO 14581 M2×8` (`S8p`) **only** when Plate `plate_shield` is fitted (never mix: `M2×8` without shield bottoms `1.0 mm` past the blind pocket floor). Harness & `J9` access: bolt `wrist_interposer` down before mating `J6–J10` center-out (`J8→J7→J9→J6→J10`, `45°` slant; do not lift board `+5 mm`), keep arm-side plugs proximal to `Y = -25 mm`, hold `±0.20 mm` `J1–J5` cut and `±0.10 mm` knuckle spread cut tolerances, remove `palm_guard` before servicing `J6–J10` or `middle`/`ring`, and clear neighbor feeds (`loom_little_spread` at `J9`/ring, `loom_thumb_opposition` at index) before lifting digits. Proposed manufacturing trial tap callouts (**PROPOSED, CONFIRM WITH ACTUAL TOOL**; CAD models nominal `3.20 mm` blind bore cylinders): blind cheek `2× M1.6×0.35-6H` (`2.60 min` full thread, drill `Ø1.25–1.30`, full-Ø depth `3.50–4.10`, point extra, clearing full thread + tap chamfer + any external centre by `0.35` / 1P; or single-form thread mill `3.20–3.40` full-Ø depth); `little_pip` tap axis to distal face `0.958 ±0.05` (proposed), tap before finishing distal face, report any opening; `little_dip` thru-tap before bevels (`Ø2.00 max` dorsal csk, `0.10 max` palmar deburr, no csk); thumb blade `2× M2×0.4-6H` thru (`Ø1.60–1.65` drill, `0.20 max` dorsal chamfer, `0.10 max` palmar deburr, no csk); 7075 finish sequence `DRILL, TAP, DEBURR, INSPECT, MASK THREADS, ANODISE, UNMASK, GAUGE 6H`; 7075 blind holes use `1.5P` spiral-flute cutting tap (`Yamawa SP` or equal, no form taps — `OSG OTT` dropped as straight-flute/non-stainless); `17-4PH H900` blind holes use a cutting tap rated for actual hardness, shop to propose (no form taps). Do not mix working-hand cast finger cups (416-part working hand) or white skins (`Plate`, `Seam`, `Pearl`) with the 412-part bare hard tips; if later soft-skin or canonical pose updates land, refresh once with `python -m drawings --profile slim --final && python -m drawings.check drawings/sheets/slim`. Companion guides: [assembly sequence](../verification/assembly/SEQUENCE.md), [fastener sorting](../hardware/sorting/README.md), [distal tip corners](../slim/docs/tip_corners.md), [static FEA sizing](../engineering/fea/README.md), and [spread-zero setup](../verification/tolerances/setup/README.md). **Prototype / Build hold** applies across the set (no purchase, print, or shop issue; no vendor approval or certification): no motor, fastener lot, cut/gauged tap, printed fit, torque/preload, thread stripping, bearing load, or continuous-flex life test has been completed.

Each sheet also has an SVG and a JSON record beside its PDF. The arm face outline, cable mouth and four M3 insert axes are at full size in DXF for the [baseline](sheets/H20-WR01-arm-face.dxf) and for [Slim](sheets/slim/H20S-WR01-arm-face.dxf). In the DXF, +X points to the little finger and +Y to the back of the hand, seen from the hand side. Mirror X to view it from the arm.

Print at 100 % on A3. Check the 100 mm bar on GA01 or GA02 before you measure from paper.

## Marks

- A dagger marks a value or note gated on an unmeasured J1506 sample, wire, or flex-life test.
- Brackets mark a reference dimension.
- Other values are nominal CAD sizes. They carry no tolerance.
- Part names under each BOM item match `bom.csv` from the exporter. `*` covers numbered instances and `+2` means the same part on two more joints.
- Teal looms, rear taps, and connector blocks are reference-only envelopes — distinct from weighable or ordered items and not cut lengths.
- No wire clip is modelled on any thumb link, and no tightening torque, preload, or bearing load spec is released (NBK `0.10 N·m` is a shallow-recess ceiling only).

The baseline rotor adapter has its own drawing, H20-TR01-A. Sample tests are in the qualification guide.

## Rebuild

Run from `hands/hand20` with the CAD requirements plus `reportlab`, `shapely`, `ezdxf` and `pymupdf`.

```sh
python -m drawings --final                     # baseline set, stops if any module is missing
python -m drawings --profile slim --final      # Slim set in sheets/slim/, same rule
python -m drawings --profile slim --sheet ga wr gp   # only the sheets that wait for electronics
python -m drawings.check                       # reopen the files and test them
python -m drawings.check drawings/sheets/slim
```

`--source DIR` reads `handcad/` and `config/` from another checkout, `--out DIR` writes elsewhere. Without `--final`, the arrangement is drawn from the modules that exist, named `-partial`, with the gap in its title. Detail sheets are skipped if they need a missing module. A first build takes a few minutes on one thread. Projections are then cached in `.cache/` by CAD source hash.

The build fails if text overlaps or leaves the frame, or if a finger part has no place in the exploded view. Look at the pages after any CAD change, because leaders and balloons can still land badly.

Slim frames, poses and parts come only from `slim.profile` and `slim.assembly` (including pose-aware `slim.electronics` on `H20S-GA02`). The check fails if a Slim sheet points to a baseline sheet number, or if any file contains a local path.
