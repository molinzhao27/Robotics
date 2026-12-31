# Build the R120 L8 passive hand

Build one right hand for checking shape and reach at the bench. Read
[the assembly steps](ASSEMBLY.md) before printing. The thumb has a physical
−120° roll and +8° lift. The base and intermediate thumb links sandwich a
new inclined cross, T2. The four Option C fingers keep their full length.
The thumb uses the full sculpted tip. No wiring, motors or wire bank are
needed for this build.

**Move the thumb first** on the passive hand, then curl the fingers.
**Stop at first touch. Never use this sequence for motor control.**

## Build and inspect

Use the HAND20 Python environment from the `hand20` directory, with the
frozen R120 L8 profile installed. Use a new, empty output directory.

```sh
python -m slim.mockup.frames --check
python -m tools.passive_kit --out ../kit
python -m qualification.passive_guide.source --kit ../kit
python -m qualification.passive_guide.card --kit ../kit --out ../cards
```

The release uses the washer set. It has 23 hand prints, plus one separate
gauge. Each STL is in millimetres, on the bed and centred about XY zero.
Individual STEP files are in link coordinates. To put each STL back into its
link, apply the inverse of its `print_from_local` in `manifest.json`.
The two neutral STEP assemblies reopen with 23 and 82 named solids. The
second adds 17 M3 × 18, 5 M3 × 14, 22 M3 locknuts and 15 separate small
washers. Screw threads are smooth envelopes. `--no-step` and
`--no-hardware-step` are partial checks and cannot produce the assembly card.

The builder reads the profile in memory. It never rewrites the s0.2 archive.
The shape check excludes named poses. The manifest and guide also check the
exact profile and canonical skeleton, so a pose update requires review.
The solid check measures the two Ø3.4 mm ears on each end of T2, both on
the native body and after STEP import. The distal fork uses
`Rx(−8°) Ty(24.378 mm) Ry(−120°)` in the CMC frame. A horizontal fork with
the same engraved name or the same roll fails.

## Kobra X inputs

`reslice.json` describes two new PETG projects, including the eight STL
hashes, XY offsets, brims, scale and layer heights. T1 and T3 accompany T2.
The four finger tips accompany the new thumb tip. Only T2 and the thumb tip
change functional shape. Keep every STL in its supplied orientation.
The [print table](../../slim/mockup/README.md) lists the complete inventory.
A separate slicer operator must inspect bridges, ledges, clearances and
actual project settings. These tools never slice or write machine code.

To check all seven required source projects, supply their directory during
a fresh build. Names, transforms, object counts and material differences
are checked. The two new layouts must also match the specified coordinates.

```sh
python -m tools.passive_kit --out ../checked-kit --compare-3mf-dir ../projects
```

## Reproduce the physical checks

Use `previous` for the prior passive project directory including the retired
thumb and tip projects and the original `stl/thumb_4_tip.stl`. Use `witness`
for the selected 416-component neutral STEP and its matching
`proof/r120l8` readback and pad witnesses. `projects` supplies the two
replacement projects. Without `--replacements` the report explicitly
identifies the eight new STL inputs in place of those projects. The optional
`--round-ok` register is a viewer-only contact diagnostic.

```sh
python -m tools.passive_kit.verify --kit ../kit --old ../previous \
  --reference ../witness --replacements ../projects \
  --round-ok ../round_ok.json --out ../proof
python -m tools.passive_kit.bench --kit ../kit --out ../proof/bench.json
python -m qualification.passive_tips.verify --out ../tips.json
HAND20_PASSIVE_KIT=../kit python -m pytest -q slim/mockup/test_mockup.py \
  tools/passive_kit/test_passive_kit.py qualification/passive_tips/test_passive_tips.py \
  qualification/passive_guide/test_passive_guide.py
```

With `HAND20_PASSIVE_KIT` set, the rebuild test compares the 24 STL files,
layout and instructions byte for byte. It compares all 26 STEP files while
ignoring the export time and resolving the order of OCCT colour records.
All geometry references and actual colour assignments must still agree.

The bench check slides the tip, T3 and T1 into their respective forks
in assembly order. It measures the actual T2 to T3 gap in the reopened
STEP. At 0° and 75° the 1° stop relief leaves 0.12653 mm at the stop.
At 1°, 37.5° and 74° the measured tongue side gap is 0.200 mm.

The reports separate registration, project transfer and mechanical fit.
They use all fasteners, check actual printed geometry, sample insertion,
thumb sweeps, manual approaches and palm clearance, and flag layer islands.
An overlap greater than 0.001 mm³ counts as interference. These checks
describe nominal rigid CAD at sampled positions. They establish neither
continuous motion nor a physical print, glove fit or powered-hand clearance.
