# J1506 actuator model

Each of the 20 axes takes one Mosrac J1506. The nominal drive mass is **520 g** before screws, adapters, cables or structure. This is an external layout model. Do not machine mating parts until the actual revision, mounting faces and harness are confirmed.

## Evidence and revision

Use the [J01506-00000 outline, V1.0, 2026-11-28](https://www.mosrac.com/uploads/pdf/mosrac-j1506-motor-catalog.pdf) for dimensions. The [J15 product page](https://www.mosrac.com/products/dexterous-hand-modules/j15-series-cycloidal-module.html) mixes Ø15 and 15 × 6 download labels with a 16 × 19 table entry and 19.1 overall height. The drawing resolves the packaging size.

The [J1506 archive](https://www.mosrac.com/uploads/pdf/mosrac-j1506-motor-catalog.zip) has eight solids and an internal STEP file name beginning **DQ1508**. Its output flange, corner taps and envelope agree with the drawing. The rear lacks the drawing's two terminal rows. This agreement supports using the outline for layout, but does not establish the shipped configuration. See the [independent actuator review](../evidence/actuator.md) for source hashes and outstanding questions. The builder regenerates the geometry from dimensions without importing vendor assets.

## Interfaces

All lengths are in mm in the neutral drive frame. +X points out of the output. Looking at the front, +Y is right and +Z is up. The reference length of 19.10 includes the projection. No central passage or projecting shaft is available.

| Surface | Model | Check before release |
| --- | --- | --- |
| Fixed barrel | Ø16 +0/−0.01, X −9.55 to 9.45. Turned seams 14.8 and 5 behind the front shoulder. | Confirm overall tolerance and register. |
| Fixed ears | X 0.75 to 2.25. Four tapped M1.6 through on Ø19.20 ±0.01 pitch circle, Y and Z each ±6.7882. | Rear seat at X 0.75 with Ø16.4 bore and Ø1.9 screw clearances is a HAND20 choice. Check threads and driver access. |
| Output | Ø13.40 +0/−0.005, face X 9.55. Projection 0.10 +0.005/−0.040. | Allow for as little as 0.060 above the fixed rim. Measure runout, seating land and load capacity. |
| Output taps | Five M1.6 × 0.35 on Ø10.20 ±0.01 pitch circle. Angles 30°, 150°, 210°, 270°, 330° from +Y toward +Z. The +Z station is blank. | Confirm output zero and usable thread depth. **2.2 maximum** leaves only 0.30 nominal margin for a 1.90 penetration. |
| Rear | X −9.55. Two rows of four flush Ø1 contact proxies, Y ±1 and ±3, Z ±5.3. | Positions and termination are estimates from the rear view. Electronics has 3.15 axial allowance to X −12.70. Check solder or plug height, insulation, strain relief and moving loop. |

The ear caps use R1.3726 and tangent R1.5 blends. Their 16 square envelope sweeps Ø21.49 if clocking changes. A Ø3.2 screw head at radius 9.6 is tangent to the barrel. Ø2.8 leaves 0.20 nominal radial clearance. Both sets of threads are actual cylindrical cuts at the nominal major diameter for interference checks with screw envelopes. The archive shows Ø1.25 ear pilots. The output model stops at X 7.35 per the drawing's maximum depth. These cuts do not specify drill sizes or thread engagement.

The recessed centre, flush insert seam, edge breaks, buried flange thickness and internal running gaps are illustrative. No material was removed to clear adjacent structure. The fixed cover and rotor are separate solids. The rotor's motion follows the output flange, without modelling the high-speed motor or reducer inside.

The rear view reverses the horizontal axis. From left to right (+Y to −Y), the upper row labels are green 485−, yellow 485+, black supply−, red supply+. The lower row reverses that order. Verify polarity and whether the terminals share a bus with the supplier before connection.

## Assembly and mass accounting

Only the stator carries the purchase SKU. For each joint the remaining records point to it via `meta.included_in`. Retain the reference shapes when checking physical fit. Each `meta.mass_g` is a share of the catalogue mass.

| Name suffix | Link | Mass (g) | Role |
| --- | --- | ---: | --- |
| `_stator` | Parent | 23.59 | Housing, ears and lumped internals |
| `_rotor` | Child | 2.40 | Moving output |
| `_contacts` | Parent | 0.01 | Eight plated contact proxies |

Only the **26 g total** is published. The split estimates a steel flange and plated copper pads, with the residual assigned to the body. Use either the sum of the three records or one lumped module mass. The solid volumes include occupied internal space and cannot establish density, inertia or balance.

From the hand directory, run `python -m unittest discover -s tests -p test_drives.py` to check membership, motion, drilled interfaces, rear rows and one STEP round trip. Run `python build.py --module drives --pose pinch --out output/drives` to exercise the posed export and purchase count.
