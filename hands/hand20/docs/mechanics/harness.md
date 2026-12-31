# HAND20 wrist and digit harness

**Fit study only.** The passive [KiCad interposer](../../electronics/interposer.kicad_pcb) has no routed copper. Qualify the electrical design, connectors, motor termination and flex life before building or energising this assembly. The [electrical study](../../electronics/README.md) owns the provisional current limits, independent feeds and protection requirements.

## Stack and service

All dimensions are millimetres. The dorsal board is 46 × 30 × 1.2 at X ±23, Y 9…39, Z 10…11.2. The four Ø2.4 NPTH at X ±20, Y 19 and 29 match the palm's M2 bosses. A Ø5 screw reservation clears the nearest connector courtyard by 1.01 in plan. Adjacent courtyards are 0.60 apart. Ten reference solids extend the KiCad courtyards (7.4 × 6) by 3 above the board. The lid underside is at 16, leaving 1.8 over the connector boxes. The boxes represent the mated envelope. Lock movement, plug extraction and tooling require the lid off and a vendor drawing.

| Lane | Digit | Wrist → digit | Tap order |
|---|---|---|---|
| B1 | Thumb | J1 → J6 | T17…T20 |
| B2 | Index | J2 → J7 | T01…T04 |
| B3 | Middle | J3 → J8 | T05…T08 |
| B4 | Ring | J4 → J9 | T09…T12 |
| B5 | Little | J5 → J10 | T13…T16 |

Use one PCB and one wrist restraint across the mechanical and [electrical BOMs](../../electronics/bom.csv). Palm supplies all four board screws and threaded supports. The ten boxes, twenty rear taps and twenty-five cable spans are reference geometry. Count headers, mating plugs, contacts, tap assemblies and conductors from the electrical BOM once. Match each span to its four rows in [harness.csv](../../electronics/harness.csv).

1. Isolate power, verify discharge, remove the outer cover and lift the dorsal guard. Label each side of each plug. Use the supplier's swing-unlock procedure with the connector supported. Pulling the wires loads the crimps.
2. S0 enters through the unpowered wrist at Y −25. Keep the five bundles side by side through the rising duct, with compact 2.6 × 2.2 sections at 2.9 pitch. The installed 2 × 0.8 elastic band bears on all five at Z 12.3. Thread the strip through the transverse saddle slot and close it with a flush bonded joint on the accessible side. The solid shows its closed form. Joint strength, edge protection, installed tension and pull-out load need trials. Replace the band after cutting it for tether removal. The nominal gap at the saddle entrance is only about 0.08. Verify compression there.
3. Fan the tails into J1…J5, preserving lane order. J6…J10 all exit toward +Y. J6 rolls on edge, turns left between guard supports and descends to the dorsal thumb motor. Preserve its return bend when fitting the lid. The revised path leaves about 0.46 to the frame, 0.43 to the PCB and 0.56 to the guard at the closest points. The four other S1 runs turn down near X = spread centre −11.5, then under the stationary seats to the rear pads.
4. Install and torque the metal mounts before dressing the tails. Use a low-profile insulated through-splice with a short parallel drop per motor. Reserve a compliant adhesive relief on the stationary shoe and a second restraint on the moving bridge beyond the free bend. Verify both on coupons. Keep the ear screw lanes clear and leave all output screws accessible. For replacement, unplug the digit at the board, release the restraints and lift the splice from the motor rear before dismantling the link. Actual tail attachment and removal depend on the sample.

## Motion model

Each motor's stationary parent carries its tap and incoming loom. Each outgoing span starts on the joint axis at the back of the shoe and follows the **next** stator. This split keeps the two reference ends touching as the link rotates. Real conductors need a twisting or rolling transition there. The model provides no rotary electrical joint and no rigid conductor through a shaft. S2 turns around the base. S3 accommodates the thumb's fixed roll or the long proximal bridge. S4 finishes at the last stator. The last output link needs no extra wire.

The 8 × 12.2 rear shoe covers both estimated pad rows at drive Z ±5.3. Its outer face is X −10.75. The 1.2 shoe and nominal 4 × 0.8 flat run project 2.00 from X −9.55. Relaxed bends project up to 2.492 behind the drive, within the 2.50 design target. Retain the 3.15 reservation through X −12.70 for tolerance and movement. Incoming tails pass within roughly 0.18…0.20 of their own fixed cans at entry. Confirm insulated contact protection and strain relief. A plug or round through-bundle at a motor would require a fresh stack check. The drawing leaves the pad positions, pinout, lead stiffness and termination unknown.

The teal shapes are cubic routing envelopes with varying cross sections. The wrist flattens and widens obliquely. Twisted data pairs need a qualified transition to thin flex or parallel dynamic leads. The export records sampled centreline length, excess over the straight chord and minimum radius for every span, using 64 intervals per spline segment. Those are packaging metrics. Chord excess includes unavoidable detours, so only part of it can relieve strain. S3 and S4 on long fingers have about 1.2…1.5 of excess. The tightest wrist radius is about 2.14 and the thumb J6 turn about 1.41. These are particularly demanding. Do not use them as cable specifications or cut lengths. If coupons fail, move the connector row or increase the board-to-saddle distance before adding bulk at the hinges.

## Bare mechanism screen

A 435-part mechanism snapshot was checked for harness intersections at six endpoints. Tessellated solids were transformed by link, culled by bounding boxes and checked with mesh common volumes. No harness overlap above 0.0001 mm³ was detected. Nominal mating contact includes the band, board, taps and cable ends. The sample gaps below identify local pinch sites. They are approximate distances for those pairs only.

| Pose | Pair to watch | Gap | Trial |
|---|---|---:|---|
| personal | Index DIP rotor screw 5 to middle DIP loom | 1.49 | Verify neighbour closure before using this converging fan |
| neutral | Ring MCP screw 4 to little PIP loom | 1.81 | Check the exposed side with both finger covers fitted |
| spread | Thumb MCP and IP incoming looms | 3.18 | Watch the base turns for side pull during splay |
| rest | Index DIP screw 5 to middle DIP loom | 1.89 | Look for rubbing as the phalanges curl |
| pinch | Index PIP and DIP incoming looms | 2.35 | Inspect the return loop as the index approaches the thumb |
| fist | Middle PIP and DIP incoming looms | 1.90 | Check loop crowding and the thumb crossover |

In **personal**, exact CAD distances from the ring PIP output hardware to the little DIP shoe and loom were 2.76 and 3.04. The index DIP output hardware cleared the middle DIP shoe by 2.73. The separate conservative drive-box screen retains only about 0.65 between the closest drive envelopes and flags ring–little convergence. Preserve that warning.

These endpoint checks omit covers, real connector travel, cable deformation, continuous motion and tolerances. Repeat slowly on an unpowered mock-up with each cover, observing loop migration, trapped insulation, strain at the shoe and return torque. Check continuity and insulation before and after flex cycling. Revisit the CAD if a boot, crimp, clip or measured bend radius consumes the available gap.

Run `python -m pytest -q tests/test_harness.py` and `PYTHONPATH=. python electronics/check.py --cad` from the HAND20 directory for the board, loom and kinematics checks. Re-run the assembly collision screen after geometry changes.
