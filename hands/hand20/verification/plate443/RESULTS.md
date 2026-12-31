# R120 L8 Plate motion clearance

The production neutral Plate export contains 443 parts, including all 25 solved looms and 15 flexible crossings. Its manifest reports 658 STEP solids. The native audit cleared all 20 full-travel hinges and all 44 published movements. The native reader returned all 88 ordered paths with the correct waypoint sequence.

Use `slim.architecture.motion_guard.staged_move` with the installed Plate inventory, allowlist and approved waypoint table. Follow every waypoint in order or exactly reversed. The six open, personal and rest fist paths use the fold waypoint for each fan setting. Entries to a designated fingertip use its pregrasp and near poses. The thumb holds its final angles for the last approach and the first part of departure. Permission for close pad spacing applies only to the stated finger and the corresponding terminal segment.

## What was measured

The Plate guard grouped the neutral meshes into 112 bodies. It checked 820 single-joint pairs across full travel and 5,010 multi-joint pairs on the listed paths, with the native 50 exemptions for motor internals and terminal wiring. The 160 segment occurrences reduce to 58 measured directions on 38 distinct segments. Every inherited result was checked against the current full method digest, inventory, registered geometry and wire bank.

The guard used the unchanged G1 moving-wire arcs, 2.2 mm Plate curl rule and all pinned mesh allowances. Required running gaps before adding mesh allowances were 0.40 mm for rigid multi-joint pairs, 0.20 mm for rigid hinge pairs, 0.10 mm for multi-joint wire pairs and 0.02 mm for hinge wire pairs. The single designated pad pair must remain separated after mesh allowance. Fourteen rigid parts required more than the 0.025 mm default, up to 0.0696 mm.

| Smallest recorded native sample | Gap in mm |
| --- | ---: |
| Hinge, rigid | 0.4000 |
| Hinge, wire | 0.3314 |
| Synchronized paths, rigid | 0.8109 |
| Synchronized paths, wire | 0.6959 |
| Designated pad pair | 0.1700 |

These values describe individual samples on nominal meshes. The continuous minimum can differ. Rigid separation uses the native between-sample rate bounds on the exported meshes. Wire speeds are estimated at half-degree intervals with the native factor of 1.25. The broad pose screen samples at most one degree apart. Mesh-to-CAD allowances are sampled.

## Native run and memory

Ten original hinge files remained byte-identical. A separate 1,025-sample little PIP sweep matched every saved field while releasing old cached meshes 13 times. The process retained at most 40 memoized wire BVHs. The native operator then completed the ten remaining hinges and all paths in 960.93 seconds, with peak resident memory of 2,901,440 KiB (2.77 GiB). It released old cache entries 962 times including the parity test. No geometry method or numerical threshold changed. The original ten inputs and all 64 native checkpoint hashes are recorded in native443.json. The native CLI wrote the Plate allowlist from the original authenticated inventory and the completed audit. The export reader rechecked every STL and both route directions.

## Timing and negative controls

All 176 signed cases passed. That count covers 44 routes, both directions and both 10% delays. The signed audit took 162.96 seconds and used the same Plate method and scene. It restored the 58 measured synchronized directions, reversed the other 18 exactly and changed no pad permissions.

Each segment starts and finishes at its listed waypoints, with no leftover delay at a knot. The delayed clock waits for 1/11 of the segment time, equal to 10% of the active interval. Positive means fingers lag and negative means the thumb lags. Reversing the four knots swaps signs and gives the identical pose curve in reverse. For the 27 segments on which both clocks move, the native FCL solver swept all 1,296 pairs affected by both clocks, including 396 wire pairs. For the 11 segments with only one moving clock, the synchronized closed segment already covers the complete pose curve. All eight terminal approaches retained the added 0.50 mm requirement for each of eight rigid distal pairs.

The 14 negative controls all blocked as expected. The six direct fist shortcuts had a middle-finger to thumb collision at the 75% sample. All eight near-to-pinch legs without the designated pad permission violated the running gap. These shortcuts and missing permissions remain disallowed.

The checks reconciled 11,980 hinge samples, 5,430 distinct synchronized samples, 1,150 timing samples and 28 extra terminal checks. Native interpolation reproduced all 408 ordered waypoint occurrences. Nineteen negative tests rejected bad or mismatched inputs, including a changed real STL copy, altered G1 guard, altered wire bank, wrong variant, stale source, changed knot, missing sign, incorrect reversal and weakened core check. See verification.json for the receipt, signed443.json for each leg and control, and operator.log for measured progress.

## Scope and checksums

This is nominal hand self-clearance. The measurements do not establish physical fit, assembly tolerance, cable dynamics, pad compression, grip force, load capacity, control stability or approval to power the hand. Timing evidence covers the two stated offsets on each listed segment. Other delays, arbitrary timing functions and straight-line shortcuts remain unapproved.

Use REPLAY.md for the verification command. The original export and model are referenced by digest. The package supplies only its native Plate inventory and allowlist plus evidence and audit operators. The checksums establish byte identity against a trusted release digest.
