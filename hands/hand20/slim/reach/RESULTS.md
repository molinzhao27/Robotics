# R120 L8 fingertip reach

**44 of 44 staged paths passed** the Plate reach checks. 10 of the same 44 endpoint pairs failed a straight-line screen. 20 of 20 joint sweeps met the independent hinge criterion.

The soft surfaces stop short of contact. The gaps are for an unloaded hand. No pressure, friction, grip, physical safety or motor approval follows from these results.

## Closest points

Angles are signed lateral and pitch angles in the distal link frame. Both digits must stay within ±45° laterally and −30° to 80° in pitch. The final stroke moves the active finger with the thumb fixed. The little finger must also land on its outer flank.

| Finger | Plate CAD gap (mm) | Working STL gap (mm) | Finger angles (°) | Thumb angles (°) | Approach (°) | Cup inset (mm) | Nail or shell gap (mm) | Core gap (mm) |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| index | 0.16809 | 0.17000 | -26.44 / +55.18 | +27.69 / +70.36 | 0.00 | 16.40 | 2.544 | 5.498 |
| middle | 0.15973 | 0.17000 | -35.31 / +40.16 | +17.96 / +63.76 | 0.00 | 14.91 | 3.272 | 5.467 |
| ring | 0.16508 | 0.17000 | -37.46 / +45.23 | +30.93 / +70.01 | 0.00 | 14.10 | 3.693 | 6.176 |
| little | 0.16154 | 0.17000 | -42.29 / +38.46 | +37.29 / +72.83 | 0.00 | 10.90 | 2.604 | 6.107 |

In 4 of 4 pinches the closest point on the thumb pad is an edge. At an edge, the angle test uses the shortest line between solids. The two adjacent faces have different normals. Fitting each outward direction as a nonnegative combination of the adjacent face normals gave a largest unit-vector residual of 2.4e-08. The measured gap and edge geometry do not predict a loaded contact patch.

| Finger | Cup feature | Thumb feature | Thumb normal change (°) | Separating planes (mm) | Common volume (mm³) |
|---|---|---|---:|---:|---:|
| index | Face | Edge | 56.681 | 0.16808 | 0 |
| middle | Face | Edge | 54.895 | 0.15972 | 0 |
| ring | Face | Edge | 59.470 | 0.16507 | 0 |
| little | Face | Edge | 61.907 | 0.16153 | 0 |

The next table gives working-hand triangle distances through the approach. The final columns count the projected area where separation is within 0.25 mm of the minimum, using two grid sizes. This describes the local surface shape. Predicting loaded area and pressure would require a material model and a load.

| Finger | Pregrasp (mm) | Near (mm) | Final (mm) | Area on 0.025 mm grid (mm²) | Area on 0.05 mm grid (mm²) |
|---|---:|---:|---:|---:|---:|
| index | 8.1700 | 0.8109 | 0.1700 | 2.2613 | 2.2700 |
| middle | 8.1700 | 0.8888 | 0.1700 | 2.4263 | 2.4350 |
| ring | 8.1700 | 0.8119 | 0.1700 | 1.9806 | 2.0000 |
| little | 8.1700 | 0.8129 | 0.1700 | 2.2156 | 2.2025 |

The table below checks how the unloaded triangle gap changes near the target. Each of the eight active joints was perturbed by ±0.0001° independently. The last column gives the largest difference between the geometric derivative and the centered mesh measurement. These local derivatives give no allowance for assembly error, wire motion or wear.

| Finger | Most sensitive joint | Signed derivative (mm/°) | Maximum difference (mm/°) |
|---|---|---:|---:|
| index | `index_mcp` | -1.11766 | 1.25e-10 |
| middle | `middle_mcp` | -0.98731 | 1.08e-10 |
| ring | `ring_mcp` | -0.99462 | 8.09e-11 |
| little | `thumb_cmc` | +0.80293 | 1.2e-10 |

![Stages of the four unloaded pinches and the fist](results/strip.png)

The projection highlights the active finger in blue and the thumb in orange. It uses convex outlines for orientation. Use the numerical distances above for clearance. The path coordinate `s` runs from 0 to 1 and has no timing units.

## Routes

88 of 88 signed timing checks cleared. These checks require positive lower bounds and no joint-limit violations. Finger-to-finger motion follows the nominal sequence under a common timing offset. The minima below cover all 44 paths. A hit or a missing bound is shown as a hold.

| Pair group | Nominal lower bound (mm) | Signed-offset lower bound (mm) |
|---|---:|---:|
| Finger pairs | 0.8113 | – |
| Palm | 1.6652 | 1.6331 |
| Other thumb-to-finger pairs | 0.7363 | 0.7060 |
| Active distal pairs including a hard part | 1.8416 | 1.8133 |
| Assigned soft pair | 0.0911 | 0.0580 |

Follow every listed knot in order or in exact reverse. The regular gap columns show the lowest nominal running bound across both directions, and the bound for the assigned soft pair where applicable. Timing columns give the lowest bounds for the thumb, palm and active distal pair at each signed 10% offset. All gaps are in mm. A dash means no assigned pad pair. Wire clearance is assessed by the separate motion audits.

| Move | Knots | Running | Soft pair | Thumb lags | Fingers lag | Staged | Straight screen |
|---|---:|---:|---:|---:|---:|---|---|
| `open>contact_index` | 4 | 0.7411 | 0.0997 | 0.0850 | 0.0714 | pass | clear |
| `open+fan>contact_index+fan` | 4 | 0.7411 | 0.0997 | 0.0850 | 0.0714 | pass | clear |
| `open>contact_middle` | 4 | 0.8174 | 0.0918 | 0.0580 | 0.0596 | pass | clear |
| `open+fan>contact_middle+fan` | 4 | 0.8174 | 0.0918 | 0.0580 | 0.0596 | pass | clear |
| `open>contact_ring` | 4 | 0.7377 | 0.0911 | 0.0771 | 0.0627 | pass | clear |
| `open+fan>contact_ring+fan` | 4 | 0.7377 | 0.0911 | 0.0771 | 0.0627 | pass | clear |
| `open>contact_little` | 4 | 0.7363 | 0.0963 | 0.0700 | 0.0748 | pass | clear |
| `open+fan>contact_little+fan` | 4 | 0.7363 | 0.0963 | 0.0700 | 0.0748 | pass | clear |
| `open>fist` | 3 | 0.8114 | – | 4.1423 | 4.1437 | pass | held |
| `open+fan>fist+fan` | 3 | 1.2641 | – | 4.1423 | 4.1437 | pass | held |
| `personal>contact_index` | 5 | 0.7411 | 0.0997 | 0.0850 | 0.0714 | pass | clear |
| `personal+fan>contact_index+fan` | 5 | 0.7411 | 0.0997 | 0.0850 | 0.0714 | pass | clear |
| `personal>contact_middle` | 5 | 0.8174 | 0.0918 | 0.0580 | 0.0596 | pass | clear |
| `personal+fan>contact_middle+fan` | 5 | 0.8174 | 0.0918 | 0.0580 | 0.0596 | pass | clear |
| `personal>contact_ring` | 5 | 0.7377 | 0.0911 | 0.0771 | 0.0627 | pass | clear |
| `personal+fan>contact_ring+fan` | 5 | 0.7377 | 0.0911 | 0.0771 | 0.0627 | pass | clear |
| `personal>contact_little` | 5 | 0.7363 | 0.0963 | 0.0700 | 0.0748 | pass | clear |
| `personal+fan>contact_little+fan` | 5 | 0.7363 | 0.0963 | 0.0700 | 0.0748 | pass | clear |
| `personal>fist` | 3 | 0.8113 | – | 4.1423 | 4.1435 | pass | held |
| `personal+fan>fist+fan` | 3 | 0.8543 | – | 4.1423 | 4.1435 | pass | held |
| `rest>contact_index` | 5 | 0.7411 | 0.0997 | 0.0850 | 0.0714 | pass | clear |
| `rest+fan>contact_index+fan` | 5 | 0.7411 | 0.0997 | 0.0850 | 0.0714 | pass | clear |
| `rest>contact_middle` | 5 | 0.8174 | 0.0918 | 0.0580 | 0.0596 | pass | clear |
| `rest+fan>contact_middle+fan` | 5 | 0.8174 | 0.0918 | 0.0580 | 0.0596 | pass | clear |
| `rest>contact_ring` | 5 | 0.7377 | 0.0911 | 0.0771 | 0.0627 | pass | clear |
| `rest+fan>contact_ring+fan` | 5 | 0.7377 | 0.0911 | 0.0771 | 0.0627 | pass | clear |
| `rest>contact_little` | 5 | 0.7363 | 0.0963 | 0.0700 | 0.0748 | pass | clear |
| `rest+fan>contact_little+fan` | 5 | 0.7363 | 0.0963 | 0.0700 | 0.0748 | pass | clear |
| `rest>fist` | 3 | 0.8114 | – | 4.1423 | 4.1437 | pass | held |
| `rest+fan>fist+fan` | 3 | 1.2640 | – | 4.1423 | 4.1437 | pass | held |
| `contact_index>contact_middle` | 7 | 0.7411 | 0.0918 | 0.0580 | 0.0596 | pass | clear |
| `contact_index+fan>contact_middle+fan` | 7 | 0.7411 | 0.0918 | 0.0580 | 0.0596 | pass | clear |
| `contact_middle>contact_ring` | 7 | 0.7377 | 0.0911 | 0.0596 | 0.0580 | pass | clear |
| `contact_middle+fan>contact_ring+fan` | 7 | 0.7377 | 0.0911 | 0.0596 | 0.0580 | pass | clear |
| `contact_ring>contact_little` | 7 | 0.7363 | 0.0911 | 0.0627 | 0.0748 | pass | clear |
| `contact_ring+fan>contact_little+fan` | 7 | 0.7363 | 0.0911 | 0.0627 | 0.0748 | pass | clear |
| `contact_index>fist` | 6 | 0.7411 | 0.0997 | 0.0714 | 0.0850 | pass | held |
| `contact_index+fan>fist+fan` | 6 | 0.7411 | 0.0997 | 0.0714 | 0.0850 | pass | held |
| `contact_middle>fist` | 6 | 0.8114 | 0.0918 | 0.0596 | 0.0580 | pass | held |
| `contact_middle+fan>fist+fan` | 6 | 0.8174 | 0.0918 | 0.0596 | 0.0580 | pass | held |
| `open>rest` | 2 | 0.8971 | – | 4.1458 | 4.1453 | pass | clear |
| `open+fan>rest+fan` | 2 | 1.5565 | – | 4.1458 | 4.1453 | pass | clear |
| `open>hero` | 2 | 2.4770 | – | 4.1458 | 4.1453 | pass | clear |
| `rest>hero` | 2 | 0.8964 | – | 4.9562 | 5.0000 | pass | clear |

The straight screen tests clearance and pose limits only. It does not test approach direction, skew or wires. A clear straight row grants no permission to skip stages.

### Ring arrivals and departures

The timing column gives the lower bound for the assigned pads over both timing signs. Where a path connects two pinches, that bound includes both endpoints. The wire columns show the smallest sampled wire gap on the synchronized path. A timing-offset wire gap cannot be inferred from these samples.

| Move | Ring CAD gap (mm) | Timing bound (mm) | Plate wires (mm) | Working wires (mm) |
|---|---:|---:|---:|---:|
| `open>contact_ring` | 0.16508 | 0.0627 | 0.6959 | 0.6959 |
| `open+fan>contact_ring+fan` | 0.16508 | 0.0627 | 0.6959 | 0.6959 |
| `personal>contact_ring` | 0.16508 | 0.0627 | 0.6959 | 0.6959 |
| `personal+fan>contact_ring+fan` | 0.16508 | 0.0627 | 0.6959 | 0.6959 |
| `rest>contact_ring` | 0.16508 | 0.0627 | 0.6959 | 0.6959 |
| `rest+fan>contact_ring+fan` | 0.16508 | 0.0627 | 0.6959 | 0.6959 |
| `contact_middle>contact_ring` | 0.16508 | 0.0580 | 0.6959 | 0.6959 |
| `contact_middle+fan>contact_ring+fan` | 0.16508 | 0.0580 | 0.6959 | 0.6959 |
| `contact_ring>contact_little` | 0.16508 | 0.0627 | 0.6959 | 0.6959 |
| `contact_ring+fan>contact_little+fan` | 0.16508 | 0.0627 | 0.6959 | 0.6959 |

## Hinges and controls

Each joint ran through its stops with a sampling interval of at most 1°. The closest measured pair in each of two groups was rechecked on the exact solids. Both groups require a positive triangle gap and at least 0.40 mm CAD clearance, allowing 0.000001 mm numerical tolerance.

| Joint | Root to motor (mm) | Link to parent (mm) | Result |
|---|---:|---:|---|
| `index_spread` | 0.40000 | 0.40000 | pass |
| `index_mcp` | 0.40000 | 0.40000 | pass |
| `index_pip` | 0.40000 | 0.40000 | pass |
| `index_dip` | 0.40000 | 0.40000 | pass |
| `middle_spread` | 0.40000 | 0.42220 | pass |
| `middle_mcp` | 0.40000 | 0.40000 | pass |
| `middle_pip` | 0.40000 | 0.40000 | pass |
| `middle_dip` | 0.40000 | 0.40000 | pass |
| `ring_spread` | 0.40000 | 0.40137 | pass |
| `ring_mcp` | 0.40000 | 0.40000 | pass |
| `ring_pip` | 0.40000 | 0.40000 | pass |
| `ring_dip` | 0.40000 | 0.40000 | pass |
| `little_spread` | 0.40853 | 0.40000 | pass |
| `little_mcp` | 0.40000 | 0.40000 | pass |
| `little_pip` | 0.40000 | 0.40000 | pass |
| `little_dip` | 0.40000 | 0.40000 | pass |
| `thumb_opposition` | 0.40000 | 0.40000 | pass |
| `thumb_cmc` | 0.40853 | 0.80000 | pass |
| `thumb_mcp` | 0.40853 | 0.80000 | pass |
| `thumb_ip` | 0.40853 | 0.60751 | pass |

At 81 samples per stroke, **3 of 5 historical collision expectations failed**. The original tests and their verdicts remain in [controls.json](results/controls.json). A missed collision expectation grants no clearance for a straight movement.

- The straight rest to fist control had first detected contact at 0.5250 and last at 0.8375 of the stroke, with 180.960 mm³ maximum tested CAD overlap.
- The straight open to fist control had first detected contact at 0.6875 and last at 0.8875 of the stroke, with 124.819 mm³ maximum tested CAD overlap.
- The straight open to pinch_little control had **no collision detected at those samples**.
- The straight open to pinch_ring control had **no collision detected at those samples**.
- The straight rest to pinch_little control had **no collision detected at those samples**.
- The all four fingers 95/55/40 at zero spread pose was accepted by the pose rules. Its measured CAD clearance was 0.7403 mm and the intersecting volume was 0.000 mm³.
- The little finger 95/110/80 pose was rejected by the pose rules. Its measured CAD clearance was 0.0000 mm and the intersecting volume was 353.486 mm³.
- The `legacy pinch_index` control stopped 3.224 mm short of touch.
- The `legacy pinch_middle` control stopped 2.249 mm short of touch.
- The `legacy pinch_ring` control stopped 0.717 mm short of touch.
- The `legacy pinch_little` control stopped 0.705 mm short of touch.

## Geometry and motion evidence

The reach cache uses 398 Plate solids and 20 motor tail keepouts. The largest difference in outer dimensions against the export was 0.0099 mm. The 25 four-wire bundles and 20 rear taps match by manifest and mesh hash in all three exports. The working hand uses the four shorter bare guard screws. The two full motion audits below check their own wires. The wire speed estimate is sampled. Their scope is synchronized movement.
Each of the 12 retained electronic components was also exported from its cached CAD solid. Every STL matched its counterpart in the complete Plate export byte for byte.

| Neutral export | Parts | Manifest SHA-256 |
|---|---:|---|
| bare | 412 | `39f877d91d82c3597da06eaa818b31114043b6e7f816878cc392f2ac2c1dd816` |
| plate | 443 | `a74cb659f049cb3285a0efa7daf14679226228214810ba281d7ce270e9391e3f` |
| working | 416 | `270d2c5e621987aa3de8211b20be5b6f5e727e3a252e9521e6b09a69179d7f2d` |

| Motion audit | Hinges clear | Routes clear | Rigid (mm) | Wires (mm) | Pads (mm) |
|---|---:|---:|---:|---:|---:|
| plate | 20/20 | 44/44 | 0.8109 | 0.6959 | 0.1700 |
| working | 20/20 | 44/44 | 0.8109 | 0.6959 | 0.1700 |

The largest sampled chord error was 0.03105 mm. The largest mesh-to-CAD distance difference was 0.0140 mm. The largest forward/reverse difference was 0.0000 mm.

Wire stamp `0ba8aacb2a20a409`. Program SHA-256 `336cc44d7fbe7a389a02c7dca5e9532fbef9282ce88adf1fea571709bb6c78d8`. The complete source, scene, method and result hashes are in [geometry.json](results/geometry.json).
