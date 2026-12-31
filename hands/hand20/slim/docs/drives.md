# Slim drives
`slim/drives.py` places 20 unmodified Mosrac J1506 motors on the Slim frames. Checked against contract s0.1. Nominal CAD only, no motor has been measured.

    from slim import drives
    drives.build()          # 60 neutral slim.profile.Part records
    drives.local_shapes()   # stator, rotor, contacts in drive-local mm
    drives.over_depth()     # check volume, a legal rotor screw never enters it

* Per joint: `drive_{joint}_stator` (buy, parent link), `drive_{joint}_rotor` (reference, child link), `drive_{joint}_contacts` (reference, parent link). 23.59 + 2.40 + 0.01 = 26 g, 520 g for 20. The split is an estimate.
* Shapes come from `handcad.drives`. Frames, links and `Part` come from `slim.profile` and are read when `build()` runs. A profile that changes a motor dimension raises an error.
* No screws, seats, roots, adapters or wires here.

## Datums, drive-local mm
| Item | Value |
|---|---|
| Body / output face | X -9.55..9.45 / 9.55 |
| Ears | X 0.75..2.25, four M1.6 through, Y and Z ±6.788 |
| Output holes | five M1.6 x 0.35 at (Y, Z) = (±4.417, ±2.55), (0, -5.1). +Z station is blank |
| Rear pads | X -9.55, Y -3, -1, 1, 3 at Z ±5.3, estimated Ø1 |

**Output holes have no floor.** The baseline CAD closes them with 0.2 of metal. The vendor STEP runs them through the 2.40 flange, so Slim does too. The drawing still says 2.2 deep MAX: no screw tip behind X 7.35. A long screw will not bottom out, it enters the reducer side. Plain rotor overlap no longer shows a 0.2 overrun, so check against `over_depth()`.

## Fit of the compact stack
| Check | Result |
|---|---|
| Root, seat, tail, rotor screws against model and vendor STEP | no overlap |
| Ear screws against vendor STEP | 4.70 mm³, only because the STEP shows Ø1.25 tap drills. None against our Ø1.6 holes |
| Turning root to fixed bezel | 0.38 |
| Rotor screw M1.6x3 | 1.90 engaged. Measure each one, accept 2.80 to 3.10 under the head |
| Ear screw M1.6x4 | full 1.50 ear, tip flush at X 2.25, head to barrel 0.40 |
| Child sleeve at radius 12.0 | more than 0.4 to ears, seat and ear heads |

## Walls, 0.8 target
| Place | Wall | Action |
|---|---:|---|
| Rotor screw counterbore to root rim | **0.175** | Add a R7.3 collar from X 9.95 to 11.20. Rim becomes 0.875, bezel gap stays 0.38, no overlap |
| Rotor hole to root rim at the land | 0.60 | Fixed by the bezel. Metal only |
| Under the rotor screw head | 1.10 | fine |
| Seat, ear hole to bore / to lug edge | **0.65 / 0.70** | Metal only. Do not print this seat to carry load |
| Little PIP to DIP crescent, radius 12.0 to seat flat | 1.68 centre, 2.77 at Z ±5 | 1.78 at radius 11.9, matches the baseline report. 2.53 to the motor bore |

Crescent: a 10 N side load at the little tip is roughly 25 MPa in metal if the bridge is 16 wide. It is not the weak point.
Neck: it is. Section modulus against side load is 2.5 / 3.0 / 3.5 mm³ for width 10 / 12 / 14. At width 12, 10 N sideways at the index tip gives about 320 MPa at the MCP root, before stress concentration. The spread motor at 0.9 N m can cause about 240 MPa by itself. Prefer 14 wide or 17-4PH there, and thicken inward from Y 8.5. Hand calculations, not a release.

## Wires
* Pads fit inside the R7 tail space. Four 0.8 wires leave one row flat at 2.0 pitch. There is no height for two wires to cross: 0.50 + 1.60 is over the 1.70 tail.
* The two pad rows run in opposite order. A bus can still stay flat if it leaves the lower row toward the motor centre and reaches the next upper row from outside. Pad order is from drawing labels, and whether the rows are linked inside is unconfirmed.
* A loop inside R7 bends at about R3: roughly 13 % outer strain for a separate 0.8 wire, over 50 % for four bonded side by side. Use separate wires and put the moving loop elsewhere.

## Poses
Contract s0.1 names only `neutral`. All box gaps there are positive, tightest 0.96 (ring to little MCP). Bare motors did not overlap in any pose tested. The full stack (root disc, seat, tail) does overlap in poses the contract allows:

| Pose | Overlap | Suggested rule |
|---|---:|---|
| Index -15, middle +3 spread, MCP 95, PIP 110: index to middle DIP | 42.8 mm³ | No spread once MCP passes about 80 |
| Ring -1.7, little -2.5 spread, nearly straight: ring PIP to little DIP | 14.8 mm³ | Ring to little convergence 0.3 instead of 0.8, leaves 0.34 |
| Little MCP 95, PIP 110: DIP to its own spread drive | 3.3 mm³ | PIP 105 at MCP 95, leaves 1.39 |

Links, skins and thumb-to-finger motion are not covered.

## Tests
From the full `hand20` tree: `python -m pytest slim/tests/test_drives_slim.py slim/tests/test_drives_fit.py`. About 6 s.
