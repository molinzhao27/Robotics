# HAND20 right passive fit hand · R120 L8

Use this mock-up to compare overall size, finger reach and thumb placement.
The thumb has a physical −120° roll and +8° lift. Use the mock212 palm, the
new T2 cross, five full-length sculpted tips and the split wrist. All parts
are unpowered.

**[Read the assembly instructions](../../tools/passive_kit/ASSEMBLY.md).**
The [four-sheet guide](../../qualification/passive_guide/README.md) shows the
hardware, a full-size tip key, both T2 forks and the split wrist.
On this passive hand, **move the thumb first**, then curl the fingers.
**Stop at first touch** or resistance. Never use this sequence for motor
control on the working hand.

## Which files to print

Use the seven current Kobra X projects below. The 23 hand parts comprise
the palm, 15 digit links, 5 tips and 2 wrist halves. The gauge stays off
the hand. All dimensions are in millimetres.

| Order | Kobra X project | Keep for the hand |
|---|---|---|
| 1 | `trial11-nowaste-plate0-test_PETG_L0.20.3mf` | I3. Keep the gauge for testing |
| 2 | `r120l8-tips-full-x5_PETG_L0.16.3mf` | Index, middle, ring, little, thumb in that order |
| 3 | `mock212-palm_PETG_L0.20.3mf` | Palm |
| 4 | `trial11-nowaste-plate2-index-middle_PETG_L0.20.3mf` | I1, I2, M1 to M3 |
| 5 | `trial11-nowaste-plate3-ring-little_PETG_L0.20.3mf` | R1 to R3, L1 to L3 |
| 6 | `r120l8-plate4-thumb_PETG_L0.20.3mf` | T1, inclined T2 and T3 |
| 7 | `true-cuff80-wrist-pair_PETG_L0.16.3mf` | Distal and proximal wrist halves |

The stand and cuff coupons are optional accessories. Keep the previous
thumb project, the capsule tip plate and the short sizing plate out of this
build. The current thumb tip extends 28.396 mm from its IP axis and is
34.446 mm long overall. T2 stands on its two square CMC ears. Its second
fork is rolled and inclined. Do not straighten it or drill a new axis.

## Test one joint

Start with Plate 0 and the tips. Mark the tips on the bed before separating
them. Check the gauge’s middle slot, nut recess and bore against the actual
tongue, nut and screw. Use I3 to test the 6 mm small washer under the head
of one M3 × 18 screw. The gauge has no washer seat. Confirm the washer sits
flat, the screw passes through the nylon and the hinge turns freely. Check
the tail against the plastic before moving the link. Follow the
[hardware and fit checks](../../tools/passive_kit/ASSEMBLY.md#hardware-and-trial)
and [bill of materials](bom.csv).

## Motion limits

Use light hand pressure. The T2-to-T3 nominal neutral gap is only about
0.13 mm. An isolated thumb bend can reach the index before the T2 stop.
With the fingers already curled, the thumb can catch on the way into
an index pinch or fist. Even small errors in hand positioning can close
the nominal gaps. Avoid the archived near-fist sequence. The viewer's
Round OK pose overlaps the rigid tips. Do not try to force the shape.
Printed fit, torque, strength and glove fit still need physical checks.

## Rebuild

Use [the active kit builder](../../tools/passive_kit/README.md). It reads
the current frames in memory and imports the palm, gauge and 15 links from
this folder. It takes the five tips from
[passive_tips](../../qualification/passive_tips/README.md) and both wrist
halves from [true_cuff](../../qualification/true_cuff/README.md).

`inputs.json`, `data/`, `stl/`, `guide/` and `plate_0_test.3mf` here are the
historical s0.2 archive. Keep them intact for their regression tests.
The standalone legacy exports, pictures and pose scripts in this directory
do not describe the R120 L8 hand. `python -m slim.mockup.frames --check`
checks the live transform and dimensions without overwriting that archive.
