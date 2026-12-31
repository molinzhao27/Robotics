# Compact actuators for the last two finger bends
Checked 2026-12-30 from manufacturer drawings, tables and one STEP file. No sample measured, no vendor contacted.

**No verified drop-in replacement for the J1506. One layout is worth a sample: Mosrac K1406 at the second bend and, turned around, inside the fingertip.** On paper it takes index, middle and ring joints from 23.7 to 19.0 mm covered. That is the very top of the 16 to 19 target, with no slack. It does not fit the little finger. Until a sample is measured, keep J1506 as the build.

## Sources
| Actuator | Along joint axis | Depth | Axis to far end | Rated / short peak N·m | Rated rpm | g | Drawing |
|---|---:|---:|---:|---|---:|---:|---|
| Mosrac J1506 (now) | 19.10 | 16.0 | 8.0 | 0.35 / 0.90 | 150 | 26 | [PDF](https://www.mosrac.com/uploads/pdf/mosrac-j1506-motor-catalog.pdf) |
| **Mosrac K1406** | **15.10 body, 17.30 with horn and pins** | 14.2 | 21.34 | 0.25 / 0.60 | 100 | 43 | [PDF](https://www.mosrac.com/uploads/pdf/mosrac-k1406-motor-catalog.pdf), [STEP](https://www.mosrac.com/uploads/pdf/mosrac-k1406-motor-catalog.zip), [page](https://www.mosrac.com/products/dexterous-hand-modules/k14-series-micro-servo.html) |
| Joy-Motion JRM-C1524.6 | 15.0 | 15.0 | 28.15 | 0.10 / 0.30 | 40 | 25 | [page](https://joy-motion.com.cn/product/details/70), [drawing](https://joy-motion.com.cn/uploads/20261014/bdd1bbca81a573615c26b31c2d30c6c0.png) |
| Joy-Motion JRM-C1726.3 | 17.0 | 17.0 | 30.30 | 0.11 / 0.35 | 48 | 27 | [drawing](https://joy-motion.com.cn/uploads/20261014/91b0a04d060bf6608b2672e08576d434.png) |
| Joy-Motion JRM-C2032 | 20.0 | 20.0 | 36.40 | 0.20 / 0.60 | 48 | 40 | [drawing](https://joy-motion.com.cn/uploads/20261014/22da7292c76bcd33e9f8527ade7b7cdc.png) |
| ABASS XJ10 | 16.0 | 15.0 | 34.70 | 0.12 / 0.77 stall | 36 | 20 | [catalogue p. 12](https://abassmotion.com/wp-content/uploads/2026/12/abass-motion-dexterous-hand-joint-modules-catalogue-1211.pdf) |
| VAXOR X16S, X16S-IDC | 20.85, 22.45 | 16 | 12.5, 13.9 | 0.20 / 0.40, 0.37 | about 40 | 24 | [X16](https://www.vaxor-motor.com/MicroJointActuator/micro-joint-actuator-x16.html), [IDC](https://www.vaxor-motor.com/MicroJointActuator/micro-joint-actuator-x16-integrated-drive-control.html) |

Torque ratings do not share one definition. Joy-Motion's is long-term continuous at 25 °C. Mosrac's is an unexplained "rated". Hashes, conflicts and missing data are in [actuators.json](actuators.json).

Ruled out early: VAXOR X16 is longer than the J1506. ABASS QJS10/12/16 are inline gearmotors with no right-angle output, and their module length is not published. Dynamixel XL330/XC330 are 20 mm on their smallest side.

## Fit along the finger
Spare length in mm at the current bone lengths. Negative means it does not fit.

| Drive and place | Index | Middle | Ring | Little |
|---|---:|---:|---:|---:|
| K1406, second bend, body in first bone | 12.7 | 16.6 | 12.4 | **-2.2** |
| K1406, last bend, body in fingertip | 1.3 | 2.9 | **0.5** | **-1.9** |
| K1406, last bend, body in second bone | -3.5 | -1.4 | -3.3 | -6.2 |
| JRM-C1524.6, second bend, body in first bone | 5.9 | 9.8 | 5.6 | -9.0 |
| JRM-C1524.6, last bend, tip / second bone | -5.5 / -9.8 | -4.0 / -7.7 | -6.3 / -9.6 | -8.7 / -12.5 |
| XJ10, second bend, body in first bone | -0.6 | 3.3 | -0.9 | -15.5 |

Every lengthwise unit is too long for the second bone (22.6 to 27.3 mm). That is why the last bend is the hard one. K1406 also fits the thumb tip on length, 5.1 spare. Thumb width and pose were not studied.

## Width at each place, K1406 in both positions
| Place | Hard | Covered, 0.6 skin | Tier 2 target |
|---|---:|---:|---:|
| Second bend | 17.8 | **19.0** | 19.5, met |
| Last bend | 17.8 | **19.0** | 17.5, over by 1.5 |
| Fingertip, motor end | 15.7 | **16.9** | 16.5, over by 0.4 |
| Knuckle, still J1506 | 22.45 | 23.65 | 21.5, over by 2.2 |

17.8 = body 15.1 + horn 1.5 + gap 0.2 + 1.0 arm on the rear pin. The gap and arm are assumptions. The tip stays full width until 81 to 89 % of its length, so it will look blunt. C15 or XJ10 at the second bend would give 16.2 or 17.2 covered there.

## What it can hold
Force at the fingertip at rated torque, worst gravity direction. The model reproduces the [loads study](../loads/README.md) for J1506 within 0.12 N.

| Second bend + last bend | Index straight | Middle straight | Ring straight | Middle hook | Limit |
|---|---:|---:|---:|---:|---|
| J1506 + J1506 | 3.26 | 2.99 | 3.29 | 8.14 | knuckle straight, second bend curled |
| **K1406 + K1406** | 3.06 | 2.79 | 3.09 | 5.60 | same |
| C15 + K1406 | 1.69 | 1.56 | 1.71 | 2.02 | second bend |
| C17 + K1406 | 1.89 | 1.74 | 1.91 | 2.26 | second bend |

K1406 costs about 7 % straight and 31 % curled, and adds 34 g per finger. The Joy-Motion units lose about half and need 0.4 to 0.5 s for a full 110° bend, against 0.18 s for K1406 and 0.12 s for J1506.

## K1406 conditions
* The output horn and a fixed Ø1.5 rear pin share one axis, so the next bone can be held on both sides. The layout retains 20 driven axes and the existing bone lengths. Electrical compatibility is unverified.
* **Published numbers disagree.** The table says 19 and 19.1 mm. The drawing and STEP both give 17.30. Accuracy, backlash and IP rating match the J1506 table and may be copied.
* **Not published:** wire exit, connector, encoder, bearing load, backdriving, and how to keep an arm on the horn. The STEP shows no thread in the horn.
* The horn flat is only 1.1 mm tall. A plain D-hole sees roughly 310 MPa at rated and 750 MPa at peak torque, so the arm must be hardened steel.
* The rear pin gives only 0.5 mm of bearing length. At the second bend the horn arm can be at most 7.2 mm wide, or it hits the taller motor end near 110°.
* The two bodies stay at least 8.2 mm apart over the full bend range. Covers, wires, brackets and neighbouring fingers were not checked.
* A motor in the tip leaves no room for a deep soft pad. Its wires must cross the last bend.

## Before buying 6 or more
Get one K1406 and measure: overall stack, wire exit, side play and tilt at the horn, holding torque for 10 minutes, free motion with power off. If the wires leave through the narrow sides, or the stack is really 19.1, this layout is dead.

Little finger: nothing here fits. It needs J1506, longer bones or a remote drive.

## Run
```sh
python fit.py            # tables, --write refreshes results.json
python -m unittest test_fit
python measure_step.py K1406.step    # needs CadQuery and the vendor file
```
Inputs: [hand.json](hand.json), [actuators.json](actuators.json). Output: [results.json](results.json). No motor model for fabrication is included.
