# Thumb opposition: could travel end at 77.5 to 80 degrees?

A study. The profile keeps -20 to 85 degrees. No motor, wire route, jig, cover or printed part
changes. Nothing here has been built or measured.

## Answer

- **77.5 degrees is the better cap.** It refuses none of the 14 poses, 44 paths or stored grasps, and
  changes none of the 54 replayed pickup cases. The least room is 2.27 degrees, at `pinch_little`.
- **80 degrees refuses nothing either**, but normal errors carry the joint to about 82.2. The released
  wires are only shown to be free of a second shape for peaks up to 80.
- **A cap does not fix the wire height.** The released route stands 1.35 mm off the motor back at
  77.5 degrees. The limit is 1.20 mm.
- **A cap in software does not hold an unpowered thumb.** In the simulation it falls to 85.3 degrees.
- **A mechanical stop fits on paper**, as an added metal hook with a soft pad. Its fixing is not solved.
- **The audit of the full -20 to 85 travel stays required.** Both wire routes fail it (below).

## What each cap refuses

| Cap | Poses (14) | Paths (44) | Stored grasps (16) |
|---|---|---|---|
| 80 | none, 4.77 left | none | none |
| 77.5 | none, 2.27 left | none | none, 7.51 left |
| 75 | `pinch_little`, over by 0.23 | 8, over by 0.23 | none |
| 70 | `pinch_little` by 5.23, `pinch_ring` by 0.90 | 16 | none, 0.01 left |

Poses and paths use 0 to 75.23 degrees, about 75 of the 105 degrees of travel. None uses -20 to 0.
The pad would first be met at 78.5, so it takes no motor torque anywhere in the used range.

## Pickups, 1000 Hz

The winners of ball180, ball183 and cardbalance170 were run again with their own code, 18 cases each.
Every verdict and lift matches the stored one. With the model's limit moved to 77.5, every case except
the two unpowered balls is identical, and those two are dropped either way.

| Study | Training clean | Held-out clean | Most opposition, powered | Unpowered, no cap / cap | Most CMC, powered |
|---|---|---|---|---|---|
| ball180 | 4 of 7 | 3 of 6 | 19.71 | 85.30 / 77.72 | 59.13 |
| ball183 | 4 of 7 | 3 of 6 | 19.68 | 85.26 / 77.79 | 58.63 |
| card170 | 7 of 7 | 6 of 6 | 9.45 | 18.20 / 18.20 | **65.00** |

- The training column includes the nominal case. The ball misses were there before and are not caused by the cap.
- The release, held-open and slippery controls drop the object as they should. The half-step run is clean.
- card170 bends the CMC joint to 65 degrees, so **it is not a result for a CMC limit of 60**.
- All of this uses the older calibration CAD with an assumed servo, so it says nothing about real grip.

## Wires (elastic rod model, 0.63 mm wire)

Up to a peak and back. "Second shape" is how far the wires settle from where they were on the way up.

| Peak | Released route | Trial route of opp176 |
|---|---|---|
| 77.5 | none (44 points per wire) | none (44) |
| 80 | none (44 and 87) | none (44) |
| 81.25 | **0.48 mm** (87) | not run |
| 82.5 | none at 44, **0.48 mm** at 87 | none (44) |
| 84 | **0.40 mm** (44) | not run |
| 85 | **0.43 mm** (87, opp176) | none (44 and 87) |

The finer wire shows the change earlier, so 80 is the highest peak I would rely on. Once it has
happened it lasts down to about 75 degrees.

**Failures over the full travel** (opp176, 87 points, limit 1.20 mm). These are not waived:

| Angle | -20 | 65 | 75 | 77.5 | 80 | 82.5 | 85 |
|---|---|---|---|---|---|---|---|
| Released, mm | **1.378** | **1.274** | **1.352** | **1.347** | **1.347** | **1.348** | **1.369** |
| Trial route, mm | **1.229** | - | - | 1.117 | - | **1.208** | **1.311** |

With the trial route, a 77.5 cap would keep normal use out of the 82.5 and 85 misses. The one at -20
would remain, and that end is not part of this study. The trial route also bends tighter at 85 (6.17 mm
radius, released 6.78). It is not adopted.

## Mechanical stop

The first study (`../README.md`) names a 3.7 mm pad that meets a steel yoke 19 mm from the axis. That
gap runs along the axis, not in the direction of travel. In the direction of travel there are 8 to 14 mm, the usable strip is
only about 0.5 mm high, and the yoke is 7075 aluminium. So this study uses another face.

The flat shoulder of the opposition yoke is the one large face that nothing else moves in front of.
`stop.py` draws a metal hook on the palm side with a 1 mm soft pad (17.8 mm2, 10.46 mm from the axis).

- Drawn for 79.6 degrees, the pad is met at 79.62. If the pad is lost, metal meets at 84.52.
- Least gaps: moving parts 0.58 mm, Plate palm cover 0.30, motor seat 0.20, wires 11.3.
- It overlaps the palm print by 20.8 mm3, which was cut from the hook, and one seat screw, which needs a
  hole and a longer screw.

| Published motor torque | Push | Pad pressure | Hook bending |
|---|---|---|---|
| 0.35 N·m, rated | 33.5 N | 1.9 MPa | 36 MPa |
| 0.90 N·m, peak | 86 N | 4.8 MPa | 92 MPa |

These are hand sums. Bending rules out a PETG hook. One M2 screw cannot keep the hook from turning, so
it needs a ridge on the frame or a second fixing. The pad takes up about 7 mJ before peak torque is
reached, which is about 50 rpm with the assumed rotor. The motor is listed at 200. **It is not a crash stop.**

### Tolerances, all errors at their worst

| Degrees | Cap 77.5 | Cap 80 |
|---|---|---|
| Highest in normal use | 79.7 | 82.2 |
| Pad met, first / drawn / last | 78.5 / 79.6 / 80.7 | 81.0 / 82.1 / 83.2 |
| Pressed at rated / peak torque | 81.0 / 81.6 | 83.5 / 84.1 |
| Left before 85 | 3.4 (0.63 mm) | 0.9 (0.17 mm) |

Assumed: joint zero within 1.0 degree, parts within 0.20 mm, pad stiffness 30 MPa. The 1.21 degrees of
overshoot past the command comes from the pickup runs. Bearing play adds about 0.055 degrees per 0.01 mm.
Play, flex and pad creep are not in the table.

- The drive can overshoot its command by more than the gap to an early pad, so light contact at the cap is possible.
- Neither stop keeps the wires below 80 in every case. With the released route, the second shape is only
  ruled out in normal use at the 77.5 cap, not when leaning on the stop.

## Not known

Zero repeatability, encoder error, bearing play and rotor inertia of the motor. Pad stiffness, wear and
bond. How the hook is held. Fabric covers were not checked. Wire friction, set and flex life are not
in the model. Any limit on powered tests stays as it is.

## Run again

```
python -m engineering.overtravel.opp_fit.pickups SNAPSHOTS MANIFEST ball183 --out DIR/ball183.json
python -m engineering.overtravel.opp_fit.pickups SNAPSHOTS MANIFEST ball183 --cap 77.5 --out DIR/ball183_cap.json
python -m engineering.overtravel.opp_fit.wires released --out DIR/wires_released.json
python -m engineering.overtravel.opp_fit.stop EXPORT PALM_BREP --touch 79.6 --out DIR/stop.json
python -m engineering.overtravel.opp_fit.study DIR SNAPSHOTS --out engineering/overtravel/opp_fit/results.json
python -m pytest engineering/overtravel/opp_fit
```

Repeat the first two for ball180 and card170, and the third for `refined`. `wires_snap` and `wires_fine`
are the released route with `--caps 82.5 83 83.5 84`, and with `--nodes 87 --from 75 --caps 80 81.25 82.5`.
