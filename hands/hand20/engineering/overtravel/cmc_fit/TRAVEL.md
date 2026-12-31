# A lower thumb CMC bend limit

**A study. The limit stays 65°.** Hand-turned with the motor off. Nothing here says a powered joint would stop in time.

**Result: 60° is the highest round limit that still leaves a reserve when every known error is at its worst. That reserve is 0.12 mm at the stop, and it has to cover bearing play nobody has measured. The price is both clean pickups, which open the thumb wider than 60°.**

## What each limit refuses

Only the bend angle is compared here, collisions were not checked again. The profile refuses an angle past its limit, it does not clamp.

| Limit | 14 named and load poses | 44 stored paths | Clean pickups, opening pose | Clean pickups, closed pose |
| ---: | --- | --- | --- | --- |
| 65° | all pass | all pass | all pass | all pass |
| 62.5° | all pass | all pass | **card** | all pass |
| 61.5° | all pass | all pass | **sphere, card** | all pass |
| **60°** | all pass | all pass | **sphere, card** | all pass |
| 55° | all pass | all pass, no margin | **sphere, card** | **card** |
| 50° | all pass | **6 fist paths** | **sphere, card** | **sphere, card** |

- **Named poses** use -5.4° (open) to 29.6° (fist).
- **Paths** peak at 55°, in the fist approaches. They are straight between waypoints, so the waypoints are the true peaks.
- **Straight end (-15°):** nothing goes below -5.4°, so that limit is not in the way.

Why the pickups are refused:

| | Opens at | Closed command | Highest in the simulation | Highest after first contact |
| --- | ---: | ---: | ---: | ---: |
| Sphere (`regrip158`) | 61.97° | 54.23° | 62.10° | 55.83° |
| Standing card (`cardbalance170`) | 65.00° | 59.43° | 65.00° | 60.03° |
| Thin card (`regrip158`, not a clean pickup) | 26.96° | 21.87° | 26.96° | 25.46° |

- **Sphere:** only the opening is too wide. The thumb is under 60° before it touches.
- **Standing card:** its search asked for 67.4° and was clamped to 65°. It holds at 60.0° in the simulation, so a 60° limit leaves this grip no room.
- Both would need a new search with the lower limit. Closing from 60° instead was not simulated. The older Plate sphere grasp opens at 46.7°, but `regrip158` rejected it for touching the hood.
- `grasps.json` and `grasps_bare_retuned.json` use the same 61.97° sphere opening.
- **Do not simply edit the profile.** The search tools clamp to the profile limit without a message. The limit is also part of the geometry id, so every stored grasp would be refused until it is checked again.

## Reserve before 65°

1° is 0.115 mm at the stop arm (6.6 mm). This is for a bend clip set at the lower limit. A clip left at 65° gives no reserve, whatever angle is commanded.

| Worst case, mm at the stop | 62.5° | 61.5° | 60° | 55° |
| --- | ---: | ---: | ---: | ---: |
| Room to 65° | 0.288 | 0.403 | 0.576 | 1.152 |
| Finding the angle by eye (2.2°) | -0.253 | -0.253 | -0.253 | -0.253 |
| Feeler window | -0.150 | -0.150 | -0.150 | -0.150 |
| Clip groove, loosest accepted | -0.058 | -0.058 | -0.058 | -0.058 |
| **Left for bearing play and flex** | **-0.17** | **-0.06** | **+0.12** | **+0.69** |

**Not known, and not in the table:** motor bearing play (each 0.01 mm uses 0.09°), flex under a hand push, ear screw slip, the joint zero of the controller, and wear. At 60° they share 0.12 mm, about 1.0°. Measure the bearing play before trusting it.

## Wires: what holds now and what must wait

| Tightest wire bend, mm | 55° | 60° | 61.5° | 62.5° | 65° |
| --- | ---: | ---: | ---: | ---: | ---: |
| With the solver's two walls | 6.02 | 5.66 | 5.55 | 5.51 | 5.36 |
| Without them | 6.57 | 6.21 | 6.09 | 6.01 | 5.81 |

- **These are historical.** They come from the wire shapes stored in this branch, on the solver's centre line. The two walls are not real parts, nothing holds the wires in either shape, and no flex life is known.
- **Does not depend on the wires:** the refusals, the reserve in mm and the sighting method.
- **Must be run again after the final wire routing:** this table, the room beside the clips, and the 0.12 mm gap on the back clip's fitting path. The commands are below and in [README.md](README.md).

## Seeing 60° with the motor off

No new part, no clamp, and the fingertip is not touched. Two straight metal edges are enough. Covers off, fingers open, motor unplugged.

1. Look at the CMC joint from its output side, straight along the joint axis, with a phone on a stand about 150 mm away. The five output screw heads should look round and centred.
2. Find two edges on the back-of-hand side: the flat of the square seat plate (13.6 mm) and the flat of the CMC yoke (13.7 mm).
3. **Check zero:** with the thumb straight they are parallel. Take a photo.
4. Bend the thumb by hand, holding the CMC yoke, until the edges stand **60° apart**. A 60° set square held up in view is enough to get close.
5. Take a second photo without moving the phone, and measure the angle between the two edges. Correct it by whatever the first photo showed.

- Both edges are fully visible at 0° and at 60° in the released model, along the axis, with the other joints at neutral. Other poses were not checked.
- **Expected error: 2.2° at worst, about 1.3° likely.** This assumes each edge end is read to 0.1 mm and the phone is within 5° of the axis. It has not been tried on a real hand.
- It shows the angle. **It does not stop the joint.** Nobody knows whether the unpowered motor holds still, so take the photo while holding the yoke.
- Do this before the back clip goes on. That clip covers the plate edge.

**To stop short by touch,** with the study's bend clip fitted at 65°: hold a 0.65 mm feeler leaf against its end face. The model gap there is 0.67 mm at 60°, 0.49 mm at 61.5° and 0.38 mm at 62.5°. This only repeats the clip's own setting error, it does not check zero.

The clip drawing also takes a 60° setting (`clip('bend', past=-4.13)`). It is free to 60° and meets the yoke at 60.9°. Its loads, covers and fitting path at that setting are not checked.

## Run

From `hands/hand20`. `SNAPSHOTS` holds `regrip158` and `cardbalance170`, `RELEASE` the 412-part export.

```sh
python -m engineering.overtravel.cmc_fit.travel SNAPSHOTS RELEASE --out engineering/overtravel/cmc_fit/travel.json --image view.png
python -m pytest engineering/overtravel/cmc_fit
```

[travel.json](travel.json) holds every number above, with the hashes of the pickup files.
