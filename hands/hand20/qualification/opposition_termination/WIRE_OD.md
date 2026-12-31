# Would thinner wire make room at the thumb opposition crossing?

**Trial only. No wire is chosen, and every wiring and safety hold stays.** Nothing was built or measured. Only the four wires that cross thumb opposition change. The full 0.50 mm solder disc, motors, seats and brace are as in the hand CAD, with no flat walls.

Positions are mm behind the motor centre, to the outside of the wire. Solder face 10.05. Design plane 10.85. End of the rear zone 11.25, which is the 1.20 limit above the solder face. "Reserved travel" is −17.5 to 77.5°, full travel is −20 to 85°.

## Answer

* **The 11.25 zone end: yes.** With the trial route (`back` 0.50) and nothing else changed, 0.406, 0.45 and 0.50 mm wire all stay inside by at least 0.14 over the full travel. The 0.63 wire is over by 0.11.
* **The strict 10.85 plane: not in a way to rely on.** A new route reaches it only with exactly 0.406 mm wire and only over the reserved travel. The margin is 0.007 with the finest model. At 0.45 mm it is over by 0.06. Over the full travel it is over by 0.12.
* **Thumb CMC: no.** Thinner wire does not fix that crossing.

The 0.406 mm is a catalogue nominal without a published tolerance, so 0.45 and 0.50 are the honest cases to plan with.

## Same route, only the wire changes

`back` 0.50, slack 4.00. 87 points per wire, every 2.5°, there and back, leftover force below 1e-6, one shape both ways within 0.002.

| Wire | Fixed motor, full travel | Moving side, full travel | Room to 11.25 | Fixed / moving, reserved | Smallest radius | Radius / diameter |
|---|---:|---:|---:|---:|---:|---:|
| 0.63 control | 11.361 at 85° | 11.143 at 70° | **−0.111** | 11.222 / 11.143 | 6.14 | 9.7 |
| 0.50 | 11.110 at 85° | 11.099 at 70° | 0.140 | 11.067 / 11.099 | 6.16 | 12.3 |
| 0.45 | 11.022 at 35° | 11.086 at 70° | 0.164 | 11.022 / 11.086 | 6.19 | 13.7 |
| 0.406 | 10.982 at 35° | 11.076 at 70° | 0.174 | 10.982 / 11.076 | 6.20 | 15.3 |

* **The moving side now sets the limit** and hardly depends on the wire. The earlier estimate of 0.88 above the solder for 0.406 wire looked only at the fixed motor. The solved figure is 1.03.
* Cutting 0.1 too long moves the 0.406 case out to 11.149, which leaves 0.10 to 11.25. 0.1 too short brings it to 11.001. The other diameters were not tried with a cutting error.
* With 131 points at the four critical angles the outermost value is 11.080. The smallest radius falls to 5.77 at 85° and is not settled. It sits at the fixed clamp.
* The thinner wire does not curve more gently. It is only thinner for the same curve.

## A route made for the thin wire

`Route(6.02, 1.78, -0.04, -3.92, 4.78, -74.69, 4.06, -0.02)`. The end position on the moving motor is unchanged, both rows stay on the solder disc and clear of the rows beside them.

| 0.406 mm wire | Fixed | Moving | Radius | Brace gap |
|---|---:|---:|---:|---:|
| reserved, 87 points, full sweep | 10.835 at 77.5° | 10.639 | 6.77 | 1.65 |
| reserved, 131 points at 77.5° | **10.843** | 10.647 | 8.32 | 1.65 |
| reserved, cut 0.1 long / short | 10.827 / 10.844 | 10.689 / 10.593 | 7.15 / 5.94 | 1.65 |
| full travel, 131 points at 85° | **10.974** | 10.690 | 5.60 | 0.67 |

| Other wire on this route, 87 points, critical angles | Reserved | Full |
|---|---:|---:|
| 0.45 | 10.907 | 11.048 |
| 0.50 | 11.010 | 11.145 |
| 0.63 | 11.264 | 11.381 |

* The full-travel case has a tighter bend at 85°: 5.57, or 4.80 if cut 0.1 short.
* It does not help the 0.63 wire, which goes over 11.25 even in the reserved travel.
* The value at 77.5° still grew with finer points: 10.779, 10.835, 10.843. Allow for that.
* The best full-travel search that kept 0.6 to the brace reached 10.89 with 44 points. This was a small local search over five settings, so another route may exist.
* Two tempting routes were rejected. One touched the brace at 85°. The other has **two resting shapes** at 77.5°, 10.72 and 11.02, so a wire could settle in either.

## Contact and ends

* **Rim.** The wire rests on the edge of the solder disc in every case. Between points the model sinks into it by up to 0.06 at 87 points and 0.03 at 131, and that is not counted as clearance. The gap to bare motor metal stays 0.42 or more.
* **Between wires.** At the clamps the jackets are 0.34 apart at 0.406, 0.30 at 0.45, 0.25 at 0.50 and 0.12 at 0.63. In the free span they still touch.
* **Terminals.** Still 8 contacts per motor with unknown form and height. The thin wire leaves more room between neighbours but does not remove the fan-out flex or its layers.
* The clamp slots are cut for 0.63 wire. Thinner wire needs its own slots, or it is not held.

## CMC crossing, present route

| Wire, 87 points | −15° fixed / moving | 0° | 65° | Radius at 65° |
|---|---:|---:|---:|---:|
| 0.63 | 11.741 / **12.357** | **12.171** / 11.576 | 11.897 / 11.308 | 6.04 |
| 0.406 | 11.332 / **12.355** | **11.970** / 11.230 | 11.359 / 10.693 | 6.01 |

The fixed side gains 0.2 to 0.5 and is still far over. The moving side does not change at −15°. The bend is as tight as before. CMC needs a new route or more room. No CMC route search was done. The 44-point sweeps behind this include poses with leftover force up to 5e-4, and the poses in the table are converged.

## What it costs

| | 0.63 control | 0.50 | 0.406 |
|---|---|---|---|
| Meets 11.25, full travel | no | yes | yes |
| Meets 10.85 | no | no | on paper only, new route and reserved travel |
| Conductor in the wire report | 28 AWG | 30 AWG, made to order | 32 AWG, 0.05 mm class bare strands |
| Resistance at 20 °C | 0.238 Ω/m | about 0.37 | about 0.56 |
| Main worry | no room | not a stock wire | fragile strands, solder creeping past the clamp, no diameter tolerance |

Electrical figures are from the wire report, not checked here. The reserved travel is a software cap. It does not hold an unpowered thumb, so the full-travel figures stay the ones that count.

**Jig:** nothing was changed. Any of these needs new clamp slots, and `back` 0.50 already needs a new fixed post and cutting board. The thin-wire route also turns the moving row by 7° and needs a new moving post.

## Suggestion

Aim for 11.25, not 10.85. Keep `back` 0.50 and look for a wire that *measures* 0.50 or less. Measure the spool first and solve again at that diameter. Leave the CMC crossing as a separate problem.

## Run it again

```sh
python -m qualification.opposition_termination.wire_od --out DIR --od 0.406 --nodes 44      # repeat until done, then --nodes 87
python -m qualification.opposition_termination.wire_od --out DIR --report
python -m qualification.opposition_termination.center --out DIR --od 0.406 --aim reserved   # the route search
```

The wire model has no friction, twist, curl or gravity, and says nothing about flex life or current.
