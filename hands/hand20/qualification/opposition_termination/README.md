# Would a thinner solder joint make room for the opposition wires?

**Trial only. Production still uses 0.50 mm, and every wiring and safety hold stays.** Nothing here was built or measured. No real motor has been seen, so the solder joint is an assumption at every height.

All positions are mm behind the motor centre, to the outside of the 0.63 mm wire. Bare motor back 9.55. Design plane 10.85 (`OUTER_X`). End of the rear zone 11.25.

## Answer

* **Design plane 10.85: not met** at any height tried, 0.30 included. No imaginary wall was used and no metal was moved.
* **0.38: not enough.** It ends 0.004 to 0.012 inside the 11.25 zone. That is smaller than the solver error and far smaller than anything the jig can measure.
* **0.30: inside 11.25 by 0.08 on paper.** I would not adopt it without a real motor and a real sample joint, because the layers below hardly fit.
* Thinning the joint does almost exactly what subtraction predicts. The full solve gives back 0.115 of the 0.12, and 0.194 of the 0.20.

## Solved shapes

Route with `back` 0.50 and slack 4.00. 87 points per wire, every 2.5° from −20 to 85°, there and back, leftover force below 1e-6. Same shape both ways within 0.005.

| Joint height | Furthest out, fixed motor | Furthest out, moving side | Angles over 10.85, fixed / moving (of 43) | Over 11.25 | Smallest radius |
|---|---:|---:|---:|---|---:|
| 0.50 today | 11.361 at 85° | 11.143 at 70° | 43 / 20 | −20, 82.5, 85° | 6.14 |
| 0.38 | 11.246 at 85° | 11.038 at 67.5° | 43 / 17 | none, no margin | 6.26 |
| 0.30 | 11.167 at 85° | 10.968 at 67.5° | 42 / 16 | none | 6.34 |

* With 131 points at −20 and 85°, the outermost values are 11.328, 11.238 and 11.167. The smallest radius falls to 5.78, 5.93 and 6.03 at −20°, at the clamp, and is not settled yet.
* The route with `back` 3.93 stays further out: 11.439, 11.340 and 11.272 at −20° with 87 points. All three are over 11.25.
* The fixed excess is over the motor's own back. The moving excess is about 15 mm from that motor's axis. The reserved zone in the CAD has a 7 mm radius, so out there only real clearance counts. The brace gap stays 0.85 to 0.89. No other metal was checked here.
* The gap from wire to bare motor metal falls from 0.44 to 0.33 and 0.25. The hand's own rule for rigid moving gaps is 0.40.
* A screen of 13 other settings at 0.30 (slack, exit, entry, start point) found none under 10.85. The nearest reached 10.99, with a 3.4 radius and an unfinished solve. This is a small screen, not proof that no route exists.

### The full disc is part of the problem

The CAD joint is a solid disc over nearly the whole motor back. The wire levers over its edge. Solved again with the thickness only under the wire clamp and bare motor elsewhere:

| Under the clamp | Fixed motor | Moving side | Smallest gap to bare motor |
|---|---:|---:|---:|
| 0.50 | 11.186 at 35° | 11.397 at 80° | touches |
| 0.30 | 11.021 at 35° | 11.139 at 72.5° | touches |

So a 0.50 joint that is thin toward the exit rim helps the fixed side about as much as a 0.30 disc does. The price is a wire rubbing on the motor edge and a moving side 0.17 to 0.25 further out. Still over 10.85.

## Is a thinner joint believable?

What is known: the catalogue shows **8 contacts per motor, two rows of four**. The second row repeats the same four signals in reverse order. Pads, pins or plug, height and pass-through are **not** published. The CAD guesses flush 1.0 mm pads, 2.0 apart (6.0 across a row), rows 10.6 apart.

The wire rows are 0.75 apart, 8 wires per motor. On both motors, one row covers the pad at (−3, +5.3), and the other pads are up to 9 mm from the wires. The wires cannot go straight onto the pads. A small fan-out flex is needed, probably with two copper layers because the signals cross.

| Layer over the pad | Thin | Thick |
|---|---:|---:|
| solder between pad and flex | 0.05 | 0.10 |
| flex with cover, two copper layers | 0.12 | 0.20 |
| insulation over the joint | 0.05 | 0.10 |
| **Total** | **0.22** | **0.40** |

**These thicknesses are my estimates, not supplier data.** 0.50 leaves 0.10 even at the thick end. 0.38 fails at the thick end. 0.30 needs near the thinnest of everything and leaves 0.08 for uneven solder, tilt and glue. If the contacts are pins or a plug, all three fail.

The bared wire end is not the obstacle. It has to drop from the wire's centre to the flex within the 1.2 mm solder strip, and a thinner joint makes that drop smaller.

## What would change

**Hand:** the height is written twice, in the profile (`termination`) and in `slim/electronics.py` (`FOIL`). Both must change together, which changes the frozen profile hash. The stored wire shapes also become stale, so all 15 moving crossings need a new solve.

**Jig:** nothing was changed. The present jig is right only for 0.50 and `back` 3.93.

| Item | 0.38 | 0.30 |
|---|---|---|
| Both post tops, clamps and caps | 0.12 lower | 0.20 lower |
| First step of the height stairs, the 11.25 limit | 1.32 above the post, not 1.20 | 1.40 |
| Free wire lengths, `back` 0.50 | 31.88, 31.73, 31.99, 32.81 | 31.80, 31.66, 31.91, 32.74 |
| Cutting board, 6.4 longer | 38.28, 38.13, 38.39, 39.21 | 38.20, 38.06, 38.31, 39.14 |

At 0.50 with `back` 0.50 the free lengths are 31.99, 31.85, 32.10 and 32.92. The change of `back` alone needs a new fixed post and cutting board. `jig.variant()` takes a route but not a height, so do not use it for these heights. One option is posts made for 0.30 with 0.08 and 0.20 shims. Not drawn.

Thinner wire instead of a thinner joint: see [WIRE_OD.md](WIRE_OD.md).

## Next step

Keep 0.50. Inspect one real, unpowered motor first (contact type, height, position). Then make one sample joint and measure the whole stack. If it is 0.30 or less with insulation, solve again with its true outline. Otherwise the choices are thinner wire, a slightly deeper rear zone, or a joint that is thin toward the exit edge.

## Run it again

One case at a time. It stops after `--seconds` and carries on when repeated. Run the `n44` case before its `n87`.

```sh
python -m qualification.opposition_termination.study --out DIR --case back050_t30_n44
python -m qualification.opposition_termination.study --out DIR --report
```

Names: route `candidate` or `back050`, height `t50`, `t38`, `t30` (add `bare` for solder only under the clamp), points `n44` or `n87`. The wire model has no friction, twist, curl or gravity, and says nothing about flex life.
