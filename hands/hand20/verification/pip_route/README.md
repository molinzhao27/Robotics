# PIP wire route study

An independent look for PIP wire routes that stay out of the Seam knit. Trial routes live in memory only.
`slim/wiring/routes.py`, the stored shapes, the profile and the glove are unchanged at `071fb48a`.
This is a calculation with a frictionless elastic wire. It says nothing about real wire life, assembly or
fitness for use, and all existing holds stay in place.

## Answer

**Partly solved by the route. The rest needs the cover to move.**

- One route per finger brings the knit left from -0.42 to about +0.25 mm in the neutral, open, rest and hero poses.
- In the personal and spread poses no flat PIP route can keep the full 0.40 mm of knit. The cover sits too close
  to the plane the wires are soldered in.

Knit left is the depth from the outer glove face to the wire jacket. 0.40 mm is untouched knit, zero is just
through. Lowest of the four fingers is shown, with the glove fitted from the `071fb48a` source.

| Pose | route172 | PIP175 | One shared route | Three alike, little its own | One route per finger |
|---|---:|---:|---:|---:|---:|
| neutral | -0.29 | -0.40 | 0.16 | 0.25 | 0.25 |
| open | -0.29 | -0.40 | 0.16 | 0.26 | 0.26 |
| rest | -0.42 | -0.58 | 0.05 | 0.21 | 0.25 |
| hero | -0.39 | -0.53 | 0.08 | 0.23 | 0.24 |
| personal | -0.54 | -0.64 | -0.15 | -0.15 | -0.15 |
| spread | -0.54 | -0.64 | -0.15 | -0.13 | -0.13 |

## Routes

`Route(exit, back, side, y, z, enter, slack, skew)`, set `own` in `candidates.json`:

| Finger | Route |
|---|---|
| index | -21.817, 3.921, -0.968, -1.468, -4.448, -41.425, 2.537, 1.754 |
| middle | -20.992, 4.095, -0.770, -2.562, -4.489, -37.889, 2.341, 1.739 |
| ring | -22.232, 4.101, -0.719, -2.146, -4.408, -41.679, 2.443, 1.730 |
| little | -22.939, 4.196, -0.474, -0.749, -4.268, -48.864, 2.588, 1.721 |

Compared with route172 the wires arrive about 20 to 30 degrees flatter and carry about 1.7 to 1.9 mm less slack.
That removes the sideways swing that pressed into the narrow back corner of the glove.
`routes.route(name)` already looks up a joint name before the joint type, so the values can go in as
`LAYOUT['index_pip']` and so on.

Set `two` needs only two layouts, one for index, middle and ring, and one for little. It is nearly as good.

## Checks of the per-finger routes

Released solver and stopping rule, 0 to 110 degrees in 8 degree steps, 87 nodes.

| Finger | Smallest radius | Foil margin | To MCP strip | To loose MCP wires | Closest solid |
|---|---:|---:|---:|---:|---:|
| index | 7.16 | 0.155 | 2.16 | 0.38 | 0.50 |
| middle | 7.21 | 0.154 | 2.30 | 0.38 | 0.50 |
| ring | 7.17 | 0.155 | 2.36 | 0.39 | 0.50 |
| little | 7.14 | 0.160 | 2.54 | 0.40 | 0.50 |

- The closest solid is the motor back the wires are soldered to. Next is the PIP cheek at 0.55 mm. These are exact
  CAD distances at 14 degree steps with 44 nodes, against that finger's own links and drives.
- The gap to the loose MCP wires is smaller than route172 (0.58 to 0.71 mm). It is the price of the flatter arrival
  and falls just short of the 0.40 mm running gap on three fingers. It occurs only at 110 degrees.
- **Staying flat.** The solver starts exactly flat, so it can report a flat shape that would really pop out towards
  the cover. `stability.py` tests for that. The first route found here looked good and failed: it popped out by
  about 1 mm. These routes are stable from 44 nodes up. A small push moves them 0.04 mm at most.
- **Cut errors.** With lengths alternately 0.10 mm long and short the wires still lift 0.37 to 0.41 mm at
  110 degrees and up to 0.25 mm at 100 degrees. route172 and PIP175 do the same. The little finger's radius drops to 5.82 mm, against
  6.79 mm for route172. The wires need matched lengths.

## What the cover has to give

`verify.py bound` slides four wires, one jacket apart, along every line a flat route must cross. The best knit
that can be left there does not depend on the route:

| Pose | index | middle | ring | little |
|---|---:|---:|---:|---:|
| neutral | 0.51 | 0.54 | 0.52 | 0.46 |
| rest | 0.50 | 0.54 | 0.51 | 0.50 |
| personal | 0.13 | 0.19 | 0.14 | 0.08 |
| spread | 0.13 | 0.19 | 0.14 | 0.11 |

With the per-finger routes, the outer face has to move out by this much to keep the full 0.40 mm, before any
running clearance:

| Pose | index | middle | ring | little |
|---|---:|---:|---:|---:|
| neutral, open, rest, hero (worst) | 0.15 | 0.11 | 0.14 | 0.16 |
| personal, spread (worst) | 0.49 | 0.39 | 0.48 | 0.55 |

The place is the rear face over the PIP joint, 10 to 14 mm from the PIP motor axis along the finger. In personal
and spread it is close to the middle of the rear face, 1 to 2 mm to the negative local Z side.
Even the older route168 goes through there by 0.05 to 0.14 mm, so this is not new with route172.

## Limits

- The search is local, from many starts. It shows good routes, not that a slightly better one cannot exist.
  With personal and spread included it settled at -0.08, +0.01, -0.07 and -0.15 mm for index, middle, ring and
  little, which is what the routes above already reach.
- The three pinch poses also go through, by 0.09 to 0.23 mm. The index and middle pinch gloves cross themselves near the thumb,
  so those numbers are only a hint. There is no glove for the fist, so nothing is claimed there.
- The glove does not react to the wire. Pearl, wires of other fingers and the exported CAD wires were not checked.
- Moving the wires closer to the bone between the motors would need something to hold them there. That was not
  modelled.

## Run

From `hands/hand20`. Gloves and solids go to `DIR`.

```
python -m verification.pip_route.skin --out DIR neutral rest hero open personal spread
python -m verification.pip_route.layout climb --out DIR --digits middle
python -m verification.pip_route.verify travel --set own --nodes 87 --out DIR
python -m verification.pip_route.verify glove --set own --out DIR
```

`results.json` holds the recorded numbers.
