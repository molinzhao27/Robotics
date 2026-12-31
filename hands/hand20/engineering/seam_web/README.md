# Seam thumb web in the pinches (research)

The thumb web can follow the thumb into all four finger pinches without folding through itself or cutting into the motors, with no
extra panel and no slit. **The pinch poses still have to stay refused**, because the fingertips, some wires and two finger areas
have faults of their own that this web does not touch. Nothing in the production glove is changed.

![Before and after](before_after.png)

## Cause

- The current solver places each pose from scratch. Past about 27 degrees of thumb opposition its targets start out crossed: the palm
  skin lies outside the thumb while the thumb root runs through the palm frame.
- Each wall of the web is only pushed by the parts on its own side, so nothing can undo the crossing.
- There is room. The least gap between thumb and palm parts is 3.5 to 6.8 mm in these poses, two walls with air need about 1.9 mm.

## What was tried

| Candidate | Result |
|---|---|
| Other radii of the present web filler | no effect, 724 to 788 crossings in `pinch_little` |
| Small steps, each wall pushed off the nearest part | worse, the walls swap sides in the gap |
| **Small steps round one filled palm and thumb body (`web.py`)** | **clean in all four pinches** |
| Extra gusset, or a slit with a closure | not built. The shortest way over the skin grows by 12 to 28 %, `hero` already needs 16 %, so length alone does not call for one |

`web.py` starts from the accepted skin at 20 degrees, turns the finished thumb as one rigid piece and lets only the knit round its
root follow, 2.5 degrees at a time. Up to 27 degrees it returns the accepted skin unchanged.

## Measured

Base `071fb48a`, current solver -> new web. Crossings are triangle pairs on a sampled skin, a full wall is .60 mm.

| | pinch_index | pinch_middle | pinch_ring | pinch_little |
|---|---|---|---|---|
| Thumb opposition, degrees | 42.5 | 56.4 | 70.9 | 75.2 |
| Web crossings, outer wall | 254 -> **0** | 473 -> **0** | 556 -> **0** | 521 -> **0** |
| Web crossings, inner wall | 216 -> **0** | 433 -> **0** | 508 -> **0** | 510 -> **0** |
| Parts with under .1 mm of knit left | 8 -> 2 | 32 -> 2 | 30 -> 2 | 27 -> 2 |
| Stretch, 95 % of the patch is below | 2.01 -> 1.55 | 2.87 -> 1.67 | 3.48 -> 1.81 | 3.59 -> 1.90 |
| Stretch, worst spot | 7.2 -> 4.2 | 14.2 -> 4.5 | 16.3 -> 4.6 | 17.2 -> 4.8 |
| Least stretch over the shortest way | 1.12 | 1.19 | 1.26 | 1.28 |

- The glove is one valid, closed solid with a .555 mm mean wall in every pinch.
- At the web, the opposition, CMC and MCP motors, the opposition and CMC yokes and the palm seats all have a full wall in
  `pinch_little` (tested), and none of them is low in the other three. Away from the web a few parts have only .33 to .58 mm of
  knit over them, much as in `hero`: `palm_frame` and `little_spread_yoke` on the little side, `thumb_ip_blade`, and the far end of
  `thumb_mcp_yoke`. The lower ones are listed below.
- `neutral`, `open`, `rest`, `hero`, `personal` and `spread` are identical to the accepted skin (tested). Thumb past its MCP motor,
  fingertips and axes are unchanged. No contact exception was added.
- Swings to `pinch_index` and `pinch_little` stay clean on both walls at every other step.
- With `ad023ede` and `7613ce19` laid over the base, `pinch_index` and `pinch_little` give the same web result.

## Not solved, and why the poses stay refused

1. **Fingertips overlap.** Thumb skin sits in the finger skin by about .5 (index), .75 (middle), 1.95 (ring) and 1.8 mm (little). The
   parts there are 1.2 to 1.9 mm apart. It needs a wider pinch, a thinner tip or an agreed soft contact.
2. **Neighbouring fingers cross** in `pinch_index` and `pinch_ring`.
3. **Two tears in the STL that are not in the web.** The bent index finger in `pinch_index` on the base (none with the two overlays) and the root between ring and
   little in `pinch_little`. The second is there before the thumb moves.
4. **Wires**, in their solved shape for the pose: `loom_little_spread` is .02 to .05 mm outside the skin, `loom_thumb_ip` has .03 to
   .17 mm of knit left. The solver stores wire contacts only for the offered poses. `tap_thumb_ip` has .28 mm in three poses and
   `thumb_ip_pad` .01 mm in `pinch_little`.
5. **The 27 degree guard is a little loose.** With the finger angles of `rest` or `pinch_little` the current solver already crosses at
   27 degrees (42 and 40 pairs). `rest` itself, at 23.3, is clean. Custom poses close to the limit are not safe.

## Risks

- **Stretch is geometry, not a fabric test.** Spots of 4 to 5 times the neutral length remain. `hero` as accepted has 3.5. The lower
  bound says a better spread is possible, not that a real knit finds it.
- **The fold is tight,** about 1 to 3 mm wide between palm and thumb. Wear, bunching and pinching there are unknown.
- **The hand-over is not smooth.** At 27 degrees the skin jumps by up to 7.4 mm in the fold (95 % below 1.6). Harmless for still
  poses, visible in an animation.
- **The patch width matters.** A patch of 6 cage edges instead of 8 crumpled in `pinch_ring` and `pinch_little` during tuning. Other settings
  did not matter in `pinch_little`.
- `fist` and other deep custom poses were not tried.

## Before it could be used

Fix points 1 to 4, then call `web.fit` in `handcad.balanced.drape` above 27 degrees and keep the refusal for every pose that has not
passed the whole-glove crossing test. The solve takes about 15 s and needs the points of the mechanism, which the glove
build does not load today.

## Run

From `hands/hand20`. `DIR` keeps the tessellated mechanism and the wires, about 50 s per pose once they exist.

```sh
python -m engineering.seam_web.check --cache DIR --out OUT pinch_little                      # also --solver accepted
python -m engineering.seam_web.check --out OUT --join
python -m engineering.seam_web.picture --cache DIR --out OUT
HAND20_CACHE=DIR python -m pytest -q engineering/seam_web
```
