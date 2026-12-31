# Five full-length tips for the R120 L8 passive hand

Use [the 23-part hand builder](../../tools/passive_kit/README.md) for
the actual plate inputs. Keep all five tips upright, in this order from left
to right. Label them before removing the brims. They have no engraved names.

| Tip | Axle to nose, mm | Overall length, mm |
|---|---:|---:|
| Index | 28.110 | 34.160 |
| Middle | 29.687 | 35.737 |
| Ring | 27.607 | 33.657 |
| Little | 25.455 | 31.505 |
| Thumb | 28.396 | 34.446 |

The four finger profiles come from the verified Option C envelopes.
The thumb has a sculpted pad and 0.14 mm nail relief. At four pad witness
points, the mean unsigned distance to this rigid surface is 0.612 mm.
The previous capsule measured 1.315 mm. Both had the same axle-to-nose reach.
The selected full tip preserves the 6.05 mm tongue extension behind the
axle. The 2 mm shortening check is a dimensional regression control only.
Keep the earlier short set and capsule out of this hand.

## Check the fit

Use M3 × 18 socket screws with one 3.2 × 6 × 0.50 mm small washer under
each bend head, plus one DIN 985 M3 locknut. Test the index tip and I3 first
as shown in the [assembly guide](../passive_guide/README.md).

For manual posing, **move the thumb first** and curl the fingers next.
**Stop at first touch. Never use this sequence for motor control.**
The rigid fingers can catch the thumb before reaching the intended pose.
The old near-fist sequence hits the index. Even with the current thumb-first
approach, independent errors of up to 5° on each joint caused contact in
72 of 100 seeded samples. This deliberate stress test does not estimate
how often a person will make contact.

## Repeat the checks

Run these commands from `hand20`. The first writes a new report for comparison
with [the recorded verification](data/results.json).

```sh
python -m qualification.passive_tips.verify --out ../tips.json
python -m pytest -q qualification/passive_tips/test_passive_tips.py
```

The report checks all five reaches, four finger envelopes, distal hinges and
stops, M3 fasteners, sampled manual approaches, and the 0.20 mm first layer
followed by 0.16 mm layers. It uses the 23 printed parts including both wrist
halves. The separate physical kit audit includes all 59 fasteners. Only the
physical plate trial can establish actual PETG fit.
