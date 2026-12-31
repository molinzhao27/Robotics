# Study: how far the A Seam knit can close

Optional and experimental. Nothing here feeds a build, a print or the sewing pattern.
The released poses (neutral, rest, hero, open) and their defaults are not touched.

```sh
python gloves/balanced/study/deep_grip.py --at .719 --out OUT     # drape, part check, STLs, about 3 minutes
python -m pytest -q gloves/balanced/study/test_curl.py
```

`--at` is a position on the verified `rest>fist` path in `slim.reach`, never a blend of
two poses. At .719 all four fingers are fully closed and the thumb is held clear.

## What changed in the drape

- **Finger creases.** The palm side follows two lines joined by a 3.5 mm round. The
  released targets turn about the axle, so their rings pass each other in a sharp bend.
- **Thumb web.** The released support rod for the web is left out, the cloth creased over
  its edge. The webs are then pulled taut in small steps, held off by the real parts.

## Result

| | Released drape at .719 | Study drape at .719 |
|---|---|---|
| Self crossings, outer / inner face | 1931 / 2568 triangle pairs, up to 1.67 mm | none / none |
| Parts through the whole wall | not comparable, folded | 0 of 412 |
| Deepest part in the .60 mm wall | | .52 mm, thumb yoke |
| Air between fingers | | .22, .15, .25 mm (index to little) |

- The exported glove and nails have no exact crossings, folds or open edges in the strict
  `verification.surface_integrity` audit. The glove is a WARN for close layers, not a PASS.
- Crossing free at each of the 12 positions tried from .20 to .719. Use the released fit below that.
  Parts were checked against the final drape at .55 and .719 only.
- First crossing: .01 mm on the inner face at .735, both faces by .75. Beyond that the thumb
  folds onto the palm. At the full fist the thumb and middle finger parts are 1.54 mm
  apart, and two layers of knit take 1.20 of it.

## Length the cloth has to find

Lines drawn on the neutral glove from the cuff (Y 0) to the nail root, or to the pulp on
the palm side, measured again at .719.

| | Back, mm | Slides from the cuff | Held at the knuckle | Palm side, mm |
|---|---|---|---|---|
| Index | 172 to 216 | +25% | +43% | 182 to 134 |
| Middle | 181 to 229 | +27% | +42% | 192 to 139 |
| Ring | 169 to 214 | +27% | +41% | 179 to 127 |
| Little | 141 to 183 | +30% | +55% | 149 to 103 |
| Thumb | 105 to 129 | +22% | | |

These are averages along a line that stays put sideways. They are geometry, not a
fabric test, and friction makes the stretch over a knuckle higher.

## Assumptions

- Wrist rows as in this tree (exponents 2.70 and 2.65). With both at 3.1
  the drape at .719 is crossing free too, its parts were not checked again.
- Knit compression is assumed. No stretch limit is claimed for any fabric.
- Fingertip pads are not built here.
