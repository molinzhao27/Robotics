# Open skirt and drawcord for the wrist collar (held study)

**Not production.** No build imports this folder. The collar, palm, gloves and part counts are unchanged. Everything here is
nominal CAD and arithmetic: nothing has been sewn, printed, worn or pulled.

Seam only. **Pearl is not covered:** its lip is a closed ring that lies on the collar. No way on has been designed, and there is no room for tails.

## Answer
- **Skirt:** two separate strips, BACK and PALM. Both wrist openings end at Y 45.
- **Cord:** one 0.8 mm cord, cut to 285 mm. It stays **out** while the glove goes on and comes out before the glove comes off, so its length does
  not depend on the size of the hand.
- **Ends:** both leave through the palm's thumb-side key slot and pass the closed collar with 0.17 mm to spare in CAD.
- **Tails:** trimmed to 15 mm once tied, then laid back toward the arm. Tails that point at the fingers reach the thumb drive.
- The cord goes in after the glove is seated and **before** the collar. Afterward the groove is covered.
- No glue is undone and no electronics are touched. The two collar screws still need their 1.3 mm hex key.

`python -m qualification.cuff_release.retention.drawing --out sheet.png` draws the parts, the groove section and the thumb side.

## Sizes (palm world mm, +Y to the fingers, +Z back of the hand, thumb at -X)
| | |
|---|---|
| Cord, cut | 0.8 mm, 285 mm: 140 mm in the groove, 25 mm on to the knot, two 60 mm ends to thread and tie |
| Tails, trimmed | 15 mm, on the collar's outside at z -7.2 and -8.6, ending at Y -9 |
| Skirt | One layer, 0.25 mm. Cord on the palm side of the raw edge, zigzag over it and not through it |
| Needle rows | Y -3.2 and -2.0, both inside the 1.7 mm groove |
| Sewn edge | 1.35 mm in a 1.55 mm groove. The slot out of the groove is 0.55 mm |
| BACK strip ends | z +3.65 at the thumb, z +2 at the little finger |
| PALM strip ends | z -4.2 at the thumb, z -2 at the little finger. From Y 3 outward the thumb end is cut back to z -11 |
| Bond to the glove | Y 7 to 8, free height 10.1 mm |
| Flat knot | x -30.5 to -27, Y 4.2 to 7.4, z -10 to -6 |

Do not fold the edge into a tunnel: two layers with thread are about 0.8 mm and do not suit the 0.55 mm slot. A 1.0 mm cord passes with
0.075 mm in CAD and its sewn edge fills the groove completely, so it is not recommended.

## On and off
The steps are in the [collar's README](../README.md#on-and-off). There is one procedure for collar and cord. For the cord:

- **Threading is the step to try first.** Use a blunt needle on a sewn scrap. A separate pull thread left in **each** strip may help. Never run one
  thread through both strips while the glove goes on, it would close the loop again.
- The cord turns through about two full circles. Take up slack by hand all round, pulling the ends will not tighten the far side.

## What has to pass
`entry.py` moves a flat loop over the hard parts from beyond the fingertips to Y 28. It leaves out nails and wires and reads a few percent low.

| Hand | Level loop | Best fixed tilt |
|---|---|---|
| `rest` | 280 mm | 277 mm |
| rest, thumb swung 35 to 60 degrees across the palm | 267 to 269 mm | 264 to 265 mm |
| rest, thumb folded in 20 degrees at its base joint | 301 mm | 298 mm |
| donning139's mild tuck | 300 mm | 292 mm |
| `neutral`, thumb straight | 337 mm | 336 mm |

The separate donning159 study uses all 412 parts of the bare hand and finds 284.5 mm for `rest` and 337.5 mm for `neutral`, 293 and 348 mm with
3 % spare. **Plan for 300 mm.** Fingers already deep in their sleeves could make it less, nobody should count on that.

### Stretch, from the flat sewing pattern
`opening.py` measures every closed line of cloth on the flat BACK and PALM of the sewing pattern (revision 7, kit `3213521a2a`, openings `E2 = 72.9 mm` and `E3 = 62.4 mm`), so the pattern's own
ease is in it. Lines stay inside the cloth. 2.5 mm at the end of each opening counts as lost to its bar tack. **A gap does not stretch:** at a given
V the cloth alone brings the rest. An earlier version of this page counted the gap as if it stretched too, which was too kind.

Limits, taken from the sewing pattern and applied to the skirt's cord edge too: 15 % above the openings, 25 % anywhere at a V of 60 degrees.

| Openings end at | String | Closed line above | Glove / skirt at 60 degrees | at 70 | at 90 |
|---|---|---|---|---|---|
| Y 40 | 300 mm | 19.0 % | 30.3 / 39.9 % | 24.7 / 30.7 % | 19.0 / 14.0 % |
| **Y 45** | 300 mm | **14.8 %** | **24.3 / 32.8 %** | 18.0 / 22.6 % | 14.8 / 4.0 % |
| **Y 45, skirt in four strips** | 300 mm | **14.8 %** | **24.3 / 19.2 %** | 18.0 / 6.9 % | 14.8 / 0 % |
| Y 45 | 350 mm | 33.9 % | 53.4 / 66.6 % | 45.9 / 56.3 % | 34.8 / 37.7 % |
| Thumb E2 (72.9 mm), little finger Y 45 | 350 mm | 10.7 % | 31.3 / 41.0 % | 21.7 / 27.0 % | 12.9 / 1.6 % |
| The same, skirt in four strips | 350 mm | 10.7 % | 31.3 / 27.4 % | 21.7 / 11.4 % | 12.9 / 0 % |
| Thumb E2 (72.9 mm), little finger +10 mm, four strips | 350 mm | 9.7 % | 25.7 / 20.8 % | 15.4 / 3.8 % | 11.4 / 0 % |
| **As cut (E2 72.9 mm / E3 62.4 mm), four skirt strips** | 350 mm | **8.9 %** | **21.8 / 16.1 %** | 13.7 / 0 % | 10.4 / 0 % |

- **Use Y 45 minimum** for the relaxed hand. The glove's cloth is inside both limits (14.8 % closed, 24.3 % at 60 degrees). The skirt with two strips is not, unless both openings reach 67.6 degrees.
- **Four skirt strips** (one more slit from cord to bond line in the middle of BACK and of PALM) bring the skirt inside too. The price is four more
  channel ends to thread, a pull thread for each strip and a little less held edge. Holding has not been tested. `layout.py` still draws two strips.
- A gap at the hem says nothing about the cloth higher up.

These are lengths. Only a sewn sample shows whether the cloth and the seam ends take it.

### Straight hand
A second loop of **350 mm** would be needed for a hand that is unloaded, straight, and cannot safely be bent. **This glove does not reach it** at Y 45 at any V.
Revision 7 opens both wrist seams further (`E2` to Y 72.9 mm, `E3` to Y 62.4 mm; 321.5 mm closed line vs 321.7 mm from the pattern tool), which passes
both limits on paper for 350 mm **only with four skirt strips** (8.9 % closed, 21.8 / 16.1 % at 60 degrees). Off-hand prototype only; not sewn or worn.
Until a sewn sample is verified, the 350 mm string remains a check of the hand, not a proven way on. Do not force the hand into another position.

## Flaps, knot, tails and wires in one stack
Provisional, CAD only. Recomputed in `data/flap.json` on revision 7 (kit `3213521a2a`, which keeps the shifted thumb line toward BACK and BACK under PALM)
with the current Option C palm, `d2f6a8dfe4da8a88` wires and six Seam poses. `flap.py` puts the flap in as 0.5 mm of cloth, with the 0.25 mm skirt where
both lie on each other, and measures what is left to every part in all six poses, wires in the shape they have in each pose. Minus means the cloth is
squeezed or touches in rigid CAD. Millimetres left with the whole joint 1 mm toward BACK, as drawn, and 1 mm toward PALM:

| Flap | Side | 1 mm toward BACK | as drawn | 1 mm toward PALM |
|---|---|---|---|---|
| BACK under PALM, as cut | thumb | 0.64 tail | **0.38** tail | **0.02** thumb stator |
| | little finger | 0.59 palm | 0.18 palm | **-0.15** palm |
| BACK under PALM, 6.4 mm from Y 3.5 | thumb | 0.64 tail | **0.38** tail | **0.02** thumb stator |
| | little finger | 0.69 palm | 0.28 palm | **-0.12** palm |
| BACK under PALM, 6.0 mm from Y 3.5 | thumb | 0.64 tail | **0.38** tail | **0.13** thumb stator |
| | little finger | 0.81 palm | 0.49 palm | **0.07** palm |
| BACK under PALM, 5.5 mm from Y 3.5 | thumb | 0.64 tail | **0.38** tail | **0.20** tail |
| | little finger | 0.81 palm | 0.69 palm | **0.28** palm |
| Turned: PALM under BACK, as cut | thumb | 0.46 seat | **0.46** seat | **0.46** seat |
| | little finger | 0.97 collar | 1.15 palm | 1.15 palm |

- **BACK under PALM now clears the thumb across `-1 / 0 / +1 mm`** on revision 7 (0.38 mm as drawn to `tail_0`, 0.02 mm at `+1 mm` to `drive_thumb_opposition_stator`, rising to 0.13 mm with a 6.0 mm flap from Y 3.5).
- **Little-finger flap:** at `+1 mm` toward PALM, the as-cut / 6.4 mm flap touches `palm_frame` (-0.15 / -0.12 mm at Y 3.5..6.0 in `rest`); trimming to 6.0 mm clears (+0.07 mm), and 5.5 mm gives +0.28 mm.
- **Thumb seam (`Y 45..78`):** `one_layer_only` reaches `0.00 mm` at Y 50 against `thumb_cmc_yoke` in `hero` (rigid-CAD contact of the bare glove, which no lap can cure; real knit deflects). `lap_as_cut` at `+0 mm` is `-0.16 mm` at Y 50 (`rest`) and clears `Y 53..78` (`+0.15..+1.23 mm`), including the sewn zone above `E2 = 72.9 mm` (`+0.25 mm` at Y 72..78). Turning the lap over on the shifted thumb line puts it directly on `thumb_cmc_yoke` (`-0.50 mm` at Y 50, `-0.34 mm` at Y 53), so do **not** turn the lap on revision 7.
- **The earlier revision 4 wire-through-glove conflict at Y 56..66 is resolved** under the current `d2f6a8dfe4da8a88` wire bank (`+0.84..+1.23 mm` for `lap_as_cut` at Y 56..66).
- **A flap only covers a slit that is held closed.** The cloth is cut smaller than the hand, so an open slit pulls apart; closure/lacing must hold the edges together.
- **Knot and tails: the flap fits**, with 0.38 mm to a tail as drawn. Cord, cloth and thread are soft and vary by more. Look for a bulge on the sample.
- **Sewing the cord's channel over a 1.0 mm line is fine, if the line comes out again.** It leaves room for the cord and its joint to the pull thread,
  which must not be thicker than 1.0 mm. Pull the line out **before the glove goes on**. A 1.0 mm line fills the 1.55 mm groove completely and its
  ends would pass the collar by 0.075 mm. When the collar closes, only the 0.8 mm cord may be in the groove.

## When the gloves change
Give the finished `slim.build` folders. Nothing is edited by hand: girths, knot space, collar contact and stretch follow from the files.

    python -m qualification.cuff_release.retention.check --cache DIR --out qualification/cuff_release/retention/data/results.json \
        --export SEAM_NEUTRAL --export SEAM_HERO --export SEAM_OPEN --export SEAM_REST
    python -m qualification.cuff_release.retention.entry --cache DIR --out qualification/cuff_release/retention/data/entry.json
    python -m qualification.cuff_release.retention.opening --pattern SEWING_KIT --out qualification/cuff_release/retention/data/opening.json
    python -m qualification.cuff_release.retention.flap --cache DIR --pattern SEWING_KIT --out qualification/cuff_release/retention/data/flap.json

`flap` builds the six Seam poses itself, about six minutes. A folder with errors, or a file that does not match its manifest, is refused. `open` and `rest`
may be cover-only exports (19 parts); `check` pairs them with the full 412-part mechanism from `--cache`. The stored result uses the four Seam skins of
`final-seam232` (`slim/hero/open/rest` balanced) and sewing kit revision 7 (`3213521a2a`). Later cover updates should rerun the four commands above.

## Checked
`check.py` measures the real palm, collar and mechanism solids. `data/results.json` is its last result (`failures: []`, 412 mechanism parts).
- Cord ends past the closed collar: 0.175 mm to the palm, 0.220 mm to the collar, 0.296 mm between the ends.
- Collar closing over ends already in place: 0.222 mm or more at the steps tried.
- Knot space: 1.00 mm to the collar, 0.806 mm or more to the Seam knit in four poses (`neutral` 0.806, `open` 0.822, `rest` 2.056, `hero` 2.070),
  6.29 mm to moving parts in 12 poses.
- Trimmed tails: 0.170 mm to the palm, 0.782 mm or more to the knit in four poses, 8.73 mm to moving parts in 12 poses.
- Collar and glove: zero overlap (`volume_mm3 = 0`, `depth_mm = 0`) in all four exports (`gap_mm`: `rest` 0.128, `hero` 0.136, `neutral` 0.144, `open` 0.291).
- Controls: an end led straight forward and tails left pointing at the fingers are refused, and every refusal is tested.

## What is open
- **These gaps are smaller than sewing and print scatter.** Try the cord, zigzag and closed collar on the wrist stub first.
- **Holding force is unknown.** The planning estimate falls to about 4 to 8 N, from 6 to 11 N, because the edge is thinner and not held at
  the ends. The groove and collar must hold the glove. The knot only keeps the cord from going slack.
- The turned flaps are a proposal to the pattern's owner. How flaps close and stay closed is their work and not checked here.
- Knot size, cord stretch, seam strength and wear are unknown.
