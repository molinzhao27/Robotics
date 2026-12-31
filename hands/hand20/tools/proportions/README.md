# HAND20 proportions

Measures real finger proportions from a finished export and draws them beside a Personal hand reference at true size. It judges shape only, not fit, strength or comfort.

Run from `hands/hand20`, one core:

```bash
export PYTHONPATH=.
python -m tools.proportions measure Plate EXPORT/manifest.json OUT                       # one hand, under a minute
python -m tools.proportions measure Pearl EXPORT/manifest.json OUT --hardware BARE/manifest.json
python -m tools.proportions measure Contour contour_glove_neutral_combined.glb OUT
python -m tools.proportions sheet OUT --tag p58 --personal personal.json --order Contour Plate Pearl
python -m pytest tools/proportions                                                       # made-up hands, about 5 s
```

`--hardware` puts the bare hand inside an export that holds only the skin. Neutral pose only. `sheet` accepts up to four covered hands and any number of bare ones. It writes `TAG.html`, `TAG_numbers.json` and each sheet as SVG, PDF and PNG.

| Sheet | Shows |
|---|---|
| One per hand | Front and side outline of the mesh, 1:1 on A3, with a millimetre scale and the Personal landmarks |
| `taper` | Width and depth along each digit, the pad table, and what fixes the pad width |
| `fingertips` | Side line and breadth at 3:1 against the approved fingertip line |
| `joints` | Joint and tip positions of each model against Personal, with offsets |

## How it measures
- Width runs along the hinge axis, depth from palm to back. Cuts are square to the bone.
- Each cut is read as closed loops. A loop that takes in a neighbour or the palm is marked as joined and gives no width. This is why one-piece gloves read correctly here, while `engineering/silhouette` splits them by nearest bone and can lend one finger another's skin.
- **Pad width** is the widest cut from 35 to 65 % of the last bone, as in [the silhouette targets](../../engineering/silhouette/targets.json). Places are fixed on the joint model, so a longer or shorter tip does not move them.
- **Hard** in the pad table is the smallest outline with no hollow that clears the hard parts, which is what a stretched knit does. It counts sideways reach only. Corners can need more room.
- The approved line is the Panel A curve in `contour/tip/curves.py`, scaled to each finger's length.

## What it refuses
An export is measured only if its mesh sits where the joint model says. Fingertip ends must agree within 0.5 mm, sideways place and height within 0.6 mm, turn within 0.35 degrees. A Slim manifest must also match the current profile, list no errors and have mesh files that match their hashes and bounds. Wrong units, a 0.5 % size error, a 1 mm shift, a mirrored hand and a bent pose are all covered by tests.

## Personal reference
Pass a `personal-hand-reference/1` file with `--personal`. It is never stored here, and only named numbers are read from it. Its landmarks and widths are photo estimates. It has no outline and only one finger depth, so the sheets draw landmarks and width bars and nothing more. The place of the pad width was not recorded, so the sheets put it mid-pad.
