# `contour.glove`: fitted white knit cover for the 399-part Contour hand

One continuous knit skin with an open wrist and five separate satin nail plates, shaped around the real parts with the revised fingertip fork.
Fingertips follow the approved Panel A line, scaled along each finger only. The little finger uses the same pure line, with no palmar bulge.

## Commands (run from `hands/hand20`, CPU, one thread)
```bash
python -m contour.glove.export <contour_fork_revision_POSE.glb> POSE OUT          # cover-only and combined GLB, STL, registration JSON
python -m contour.glove.verify OUT/glb/contour_glove_POSE_combined.glb POSE --hand <contour_fork_revision_POSE.glb> --json OUT/check_POSE.json
python -m contour.glove.crossing OUT/stl/*.stl OUT/glb/*.glb [--all] [--json FILE]    # exact self-crossing check, any mesh, exit 1 on a hit
python -m contour.glove.proof  OUT/glb/contour_glove_POSE_combined.glb POSE OUT/proof
python -m contour.glove.step   OUT neutral graceful                               # nail plates as exact B-rep
python -m contour.glove.fit    <neutral.glb> [other poses.glb]                    # refit config/shape.json to new hardware
python -m pytest contour/glove/test_glove.py
```

## Registration
- Same frame as the 399-part GLBs: glTF Y-up metres. Contour mm is `X = 1000x, Y = -1000z, Z = 1000y`. No offset, rotation or scale is needed.
- Added nodes: `contour_cover_shell` and `contour_nail_{index,middle,ring,little,thumb}`, with identity transforms. Materials: `contour_white_knit`, `contour_satin_nail`.
- The combined file keeps all 399 original nodes, meshes and materials unchanged. The cover-only file can be loaded beside any matching pose.
- Each pose has its own cover mesh. Load the one with the same pose name. These are not morph targets: vertex counts differ.

## Measured on the reimported files
| | neutral | graceful | rest |
|---|---|---|---|
| Skin to approved black line, worst finger (from 7 mm past DIP to the tip) | 0.023 mm | 0.052 mm | 0.025 mm |
| Nail to approved line (+0.14 mm), worst finger | 0.032 mm | 0.032 mm | 0.032 mm |
| Smallest gap, cover to any hard part | 0.037 mm | 0.040 mm | 0.027 mm |
| Thinnest knit wall, median | 0.27, 0.50 mm | 0.27, 0.50 mm | 0.26, 0.50 mm |
| Facets that cross, any depth | 0 | 0 | 0 |

- Every shell and nail is closed, 2-manifold, one body, genus 0, with no zero-area facet. Nails do not overlap the knit.
- Gaps come from all part vertices plus about one point per 0.2 mm2, so they are dense samples, not an exact solid-to-solid distance.
- Controls: raising the hand 1 mm inside the cover, the target line 0.5 mm, or pushing one corner through the knit is rejected. That last mesh still passes the closed, 2-manifold and genus checks, so only the crossing test sees it.
- Nine facet pairs per pose meet at 175 to 178 degrees. All sit in the thin wedge around the nail recess, not in the webs, and none cross.

## Design
- `sections.py`: superellipse sections along each finger. The last bone is Panel A itself, refitted smoothly.
- `field.py`: joins sections into one surface per pose. Joints turn as true arcs on the back and fold softly on the palm side.
- Closed fingers are parted by a 0.6 mm gap with a rounded floor. A gap that faded to nothing used to end in a crease thinner than a mesh cell, where the two walls crossed by up to 0.037 mm.
- `surface.py`: marching cubes, then every corner is pulled onto the field. `untangle` backs off the few corners whose pull would cross or fold the surface.
- `crossing.py`: finds facets that pass through each other, decided in rational arithmetic with no depth cut-off.
- `fit.py`: finds the smoothest sections that clear the hardware. `config/shape.json` holds the result.
- `nails.py`, `cover.py`: inset nail plates (0.45 mm thick, 0.14 mm proud) and the 0.50 mm knit wall.

## Proportions (neutral, mm)
| | First version | Now | Limit |
|---|---|---|---|
| Wrist at the crease, width | 81.3 | 73.3 | hard parts are 66.5 wide with square corners |
| Index PIP depth | 24.8 | 22.5 | hard parts 18.4 |
| Little width at 35, 50, 65 % of the last bone | 19.3, 18.4, 16.9 | 18.1, 17.1, 15.5 | hard parts up to 15.0 |
| Index, middle, ring width at 65 % | 16.4, 16.8, 16.2 | unchanged | |

The palm narrows to the wrist in one sweep. Below the crease the width is under 68 mm.

## Limits
- **Geometry only.** Knit stretch, seams, donning, wrinkling, grip, wear and motion between poses are not modelled or tested. Nothing has been made.
- Nominal gaps under 0.1 mm (little tension screw, thumb pad) mean the knit rests on the part in practice.
- Knit is thinned to 0.34 mm where two fingers press together, and to about 0.30 mm under the nails. Both are assumptions about compression.
- `fist` and `pinch_index` are not supplied. Skin touches skin there and this one-piece surface fuses at the contact.
- Skin closer than 7 mm to a bent DIP joint leaves the straight-finger line, because the joint folds.
- The hard thumb pad and motors keep the thumb broad, 25 mm across.
- No STEP exists for the knit: it is a blended field, and a mesh wrapped as STEP would be misleading. Nail STEPs are exact B-rep but have a sharp rim where the mesh rim is rounded.
- The nail bridges the 3.3 mm fork-screw pocket. Reaching that screw means removing the nail and cover.
