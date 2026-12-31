# Middle-finger dressing form (cold bench aid)

A one-piece PETG form, 1:1, with the shape the glove has over the middle finger of the present hand (option C). Use it to try a white knit
sleeve, line up its seam and see how far the cloth stretches, before any electronics.

- **Cold and unpowered only.** Never heat-press Bemis 3415 (120 to 130 °C) on it. PETG softens at 69 to 78 °C. Bond hot tape off the form on metal or
  wood, or use room-temperature Sil-Poxy on parchment.
- **Checked by computer only.** Nothing has been printed, dressed or measured.
- **An older form of 115.49 mm height is for older fingertips.** Do not use it with this sleeve.

## Shape
A finger under the cloth is not an oval, because the motors make it nearly square at the joints. So the form copies the inner wall of the Seam glove
(`sections.json`, written by `sections.py`). Where motor corners or wires touch the cloth in the CAD, it is filled out until they are at least 0.15 mm
inside. Below the web, where the glove opens into the palm, it follows the first joint's motor and wires. The tip ends at Y 106.23, inside the glove.

## Print
`dressing_form_middle.stl`, standing on its base as exported, tip up. 0.4 mm nozzle, 0.16 to 0.20 mm layers, 3 walls, 15 % infill, no supports, no brim.
Sand a proud layer seam lightly. Slicing and printing have not been tried.

Notches in the base: +Y one notch is the back of the finger, -X two notches the side of the wires (toward the thumb), +X one notch the side toward the little finger.

## Measure first
Base 44.00 x 38.00 x 12.00 mm, total height 118.23 mm. Then compare the girths with a paper strip, just above each groove. Grooves are 0.25 mm deep, on
the back and palm faces only.

| Station | Y from first joint | Height over the bed | Width | Depth | Girth | Sleeve there, cut 5.5 % smaller |
|---|---:|---:|---:|---:|---:|---:|
| `S0_MCP` | 0.00 | 12.00 | 22.39 | 18.69 | 75.11 | 70.98 |
| `S1_WEB` | 14.50 | 26.50 | 23.06 | 21.00 | 74.15 | 70.08 |
| `S2_PIP` | 49.96 | 61.96 | 22.73 | 18.63 | 77.80 | 73.52 |
| `S3_DIP` | 77.30 | 89.30 | 22.67 | 18.55 | 77.38 | 73.12 |
| `S4_TIP_BASE` | 89.60 | 101.60 | 20.61 | 16.43 | 66.76 | 63.09 |
| `S5_HARD_APEX` | 104.99 | 116.99 | 7.47 | 3.85 | 18.39 | 17.37 |

All in mm. The sleeve is `middle_trial` from `qualification/knit`. Roll it on from the tip down to `S1_WEB`, seam on the two-notch side. Look for snags and
folds, and measure the doubled seam at `S2_PIP` and `S3_DIP`.

## Results
| Check, by `verify.py` | Result | Limit |
|---|---|---|
| Motors, bones, wires and tip core outside the form | 0 of 2,001 points, least cover 0.18 mm | none outside, 0.10 mm |
| A form cut off without the wire side | fails, 1.13 mm outside | must fail |
| Form past the outer wall of the glove | 0.13 mm | 0.25 mm |
| Girth of the form against the inner wall of the glove | within 0.81 % | 1 % |
| STEP against STL volume | 0.013 % | 0.5 % |
| Surface steeper than 45 degrees, above the base chamfer | 0.01 mm2 | next to none |

**Known clash in the hand itself.** The printed finger bone beside the last motor reaches 0.28 mm past the inner wall of the glove, though its motor is clear. The
form is filled out there, so the sleeve will not show this clash as a fault.

## Rebuild and check
From `hands/hand20`, one CPU:

```sh
python -m qualification.dressing_form.sections --glove-stl balanced_glove.stl     # only after a change of glove, motors or wires
python -m qualification.dressing_form.build --out OUT
python -m qualification.dressing_form.verify --dir OUT --glove-stl balanced_glove.stl
python -m pytest -q qualification/dressing_form
```

`balanced_glove.stl` is the neutral glove, SHA-256 `c6015973f71a…`. The checker fails if the sections were read from another one.
