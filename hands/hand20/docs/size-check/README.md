# Right-hand size check

Four actual-size pages that let you compare your right hand with the HAND20 R120 L8 main design before buying or printing anything.

[A4](hand20-size-check-A4.pdf) · [US Letter](hand20-size-check-Letter.pdf)

Pick the file that matches your paper. Print at **100 %** or "actual size", with "fit to page" off. Measure both 100 mm bars on each page. If either is off by more than about 0.5 mm, fix the print setting and print again.

| Page | What to do | Hand position |
|---|---|---|
| 1 | Mark four fingertips and read their height above the wrist crease | Back of hand up, palm down, thumb left |
| 2 | Mark all five tips in the open-span pose | Back of hand up, palm down, thumb left |
| 3 | Compare straight, rest and fist curls by eye | Little-finger edge down, palm left |
| 4 | Compare widths, then write down your finger widths and thumb lengths | Ruler or calipers |

## What page 4 compares

All widths come from CAD models or photo estimates. No printed or built part has been measured. The passive pieces and the powered hand are different objects.

| Label on the page | What it is |
|---|---|
| YOU | A photo estimate of your bare middle finger, about ±0.9 mm |
| PASSIVE | The unpowered PETG pieces you pose by hand, from the R120 L8 passive print set with full-length tips |
| POWERED | The planned motor hand with its Plate covers, from the full R120 L8 neutral CAD export |
| GOAL | An early width goal for the powered hand. It is not a requirement |

| Widest width, mm | Passive joints | Passive tip | Powered joints | Powered tip |
|---|---:|---:|---:|---:|
| Fingers | 22.4 | 17.5 to 18.5 | 20.8 | 19.0 to 20.1 |
| Thumb | 22.4 | 17.0 | 20.8 | 18.6 |

The passive joints are wider than the powered ones. The passive finger and thumb tips are narrower than the powered Plate tips. The powered finger tips are wider than the early goal.

- **Joint width** is the widest slice of the whole digit within 6 mm of a bend. On the powered hand it includes motors, links, screws and covers. Wires are left out.
- **Tip width** is the widest slice of the end segment alone, from 35 % to 65 % of the way from the last bend to the skin tip. The joint housing that reaches into that span counts as joint width.
- **Thumb** tip width uses the same rule on its 28.4 mm end segment. Its joint width is taken at the end joint only.
- Optional short passive tips and the knit and shell covers are not shown.

## What the marks on pages 1 to 3 are

The sheets keep four kinds of number apart.

| Name | Where it comes from |
|---|---|
| Personal | A model of your right hand fitted from photos. Uncertain by several millimetres, with no caliper measurements behind it |
| Slim | The planned robot design, HAND20 R120 L8, as modelled in CAD. No part has been measured |
| Target | A design goal for how wide the covered Slim fingers may be |
| Yours | What you write in the blanks |

- Slim reaches 198.2 mm from the wrist crease to the middle tip, matching the Personal model built around 199 mm. Every straight tip is within 0.3 mm of Personal.
- Option C keeps that fingertip reach by a different split. Each finger knuckle sits 3.5 to 4.0 mm nearer the wrist and each end segment is longer by the same amount. The drawings show this as blue knuckle circles below the black crosses.
- Tip marks lie on each finger's centre line. The Slim fingertip cover ends level with them and its rounded nose sits about 4 mm toward the back of the hand. Page 3 draws that middle fingertip outline.
- The thumb sits below the finger plane in the model. A flat thumb cannot match it exactly. Its soft pad stops 2 mm short of the tip point and the back cover reaches it.
- The wrist crease is the model's zero. The model does not say which of several creases it means, so note the one you use.
- The open-span, rest and fist poses are named model poses. Fist has no Personal reference. Pinch poses are not verified on a physical hand and are not drawn.

A match on paper compares models. It does not show that a printed hand, cover or glove will fit.

## Sources and rebuilding

Tip positions come from [skeleton.json](../../config/skeleton.json) and the [Slim profile](../../slim/architecture/profile.json), and width goals from [the silhouette targets](../../engineering/silhouette/targets.json). Personal knuckle positions and the second thumb estimate come from [the architecture notes](../architecture.md). The four Personal finger widths come from an earlier photo study whose images and notes are not part of this release.

The CAD widths and the page 3 fingertip outline live in [widths.json](widths.json), written by `measure_widths.py` from exports of the same profile. It checks each powered mesh digest, transform, exported bound and bend axis, checks each passive part against its print set, and records which inputs it used. `check.py` stops when the geometry sources behind those numbers change.

When a new export gives the same numbers, `measure_widths.py` leaves `widths.json` and both PDFs as they are. It records the new export and source hashes in `widths.recheck.json`, which `check.py` then reads. The code on page 4 stays the same.

```sh
python3 measure_widths.py --robot EXPORT/manifest.json --passive MOCKUP --final   # needs NumPy and CadQuery
python3 make.py                                                                  # rewrite both PDFs
python3 check.py                                                                 # margins, bars, reach (needs pdftoppm)
python3 -m pytest test_size_check.py
```

`EXPORT` is the full neutral `mechanical` export of the powered hand. `MOCKUP` is the Option C unpowered print set written by [slim/mockup/export.py](../../slim/mockup/export.py), with its `manifest.json`, `stl/` and `step/assembled.step`. The set is rejected if it was built from other part sources. The `inputs.json` kept in the mockup folder is an older snapshot, so refresh a working copy with `frames.py` before exporting a new set.

Without `--final` the numbers are marked provisional on page 4. A provisional run may use a `mechanism` export plus a covers-only export, given as two `--robot` options.

The corner of every page shows a short code for the data used. Page 4 shows a second code for the widths. Rebuild after the profile or skeleton changes.
