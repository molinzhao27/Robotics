# Knit sleeves for the middle finger, and an old full-hand draft

Two single-finger sleeves, each on one sheet at 1:1 (A4 and Letter), with SVG and JSON. White stretch knit, right hand, present fingertips (option C).

| Sleeve | For | Files |
|---|---|---|
| **Form sleeve** | the printed dressing form in `qualification/dressing_form` | `middle_trial_c221_*` |
| **Passive sleeve** | the middle finger of the unpowered passive hand | `passive_middle/passive_middle_c221_*` |

**Do not swap them.** The form sleeve hangs loose on the passive finger, by 1 to 7 % along the shaft. The passive sleeve is 10 to 16 % too small on the
form. Neither is part of the full glove, which is in `qualification/seam_pattern`, and neither is for a powered finger.

**Nothing has been printed, cut, bonded or worn.** Measure the 100 x 50 mm box with a steel ruler both ways first.

## Make them
From `hands/hand20`:

```sh
python -m qualification.knit.cli --middle-only --passive-middle --out OUT --papers a4,letter --proofs
python -m qualification.knit.passive             # only after a change of the hand: measures the passive finger again
python -m pytest -q qualification/knit
```

`--papers none` writes SVG and JSON without the PDF packages. A test measures the passive finger again and fails if `passive_middle.json` is out of date.

## Where the shape comes from
- The form sleeve takes its widths from the dressing form, the passive sleeve from cuts through the parts of `slim/mockup`. Cloth spans a hollow, so those cuts
  bridge hollows of up to 6 mm to either side.
- Both are 5.5 % smaller round the finger and 3 % shorter along it. They run from the web (Y 14.5) to the tip.
- One tube with a 3 mm lap on the thumb side. The back of the finger is at a quarter of the width, the fold on the little-finger side, the pad at three quarters.
- Two lobes close the tip. The palm lobe is a little longer and is eased in. The closing line lies 0.5 mm toward the palm, which keeps the easing even.

## Results
Widths were read back from the SVG and PDF files and compared with the form STL and the passive parts, by the functions of `verification/knit_fit`.

| Check | Form sleeve | Passive sleeve |
|---|---|---|
| Stretch on its own shape, shaft | 5.8 % | 3 to 6 % |
| Stretch while rolled over the widest place of the shaft | 17 % | 12 % |
| Over a bare J1506 motor, 72.77 mm round | 10 % | not meant for one |
| Extra length eased in at the tip | 7.1 % | 6.8 % |
| Sharpest corner of the tip line | 9.9 degrees | 9.3 degrees |
| Joint notches off their place | 0.04 mm or less | 0.01 mm |
| PDF against SVG outline | 0.005 mm | 0.004 mm |
| Scale box in both PDFs | 100.0 x 50.0 mm | 100.0 x 50.0 mm |

- At Y 92.5 the passive finger has a hollow between two parts. The cloth bridges it, so there the sleeve is 11 % wider than the finger.
- Beside the passive middle finger only 1.9 mm is free to the index and 2.9 mm to the ring finger. Spread the fingers to pull the sleeve on.

## Limits
- The stretch is geometry, not force. Friction, wrinkles and bending are not covered.
- Fabric is not chosen. Check its stretch, its recovery and that it is at most 0.50 mm thick when squeezed, on scraps.
- Bemis 3415 is pressed at 120 to 130 °C on metal or wood only, **never on PETG**. Sil-Poxy is the cold choice. Peel strength is untested for both.
- Nail gauges and forms of `qualification/seam_nails` are for a glove off the hand only.

## Full-hand draft
Without `--middle-only` the tool also writes an older full-hand draft made from finger girths. It is kept for its edge checks and is not for cutting. The full glove
pattern is `qualification/seam_pattern`. `--update-legacy` still replaces the old files in `gloves/balanced/patterns` and was not used here.
