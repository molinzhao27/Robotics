# R120 L8 assembly guide

Use the four sheets for the unpowered right hand. Pick A4 or US Letter on
the printer and choose 100% or actual size. Measure the 50 mm line before
using the full-size templates. Each PDF has the same 188 × 259 mm content
area, centred on its own paper size.

1. Sort the 23 printed pieces and the gauge. Mark the five tips on their
   plate. Compare hardware and tips with the full-size outlines.
2. Try the index hinge first. Check the small washer, locknut engagement,
   screw tail and free movement before assembling the other digits.
3. Fit the sculpted thumb tip to T3, seat T3 in T2’s inclined fork and
   join T1 at its square end. Follow the tilted palm pivot from below.
4. Install the split wrist and, if available, the cuff ring. The orange
   reference ring illustrates the fit and stays outside the kit count.

**Move the thumb first** with the fingers straight. Curl the fingers next.
**Stop at first touch** during either movement. Never force the viewer’s
Round OK pose or the archived fist. These are instructions for the passive
fit hand only. **Never use this sequence for motor control.**

## Make both PDFs

Start from [a complete 82-solid export](../../tools/passive_kit/README.md)
in `../kit`. Run these commands from `hand20` in the CAD environment with
ReportLab, PyMuPDF, Pillow, Shapely and fontTools. The checked-in Instrument
Sans font uses Brotli or the Node decoder.

```sh
python -m qualification.passive_guide.source --kit ../kit
python -m qualification.passive_guide.card --kit ../kit --out ../cards
HAND20_PASSIVE_KIT=../kit python -m pytest -q qualification/passive_guide/test_passive_guide.py
```

`card.json` records the frozen profile, skeleton, geometry, generator and
print hashes. The guide loads the real STEP assembly, checks the hashes,
counts the 15 washers separately, compares every print with its link frame
and verifies its hardware. A changed STL or layout should trigger a review.
Review the four-sheet proof after rendering. Tests measure the finished PDFs
for both paper sizes, including the full-size hardware, slots and tip outlines.
The figures use actual solids. Only the labelled templates and gauge on sheet
one are at full scale. Check the physical part and hardware before use.
