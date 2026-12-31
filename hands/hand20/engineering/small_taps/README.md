# Small taps on the Slim links

**BUILD HOLD. These are proposed manufacturing allowances, not a release.** They come from nominal CAD and published tool data. Nothing has been cut, coated or gauged, and the CAD is unchanged.

**Result: the walls work, but a 3.30 ±0.10 drill depth is too shallow for the 1.5P tap.** The tap needs 3.475 under a published one-pitch clearance rule, and more if its nose has a centre point. Use **3.50 to 4.10**. The deeper hole does not thin the wall. A long-reach thread mill can still use 3.20 to 3.40.

![Sections](sections.png)

All lengths are in mm.

## Notes for the drawing

Mark each one **PROPOSED, CONFIRM WITH ACTUAL TOOL**.

1. **H20S-FG03, blind cheek taps:** `2x M1.6x0.35-6H, FULL THREAD 2.60 MIN. DRILL Ø1.25-1.30, FULL Ø DEPTH 3.50-4.10, POINT EXTRA.`
2. **Tool check:** `DRILL DEPTH TO CLEAR FULL THREAD + TAP CHAMFER + ANY EXTERNAL CENTRE BY ONE PITCH (0.35). SHOP TO STATE TAP CHAMFER AND END FORM.`
3. **Thread mill option:** `SINGLE-FORM THREAD MILL, THREAD REACH 2.60 MIN: DRILL FULL Ø DEPTH 3.20-3.40.`
4. **Little PIP only:** `TAP AXIS TO DISTAL FACE 0.958 ±0.05. TAP BEFORE FINISHING DISTAL FACE. NO SLIVER OR RAISED BURR. REPORT ANY OPENING.`
5. **Little DIP tongue:** `2x M1.6x0.35-6H THRU. DRILL Ø1.25-1.30. TAP BEFORE CUTTING BEVELS. DORSAL CSK Ø2.00 MAX. PALMAR EXIT DEBURR 0.10 MAX, NO CSK.`
6. **H20S-TB02, thumb blade:** `2x M2x0.4-6H THRU. DRILL Ø1.60-1.65. DORSAL CHAMFER 0.20 MAX. PALMAR EXIT DEBURR 0.10 MAX, NO CSK.`
7. **7075 finish order:** `DRILL, TAP, DEBURR, INSPECT, MASK THREADS, ANODISE, UNMASK, GAUGE 6H.`
8. **H20S-FG02 note 05, 7075 parts:** `BLIND HOLES IN 7075: 1.5P SPIRAL-FLUTE CUTTING TAP (YAMAWA SP OR EQUAL). NO FORM TAPS.` Drop "OSG OTT".
9. **H20S-FG02 note 05, H900 links:** `BLIND HOLES IN 17-4PH: CUTTING TAP RATED FOR ACTUAL HARDNESS, SHOP TO PROPOSE. NO FORM TAPS.`

Notes 1 to 3 suit all 16 blind cheek taps. At 4.10 deep, every hole still has at least 4.95 of metal ahead of the drill point.

## Thread limits, class 6H

| | M1.6x0.35 | M2x0.4 |
| --- | ---: | ---: |
| Minor diameter | 1.221 to 1.321 | 1.567 to 1.679 |
| Pitch diameter | 1.373 to 1.458 | 1.740 to 1.830 |
| Major diameter, least | 1.600 | 2.000 |
| Major diameter, tool-design reference | 1.736 | 2.148 |
| Hole size for this tap | 1.25 to 1.30 | 1.60 to 1.65 |

The limits come from an ASME B1.13M chart [[T1]](https://amesweb.info/Screws/metric-internal-thread-dimensions-chart.aspx). Yamawa's data confirms the M1.6 basic sizes and its 0.085 pitch tolerance [[Y2]](https://www.yamawa.eu/files/Yamawa_European_Catalogue_YEU23.pdf). The governing ISO 965-2 table is paywalled and was not read [[T2]](https://www.iso.org/standard/87890.html). The standard sets no working maximum for the major diameter, so the wall is checked at several thread roots below.

## How deep to drill

Full thread is 2.60 and a 1.5P chamfer adds 0.525, so the tap front stops at 3.125.

| Tool | Least full-diameter depth | At 3.30 ±0.10 |
| --- | ---: | --- |
| Flat-ended tap, one pitch clear [[D1]](https://cdn.mscdirect.com//global/media/pdf/product/kmt-tech-tips-chamfer.pdf) | 3.475 | Short, even at 3.40 |
| Tap with 0.80 centre, 118° drill | 3.90 | Hits the bottom |
| Tap with 0.80 centre, 140° drill | 4.05 | Hits the bottom |
| Chamfer, one pitch and 1 mm [[D2]](http://media.whydevelop.com/t/www.tapmatic.com/uploads/files/Tapping_Questions_HB.pdf) | 4.475 | Short |
| Single-form thread mill, 0.46 flute [[M1]](https://cdn.hoffmann-group.com/dsh/en-GB/dsh_en-gb_3409908.pdf) | 3.06 | Fits, 0.14 or more spare |

- **External centre:** small taps often keep one, about half the major diameter long [[D3]](https://www.ctemag.com/news/articles/tapping-deep-hole). That gives the 0.80 assumed here. Yamawa does not say whether this tap has one.
- **The strictest rule [[D2]](http://media.whydevelop.com/t/www.tapmatic.com/uploads/files/Tapping_Questions_HB.pdf) asks for more than 4.10.** The CAD check is clear to 4.50, but go past 4.10 only if the shop asks and the owner agrees.

## Wall on `little_pip_link`

| Cut | Wall to the distal face | With the tap 0.08 closer |
| --- | ---: | ---: |
| Drill Ø1.30, any depth to 4.50 | 0.308 | 0.228 |
| CAD cylinder Ø1.60 | 0.158 | 0.078 |
| P1 tap at its upper pitch limit, sharp root | 0.108 | 0.028 |
| 6H reference major | 0.090 | 0.010 |
| 6H upper limit, sharp root | 0.078 | **-0.002** |

The thin wall starts past the seat, at X 0.75. Beside the seat the least wall is 1.116. The P1 tap stays inside the metal on paper, but a cut thread can be larger than its tap. An opening therefore cannot be ruled out. The 0.08 error is this project's assumption, not a shop capability. The ±0.05 in note 4 is proposed here, not an existing drawing tolerance. It keeps 0.028 of metal at the 6H limit, before any oversize cutting.

## Does the real screw fit?

The cheek screw is an NBK SNZCXS-M1.6-4, sorted to 3.80 to 4.10 under the head. It clamps a printed floor 1.80 thick.

| Screw and floor | Thread engaged | Full thread left at 2.60 |
| --- | ---: | ---: |
| 3.80, floor 2.00 | 1.80 (5.1 pitches) | 0.80 |
| 4.00, floor 1.80 | 2.20 (6.3 pitches) | 0.40 |
| 4.10, floor 1.60 | 2.50 (7.1 pitches) | 0.10 |
| 4.10, floor 1.54 | 2.56 (7.3 pitches) | 0.04 |
| 4.24, floor 1.54, rejected by the sort | 2.70 | **-0.10** |

So 2.60 is the least useful full thread, and the length sort must stay.

## Through taps

| Part | Exit edge, CAD | Exit edge, 6H limit |
| --- | ---: | ---: |
| `little_dip_link` | 0.455 | 0.374 |
| `thumb_ip_blade` | 0.400 | 0.312 |

Both have open space below for the tap to run out.

## Tools

| Tool | Finding |
| --- | --- |
| Yamawa SY1.6DPNEBA, 1.5P, class P1 [[Y1]](https://www.yamawa.eu/files/Yamawa_European_Catalogue_YEU23.pdf) | Listed as suitable for group N1, which includes 7075. The EU catalogue says to check stock in Japan |
| Same tap in 17-4PH H900 | **Not listed.** Yamawa puts 17-4PH in group P8. This tap covers P1 to P4 and N1 to N4 |
| OSG 22801, carbide, 1.5P [[O1]](https://osgtool.com/22801) | Rated for 7075. **Straight flute, not spiral, and no stainless rating** |
| OSG 1410100101 [[O3]](https://osgtool.com/1410100101) | Rated for 17-4PH and to 35 HRC, but it is a **forming** tap. Not proposed |
| GARANT 139625 M1,6 thread mill [[M1]](https://cdn.hoffmann-group.com/dsh/en-GB/dsh_en-gb_3409908.pdf) | 4.8 thread depth, blind holes. Confirm it for 7075 |
| OSG 3900498 thread mill [[M3]](https://osgtool.com/3900498) | Neck 4.35, sold for stainless |
| Harvey 890316 thread mill [[M2]](https://www.harveytool.com/products/tool-details-890316) | **Too short:** 2.10 thread depth |

No price, stock or order was checked beyond these pages.

## Conflicts to fix elsewhere

These files belong to other work and were not edited.

- **H20S-FG02 note 05** calls for "1.5P spiral-flute cutting tap (Yamawa SP / OSG OTT)" in all blind metal holes. The OSG tap this project cites, 22801, is a straight-flute tap from the CHT series. Neither maker lists its tap for 17-4PH, but the four H900 MCP links have blind M1.6 holes.
- **`verification/machining/check.py` and its README** say "M1.6x0.35 6H blind x 3.20 deep". That does not separate drill depth from thread depth. A shop could read it as 3.20 of full thread, which needs a hole at least 4.075 deep with this tap. Use note 1.
- **The same files** give Ø1.25 only for 7075. Yamawa lists 1.25 to 1.30, and both pass 6H.

## Coating

Growth is half the coating thickness per surface, and the pitch diameter moves four times the growth [[C1]](https://usanodize.com/wp-content/uploads/MIL-A-8625F.pdf). The P1 tap itself is only 0.010 to 0.025 above basic size. If the thread matched the tap, a coating of 5 to 12.5 µm would close it below the 6H minimum. **So the threads must be masked, as H20S-FG02 already says.** Check little PIP for an opening before masking, because fluid could pass the plug there. No coating thickness is specified yet.

## Still unknown

- Tap end form and its true length. Ask for the maker's drawing or measure one.
- How far the spindle overruns at the bottom, and how chips pack.
- Cut thread size compared with the tap, and how the 0.158 wall behaves.
- NBK's length tolerance, point shape and incomplete thread. None were found.
- Anodise type and thickness.
- A suitable tap and heat-treatment order for the H900 links.
- Strength with the deeper hole. The existing stress study was not rerun.

Try the chosen tool on scrap 7075 with the same 0.958 edge distance first. Section it, then gauge it.

## Run it

From `hands/hand20`:

```sh
python -m engineering.small_taps.small_taps            # results.json, about 30 s
python -m engineering.small_taps.small_taps --figure   # sections.png
python -m pytest -q engineering/small_taps
```

The solids are built from the current CAD source. Its file hashes are in [results.json](results.json). Links, page numbers and file hashes for the references are in [sources.json](sources.json).
