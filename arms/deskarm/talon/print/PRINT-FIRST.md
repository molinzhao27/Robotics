# Talon • Print this set once

Start with **Assembly-book.pdf**. Page 3 lists hardware and drivers. Pages 4–7 cover spool tuning, print order and fit tests. Tap a part on pages 8–9 to find its plate. Page 10 has six fillable servo ID fields. Assembly starts on page 11.

**Already printed the previous seven-plate version?** Update only [04_white_links](Packed/04_white_links.3mf). Keep one L and one R of each length. Use all four new sides together with the existing screws. The practice cube repeats on this plate. See steps 30–33 in the book.

**Measure the desk first.** Print Desk-footprint.pdf at actual size and check its scale. You need a solid or suitably reinforced, square edge 12–32 mm thick, with room for the pressure pad and both hands. Do not clamp a hollow, damaged or unidentified IKEA edge. A photo cannot establish the core material.

## Kobra X • 0.4 mm • textured PEI

Open the 3MF **as a project** in Anycubic Slicer Next. Keep 100% scale, 0.20 mm layers, all object settings, original orientation, painting and placement. Print by layer. Do not auto-arrange, auto-orient or use sequential printing. Confirm your printer, bed, filament and temperatures in the slicer, then inspect Preview. Files contain editable projects without pre-sliced G-code.

Use the seven jobs in **Packed**. The layout includes gauges, four optional ties, a practice cube and the optional BusLinker enclosure. A plate number is the prefix of the filename. A part number in a tray identifies the piece.

| Open in order | Filament | Pieces | Estimate | What to check |
| --- | --- | ---: | ---: | --- |
| [00_black_fit](Packed/00_black_fit.3mf) | Black PLA | 6 | 17 g · 59 min | Check discs, cases, cables, desk and hardware with 00a, b, c, d and f. Save 00g. |
| [01_tpu_flex](Packed/01_tpu_flex.3mf) | TPU 95A | 8 | 17 g · 2 h 14 min | Fit one tip on 00g. Check both liners and four optional ties. |
| [02_petg_adjusters](Packed/02_petg_adjusters.3mf) | PETG | 4 | 35 g · 2 h 03 min | Try steps 1–4 with your nuts, washers and screws before printing 03. |
| [03_petg_saddle](Packed/03_petg_saddle.3mf) | PETG | 1 | 179 g · 9 h 31 min | Check flat jaws and all four nut pockets. |
| [04_white_links](Packed/04_white_links.3mf) | White PLA | 5 | 96.5 g · 4 h 01 min | Cool flat. Match 06 L/R and 07 L/R. Keep the 24 mm cube. |
| [05_black_frame](Packed/05_black_frame.3mf) | Black PLA | 11 | 169 g · 7 h 09 min | Check the tower, ring, straps and sockets. Test the unplugged board in 30/31. |
| [06_black_hand](Packed/06_black_hand.3mf) | Black PLA | 9 | 200 g · 9 h 01 min | Check the deck and wrist. Clear support under the claw and both snaps. |

**Total** is about 34 h 57 min and 713 g based on unrounded slicer estimates. Allow for setup, purging, spool checks and changes. Have at least 450 g black PLA, 110 g white PLA, 240 g PETG and 25 g TPU 95A available. Watch each first layer.

**Six jobs after a proven fit.** Use [02_petg_all](Combine-PETG/02_petg_all.3mf) **in place of both 02 and 03**. It runs about 11 h 32 min. This saves one restart. Keeping 02 separate on a first build lets you catch hardware problems early.

**Why two black production plates?** The best single-plate trial for all 20 pieces needed 442 moves longer than 100 mm between parts. Plates 05 and 06 together needed 228. Splitting them also lets you inspect the frame before committing to the claw.

Across the full set, the slicer reported 348 such long moves, down from 826 on the 13-plate layout. Short hops increased. The nozzle retracted on all 3,563 moves between parts. The closest printed outlines, including supports, were 4.2 mm apart in the planned paths. With slower outer walls and first layers the packed plan takes about 2 h 44 min longer. Repeat slices vary slightly with path order. Actual strings depend on the filament and machine.

## Check each spool for stringing

The three optional test projects each use under 1 g and take about 5–7 minutes. Each sends the nozzle back and forth between posts 65 mm apart. Try the PLA test on each colour. Use dry filament and the external holder for TPU. Follow the [Kobra X TPU instructions](https://help.anycubic.com/en/fdm-3d-printer/anycubic-kobra-x/tpu-printing-guide) for the feed path on your machine.

| Test | Nozzle first / later | Bed | First / outer wall | Retraction | Flow limit |
| --- | ---: | ---: | ---: | ---: | ---: |
| [PLA](Calibration/test_pla.3mf) | 220 / 205 °C | 60 °C | 25 / 85 mm/s | 1.3 mm | 13 mm³/s |
| [PETG](Calibration/test_petg.3mf) | 230 / 230 °C | 75 °C | 20 / 60 mm/s | 0.8 mm | 8 mm³/s |
| [TPU 95A](Calibration/test_tpu.3mf) | 215 / 210 °C | 60 °C | 15 / 20 mm/s | 0.8 mm | 3.2 mm³/s |

These are the embedded starting profiles. Check the spool’s stated limits. The installed PLA filament profile overrides the printer’s 0.8 mm pullback. Use the effective filament setting. The speed columns are requested limits. Wipe and 0.4 mm lift are enabled. The stock TPU preset can differ from the separate manufacturer guide.

1. Look for a clean gap, even starts after travel and sound layer bonding. Check flow on the actual spool with the slicer’s [calibration tools](https://help.anycubic.com/en/software-and-app/new-page-anycubic-slicer-beta%28orca-version%29/calibration) if starts are thin or walls look rough.
2. If webs remain, dry the spool according to its maker and clean the nozzle safely. Repeat with the same settings. If the layers bond well, test 5 °C cooler after layer one within the spool’s range.
3. For persistent webs, use the slicer’s [retraction calibration](https://help.anycubic.com/en/software-and-app/new-page-anycubic-slicer-beta%28orca-version%29/retraction). Use the smallest effective distance that still gives clean restarts. Stop for feed skips or thin restarts. Avoid large jumps in pullback with flexible filament.
4. Save the winning change against that spool. Apply it to the corresponding arm projects without resetting their part overrides. Re-slice and check the holes, supports and gaps. Only the supplied baseline has been checked here.

## Inspect before assembly

- **Supports.** Snug support is enabled only for 00g, 36 and 37. Protect both snap bumps on each tongue. Check the driver channel in 36 and the four recesses in 37. Keep the four pilot holes on 12 clear to at least 7.5 mm deep.
- **White links.** Print the mirrored pairs in their supplied positions. To sort, lay the keys up and the round ends to your left. Slots along the far edge identify L. Slots along the near edge identify R. Keep the slotted edges outside the bend. The 06 head recesses are 6.4 and 6.8 mm deep. Inspect all 20 bridges on this plate before fitting the screws. Retain the individual bridge directions.
- **Screw seats.** The first lines across the downward recesses on 06, 07, 08 and 37 bridge each side while leaving the screw path open. Test flat seating by hand. Stop for trapped material, raised heads, loose threads, split layers or bent rails.
- **Strength settings.** PETG uses six walls and 50% gyroid. PLA and TPU default to four walls and 30%. Deck 01 and tray 31 use 20%, cube 20 uses 15%, and tips 38 use three walls and 20%. Keep the parts on their supplied faces.
- **Wiring.** Dry-fit five servo-to-servo leads and a controller lead with power disconnected. Allow slack at all pivots. Check access to the second J4 port with the 07 sides held in position before tightening. If the connector cannot enter later, stage the J4–J5 lead at J4 first. Pass its free end through the window of loose band 29 before plugging it into J5 at step 35.
- **Power.** The routing sketch shows cable order only. Verify polarity, wire and connector ratings, current distribution, protection and an accessible cutoff separately. Reserve the 12 V, 5 A adapter for one unloaded servo at a time here. The [BusLinker V3 manual](https://wiki.hiwonder.com/projects/BusLinker/en/latest/docs/1_BusLinker_V3.0_Servo_Debugging_Board_User_Manual.html) lists the adapter without establishing a six-servo current budget.

The projects were saved, reopened and sliced in Anycubic Slicer Next 2.0.0.3. They have no physical print, load or electrical validation. No printer or motor was operated.
