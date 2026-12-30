# Deskarm Talon

**[Illustrated assembly book](output/pdf/Assembly-book.pdf)** · [Print order and tuning](print/PRINT-FIRST.md) · [Start with 00_black_fit](print/Packed/00_black_fit.3mf) · [Desk template](output/pdf/Desk-footprint.pdf)

For a first build, use **Packed** once. The seven single-material plates contain the full set of 44 pieces, including gauges and options. The [two PETG plates](print/PRINT-FIRST.md) let you try the small adjusters before the saddle. After a proven fit, [02_petg_all](print/Combine-PETG/02_petg_all.3mf) replaces both 02 and 03 for six plates total. The **Kobra-X** folder is a separate split layout of the same parts. Skip it when printing Packed.

Begin with a measured, solid or reinforced edge. Use the six gauges on book page 7 and try one soft tip on 00g. The book has a parts index on pages 8–9, fillable motor IDs on page 10, then 44 assembly steps. Keep the arm supported and unpowered during assembly.

[Rotate the assembly](output/Deskarm-Talon.html) · [Upright](output/Deskarm-Talon.png) · [Reaching](output/Deskarm-Talon-reach.png) · [Close pickup](output/Deskarm-Talon-close.png) · [STEP assembly](assembly/Deskarm-Talon.step) · [GLB](assembly/Deskarm-Talon.glb)

![Full assembly with snap-on fingertips at a desk edge](output/Deskarm-Talon.png)

Open the HTML file in a browser, then drag to rotate. Hide the desk to see the clamp. The 20 mm desktop is an example. The small box behind the clamp is an optional BusLinker V3 mount. Test the actual headers and plugs before installing it. Cables and the external power supply are omitted. The servos, board and screws are approximate models for checking clearance.

The two white links measure 210 and 258 mm between joints. Four HX-35HM servos drive the base, shoulder, elbow and wrist pitch. Two double-shaft HX-35H servos handle wrist roll and the single pivot hook. The wrist can tilt and roll. It has no independent sideways swivel. One fixed finger lets the arm tap a key with its soft corner.

## Reaching beside the base

Choose **Close** in the viewer. Switch between **Tilted** and **Straight** without losing the camera angle. Both show the 24 mm cube. Radius is the horizontal distance from the centre of the base to the centre of the cube. The base centre is 38 mm in from the clamped edge.

- **80 mm tilted.** The wrist points 26° back toward the base, keeping the wrist housing farther out than the tips.
- **160 mm straight down.** A vertical transfer at 155 mm also passed, but the shoulder came within 0.31° of the model limit. Use 160 mm for more margin.
- **450 mm vertical and 500 mm tilted outward.** The original long reaches still passed the 7 g cube trials. These are simulated examples on a clear desk.

### Upgrading the previous seven-plate arm

Only the four white sides change. Use [Packed 04](print/Packed/04_white_links.3mf) once, or [split 06](print/Kobra-X/06_white_channels.3mf) if you already have the cube. Keep all the hardware. **Use one L and one R of each length as a matched set.** Do not combine these parts with the older identical pairs or apply the new motion limits to the older parts.

The shorter white pair is now 60.4 mm across. The longer pair is 52 mm across and passes inside it. The joint centres, side curves and screw seats stay in their original locations. Part 06 has deeper head recesses. Check the bridge over every screw, especially the four small holes by each disc.

## What to order

One general M3 kit covers the frame, gripper, desk clamp and optional electronics pod. Add a pack of M2 screws only if the servo hardware falls short. [Check off the items](output/Shopping-list.html) or [print the two-page list](output/pdf/Shopping-list.pdf). The links below are US examples. No order has been placed.

1. **[M3 button-head kit, 810 pieces](https://www.amazon.com/dp/B0DFWYJ9T1)**. The listing includes 30 of the 10 mm screws, 20 of the 25 mm screws, 270 hex nuts and 270 washers. The listing omits some dimensions. Confirm the sample head, washer and nut before printing the main structure.
2. **[uxcell M2 × 6, 100 pieces](https://www.amazon.com/dp/B011BNTW76)** only if needed. The listed head is 3.5 × 1.3 mm. Hiwonder shows small screws with its [HM metal horns](https://www.hiwonder.com/cdn/shop/files/HX-35HM___02.jpg?v=1784943281&width=1200) and [H metal horns](https://www.hiwonder.com/cdn/shop/files/9b31db305fec182e388f850eed53a7c1_e6206f85-f702-47a9-b441-4b6c372567b4.jpg?v=1797498476&width=1200). Count and measure those first. The pictures do not establish thread or length.

| Hardware | Without pod | With pod | Where it goes |
| --- | ---: | ---: | --- |
| M2 × 6 | 36 | 36 | 4 per metal disc |
| M3 × 10 | 18 | 18 | Ring, yaw straps, link keys and wrist plates |
| M3 × 25 | 10 | 12 | 4 deck, 4 hand, 2 pressure pad, 2 optional pod |
| M3 plain nuts | 8 | 8 | 4 under deck, 2 under pad, 2 inside wheels |
| M3 flat washers | 10 | 10 | 4 at deck, 3 on each pressure stud |

Use a 2 mm hex key for the M3 buttons. For a straight driver, an 80 mm shaft and a handle up to 24 mm across clear the ring and finger in CAD. Use unflanged low button heads. Measure the length below the head. Verify fully threaded M3 × 0.5 with a [head up to 5.7 × 1.65 mm](https://www.westfieldfasteners.co.uk/Standards/ScrewBolt-SHBtn-M.html), nuts 5.5 mm across flats and 2.4 mm high, and [3.2 × 7 × 0.5 mm flat washers](https://www.pgb-europe.com/en-gb/9763/flat-washer-din-125a-m-3-a2-320-7-05). The M2 head limit is 3.8 × 1.4 mm. Try the M3 nut in 00f’s hex hole, the head in the smaller round hole, and the washer in the larger one. Use calipers for thickness. The printed holes check clearance only.

**Check the servo bags separately.** The [hardware list](print/hardware.csv) calls for six metal drive discs, three passive discs and supports, nine centre retainers and 20 case mounting screws. Leave all case closure screws in place. The [HX-35HM](https://www.hiwonder.com/products/hx-35hm) and [HX-35H](https://www.hiwonder.com/products/hx-35h) can have different accessories. Metal horns are optional. Hiwonder [recommends measuring the mounting hardware](https://forum.hiwonder.com/t/hx-35hm-servo-usb-ttl-debugging-board-hx-35hm-mounting-sustained-torque-and-buslinker-v2-2-interface-for-a-robot-wrist/535). Confirm case thread and length separately.

Use [00_black_fit](print/Packed/00_black_fit.3mf) before ordering M2 screws. Verify the 14 mm bolt circle, threads and depth on the real discs. The nominal 3.50–3.55 mm seats leave 2.45–2.50 mm of screw inside each disc. Test a loose disc first. Keep tips clear of the servo case and use a long, slim driver. Inspect the shoulder for play, crushing, whitening or cracks before adding load.

**If you still use the earlier M8 clamp**, update the white sides as above and replace clamp parts 32–35 together, including two new wheels, and print 39 and 40. The new 00f also checks hardware. The old M8 clamp parts cannot be mixed with this set. On older builds that predate the raised deck seats, use the current 01, both 03, the 06 and 07 pairs, both 08 and the matched pod pair 30 and 31.

## Check the fit before printing the arm

- [Illustrated book](output/pdf/Assembly-book.pdf) · [Split layout reference](output/pdf/Build-guide.pdf) · [Full-size desk template](output/pdf/Desk-footprint.pdf) · [Hardware](print/hardware.csv) · [Printed parts](print/parts.csv)
- [Sleeve fit card](output/pdf/Claw-fit.pdf) · [Move the hook](output/Talon-claw.html) · [Separate claw STEP](assembly/Talon-claw.step)

Open each 3MF as a project at 100% in Anycubic Slicer Next. The projects assume a Kobra X with a 0.4 mm nozzle. Match the filament presets to the actual spools. Each material runs separately. Follow the [Kobra X TPU guide](https://help.anycubic.com/en/fdm-3d-printer/anycubic-kobra-x/tpu-printing-guide) for the single-material 95A plates.

**Keep the per-object settings.** The seven-plate plan takes about 34 h 57 min and 713 g. The optional two-post tests take another 5–7 min per spool. Check filament and retraction on each spool before committing to the full plates. The [slicer results](sim/packed.json) cover all seven packed projects, the combined PETG option and three tests. On the seven plates there were 348 moves over 100 mm between pieces, compared with 826 on the split layout. Total moves between pieces went up from 2,877 to 3,563. All included retraction. Actual stringing, tolerances and adhesion still need physical tests.

The seven-plate versions affected by the bridge and support settings are [04 white links](print/Packed/04_white_links.3mf) and [06 black hand](print/Packed/06_black_hand.3mf). The corresponding split projects are [03 black joints](print/Kobra-X/03_black_joints.3mf), [04 black claw](print/Kobra-X/04_black_claw.3mf), [06 white channels](print/Kobra-X/06_white_channels.3mf) and the [claw-only upgrade](print/Kobra-X/upgrade/04_claw_only.3mf). Loading only the STLs loses these settings. Check the sliced preview before printing.

- On 06, 07, 08 and 37 look for short straight bridges on opposite sides of each screw opening, with the centre clear. Keep supports under the fingers and snap bumps.
- Remove all supports from the fixed finger on 36 so the driver can reach the four long screws. Check the four blind pilot holes in 12, the case reliefs in 29 and the four screw-head recesses in 37 for trapped support. Before assembly, verify at least 7.5 mm of clear depth on 12. Do not force a screw through debris. Try the loose screws through the clearance holes on the plates and check for flat seating.
- Start both sides of each link together with the new mirrored parts. Clear loose strands at the slots of 03 and the upper edges of 04 and 09. Watch for lifted ends on the 239 mm forearm pieces and allow the long white links to cool flat. Reject warped links, split layers and raised screw heads.

1. Measure the desktop and check for rails. The PETG saddle fits a 12–32 mm flat, solid and reinforced edge in CAD. Some [IKEA desktops](https://www.ikea.com/us/en/p/lagkapten-tabletop-white-40460815/) have a paper honeycomb core. Identify your top and the load-bearing area before mounting. Do not clamp an uncertain, hollow or damaged edge. Use [00_black_fit](print/Packed/00_black_fit.3mf) to check your servo hardware and cables.
2. Use 00g from plate 00 and either of the tips from [01_tpu_flex](print/Packed/01_tpu_flex.3mf) in TPU 95A. Remove the PLA support without shaving off the two little bumps. The two sleeve openings face down. Inspect the first layer for adhesion and the inside roof for sagging strings.
3. Slide one sleeve along the test tongue until both bumps seat. Stop if the sleeve tears, slips or needs excessive force. On the fingers, flip one sleeve so both longer lips face inward. Check retention again on each finished finger. The 24 mm neutral opening is measured between the soft tips. The nominal travel is 2–48 mm. Wider objects must also clear the bends.

## Assemble the M3 clamp

**Dry-fit the small parts first.** [02_petg_adjusters](print/Packed/02_petg_adjusters.3mf) prints 33, 34 and two wheels in about 2 h 03 min. Test them with your hardware and the TPU parts from 01. The large [03_petg_saddle](print/Packed/03_petg_saddle.3mf) takes about 9 h 31 min. See steps 1–4 of the [assembly book](output/pdf/Assembly-book.pdf).

1. Drop one flat washer and one M3 × 25 into each upper recess of 33. Fit a washer and nut underneath each one. Hold the nut with a wheel, hex side toward the pad, while snugging the screw from above. Both heads must sit below the pad face. Clip 40 over both ends. Neither stud may wobble or spin.
2. Before printing 32, try the rest of the stack on loose riser 34. Hold it level with its pins down. Put one washer over each guide hole, rest the wheels on top with the round relief up and drop a nut through each relief into the hex below. Lower the pad and start the studs with small alternating turns of the wheels. Check for free rotation, then remove the pad. Do not apply clamping force during this trial.
3. Try a loose nut in each of the four horizontal pockets on 32. Clear any sagging strands. Attach deck 01 to 32 with four M3 × 25 through washers into the four captured nuts. Seat the pegs of 39 in those pockets. The liner must lie flat without rocking. For 12 to under 22 mm tops, seat 34 on the lower jaw with both locating pins down. For 22 to 32 mm, set 34 aside. The 20 mm reference model includes 34.
4. Repeat the washer, wheel and nut stack on 34 or directly on 32. Thread both studs alternately. There are three washers per side. Both lower nuts must sit on steel, both tails must enter the guides and the pad must rise evenly. Allow 80 mm across the underside plus finger room on both sides. Check for a frame or apron.
5. Check the empty mount with power disconnected. Set the gap 0.5–1 mm wider than the measured top. Slide it over the edge. Alternate small fingertip turns until both liners lie flat. When removing, back off at most two full turns from light contact. Stop if a stud rotates, a wheel slips or binds, or the desk marks, flexes or compresses. Check by hand for rocking or sliding with the arm supported. After a day and after each removal, unload the mount, remove 40 and recheck both upper nuts. Reassemble and inspect before each use. Never use a wrench for clamping. Printed materials can creep, and geometry checks cannot establish clamp strength.

## Fit the elbow and route the leads

See steps 30–33 and page 55 of the [assembly book](output/pdf/Assembly-book.pdf). Keep the arm supported, power disconnected and the elbow partly open. Lay the two keys up with both round ends to your left. The L side has slots in the far edge, the R side in the near edge. With the drive sides of the pitch servos aligned, put L on the port side and R on the drive side. The bosses face in. Both long slotted edges face away from the inside of the bend. Slide the plates on from the sides. Check that each flat land meets 09 before tightening. Each plate takes four M2 × 6 at the disc and one M3 × 10 at the key.

Keep leads and ties outside the bend. Use two loose ties per link on the port side and leave a loop at each pivot. Check a small range by hand first. Stop at any rubbing, tightening of a wire or movement of a plug. Keep fingers clear of the closing gap. The CAD gap between the white sides is 1.25 mm per side. The smaller gap at the servo disc is about 0.64 mm. The wiring and ties are absent from the motion model.

The −150° elbow limit is a simulator setting. A clear elbow alone does not guarantee a clear path for the wrist, base, desk or cables. Establish actual stops and cable slack on the supported, unpowered assembly before considering powered travel.

## Optional BusLinker pod

Print 30 and 31 as a pair. The [BusLinker V3](https://www.hiwonder.com/products/buslinker) is listed as 42 × 33 × 15 mm with 36 × 28 mm mounting centres. With the board unplugged, lay tray 31 flat and set the board onto the four raised pads with the ports aligned to the open ends. Connect the servo leads before closing the pod. The lid must seat without squeezing any wires. Check for a flat fit, no contact with solder joints or components, and no cable strain. Turn the closed pod so USB and power face down. The two extra M3 × 25 pass through the lid and tray into the saddle. The board needs no metal fasteners.

The corner stops assume a 1.6 mm board, 3.7 mm of space below it for solder tails, and bare corner lands. Check all of these on your board. Check the height of each mated plug and the wire bend. Support cables separately and hold both halves when undoing the bolts. Remove the pod and use a separate insulated mount if the lid resists, the board shifts excessively or any plug is obstructed. Avoid conductive or carbon-filled filament for the electronics enclosure.

## Alternative split projects and wrist upgrades

Packed 06 includes the wrist and claw. For the alternative 13-plate set only, use [04_black_claw](print/Kobra-X/04_black_claw.3mf) and the other regular plates in the guide. If upgrading an existing compatible wrist, use [04_claw_only](print/Kobra-X/upgrade/04_claw_only.3mf) for parts 36 and 37. Both projects include supports under the fingers. Both use the same two TPU sleeves. Reuse the J6 mounting hardware. The sleeves provide the contact surfaces.

The thirteen split projects including gauges, ties and the optional practice cube use approximately 385.4 g black PLA, 96.5 g white PLA, 214.1 g PETG and 16.8 g TPU. The [full slice check](sim/print-check.json) covers 44 pieces across the 13 main plates and two repeated on the upgrade plate. Allow about 32 h 12 min of machine time for the main plates, plus filament changes and test fits. Both the tips and desk liners can use one TPU spool. Colours in the assembly are illustrative. The upgrade plate duplicates the two black jaws.

## Payload and power

The [payload comparison](output/Payload.html) uses [224 simulated transfers](sim/payload.json) with a 24 mm cube. For each radius the chart shows the heaviest tested mass that passed in both directions at both grip settings. The 50 cm station uses 20° tilt. A different object, trajectory or grip can change these results. At 45 cm the 20 g cube passed all four tests. The 25 g cube stayed gripped but the shoulder reached its assumed torque limit during both outward transfers. At 50 cm the largest mass that passed all four tests was 15 g.

There is no physical payload rating. The [motion checks](sim/checks.json) cover 90 transfers with a 7 g cube, including 36 close transfers. Eight further reach probes are recorded separately. At 560 mm both probes reached the simulated shoulder torque limit. The model omits print flex, cable drag, electrical limits, heating and desk strength. After verifying the mounting, safety cutoff and power path, start with the unloaded mechanism. The weighed practice cube is the first suggested object. Keep the test area clear and the arm supported.

The [BusLinker manual](https://wiki.hiwonder.com/projects/BusLinker/en/latest/docs/1_BusLinker_V3.0_Servo_Debugging_Board_User_Manual.html) lists a 12 V 5 A adapter. Reserve it for single-servo unloaded bench checks here. Hiwonder gives no continuous rating for the [BusLinker V3 power path](https://www.hiwonder.com/products/buslinker). Confirm the supply, distribution, connector and wire limits before running the assembled arm. Disconnect power during assembly. The kit does not drive hardware.
