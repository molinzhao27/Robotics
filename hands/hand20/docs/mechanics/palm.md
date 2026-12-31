# HAND20 palm and wrist

**Unpowered fit study.** The wrist is fixed. Use a supported bench fixture. The four holes match the Personal wrist interface (sibling Robotics package), whose arm load budget is far below the [520 g of drives](drives.md) alone. Keep the assembled hand off that arm.

[The palm builder](../../handcad/palm.py) supplies 80 parts on the fixed palm link. The two graphite PETG prints are the load frame and removable dorsal guard. Five identical removable metal plates carry the four spread stators and the opposition stator. Four rounded ribs fan into an 8 mm windowed shear web. The thumb land ties directly into the radial rail. The PCB, guard, strap and white covers carry no finger loads.

## Datums and hardware

All dimensions are mm. Wrist crease Y = 0, fingers toward +Y, little finger at +X, back of the hand at +Z. Measured in each drive frame, +X points toward its output. The thumb plate is clocked a quarter-turn about that axis to put its tab inboard. Its screws enter from below. Spread screws enter from above. Use [the joint transforms](../../config/skeleton.json) unchanged.

| Interface | Seat and through holes | Installed hardware supplied by palm |
| --- | --- | --- |
| Five J1506 stators | 2.50 thick 7075-T6 plate from drive X −1.75 to +0.75, Ø16.4 centre, 4 × Ø1.90 on Ø19.2 at 45°, 135°, 225°, 315° | 20 × [NBK SNZCXS-M1.6-4](https://www.nbk1560.com/en-US/products/specialscrew/nedzicom/hexalobularscrew/SNZCXS/SNZCXS-M1.6/), No. 4 hexalobular drive, 1.50 nominal engagement in tapped ears |
| Five plate tabs | In plate coordinates Y −13.7, Z ±5.5, Ø2.4 | 10 × [NBK SLH-M2-6](https://www.nbk1560.com/en-US/products/specialscrew/nedzicom/socketheadcapscrew/SLH/), 3.50 reach |
| [Interposer](../../electronics/interposer.kicad_pcb) | X ±20, Y 19 and 29, top of post Z 9.5. One Ø5 × Ø2.4 × 0.5 PET washer per post. Board Z 10…11.2 | Four washers and 4 × SLH-M2-5, 3.30 reach |
| Guard | X ±26.5, Y 7 and 41, Ø2.4, Z 16…17.2 | 4 × SLH-M2-5, 3.80 reach, head top at Z 18.5 |
| Cuff | X ±22, Y 2.5, Ø2.4 through 1.60 pads, palmar lands at Z −15.4 | 2 × [NBK SSHS-M2-6-SD](https://www.nbk1560.com/en-US/products/specialscrew/nedzicom/lowsmallheadscrew/SSHS-SD/SSHS-M2-SD/), 4.10 reach after 0.30 insert recess |
| Hard dorsal shield | Ø6 posts at (−33.5, 6.8), (33.5, 6.8), (−34, 46), (34, 33.5), top Z 12 | Four M2 receivers. Shield supplies its own screws, target 3.4…3.8 reach |
| Arm fixture | Y −25, 60 × 31 R7 face, holes at X ±18, Z ±8. Centre clears 16 × 12 | Four M3 receivers. Mating fixture supplies the screws. Personal plate B uses M3 × 10, 7.2 reach |

All M2 locations above use **24** [ruthex RX-M2×4 inserts](https://www.igo3d.com/mediafiles/Sonstiges/Ruthex/ruthex_Datenblatt_RX-Serie.pdf) in Ø3.2 × 5.1 blind pilots measured from the insert face. Use four RX-M3×5.7 in Ø4.0 × 8.4 pilots at the arm. The 3.6 and 4.6 knurls displace plastic. CAD shows embedded stock at pilot diameter and threads at major diameter. The radial wall gauges are 1.3 and 1.6 respectively. The cuff has 0.30 extra pilot depth ahead of each insert. Use a stepped setting tip with a nose at most Ø3.0 extending at least 0.4 from the shank there. All M2 screws take a 1.3 hex. Black on the stainless heads is an optional finish. Check the stock parts first.

## Fit and assembly

1. Print and gauge coupons first. Flatten the arm face and plate lands only within the measured allowance. Clear the arm-end pockets, side windows and palmar threading window. Probe the rising duct end to end with a flexible witness before dressing wires. Set the inserts in a guided fixture before mounting any electronics. Check height, perpendicularity, retained wall, full screw travel, pull-out and cracking on matching pilot and build orientations.
2. Machine one plate first. Mask mating faces and holes during finishing. The shared seat is 18.8 across flats, R3 corners clipped to R11.2. The thinnest nominal outer ligament at an ear hole is 0.65. Deburr both faces. Present the drive from the output side so its rear passes through the bore. Centre the barrel in a removable split gauge or use opposed measured shims in the bore. Clock off the tapped pattern. Fit the four ear screws from the rear before attaching the plate to the frame. Remove the gauge and verify centre, face seating, free rotation and true position. No through shaft or projecting pilot is assumed.
3. The Ø16 can has 0.20 radial float in the bore. Each Ø1.9 clearance hole allows only 0.15 radial screw motion before hole location errors. Check all four holes, underside bearing, lead chamfer and screw protrusion with a real motor. The Ø2.40 × 0.50 head leaves 0.40 nominal to the can and 0.35 to the tightest thumb pocket. A [Ø3 ISO alternative](https://www.westfieldfasteners.co.uk/Unbrako/Unbrako-Socket-Head-Cap-Screw-Full-Thread-M1.6x4-Black.html) leaves only 0.10 and 0.05 respectively. Keep it out of the build. Qualify torque and retention with the supplier.
4. Seat the five plate tabs on their backs and secure the ten M2 screws from the output side. Fit [output adapters and links](transmission.md) with the driver lanes still clear. For replacement, remove the wiring restraints and lift a plate with its drive before undoing the ear screws.
5. Feed the five unterminated bundles from the wrist face, then through the saddle. The tie slot runs along X at Y 1…4, Z 6.5…8.5, under a 1.5 roof. Thread and close the 2 × 0.8 strip per the [harness procedure](harness.md). Electronics supplies the strip, board and loom. Check the ≈0.08 nominal cable gap at the saddle for abrasion and compression on a sample. Fit the washers, then the board and its screws. Connect the two rows from above. The 3 high connector boxes have 1.80 to the guard. Check actual latch travel with the guard removed. Lift the guard and board separately along +Z.
6. Fill the wrist shoulder groove with the 0.8 wide, 0.6 deep bronze-pigmented polyurethane wear strip. Each cover takes one compliant `cuff_tongue()` with a locating bead and thumb-side key. Bond or capture it at Y 0…3.2. Feed the flexible cuff from the arm end with the fixture detached, stretch it over the shoulder, align the key, and fit the two underside screws. The clamp pads end at Y 5.5. The bare build parks those screws at the installed grip height. Remove them or use temporary spacers on a bare prototype. The rigid shield has 0.80 nominal above the guard screws at its specified Z 19.3 underside. Keep its Ø16 spread service openings unobstructed. Check with the chosen cover fitted.
7. The two-solid Personal adapter STEP, translated (0, −25, 0), touches the face with zero common volume. The corresponding coordinate mapping is `talon = (y + 128, −z + 11.781, −x)`. Only the bolt pattern and central passage are shared. Make a separate support rated for the mass and moment. No tendon routing or powered arm use is qualified.

## Verification and remaining limits

The revised frame uses 55.73 cm³ solid CAD volume, down from 63.54. The waist at Y −16 is 55.4 × 27.2. The three-window guard narrows from 59 at the fasteners to 48.7 at mid-board. Fixed spread seats still span 99.8 at the 27 pitch. Reducing pitch or lowering the board requires coordinated changes to the harness, yokes and covers.

The rear check cylinder in `tail_keepout(joint, tail_depth=None)` extends from drive X −9.55 to −12.70 by default. A 1.20 shoe and one 0.80 ribbon need 2.00 straight. The relaxed projection budget is 2.50. Keep the 3.15 reserve for tolerances and movement. Verify the real cable exits and reliefs before machining.

At the baseline geometry, a 0.02 displacement of each plate into its backing gave 111 mm² of projected bearing area per spread tab and 132 mm² on the thumb. Nominal B-rep checks found zero positive common volume between palm parts, or with the separate cuff, fixed drives, board and routed reference loom. The smallest palm-to-moving-part distances in six unskinned snapshots were 3.05 neutral, 2.97 personal, 2.71 spread, 3.03 rest, 2.99 pinch and 3.05 fist. The closest was the little spread yoke to its plate. Four additional digit pinches and twelve opposition samples from −20° to +85° also cleared the palm. These checks cover palm interactions only. The cover tests use the common cuff solid, screw and opening gauges. Check actual skins and cable deformation separately.

Run from the hand directory in a fresh output location.

```sh
python -m unittest discover -s tests -p test_palm.py
python build.py --module palm --out output/palm
python printing/plan.py --export output/palm --down palm_frame=-y --down palm_guard=-z --slice --out printing/runs/palm
```

Use the [Kobra X settings and warning review](../../printing/README.md) with the frame standing on the arm face and guard flat. Anycubic Slicer Next 2.0.0.3 reopened and re-sliced the PETG projects with matching estimates. The frame took 4 h 28 min 36 s and 65.99 g including support, the guard 5 min 59 s and 1.53 g without support. The slicer reported bed-temperature and exclusion-triangle warnings and flagged traditional time-lapse on the frame. Review actual bed limits before use. Sampled support paths entered the cable corridor from the arm face to Y −14.88. Break them out through the arm face, side windows and palmar window. None were found in the tie slot. Inspect the passage and test interlayer strength of the ribs. No physical print or load test has been run.

A transverse 5 N at the straight middle tip would give about 0.64 N·m at its spread output. Confirm permissible overturning moment, tilt and runout on a supplier-approved fixture. No secondary bearing is fitted. Also check creep at the tab pads, heat-set retention, cover stretch, cable flex and motor temperature. The individual angle limits cannot be combined freely. Apply the spread convergence warning above 0.4° difference, including ring to little in the Personal comparison pose. This is a screening heuristic. Sampled clearance does not establish continuous travel, a powered range or a current limit.
