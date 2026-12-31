# HAND20 • Turn a real link by hand

> **Baseline v1.4, unpowered.** This kit belongs to the standard 27 mm baseline design, kept as a separate reference. Here "slim 1.4" names a revision of the baseline's links. It is not the HAND20 Slim profile, and these prints do not fit that hand.

Print the [one-joint project](plates/joint.3mf) first. It carries the flat V1 index MCP arm on a captured, freely rotating substitute. It needs one screw, one locknut, filament scraps and adhesive. **No power, loads, grasp tests or human wear.** This is a disposable fit check. **The V1 proof paddle matches the original flat strap. The [slim 1.4 chain](INDEX.md) uses separate inward-return arms, printed on their broad +X faces with supports.** It has been modelled and sliced only.

[Oriented STLs and STEP](joint/) · [Assembled sectionable STEP](joint/assembled.step) · [Four-axis index build](INDEX.md) · [Clearance ladder](../qualification/README.md)

## On the bench

| Supply | One joint | Selection check |
|---|---:|---|
| PETG prints | 1 each of body, cup, rotor, adapter, arm, seat | Dry first. The tab is for holding the seat. |
| M3 × 0.5 × 16 socket cap screw | 1 | Measure under head. Head ≤ Ø5.5 × 3, fully threaded, straight, no burrs. |
| M3 × 0.5 nylon insert locknut | 1 | Measure ≤ 5.5 across flats, ≤ 4 high. Confirm prevailing resistance on spare hardware. |
| Straight Ø1.75 filament offcuts | 4 × 4 long, 5 × 8 long | Measure diameter, square the ends and deburr. No enlarged melt heads. |
| Tools | shared | Matching hex key, small file, pin vise, calipers, padded clamp and angle gauge. Use a slow, gap-filling adhesive tested on this PETG. |

All dimensions in mm. An M3 button head also works geometrically if its measured OD is ≤ 6.0, height ≤ 3 and its flat bearing face spans the Ø3.3 bore. Check the screw tip at assembly. Avoid countersunk heads, loose plain nuts and washers that change the grip length. If locknut drag tears the pocket, stop and remake it. Do not substitute a friction fit for retention.

**Kobra X.** Open the 3MF as a project and review layers. Use the stock 0.4 nozzle, textured PEI, 100% scale, PETG, 0.16 layers, 0.20 first height, first width 0.42, four classic walls, 40% infill and 3 outer brim. Keep the six supplied orientations. No supports. The stock 0.50 first width previously missed thin seat webs on the [qualification coupon](../qualification/README.md). Measure yours. Slicer Next estimated 5.37 g and 29 min. Its bed-temperature warning and exclusion-triangle message remain unresolved. Confirm the spool allows the selected temperatures and review actual plate keep-outs before printing. No printer connection or physical trial was performed.

The [bead-width check](plates/probe.json) on this project found all 23 pin centres open, minimum predicted Ø1.874, and all four seat web midpoints covered on all 15 layers. Minimum predicted axle opening was Ø3.275. This calculation subtracts the reported half-width from the distance to each extrusion segment. It cannot predict shrinkage, hole accuracy or continuous bonding.

## Assemble one revolute joint

**If extending to the slim index**, keep the paddle removable. Bond only the adapter to the rotor, trapping the nut. Insert the five pins dry and seat the loose paddle over them. Test with axis vertical, arm up. Hold the arm against the pins by hand. The screw still retains the rotor. Reuse this rotor at spread after removing the flat paddle and pins. If you want a permanently bonded V1 paddle as well, print another rotor and adapter for the index and add a locknut and five pins.

Work over a tray. Here +X points from the screw head toward the arm. Looking at the front, +Y points along the straight arm and +Z toward the missing sixth hole. Mark this zero on both halves.

1. **Fit loose first.** Remove brim and strings. Inspect the four 0.45 webs between the seat bore and ear holes under magnification. Reject gaps, cracks, raised edges, loose layers and warped shoulders. Check free slip of the Ø16 rear in the Ø16.4 seat, rotor in cup and nut in hex. Dry-align every pin in its full stack. Use the ladder first. If necessary gently clear the axial holes by hand to Ø3.3 and the pin holes to Ø1.9 with backing, preserving their centres. Never force the thin webs. File the hex flats locally if tight. The nut must slide in yet resist turning.
2. **Make the fixed shell.** The broad square end of the body faces forward. Bond the cup's flat back to that face, concentric Ø16 rims aligned, cup opening forward. Keep adhesive on the middle of the annular land, clear of bores, ear holes and rim. Align with a removable straight slip gauge through both centres. Withdraw it before cure. Recheck concentricity and through clearance. Let this stationary seam cure fully. The cup floor is the thrust face.
3. **Prepare the moving half separately.** Drop the locknut into the rotor hex, flat metal end first, nylon ring outward. Centre the adapter on the open face. It captures the nut. With its two countersinks facing out, lay the arm on the adapter. Rotate until **all five** holes align. Dry-insert five 8 mm pins from the arm, flush at the front. They end 1 mm short of the rotor's rubbing face. For a permanent V1 paddle, tack the matching lands and pins sparingly, away from the nut and OD. For the slim extension, follow the removable option above. Cure off the shell. Check the back is clean and perfectly flat. The nut and screw must remain operable.
4. **Capture the pivot.** Nest the rotor in the cup. Hold the arm near the root. Insert the screw from the counterbored rear, start it square in the nut and turn slowly while holding the rotor. Stop at first contact, then back off just enough for free motion. A fifth turn is 0.10 mm at this pitch. Aim for barely perceptible end float. Confirm the tip passes the nylon ring and remains in the adapter relief, clear of the arm. Check this with a dry stack before bonding by measuring screw projection and actual thicknesses. Reject a spinning pocket, a free nut or a bottomed screw. Witness-mark screw to rotor by comparing their clock angles from opposite ends. They should turn together.
5. **Mount from the front.** Slide the rear cylinder into the tab seat until all four ears land. Align the flats. Insert four 4 mm pins through seat and ears, flush on both sides. Lightly bond the four land pairs and pins after a successful dry rehearsal. Do not glue to any real motor or production component. Let cure before handling. For a reversible first rehearsal, keep the axis vertical, hold the stack together and omit adhesive at the seat only.
6. **Check motion.** Clamp only the far end of the tab, leave the rear recess accessible and support the moving link. Start with arm pointing away from the tab. Step by hand through 0, 20, 40, 60, 80 and 95° of index MCP flexion, clockwise seen from +X. Return to zero and check 5° of extension. Repeat three times. Log first drag angle, side play, end float, screw witness drift and pin migration. Stop at rubbing, whitening, opening seams or changing screw position. Remove via the rear key while supporting the arm root. Replace worn hardware or damaged prints. There are no built-in stops.

## What transfers

The [drive evidence](../docs/evidence/actuator.md) describes a **closed J1506 flange**. The axial bore belongs exclusively to this substitute. The screw turns inside PETG on its threads, with the rotor sliding against the cup. Expect play, wear and different friction. It cannot establish drive torque, bearing life, alignment under load, electrical fit or backdrivability.

| Feature | Nominal check and difference |
|---|---|
| Body | Ø16, X −9.55 to +9.45. Ø13.4 rotor ends at +9.55. Cup ID 14.2 leaves 0.40 radial. The 0.90 wall and 0.10 projection need inspection. |
| Ears | Same X 0.75 to 2.25 and Ø19.2 pitch circle. Rounded 16.6 square R1.6 gives ~11.08 corner radius versus 10.745 reference. Extra material supports pin holes. A corner clash may be conservative. |
| Output | Five on Ø10.2, +Z blank. Shared Ø13.2 × 1.5 adapter with Ø4.6 relief and actual 1.6 arm. Pin holes replace threaded interfaces. |
| Axle | Head land X −5.95, nut land +5.25, screw end +10.05. Nominal 0.80 beyond a 4-high nut, 1.00 short of the arm before adjustment. Ø6.4 rear recess. Measure the real stack including bond lines. |
| Missing envelope | Flush pins omit the 0.50 tall ear and output heads in the slim design. Keep 1.2 behind the seat if trialling the earlier larger ear head. Allow space for these separately, including the true driver path. Reserve X −12.70 to +13.25 for rear wiring and hardware. No contacts, leads or cover here. |

## Regenerate

Run from hands/hand20 with Python 3.12 and the repository CAD dependencies. The generator uses the shared seat, arm blank and transmission adapter. The paddle keeps its original flat end and countersinks independently of later link revisions. Keep printed variants separate from production export.

```sh
python prototype/build.py --out trial/joint
python prototype/build.py --bore 3.4 --cup-id 14.3 --pocket-af 5.9 --pin-hole 1.95 --out trial/looser
python printing/plan.py --export trial/joint --down arm=-z --down seat=-z --down adapter=-z --down rotor=-z --down body=-z --down cup=-z --slice --out trial/plates
```

**Keep plate names empty for CLI slicing.** Anycubic Slicer Next 2.0.0.3 can crash on macOS when reopening a named plate. The planner, `prototype/slice_kit.py` and `prototype/probe.py` check 3MF metadata before opening a project from the command line. A crash or timeout stops further slicing. Label files or objects and use the slicer window for manual slicing. [Offline project check](../printing/production/README.md#if-the-slicer-crashes)

Only the passive body, cup and rotor use the fit overrides. Measure shared parts separately. The [nominal checks](joint/checks.json) include STEP readback, individual watertight mesh and bed checks, all neutral solid pairs, then every moving versus stationary pair at 5° intervals from −5° to +95°. Intentional bearing contact is allowed, positive-volume interference above the recorded threshold fails. This is discrete ideal geometry. Bond thickness, error, insertion paths and physical clearances still need hands-on checks.
