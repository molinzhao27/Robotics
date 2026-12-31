# A2 little-finger relief for the R120 L8 working hand

This trial changes one cast cup on the exposed 416-part hand. The 416-part parent stays intact. The trial keeps the existing export label `working_little_relief`. The assembly uses the bare 412 mechanism and four working cups, with the A2 little cup in place of `plate_little_dip_cup`. The trial includes no decorative nail.

## Identity and scope

The tool reads the neutral 416 assembly and its two parents. The source 416 manifest is pinned to `270d2c5e621987aa3de8211b20be5b6f5e727e3a252e9521e6b09a69179d7f2d`. [core.py](core.py) also checks the working proof and exact STEP and GLB bytes. The build extracts the existing little cup from the parent STEP. It replaces only that solid and its mesh. The remaining 415 rows, meshes, STEP data and GLB entries must still agree.

The A2 cut enlarges the crescent on the motor side from radius 8.55 to 9.65 mm. It spans local X from −12 to −3.5 mm and Z from −10 to 6.2 mm with a 1.4 mm blend on the tool. [cup.py](cup.py) checks the solid in the completed assembly for extra material, incomplete removal, loss of bead faces and a change in reach. The separately exported STEP and STL use the little DIP frame. Positive Y runs toward the tip and positive Z toward the back of the finger.

## Reproduction

Start in the hand20 source directory with its CAD environment, python-fcl, manifold3d, and one numerical thread. Set `BARE412`, `PLATE443` and `STOCK416` to the three selected neutral export directories. Set `OUT` to a new directory, `A2_STEP` to the reference A2 crescent STEP and `FIT_JSON` to a path **outside** the export. The release verifier rejects unlisted files.

```bash
pair=(--stock "$STOCK416" --bare "$BARE412"
      --bare-sha256 39f877d91d82c3597da06eaa818b31114043b6e7f816878cc392f2ac2c1dd816
      --plate "$PLATE443"
      --plate-sha256 a74cb659f049cb3285a0efa7daf14679226228214810ba281d7ce270e9391e3f)
python -m tools.working_finish build "${pair[@]}" --out "$OUT"
python -m tools.working_finish.fit "$OUT" "$FIT_JSON"
python -m tools.working_finish motion 416 --export "$STOCK416" --stock "$STOCK416" --finished "$OUT" --out "$OUT/proof/motion_416.json"
python -m tools.working_finish motion 443 --export "$PLATE443" --stock "$STOCK416" --finished "$OUT" --out "$OUT/proof/motion_443.json"
python -m tools.working_finish seal "$OUT"
python -m tools.working_finish verify "$OUT" "${pair[@]}" --candidate "$A2_STEP"
HAND20_WORKING_EXPORT="$STOCK416" HAND20_FINISHED_EXPORT="$OUT" python -m pytest -q tools/working_finish
```

The geometry build can run before the native audits are complete. Its checksum file alone does not indicate a complete export. Both motion proofs are required before the final seal and verification.

## Motion

Install the matching R120 L8 guard, contact and waypoint tables and the two production inventory and allowlist pairs before running either motion command. [motion.py](motion.py) binds the changed-pair report to the actual native method, inventory, scene, list, waypoint digest and endpoint permissions. It uses the original gap targets and wire model and measures the new mesh allowance. The two reports name the measured openings, mounted parts, near-gap changes, each hinge and path, and the eight little-finger contact approaches.

A native hinge sweep covers neighbors that move against each other through that joint alone. The additional full-range sweeps with all other joints neutral can still hit a neighboring finger. Read `blocked_on_the_stock_hand_too` for those limits. A path or the cup's own hinge cannot use this exception. The A2 export has no independent whole-hand motion permission. Its manifest keeps `audited` and `inherits_motion_pins` false, and both parent readers must reject it.

## Measured working-hand results

The 631 solids passed STEP readback. The cut removes 17.597 mm³ by direct intersection with the tool. The separate integrations of the two full solids differ from this value by 0.0651 mm³. All 38 bead faces match, with 3.30 mm between the relief and the start of the bead. The tip stays at Y 25.4522 mm. The mesh and the solid have slightly different volumes.

The table gives raw mesh distances in mm from the 416 changed-pair report. Motor, adjacent link and wire rows are minima from separate little PIP and DIP sweeps. The last row is the common goal of the eight little-finger approaches.

| Distance | Parent cup | A2 cup |
|---|---:|---:|
| Motor | 0.5422 | 0.9687 |
| Adjacent moving link | 0.5092 | 0.5092 |
| Little-finger wires | 2.1210 | 2.9547 |
| Thumb pad at goal | 0.1700 | 0.1692 |

The guard separately accounts for a 0.0909 mm mesh allowance on the A2 cup. A gap to the stationary printed core of just 0.0254 mm on the mesh deserves a physical fit check. The eight goal points coincide at local Y 18.405 mm, well forward of the cut. All 44 published paths and the little DIP hinge pairs pass. Keep the isolated full-range ring and little spread sweeps from neutral off limits. They bring the two fingers together on both cups.

## Assembly limits

1. Slide the uncovered printed tip onto the metal tongue from +Y. Seat the core before installing the two M1.6 screws.
2. Approach the screw heads from +Z with the cup removed. The service check uses the real screw envelopes, a 2.50 mm diameter driver shaft and a 1.60 mm diameter shank. It separates free movement from modeled tap engagement and intentional head seating.
3. Fit the compliant cup from +Y over the secured tip. Removal reverses this order. The bead must expand to clear the nose. A purely rigid axial pull is obstructed.
4. Measure the printed pocket, bore and shoulder before fitting. Check the actual casting for bead engagement, seated position, flash and lip clearance. Confirm removal force, retention, tear life, slip and pinch behavior on unpowered parts before relying on this route.

The independent STEP check found the minimum seated gap at the nose near Y 23.35 mm. The gap is 0.025404 mm, with zero overlap. Pulling a rigid cup 0.70 mm toward +Y would create 2.029 mm³ of overlap with the core. Pushing it 0.15 mm past its nominal seat would create 2.104 mm³.

The tool fits only with the cup off. Both screw stations leave about 0.249 mm around the 2.50 mm driver and 0.149 mm around the 1.60 mm shank. An added 0.20 mm per side still leaves about 0.049 mm on the driver, but the shank binds in the smaller bore. A 3.10 mm driver also binds. These are simulated size changes. No printer error distribution has been measured.

[fit.py](fit.py) checks the tool and axial clearances of the exported neutral meshes in the local frame. The 22 mm axial path is tested both as a rigid slide of the core and with an imposed opening of the cast cup. Each interval is bounded by the largest possible intervening point displacement. The proposed opening expands the bead by 8% transversely and allows the skirt to shorten. The continuum end state preserves volume. The triangle mesh and interpolated opening only approximate that map. The check rejects triangles that fold at any point during opening. No stretch limit, required force or manufacturing allowance follows from a collision-free prescribed motion. No powered, production or physical approval is implied.

To regenerate the three sections from the same meshes and STEP results, run `python -m tools.working_finish.section "$OUT" "$FIT_JSON" service_section.svg` outside the export. The axes and scale bars refer to the little DIP frame.
