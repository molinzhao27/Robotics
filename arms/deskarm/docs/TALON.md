# Deskarm Talon · Editable project

Start with the [illustrated book](../talon/output/pdf/Assembly-book.pdf) and [seven-plate print plan](../talon/print/PRINT-FIRST.md). Open the [assembled model](../talon/output/Deskarm-Talon.html), [fit card](../talon/output/pdf/Claw-fit.pdf) and [build instructions](../talon/README.md). Only the hook rotates. A pair of identical TPU sleeves covers both contact points.

## Test the supplied design

Use Python 3.11–3.13. From the folder containing pyproject.toml run the following. These checks use prescribed trajectories, with no policy training or motor connection.

```sh
uv sync --frozen --extra cad --extra docs --extra test
source .venv/bin/activate
python -m pytest tests -q
python -m deskarm.reach --radius 80 --bearing 0
python -m deskarm.reach --radius 160 --lean 0 --outward
python -m deskarm.reach --radius 450 --bearing 0
python -m deskarm.reach --radius 500 --lean 20 --outward
python -m deskarm.keypad --all
```

The [jaw solids](../cad/talon.py) share a 12 mm tall profile. The print blank has a slight interference fit on the tongue. The installed model has a matching seated pocket. At neutral the tip centres are (166, ±15, 0) mm. The [geometry module](../deskarm/geometry.py) computes the pivot angle from the centre distance, which is the desired opening plus the 6 mm diameter of the rounded end. The fixed fingertip reaches (169, −15, 0) mm.

MuJoCo uses convex contact geometry from each installed sleeve and separate guard sections for the rigid jaws. The mesh replay checks the fitted parts for interference. The [support check](../cad/support_check.py) reopens each relevant project and examines the temporary support toolpaths. It records each 3MF digest and the gap under the snap in [supports.json](../talon/sim/supports.json).

## Nested elbow and inward pickup

[View the close pose](../talon/output/Deskarm-Talon-close.png) or choose Close in the viewer. [Part 06](../cad/channel.py) is 60.4 mm across the two external faces, with a relief over the inside of the elbow. Part 07 is 52 mm across, with a solid web by the socket and a long rib outside the bend. The handed plates are paired in [the assembly](../cad/links.py). Both use the same metal discs, centre heights, screws and keyed 09 sockets. Only the white link plate needs replacing on the previous seven-plate build.

In the [motion planner](../deskarm/reach.py), automatic lean uses −26° below 185 mm and 0° otherwise. Pass an explicit angle to override it. Negative tilts aim inward. Use 20° outward at 500 mm. A straight-down grasp has a kinematic inner radius of 129 mm at 17.8 mm height, but carrying at 70 mm needs at least 155 mm of radius. The 155 mm transfer came within 0.31° of the shoulder stop, so the viewer uses 160 mm. Inward trials use 80, 100, 130 and 160 mm. Every close route is tested in both directions at −70°, 0° and 70° with sampled checks of the assembled meshes. The simulator's Cartesian target and elbow window do not certify an arbitrary hardware path.

[The elbow sweep](../cad/fold_check.py) measures gaps between the actual exported parts at 385 angles from −12° to −150°, down to 0.05° increments near full fold. The two white sides and the forearm against 09 each keep at least 1.25 mm nominal spacing. The tightest pair is a metal disc and crown at about 0.64 mm. An extra check to −153° tests clearance reserve only. MuJoCo uses simplified contact guards and normally filters parent-child contacts, so the independent mesh sweep is essential. The bench still needs cable, backlash and tolerance checks.

## Verify the configured print projects

The primary set is [Packed](../talon/print/PRINT-FIRST.md). Open the seven files as projects. The other jobs are alternatives and calibration pieces. Run `python -m scripts.packed_projects --check --roundtrip` to re-slice all 11 delivered projects, including the optional PETG combination and three spool tests, and re-slice a temporary native save of each. The command checks placement, material, settings, support contacts, screw clearances, every model layer and retraction between instances. No printer is contacted. [Recorded results](../talon/sim/packed.json) include hashes of the original 3MFs. Island order and runtime estimates can vary slightly across repeated slices.

On six repeated slices of 05, including three native saves, 54–65 of 1,678 transfers crossed 100 mm. Travel totals varied from 88.20 to 88.46 m. The comparison allows the share crossing 100 mm to vary by one percentage point. The number of transfers and their retraction limits must match exactly. The checker also includes the declared bead widths of supports when measuring clearance. It requires 4 mm between the projected boxes of different pieces and 7.5 mm to the bed edge on these packed jobs.

The [packed coordinates](../cad/packed.py) preserve the STL orientation. The [illustrated steps](../scripts/instructions/steps.json) refer to the ordered assembly mesh inventory. Recheck the drawings, coordinates and hardware if changing a part or pose. Run `python -m scripts.assembly_book` to rebuild the PDF after the packed projects. The book uses the CAD meshes and print projections. Its arrows and hardware shapes are for illustration.

For the seven plates, projected XY travel without extrusion between different parts is measured from the last deposited bead to the next part's first bead, excluding wipe motion and moves within a part. This measures exposure to stringing during transfers. It cannot predict actual strings. Use the two-post check with each spool. The packed jobs slow down first layers and external walls. They save six plate changes compared with the original 13 jobs and take about 2 h 44 min longer in the slicer.

The [object settings](../cad/print_setup.py) add partial bridges to the downward screw pockets on 06, 07, 08 and 37. On the white plates, 06 L uses 135°, 07 L uses 45° and both right sides use 90°. Reopening and re-slicing the two layouts checks shank clearance through the bridge layers. Changing orientation requires a new check. The hook has support blocked on the four recess roofs. Snug supports remain under the fingers and snap features. Parts 11, 12 and 29 print without supports. The CAD and loose STL files do not contain slicer settings.

Run `python -m cad.toolpath_check` on a Mac with Anycubic Slicer Next to recreate the [plate checks](../talon/sim/print-check.json). This reloads all 14 split and claw-upgrade projects, validates each instance and layer, then examines the bead paths around the screw seats. It checks the first bridge at each of the 32 revised seats and the four repeated on the upgrade plate. It also checks four pilot paths on 12 for a clear central diameter of 2.4 mm through 7.6 mm of layers. The CAD pilot diameter is 2.62 mm. Widths are nominal. Test actual screw fit, seat flatness and thread engagement before assembly.

With the stock Kobra X profile in Anycubic Slicer Next 2.0.0.3, the command line can report `calc_exclude_triangles` for an empty bed exclusion list. A control slice with a 2 mm corner exclusion returned the same material totals. The print projects retain the stock printer profile. Investigate other diagnostics and any actual out-of-bounds warning.

## Screw and load checks

The [three-size hardware list](../talon/print/hardware.csv) covers the printed joints. The [screw audit](../cad/stacks.py) probes eight directions around each seat on the assembled meshes. It checks 36 M2 × 6, 18 M3 × 10 and 12 M3 × 25 positions including the lid. The ray tests measure the printed seats, estimated disc depths, pilot starts, tip clearance and nut protrusion. They cannot measure thread quality, PLA strength, board clearance or factory accessories. Part 30 uses stepped bridges under its two screw heads. The [pod check](../cad/pod_check.py) moves the nominal PCB and connector envelopes to 18 positions, checks every direction of restraint and probes both cable openings. Physical corner and solder clearances must still be measured.

The [edge inspection](../cad/edge_check.py) sweeps the two wheels, seated and backed off 1.2 mm, over 12 to 32 mm in half-millimetre steps. It checks both insert configurations at 22 mm. The minimum nominal stud extension beyond the lower washer is 1.3 mm. At the widest installation opening the wheel has 0.5 mm of vertical clearance to the lower liner. The lower bevel is checked with the wheel axis offset 0.7 mm toward the spine and a 0.45 mm washer, leaving 0.275 mm in the nominal meshes. In use, allow only 0.5–1 mm of insertion clearance. The guide also requires a bench check for turnability, even pad contact, grip and creep. The mount is rigid in simulation. The [four flat TPU ties](../cad/extras.py) are routing accessories. Their fit through the nominal PLA slots is checked, while live cable motion and buckle deformation are unmodelled.

The [test grid](../deskarm/payload.py) moves a 24 mm cube from a 300 mm home station to a point 60° away, and back in a separate trial. Each of 14 masses is tested at four radii, two grip coefficients and two directions. [Compare the results](../talon/output/Payload.html) or open the [raw trials](../talon/sim/payload.json). The 2.1 N·m shoulder limit is a modelling assumption. The shoulder carried the highest fraction of its torque limit near full extension. Treat 45–50 cm as a light-duty experiment only. No continuous payload rating has been established.

## Rebuild

Run the steps below after a CAD change. The slicing steps need Anycubic Slicer Next for macOS and its Kobra X 0.4 mm PLA, PETG and TPU 95A profiles. Preserve the folder layout. The exporter creates unconfigured intermediate plate meshes. Use `talon/print/Packed` for a new build. The original split jobs in `talon/print/Kobra-X` supply the reference masses. The two sets share geometry.

```sh
python -m cad.export
python -m cad.part_steps
python -m cad.stepcheck
python -m cad.fasteners
python -m cad.stacks
python -m cad.access
python -m cad.claw_check
python -m cad.link_check
python -m cad.clearance
python -m cad.fold_check
python -m cad.edge_check
python -m cad.pod_check
python -m scripts.slice_estimates
python -m scripts.kobra_projects
python -m cad.print_check
python -m cad.toolpath_check
python -m scripts.packed_projects
python -m cad.mjcf
python -m cad.reach_check
python -m deskarm.payload
python -m scripts.payload_chart
python -m scripts.footprint
python -m scripts.guide
python -m scripts.assembly_book
python -m scripts.claw_kit
npm --prefix viewer ci
python -m scripts.talon_view
python -m pytest tests -q
python -m scripts.package
```

Rebuilding the interactive viewer requires Node.js and npm. The three studio images and the HTML and PDF shopping lists are snapshots of this revision. Keep the checklist in sync with the hardware CSV when changing joints. The [opening preview](../talon/output/Talon-claw.html) is a snapshot of this design. The dimensions and notes on the fit card are also specific to this revision. Update them if changing the profile. The source package leaves out prior designs, training assets and the serial utility.

See the [recorded checks](../talon/sim/checks.json) for the individual transfer results and separate boundary trials. The model uses sliced part masses, simplified servo geometry and estimated friction. It checks 90 transfers, samples the complete arm in 364 poses and sweeps 149 claw angles in the separate fitting check. The adapter, thermal behaviour, compliance of the desk and real grip strength require physical validation.
