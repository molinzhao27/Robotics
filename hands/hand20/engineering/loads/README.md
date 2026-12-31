# HAND20 static load screen

**Bench sizing only.** The geared output torque limits one part of the load path. An axial force on the spread output can bend the cantilever severely while requiring almost zero spread torque. Obtain combined-load ratings and test this interface before assigning a working load.

## Results

The **middle MCP** reaches 0.35 N·m at **2.99 N** with the straight finger and adverse gravity. Thumb opposition follows at 3.00 N. Their 0.004 N difference is smaller than plausible mass and contact uncertainty. At 60% budget the order changes. Thumb opposition limits at 1.61 N, the middle MCP at 1.64 N. The 40% minimum is 0.92 N at thumb opposition. The instantaneous minimum is 8.31 N at the middle MCP, with no duration or structural qualification.

**Single-tip ceilings in newtons at rated torque**, each minimized over all gravity directions for its pose. The minima need not occur at a common wrist angle.

| Pose | Index | Middle | Ring | Little | Thumb |
| --- | ---: | ---: | ---: | ---: | ---: |
| Neutral | 3.26 | 2.99 | 3.29 | 4.31 | 3.00 |
| Personal | 3.26 | 2.99 | 3.29 | 4.31 | 3.67 |
| Spread | 3.26 | 2.99 | 3.29 | 4.31 | 3.34 |
| Rest | 3.73 | 3.53 | 3.88 | 5.27 | 3.86 |
| Pinch | 8.74 | 3.43 | 4.26 | 6.04 | 3.59 |
| Fist | 9.28 | 8.74 | 8.88 | 9.53 | 5.92 |
| Reach | 3.26 | 2.99 | 3.29 | 4.31 | 3.03 |
| Hook | 8.74 | 8.14 | 8.88 | 9.96 | 6.77 |

Curling shortens the force lever and transfers the limiting bend from MCP to PIP in the long fingers. For the straight middle finger the rated result ranges from 2.99 N palm up to 3.38 N tips down and 3.77 N palm down. With the palm up, adding 5 g at the tip reduces 2.99 to 2.94 N. Moving the force line to the hard pad centroid instead raises it to 3.25 N. A local sideways push can saturate the spread axis at only 2.25 N in adverse gravity.

**Mass and mounting.** The bare estimate is 698.0 g, including 520 g of drives, 90.4 g of palm components, 68.5 g of finger and thumb parts, 15.9 g of couplings and 3.1 g of electronics. At rest the centre is (−7.55, 87.26, −14.39) mm from the crease. The largest static gravity moment at the arm face across these poses and orientations is 0.790 N·m in the personal pose, closely followed by 0.787 N·m in neutral. The largest individual gravity torque is 0.0627 N·m on middle spread, with 99.1 g moving downstream.

**Change since the archived 435-part CAD.** The estimate fell about 12.7 g from 710.7 g. The lighter palm frame accounts for 9.6 g. Eight MCP, DIP and thumb IP nut bars are gone and two longer screws per tip replace the arm screws there, leaving each tip link 0.16 to 0.27 g heavier. Drives set three quarters of the mass, so no tip ceiling in the table moved by 0.01 N. The gap between the pinch pads closed from 8.24 to 6.66 mm without making them oppose. The MCP arm narrowed from 10.0 to 9.2 mm. Strengthening the thumb opposition yoke then added 0.028 g (2.108 to 2.135 g). That moved no tip ceiling by more than 0.0001 N.

### Critical load path

For a straight middle finger, palm up, a **2 N** normal probe produces these demands. Axial and radial columns refer to the external flange. The last column is the magnitude of overturning at that face.

| Axis | Distal g | Hold N·m | Axial N | Radial N | Bend N·m |
| --- | ---: | ---: | ---: | ---: | ---: |
| Spread | 99.1 | 0.000 | +2.95 | 0 | 0.318 |
| MCP | 69.9 | 0.247 | 0 | 2.66 | 0.025 |
| PIP | 36.9 | 0.116 | 0 | 2.34 | 0.022 |
| DIP | 7.2 | 0.053 | 0 | 2.04 | 0.019 |

The 127.487 mm spread lever gives 0.637 N·m from **5 N** alone, agreeing with the [packaging estimate](../packaging/README.md). Gravity increases it to **0.700 N·m** and MCP hold demand to 0.558 N·m, beyond rated torque. Even at the 2.99 N rated ceiling the spread face carries 0.444 N·m bending. If the spread face were restricted to 0.25 N·m, this case would stop at **1.47 N**. With a hypothetical 0.50 N·m allowance the MCP would saturate first. Across the six wrist directions at each digit's own rated ceiling, the greatest sampled face bending is 0.479 N·m on little spread in reach, palm up.

### Arm, fastener and fixture checks

[Actual neutral sections](sections.csv) were cut at local Y = 7 mm beyond the output centre. X spans thickness t and Z spans width w. For an incremental tip force alone compute the moment at the cut centroid and nominal extreme-fibre bending stress as `6|Mx|/(t w²) + 6|Mz|/(w t²)` in N/mm². The 1.60 × 9.20 mm middle spread arm sees 61.4 MPa from 2 N dorsal, versus 8.5 MPa on the 1.60 × 9.20 mm MCP arm. Lateral loading reverses the ranking, giving 10.7 and 49.2 MPa respectively. These gross-section estimates omit gravity, torsional stress, contact stresses, fillets, holes, prying and local compliance. They cannot establish a strength margin.

**The thumb opposition yoke is no longer the weak section.** Its rails now blend into the plate, and the 2 N side case fell from 131.4 to 51.6 MPa (the independent arbitrary-direction section check in `engineering/thumb/sections.py` peaks at 54.9 MPa vs 152.6 MPa earlier, and linear 3D root FEA in `engineering/thumb/root_fea.py` gives 52.3 MPa 99th-percentile von Mises vs 99.5 MPa earlier). The highest nominal beam section is again 61.4 MPa on the middle spread yoke. [The arm scan](arm_scan.csv) cuts all 20 machined arms every 0.5 mm from Y = 7 mm with the same separate 2 N increments and the full unsymmetric section inertia.

| Arm | Worst Y mm | Area mm² | Tip load MPa | Side load MPa |
| --- | ---: | ---: | ---: | ---: |
| Middle spread yoke, highest overall | 7.0 | 14.72 | **61.4** | 10.7 |
| Thumb opposition yoke, side peak | 9.5 | 14.53, two pieces | 22.5 | 51.6 |
| Thumb opposition yoke, tip peak | 7.0 | 15.04 | 25.2 | 50.1 |
| Thumb CMC yoke | 11.5 | 10.74, two pieces | 45.0 | 20.0 |

At both thumb yokes the section splits into two webs. The scan treats them as one plane section. Webs bending independently would be stressed more. It also stops before the curved rails reach the next seat, and omits twist, shear, gravity, holes and stress concentration. The lower opposition figure is a change in nominal bending only. Still load-test this yoke sideways. It is not a strength margin.

**Manufacturability and clearance blockers remain separate from this stress drop.** No combined axial/radial/overturning bearing rating exists for the drives, 22 M2 screws still have no assigned SKU, neutral straight Ø3 screwdriver access is blocked on 99 of 222 lanes (including the palm guard over opposition ear screw 2 and index spread loom over thumb MCP output screws 3–5), and individual joint limits do not prevent self-collision (direct `curl`/`straight`/`rest`→`fist` paths still collide and require a staged thumb-first route).

1. First obtain combined axial, radial, overturning and fatigue limits with their reference plane. On a supported fixture, measure runout, output tilt and hysteresis unloaded and under approved combinations approaching the 2 N case. Check for rim rub, face opening and permanent set. If tilt or load capacity governs, investigate a second support and repeat the clearance study.
2. Check the [five-screw face stack](../../docs/mechanics/transmission.md) and four tapped ears for preload retention and slip under combined bending and reversal. At 0.318 N·m a pure couple across the full 10.2 mm bolt circle already has a 31 N force scale. Actual screw tensions require a joint stiffness and preload model. The blank sixth position, actual contact patch and clamp stiffness matter. Check printed bridge creep and pull-through at the nut bar and seat screws.
3. Weigh each link and measure holding torque, drag and temperature in both directions with the harness and each cover fitted. Use a load cell at a measured line of action. Repeat neutral middle and thumb opposition first, then curled PIP cases. Refit mass and torque budgets before a multi-contact grasp trial.

## What each force means

A rigid wrist supports one loaded digit at a time. The force **on the finger** points along the distal link's +Z, opposite its palmar pressing direction. The nominal line passes through the finished tip landmark. It approximates a pad normal, which can differ from the actual surface normal. The pad sensitivity uses the [CAD centroid](pads.json) of the largest palmar plane on each exposed printed core or its removable grip. A shift along the force leaves torque unchanged. A separate side disturbance acts along local +X at the landmark. A small moment arm can give an implausibly high torque ceiling, especially in that side case. Contact stability, motion limits and structural capacity still apply.

The [shared kinematics](../../handcad/skeleton.py) supply all origins, signed axes, frames and landmarks, including the thumb offset and roll. Named poses come from [the configuration](../../config/skeleton.json). Two additional joint-space tests use degrees in chain order.

| Pose | Each long finger | Thumb | Purpose |
| --- | --- | --- | --- |
| reach | 0, 40, 0, 0 | 25, 10, 0, 0 | Inclined press with long lever |
| hook | 0, 5, 85, 55 | 25, 15, 50, 45 | Check transfer to distal joints |

All poses satisfy individual joint limits and the baseline coupled hard-collision guards (`little_mcp + little_pip ≤ 180°`, and `thumb_cmc ≥ 0°` when `thumb_opposition > 15°`). In the personal pose the shared motion check flags ring and little convergence of 0.652° against the 0.4° screening threshold. Collision-free access and contact are unverified. In particular, **pinch** separates the index and thumb landmarks by 4.00 mm. The two selected palmar flats have a minimum boundary-to-boundary separation of 6.66 mm and their normal directions are 79.1° apart. These are trimmed faces, so the distance says nothing about clearance elsewhere on the tips. Equal opposing forces would need 180° and a shared line of action for frictionless two-point equilibrium. Neither the lower fingertip ceiling nor a sum of individual forces establishes grip force, object retention or payload. A grasp calculation needs measured pad locations, compliance, contact normals and friction, an object wrench and simultaneous drive limits.

### Torque balance and bearing demand

For a joint through `o` with signed unit axis `a`, the point Jacobian column is `a × (p − o)` in metres per radian. For each moving subtree form `h = Σ m(c − o)` in kg·m, including all distal drives. Gravity is 9.80665 m/s² in the chosen down direction. With contact direction `n`, external torque is `b + sF`, where `b = (a × h) · g` and `s = [a × (p − o)] · n`. Holding torque has the opposite sign. Given an unloaded hold, increase F from zero until any of the four absolute torques reaches its cap. A joint with zero slope imposes no further constraint. The worst gravity magnitude is `9.80665 |a × h|`. Minimizing each joint's force bound over wrist orientation and taking the minimum gives the worst orientation for the digit, even though different joints attain their maxima in different directions.

Each of 20 [Mosrac J1506 modules](https://www.mosrac.com/products/dexterous-hand-modules/j15-series-cycloidal-module.html) has one [1∶1 coupling](../../docs/mechanics/transmission.md). The internal 100∶1 reduction is already in the 0.35 N·m rated and 0.90 N·m instantaneous output figures. The latter is a numerical comparison only. Hold duration, enclosed stall torque, current sharing and cooling are unknown. The 0.14 and 0.21 N·m cases are assumed 40% and 60% budgets. No extra gear gain, friction credit, cable or cover drag, acceleration, impacts or hard-stop reactions are modeled.

At each axis resolve the distal resultant `R = Σ m g + Fn` and moment `M = h × g + (p − o) × Fn` about the module centre. With `u` along drive +X toward the output, the signed axial force is `u · R`, radial force is `|u × R|`, and bending is `|u × M|`. The centre estimate includes the joint's moving rotor. For the external flange load remove that rotor's weight and moment, then shift to the face by subtracting `(0.00955 u) × R_external`. These are applied loads. Support reactions reverse sign. The bearing plane, spacing, preload, internal transmission forces, load sharing and allowable combined loads are unknown. Neither reference plane predicts individual bearing reactions or life.

To test sensitivity to the missing rating, `flange_025_N` and `flange_050_N` solve for first crossing of hypothetical 0.25 and 0.50 N·m face bending limits across the four joints. For gravity bending vector B and bending per newton C, solve `|B + FC|² = limit²` for the positive boundary. These columns consider bending alone. Take the smaller of this threshold and the desired torque ceiling for a combined screen. The trial values have no OEM approval.

### Mass basis

The [ledger](masses.csv) uses the neutral mechanism solids, one row per included CAD instance. Volumes are mm³ and centres are local to the named link in mm. Density in g/cm³ times volume divided by 1000 gives grams. A blank density means the CAD metadata provided grams directly. Each [drive](../../docs/mechanics/drives.md) contributes 26 g once, using the CAD's estimated 23.59 g stator and 0.01 g contacts on the parent plus 2.40 g rotor on the child. All centres use solid centroids, including the motor envelopes. Only total motor mass is published. Fixed palm mass affects wrist reactions alone.

Use 2.81 g/cm³ for [7075 stock](https://gleich.de/wp-content/uploads/2023/11/Data-Sheet-ALPLAN%C2%AE-7075.pdf) and 1.23 for [Anycubic PETG](https://store.anycubic.com/products/petg-filament) at full CAD volume. Printed parts may be lighter with sparse infill. Small hardware, board and PET insulator densities are explicit screening assumptions in [masses.py](masses.py), consistent with the [simulation estimates](../../simulation/mass.py). Simplified threads, inserts and assumed internal distributions introduce errors. Excluded are all three optional covers, reference loom, taps and connector envelopes, additional controls, adhesive, wrist-side mating hardware and payload. Only the board and strap are included from electronics. The omitted electronics are 55 envelopes totalling 7.0 cm³. [The audit](audit.json) fills them at two invented densities, 1.5 and 3.0 g/cm³. Total mass would become 708 or 719 g and the lowest rated tip force 2.988 or 2.985 N. This tests sensitivity only. No harness has been weighed.

The export contains **222 screws and 28 threaded inserts**. Of the screws, 22 M2 pieces have no SKU assigned. The +5 g sensitivity adds a hypothetical point mass at the loaded digit's tip.

## Reproduce and inspect

From the HAND20 root with project dependencies installed, run

```sh
python -m engineering.loads.statics --refresh
python -m engineering.loads.arm_scan
python build.py --variant mechanism --pose neutral --final --out output
python -m simulation.check --manifest output/manifest.json --full-hull --out .work/full
python -m engineering.loads.audit --manifest output/manifest.json
python -m unittest engineering.loads.test_statics -v
```

The refresh rebuilds the bare CAD and arm cuts. The audit ties the ledger, simulation inertias and strict export together and records source hashes. A test fails when the CAD sources, ledger or inertias no longer match it. Omit `--refresh` to reuse the committed mass ledger and pad data with the current skeleton. Use `--out DIR` to write elsewhere. Recheck the summary after changing geometry, mass inputs or joint angles. Tests differentiate all 20 tip Jacobian columns and whole-hand gravitational work in four poses, isolate the two downstream motors about the middle MCP, and check face translation, torque signs and equilibrium at saturation.

| Data | How to read |
| --- | --- |
| [forces.csv](forces.csv) | N and first limiting joint per pose, wrist orientation, digit, direction and torque budget. Worst orientation is analytic at each budget. |
| [bearings.csv](bearings.csv) | Each output in gravity alone, a 2 N tip probe, an imposed 5 N example and that digit's rated torque ceiling. Moments in N·m. Gravity torque and signed lever use joint-positive axes. Axial sign follows the output face. |
| [sections.csv](sections.csv) | Neutral middle arm cuts under separate 2 N dorsal and lateral increments. Local moments in N·mm. |
| [arm_scan.csv](arm_scan.csv) | Every machined arm at 0.5 mm steps, with area, separate pieces, local moments in N·mm and gross bending stress. |
| [audit.json](audit.json) | Source and data hashes, hardware counts, ledger-to-simulation agreement and the omitted-mass sensitivity. |
| [wrist.csv](wrist.csv) | Full bare mechanism centre of mass in metres and gravity moments at the crease and y = −25 mm mounting face. Worst mount moment spans all orientations. |

Down directions in wrist coordinates are little (+X), thumb (−X), tips down (+Y), tips up (−Y), palm up (+Z) and palm down (−Z). The 2 N and 5 N examples are imposed even where they exceed available torque.
