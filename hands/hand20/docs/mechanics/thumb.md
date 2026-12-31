# Right thumb

The [thumb](../../handcad/thumb.py) starts at the moving face of the opposition drive. Four independent 1:1 outputs turn the thumb. The first two split webs connect nonparallel drives, the third carries the IP motor, and the fourth carries a removable tip. Each metal link is machined in one piece from the flat output land to the next support. The open windows and rounded rails leave room for the return stroke.

## Datums and parts

All dimensions are in mm. In each stationary drive frame +X points out of the rotor and +Y runs distally at zero bend. The [skeleton](../../config/skeleton.json) supplies both drive transforms for each bridge. In the palm frame +Z is dorsal. The opposition output points down, toward the palm side of the hand.

| Moving link | Carried feature at zero input | Construction |
| --- | --- | --- |
| Opposition | CMC centre at (23, 24, 0) in opposition drive coordinates, −90° about local Y | 9.4 wide root neck, paired swept rails and rear-open CMC cable saddle |
| CMC | MCP centre at (0, 24.378, 0), −70° about Y | Two unequal rails carry the rolled plate. The short rail turns onto its near edge. |
| MCP | IP centre at (0, 30.815, 0), parallel axes | [Shared](../../handcad/mounts.py) slotted yoke with a returning cheek |
| IP | Finished tip at (0, 28.396, 0) | Metal arm, bolted PETG core and removable cast grip |

The 23 drop is measured along the palmar output. The −70° clocking is built into the CMC web. Both are fixed. The motor's internal bearing supports each moving arm.

The thumb group contains **20 parts**. Machine three yokes and one IP arm in 7075-T6, print one core, cast one grip, and buy twelve M1.6 × 4 rear screws plus two M2 × 16 button screws. The [palm](palm.md) supplies the opposition seat and its four rear screws. Count the four [motors](drives.md), four rings and twenty shared [output screws](transmission.md) separately.

Use the flat root as the first machining datum. For the two clocked yokes, rough the through windows from both sides, support the thin rails while finishing, then index to the actual next seat normal to finish the registration face, holes and bore. Mask both lands and bores during graphite anodising. Check cutter reach, internal radii and holding strategy with the shop. The 3D and face curves on the swept webs can differ by nanometres. The builder measures spline residuals and updates edge tolerances on private copies, with a 0.00001 mm ceiling on measured deviation. This is a CAD consistency check, independent of manufacturing tolerances.

## Assembly and removal

1. Gauge the unpowered parts. The 2.50 plate spans X −1.75 to +0.75. Feed each bend motor from +X. The Ø16 rear barrel passes through Ø16.40, and all four ears stop on the plate. Centre with a removable fixture. The 0.20 radial play alone cannot locate the motor.
2. Fit four NBK SNZCXS-M1.6-4 screws from −X through the Ø1.90 clearances on the Ø19.20 circle. The nominal 1.50 engagement includes the tip lead. A 40 long Ø3.10 driver gauge clears the rear lanes but leaves only 0.05 beside the barrel. A Ø2.50 straight T4 blade leaves 0.35. Keep the holder behind the barrel.
3. Work back from the tip with the covers and leads off. Put the 1.50 adapter and 1.60 output root on each front face. The five M1.6 × 5 screws share the Ø10.20 pattern. Clock the missing station toward local +Z. The uncounterbored root spans X 11.05 to 12.65. Use the Ø3.00 front lanes before adding neighbours.
4. Clamp the IP print to its +X cheek from −X. The two M2 × 0.4 × 16 buttons run at Y 15, Z ±2.25 through pitched-roof Ø2.30 passages. Each reaches 2.40 into metal. The CAD thread envelope gives the major diameter. Use the shop's tap drill. Check actual stick-out, head bearing and PETG creep.
5. Press the grip's two tapered buttons up from the palmar flat, then seat the curved toe and +X return against the core. Check both shoulders from the dorsal side. Fit the cover last. For service, lift the cover off the oval post, release the buttons from above with a blunt tool, peel back the grip and withdraw the two transverse screws. The tip can come off with the IP motor still seated. For motor service, disconnect the harness, remove the front fasteners and separate the link before undoing the ear screws.

**On the assembled hand**, remove the covers and palm guard first. Set opposition to −10° with every other joint at zero. This opens all 38 straight tool paths in the model, including the four base screws. In neutral, the guard blocks opposition ear screw 2. The index spread loom crosses the paths to MCP output screws 3, 4 and 5. Path 4 also grazes the index spread housing. The service check includes the motors, fasteners and reference loom. It uses 40 long Ø2.50 T4 blades and Ø2.00 shafts for the tip hex keys. Check the handles, bit holders and real cable slack separately.

Measure the usable threads, bearing imprint, runout, clamp retention, allowable motor moment and slip under reversing load on a sample. No torque, fatigue life or load rating follows from these dimensions.

## Opposition shoulder under a side load

The swept rails start blending into the root at Y 8.25, before the U opening. This adds about 9.85 mm³ of aluminium, or 0.028 g. The [section check](../../engineering/thumb/sections.py) cuts the actual yoke across drive Y and integrates both webs together. It applies 2 N along local X at the neutral skin landmark (23, 107.589, 0). At Y 11 the moment is 193.18 N·mm. The calculation includes the product of inertia because the two rails are skewed.

| Section at Y 11 | Earlier narrow rails | Revised rails |
| --- | ---: | ---: |
| Net area (mm²) | 7.285 | 12.881 |
| Centroidal second moment about Z (mm⁴) | 1.189 | 4.697 |
| Nominal outer fibre stress along the beam (MPa) | 137.4 | 49.9 |

The script also evaluates arbitrary directions for the same force, sampling 65 points on each perimeter edge and bounding them with the section box. Across the sampled root, the highest perimeter value was 54.9 MPa at Y 8.55. The earlier design reached 152.6 MPa at Y 10.75. Inspect the start of the blend and both sides of the U opening on the machined part. The cuts assume plane sections and omit local concentrations.

The separate [3D finite-element check](../../engineering/thumb/root_fea.py) clamps the section at Y 6.65 just beyond the boss. It distributes the same 2 N load and its moment over both cut faces at Y 11.75 using nodal surface areas. Total applied force, moment and reactions are checked. It assumes a homogeneous linear material with trial modulus 70 GPa and Poisson ratio 0.33. The reported displacement is the contribution of this 5.10 long region to motion at the remote tip, assuming the rest of the thumb is rigid.

| Target surface edge (mm) | Revised linear tetrahedra | Interior 99th percentile (MPa) | Largest interior value (MPa) | Tip contribution (mm) |
| ---: | ---: | ---: | ---: | ---: |
| 0.430 | 4,230 | 47.2 | 76.5 | 0.308 |
| 0.285 | 11,417 | 50.2 | 86.1 | 0.342 |
| 0.200 | 29,844 | 52.0 | 76.4 | 0.361 |
| 0.160 | 54,817 | 52.3 | 73.3 | 0.369 |

The stress values are von Mises, with element centroids between Y 7.30 and 11.40 to exclude the clamp and load faces. The percentile is weighted by element volume. At the finest spacing the earlier shoulder gave 99.5 MPa at that percentile and 0.657 mm of tip motion. In the revised model the last two refinements differed by 0.7% in percentile stress and 2.1% in displacement. Individual peak stresses remain sensitive to the mesh. The fine mesh volume was 73.216 mm³ against 73.300 in CAD.

These are comparisons at one imposed load. The model omits distal flexibility, bearing and screw compliance, slip, residual stress, fatigue and impact. Before using a load limit, test the full bolted stack and check the shoulder transition under reversing loads. For the separate Slim design, run the section check with `--slim`. Its broad knee replaces the split webs. Check the start of the doubler by the rotor fasteners and the transition into the CMC seat. The rotor supports the flange under the doubler, so a free-beam cut there cannot resolve the actual load transfer.

## Wire path and cover fit

Route the flat 4 × 0.8 loom behind each bend motor. Keep the contact region at X −12.70 to −9.55 clear. At the CMC, guide it through the 5.30 wide, 2.45 deep opening on the incoming web. The guide runs along Y from −10 to −8.5, opens toward −X and is centred at Z +0.25. It ends at X −11.80. The nominal [harness](harness.md) solid clears the guide by 0.609. Leave a service loop for the change in clocking. Test wire bend, rub and pull on hardware throughout the range. The represented spans do not model dynamic bending.

The bend arms turn inboard over the Ø16 barrel at Y 8.60. Full-width material ends at Y 10.25, 8.00 earlier than the original straight strap. The straight outer cheek moves from X 12.65 to 8.85, freeing 3.80. The bend still needs 22.70 across the motor and head, 25.20 with the nominal loop, and 25.95 with the conservative reservations. Keep a fixed R11.95 dome at X ≤ 6.25 and cut around the incoming webs. The rolled MCP seat flares beyond the CMC cheek, so use the actual sweep there. A narrower drive stack would require a different root and lead termination.

The hard tip ends at Y 26.396, 2.00 short of the skin landmark. The 6 × 4 oval lip is centred at Y 22.396 and reaches Z 6.20. Keep the cover clear of the grip or fit it flush. The 1.10 palmar layer ends at Z −6.50. The side reaches X 9.30 near Y 18.90, Z 1.50. The central nose and the oblique pinch corner replace material in the original core. A sloping dorsal lip preserves the end datum. The grip has no raised ribs.

## Fabrication check

Print the graphite core with its palmar flat down (local −Z) and post up. The transverse holes have 46° roofs. Check both with a pin after cooling. At X ±3.15, Y 18.40, verify the Ø2.52 through holes and Ø3.40 counterbores 1.60 deep. The nearest nominal web to a transverse bore is about 0.90. Cast the grip separately in white polyurethane, initially Shore A 55. A split flexible mould must release the two integral Ø2.24 stems with Ø3.08 heads. Their shoulders have 0.10 nominal axial play. Try a button and hole coupon before casting the complete grip. Test tear, retention, sliding friction and permanent set.

The offline [Kobra X plan](../../printing/README.md) used a 0.4 nozzle, PETG, 0.16 layers, four walls, 40% infill and an outer brim. Slicer Next 2.0.0.3 estimated **1.63 g and 14 min 32 s**, also after reopening the project. The 72 model layers needed no supports. The geometry screen found no isolated starts or narrow sections at 0.42 or 0.84. Review the slicer's bed-temperature and timelapse warnings and exclusion-triangle message. Check the actual spool, bed keep-outs, first layer and fits before use. This was a virtual slice only.

## Reach and contact

In the personal, spread and rest poses the thumb landmark lies 0.002, 0.023 and 0.016 from the corresponding rounded [reference points](../../config/skeleton.json). These numbers compare models. The original hand measurements were photographic estimates.

In the named `pinch` pose the skin-tip landmarks are **3.996 apart** and the two palmar axes are 79.14° apart. The actual closest surfaces are the oblique grip corner and the index core. The measured air gap is **2.301** between trimmed faces, with their local outward normals opposed at 180°. The local witnesses are (4.692, 25.081, 4.222) on the thumb and (−3.904, 21.946, −5.032) on the index. The hard cores clear by 3.921. This is an approach at the corner. It does not establish broad pad contact or a stable pinch.

For a bare bench comparison, the [verification script](../../engineering/thumb/verify.py) also tests a 2° increase in opposition, 2° decrease in CMC bend and 1.75° increase in index DIP from `pinch`. That brings the grip within 0.014 of the index while leaving 1.093 between the cores. Measure cover thickness and compression before selecting the stop. The shared pose and axes are unchanged.

The [packaging study](../../engineering/packaging/README.md) supplied four more approaches. The following table gives the original angles in degrees and a closer trial changing only the target finger's MCP angle. The other three fingers use (0, 15, 20, 10). Finger order is spread, MCP, PIP, DIP. Thumb order is opposition, CMC, MCP, IP.

| Target | Finger | Thumb | Initial grip gap | Closer MCP | Grip gap | Hard gap |
| --- | --- | --- | ---: | ---: | ---: | ---: |
| Index | 0, 18, 49, 76 | 33, 11, 0, 0 | 0.657 | 18.95° | 0.043 | 1.009 |
| Middle | 0, 22, 55, 77 | 48, 13, 0, 0 | 1.089 | 23.45° | 0.057 | 1.075 |
| Ring | 0, 22, 55, 80 | 64, 11, 0, 0 | 1.365 | 24.20° | 0.044 | 1.064 |
| Little | 18, 29, 57, 69 | 85, 9, 9, 0 | 0.916 | 30.65° | 0.046 | 1.103 |

The closer trials all approach the soft nose first. The target surfaces are separated in the bare model. The small gaps fall below the 0.4 running-clearance screen and practical print tolerances. Treat these as calibration cases only. The little trial uses full opposition and little spread, and the ring trial uses full DIP travel. No margin remains on those axes. Keep the present CMC drop and roll for this configuration.

As a separate check of just the two terminals, advance the target MCP by 0.20° from each closer case in the model. The resulting soft common volumes are 0.0145, 0.0237, 0.0375 and 0.0135 mm³ in table order. The hard gaps remain 0.877, 0.922, 0.935 and 1.038. This brackets first contact on the soft nose. The intentional overlap is a test condition only. It gives neither a force nor an allowed compression.

## Geometric checks

* The ten regressions in `tests/test_thumb.py` (source repository) cover link ownership, independent actuation, exact solid validity, shoulder sections, a constant-strain tetrahedron, 16 × 16 ear and Ø16.40 barrel insertion, driver probes, the rounded cable passage and its occupied mouths, the grip and screws, and named poses.
* The full CMC sweep sampled **81 positions** from −15° through +65° in 1° increments. No positive common volume was found against the opposition yoke or CMC stator. The minimum respective gaps were **1.473 and 0.600**, including at 57° and 65°. The moving web also clears fixed, rotation-invariant cylinders of R12.45 over X −2.15 to +2.65 and R12.20 over X −14.20 to +6.25. Those cylinders cover only their specified regions.
* Strict export recovered all 20 solids with matching names and colours in STEP. Largest volume change was under 0.00003 mm³. The largest STL volume deviation was 0.396% on the cast grip. A separate CGAL check on 110,206 triangles found zero self-intersections within the 20 watertight meshes. Use STEP for the metal interfaces.
* All native shapes passed exact curve checks. OpenCascade's additional self-intersection operation aborted on the curved MCP yoke, PETG core and grip in native form. After STEP readback the self-intersection operation and standard validity checks passed on all 20. A separate exact curve check then flagged the three yokes, core and grip. The largest measured curve residual was 0.00000371 mm, with at most 0.00000119 mm excess over an edge's imported tolerance. Verify the imported faces in CAM.
* The 431-part mechanism has 8,410 pairs containing at least one of the 20 thumb parts. The six named poses and five intermediate samples on each path out of neutral gave 31 configurations. Bounding boxes and repeated relative placements reduced the work to **2,471 exact comparisons**. There was no positive common volume, no missing mate and no hardware mismatch. The smallest moving clearance was **0.600** at a returned arm and its own motor. The overall report still requests review because ring and little spread convergence exceeded 0.4° at the last three samples toward `personal`, reaching 0.652°.
* A second check selected all parts riding on the four thumb links, including their drive and routing components. It covered the eight table cases, the closer index pinch and opposition at −5° and −10° with all other joints zero. The 875 distinct comparisons across these eleven configurations found no rigid failures. Eight results need review. Five correspond to the intended small grip gaps. The CMC, MCP and IP looms run 0.198 to 0.200 from their respective stators. Verify insulation, strain relief and bend fatigue before powering the hand.

## Repeat the checks

Run from the hand directory in the CAD environment. The export and layout commands produce files locally. The plate command below arranges the core only. The optional full reach check in the second command also tests the driver paths.

```sh
timeout 180 python -m unittest discover -s tests -p test_thumb.py
timeout 1500 python -m engineering.thumb.verify --assembly --cache .work/thumb-pairs.sqlite
timeout 180 python -m engineering.thumb.sections
timeout 240 python build.py --module thumb --pose neutral --final --out output/thumb
timeout 180 python printing/plan.py --export output/thumb --down thumb_ip_tip=-z --out output/thumb-plate
timeout 2900 python -m verification.clearance --jobs 1 --pose all \
  --motion neutral:personal --motion neutral:rest --motion neutral:spread \
  --motion neutral:pinch --motion neutral:fist --steps 7 --near-mm .61 \
  --focus group:thumb --cache .work/thumb-pairs.sqlite --all-results --out output/thumb-clearance
```

For the optional finite-element comparison, use the CAD environment with libigl 2.6.3 including TetGen and PyMeshLab 2025.7.post1. Run `timeout 600 python -m engineering.thumb.root_fea --fine` for all four meshes. Omit `--fine` for just the first two. The finest direct solve used about 3 GB of memory.

The fit and reach checks use the baseline mechanism with its reference loom and palm guard unless a removal is specified. They exclude the three cosmetic cover sets, assembly tolerances, cable forces and contact mechanics. A clear sample does not certify a continuous trajectory or every combination of individually valid joint angles.
