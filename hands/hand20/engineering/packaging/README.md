# HAND20 baseline packaging review

This covers the **baseline** hand only. The narrower [Slim profile](../../slim/architecture/contract.md) has different knuckle spacing, thumb base, links and limits, and nothing below applies to it.

The nominal baseline CAD fits 20 J1506 drive models. Named poses, four test pinches and single-joint sweeps found no hard overlap and at least 0.4 mm between parts that move relative to each other. Two combined poses within the individual joint ranges produced solid interference.

Bearing capacity, load, heat, wire flex, tolerances, covers and motion between samples are not established. This review approves no operating current, power, torque or duty cycle.

## Two candidate limits for follow-up

| Joint combination | What hits | Clear in the samples |
| --- | --- | --- |
| Little MCP, PIP and DIP all near their limits | Fingertip enters its own spread motor by 539 mm³ | Little MCP + PIP ≤ 180° |
| Thumb CMC near −15° with opposition above 15° | Straight thumb hits finger motors, bent thumb can hit the spread motors | CMC ≥ 0° once opposition passes 15° |

- **Little finger:** the largest clear PIP is 110° up to MCP 70°, then 105, 100, 97.5, 92.5 and 87.5° at MCP 75, 80, 85, 90 and 95°. This holds for DIP 0 to 80° and spread −18, 0 and 18°. The other three fingers clear their full bend range in the same test.
- **Thumb:** the smallest clear CMC is −15° at opposition 0 and 15°, −7.5° at 30 to 60°, −5° at 75° and −2.5° at 85°. The rule adds margin. The fingers were straight, so a closed hand needs its own check.
- Steps were 2.5° for the searched joint and 5 to 40° for the others. These are model limits, not tested stops.

The baseline `fist` pose uses little MCP 72° and PIP 85°, so it already meets the first rule.

## Clearance of the published CAD

Source: `handcad` with mounts v1.5, palm v2a and the thumb with thickened opposition rails. [baseline.json](baseline.json) holds the source hash and every sample.

| Check | Closest hard gap |
| --- | --- |
| Neutral, personal, spread, rest, pinch, fist | More than 1.6 mm between digits, and between digits and palm |
| Four test pinches, rigid parts | 1.35 mm at the little fingertip, others above 1.6 |
| Four test pinches, soft thumb grip to finger | 0.66 to 1.37 mm. They approach but do not touch |
| Each joint alone, five angles across its range | 0.60 mm, link to motor barrel |
| A motor's fixed rim to its own output stack | 0.05 mm, as modelled. Real runout is unmeasured |

**Neighbouring fingers.** Hard parts have room, wires do not. Straight index and middle fingers closing on each other give:

| Total closing angle | Hard gap | Nominal wire gap |
| ---: | ---: | ---: |
| 0.4° | over 1.6 mm | 1.29 mm |
| 0.8° | over 1.6 mm | 0.68 mm |
| 1.6° | 1.52 mm | touches |
| 2.4° | 0.13 mm | overlaps |

Keep the 0.4° closing limit until real wires are fitted. It protects the wire zone, not the metal. The `personal` pose closes ring and little by 0.65° and still has 1.49 mm to the nearest nominal wire.

## Width

| | mm |
| --- | ---: |
| Finger stack including the reserved 3.15 wire zone | 25.85 |
| Left between stacks at 27 mm pitch | 1.15 |
| Knuckle row with 1 mm outer covers | about 109, against 92 personal |

There is no room for covers between neighbouring fingers. Full side covers with 1 mm of air would need 28.85 mm pitch. The earlier 23.1 mm stack was a proposal and is not in this CAD. Slim takes that route separately.

## Loads

A 5 N palmar push on a straight middle fingertip puts 0.64 N·m of tipping load on the spread output. The J1506 drawing gives no bearing rating. Use the [load study](../loads/README.md), which includes gravity and CAD mass, for joint torque, mass and wrist moment. It replaces the 0.96 kg estimate given here before. `results.json` keeps only gravity-free leverage figures. They are not holding loads.

The little PIP to DIP web has about 2 mm available. The rectangular estimate is 120 MPa at 0.9 N·m, so keep that link metal.

Electrical and thermal questions belong to the [electronics study](../../electronics/limits.md). No heat figure is given here.

## What changed in this revision

- The box model missed up to 8.49 mm³ of the v1.5 beam screw heads, 0.05 mm of the printed beam and parts of the spread, opposition and CMC links. The boxes now cover all of them.
- `envelope_check.py` tests all 114 rigid finger, thumb and seat solids, up from the bend links and tips. Its pass limit is 0.01 mm³, down from 0.5, with no padding.
- Clearance results now come from the real solids in `baseline_check.py`. The boxes remain for early screening only.
- The earlier statement that the current limits clear was **wrong for combined joints**. It came from moving one joint at a time.
- The 1.15 mm gap was described as hard. It includes the reserved wire zone.

The 23 mm thumb drop still stands for this palm. The box study found the four pinches clear at 23 mm and palm contact at 21 mm. That comparison uses a simplified palm floor and does not judge Slim's tilted base.

## Rerun

From this folder, with Python 3.12 and CadQuery 2.8:

```sh
timeout 90 python -B envelope_check.py ../..
timeout 1200 python -B baseline_check.py ../..
timeout 170 python -B analyze.py --handcad ../..
timeout 180 python -B test_packaging.py
```

The tests fail if the hard-hand `handcad` files or the skeleton change after `baseline.json` was written. That is intended: rerun the check, then review this page.

Not covered: skins, wire flex, contact between parts of the same link, closed-hand thumb sweeps, spread combined with every bend, and paths between samples. The [clearance checker](../../verification/clearance/README.md) handles motion paths and same-link fits.
