# Thumb CMC equilibrium on HAND20 R120 L8

**Hold for interpolated rest and physical qualification.** The frozen B1-S3
wire bank and all named and staged CMC commands passed the sampled rest
screen. Three interpolated midpoints failed. This distinction matters for
anyone using a displayed wire shape as a stationary equilibrium.

## Registered replay

This check uses the −120° roll and +8° seat lift. The profile hash starts
with `065c7ac1`, the skeleton with `f73037e5`, the G1 motion guard with
`0a9e0f6a` and the wire stamp is `0ba8aacb2a20a409`. [current.py](current.py)
checks the full identities of these sources, the bank, the summary, the
solver and the registered waypoint and contact tables before measuring.
It also checks the four free lengths, both clamps, their tangents and the
reversed receiving row. It neither writes nor re-solves a replacement bank.

| Sample | Result | Largest displacement |
|---|---|---:|
| 11 stored stations from −15° to 65° | 11 at rest | 0 mm |
| Continuation from −15° and then separately from 65° | 22 settled on the bank branch | 0.001229 mm |
| 13 distinct CMC commands across named poses and all 44 paths | 13 within the rest limit | 0.018452 mm |
| 10 midpoints between bank entries | 7 within the rest limit, 3 refused | 0.022561 mm |

For the rest check, re-pin and relax the curve against both motors and seats
without synthetic rear walls. Measure displacement from the original curve,
including any pin movement. The force target is 1e−6 and the existing maximum
residual is 1e−5. Rest requires **less than 0.020 mm** of movement. For the
branch check, carry each prior settled curve into the next angle, resample
each wire at 120 points and reject a distance above **0.25 mm** from the
stored curve. A low force residual alone cannot establish either property.

The 204 waypoint occurrences include both fan settings and the near-pregrasp
stages. Each transformed `loom_thumb_mcp` was checked against its local CMC
curve. The tightest stored centreline bend was 5.55544 mm at 65°, above the
5.2 mm kinematic floor. Minimum stored jacket spacing after subtracting OD
was 0.03533 mm. Stored and sampled G1 free spans stayed 0.170 mm inside the
strict 10.85 mm plane in both motor frames. These are sampled nominal values.
The G1 chords use the guard's 0.002 mm sag setting.

## Refused interpolation probes

| CMC angle | Maximum movement on relaxation | Verdict |
|---:|---:|---|
| −11° | 0.022561 mm | Hold |
| −3° | 0.021484 mm | Hold |
| +5° | 0.020399 mm | Hold |

The 44 paths span 2.4172° to 59° at this joint. **39 paths cross +5°** between
waypoints. The two negative probes lie outside these paths. A fresh solve at
+5° can settle even though the blend fails. The midpoint check does not bound
all intervening angles or show a hard collision. Use the full-precision
`moved` fields in the JSON. The historical verdict strings round to 0.01 mm.

This study leaves the wider harness holds intact. Five of fifteen crossings
exceed the rear plane. Jacket contact risks, B1-S2 foil interference and
zero B1-S3 doubled-growth reserve at T18 remain open. No cut, assembly,
powered motion, flex life or physical release is authorized. See the
[retention probes](../../engineering/cmc_retention/README.md).

## Reproduce from the hand20 root

Use a new report filename. The CLI writes the measurements and exits **2**
for any refusal. The tests also require the rejection controls to work.
A passing test suite does not clear a refusal in the report.

```sh
python -m pytest -q verification/cmc_equilibrium engineering/cmc_retention
python -m verification.cmc_equilibrium.current --out cmc-report.json
```

## Why the old replay failed

The archived 65° curves were formed with different clamps and 33.70–34.20 mm
free lengths. Their pin and tangent mismatch alone is 13.6300 mm against the
registered row, before relaxation. Applying the new boundary conditions to
those arrays produced the misleading 25.37 mm displacement. The new replay
rejects these inputs before solving. It uses only the registered 53.28–59.35 mm
bank for live tests. The wrong-reference test deliberately supplies a warm
start to test rejection. It makes no claim that a second current branch exists.

[test_archive.py](test_archive.py) binds the original [results](results.json),
[travel log](travel.csv) and [65° fixtures](shapes65.npz) by full SHA-256.
It checks their recorded outcomes and geometry-independent distances and radii.
All seven historical rest refusals and seven branch refusals are retained.
No historical pose is re-relaxed to make an assertion about current hardware.

<details>
<summary>Archived study at 0404b41c. Historical observations only.</summary>

The original report had SHA-256
`49ea7fc6f4c7b40f7a76307165f5e942d46fc70b912470db5cf5e50eb341961d`.
The following numbers apply only to that archive.

All radii are to the wire centreline, for 0.63 mm wire. "Past the zone" is how far the wire surface stands beyond the 1.70 mm rear zone, measured from the motor back.

### Findings

1. **The released shapes had not come to rest.** The solver stopped after 250 steps per angle. Seven of the 11 stored angles, 1° to 49°, are up to 4.43 mm from where they settle.
2. **The released shapes lean on a wall that does not exist.** The solver holds the wires behind two flat planes, 1.30 mm from the motor backs. No part is there.
3. **Without those planes the wires leave the rear zone at every angle**, by 0.21 to 1.14 mm. The worst is at -15°.
4. **Loose wires can rest in two different shapes** from about 35° to 65°, up to 0.96 mm apart. Which one you get depends on the direction of travel. A small force residual does not show this.
5. **No four-wire layout was found that stays in the zone without a retainer.** One wire alone can.

| At 65° | Held by the planes | Loose, first shape | Loose, second shape |
|---|---:|---:|---:|
| Radius, 44 nodes | 5.36 | 5.81 | **5.50** |
| Radius, 66 nodes | 5.07 or 5.13 | 5.95 | 5.73 |
| Radius, 88 nodes | 5.30 | 6.04 | 5.85 |
| Past the zone | -0.40 | +0.54 | +0.61 to +0.70 |

The archived study used **5.50 mm** loose and 5.07 mm held at 65°. The inner radius is then 8.2 and 7.5 wire diameters. Our own static screen asks for 4. No supplier limit covers this moving bend.

### What was run

- 44, 66 and 88 nodes, every 2.5° from -15° to 65°, opening and closing, with and without the planes. All 396 solutions settled below 1e-5. See [travel.csv](travel.csv).
- 44 and 88 nodes agree within 0.19 mm with the planes and 0.28 mm without, when followed upward.
- With the planes, opening and closing agree within 0.16 mm at 44 and 88 nodes. At 66 nodes they end 0.73 mm apart, so two shapes exist there too.
- Random 1.5 mm bows of loose wires at -15°, 25° and 65° came back to the same shape within 0.07 mm. There were only 4 to 11 tries per angle, and they did not find the second shape at 65°. The closing runs did.

### Clearance

Checked in 14 named poses and 7 angles against the thumb, palm and motor solids, and against the released shapes of the other wires. Finger solids were included for hero, open, reach and hook only.

| Smallest gap, mm | Held, settled | Loose |
|---|---:|---:|
| Motor cans (the clamped ends sit here) | 0.49 | 0.46 |
| Next wire bundle | 0.47 | 0.58 |
| Seam glove, neutral / hero | 0.49 / 0.40 | **0.10** / 0.40 |
| Pearl skin, neutral / hero | 0.64 / 1.44 | 0.64 / 1.44 |

- No hard part is touched. The Plate thumb and palm pieces are nowhere near.
- The Seam glove is the sensitive cover. Other poses were not measured here.
- The wire that touches the Pearl skin at the thumb base belongs to the opposition joint, not to this one.
- Not included: solder taps, clips, taps on real motors, and re-solved neighbouring wires.

### Bending strain

The largest change in bending at one wire point over the full travel is 0.155 per mm loose, or 0.252 held. For loose wires that is a strain range of about 1.0 % in a 0.127 mm strand that slides freely, 0.4 % in a 0.05 mm strand, and up to 2.9 % if a 7 x 0.127 mm core acts as one solid piece. These are geometry only. They ignore twist, friction and set, and give no cycle life.

**If the joint overruns to 68.2°**, the radius falls to 5.55 mm loose in the first shape, or 5.07 mm held. The second shape was not followed past 65°.

### A layout that needs no retainer

744 layouts were screened one wire at a time, then 18 with four wires. Clamps had to stay on the motor back and off the neighbouring clamps. One middle wire alone reached 0.26 mm inside the zone. The best settled four-wire layout still stood 0.45 mm past it, with a tighter 5.25 mm radius. This was a limited search, so it does not prove that none exists.

### Archived alternate wire data (`route168`)

The CMC shapes in `shapes.npz` `2027d8b5...` pass. All 11 are at rest and within 0.20 mm of this study. Blends between stored angles are off by up to 0.23 mm and by up to 0.09 mm in zone overshoot, below 10°. The file holds only the first shape, so its 5.81 mm is not the lower bound.

The straight-tail export `d5934481...` follows the wires. It reads 5.80 to 5.81 mm at 65° at any step size.

</details>
