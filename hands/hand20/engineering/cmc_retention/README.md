# Thumb CMC retention on HAND20 R120 L8

**Physical hold. Do not cut, install a keeper or power the hand from this study.**
This check covers only B1-S3, the four wires between T18 and T19. The route
is `thumb_cmc` and the corresponding part is `loom_thumb_mcp`. The live wire
stamp is `0ba8aacb2a20a409`. The CMC motor has the −120° roll and +8° seat lift.

## What changed

The old expectation that the T19 jacket projects more than 0.60 mm past the
11.25 mm zone at −5.39° came from an earlier fixture. Its report recorded
maximum excursions over a sweep. It did not preserve a per-angle trace for
that assertion. The old recommendation to shorten the wire is withdrawn.

The registered clamp headings are 27.507° and 86.541°. The receiving row
reverses the four signed offsets. The assigned free spans are 53.281922,
55.271130, 57.294061 and 59.347933 mm. These are model inputs. Actual leads,
termination lengths and any assembly allowance need their own measurements.

The replay starts at 25°, continues to 5° and ends at −5.39°. It independently
seeds and settles all four wires with the real motor and seat constraints.
It uses 44 nodes per wire, 0.63 mm nominal OD and a force residual limit of
1e−5. Nominal mode has no artificial rear walls. The explicit plane control
adds the two diagnostic walls.

| Settled case | Last CMC angle | T18 / T19 zone excess, mm | Final minimum radius, mm |
|---|---:|---:|---:|
| Assigned lengths | −5.39° | −0.570 / −0.570 | 9.16289 |
| Sensitivity only, −0.50 mm each | −5.39° | −0.570 / −0.570 | 8.99638 |
| Sensitivity only, −0.50 mm each via 45° | 65° | −0.570 / −0.570 | 5.38727 |

The largest reach includes the clamped ends. Their centres are at 10.365 mm.
Adding the 0.315 mm jacket radius gives 10.680 mm, or 0.570 mm inside the
zone and **0.170 mm inside the stricter 10.85 mm plane**. All nine fresh
stations settled. The −0.50 mm probe gave no extra rear margin. The 65° probe
still has to exceed the original 5.36 mm bend threshold and keep normalized
pull below 0.1 per mm². Its pull was 0.01121 per mm².

A freshly solved 5° case differs from a wire **interpolated** at 5°. The blend
moves 0.020399 mm on relaxation and fails the 0.020 mm rest screen. See the
[CMC equilibrium report](../../verification/cmc_equilibrium/README.md).
The two keeper tests check solid geometry, the bore and adjacent tails only.
There is no new cloth, termination, wear or flex-life qualification here.

The separate harness holds remain open, including five of fifteen crossings
outside the strict plane, jacket contact risks, B1-S2 foil-rim overlap and
zero T18 reserve for B1-S3 under doubled growth. Check actual exit positions,
jacket, pinout, plug, strain relief and foil before any build decision.

## Reproduce from the hand20 root

```sh
python -m unittest -v engineering.cmc_retention.test_cmc_retention
python -c 'import json; from engineering.cmc_retention.model import retention_probes; print(json.dumps(retention_probes(), indent=2, allow_nan=False))'
```

<details>
<summary>Archived cover and keeper study at dddd930d. Historical data only.</summary>

The original report had SHA-256
`53cd3300ddfdeba051f54186de39b39805d215f0b247c7167677d27e1ddcbfa2`.
That study changed model slack from 2.64 to 2.14 mm and examined 33.20,
33.35, 33.51 and 33.70 mm free spans. None of the following measurements
establishes clearance for the registered harness.

### Numbers

Four wires, 0.63 mm jackets, 44 nodes, every angle settled, real motor backs only. Gaps in mm.
"Behind" is how far a jacket stands past the 11.25 mm rear zone edge at either motor.

| Case | Seam open | Seam neutral | Seam pinch_index | Seam rest | Seam personal | Tightest bend radius | Behind CMC / MCP motor |
|---|---:|---:|---:|---:|---:|---:|---:|
| Archived as cut | **-0.20** | 0.13 | 0.19 | 0.24 | 0.33 | 5.81 | 0.87 / 1.06 |
| As cut, 0.5 too long | **-0.60** | **-0.24** | **-0.03** | 0.06 | 0.28 | 6.02 | 1.27 / 1.65 |
| **0.50 shorter** | 0.22 | 0.46 | 0.36 | 0.40 | 0.39 | 5.45 | 0.50 / 0.39 |
| 0.40 shorter | 0.13 | 0.41 | 0.33 | 0.37 | 0.39 | 5.54 | 0.53 / 0.52 |
| 0.60 shorter | 0.31 | 0.50 | 0.40 | 0.42 | 0.41 | 5.36 | 0.49 / 0.32 |
| 0.50 shorter, wires off by +-0.10 in turn | 0.13 | 0.45 | 0.44 | 0.48 | 0.43 | **5.18** | 0.56 / 0.48 |
| same, other way round | 0.17 | 0.46 | 0.44 | 0.49 | 0.43 | 5.35 | 0.64 / 0.56 |
| As cut, 0.10 mm keeper | 0.35 | 0.53 | 0.46 | 0.50 | 0.43 | 5.59 | 1.15 / 0.43 |

- Tightest bend is always at CMC 65. The released shape, with its planes, has 5.36 there.
- Pearl clears by 1.0 mm or more at open, neutral, rest and personal in every case except the
  0.5 mm too long one, which leaves 0.62. Plate has no part behind these motors, so the wires show.
- Real parts, 0.50 shorter: 0.47 to the CMC motor, 0.50 to the MCP motor, 0.38 to the soldered tails
  of the next row, 0.77 to its clamp cap, 1.6 to its free wires, 3.6 to the yoke. With the opposition
  row turned to -67.77 as proposed on 30 December, 0.40 to its tails and 1.79 to its cap.
- 0.40 shorter with 88 nodes: same bend at 65 (5.54). Ride-out is within 0.02 mm at the MCP
  motor at CMC -5.4, where Seam is tightest, but up to 0.26 mm different elsewhere.
  Going there and back changes the shape by up to 0.20 mm.
- At 0.70 the bend is 5.26. At slack 1.8 or less the wire pulls tight over
  the motor rim and bends to 2.0 to 3.2 mm.

### Keeper

`keeper.py` is a bridge on the back of the thumb MCP motor, one foot each side of the wire fan, inside
the 7.95 mm seat bore. A keeper on the CMC motor makes it worse: it pushes the slack to the MCP side.

| Roof | Gap to Seam cloth | Verdict |
|---|---:|---|
| 0.25 mm, top at 11.13 | 0.00 to 0.10 | touches the cloth |
| 0.10 mm, top at 10.90 | 0.21 to 0.34 | fits |

The study left these issues open.
- 0.10 mm needs stiff sheet, in practice metal, 0.12 mm above live jackets and beside bare solder tails.
- Each foot has about 1 x 0.75 mm to stand on, on an assumed foil allowance. Real pads are not modelled
  and no way of fixing it is chosen.
- It holds the wires within 0.43 mm of the zone edge, no better than the shorter cut does.

### Not settled

- **The 11.25 mm rear zone is still broken**, by 0.50 mm at 44 nodes, 0.64 with wire errors,
  and 0.75 at 88 nodes with the 0.40 shorter cut (CMC 65). The claim is
  clearance to real parts and cloth, not to that zone.
- Below CMC -5.4 no cover pose exists, so cloth clearance there is unknown.
- **Seam `pinch_little` is bad before any of this.** The cloth cuts through both motors and all wire
  versions, released ones included, near (-30, 46, -26). It needs its cover owner.
- Seam `pinch_middle`, `pinch_ring` and `hero`, and Pearl `spread` and `hero`, were not built.
- Unequal cuts of 0.10 mm can bring the bend to 5.18, under the released 5.36. No accepted limit for
  this wire was found here, so the bend needs a flex test.
- The wire model has no friction, twist, gravity or lasting bend, and cloth is taken as rigid. Clamp
  position and heading were not searched. That belongs to the wiring owner.

</details>
