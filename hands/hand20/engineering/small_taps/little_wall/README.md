# Thin tap wall on `little_pip_link`

**BUILD HOLD. This is a study shape, not a release.** The CAD and drawings are unchanged. Nothing has been cut, loaded or gauged.

**Yes, it can be fixed locally.** A small metal pad beside each cheek tap takes the wall from **0.078 to 0.819 mm** at the 6H limit. With the assumed 0.08 mm position error it goes from **-0.002 to 0.739**. Motors, joints, screws, printed parts and the outer shape stay the same.

![Before and after sections](sections.png)

All lengths are in mm.

## Why the wall is thin

The link body ends in a flat face at Y 14.177. The next motor is round, so there is an unused gap beside it. At the tap's height, Z ±4.35, the gap to the motor ear is 1.47. The thin wall starts past the seat face, at X 0.75. Beside the seat plate the least CAD wall is 1.116.

An accepted cheek screw ends at X 0.75, or 0.81 with an extra-thin printed floor. The thin wall is therefore beyond the part of the thread that holds the screw. A break there is mainly a cutting, burr, cleaning and coating problem. It also sits at an inside corner that carries finger load, so do not treat it as harmless without a stress check.

## The study pad

| Feature | Value |
| --- | --- |
| Shape | R1.70 about each tap axis, R1.00 blends into the end face |
| Height | X 0.75 to 2.05, 0.20 below the motor ear's front face |
| Added metal | 3.93 mm³ for both pads, nothing removed |
| Outer box and seat outline | Unchanged |

| Thread cut | Wall now | Wall with pad |
| --- | ---: | ---: |
| CAD cylinder Ø1.60 | 0.158 | 0.900 |
| P1 tap, sharp root | 0.108 | 0.849 |
| 6H reference major | 0.090 | 0.832 |
| 6H limit, sharp root | 0.078 | 0.819 |

**R1.70 is about the largest that fits.** R1.80 leaves 0.383 to the motor, less than the 0.40 used elsewhere on this link.

## What is near the pad

Exact distances on the solids. PIP moves 0 to 110° and DIP 0 to 80°, one joint at a time.

| Neighbour | Smallest gap |
| --- | ---: |
| Cheek screw, in its own hole | 0.339 |
| Next motor, seated or sliding in from +X | 0.449 |
| Rear lanes for the motor ear screws and driver | 0.570 |
| Centring cup, along X | 0.700 |
| Motor ear screws | 0.913 |
| Plate cover, back panel | 1.289 |
| Printed cheek | 2.500 |
| Moving links, fingertip, other covers and wires | over 3 |

The next link has no metal at X below 2.65 within 12 of its own axis, and the pad is wholly inside that zone. It cannot meet the pad at any DIP angle. Other fingers were not scanned. The pad is hidden between the body and the motor, inside the seat outline.

## Options compared

"Wall" is past the seat face at the 6H limit. It is also the total position and oversize error that option can absorb.

| Option | Wall | With 0.08 error | Cost |
| --- | ---: | ---: | --- |
| As drawn | 0.078 | -0.002 | None |
| Tap, full thread stopped at 2.40 | 0.122 | 0.042 | 0.10 too short for the longest screw |
| Thread mill, full thread stopped at 2.50 | 0.308 | 0.228 | No spare thread for the longest screw |
| Screws moved 0.20 back | 0.278 | 0.198 | New link and new printed cheek |
| Screws moved 0.40 back | 0.478 | 0.398 | Cheek floor wall falls to 0.637 |
| **Local pad** | **0.819** | **0.739** | **Link only** |

## Cutting it

- **Same direction as the seat face.** A Ø1.60 end mill from +X clears the finished link along the whole pad edge. The body wall beside it is about 7 tall, so the cutter needs that reach. The existing corner already needs it.
- **Two setups.** The pad is cut from +X and the tap from -X. Their mismatch comes straight off the wall, which is why 0.739 matters more than 0.819.
- **Heat and cutting force.** A 0.08 wall has little metal to carry heat away or resist the tool. The pad gives about ten times the thickness. No temperature or force was calculated.
- **Drill depth.** The pad covers the hole to X 2.05, which is 3.80 deep. A deeper drill still has only 0.308 beside it, with no thread there. Prefer 3.50 to 3.80 if the tap has no centre point.

## If the CAD must not change

Use a thread mill on this link only, and sort its cheek screws more tightly:

`PROPOSED: THREAD MILL. FULL THREAD 2.42-2.50. DRILL Ø1.25-1.30, FULL Ø DEPTH 3.20-3.40. CHEEK SCREWS 3.80-3.95.`

The thread then ends at the seat face, and only the drill passes it. The wall is 0.308, or 0.228 with the 0.08 error. The longest screw still has 0.01 to spare on the thinnest printed floor, 1.54. This replaces the 2.60 minimum thread for this link alone. It leaves little room for depth error.

Tapping before the final cut on the end face helps with burrs, but it does not make the wall thicker.

## Before adopting the pad

1. **Stress check with and without the pad.** It adds metal at a loaded inside corner, but its ends make new corners. No stress was calculated here.
2. **Measure a real J1506 ear.** Its drawing gives no general tolerance, and the pad leaves 0.449.
3. **Shop review** of cutter reach, corner radii and setup-to-setup error. The 0.08 is this project's assumption.
4. **Scrap 7075 trial,** sectioned and gauged.
5. **Owner's decision.** The link, its STEP file, FG03 and the machining checks would all need updating.

## Run it

From `hands/hand20`, one thread:

```sh
python -m engineering.small_taps.little_wall.little_wall              # results.json, 10 s
python -m engineering.small_taps.little_wall.little_wall --scan mechanism
python -m engineering.small_taps.little_wall.little_wall --scan pip_cover     # also mcp_cover, tip_cover
python -m engineering.small_taps.little_wall.little_wall --figure
python -m pytest -q engineering/small_taps/little_wall
```

The scans take about 40 s to 2 minutes each, and most of that is building the covers. Thread limits and their sources are in the [small taps note](../README.md).
