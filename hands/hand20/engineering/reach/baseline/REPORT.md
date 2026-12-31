# HAND20 baseline reach · 27 mm pitch

> Early audit of an original snapshot, kept for reference. Its input hashes no longer match the current sources. See the [scope note](../README.md).

**Use the fitted straight pose and stage the thumb before closing the fist.** The 12 recommended rows and four waypoints are in [poses.json](poses.json). [Results](results.json) include XYZ positions, signed errors, input hashes, worst pairs and rejected shortcuts. This is a geometric study of the early right-hand snapshot.

## Personal match

Distance from the skin tip to its Personal target, in mm. Each cell gives the supplied pose followed by the fitted result. Curl has no supplied counterpart. Straight compares against all-zero neutral.

| Pose | Index | Middle | Ring | Little | Thumb |
|---|---:|---:|---:|---:|---:|
| Straight | 8.49 → 0.69 | 7.86 → 0.31 | 7.64 → 0.85 | 2.83 → 1.74 | 52.56 → 0.002 |
| Spread | 2.70 → 2.68 | 0.30 → 0.30 | 0.20 → 0.20 | 1.80 → 1.77 | 0.02 → <0.001 |
| Rest | 6.17 → 4.06 | 5.76 → 3.92 | 1.46 → 0.34 | 6.57 → 6.59 | 0.016 → 0.002 |
| Curl | 5.14 | 5.61 | 1.96 | 11.42 | 0.20 |
| Fist | 17.59 → 14.50 | 9.26 → 8.18 | 7.35 → 0.60 | 13.92 → 8.82 | 11.39 → 7.49 |

Personal straight and fist use the original mechanism's reachable landmarks. Spread, rest and curl use the measured-pose skeleton. The reference is photo-derived. Precision in the commands supports replay.

**Straight** uses zero long bends and fan angles `[3.73715006, 3.62101844, 3.27047174, 2.61875196]`°. Thumb opposition, CMC, MCP and IP are `[6.91950154, 8.06340015, 26.08765539, 22.37750027]`°. RMS tip error is 0.930 mm. Minimum endpoint reserve is 0.650 mm and nearest actual drive parts are 3.902 mm apart.

**The fist cannot exactly match Personal.** Every long tip stays in its spread plane. Even allowing the full ±18° fan and unrestricted in-plane bending leaves at least 11.98, 6.88 and 7.45 mm of lateral error for index, middle and little. The fitted fist uses 60–74° MCP, 95–106° PIP and 49–62° DIP flexion.

## Contact and motion

- **Avoid direct curl → fist.** At 80% the thumb IP rotor screw 2 intersects the middle DIP stator by 0.104716 mm³. Direct straight and rest closures also cross rounded finger proxies by 1.96 and 4.17 mm. From any of the three starts, hold the long fingers and move the thumb to `[-10, 50, 40, 15]`°, then interpolate the whole hand to fist.
- **Pinch** closes the 0.768 mm nominal round-pad gap in the supplied pose. The fitted index is `[3.60788613, 12, 64.6363098, 59.94086333]`° and thumb `[24.736638, 9.88997818, 19.33958225, 3]`°. Skin ends remain 5.006 mm apart. Thumb contact is near the tip edge. The closest tested round contact leaves 1.484 mm and uses the opposition stop, so it is diagnostic.
- **Opposition** achieves rounded contact on all four distal pads, with 105.9°, 101.3°, 98.6° and 93.2° between palmar normals in finger order. Flat facing would be 180°. The local contact direction is measured from the distal +Y and palmar −Z axes. A 45° patch target scores the opposition poses and a 30° target scores pinch. Little-finger contact is the most oblique.
- **Convergence** reaches a 25 mm sphere with index, middle and thumb and an 80 mm sphere with all five pads. The thumb opposes the summed finger contact direction by 175° and 165°. Use the saved halfway row for the 80 mm sphere, with thumb `[0, 55, 15, 0]`°. Direct closure overlaps that sphere by 1.631 mm.

## Conditional geometry changes

The independent straight fan optimum `[4.0529923, 3.5282041, 3.6728281, 1.6284681]`° brings every long tip within 0.318 mm. Its ring PIP/little DIP and index DIP/middle DIP head and cable reservations overlap by 119.934 and 0.607 mm³. Index PIP/middle PIP leaves 0.161 mm. Hard drive parts retain 1.918 mm. If this closer fit matters, route excess flex clear of those facing sectors. Limiting rear depth to the modeled shoe at X = −10.75 mm gives a 0.587 mm sampled lower bound. Confirm real wire exit and bend radius first.

For the diagnostic exact tip coincidence, the spherical caps overlap by 1.807 mm. Opposing flats through the target remove 0.959 mm at the index and 0.848 mm at the thumb. Their centre-line normal minimizes total removal for this pose. The clipped proxy clears the sampled approach. Check the hard cores and cover retention before changing a tip.

## Verification

All 30 non-diagnostic legs maintained a continuous 0.4 mm drive-envelope bound. Soft guards used 201 samples per leg. The CAD run screened 15,390 inter-station pairs among 180 parts at each position. The closest actual drive parts among 26 endpoint and intermediate checks were 2.948 mm apart at fitted fist. The deliberate shortcut witness and reduced-reserve study were evaluated separately. Independent FCL checks covered 4,370 station pairs. Full assembly interference, dynamics, soft material behavior and force closure remain outside this result.

Input SHA-256 `447b37c157fbcf00e7a00d38021baee1e81d82b03495169a294bdac90dc124f2`
