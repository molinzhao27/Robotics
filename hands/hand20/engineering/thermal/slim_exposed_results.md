# R120 L8 neutral inputs

[Heat comparison and first fit](slim_results.md) · [Neutral data](slim_exposed_anchors.json)

| Build | STEP solids | Dense total, g | Cover increment, g | Glove area, cm² | Wall proxy, mm |
|---|---|---|---|---|---|
| Bare 412 | 627 | 843.3088 | — | — | — |
| Working 416 | 631 | 849.0117 | 5.7029 | — | 1.000 |
| Plate 443 | 658 | 879.6489 | 31.90–37.04 | — | 1.250 |
| Seam 431 | 1930 | — | 12.19–17.78 | 570.67 | 0.556 |
| Pearl 419 | 634 | — | 29.73–40.85 | 544.20 | 0.630 |

The dense totals use the load ledger. It counts 357 bare parts including 20 drives and excludes 55 connector, tap and loom references. Working adds four cast cups. Plate adds 31 parts and replaces four screws (+0.1985 g). Its 1446.18 mm³ of TPU use 1.20 g/cm³. None of these masses were weighed.

Cover increments are separate estimates relative to Bare. Plate and the two gloves use the midpoints of the material estimates for thermal calculations. The Plate interval already includes the screw change. Do not add the interval to the dense Plate total. Seam and Pearl fit over the bare mechanism without the four cups. Seam includes five pads. Pearl shares its shell volume between the liner and silicone.

Glove area is half the closed mesh area. Dividing shell volume by that area gives an equivalent wall. Actual compressed thickness and air gaps are unknown. Working uses a silicone approximation for an undecided elastomer. Plate uses a PETG approximation for mixed materials. Neither wall proxy is a measurement.

The five bundles contain 100 drawn conductors totalling 4.18452 m. Each of 25 spans uses the mean of four lengths. The model estimates wire losses from assumed drive power at 24 V. The connection arrangement and resistance remain unconfirmed.
