# `tools/payload` — Conservative Static Two-Pad Capacity Calculator (`payload245`)

## Purpose & Scope
Cheap, zero-simulation FK Jacobian calculator that estimates **approximate static two-pad friction lift capacity** for Hand20 (Option C) at the actual elastomer pad locations (`plate_index_dip_cup` on `index_dip` and `thumb_ip_pad` on `thumb_ip`), accounting for:
1. **Coupled normal + tangential shear torque** at each joint:
   $$\tau_j(F_n) = \tau_{\text{grav}, j}(\hat{\mathbf{g}}) + F_n \big(J_{n,j} + \mu \, J_{t,j}(\hat{\mathbf{t}})\big), \quad |\tau_j(F_n)| \le \tau_{\text{lim}}$$
2. **Link + housed-drive gravity torque** ($\tau_{\text{grav}, j}$, `26 g` per J1506 module + stage structure, $g = 9.80665\text{ m/s}^2$).
3. **Wrist orientation sensitivity** across 7 orientations (cardinal palm frames + contact tangent-plane extrema).
4. **Ideal two-pad friction mass estimate** (explicitly an *estimate*, not a bench rating):
   $$m_{\text{ideal}} = \frac{2 \, \mu \, F_n}{g \cdot \text{SF}}$$

## Why Real-World Grip Is Typically Far Below Ideal Estimates
Ideal static friction assumes symmetric vertical shear through the object COM, zero dynamic lift acceleration, rigid links, uniform elastomer friction $\mu$, and zero pad roll/peel. Real pickups lose margin to off-center COM overturning moments, pad shear/peel compliance, backlash, uneven load sharing, surface contamination, and unverified enclosed thermal derating.

## Torque & Hardware Caveats (`config/actuator-evidence.json`)
- **Mosrac J1506** (`24 V`, `RS485`, `100:1` cycloidal): [official J15 product page](https://www.mosrac.com/products/dexterous-hand-modules/j15-series-cycloidal-module.html).
- **`0.21 N·m`** is a **modeled simulation cap** (`slim/simulation/assumptions.json`), **not** a measured continuous hardware limit.
- **`0.35 N·m`** (`1.5 A`, `150 rpm`) is the published catalogue rated torque; enclosed continuous thermal duty is **unverified** on hardware.
- **`0.90 N·m`** (peak torque — **never for continuous holding**) and **`200 rpm`** (max speed) are **independent catalogue maxima**, not a simultaneous operating point.

## Baseline-416 Scope Note
- The default pad centroids (`plate_index_dip_cup`, `thumb_ip_pad`) and referenced simulation summaries in `calculator.py` are evaluated specifically on the **416-part `final-work226` working body** (Option C).
- Do **not** present these numbers as a release or hardware rating, and do **not** assume that every mount, wrist adapter, or alternative thumb geometry will share them.

## Running (Low-Memory, 1-Thread)
```bash
PYTHONPATH=<HAND20> HAND20_ROOT=<HAND20> \
  python3 -B <HAND20>/tools/payload/calculator.py \
  --hand20 <HAND20> --manifest <FINAL_WORK226_MANIFEST> --out <OUT>/payload245_report.json

PYTHONPATH=<HAND20> HAND20_ROOT=<HAND20> HAND20_MANIFEST=<FINAL_WORK226_MANIFEST> \
  python3 -B -m unittest -v tools.payload.test_payload
```
