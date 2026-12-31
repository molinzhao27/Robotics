# Thumb CMC wire guard

One small **metal** part for the **bare** hand, optional. It covers the wires behind the thumb CMC motor, the only ones that
stick out past the hand. The hand is complete without it: it is not one of the 416 parts, not in the production part
list, and no motion result includes it. Nothing has been made or fitted.

| | mm |
|---|---|
| Size | 12.5 x 21.8 x 22.4, 0.73 cm³, about 2.1 g |
| Material | 7075-T6 aluminium, the metal of the yoke it sits on |
| Roof | 1.2 thick, inner face 13.05 and outer face 14.25 behind the motor centre |
| Feet | 1.0 thick, flat on the outer rim of `thumb_opposition_yoke` |
| Held by | `thumb_cmc_ear_screw_1` and `_3` |
| Screw change | those two go from M1.6x4 to **M1.6x5**, provisionally NBK `SNZCXS-M1.6-5` |
| Clamped stack | foot 1.0 + yoke 2.5 + ear 1.5 = 5.0. The tip stays flush and the thread in the ear does not change |
| Driver holes | 3.0, straight in from behind |
| Insulation | one 0.10 insulating film on the inner face of the roof |

## Why metal
The feet are inside the clamp that holds the CMC motor. In the first, printed version those two heads sat on plastic.

| Option | Verdict |
|---|---|
| Printed plastic, clamped | **No.** The plastic creeps under the head and two of the four motor screws can go loose |
| Printed, with metal stops in the feet | Works on paper. Next to the motor there is only room for a 3.0 stop, so it needs tiny custom shouldered bushes. A standard M1.6 washer is 4.0 (3.5 small) and hits the motor |
| Printed, snapped on without screws | Pressing the edge tips it off. A ring that stops that would trap the soldered wires |
| **One metal part** | **Chosen.** Metal on metal all through, same screws, one part |

**Do not print this part in plastic.**

## Fit
Last, after the wires are soldered. Slide it straight on from behind with the thumb at rest. Replace one screw at a time,
so the other three keep holding the motor. To remove it, put the two M1.6x4 screws back.

* Check each screw first: head 2.60 or less, length under the head 4.76 to 5.24. The maker publishes no tolerance for either.
* The part is bare metal over solder joints: 0.64 to the solder tap at the posts, 0.42 with the worst fit. Fit the film and check that
  no motor wire connects to the yoke before power.
* Break every edge near the wires. The model has a 0.2 bevel round the inner face of the roof.

## Numbers
Clearance comes from `verification/working_envelope` (`check guard`). Its fit allowance is 0.22: play in the bores, machining and seat height.

**Strength, calculation only:** 10 N on the worst spot moves the roof 0.03 at 45 MPa (coarse solid model, handbook stiffness).
Pressure under a head is about 200 MPa at an assumed 400 N clamp. No torque or preload is known for these screws, so none is given.
Do not use the guard as a handle.

`cmc_guard.py` is the only source of the shape. The check, the strength model and the files all read it:

    python -m tools.working_protection.cmc_guard OUT_DIR      # STEP and STL
    python -m tools.working_protection.strength
