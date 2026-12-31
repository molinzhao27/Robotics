# HAND20 Mechanical Architecture (Historical Baseline v1.x)

> [!NOTE]
> **Historical reference only.** This document describes the earlier wider Baseline v1.x mechanism (`handcad/`, 27 mm pitch, 106.95 mm hard knuckle width). For the sole active **HAND20 R120 L8** main design (`416` working hand primary, `412` bare reference, `443` Plate), see [README.md](../README.md), [STATUS.md](../STATUS.md), and [slim/architecture/contract.md](../slim/architecture/contract.md).

**Build target.** One motorised right hand with four independent revolute joints per digit and a fixed 25 mm wrist extension. Fit balanced, organic or mechanical white covers one at a time. All use the same attachment datums and kinematics. This is a packaging and motion study. Validate the first motor and the index chain before committing to a full set.

## Axes and load path

The [configuration](../config/skeleton.json) defines dimensions, zero placements, poses and individual study limits. The [kinematics](../handcad/skeleton.py) generate the whole tree. Part ownership for this legacy baseline hand followed the earlier baseline integration contract (superseded for current Slim work by the [Slim geometry contract s0.2](../slim/architecture/contract.md)). Lengths are in millimetres and angles in degrees. The origin is the wrist crease. +X points toward the little finger, +Y along the open hand and +Z toward the back of the hand.

Each finger starts with spread about −Z, followed 24 mm distally by MCP flexion about −X. The PIP and DIP bend about parallel local −X axes. The first motor turns a carrier containing the second motor. This offset leaves room for both bodies, their fastening plates and access to the faces. The second motor therefore follows an arc during spread. Do not collapse both axes into a ball joint.

The thumb starts at (−34, 21, −6), with a fixed 40° outward yaw. Positive opposition brings the first ray across the palm. Its moving carrier steps 24 mm forward and 23 mm toward the palm, placing the second motor at Z −29. The CMC bends about local −X. The 24.378 mm metacarpal ends with a fixed −70° roll, orienting the MCP and IP hinges so the distal thumb can sweep toward the index. The step adds thenar depth. The CMC barrel alone reaches Z −37, before the seat or cover. Leave the thumb sweep clear of the palm floor.

Each purchased geared module reacts into the parent link through four tapped ears. Five front screws clamp a 1.50 mm metal spacer and 1.60 mm arm to the moving flange. One degree at the geared output equals one degree at the hinge. No cable differential, shared flexor or added gear pair couples the commands. Relative to drive-local +X the signed output rotation equals the joint angle on thumb opposition and its negative on the other 19 axes. The plate must not bear against the stationary bezel. Minimum published projection is only 0.060 mm. Prove the contact land, fastener seating, runout, screw engagement and slip resistance on a sample.

The arm is cantilevered. The module's bearing has no confirmed external load or moment rating here. If it cannot carry the loaded link, add an independently supported output stage and recheck pitch and wiring before any load claim. Do not pass a pin through the closed motor. Precision seats and thin arms call for machined metal. Reserve Kobra X prints for parts with enough section, such as removable housings, longer bridges and hard tip bodies. Establish hole compensation, insert retention, hinge clearance and actual wall thickness with coupons.

## Personal sizing and reach

Source values come from the external Personal profile and Personal rig (slim variant, external precedent not bundled in this release). The scale is 1.0517 and the ring loses 3 mm distributed over its three lengths. The glove input calls this a 199 mm hand. The slim model's middle tip is at Y 197.94 in spread. Use the fitted model as a geometric reference with several millimetres of uncertainty. Its tip is the outer skin landmark. Hard tips end 2 mm earlier.

| Digit | Personal first bend X | HAND20 first bend X in neutral | HAND20 lengths after first bend | Spread tip XYZ | 3D error spread / rest |
|---|---:|---:|---|---|---:|
| Index | −27.66 | −40.50 | 46.064 / 25.241 / 24.610 | −52.66, 187.85, 0.63 | 2.70 / 6.17 |
| Middle | −4.73 | −13.50 | 49.956 / 27.344 / 26.187 | −12.68, 198.24, 1.47 | 0.30 / 5.76 |
| Ring | 16.83 | 13.50 | 45.778 / 25.489 / 23.857 | 24.96, 184.81, 0 | 0.20 / 1.46 |
| Little | 35.97 | 40.50 | 31.165 / 22.577 / 21.455 | 58.46, 152.96, −3.68 | 1.80 / 6.57 |
| Thumb | −27.34 at original base | −49.43 at second axis | 24.378 / 30.815 / 28.396 | −85.95, 110.90, −22.01 | 0.02 / 0.02 |

### Straight Personal comparison

The separate `personal` pose fits the earlier mechanism's reachable straight-hand landmarks. It leaves all long-finger bends at zero and uses the supplied optimized spread and thumb angles. Keep the zero-angle `neutral` as the CAD assembly datum. Compare the following to the fitted spread and rest references separately.

| Digit | Earlier reachable straight tip | HAND20 personal tip | 3D error |
|---|---|---|---:|
| Index | −32.01, 188.37, 0.63 | −32.684, 188.210, 0.630 | 0.693 |
| Middle | −5.64, 198.24, 1.47 | −5.448, 197.992, 1.470 | 0.313 |
| Ring | 21.14, 185.26, 0 | 20.296, 185.170, 0 | 0.849 |
| Little | 43.31, 154.24, −3.68 | 45.032, 154.493, −3.680 | 1.741 |
| Thumb | −57.09, 116.37, −50.73 | −57.089, 116.368, −50.729 | 0.002 |

CadQuery measured 0.64716 mm between the full conservative index and middle DIP boxes, the smallest of all 190 pairs in this pose. Thirty-one samples each from neutral and rest agreed with this minimum. Checking just the purchased bodies, rotors and rear pads gave 6.577 mm minimum, at the little PIP and DIP. Ring spread exceeds little spread by 0.652°, so the convergence warning remains active. Check the real bridge, wire and cover clearances. This is a reach comparison only.

The long MCP centres retain the Personal Y and Z values to 0.01 mm. A 27 mm pitch across the four motors makes the conservative neutral width 106.95 mm before covers. Rest keeps the YZ tip errors below 0.6 mm but sacrifices up to 6.55 mm laterally. The little finger shifts its PIP 4.803 mm proximally while preserving total reach. The 22.577 mm spacing leaves 0.177 mm between two full R11.2 circular sweeps. Seat flats and local cutouts matter here. Two full R11.95 cover domes would overlap by 1.323 mm.

The thumb preserves the original 48.378 mm first ray's projected length by splitting it into 24 and 24.378 mm. The 23 mm palmward step changes its spatial path. The fitted thumb MCP–IP and IP–tip lengths are 30.815 and 28.396. Side-view estimates of 38.9 ± 3.4 and 36.6 ± 3.1 disagree. Treat the fitted thumb and its 22.14 mm original IP width as design choices pending calipers. Matching the virtual tips does not resolve that measurement uncertainty.

## Installation envelope

The [actuator evidence](evidence/actuator.md) records the Mosrac J1506 drawing J01506-00000 V1.0 and the inconsistent DQ1508 name in the linked STEP. Both agree on the key hole pattern and reference body dimensions. Samples, permitted loads, rear lead geometry, commanded torque, feedback, temperature monitoring, cooling and backdrivability remain unverified. Twenty nominal 26 g modules alone weigh 520 g. Support this assembly on a suitable fixture. A matching wrist bolt pattern says nothing about a carrier's load capacity.

| Local axial reservation | Rear X | Front X | Width | Free at 27 pitch |
|---|---:|---:|---:|---:|
| Body including projection | −9.55 | 9.55 | 19.10 | 7.90 |
| Rear shoe 1.20 plus flat loom 0.80 and nominal screw heads | −11.55 | 13.15 | 24.70 | 2.30 |
| Relaxed loop estimate with 2.50 total rear projection | −12.05 | 13.15 | 25.20 | 1.80 |
| Shared conservative keepout | −12.70 | 13.25 | 25.95 | 1.05 |

The 4 × 0.8 loom is a routing envelope. The first neutral CAD spans projected as far as 2.47 mm behind the motor on the little finger. Leave the 3.15 mm allowance in place. Confirm connector or solder height, strain relief and the bending loop in motion. Two 1 mm side walls would exceed the conservative space. Use thin webs or open sides. The little spread keepout extends to Z −16.38. Provide an opening below it. Keep the spread feed lane on the radial side of the seat. Use the common hoop and two clamping lands from the legacy baseline contract (see the [Slim geometry contract s0.2](../slim/architecture/contract.md) for current Slim rules). Electronics and skins need their own deformation tests.

## Reproducible movement checks

From the HAND20 directory, run `timeout 60 python -m pytest -q tests/test_skeleton.py`. Each named pose checks the world transform, rotation sign, stator attachment and rigid link lengths. Changing each angle separately must move only its downstream links. `frames(q)` gives the local-to-world transforms after rotation. `delta(q)` displaces a neutral world part. `drive_frame(name,q)` follows the stationary parent. To integrate a local simulation mesh, use the inverse neutral link frame on its neutral-world CAD geometry, then convert mm to metres once.

In addition to the two personal paths the test checks all 190 motor pairs at 31 samples on each of seven paths. It covers neutral to each other pose, rest to pinch, rest to fist and pinch to fist. Each oriented box spans X −12.70 to 13.25 and Y,Z ±8 in the fixed drive frame. The smallest sampled separating projection on those seven paths was 0.988 mm at the index and middle MCPs in rest. These boxes include the clocked ears and axial reservations. They exclude seat corners, links, the full harness and covers. A separate CadQuery check on the first assembled drive geometry, including rear pads and rotors, found a closest inter-module separation of 3.83 mm on the little PIP/DIP in pinch across the original five poses. Recheck after geometry changes.

**Joint limits are exploratory bounds.** For example, index spread +12° and middle spread −12° pass the per-axis limits and overlap the box study. None of the sampled paths certify continuous collision avoidance. Directly blending pinch into fist can also sweep the thumb into a curled fingertip. Return through neutral for initial checks. In the fist target the thumb tip crosses the middle digit on the outside, at Z −77.43.

### Pinch is an approach target

The current pinch gives 3.996 mm between skin tip landmarks. The nominal flat pad normals (local −Z) are only 79.14° apart. The thumb can meet the index on its side. Do not claim opposed contact, friction or pinch force from tip distance. Use `handcad.core.face_approach(index_face, 'index_dip', thumb_face, 'thumb_ip', q)` on the designated exterior faces of each neutral cover. Inspect the closest points, both outward normals, their angle, signed projections and the boundary flag. If several faces form a patch, check each candidate pair. Check solid penetration separately and verify that the solution is inside the intended soft pads. A deformed textile requires a fresh surface or physical test.

The first rounded hard-tip B-reps in `handcad.mounts.terminal` give **3.714 mm** minimum separation at the named pinch. The closest point on the thumb lies at local Z +3.49, on the dorsal half. The palmar flats are 8.068 mm apart at their edges. This explains why the tip landmarks alone look encouraging.

For a **pose-only trial** on the same mechanism, keep the other digits in the named pinch and use the following values.

```python
from handcad.skeleton import motion_warnings, pose

trial = dict(pose('pinch'), index_mcp=25.44, index_pip=48.84, index_dip=60,
             thumb_opposition=23.03, thumb_cmc=18, thumb_mcp=12.55, thumb_ip=0)
print(motion_warnings(trial))
```

CadQuery found **3.998 mm** between the rounded cores, with no common volume. The closest point on each is now on its palmar fillet. In the respective distal frames these points are index (−4.12,21.58,−4.86) and thumb (2.62,25.34,−4.73). The local outward normals are approximately (−0.45,0.75,−0.49) and (0.61,0.70,−0.37). The 11 sampled core distances from neutral to the trial were all at least 3.998 mm. Both 31-sample motor box sweeps from neutral and rest returned no proximity flags. The gap would just accommodate 2 mm of soft material along each contact normal. A 2 mm axial tip allowance does not establish that thickness on a fillet. Check each cover's geometry, deformation and hard stops before selecting a grasp. Local pad contour or pose changes are preferable to moving the global axes.

## Checks before loading

* Use `motion_warnings(q)` in pose previews. It flags a spread difference above 0.4° toward the next finger on the little side, the two baseline coupled hard-collision guards (`little_mcp + little_pip ≤ 180°`, and `thumb_cmc ≥ 0°` when `thumb_opposition > 15°`), and boxes separated by 0.4 mm or less. `pose(q, check_limits=True)` and `sweep()` enforce those coupled guards alongside individual joint limits while raw `pose(q)` / `frames(q)` / `delta(q)` retain diagnostic transforms. The spread difference is a conservative preview heuristic from the [packaging study](../engineering/packaging/README.md). `drive_gaps(q)` gives all signed separating projections. A nonpositive projection signals possible overlap of the box proxies. Neither a clear result nor any current suggestion in the feasibility studies constitutes a safe operating limit.
* At the straight middle tip a hypothetical 5 N palmar force puts about 0.64 N·m of overturning moment on the spread output. A separate dorsal support would need a coaxial journal, a stationary cap and a fresh cover and alignment review. It is outside this interface. No bearing capacity is assumed.
* The little PIP–DIP crossing web has about 2 mm to work with after sweep and barrel clearance. Keep this short bridge metallic. The packaging study's rectangular approximation reaches about 120 MPa at 0.9 N·m. Assess the actual slotted web, root fillets, fatigue and fasteners before applying load. That estimate does not establish material strength or a duty cycle.
