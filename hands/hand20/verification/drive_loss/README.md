# Loss of hand drive effort during a lift

**Both simulated grasps lost opposing contact within 8 ms.** The powered controls held for the full remaining second. With hand effort disabled, each run reached a joint limit before the object touched the table. The simulation establishes no impact time, resting position or power-loss safety.

| Event after cutoff | 75 g block | 32 g cylinder |
|---|---:|---:|
| First loss of opposing contact | 8 ms | 6 ms |
| First zero total hand normal force | 9 ms | 10 ms |
| Last sample within limits | 49 ms | 17 ms |
| Object descent by that sample | 10.95 mm | 1.28 mm |
| Motion relative to the fingertip midpoint | 9.54 mm | 0.76 mm |
| Same measure with power at that instant | 0.011 mm | 0.006 mm |
| Remaining clearance above the table | 47.43 mm | 57.14 mm |
| First out-of-range sample | 50 ms | 18 ms |
| Joint and observed angle | Middle spread −7.066° | Index spread +2.078° |
| Permitted bound | −7° | +2° |

The block briefly touched the index cup at 23–24 ms, the thumb pad at 32–33 ms and the index cup again at 39 ms. Each touch was one-sided. Even the strongest supplied only 0.338 N upward against 0.736 N of weight. Neither object regained opposition. No unexpected force-producing part contacted either object before the first joint violation. The final row of each fault trace documents that violation only. All performance comparisons stop at the preceding in-range sample.

## Check the records offline

From this directory on macOS or Linux, use Python 3.10 or newer. This read-only check uses only the standard library and the six bundled records. It needs no CAD files, simulator or network.

```sh
python3 -I -B check.py
```

The checker reconstructs opposition from the recorded forces, checks the time grid, compares the starting states, verifies zero hand drive torque and continuing carriage force, identifies single-pad recontacts and checks the motion at the last valid instant. It compares the derived events to the [summary](evidence/summary.json) and verifies the [original checksums](SHA256SUMS). The [input record](evidence/inputs.json) retains the original study and upstream archive digests as provenance. The portable scripts have separate identities. The check reads no external archive.

| Record | Case details | Millisecond history |
|---|---|---|
| Block | [Block data](evidence/fit_stop_75_nominal.json) | [Block samples](evidence/fit_stop_75_nominal.csv) |
| Cylinder | [Cylinder data](evidence/fit_strip_32_nominal.json) | [Cylinder samples](evidence/fit_strip_32_nominal.csv) |

## What was simulated

The selected R120 L8 working hand lifted 60 mm by 2.550 s. The two objects remained opposed and unsupported by the table for the 250 ms before the artificial cutoff at 3.550 s. Mean upward forces matched their weights. At 3.549 s total normal forces were 4.624 N and 3.820 N. The original powered replay matched all 4,550 saved pickup steps. Both branches restored the same complete MuJoCo integration state, including velocity and solver warm start.

Only the 20 hand actuators were disabled, using group zero. All targets stayed unchanged and the three carriage axes stayed powered. Both actuator output and generalized hand drive torque were zero after cutoff. Gravity, free object motion, contacts and joint limits remained active. Each hand joint retained 0.00025 kg·m² reflected inertia, 0.006 N·m·s/rad viscous damping and 0.004 N·m breakaway friction. There was no holding spring. The powered model used a 0.21 N·m cap. The 0.90 N·m instantaneous figure supplies no holding credit.

Opposition requires more than 0.02 N per opposing digit. The pinch requires thumb and index. The wrap requires thumb and at least two fingers and uses palm-side finger structure. Relative motion measures the change in the vector from the fingertip midpoint to the object center. The reference tips are thumb and index for the block and thumb and middle for the cylinder. Times are first observations on a 1 ms grid.

The 75 g pickup had dynamics and recorded joint checks. The 32 g pickup also passed the original full 416-part pickup checks. Those results apply only to the specified powered pickups. The fault study used 851 convex pieces from 361 solids and proxies for hand self-contact. The other 55 electronic and wiring references exert no contact force and received no new fault-path clearance checks. Hand and table friction coefficients of 0.25 and 0.65 and the passive parameters are assumptions. Real gearbox resistance or braking could delay or hasten loss. This study grants no hardware load rating, motor authorization or physical safety approval.

## Optional numerical replay

Use the full HAND20 source with its simulation environment and the sibling `pickup_load` package. The recorded run used MuJoCo 4.2.0 and NumPy 2.5.5. The numerical comparison requires exact trajectory agreement. Differences in native libraries or floating-point results may prevent reproduction.

Supply absolute paths to the three complete **neutral export directories** containing the original manifests, mesh files and supporting proofs. The bare 412, Plate 443 and working 416 identities are pinned in the sibling `pickup_load/inputs.json`. Supply the original pickup proof directory containing `model.json`, `summary.json` and the two case stems above under `screen/` and `profile_trace/screen/` as JSON and under `traces/` as NPZ. The CSV histories here cannot replace the upstream trajectories.

Set the four input variables and choose a new output directory with an existing parent. The first command checks the model source, export identities and relevant pickup records using the standard library. It performs no simulation. The second command invokes the original verified scene loader and numerical replay, writes fresh histories and creates `comparison.json` only after both case records and histories match.

```sh
python3 -I -B replay.py --bare "$BARE_DIR" --plate "$PLATE_DIR" \
  --working "$WORKING_DIR" --pickup "$PICKUP_PROOF" --check-inputs

python3 -I -B replay.py --bare "$BARE_DIR" --plate "$PLATE_DIR" \
  --working "$WORKING_DIR" --pickup "$PICKUP_PROOF" --output "$NEW_OUTPUT"
```

The original pickup inventory has 33 source entries. The fault study used 31 unchanged entries and two pinned updates for preset serialization and sphere support. The replay checks those exact versions and the specific input records. Unrelated documentation and diagnostic output can change independently.
