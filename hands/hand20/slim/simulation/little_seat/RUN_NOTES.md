# R120 L8 offline press study

**Qualification remains open.** The record gives a repeatable input for further simulation. No press, dynamic release, loaded contact point, force, material behavior or motor operation has been validated by the mesh preflight.

## Interpretation

The `loaded` target comes from a local linear estimate of contact plus 1.50 mm of closing. This can intentionally put rigid surfaces through one another if commanded without a contact model. Neither that overtravel nor a signed triangle overlap represents measured pad deflection. The `open` target is the corresponding local release estimate. The actual gap and force during a timed return must be measured separately.

The study retains four seconds in each direction for the unloaded part of the route. The outward segments use 1.0, 2.4, 0.4 and 0.2 seconds. The return reverses the intervals from the local release. These times are simulation choices and do not define motor speeds. Positive unloaded pad separation does not demonstrate safe loaded motion or clearance at intermediate times.

## Conditions still to test

The offline planner reevaluates the press and release from the meshes, runs three consecutive cycles, checks both hands with moving wires, and tries intentional faults. It must reject an excessive squeeze, excessive force, a missing press or release, and the ring finger entering the path. The recorded limits have not been relaxed.

| Quantity | Acceptance condition for the offline study |
|---|---|
| Overtravel | At most 2.2 mm |
| Hold force | At least 0.8 N throughout the hold |
| Peak normal and total force | Each at most 2.0 N |
| Contact distance from skirt edge | At least 7.5 mm |
| Pad separation after opening | At least 1.0 mm |
| Peak motor torque | At most 0.20 N·m |
| Clearance for pad yield | At least 0.7 mm on both hands |
| Unexpected contact | None, including zero-force contacts |

The complete threshold set is in [recipe.json](recipe.json), including repeatability, joint range, thumb reserve and sampling. Materials, actual cast dimensions and strain under repeated loading remain unknown. An altered pad shape, including A2, needs a separate study.

## Reproducing the later study

After the [preflight](README.md), a separately resourced simulation can be run with the exact same parent exports and a new empty destination path.

```sh
python -m slim.simulation.little_seat.recipe --working "$WORKING" --plate "$PLATE" --out "$NEW_STUDY"
```

A refusal produces no accepted trajectory. Even a successful run applies only to this offline exercise. It does not authorize hardware motion.
