# Little-finger seat on R120 L8

This is an **offline study input** for the parent 416 working hand and 443 Plate. The timed press and release are unverified. The trial cup with A2 relief has its own geometry and is excluded. There is no hardware approval.

## Unloaded approach

The five positions come from the complete `rest>contact_little` row of the R120 L8 program. The two native readers check this row independently. In this study, `transit` is the open hand on the way to the little finger. The later `open` is a small local release derived from the contact geometry.

| Study key | Production waypoint |
|---|---|
| `rest` | `rest` |
| `transit` | `open` |
| `pregrasp` | `pregrasp_little` |
| `near` | `pregrasp_little_near` |
| `seat` | `contact_little` |

The candidate reproduces that unloaded seat exactly. It does not replace the profile, guard, pad shapes or motion tables. The five unloaded positions in reverse describe the unloaded return. In the press study the hand instead releases locally, then returns through `near`, `pregrasp`, `transit` and `rest`. That first transition from the local release also needs an independent check.

## Identity and tests

Run from the source root with the selected native inventory and allowlist for both hands, their guard, the wire bank, contact table and waypoint table present. Supply the neutral export folders.

```sh
python -m slim.simulation.little_seat.preflight --working "$WORKING" --plate "$PLATE"
python -m pytest -q slim/simulation/little_seat
```

The preflight reads the actual part bytes, verifies the production approach with both native readers, and recalculates the two planning targets from the two pad meshes in their local frames. It checks the pose limits and reports the unloaded pad gaps. No rigid-body dynamics, finite-element calculation or hardware motion occurs.

The file pin in [recipe.py](recipe.py) covers [recipe.json](recipe.json). Its identity table covers the raw and canonical [candidate](candidate.json), schedule, seven poses, profile, source data, planner, guard, both native methods, two manifests and selected STLs. The software refuses a different hand or a changed candidate. Changing a checksum alone cannot qualify a timed press.

See [study limits](RUN_NOTES.md) before interpreting the output.
