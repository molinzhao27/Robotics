# Provisional motion check for a changed skeleton
Proposal. It changes no pin, no allowlist, no pose and no geometry. Released moves still come only from [motion_guard.py](motion_guard.py).

`python -m slim.architecture.motion_candidate` screens the installed profile: the 44 `slim.reach` moves with their own waypoints, and probes at the joint limits. NumPy only. It answers `refused` or `needs_mesh`, **never `clear`**.

## Contract
**1. Two kinds of limit.** Each refusal is a record: `kind`, `scope`, `joints`, `value`, `limit`, `margin` (negative when broken), `unit`, `text`.

| `scope` | `kind` | What a person sees |
|---|---|---|
| `axis` | `axis_limit` | The end of one slider. It never moves |
| `coupled` | `self_curl`, `pip_cap`, `plate_curl` | "Open the end joint first." The slider keeps its full length, the part closed off *now* is shaded |
| `coupled` | `neighbour_gap`, `thumb_cmc_floor`, `drive_box` | Names both joints involved. Neither one is at its limit |

`bend_ranges(q, finger)` gives both ranges for a slider: `axis` (fixed) and `now` (other two bends held still). A coupled refusal must not shorten a joint limit in the profile, URDF or viewer.

**2. The curl limit is a surface, not a corner.** (95, 110, 80) is refused on all four C fingers, yet each angle is reachable: with the Plate cover on and MCP 95 the index can have PIP 102 with DIP 52, or PIP 110 with DIP 32. `plate_curl` is the Plate rule of `motion_guard` (`PLATE_CURL_GAP`, 2.2 mm). The bare hand keeps the 0.55 mm of the profile. Tests therefore probe both sides of the surface at several bends. They never ask for the corner, and never replace a refused pose with the one point `feasible_pose` returns.

**3. Allowed ends do not allow the leg.** The surface is hollow. A straight move between those two index poses is refused on the way. Going through DIP 0 passes the curl rule. Every leg is sampled, not only its ends.

**4. No screen result is a clearance.** On the released skeleton the curl rule allows index and ring at (95, 110, 80), and the meshes of the last audited export touch there: the fingertip meets the finger's own MCP wires from about DIP 63. So the rule does not cover those wires. The mesh check decides, and a real contact is never put down to a "limit corner".

**5. A stale result is an error.** A changed skeleton, part list, mesh or waypoint raises. Nobody catches that error to carry on.

## Patches proposed to the owners
| File | Change |
|---|---|
| `slim/profile.py` | Build `motion_warnings` from the records here, so text and data cannot drift. Then drop the copy in `motion_candidate.py` |
| `motion_guard.py` | `Report.constraints` holds the records when `cause` is `screen`. Verdicts, gaps and hinge sweeps stay as they are |
| `handcad/export.py`, `motion_audit.py`, `motion_guard.py` | **Fixes a hole that is open today.** `staged_move` compares the skeleton and its own files, not the CAD. It still says `clear` after Plate, wire and electronics changes. The export should list the hash of every builder and data file it used, `pin` should keep that list, and `allowlist()` should refuse when a file differs. All moves are then refused until the next audit, which is correct |
| `slim/reach/paths.py` | `load_table` skips `+fan` ends when it compares poses. Compare their bends and thumb too |
| `tools/urdf/limits.py` | State that the curl rule holds for four fingers. The data names only the little finger's cap today |
| `viewer/src/rules.js` | It already tells `bend` from the other conflicts. Add the shaded `now` range |
| `motion_audit.py` | Audit `limit_probes()` next to the 44 moves, as their own list. They are tests, not published moves |

## After the C CAD lands
1. Metal tips, then Plate without the three PIP palm pads (443 parts), then wires for the moved finger bases.
2. Poses: rest, personal, spread and fist, then the four pinches. Solve pinches with the pose screen, taps and wires included.
3. `slim.reach` solves its paths again. A new end needs new waypoints: moving only the end is not enough.
4. `python -m slim.architecture.motion_candidate` must list nothing under `unexpected`.
5. Fresh export, then `motion_audit pin`, `run`, `write`. Read every refusal. Do not lower a required gap to pass.

## Limits
The screen samples each leg at 1 degree or finer. It does not see thumb links, palm, covers or wires. The probes hold the other fingers and the thumb at neutral.
