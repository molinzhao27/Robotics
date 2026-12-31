# HAND20 Slim `tools/rig` — Revision-Agnostic Guard Bridge & Hero Clip Guide

Portable, fail-closed `slim.architecture.motion_guard` integration for `hand20/tools/rig` with zero hardcoded part counts, route counts, or legacy refusal names.

## Key Modules
- `guard_bridge.py` — Revision-agnostic fail-closed binding to `slim.architecture.motion_guard` (`inspect_allowlist_status`, `pin_bare_inventory`, `verify_export_against_inventory`, `resolve_clip_transition`, `verify_motion_plan`). Works identically in ordinary CPython and stock headless Blender 5.3.1 Python (NumPy-only).
- `staged_motion.py` — Generates `motion_staged.json` strictly from `motion_guard`-verified staged waypoints (`--guard working` for the 416-part hand, below).
- `tests/test_guard_ready95.py` — Revision-agnostic test suite covering live stale paths, all-clear synthetic fixtures, partial rejection, and seeded negative controls (runnable under both `pytest` and `blender -b --factory-startup -t 1 -P ...`).
- `tests/test_working416.py` — The 416-part working hand. Needs no Blender and no export.

## Which export gives which rig
| Export (`variant`) | `--mode wired` | `--mode rigid` | Motion list |
| --- | --- | --- | --- |
| Bare (`mechanism`) | 412 parts | 355 parts | Plate, and never cover clearance |
| Plate (`mechanical`) | 412 parts, all covers left out | 355 parts | Plate |
| Working hand (`working`) | 416 parts: 412 + 4 cast cups | 355 parts, no cups, not assured | Its own, `tools/working_hand` |

The two lists never stand in for each other. A plan made for one hand is refused on the other.

## Bare mechanism study
Use the Plate guard and the companion bare inventory for this export. Generate a new plan only when the current inventory and allowlist verify.

```bash
# 1. Inspect live allowlist status (confirm stale == [] and desired transitions are clear)
python3 guard_bridge.py status --project <HAND20_SRC>

# 2. Pin companion bare inventory from the final --final bare mechanism export on the build host
python3 guard_bridge.py pin-bare --export <BARE_EXPORT> --project <HAND20_SRC> --out <OUT>/bare_inventory.json

# 3. Generate a guarded clip. Stop on any refusal.
python3 staged_motion.py --project <HAND20_SRC> --guard plate --poses open pinch_index open fist open --out <OUT>/motion_hero.json

# 4. Build final verified 412-part wired rig in Blender 5.3.1 (fail-closed)
blender -b --factory-startup --python-exit-code 1 -t 1 -P rig.py -- \
  --export <BARE_EXPORT> --out <OUT>/hand20_slim_hero_rig.blend \
  --mode wired --project <HAND20_SRC> \
  --bare-inventory <OUT>/bare_inventory.json \
  --poses <HAND20_SRC>/slim/architecture/profile.json \
  --motion <OUT>/motion_hero.json
```

## R120 L8 working hand
The 416-part hand includes four cast fingertip cups in their own collection. Use a fresh output directory and the current working-hand inventory and allowlist. Never use a bundled plan for production.

The moving looms follow the CAD tangent arcs with both ends, strip edges, rod midpoints and internal biarc joins retained. Each midpoint interval uses six chords, divided equally across a biarc. With the current wire bank this gives 257 rings per conductor at every shape key. The reopened rig check compares the evaluated world ring centers with the independent guard polyline at every integer playback frame. The 0.003 mm visual tolerance includes 0.002 mm of guard chord error. No guard clearance or allowance changes.

**You need**
- An export of `python -m tools.working_hand build` whose `manifest.json` is the one pinned in `tools/working_hand/motion_inventory.json`. Any other manifest is refused.
- Python with NumPy for the plan and pytest for the tests. With CadQuery the full `tools.working_hand.motion` guard runs. Without it, as in stock Blender, `guard_bridge.py` reads the same pin and list with the same refusals. Any other import error stops the run.
- Blender 5.3.1, which needs nothing installed. A GPU is only for rendering.

**Steps**, from `hands/hand20`:
```bash
# 1. Generate the working loop only after its guard approves every transition.
python -m tools.rig.staged_motion --project . --guard working --poses open pinch_index open fist open --out <OUT>/motion.json

# 2. Build the rig
blender -b --factory-startup --python-exit-code 1 -t 1 -P tools/rig/rig.py -- \
  --export <WORKING_EXPORT> --project . --motion <OUT>/motion.json --out <OUT>/working416.blend

# 3. Open it again and measure every pose, frame, half-frame and wire
blender -b <OUT>/working416.blend --factory-startup --python-exit-code 1 -t 1 -P tools/rig/check_wired.py -- \
  --project . --export <WORKING_EXPORT> --report <OUT>/check.json

# 4. Check ok, timeline.markers and timeline.frame_count in the report.
# Queue the four pilot frames described in cinema/README.md before the full sequence.
bash tools/rig/cinema/render_motion81.sh --ranges 380

# 5. At 30 fps the current loop is 380 frames. Pass the verified count to both checks.
blender -b --factory-startup --python-exit-code 1 -t 1 -P tools/rig/cinema/cinema_look.py -- join <OUT>/frames <OUT>/working416.mp4
blender -b --factory-startup --python-exit-code 1 -t 1 -P tools/rig/cinema/mp4_verify.py -- <OUT>/working416.mp4 \
  --faststart --frame-count 380 --out <OUT>/verify.json
python tools/rig/cinema/mp4_verify.py <OUT>/working416.mp4 --frame-count 380 --frames-dir <OUT>/frames --out <OUT>/verify_frames.json

# Tests without Blender
HAND20_PROJECT=. HAND20_RIG_MOTION=<OUT>/motion.json python -m pytest tools/rig/tests
```

**Use it:** open the `.blend` and press Space to play. To pose by hand, select `HAND20 rig`, go to Pose Mode, pick a ring and press R. Hide a collection to look at the mechanism without wires or cups. Steps 4 and 5 never write to the `.blend`.

The pinned cups are rigid. The animation represents precontact nominal geometry only. Physical contact, compression, retention, strength, strain, manufacturing release and motor approval require separate evidence.

## Limitations
- `plate_assured=True` on a rig built from a Plate export describes the export and its motion list. The covers themselves are not in the rig.
- Bare mechanism visual playback is **not** Plate-cover clearance assurance (`plate_assured=False`).
- `motion_guard` wire clearance between samples is a sampled-rate estimate, not a proof of continuous clearance, and never a motor approval or strain certification.
- Manual 20-axis posing in Blender is unconstrained by collision checks.
