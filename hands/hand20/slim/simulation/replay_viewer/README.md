# Pickup replay page

One offline HTML that shows up to twelve recorded MuJoCo pickups in daylight on the real CAD surface: which part pushes on the object, how hard, how much joint torque it took, when it slides, and why a run gets no credit as a grip. It draws recorded solver steps only. It never runs physics, blends frames or claims a hardware result.

```sh
python -m slim.simulation.replay_viewer.build --manifest <export/manifest.json> \
  --trial "Ball, thumb pad=<trial>.replay.json" --trial "Block=<other>.replay.json" --out dist/simulation/replay.html
node slim/simulation/replay_viewer/smoke.mjs dist/simulation/replay.html output/replay-shots              # add --no-webgl for the plain drawing
REPLAY_MANIFEST=<export/manifest.json> REPLAY_FILES=<a.replay.json>:<b.replay.json> python -m pytest slim/simulation/replay_viewer -q
```

Input is `hand20.slim.trial_replay.v0.2` from `slim/simulation/trial_replay`, plus the full export the trials ran on, including its `reference/` meshes. `--date 2026-12-30` prints a date on the page.

Runs from the grasp searches (`card_balance_replay`, `short_card_replay` and `ball_oblique_replay`, all v0.1) are read too, as previews only. Keep each beside the summary and 1000 Hz effort file it was saved with. The summary must name that exact replay, grasp, export and effort file, and the effort must match the frames. The page says what such a file does not store.

## The working hand

`tools.working_grip` is the authority for the 416-part hand: it holds the grasps and cases and gives the results, but it writes one table row per case and no frames. `trace` repeats both nominal runs and the first ball it dropped, with its own grasps, and records them. It refuses unless every number equals the tool's own row. `agree` then checks every frame against the real CAD of all 416 parts, the 55 wire parts included. `wires` draws all 100 wires again at the recorded angles and measures them, the taps and the wrist board against the object, stand, table, hand and each other, with the pairs, gaps and exemptions of `tools/working_hand/motion.py`. It needs the audit's pin of the same export.

```sh
python -m slim.simulation.replay_viewer.trace --run <working_grip --out folder> --manifest <working/manifest.json> --expected-manifest-sha256 <64 hex> --out <trace folder>
python -m slim.simulation.replay_viewer.agree --manifest <working/manifest.json> <trace folder>/*.replay.json --out <agreement.json>
python -m slim.simulation.replay_viewer.wires --manifest <working/manifest.json> [--pin <motion_inventory.json>] <trace folder>/*.replay.json --out <wires.json>
python -m slim.simulation.replay_viewer.build --preview --manifest <working/manifest.json> --banner "..." --stamp "..." --trial "Ball=<trace folder>/ball_nominal.replay.json" ... --out <page.html>
```

- Use `--mode full` for the tool, or there is no dropped ball. Trace on the same machine and MuJoCo version. If nothing was dropped, there are two runs, not three.
- The page adds the tool's stricter limits to the verdict: 60° at the thumb base, 2.2 mm of finger curl, and no wire touch with the object, stand or table.
- A trace is never final. Its wires are drawn as rigid meshes in their neutral shape. `wires` checks them in the shape they take.
- This export needs its part files, `working_hand.json` and `SHA256SUMS`. The assembly file alone is refused.

## Later recordings and their test tables

The newer 40 mm ball grip (`oblique_ball_handoff`) and the 36 mm side ball grip (`side_wires233`) were recorded by other tools, with less in each file. `records` reads them with `--evidence <folder>`, the folder that `evidence.json` describes: 23 files by relative name and SHA-256. Nothing else is read.

```sh
python -m slim.simulation.replay_viewer.build --preview --manifest <working/manifest.json> --evidence <folder> --wires <wires.json> \
  --trial "40 mm ball, newer grip > Planned start=<folder>/oblique236/ball232_nominal.replay.json" ... --out <page.html>
REPLAY_MANIFEST=<working/manifest.json> REPLAY_EVIDENCE=<folder> python -m pytest slim/simulation/replay_viewer/test_records.py -q
```

- `Group > Run` labels put runs under a tab for each grip. Use them for every run or for none.
- A recording must match its own summary, its row in the test table, its grasp's hash, the hand export and its start position. The start position is checked against the wrist's first frame.
- Counts are worked out from the table rows, one line per set of start positions. Sets are never added together. Two grips share a line only if their tables hold the same start positions and the same friction.
- The side ball files do not state their friction. It is taken from repeats that do, and only when lift, movement and torque agree in every digit. That gives 0.25 for the 24 runs within ±1.2 mm.
- Friction force, contact depth and the stand's share are missing from the side ball files. They stay empty on the page, and arrows then show the straight push only.
- `--wires` takes a report of the `wires` check and matches each run by its hash. The newer ball grip was checked on a repeat run, which is accepted only if joints, wrist, ball and support are the same in every frame. A run without a report says so. A report with a touch stops the build.

## Other exports

An export without its part files works if `assembly.glb` and `SHA256SUMS` are beside the manifest. Every part must then match the manifest's place, size, triangle count and volume.

To rebind the page to a revised hand, change `--manifest` and the `--trial` files. `--banner` and `--stamp` say what a preview is. "Not a result" is always added.

## What is accepted

- **Any page:** the export, profile, geometry, friction inputs, collision code and part roles must match by hash. Every frame must agree with the hand rebuilt from its joint angles, contact forces must add up, and forces on a held object must carry its weight.
- **A final page:** each trial must also be in `pins.json` with the full SHA-256 of the replay, manifest, grasps and assumptions, come from unchanged simulation code, and not be labelled as a test run. The recorder's `publishable` flag is not enough. The list is empty until the physics owner signs trials off.
- **`--preview`** draws trials that are not final. The page then says "Not a result".

## Reading it

- **Real CAD surface** switches between the CAD and the convex pieces the solver collided. Without WebGL the page opens on the pieces, which draw faster. Parts that never touch the object are thinned for drawing, and wires are drawn although the solver did not collide them.
- Blue parts are meant to grip. Orange parts must not carry load. An arrow is the push on the object, friction included.
- The torque strip holds the highest joint torque of every 10 solver steps, when an effort file is given.
- `slip_mm` is shown as "Moved in the hand", because it includes finger flex. Slide per contact is worked out from the recorded poses.
- MuJoCo softens friction, so held objects creep. The page gives the amount when it passes 0.5 mm.
