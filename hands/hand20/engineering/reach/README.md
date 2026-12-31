# HAND20 reach study

> **Early audit of the 27 mm baseline, archived as run.** The files in [baseline](baseline) describe one early snapshot of the standard geometry. They do not describe the current baseline or the separate HAND20 Slim profile. The skeleton code and configuration, `handcad/core.py`, `handcad/transmission.py` and `simulation/assumptions.json` have all changed since that run. [results.json](baseline/results.json) records the SHA-256 of every input. Replay rejects the archived poses against today's sources, as intended. Run a new solve in a separate output directory before using any pose, reach or clearance figure.

The checks run on the CPU without loading the full assembly or starting a simulator. Use Python 3.12, NumPy, SciPy and CadQuery 2.8 with its OCP bindings. For the independent cross-check, install python-fcl with `python -m pip install -r engineering/reach/requirements.txt` from `hands/hand20`.

## Run

From the HAND20 root, use a separate output directory for each profile.

```sh
python engineering/reach/study.py --out output/reach
python engineering/reach/study.py --profile config/narrow.json --out output/reach-narrow
python engineering/reach/study.py --verify output/reach/poses.json --out output/replay
python engineering/reach/crosscheck.py --run output/reach
```

From another directory, pass `--root /path/to/hand20` to either script. Use a fresh CLI invocation per profile. The default loads the selected root's live skeleton and drive builders. An alternate full skeleton JSON is staged with the modules in a temporary directory under the output path. The source tree stays unchanged. A name resolves under `config/profiles/`, `config/` or `config/skeleton-<name>.json`, then through `HAND20_PROFILE` if the root supports it.

- `--no-cad` skips exact solid queries for quick iteration. `--samples 201` sets the number of samples per leg for soft and obstacle checks.
- `targets.json` contains just the numeric Personal targets and provenance. `--personal /path/to/personal.json` re-extracts them. A different reference or geometry requires a new solve. Replay rejects a mismatched input hash.
- `poses.json` stores degrees by digit, ordered as in the skeleton. Convert a row to a flat mapping with `dict(zip(sk.JOINTS, (x for d in sk.DIGITS for x in row[d]), strict=True))`. Use the entire row, including supporting fingers. Object digit IDs index `sk.DIGITS`.
- For a pose, start at the shared neutral and insert any `via[pose]` rows in order. For transitions named `A_to_B`, start at fitted A, follow `via[A_to_B]` if present and finish at fitted B. Interpolate linearly in degrees. Reversing the same leg retraces it. Only paths in `results.json` have been assessed. Keep diagnostic poses and rejected shortcuts out of command sequences.
- A nonzero exit or nonempty `failed` list requires review. Inspect contact angles and errors even after a pass. A successful check establishes the modeled clearances and requested contacts, without asserting a global optimum, exact Personal match or hardware readiness.

## Method and limits

The solver reads the actual joint origins, signed axes, limits, clocks, lengths and interface dimensions. It compares its batched forward kinematics to the shared `frames`, `tips` and `drive_frame` calls. Bounded SLSQP uses fixed starting poses, three starts per pair contact, scaled numerical gradients and repeated full-pair screening. Open fits keep long bends straight. Flexed fits limit spread and penalize posture change. Coupling bands and contact angles are study choices. Pad radii and the central palm box come from `simulation/assumptions.json`.

Each drive has a capped barrel, rear keepout, front boss/head cylinder and stator ear box. Testing separating directions gives a conservative lower bound. For each path interval, subtract half its duration times both stacks' maximum point speeds from the midpoint bound. Speed uses each upstream angular rate times remaining chain length plus enclosing radius. Own-axis output rotation leaves the cylinder unchanged. Subdivide until the 0.4 mm test succeeds or mark it unresolved. This bound applies only to these envelopes. Negative projected gaps require investigation.

The CAD pass uses the stator's parent and the rotor's child transforms. Bounds on oriented boxes and enclosing spheres prune inter-station pairs. Open CASCADE evaluates the remaining B-rep distances and common volumes at contact. Only components within one drive station are excluded. The separate FCL script recomputes transforms from the shared skeleton and checks all saved endpoints and waypoints.

Rounded segment, palm-box and object clearances are sampled. The central palm guard covers bend-to-tip segments. Adjacent soft segments share a joint. A segment's own bounding drives are excluded from its proxy test. All other drive pairs remain active. The hard finger bridges, cover deformation, full palm, wiring motion, torque and grip stability need separate qualification.
