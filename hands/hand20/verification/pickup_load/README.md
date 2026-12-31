# HAND20 R120 L8 pickup replay

This is a simulation experiment. All dimensions, controller schedules, masses and checks are explicit. Nothing here sends motor commands. The gripper uses the selected −120° and +8° thumb. The unloaded active pinch, the loaded two-pad block pinch and the assisted cylinder wrap are three different motions.

## Inspect the evidence

This directory in a source checkout contains the replay and evidence-test code, not the complete external pickup replay archive. The archive's top-level `SHA256SUMS` and `proof/` ledger (including `frozen.json`, `REPORT.md`, `summary.json`, and `trials.csv`) are separate local artifacts. Obtain the original matching archive and verify its independently supplied checksum manifest before trusting its results. Set `R120_OUT` explicitly to the absolute `proof/` directory. From `hands/hand20`:

```sh
R120_OUT=/absolute/path/to/verified/archive/proof \
  python3 -B verification/pickup_load/test_pickup_load.py -v
```

The standard-library evidence tests do not rerun MuJoCo or verify non-supplied production evidence; a skipped archive/production test means the corresponding qualification is unavailable, not passed. Without the external archive these evidence tests are not a runnable clean-checkout verification. Use the source-only checks documented in [reproduce.md](../../docs/reproduce.md) instead. The original `sha256sum -c SHA256SUMS` command belongs at the verified external archive root, not the Robotics checkout. On macOS with no GNU sha256sum installed, `shasum -a 256 -c SHA256SUMS` checks the same manifest format.

Read `proof/REPORT.md` and `proof/summary.json` first. The three ledgers are `proof/trials.csv`, `proof/motion.csv` and `proof/placement.csv`. Rows under `proof/preliminary` use the earlier R120 study input. `proof/mapped_prior` checks recorded study motion against actual revised geometry. Neither can earn a current pickup verdict. The trial ledger uses paths relative to `proof`. All cases use grams, millimetres, seconds, degrees, newtons and N·m unless marked otherwise.

## Inputs

Use the Linux HAND20 environment and the local experiment archive. Set the following environment variables before starting a fresh run.

| Variable | Value |
|---|---|
| HAND20_DATA | Archive root containing snapshots, wire256, g1-259, program256, reach256, final412-259, final443-259 and final416-259 |
| HAND20_PYTHON | Absolute path to the Linux HAND20 environment Python |
| R120_RUN | New private run directory in scratch with an existing parent directory |

The base is `snapshots/base258/hand20` at 28e2180e. Each replay checks 33 paths in `native.sha256` relative to the staged hand source, including the original motion, dynamics and scoring modules. Stage copies it and overlays only the three supplied wiring files, the G1 motion guard and the two reach data files. It also copies the working-hand inventory (71d07a1f…) and the released working-hand allowlist (51c9f62b…). The guard checks those exact digests, the physical G1 scene and method, and all 20 hinge results. The 412, 443 and 416 roots are `final412-259/out/neutral`, `final443-259/out/neutral` and `final416-259/out/neutral`. The externally supplied hashes of the archive files are fixed in `inputs.json`. The actual 416 export must pass the original verifier against both parents. This code never manufactures an export from spare parts. The active index pinch matches both contact and waypoint sources. Round OK is a separate inspection pose.

## Bounded replay

Run from this directory with Bash. Each group is a foreground command with per-process memory, CPU, niceness, RAM, disk and timeout checks. The heavy jobs and guard jobs use their own shared locks. The heavy replay reserves 6 GiB and checks for 15 GiB available at lock acquisition. The 3 GiB motion guard checks for 13 GiB. Both require 6 GiB of free swap and a quiet one-second swap sample. A failed command stops its group. Each completed case is saved independently. Resume just the missing cases with the single-case interface below.

```bash
bash cases.sh stage
bash cases.sh ladder
bash cases.sh controls
bash cases.sh return
bash cases.sh profiles
bash cases.sh samples
bash cases.sh verify
bash cases.sh block-controls
bash cases.sh wrap-controls
bash cases.sh guard
bash cases.sh release-clearance
bash cases.sh results
```

The first group verifies the frozen profile, wire stamp and exact bare-terminal accounting. It can run before the 416 export exists. The ladder and controls groups use real MuJoCo dynamics. The return group preserves both the airborne drop and supported return. It compares the common prefixes of eight recorded command, pose, force and time arrays element by element. The profiles group checks all recorded millisecond joint states with the original posture warnings, the 2.2 mm curl rule and the finger strip requirement. It also checks that commanded joint targets match the intended linear segments. The samples group evaluates all rigid references, the 60 moving lanes and the 40 stationary feeds. Run the guard only with its own matching production allowlist. Results are written beneath `R120_RUN/proof`.

```bash
bash replay.sh screen fit_stop,95 fit_strip,32 fit_strip,50
bash replay.sh screen fit_strip,32,release fit_strip,32,mu20
bash replay.sh place fit_strip,32 fit_strip,32,release
bash replay.sh verify fit_stop,95
bash replay.sh moving fit_strip_32_nominal
bash replay.sh report
```

The full verifier calls the original 416 pickup routines. The cache stores their own FCL meshes and can evict and reload them. For long wraps it evicts the five large wrist-feed trees first during initial passes. Set `R120_EVICT_WRIST=0` for the initial least-recently-used cache. This changes only the order of eviction. The verifier still selects all pairs, times and thresholds. A timeout produces no verdict for the unfinished row. The independent archive mapping can be reproduced by setting `R120_OUT` to a scratch copy of the bundled proof in a staged environment and running `thumb_refs.py --prior --all-refs` with the four recorded nominal keys. It checks every triangle using full FCL for the small parts and enclosing spheres for clustered loom triangles. A lower bound above zero proves separation at that instant only.

## Reading a result

A mass sweep changes only object mass and the inertia derived from it. The command arrays and XML with only the mass value masked must hash identically within a ladder. The dynamics screen requires ordinary retention, accepted contact types, curl reserve, no forbidden hand or fixture contact, no saturation, no CMC demand above 60° and the recorded pad limits. The 416 replay also checks the true triangles independently. An unpowered control can drop an object and still violate a joint or contact limit.

The pickup ledger requires the dynamics screen, native 416 replay, negative controls, half timestep, working-hand guard, recorded joint checks and moving-wire checks for the same recipe and mass. The guard checks the commanded path and piecewise-linear chords through the measured joint history with at most 0.075° interpolation residual at simulation samples. It records blocked or unproven legs without clipping. Sampling and interpolation leave uncertainty between frames. The extra placement screen reports release force, gap, support, orientation and late drift separately. Its descriptive upright and settling thresholds are 5° and 1 mm over the final 250 ms.

The model uses convex CAD pieces for object and table contact and proxies for hand self-contact. The 55 electronics and wire reference parts do not apply contact forces in MuJoCo. Their separate clearance checks cannot establish real wear, friction, flexing cable forces or a physical load rating.
