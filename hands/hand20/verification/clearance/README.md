# HAND20 solid clearance checks

Run from `hands/hand20` with Python 3.12, CadQuery 2.8 and its OCP and NumPy dependencies. No viewer, display, mesh library, network access or exported STEP file is required. The checker reads each design's actual `Part.shape` solids from its CAD builders. It never uses separate packaging models or modifies purchased or printed geometry.

These are discrete forward-kinematics tests. A clear sample does not certify the intervening path, a set of independently attainable joint limits, tolerance stack, bearing load, cable strain or hardware operation. No motor commands are generated.

## Run

Start with the buried hardware and inspect the result before running the larger checks. The default is one OCCT worker, baseline mechanism, neutral and rest if available. Use separate output directories. The examples use a two-process Linux cap and shell timeouts.

```sh
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 VTK_SMP_MAX_THREADS=1 TBB_NUM_THREADS=1
timeout 180 python -m unittest -v verification.clearance.test_clearance

timeout 300 python -m verification.clearance \
  --module drives --module transmission --pose neutral --pose rest \
  --focus 'joint:index_mcp' --cache .work/pairs.sqlite --out .work/station

timeout 1800 python -m verification.clearance \
  --pose neutral --pose rest --pose personal --jobs 2 \
  --cache .work/pairs.sqlite --out .work/bare

timeout 600 python -m verification.clearance \
  --profile slim --module drives --pose all --jobs 2 \
  --cache .work/pairs.sqlite --out .work/slim-drives

timeout 10800 python -m verification.clearance \
  --variant all --pose all --motion neutral:personal --motion neutral:rest \
  --motion neutral:spread --motion neutral:pinch --motion neutral:fist \
  --steps 7 --jobs 2 --cache .work/pairs.sqlite --out .work/covered
```

- `--profile baseline` uses `handcad.assembly` and `handcad.skeleton`. `--profile slim` uses `slim.assembly` and `slim.profile`, including thumb tilt, fixed fan, distinct spread limits, direct roots and 3 mm output screws. Slim has no transmission module. Only the selected profile supplies poses and transforms. Omit `--module drives` in the Slim example to check the complete mechanism. A missing builder makes the requested check incomplete.
- `--variant` selects mechanism, balanced, organic, mechanical or all. The mechanism can be shared across variants. Only parts present together in one variant are compared. If a cover builder fails in an all-variant run, the available variants still receive checks and the whole run returns incomplete.
- Repeat `--module` to **build only** those modules. Repeat `--focus` to match either endpoint **against everything built**. Add `--against` to constrain the other endpoint. Each side accepts case-sensitive part-name globs or `group:`, `link:`, `joint:` (metadata), or `channel:` (rigid, soft, routing). Quote wildcards in a shell. Empty selections fail.
- Repeat `--pose` and `--motion START:END`. Each motion uses linear interpolation in joint degrees. `--steps` includes both endpoints. Endpoints are shared by name. Multiple segments never create implicit transitions between them. `--axis all` sweeps all 20 axes **one at a time** with other angles zero. Use `--axis thumb_cmc` etc. for just one. No angles are clamped.
- Additional fitted poses or waypoints can be supplied with `--poses-json file.json`. Use an object such as `{"a":{"thumb_cmc":41},"b":{"thumb_cmc":57}}` with `--motion a:b`. Omitted angles are zero. Supply **all** fitted finger angles as well as thumb angles for a grasp. A custom pose cannot shadow a preset. Use `--steps 6` to include an 80% sample. The angle table in the report is the input to reproduce, including custom poses.
- `--converge index`, `middle`, `ring` or `all` deliberately opposes one finger's spread and the next finger's, per pair. `--converge-deg` is the maximum angle **per finger**, defaulting to the shared individual range. The baseline flags over 0.4° difference toward the next finger on the little side and reports violations of the two baseline coupled hard-collision guards (`little_mcp + little_pip ≤ 180°`, `thumb_cmc ≥ 0°` when `thumb_opposition > 15°`) in `coupled_warnings` while still measuring the requested diagnostic angles. Slim s0.2 screens bend-dependent projected finger strips below 0.5 mm and reports the little PIP derating above 80° MCP and the thumb CMC floor (`thumb_cmc < 5°` when `thumb_opposition ∈ [20°, 70°]`). The tests still measure the requested angles. These warnings do not replace solid checks.

## Targeted regressions

```sh
# Use the actual Slim thumb, including its 20 rotor screws and 12 ear screws.
timeout 360 python -m verification.clearance --profile slim --module drives --module thumb \
  --motion neutral:rest --steps 3 --all-results --out .work/slim-thumb

# The opposition yoke carries the CMC seat. Check every degree, including 41, 57 and 65.
timeout 300 python -m verification.clearance --module thumb \
  --focus thumb_cmc_yoke --against thumb_opposition_yoke \
  --axis thumb_cmc --steps 81 --all-results --out .work/thumb

# Check both distal harness regions with the current structure included.
timeout 600 python -m verification.clearance --motion neutral:personal --steps 5 \
  --focus '*index_dip*' --focus '*ring_pip*' \
  --against '*middle_dip*' --against '*little_dip*' \
  --near-mm 3 --all-results --cache .work/pairs.sqlite --out .work/loom

# Deliberate baseline negative control. Expect exit 1 and positive common volume.
timeout 300 python -m verification.clearance --module drives --module transmission \
  --focus drive_index_dip_stator --focus 'index_dip_rotor_screw_*' \
  --against drive_middle_dip_stator --converge index --converge-deg 4 --steps 21 \
  --all-results --out .work/convergence
```

## Evidence and exit status

`report.json` records the profile, source hashes, part IDs and links, axes, complete sample angles, thresholds, hardware mismatches, coverage and worst findings. `findings.jsonl` gives one row per pair and distinct relative configuration. Arrays `poses` and `variants` identify equivalent occurrences. Witnesses are in world mm for the **first** listed pose. An overlap centroid can fall outside a nonconvex intersection. Inspect the exact pair at that pose. The file includes all findings and the first exact check. `--all-results` includes every evaluated clear pair. `--near-mm 1` also measures and reports clear pairs up to 1 mm.

| Result | Meaning |
|---|---|
| `clear_sampled`, exit 0 | No hard or review finding in the requested subset and samples |
| `review`, exit 0 or 1 with `--strict-review` | Routing or soft fit, unassigned contact, trace overlap or spread warning needs review |
| `fail`, exit 1 | Hard rigid finding or hardware contract mismatch |
| `incomplete`, exit 2 | Missing or invalid geometry, unsupported pose, failed kernel operation or invalid input |
| `running` or interrupted | Incomplete. Discard any implied result and rerun with the same cache |

For each supported pose and variant, `pairs = broad_rejected + exact`. The per-pose counts include reused checks. Top-level counts count distinct jobs. `mechanism_complete` describes which modules were built. Check `selectors` before interpreting pair coverage, and inspect `hardware_mismatches` and `unsupported` separately.

In `moving_rigid`, the minimum-gap interval combines the smallest measured gap with the smallest conservative bound for excluded pairs. Equal endpoints establish the measured minimum at that sample. A null upper endpoint means every eligible pair was proven outside the search range by bounds. The internal stator/rotor gap and fixed-link fits are outside this statistic.

To list hard findings and kernel failures, including both part IDs and the first pose, use

```sh
jq -c 'select(.level=="hard" or .level=="error") |
  {a,b,pose:.poses[0],code,common_mm3,common_lower_mm3,gap_mm,error}' .work/bare/findings.jsonl
jq '{status,hardware_mismatches,unsupported,spread_warnings,coupled_warnings,coverage}' .work/bare/report.json
```

## What is measured

1. Validate 20 unique unit axes, parent tree, proper transforms, posed revolute rotations and coaxial drive frames. Verify purchased drive stations, screw centres and links, insertion limits and Slim stack dimensions for selected modules. Null, invalid, open or nonpositive solid inputs fail. Pairs are distinct Part instances, including same-link, adjacent and nonadjacent parts.
2. Project conservative analytic neutral boxes through the link deltas and reject by Euclidean box separation only beyond the search radius. Force named interfaces into the narrow phase, including displaced seats. A far-only selection still gets an exact witness. The default running targets are 0.4 mm between rigid parts and 0.8 mm when a cover participates. `--rigid-mm` and `--cover-mm` override them.
3. For boxes that can overlap, compute a non-destructive OCCT solid common and integrate the closed solids in mm³. For zero common or separated boxes calculate actual nearest points with OCCT extrema. Zero distance alone cannot certify contact. If OCCT returns an empty common at touching surfaces, probe nearby points using solid classifiers. An interior point with positive distance to all boundary shells supplies a conservative inscribed-ball proof (`method=interior_proof`, `common_lower_mm3`, `common_mm3=null`). Probe misses never establish separation. Finite kernel precision and pathological trimmed surfaces remain limitations.
4. A rigid overlap above `--noise-mm3` (default 0.000001 mm³) is hard even for intended screw threads or seats. Smaller measured positives remain visible for review. Touch is ≤0.00001 mm by default (`--touch-mm`). Running-target comparisons (`--rigid-mm`, `--cover-mm`) apply a fixed `1e-9` mm absolute roundoff guard (`target_roundoff_mm` in `report.json`) so exact 0.400 mm stops measuring `0.399999999999983` after world transforms do not false-fail, while `0.399999` still fails hard; raw OCCT `gap_mm` values, touch checks, volume checks and cache keys are never padded. Only explicitly named zero-volume interfaces count as nominal mates. A positive gap inside the purchased stator/rotor pair is logged separately. The printed Slim finger tips slide over their metal tongues with 0.20 mm allowance. Their two screws must still seat. Unknown fixed contact requires review. Other fixed rigid assembly gaps are informational. Harness envelopes and deformable materials are measured separately, including their contacts with rigid hardware. Reference motor faces, pads and connector keepouts remain rigid.
5. Exact relative results are reused only for the same pair and unchanged joint angles along its connecting path. An opt-in `POSED_WORLD` cover or moving loom is rebuilt for each sample without a second delta, spooled as binary B-reps and checked with its actual world geometry; rigid parts (such as boards and connectors) inside a posed wiring module remain on their link and are verified not to drift, while static looms follow their link delta directly. A failed solve or inconsistent part inventory marks that variant and pose unsupported. A persistent SQLite cache keys measurements on the two binary B-reps, relative transform, overlap mode, kernel versions and measurement code. Only the parent writes the cache. Kernel errors are never cached.
