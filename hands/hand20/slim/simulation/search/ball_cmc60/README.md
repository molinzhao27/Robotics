# `slim.simulation.search.ball_cmc60`

## R120 L8 fixed sphere, 32 g

Use the exact commands in [fit_ballstop.json](fit_ballstop.json). The file digest is `b8bfea7d564ca3ef2ddb81657f4d3c8158ef63470ce14a187cb796e624b46da2`. The R120 fit was supplied independently by the pickup-load study. `load_r120_spec(rig)` checks the original bytes before reading the angles and rejects a different live geometry. Earlier pockets remain available by their historical labels and fingerprints. They are rejected by the current hand. Never change a stored ID to revive a trial.

From the HAND20 root, use one CPU and one BLAS thread.

```sh
python -m slim.simulation.search.ball_cmc60.r120 --out proxy.json
python -m slim.simulation.search.ball_cmc60.r120   --working-manifest "$MANIFEST" --expected-manifest-sha256 "$DIGEST" --out working.json
```

For CAD use the matching neutral 416 export, its verified parent proof and actual STL files. The loader checks the fresh wire stamp, skeleton, geometry, cast surfaces and coverage of 361 rigid solids. All 55 references stay excluded from collision geometry. Wire clearance must be evaluated separately against the moving hand. A rounded-proxy pickup cannot establish full soft contact.

The sphere is free on a 95 mm stand of radius 16 mm. Its radius is 20 mm. The world-X wrist tilt is +18°, early-close exponent 1 and thumb lead −0.18. The commanded thumb CMC peaks at 57.835°. Check the commanded and simulated powered extrema against 60° without rounding. The unpowered negative can exceed that operating reserve. Keep the actual excursion and fixture hits in the report.

The nominal case and half-step repeat use the same fixed simulation, 4.55 s at 1 and 0.5 ms respectively, nominal sliding friction 0.25 and the existing 0.21 N·m servo cap. Held-open, unpowered, release and slick (0.08) are required negatives. For release, reopen from 3.30 to 3.75 s and then reverse the approach by 45 mm over 0.55 s with the same smoothstep. The finger targets, gravity, lift and stand remain unchanged. Check residual hand force through the final step and repeat release at 0.5 ms. This is a free release to the table. It does not establish precise return to the stand.

Keep `release_parked` as a separate diagnostic with the wrist left up and stationary. In the initial CAD replay the ball rolled off the stand after separation and wedged between the little spread yoke, MCP link and stand. The proxy lacks those details. Record its actual outcome in each scene. The overall result describes the withdrawal protocol. It does not mark the earlier parked motion as a passing release.

The historical placement search below is a distinct experiment. Its active default input is the horizontal R120 projection. The old plate results and command examples describe their original geometry only.

## Historical horizontal placement search

Standalone, portable full-protocol palmar sphere validation constrained to `thumb_cmc <= 60°` (both commanded and simulated `1000 Hz` actual angles, zero silent clamps) under **100% unmodified** `grasp.scene()` and `whole_pickup` rules.

**Simulation screen only** — no material, torque, certification, or hardware claims (`publishable: false`, `controller_or_hardware_claim: false`, `material_or_torque_claim: false`).

- **Portable SHA-verified seeds (`seeds.py`):** Embeds the validated `palmar_p2` palmar pocket seed (`550156236ea4079b...`) and `ball180_cmc59` recipe (`be521d450bd15707...`), eliminating any dependency on private external `whole_cycle_summary.json` files.
- **Stage 1 (FK/FCL/Loom + No-Silent-Clamp Screen):** Sweeps reduced thumb CMC opening (`58.0°`, `59.0°`) across mild stand-clearing placements `(du, da)`, asserting zero silent clamps (`grasp.check` + exact opening match), `0` self-clashes, and static 55-part loom clearance `>= 1.5 mm`.
- **Stage 2 (1000 Hz Training + SHA-256 Freeze):** Runs stock `1000 Hz` `record_trial` on `nominal` and `TRAIN_AXIAL_2MM` (`7` cases), enforcing `max_cmd_thumb_cmc_deg <= 60.0°` and `max_actual_thumb_cmc_deg <= 60.0°` across all `4,550` steps, and deterministically freezes one winner with a SHA-256 fingerprint before touching sealed held-out.
- **Stage 3 (Sealed Disjoint Held-Out + Controls + Half-Step):** Evaluates 6 unseen disjoint oblique offsets (`SEALED_HELD_OUT_BALL180`, never used during selection), all 4 mandatory controls (`held_open`, `unpowered`, `release`, `slick_mu0.08`), `half_step` (`dt = 0.0005 s`), and exports a 30 fps replay JSON.

## Reproduction (Git + Frozen Plate Manifest Only, 1 Thread / `nice -n 15`)
- Standard `ball_cmc60` (`--mode standard`, default):
```bash
OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 NUMEXPR_NUM_THREADS=1 \
nice -n 15 python -B -m slim.simulation.search.ball_cmc60.search \
  --plate-manifest <FROZEN_PLATE_MECHANICAL_MANIFEST_JSON> \
  --run-label frozen_plate \
  --out <OUT_DIR> \
  --scratch <SCRATCH_DIR>
```
- Finger-lead timing variant (`--mode finger_lead`, `th_lead` roll-in + `SEALED_HELD_OUT_BALL183`):
```bash
OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 NUMEXPR_NUM_THREADS=1 \
nice -n 15 python -B -m slim.simulation.search.ball_cmc60.search \
  --mode finger_lead --max-keep 12 \
  --plate-manifest <FROZEN_PLATE_MECHANICAL_MANIFEST_JSON> \
  --run-label frozen_plate_fl \
  --out <OUT_DIR> \
  --scratch <SCRATCH_DIR>
```
