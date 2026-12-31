# `slim.simulation.short_card` — Bounded `thumb_cmc` Standing-Card Study

Reusable, non-publishable study tool (`eligible_or_publishable: false`, `publishable: false`, no release flag) testing bounded `thumb_cmc` standing-card pickups (`<= 60°` and `<= 55°`) against the unmodified `65°` `cardbalance170` baseline. Preserves all active holds and is intended to be rerun after CAD tip revisions.

## Key Guardrails
- **Zero global joint-limit or physics edits:** Unmodified skeleton, MuJoCo model, `10×24×90 mm` (`32 g`) standing card, `mu = 0.25`, `0.21 N·m` 1 kHz actuation torque cap, timing envelope, and `whole_pickup` + `score.score` gates (zero nail/hood credit).
- **No silent clipping & cold-drift guard:** Candidates are explicitly generated with `thumb_cmc <= limit_deg - margin_deg` (`~58°` for `60°`, `~53°` for `55°`) and audited at `1000 Hz` across all `4550` steps plus the final post-step state; any powered run where commanded or actual `thumb_cmc` exceeds `limit_deg`, or where pre-close settle/approach cold drift exceeds `1.0°`, is rejected.
- **Train -> Lock -> Fresh Unseen Held-Out:** Selection uses only `nominal` + `TRAIN_WORLD_2MM`; the split is pinned by `LOCKED_SPLIT_SHA256` (`03ff5058…`). Winners are locked with a SHA-256 fingerprint (verified fail-closed in `replay_locked.py`) before evaluating `NEW_HELD_OUT_SHORTCARD177`, 4 mandatory controls (`held_open`, `unpowered`, `release`, `slick_mu0.08`), and `half_step` (`dt = 0.0005 s`).
- **Exact Effort Sidecars:** Emits `hand20.slim.trial_effort_sidecar.v0.1` (`.effort.json.gz`) bound via SHA-256 to each nominal 30 fps replay, asserting `0.21 N·m` 1 kHz clamp consistency (`thermal_or_current_model: null`, `eligible_or_publishable: false`, `publishable: false`).

## Usage (Single-CPU Bounded)
```bash
OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 NUMEXPR_NUM_THREADS=1 \
taskset -c 0 nice -n 15 timeout 1200 python <ONE_THREAD_PY> -m slim.simulation.short_card.search \
  --plate-manifest <MASTER58_MECHANICAL_MANIFEST_JSON> \
  --robust93-json <ROBUST93_SUMMARY_JSON> \
  --baseline-summary-json <CARDBALANCE170_SUMMARY_JSON> \
  --limits 60 55 --margin-deg 2.0 --max-keep 12 \
  --out <OUT_DIR>
```

## Unit Tests
```bash
pytest hand20/slim/simulation/short_card/test_short_card.py
```
