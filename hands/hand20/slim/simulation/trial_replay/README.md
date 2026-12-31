# HAND20 Slim Technical Trial Replay & Whole-Pickup Verdict (`slim/simulation/trial_replay`)

Opt-in, zero-GL recorder (`hand20.slim.trial_replay.v0.2`) for real evaluated MuJoCo `slab` trials (`30` or `60` fps) with **full-solver-rate (`1000 Hz`) whole-pickup auditing** from initial touch through release/end. Preserves historical lift-only (`t >= RAISE`) measurements verbatim under `verdict.historical_lift_only` alongside the independent `verdict.whole_pickup` (preventing false clean passes from pre-lift stator/hood/fixture snags or excessive flips).

## CLI
```sh
python -m slim.simulation.trial_replay.recorder \
  --manifest <strict/manifest.json> \
  --grasps slim/simulation/grasps_plate.json \
  --trial lateral --depth-mm -2.0 --case-label lateral_depth_m2 \
  --fps 30 --out out/lateral_depth_m2.replay.json
```

## Schema (`hand20.slim.trial_replay.v0.2`)
- **Top-level:** `schema`, `qualification`, `publishable`, `controller_or_hardware_claim`, `collision_model`, `collision_model_note`, `slip_definition` (object center relative to moving palm frame incl. finger flex, NOT true contact-surface slip), `units`, `frames_convention`, `provenance` (full 64-hex SHA-256 of manifest, grasps, assumptions, and simulation/audit/recorder sources), `trial`, `commanded` (`pre_deg[20]`, `grip_deg[20]`), `excluded_pivot_pairs[20]`, `fixtures`, `simulation_config`, `verdict` (`whole_pickup` + `historical_lift_only`), `frames[]`.
- **Each frame (`frames[k]`):** `step`, `t_s`, `phase`, `q_deg[20]`, `palm_pos_mm[3]`, `palm_quat_wxyz[4]`, `object_pos_mm[3]`, `object_quat_wxyz[4]`, `lift_mm`, `slip_mm`, `peak_torque_Nm`, `at_cap`, `normal_total_N`, `support_N`, `contacts[]` (`part`, `body`, `material`, `bucket`, `approved_soft`, `normal_N`, `friction_world_N[3]`, `max_depth_mm`, `load_fraction`, `pos_world_mm[3]`, `pos_local_mm[3]`, `normal_world[3]`), `hand_fixture_contacts[]`, `hand_self_contacts[]`.

## Tests
```sh
pytest -v slim/simulation/trial_replay/test_whole_pickup.py slim/simulation/trial_replay/test_trial_replay.py
```
