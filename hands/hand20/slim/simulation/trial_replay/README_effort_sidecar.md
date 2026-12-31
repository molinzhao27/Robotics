# Optional Full-Rate Actuator Effort Sidecar (`slim/simulation/trial_replay/effort_sidecar.py`)

Additive, **disabled-by-default** instrumentation that emits a compact full-solver-rate (`1000 Hz`, ~4,550 steps × 20 joints) actuator effort sidecar (`hand20.slim.trial_effort_sidecar.v0.1`) alongside the exact unmodified `hand20.slim.trial_replay.v0.2` JSON.

- **Zero physics/collision/scorer/v0.2 schema changes:** Wraps `recorder.record_trial(...)` verbatim; standard `v0.2` replay JSON is bit-for-bit identical with and without `--effort-sidecar`.
- **Contents:** Signed post-cap actuator torque (`N·m`) for all 20 named joints at every step, timestamps (`t_s`), genuine MuJoCo affine PD pre-cap commands (`kp*(ctrl - q) - kv*qvel`, verified against post-cap clamp; `null` when unpowered), per-joint `torque_cap_Nm` & clip counts, and exact provenance SHA-256 hashes binding the sidecar to its matching `v0.2` replay JSON.
- **Strict claim boundary:** Never eligible or publishable (`eligible_or_publishable: false`, `publishable: false`); contains **zero** fictitious thermal, electrical current, winding temperature, or hardware-rating data (`thermal_or_current_model: null`).

## Usage
```sh
python -m slim.simulation.trial_replay.effort_sidecar \
  --manifest <strict/manifest.json> \
  --grasps slim/simulation/grasps_plate.json \
  --trial sphere --case-label smoke_plate \
  --fps 30 --out out/smoke.replay.json \
  --effort-sidecar out/smoke.effort.json.gz
```
Omit `--effort-sidecar` to emit only the standard `v0.2` replay JSON.
