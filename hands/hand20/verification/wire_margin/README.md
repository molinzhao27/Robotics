# Slim wiring cheek-margin, virtual-wall & cut-length QC audit (`verification.wire_margin`)

Deterministic single-thread verification of Slim MCP-to-PIP wire-to-cheek clearance under the physical cheek wall (`BONE_X = -9.500 mm`, no artificial wall):

- `audit.py` / `test_wire_margin.py`: quantifies `BONE_X = -9.95` phantom wall reaction and snap-back vs free equilibrium, 2-wire X-stacking above `80°`, and the `0–80°` bench envelope.
- `wire_qc.py` / `test_wire_qc.py`: tests matched (`±0.50 mm`), alternating (`±0.05..0.20 mm`), single-strand defects, negative controls, and forward/backward/return warm-start dependence across all 4 MCP crossings.

## Reproduce

From the HAND20 root (single-threaded OCCT):

```sh
timeout 300 nice -n 15 taskset -c 0 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 python -B -m verification.wire_margin.audit --out out/wire_release88_report.json
timeout 600 nice -n 15 taskset -c 0 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 python -B -m verification.wire_margin.wire_qc --out out/wire_qc_report.json
timeout 180 nice -n 15 taskset -c 0 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 python -B -m unittest -v verification.wire_margin.test_wire_margin verification.wire_margin.test_wire_qc
```
