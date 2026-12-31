# Slim single-layer 4-wire guide study (`verification.wire_guide`)

Fail-closed evaluation of physically realizable floating single-layer guides for 4 flexible `0.63 mm` (28 AWG) strands inside the existing `1.350 mm` Slim MCP chase (`-10.850` to `-9.500 mm`). Zero artificial solver walls; accounts for 3D sleeve intrusion on both `+X` and `-X` faces and tests spontaneous out-of-plane buckling with explicit `+0.20 mm` imperfection kicks.

## 3D Finite-Width Flat Sleeve Envelope Study ([ENVELOPE.md](ENVELOPE.md))

Exploratory pre-new-Plate (`base100`) follow-up ([envelope.py](envelope.py), [test_envelope.py](test_envelope.py)) showing that the earlier `0.49 mm` simplified clearance omits 3D finite width, lap/pinch seam thickness, and dynamic Y–Z wire fan-out (`3.84 mm` wire span → `4.75 mm` sleeve width). In 3D against earlier `plate_*_mcp_back` geometry, the flat sleeve crosses previous `plate_middle_mcp_back` (`0.0000 mm` contact), drops to `0.387 mm` (`< 0.40 mm`) at `±0.10 mm` (`0.241 mm` at `±0.20 mm` kicked `95°`), and carries **no physical qualification**.

## Split-Guide & Adopted-Plate Proposal Studies ([SPLIT_GUIDES.md](SPLIT_GUIDES.md), [ADOPTED_PLATE.md](ADOPTED_PLATE.md))

Proposal and gap studies only ([split_guides.py](split_guides.py), [adopted_plate_check.py](adopted_plate_check.py), [test_split_guides.py](test_split_guides.py), [test_adopted_plate.py](test_adopted_plate.py)) evaluated against `base110` (`3762478c` / `209bc2f556` Plate) and subject to refresh on any forthcoming geometry change. **Not part of the current assembly and NOT physically or production qualified.**

## Reproduce

From the HAND20 root (single-threaded OCCT):

```sh
timeout 300 nice -n 15 taskset -c 0 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 python -B -m verification.wire_guide.guide_study --out out/wire_guide_report.json
timeout 180 nice -n 15 taskset -c 0 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 python -B -m unittest -v verification.wire_guide.test_wire_guide verification.wire_guide.test_envelope
```
