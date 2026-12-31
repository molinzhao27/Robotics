# `slim.simulation.search` — Two-Stage Geometric-First Pad-Only Grasp Search

Portable supplemental subpackage (zero overlap with existing `slim/simulation/*.py`) for searching plausible pad-only grasp candidates and approach trajectories on strict `mechanism` or future refreshed `mechanical` (Plate) manifests.

## Architecture
1. **Stage 1 (`geometry.py` — Actual-STL FCL Gate, no MuJoCo):** Classifies all exported solids into `pad`, `shell`, and `forbidden` (`screw`, `_nail`, `_back`, `stator`, `rotor`, `cheek`, `brace`, `guard`, `board`). Screens every candidate across `q_pre`, 45 mm approach sweep, close path (`pre -> grip`), and `q_grip` for 20-axis coupled rules (`rig.warnings == ()`), cross-link FCL self-clashes (`Solids.meeting() - mated == empty`), approach clearance, and forbidden hard-part clearance.
2. **Stage 2 (`pipeline.py` — Strict Slab MuJoCo Verifier):** Evaluates Stage-1 survivors using unmodified `grasp.simulate` (`slab`, `mu = 0.25`, `0.21 N·m` cap, 45 mm approach, 60 mm lift, 2.0 s hold), runs negative + release controls (`held_open`, `unpowered`, `release`, `slick`), and enforces `clean_pad_grasp` acceptance (honestly reporting rejected/infeasible classes).

## Run (Portable, Single-CPU)

```sh
# Unit & negative-control tests
python -m pytest -q slim/simulation/search/test_search.py

# Bounded dry-run on strict bare mechanism (412 parts)
python -m slim.simulation.search.pipeline \
  --manifest <mechanism/manifest.json> \
  --expect-variant mechanism \
  --seed-grasps slim/simulation/grasps_bare_retuned.json \
  --candidates 6 --max-mujoco 3 --out out/

# Post-Opus run on refreshed strict Plate manifest (446+ parts)
python -m slim.simulation.search.pipeline \
  --manifest <refreshed_mechanical/manifest.json> \
  --expect-variant mechanical \
  --seed-grasps slim/simulation/grasps_plate.json \
  --candidates 20 --max-mujoco 6 --out out/plate-search/
```
