# HAND20 Whole-Pickup Soft-Only Plate Search (`slim/simulation/search/whole_cycle`)

Portable, rerunnable search for genuinely **`clean_whole_pickup_full_soft`** Plate grasps evaluated at full `1000 Hz` (`whole_pickup.py` + `trial_replay` v0.2), with strict predeclared train (`nominal` + 6 axial `±2 mm`) -> SHA-256 frozen winner -> disjoint held-out oblique (`6` cases) + 4 mandatory controls + `half_step` + 55-loom audit.

## Rerun Command (for Final Frozen Plate)
```sh
OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 NUMEXPR_NUM_THREADS=1 \
nice -n 15 python -m slim.simulation.search.whole_cycle.search \
  --plate-manifest <final_plate/manifest.json> \
  --bare-manifest <final_bare/manifest.json> \
  --plate-grasps slim/simulation/grasps_plate.json \
  --bare-grasps slim/simulation/grasps_bare_retuned.json \
  --robust93-json <robust_select_summary.json> \
  --trials sphere lateral --jobs 2 \
  --out out/whole-cycle-final --scratch scratch/whole-cycle-final
```

## Tests
```sh
pytest -v slim/simulation/search/whole_cycle/test_whole_cycle.py
```
