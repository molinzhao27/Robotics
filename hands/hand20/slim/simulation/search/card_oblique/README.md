# HAND20 Top/Oblique Distal-Pulp Card Strategy (`slim/simulation/search/card_oblique`)

Explicitly separate strategy for the standing `10×24×90 mm` (`32 g`, `stand_mm=0`) card: re-orients only the whole hand's world wrist orientation (`R_world_from_palm`) and `45 mm` free linear approach axis so opposing distal soft pulps meet the card horizontally (`ΔZ = 0.0 mm`, zero vertical couple) from above / oblique top-side. Never mixed with baseline `across=False` lateral key-pinch results.

## Rerun Command (Final Frozen Plate)
```sh
OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 NUMEXPR_NUM_THREADS=1 \
nice -n 15 python -m slim.simulation.search.card_oblique.search \
  --plate-manifest <final_plate/manifest.json> \
  --robust93-json <robust_select_summary.json> \
  --jobs 2 --out out/card-oblique-final --scratch scratch/card-oblique-final
```
