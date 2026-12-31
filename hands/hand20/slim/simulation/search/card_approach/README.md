# HAND20 Lateral Card Approach & Bilateral-Timing Study (`slim/simulation/search/card_approach`)

Investigates whether leveling the vertical contact couple (`Z_thumb_pad - Z_index_cup`) and synchronizing bilateral pad arrival inside `[CLOSE=0.75, PRELOAD=1.50]` eliminates the `52–92°` pre-lift card tip-over on unmodified card/table/physics/rules (`1000 Hz` `whole_pickup`).

## Rerun Command (Final Frozen Plate)
```sh
OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 NUMEXPR_NUM_THREADS=1 \
nice -n 15 python -m slim.simulation.search.card_approach.search \
  --plate-manifest <final_plate/manifest.json> \
  --plate-grasps slim/simulation/grasps_plate.json \
  --jobs 2 --out out/card-approach-final --scratch scratch/card-approach-final
```
