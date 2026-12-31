# HAND20 Slim Tips-Only (`422`-part) Simulation Comparison (`slim/simulation/tips_only`)

Derives an exact, fail-closed `422`-part tips-only assembly (`412` bare `mechanism` + `10` fingertip-only parts from `mechanical`, preserving bare S8 `M2x6` guard screws and excluding the `24` hard Plate panels) and compares `412` vs `422` vs `446` on unmodified MuJoCo `slab` physics (`mu=0.25`, `0.21 N·m` cap) with zero tolerance for clearance-hood (`plate_thumb_ip_shell`) or nail (`*_nail`) contact.

## Tests
```sh
pytest -v slim/simulation/tips_only/test_tips_only.py
```

## Final Plate Comparison CLI (Ready for Refreshed Plate Manifest)
```sh
python -m slim.simulation.tips_only.compare \
  --bare-manifest <fresh_mechanism/manifest.json> \
  --plate-manifest <fresh_mechanical/manifest.json> \
  --grasps slim/simulation/grasps_plate.json \
  --trials sphere lateral \
  --mode full \
  --out out/tips422-final/ \
  --scratch scratch/tips422-final/
```
Use `--mode smoke` for a ~90 s 1-CPU preflight (`nominal` + `up_+2mm`, `depth_-2mm` + 4 controls) or `--mode full` for nominal + all 6 `±2 mm` axial shifts + 4 controls (~3 min on 1 CPU).
