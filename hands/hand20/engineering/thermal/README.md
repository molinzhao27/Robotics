# HAND20 R120 L8 thermal study

[First fit and measurement plan](slim_results.md) · [Geometry and mass](slim_exposed_results.md) · [Passive bench checks](BENCH.md)

The first fit is a supported inspection with power disconnected. Both simulated unpowered block approaches hit hardware. No live test, payload, duty cycle, touch temperature or power-loss behaviour is approved.

## Basis of the estimates

The [neutral inputs](slim_exposed_anchors.json) record all five exports for the −120° thumb with +8° lift. Five stators sit in the palm and fifteen on links. Volumes, material estimates, measured mesh areas and drawn wire lengths come from these exports. The [load inputs](slim_anchors.json) use the [bare load study](../../slim/loads/README.md) and [registered paths](../../slim/reach/README.md). The comparison checks all 44 paths, including the ten that enter or leave the ring pose. The four thumb pairs have small positive gaps. Assuming an opposing 2 N normal force at the closest points probes heating after a hypothetical closure. Each joint takes its own worst gravity direction. Those directions need not occur together.

The Working pickup simulation uses 7.85 g/cm³ for plain steel. The static ledger uses 7.90 g/cm³. This accounts for the 0.029 g difference on Working. The thermal calculation uses the static ledger. The pickup peaks, the 0.21 N·m simulation cap and the catalogue torque figures give no continuous rating.

The [assumed ranges](slim_assumptions.json) are unchanged. The model deposits idle loss at the case and estimated copper loss in the winding. Holding loss varies with the square of torque and inversely with both motor constant squared and the square of effective holding efficiency. This factor includes friction. The model uses 100 for internal reduction and a direct output connection to each hinge.

The glove models allocate area to the digits and the remainder to the palm. Digit heat capacities use their shares of the cover mass estimate. The palm surface retains the common 3 J/K approximation. Pearl uses the existing silicone properties as a proxy for its composite. Air gaps, airflow, wall compression and heat paths through seats remain unknown. There is no calibrated board loss, thermal sensor model, contact heating, wearer heat or drive protection model. The single-digit examples in this directory are arithmetic checks only. They supply no hand geometry or operating limits here.

## Reproduce

From this directory in the complete project, the saved comparison and tests use only the Python standard library.

```sh
python3 -B slim_case.py
python3 -B slim_exposed.py
python3 -B -m unittest test_model test_slim_case test_slim_exposed
```

To verify original files, use the project Python with NumPy and trimesh. Set each build variable to the neutral folder containing its manifest, STEP and meshes. Set `PICKUP` to the Working pickup proof folder containing the model and full trials.

```sh
python -B slim_inputs.py --bare "$BARE" --working "$WORKING" --plate "$PLATE" \
  --seam "$SEAM" --pearl "$PEARL" --reach ../../slim/reach/results \
  --loads ../../slim/loads/results --pickup "$PICKUP"
```

`slim_inputs.py --out DIR` stages both extracts for review. Check the source and load records before replacing the extracts and their digest in `slim_case.py`. Regenerate both notes with `slim_exposed.py --write` and `slim_case.py --write`. Add `--proof comparison.json` to the latter for numeric results. The four columns give maximum rises for the winding, case or link, outside surface and palm core. If any channel exceeds the 75 K reporting cutoff, the other channels for that point are withheld.
