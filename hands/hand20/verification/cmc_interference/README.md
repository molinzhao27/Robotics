# R120 L8 thumb interference regression

**Hold independent joint jogs.** Staying inside the joint limits or seeing no broad warning can still put a wire through metal. These are nominal geometry counterexamples. They grant no motion, motor, load or physical release.

Use CMC then MCP in degrees, with the other 18 joints zero. Both bend around local −X. Positive bends the joint and negative CMC extends it. The span is B1-S3, part `loom_thumb_mcp`, from T18 to T19. Lane numbers follow T18. The outside diameter is 0.630 mm.

| CMC | MCP | Part and lane | Reproduced result |
|---:|---:|---|---|
| −11 | 0 | `thumb_mcp_yoke` 1, both hands | Centreline inside flange by at least 0.125646 mm |
| −15 | 0 | `thumb_mcp_rotor_screw_3` 1, both | Centreline inside head by at least 0.081302 mm |
| −8.5 | 0 | `thumb_mcp_yoke` 1, both | Jacket gap −0.039743 mm at the mesh |
| +1 | 75 | `thumb_mcp_yoke` 4, both | Jacket gap −0.152985 mm at the extended yoke |
| +5.171875 | 75 | `plate_thumb_mcp_clamp` 1, Plate only | Centreline crosses the clamp twice |

The broad screens are quiet for the two negative centreline cases and the positive clamp case. At +1° and 75° a separate drive-box warning appears. The wire interference still needs its own check. Neither sign of CMC alone establishes clearance.

The analytic margins use only guaranteed flange and screw-head material and already subtract 0.00015 mm of chord sag. Mesh gaps are centreline-to-triangle distance minus 0.315 mm. The same measured pair at Open gives 2.217290 mm on the 44 shared staged routes. Including the 12 working-hand display routes gives 1.700181 mm at Neutral. These are the closest sampled B1-S3 to MCP-link values for those sets. They exclude other pairs. The regression checks the two local features directly. It does not repeat the route survey. Signed 10% timing offsets move the thumb as a unit against the fingers and preserve its CMC/MCP path.

## Reproduce

Install this directory under `hand20/verification` in the matching R120 L8 tree. Run from the hand20 root with the existing HAND20 environment. Use the second form to verify the real neutral manifests, rig inventories and witness STL faces. Both export arguments are optional. The default uses nine pinned, link-local triangles in `faces.jsonl`. The source list includes the guard, solved wire bank, program, rig and motion tables.

```sh
(cd verification/cmc_interference && sha256sum -c SHA256SUMS)
PYTHONPATH=. python -B verification/cmc_interference/test_cmc_interference.py
PYTHONPATH=. python -B verification/cmc_interference/test_cmc_interference.py \
  --working "$WORKING" --plate "$PLATE"
```

A passing regression confirms the interference and the named-route refusal. The real rig verifier accepts Open → Rest and rejects each substituted witness, an unknown route and a mismatched guard. The named program reader also rejects raw vectors as pose names. Raw kinematics, editable Blender bones, manual viewer sliders and low-level interpolation can still display off-program configurations. Never treat them as checked playback. Use only the registered staged player for a motion study.

`stop.json` is a diagnostic hold. No guard, joint limit, approved table, wire bank or CAD is changed.
