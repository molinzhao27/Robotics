# Local rigid tip check for the 416-part R120 L8 hand

**Round OK remains display-only.** The registered thumb pitch is 81.305° and the strict contact limit is 80°. The index pinch has its own registered pose. Neither endpoint is a motor, force or load approval.

| Measured case | Cup to thumb pad | Nearest other pair | Cup to thumb blade |
|---|---:|---:|---:|
| Registered index pinch | 0.1700 mm | 1.9142 mm | 5.2371 mm |
| Round OK via ready_ok | 0.1650 mm | 2.0023 mm | 5.2385 mm |
| Rejected thumb delay | Collision | 1.6400 mm | 4.9197 mm |

The nearest other pair is the index tip and thumb pad. FCL checks all 648 pairs between 27 index and 24 thumb rigid bodies in each case, on the DIP/PIP and IP/MCP links respectively. The two positive pad and nearest other-pair distances match the registered terminal-leg measurements at four decimal places. A collision depth is a triangle witness and cannot be interpreted as material compression. Mesh vertex normals are descriptive only.

Both fixtures are generated from [the sealed program](../../verification/working416/release.json). `fit_index.json` is the exact `pinch_index` endpoint. `round_ok_pose.json` uses the signed `ready_ok>round_ok` endpoint. Their identities include the profile, skeleton, parent manifest, scene, motion method, program and measured leg. The verifier rejects either fixture in the other's role, any edited angle, unregistered metadata, duplicate keys, or a changed binding.

The negative control is the exact failed sample in `active.viewer.json`, at the end of stage 2 with the thumb delayed 10%. Its original synchronized leg alone was clear. The signed timing failure excludes that leg from the registered playback. The control is never exported as a playable fixture. The current display leg retains its restricted terminal index-pad permission.

## Run offline

From the HAND20 root, use the project environment with NumPy, trimesh, python-fcl and the working-program dependencies. Set `HAND20_WORKING_EXPORT` to the matching production neutral directory. Set `PROOF` to a writable output folder.

```sh
python -B -m tools.thumbaudit.audit_ok_tips --working-export "$HAND20_WORKING_EXPORT" --out-proof "$PROOF"
python -B -m pytest -q -p no:cacheprovider tools/thumbaudit/test_thumbaudit.py
```

The project root is inferred from the script location. Optional `--project`, `--expected-manifest-sha256`, `--index-pose` and `--round-pose` arguments cannot override the sealed identities. The local audit checks manifest bytes, local rigid STL checksums and neutral bounds within 0.05 mm. To verify the full assembly and derive the two fixtures again, use [the working-envelope CLI](../../verification/working_envelope/README.md).

The report covers the three registered local geometries only. Whole-hand clearance comes from separate sealed evidence. This check makes no claim about the palm, other fingers, wire routing, continuous path clearance, elastomer deformation or manufacturing tolerances.
