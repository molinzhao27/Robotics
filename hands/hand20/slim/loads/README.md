# R120 L8 quasi-static load screen

[The results](results/summary.json) describe a neutral bare mechanism with the registered pose set. They give theoretical shaft-torque ceilings for hypothetical applied forces. No grip, pressure, payload, bearing, strength, thermal, fatigue or motor approval follows from these values.

## Physical assumptions

The ledger reads one complete 412-part neutral export, verifies the profile, transforms, stations and mesh bytes, and compares the live builders with the manifest. It weighs the rigid mechanism and the fixed wrist interposer and loom band. It explicitly excludes the ten connector references, twenty rear taps and twenty-five moving bundles. Cups and the other Plate covers add no mass to this bare-mechanism screen. Their landing geometry only supplies the pinch force direction and point. Consult the full-system mass model separately.

Catalog masses take precedence over nominal density times volume. Density assumptions and the part omissions are recorded in the summary. The A-A-52081 lacing-tape estimate uses solid PET at 1.38 g/cm³ over the modeled band volume. Actual cut length, packing, finish, moisture and knot mass remain unmeasured. Check the supplied finish and weigh the installed sample before using that value for hardware.

Each joint sees its distal weight and an external point force. The model uses the worst gravity orientation for each joint and the 1:1 drive torque inputs of 0.35 N·m rated and 0.90 N·m peak. It reports 40% and 60% ceilings separately. The rotor mass is excluded from its own output-face load. The bearing tilt moment, shaft torque and wrist mounting moment are different quantities. No allowable bearing load is assumed.

## Pinch force calculation

Every assigned contact must pass its forward and reverse arrival and release evidence, including both fan modes, both timing signs and the original angular and clearance limits. The loader checks the registered angles against the active profile. It reconstructs the closest pair, signed local angles and normal in world coordinates. A stale or incomplete record is rejected. A verified pose still has a small **positive unloaded gap**.

For the hypothetical load, equal and opposite unit forces lie on that normal and act at the two exact CAD witnesses. The lever arm of a revolute joint is the absolute value of its signed axis dotted with the moment of the unit force about the pivot. The paired ceiling takes the lower ceiling of the two chains. `pinch_surface` stores both sets of arms and limits. `pinch` summarizes the limiting digit from the same calculation. The legacy 17 mm sphere approximation fails its original 0.60 mm tangency tolerance on these poses. Its mismatch stays visible in `sphere_control` and supplies no force result.

Each closest thumb point lies on an edge between two CAD faces. The load direction follows the line between the two measured points. It is one possible resultant at the edge. Actual force distribution after deformation would depend on the pad material, imposed closure and friction. The [surface observations](../reach/results/support.json) retain both adjacent normals and the residual of the directional fit.

`end`, `pad` and `any` are separate nominal single-digit probes. They use a 2 mm soft-layer allowance at the measured hard tip and a nominal 8.5 mm pad offset. The 2 N sections screen uses plane cuts every 0.25 mm in the output link. It omits fillet peaks, screw contact, shear, torsion and fatigue. See [joints](results/joints.csv), [tips](results/tips.csv), [wrist](results/wrist.csv) and [sections](results/sections.csv).

## Reproduce

Run after the [reach checks](../reach/README.md) and both independent motion audits, from the HAND20 root in the same single-threaded environment. `BARE` is the neutral mechanism directory named in the reach binding.

```sh
python -m slim.loads.statics --manifest "$BARE/manifest.json" --out slim/loads/results
python -m slim.loads.sections --manifest "$BARE/manifest.json" --out slim/loads/results
python -m pytest -q slim/loads/test_loads.py
```

The default command rebuilds CAD. A diagnostic `--allow-partial-reach` run excludes every affected pinch when a route fails. It records the held IDs. It cannot authorize stale, malformed or incomplete evidence. Never use a partial or skipped-live run as a release.
