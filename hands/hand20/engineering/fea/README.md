# HAND20 static screen for the R120 L8 thumb

**Engineering hold.** This is a sizing calculation for the one-piece 17-4PH H900 CMC carrier with −120° MCP clocking, 8° lift and 0.65 mm rear setback. It grants no fabrication, load, service or powered-use approval.

The neutral solid has a volume of 1,504.487 mm³ and an estimated mass of 11.735 g. Its root land is Ø13.14 mm. The first complete thin section is 1.25 × 14 mm. The canted web joins the MCP seat close to the rear tool reliefs. The analysis uses the finished tip, the actual downstream mass distribution and the full rotated seat transform.

## What governs

At the 350 N mm shaft comparison with gravity adverse to the limiting joint, the calculated force is **3.23 N in press** (opposition limits it) and **4.46 N sideways** (CMC limits it). Gravity off gives 3.785 and 4.835 N respectively. These are one-direction, static shaft budgets. The 5, 7 and 10 N probes are imposed external loads. A 10 N straight axial push in neutral produces zero shaft moment in the ideal geometry and still loads the yoke to 58.4 MPa. A torque limit alone cannot protect the structure.

The table gives recovered elastic stresses on the finest mesh. Tip motion is the contribution of this carrier with the distal assembly rigid. The contractual finished-tip point includes the 2 mm skin allowance beyond the uncovered pad. Values assume zero prescribed bolt preload. The rear web and adjacent lip are separate, partly overlapping regions.

| Neutral case | Peak MPa | Rear web MPa | Lip MPa | Tip mm |
| --- | ---: | ---: | ---: | ---: |
| 350 N mm press, adverse gravity | 137.2 | 26.0 | 28.3 | 0.125 |
| 350 N mm side, adverse gravity | 137.9 | 109.9 | 137.9 | 0.151 |
| 5 N press, gravity off | 193.8 | 34.5 | 44.3 | 0.175 |
| 5 N side, gravity off | 148.6 | 118.5 | 148.6 | 0.165 |
| 7 N press, gravity off | 271.3 | 48.3 | 62.0 | 0.245 |
| 7 N side, gravity off | 208.1 | 165.8 | 208.1 | 0.232 |
| 5 N press and 2 N side, gravity aligned | 238.2 | 76.8 | 89.5 | 0.246 |

**The sharp cheek peak is mesh sensitive.** With any 5 N direction and gravity off, the maxima are 161.2, 168.5 and 211.9 MPa at local mesh targets of 0.54, 0.36 and 0.25 mm. The last peak occurs at the sharp transition on the back of the cheek. The 5 N worst-direction spatial RMS in a 0.45 mm band around that step is 44.6, 43.8 and 43.7 MPa. In the 0.50 mm band inside the relieved tangent it is 7.9, 8.0 and 8.0 MPa. Side loads concentrate at the adjacent seat junction. The finest nodal upper estimates for any force direction plus independent gravity are 224.7 MPa at 5 N and 309.5 MPa at 7 N. They bound directional superposition on this mesh only. The 1,103 MPa material reference has no lot certification. A yield safety factor or fatigue life cannot be inferred.

## Physical limits

* The elastic face supports carry tension. Even with a hypothetical 150 N per screw, 12.8% of the output face is in tension under the press comparison. Side loading gives 9.5% on the output and 8.3% on the ear footprint. Real separation, prying, slip, clamp force and thread capacity remain open. The sensitivity settings are calculation inputs only.
* The five output and four ear fasteners use the actual eccentric station patterns. A rigid equal-stiffness model gives worst separate opening and shear bounds at 5 N plus gravity of 28.55 and 21.03 N for an output screw and 12.70 and 9.08 N for an ear screw. Bearing capacity, thread form, preload relaxation, surface errors and heat-treatment distortion require physical evidence.
* The nominal assembly requires a plain Ø2.50 T4 shaft at the recessed output crowns. A Ø3.00 shoulder there clashes with all five recesses. The palm guard obstructs opposition ear screw 2. Fit the drives on their loose seats and complete fastener access before the guard. Keep the incoming inspection and supplier holds in `hardware/CHECKLIST.md` and `hardware/sorting/README.md`.
* The continuum omits wires, covers, housing deformation, bearing tilt, backlash, palm flex and pad compression. Rigid placement and isolated elastic deflection cannot establish loaded clearance, grasp equilibrium, impact resistance or motion qualification.

## Files and reruns

`results.json` records the input hashes, three fresh CMC solutions, two fresh opposition screens and canted cross sections. The four named thumb endpoint reductions are separate in the companion proof package. Finger-only references from the earlier archive are identified in `finger_reference` with verified digests. Finger loads in named poses use the rotating output frame. No earlier thumb solution is reused. Historical finger figures in the source tree do not describe this carrier.

The neutral geometry fingerprint excludes named joint poses. `r120.py` creates the 11-column elastic solution and checks the geometry and force balance. `r120_screen.py` recovers stress fields once and reduces new poses using the same basis. To refresh the four unloaded endpoint comparisons with an existing matching basis, run from the hand source root under the one-thread wrapper and project resource limits.

```sh
"$PY" "$CAP" -m engineering.fea.r120_screen reduce --runs "$RUNS" --h .250 --detailed \
  --poses pinch_index pinch_middle pinch_ring pinch_little
"$PY" "$CAP" -m pytest -p no:cacheprovider -q engineering/fea/test_structural.py
```

The companion proof package contains the complete regeneration steps, STEP comparison, fastener gauges, installation checks, independent numerical checks and proposed BOM notes. A changed approved profile needs a renewed binding and hash review even when the neutral rigid geometry is unchanged.
