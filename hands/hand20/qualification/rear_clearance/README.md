# Reproducing the five-span rear study

This directory contains stand-alone diagnostics. It has no import path from the hand, wire solver, export pipeline or guard. Put this directory under `qualification` in a disposable copy of HAND20 at `28941f2793f5139854eb58363a503e427e673bed` with the R120 L8 working inventory. Use the project's Python environment with NumPy, SciPy, python-fcl, CadQuery and OpenCascade. Set `PYTHONPATH` to include the hand root and this directory. Run each command as a separate bounded single-CPU job with one BLAS and OCC thread, in the order below. Use the site's resource and locking wrapper where applicable. Each invocation is independent once its input JSON exists.

Set `HAND` to the source root, `WORKING` to the neutral 416 production folder containing the exact manifest and its referenced files, and `PROOF` to a new empty scratch folder. No worker may write to the input tree. Use a private temporary location, disable bytecode writes, and leave the committed wire bank in place.

```sh
set -eu
S="$HAND/qualification/rear_clearance"
export PYTHONPATH="$HAND:$S" PYTHONDONTWRITEBYTECODE=1
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 NUMEXPR_NUM_THREADS=1
python "$S/nominal.py" "$WORKING" "$PROOF/nominal.json"
python "$S/exterior.py" "$WORKING" "$PROOF/exterior.json"
python "$S/bounds.py" "$PROOF"
for n in index_spread middle_spread ring_spread little_spread thumb_opposition
do
    python "$S/trial.py" "$WORKING" "$n" "$PROOF/trial-$n.json"
    python "$S/shoe.py" "$WORKING" "$n" "$PROOF/shoe-$n.json"
    python "$S/cad.py" "$WORKING" "$n" "$PROOF"
    python "$S/near.py" "$WORKING" "$n" "$PROOF"
done
for n in middle_spread thumb_opposition
do
    python "$S/contact.py" "$WORKING" "$n" "$PROOF/contact-$n.json"
done
for n in little_spread thumb_opposition
do
    python "$S/recheck.py" "$WORKING" "$n" "$PROOF"
done
python "$S/refine.py" "$WORKING" ring_spread 8 "$PROOF/refine-ring_spread-8.json"
for q in 65 85
do
    python "$S/refine.py" "$WORKING" thumb_opposition "$q" "$PROOF/refine-thumb_opposition-$q.json"
done
python "$S/pressure.py" "$WORKING" "$PROOF/pressure.json"
python "$S/verify.py" "$WORKING" "$PROOF"
```

### Reading the evidence

All distances are in mm, volumes in mm³ and angles in degrees. Positive signed distance indicates remaining clearance. A centerline distance less the jacket radius is a separation test. When a centerline itself intersects a body the resulting negative value does not measure depth. The boolean common volume is a separate witness. The fine G1 chord tolerance is 0.000025 per axis path, or 0.000002 where flagged. A vertex-only foil minimum can miss the exact rim minimum. Use the mesh and OCCT entries for contact classification. The nominal arm sample counts include both limits, every bank knot, half-degree stations, the unique joint values of named and staged targets and all path vertices. Only the five requested crossing angles vary independently. Isolated configurations include uncommandable combinations.

The trial screens solve all four labeled conductors together, warm-started from the current bank at each station. The prescribed lengths stay attached to their original lanes. A yaw is a parallel row turned about the bar center, projected back onto the original release plane. A side shift translates the complete row. Lift consumes the clearance over that row. The smaller 0.60 jacket is solely a sensitivity to incoming diameter and is seated on the same foil. No beneficial result for that size substitutes for 0.63. All length perturbations are modeling inputs.

The fixed-slot ranking uses the worst signed distance across both planes, taps, foil and adjacent conductors and excludes rows exceeding the residual threshold or below the radius floor. The finite sheet is independent of that ranking. Its frictionless bearing surface is the rounded 0.025 offset of a bounded cylindrical patch. A temporary pressing surface seats the bundle, then the solver removes that backing and uses the finite sheet alone. The same tests are repeated after release. Negative gaps through the ideal sheet are recorded as failures of the penalty model. No attachment or guide is present in the production scene.

For a quick integrity check from the sealed delivery folder use `sha256sum -c SHA256SUMS`. For a numerical repeat use a separate output directory. Solver and OCCT versions can shift the last digits. The checks reject a source mismatch and verify geometric counterexamples. They do not authorize motion.

