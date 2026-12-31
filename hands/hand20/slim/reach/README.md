# R120 L8 fingertip reach

Read [the measured results](RESULTS.md) before using the [program table](results/waypoints.json). The table describes piecewise-linear joint positions. It contains no time law. A path lookup alone gives no clearance or motor permission.

The program starts and ends on fixed 20-axis poses. Every arrival at a pinch goes through a pregrasp and a near pose. The last short stroke holds the thumb and all idle fingers still. A departure follows that same stroke in reverse. Both fan variants share the exact same active finger and thumb angles. Only idle finger spread can differ at a pinch.

## Evidence and limits

- [The contact register](results/contacts.json) records the four full-precision targets and two approach stages per finger. [The working-hand measurement](results/landing.json) uses the actual cast cup and thumb pad triangles from the neutral 416-part export. It checks that the separation falls at 41 samples per approach segment. The projection measures surface proximity at two grid spacings. It does not predict loaded area or pressure.
- [The native verifier](results/verify.json) checks all 44 paths against the full Plate model, forward and in reverse. The mesh bound includes the sampled chord allowance on each part. The running bound must reach 0.40 mm and the active distal hard pairs must reach 0.50 mm. The assigned soft pair must remain separated. The verifier compares the tightest sampled mesh pairs with exact solid distances and rejects a discrepancy above 0.05 mm or forward/reverse shift above 0.041 mm.
- Each straight leg also runs with the thumb 10% early and 10% late relative to the fingers. The verifier splits at both timing breakpoints and checks strictly positive bounds on the affected pair groups, including the assigned pads. Reversing time exchanges the two signs. The finger-only motion traces the same configurations at either timing. The broad bare and covered pose screens are sampled at a spacing of at most 1° of joint travel, also at the opposition crossings.
- Each touchdown uses the unrounded exact CAD closest points. The normal is oriented from finger to thumb. Lateral angle must be within ±45° and pitch from −30° through 80° on **both** digits, including little. The approach must be within 45° of that normal. Both mesh and CAD must show a positive gap no larger than 0.25 mm. The finger point must sit at least 1.5 mm inside the cup and at least 10.5 mm along the link. Its local Z must be negative, the thumb point must have Z below 1.5 mm and the little finger must additionally have X below −5 mm. The nail, shell and hard-core gaps must reach 0.50 mm.
- The independent [hinge check](results/hinges.json) samples the full range of each joint, including stops, at steps no larger than 1°. It checks the closest motor and parent pairs on exact CAD. [Straight screens](results/direct.json) and [controls](results/controls.json) remain separate from the staged decisions.
- [Geometry and method records](results/geometry.json) identify the 412-part bare, 443-part Plate and 416-part working exports and separate motion inventories. The native model includes 398 Plate parts and 20 motor tail keepouts. Its original builder excludes 25 deforming bundles and 20 rear taps. Binding checks all 45 by mesh hash and manifest across the three exports. The two full motion guards check their own synchronized programs with the moving wires. Their wire rate estimate uses samples. The native offset checks alone give no wire assurance.

For a synchronized route use the guard for the chosen hand, such as `tools.working_hand.motion.staged_move('rest', 'pinch_ring')`. Check the corresponding native verdict and the complete physical program evidence too. An unresolved or refused verdict stays held. Never interpolate directly between distant endpoints or substitute a new curve.

## Reproduce from the HAND20 root

Use a single-threaded HAND20 Python environment with CadQuery, Open CASCADE, python-fcl, NumPy and SciPy. Set `WORK` to a new scratch directory. Set `BARE`, `PLATE` and `WORKING` to the three **neutral** export directories and supply their independently verified manifest digests as `BARE_SHA`, `PLATE_SHA` and `WORKING_SHA`. Both motion inventories and their allowlists must be current for binding. Keep the registered table read-only.

```sh
export PYTHONPATH="$PWD"
export OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 OMP_NUM_THREADS=1
export NUMEXPR_NUM_THREADS=1 TBB_NUM_THREADS=1 VTK_SMP_MAX_THREADS=1
T=slim/reach/results/waypoints.json
python slim/reach/reach_cache.py --work "$WORK"
python slim/reach/audit.py --work "$WORK" --table "$T"
python slim/reach/report.py --work "$WORK" --table "$T" --verify-only --out "$WORK/native"
python slim/reach/support.py --work "$WORK" --verify "$WORK/native/results/verify.json" \
  --plate "$PLATE" --plate-sha256 "$PLATE_SHA" --out "$WORK/support.json"
python -m slim.reach.landing --table "$T" --verify "$WORK/native/results/verify.json" \
  --bare "$BARE" --bare-sha256 "$BARE_SHA" --plate "$PLATE" --plate-sha256 "$PLATE_SHA" \
  --working "$WORKING" --working-sha256 "$WORKING_SHA" --out "$WORK/landing.json"
python slim/reach/reach.py bind --revision full_plate --work "$WORK" --table "$T" \
  --bare "$BARE" --plate "$PLATE" --working "$WORKING"
python slim/reach/draw.py --revision full_plate --work "$WORK" --table "$T" --out "$WORK/strip.png"
python slim/reach/report.py --work "$WORK" --table "$T" --out slim/reach
HAND20_ROOT="$PWD" REACH_WORK="$WORK" REACH_TABLE="$T" REACH_REVISION=full_plate \
  python -m pytest -q slim/reach/test_reach.py
```

The cache helper invokes the same native solid constructors and tessellator, restricting electronics construction to the 12 retained rigid parts. It checks the exact builder hashes and inventory and restores the original constructor after the call. The support check re-exports those exact 12 cached solids through the native STL writer and compares each byte digest with the Plate manifest and file. The ordinary `python slim/reach/reach_bodies.py --root . --revision full_plate --cache "$WORK/cache"` command can also build a fresh cache. Do not combine caches. A second pass through the audits is unnecessary when only the report changes.

The audit exits nonzero on any native hold. The saved rows still describe the failure. A local interrupted pass may resume with `--steps verify --resume` only on a trusted scratch checkpoint. Every reused row must match the complete path, source method and model. The report checks those same row identifiers. `--verify-only` emits native rows only. It cannot publish a binding.

To supply the viewer with straight-path counts before the full motion audits finish, run `python slim/reach/report.py --work "$WORK" --table "$T" --direct-only --out "$WORK/screens"` after the direct, hinge and control runs. This verifies the source, geometry, route order, contact register and screen inputs. The preliminary geometry is marked `direct_only` and lacks the required motion and load bindings. Keep it separate from a completed report.

### Continuing an interrupted sweep

Once the first verifier has exited, [shards.py](shards.py) can split the remaining rows. It does not start any workers itself. Run `python slim/reach/shards.py prepare --work "$WORK" --table "$T" --parts 4` once. Run `python slim/reach/shards.py run --work "$WORK" --table "$T" --parts 4 --part "$i"` once for each worker number 1 through 4, and join them before running `python slim/reach/shards.py collect --work "$WORK" --table "$T" --parts 4`. Each worker reads the same CAD cache and writes to its own directory. Collection requires complete disjoint rows, unchanged inputs and exactly the original verdicts for prior rows. A hold remains a hold. Run the other steps only once with `--steps direct hinges controls`.

The local fit in [refit.py](refit.py) uses material-point velocity at the closest witnesses to project an eight-axis seed to a specified small positive gap. A bounded least-squares step followed by a scalar mesh-distance solve opens the pads by 8 mm. The near pose opens the active finger along the measured normal with the thumb fixed. The replay evaluates the solver independently of the frozen angles and leaves all poses, labels and geometry unchanged.
