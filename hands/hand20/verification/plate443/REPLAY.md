# Replaying the R120 L8 Plate audit

Use the approved HAND20 Python environment from a complete hand20 tree. Install the two Plate files from this package under slim/architecture together. Use the registered G1 guard, contact data, wire bank and waypoint table without edits. The 443-part native reader is slim.architecture.motion_guard. Its module docstring contains an obsolete part count. The actual export, inventory, live scene and allowlist each identify 443 parts.

The measured release used the frozen source revision 2ea33e2619b7d2ff340abb14a1233abcb64d5e72, the registered G1 guard and the approved R120 L8 table. The release verification receipt has SHA-256 e13f7d43bf224e8e04ee02d80a4548fd29f375f1c5794bf7a4aec4b08221b3a6.

The tests import the matching tools/working_program support package. Install its code in the source tree or add its hand20 directory after the active source root on PYTHONPATH. The reference inputs are targets.json, round_ok.json, reach256.targets.json, reach256.confirmed.json and reach256.profile_poses.json from the approved program proof. Those bind the poses, contact meshes, angles and skeleton. No hinge, leg, timing result or clearance from the working hand is used.

## Verify an installed copy

PLATE is the registered neutral mechanical export directory containing manifest.json, assembly.step, assembly.glb and its original STLs. EVIDENCE is this proof folder. PROGRAM is the approved program package with hand20 and proof subdirectories. Set RECEIPT to the published SHA-256 of verification.json from the release handoff. Check the package at its root with the separately supplied SHA-256 of SHA256SUMS. Use the existing one-thread job runner, a writable temporary directory and the machine's resource reservation.

~~~sh
export PYTHONPATH="$PWD:$PROGRAM/hand20" PYTHONDONTWRITEBYTECODE=1
sha256sum -c --quiet "$PROGRAM/proof/active_files.sha256"
"$PY" -B -u "$ONE" "$EVIDENCE/operators/plate_verify.py" \
  --scene "$PLATE" --proof "$PROGRAM/proof" --save "$EVIDENCE" --receipt-sha "$RECEIPT"
~~~

This checks the neutral export files, live sources, bank, profile, pose register and all 443 STL hashes. It invokes native readback, resolves both directions of every path and checks the interpolation at every listed knot. It reconciles every original native checkpoint against the published verification receipt and measures the clock offsets independently from the saved geometry. Negative fixtures use a private temporary directory. The replay reads the recorded FCL witnesses. It does not regenerate every FCL measurement.

For a normal read-only consumer in the installed tree, use the native reader directly.

~~~python
from slim.architecture import motion_guard as G
route = G.staged_move("rest", "fist")
assert route["guard"]["verdict"] == "clear"
ring = G.staged_move("contact_ring", "open", fan="personal")
assert ring["reversed"]
~~~

## Audit procedure

The native operator received the ten original hinge checkpoints matching operators/inherited.sha256. Each is verified against its full method hash before use. The original_hinges folder contains these ten files as measured. It is sufficient to seed a fresh isolated audit. The 64 entries in native443.json under checkpoint_sha256 can also be reproduced from its hinges and per-route guard objects using the native JSON encoding. The verifier checks this reconstruction.

The only cache adjustment is a shorter life for generated wire BVHs. At 40 memoized entries a new insertion discards the old dictionary entries. Current bodies retain their active meshes. The next miss rebuilds a BVH through the unchanged native wire calculation. No clearance test, input, pose, gap, pair exemption, rate bound or search depth changes. The native operator receives the same authenticated Guard instance after the parity sweep. Its constructor is restored before the first new joint. The native code owns all checkpoint writes.

A controlled repeat from the preserved ten inputs requires a separate writable source copy containing the approved inventory and no Plate allowlist. Use a new WORK directory, a new RESULTS directory and sufficient resources for a live FCL scene. Never run a repeat in the published proof or original checkpoint directory. Set MANIFEST and BANK to the independently published neutral manifest and wire bank hashes. Use one bounded foreground sequence.

~~~sh
OP="$EVIDENCE/operators"
mkdir "$WORK" "$RESULTS"
mkdir "$WORK/380b0c7f40708381"
(cd "$EVIDENCE/original_hinges" && sha256sum -c "$OP/inherited.sha256")
cp "$EVIDENCE"/original_hinges/*.json "$WORK/380b0c7f40708381/"
cp "$EVIDENCE"/preflight.json "$EVIDENCE"/pinned.json "$RESULTS/"
"$PY" -B -u "$ONE" "$OP/plate_native.py" --scene "$PLATE" \
  --proof "$PROGRAM/proof" --previous "$RESULTS" --save "$RESULTS" --work "$WORK"
"$PY" -B -u "$ONE" -m slim.architecture.motion_audit write "$PLATE" --work "$WORK"
"$PY" -B -u "$ONE" -m tools.working_program.export_check readback mechanical "$PLATE" \
  --proof "$PROGRAM/proof" --manifest-sha256 "$MANIFEST" --bank-sha256 "$BANK" \
  --out "$RESULTS/readback.json"
"$PY" -B -u "$ONE" "$OP/plate_timing.py" --scene "$PLATE" \
  --proof "$PROGRAM/proof" --previous "$RESULTS" --save "$RESULTS" --work "$WORK"
~~~

Elapsed time and peak memory are properties of a particular execution. Compare native geometry witnesses and method digests independently from execution statistics. The extra signed timing evidence is scoped to these exact waypoints, holds and pad permissions. It grants no arbitrary retiming or powered use.
