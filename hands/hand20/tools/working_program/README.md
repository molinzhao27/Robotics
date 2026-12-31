# R120 L8 movement program

Use this module from an installed HAND20 source tree with the frozen R120 L8 pose register, matching production wires, G1 motion guard, contact table and waypoint table. The supplied code overlays the same relative paths. Keep the proof directory beside hand20 or supply its path with each command. All examples run at the hand20 root. Use the existing one-thread HAND20 environment.

## Reading the results

The preflight command checks the source, approved study inputs, nominal positions, solved wires and viewer interpolation records without requiring a native inventory. It confers no motion approval. STUDY is the selected R120 L8 study root containing geometry and proof.

~~~sh
python -m tools.working_program preflight --study "$STUDY" --proof "$PROOF"
~~~

Playback requires the finished native inventory and allowlist, signed timing evidence and generated release pins. HAND is the matched working neutral export. Validate it directly to rehash all 416 meshes, the neutral STEP and GLB, the manifest and the parent receipt. The shorter validation reads the installed sources, native inventory and complete signed motion records without the export.

~~~sh
python -m tools.working_program validate --proof "$PROOF" --study "$STUDY" --scene "$HAND"
python -m tools.working_program list --proof "$PROOF"
python -m tools.working_program pose flat --proof "$PROOF"
python -m tools.working_program path 'open>fist' --proof "$PROOF" --stress -10 --s .4 --transforms
python -m tools.working_program path 'pinch_ring>rest' --fan personal --proof "$PROOF" --stress 10
python -m tools.working_program path 'open>round_ok' --proof "$PROOF"
~~~

Names flat and splay mean neutral and spread. Pinch, pinch_index and contact_index refer to the strict index target. The exact approved Round OK endpoint remains an independent display pose. Its measured thumb pitch of 81.31 degrees exceeds the 80 degree contact limit.

For Round OK, use neutral, open, personal or rest as the starting pose. Each reaches the exact display pose through ready_ok. This intermediate brings the thumb to its final angles while the fingers are at 90 percent of their destination. Under a ten percent thumb delay, the original near_ok approach lets the index cup hit the thumb pad. It remains in the failure evidence and is excluded from playback.

Read every knot in order. A route includes the pose at each knot and the allowed pad pair on each intervening segment. A null entry grants no pad exception. A named entry covers only the thumb pad and that finger cup. The measured positive pre-contact gap and the mesh allowances still apply. The approach knot pregrasp_DIGIT_near keeps the final thumb angles, so only the finger moves on the last segment. On departures that is the first segment. Open, personal and rest enter a fist through a fold position with the thumb out of the way. Fan variants preserve the active contact pose and adjust idle fingers. The middle contact uses 35 percent of the idle spread.

Progress lies in [0,1] along the listed piecewise straight joint path. No seconds or motor speeds are implied. On each original leg, positive stress delays all finger axes and negative stress delays all thumb axes. Each group travels for 10/11 of the leg. The delayed group starts at 1/11, yielding a 10 percent relative offset. Reverse the sign for the exact time-reversed geometry. Only the three specified timings are registered. A general tracking error envelope has not been established.

The glTF transform option takes a position selected with --s. Apply a link’s rigid_delta_gltf matrix to its vertices in neutral world metres. Replace each wire mesh using its four wire_centerlines_gltf polylines, already in posed world metres. Each moving crossing uses tangent midpoint arcs and straight clamp tails, sampled to a 0.002 mm chord-sag limit. Static feeds use the guard’s chord-length spline. The solved_loom_nodes_gltf values preserve station data for inspection. The wire diameter is 0.00063 m. Keep strand order. Drawing an additional spline through a moving crossing changes its shape.

## Scope of evidence

Seven direct straight-line fist controls hit the thumb at three quarters of the movement. Use the supplied fold waypoint for each registered fist movement. An open or rest start with fan uses fold+fan. The personal start uses the fan setting of its destination.

The native working hand has 412 mechanism parts plus four fingertip cups. The Plate hand has its own inventory, guard screws and native audit. Every registered leg is checked with the working-hand guard. Pairs driven by both finger and thumb clocks are swept again for each sign. Pairs driven by only one clock cover the same closed set of configurations at a different speed. A whole stationary group can introduce a dwell. Full-range single-joint sweeps cover the corresponding pairs separately. Sample times and contact permissions stay on their original parent leg.

Checks use 0.40 mm running clearance, 0.20 mm for neighbors on one hinge, 0.10 mm for moving wire pairs and 0.02 mm across the wire’s own joint. These are after both mesh allowances. A named pad pair must retain positive separation with allowance. The rigid target pair is checked at 0.50 mm. The Plate curl screen is 2.2 mm. The positional screen is sampled at most one degree apart. Wire rates come from a half-degree grid with a 1.25 multiplier, so wire clearance between samples is estimated. Mesh allowances are sampled against the CAD surfaces. No production tolerances, dynamic cable effects, deformation, grip force, glove interference, load, control or physical qualification are included.

The transfer_11 hand positions are checked separately for self-clearance only. They do not imply permission for an object transfer or a claim about an object’s motion. Use the separate reach verification for touchdown and the independent mechanical audit for the Plate variant.
