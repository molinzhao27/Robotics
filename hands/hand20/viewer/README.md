# HAND20 viewer

One HTML file with the three covers and the bare mechanism. It opens from disk and loads nothing from the network.

From `hands/hand20`, install the viewer dependencies with Python 3.12.

```sh
python -m pip install -r viewer/requirements.txt
```

## Build the Slim viewer

Use the [CAD export environment](../docs/build.md) for the first two commands. If you already have revision 1 exports, start with `python viewer/build.py`.

```sh
python -m slim.build --variant all --pose neutral --final --out dist/slim
python -m slim.build --variant balanced --pose open --final --out dist/slim/balanced_open   # optional, one per pose a cover supports
python viewer/build.py dist/slim dist/viewer/hand20.html
node viewer/smoke.mjs dist/viewer/hand20.html output/viewer-shots    # needs Chrome and Node 22 or later
node viewer/smoke_motion.mjs dist/viewer/hand20.html                  # only audited moves play. Add --release for a release page
python -m pytest viewer -q
```

`dist/slim` holds `mechanism`, `balanced`, `organic` and `mechanical`, each with a `manifest.json`. Folder names do not matter, the manifest says what each one is. Run `delivery/build.py` after this.

The earlier, wider hand works the same way from `python build.py --variant all --out output`. Its exports carry no `profile`. Mixing the two hands stops the build.

The release build stops on a missing variant, a diagnostic export, a changed STL, a part away from its manifest bounds, a missing part group, or a drive count other than 20. `--draft` accepts missing and diagnostic exports, also one module per folder, and says so on the page. Never publish a draft.

## Build the working-hand page

This target opens as one offline HTML file. It shows the 416-part HAND20 with the thumb rolled −120° and lifted 8°. The 40 structural pieces and five soft tips start in warm white. The 20 actuators, fasteners, circuit boards and dark wire bundles retain separate finishes.

Run from the integrated hand20 directory using the viewer Python environment, Node 22 or newer and a local Chrome executable. The build reads the neutral manifest, parent receipt and 416 STL files. The independent geometry check also reads the STEP and GLB assemblies. The transform check uses the matching working program reader.

The integrated Seam source has changed since the verified motion program was produced. Prepare a fresh directory outside the source tree before using the working viewer commands. The optional first command checks the sealed program and overlay independently. The second calls the same `tools/replay_motion/rebuild.py` preparer, verifies the entire source set, and adds only the viewer to the private copy. If verification fails, stop and review the changed sources. Keep the original reader and receipts intact.

```sh
python -B tools/replay_motion/rebuild.py
STAGE=$(mktemp -d)
HAND=$(realpath dist/slim/working)
python -B viewer/prepare_working.py "$STAGE/hand20"
cd "$STAGE/hand20"
```

Use an absolute path for `HAND` if the exact neutral export is stored elsewhere. Run the remaining working-hand commands in that private copy.

```sh
python -B viewer/verify_geometry.py "$HAND"
python -B viewer/verify_wires.py
python -B viewer/verify_transforms.py
python -B viewer/working.py "$HAND" working-hand.html
python -B viewer/verify_paths.py working-hand.html
HAND20_WORKING_EXPORT="$HAND" python -B -m pytest -q viewer/test_working.py viewer/test_rules_parity.py
CHROME=chrome node viewer/smoke_working.mjs working-hand.html output/working-shots
```

The browser check loads the local file offline and uses WebGL 2. Add `quick` for a shorter check, `plain` to exercise the simplified drawing or `reject` to confirm that a deliberately changed payload is refused. The latter needs a separate damaged copy of the file. For example, add a space inside the cable notice in the embedded JSON while keeping the original payload hashes.

For a software renderer, run the desktop and phone passes separately in Chrome Headless Shell. Its frame control lets the browser render a real WebGL frame at each test step. Both passes check the same page and preserve the default CAD materials and lights. The phone checks use touch emulation at 390 × 844, 320 × 568 and 844 × 390.

```sh
CHROME=chrome-headless-shell node viewer/smoke_working.mjs working-hand.html output/wide frames-wide
CHROME=chrome-headless-shell node viewer/smoke_working.mjs working-hand.html output/small frames-small
python -B viewer/verify_browser.py working-hand.html output/checked output/wide output/small
```

### Inspect a custom thumb pose

In **Pose**, select **Neutral**, scroll to **Twenty joints, one at a time**, and choose **Thumb**. **Base** controls CMC and **Middle joint** controls MCP. At −11° / 0° the broad screen is silent. The amber notice warns about the yoke. Try −15° / 0° for screw 3 or +1° / 75° for a yoke warning alongside a separate drive warning. Editing stays available. Choosing a preset or starting a registered staged move clears the custom notice.

The lookup covers only cable B1-S3 (`loom_thumb_mcp`) against the local MCP parts of the 416 hand. It uses a nominal jacket radius of 0.315 mm. It names the limiting part at sampled jacket contact. The proximity band adds 0.10 mm required separation, 0.015 mm cable allowance, 0.025 mm body allowance and 0.00015 mm curve tolerance. Other contacts can coexist. A quiet result gives no assurance of clearance. Cable fit remains under review. Custom poses have no path or powered-use approval.

The four lanes move in the Base drive frame. The rigid target moves in the MCP link frame. Opposition carries both frames together and the end joint acts downstream. Only Base and Middle joint change this pair’s relative position. The table checks all 24,311 pairs on a 0.5° grid, including every integer slider pair, plus the measured contact side of each of 151 fine brackets. It uses only the 416 evidence. Other fractional combinations get a general caution. There is no rounding or interpolation. Lookup is constant time and the message changes only when its category changes. Neither posing nor the staged program gains any new permissions.

To verify the diagnostic, set `PROOF` to the archived pair study folder containing `samples.csv.gz`, `brackets.csv`, `geometry.json`, `report.json`, `witnesses.json` and `positive.json`. The offline player needs none of these files. The additional browser passes use desktop keys and emulated phone touches on the actual sliders. They capture all 46 stations per lane and both joint frames for five witness poses. The checker compares the coordinates in CAD millimetres with the frozen profile and tests the actual page lookup against the entire grid.

```sh
CHROME=chrome-headless-shell node viewer/smoke_working.mjs working-hand.html output/manual frames-warn
CHROME=chrome-headless-shell node viewer/smoke_working.mjs working-hand.html output/touch frames-warnphone
python -B viewer/verify_thumb_wire.py "$PROOF" working-hand.html output/manual/browser.json output/touch/browser.json
python -B viewer/verify_browser.py working-hand.html output/checked output/wide output/small output/manual output/touch
```

A matching delivery reader must require `hand20.working_viewer.r120l8.v1`, mount `HAND20_R120_L8`, the exact registered source and the 13 ordered pose rows. The `pinch` alias duplicates `pinch_index`. Round OK remains a separate visual preset. The 56 ordered routes comprise 44 native paths and 12 additional display paths. Check the part count and hashes, both sets of route proofs and all 922 program samples before relying on that data.

- `r120l8.py` verifies the selected profile, the active wire solution, neutral part identities, working-hand inventory and collision method. The measured allowances for seven specific meshes remain in effect. The 20 hinge results, route hashes, permitted pad pairs and independent viewer checks must match. Missing or changed receipts stop the build.
- The input tree must include the registered wire files, guard, measured inventory, native allowlist, contacts, waypoints and direct results. Use the matching production geometry key. The display checks under `viewer/checks` travel with the overlay. The standalone HTML needs no adjacent files.
- The optional `verify_paths.py` and `verify_transforms.py` checks use the matching `tools/working_program` reader. The first compares both directions of all 56 paths in the finished HTML with the released program. The second compares rigid link frames and conductor positions, including both folds and the new Round OK approach.
- The reader checks the native table of 44 staged routes and exposes only those marked clear for this hand. The twelve display paths include four approaches to Round OK from Neutral, Open, Personal or Rest. The other eight are registered in the same signed program. Every fist route passes through the intermediate fold. The seven direct fist controls cause contact at 75 percent. The final leg holds the thumb at its endpoint while the fingers finish closing. The earlier approach caused pad contact in the timing check and stays excluded. Only the final leg has the index-pad permission. The record without that permission must remain blocked.
- Presets select exact stored angles immediately. Play and the scrub control follow only the verified waypoints, forward or in reverse. Individual slider edits have a broad geometry screen, including the 2.2 mm cup curl rule. They can still collide.
- `working_geometry.py` preserves the Float32 triangle corners, order and body placement of all 391 rigid meshes. The 25 wire bundles use nominal swept surfaces. The 15 moving bundles keep the solved stations, straight tails and tangent midpoint arcs. The ten fixed feeds follow their CAD biarcs. `verify_transforms.py` compares the displayed curves and link transforms with the working program.
- Round OK is a visual pose with a separate index pinch. Its thumb exceeds the strict pad pitch limit. Cable fit remains under review. Clearance records cover nominal CAD geometry with prescribed timing. They establish no force, physical fit, load rating or powered certification. Do not use the displayed angles as motor commands.

## Poses

- Forward kinematics, the 11 named poses and the coupled limits come from the profile at build time. Python answers travel in the page, and `smoke.mjs` compares the browser with them.
- `src/rules.js` repeats `motion_warnings()` and `feasible_pose()` from `slim/profile.py`. All sliders keep their full range. A combination that fails is marked, with a button to a nearby pose without warnings. No warning is not clearance, so the page then says "Broad screen only, collisions possible". If those Python functions change their method, `smoke.mjs` fails until `rules.js` follows.
- With Plate on, a finger must stay further from its own base than the bare hand (`PLATE_CURL_GAP` in `slim/architecture/motion_guard.py`), because the soft fingertip covers reach further. The bare look keeps the rule of the profile.
- The screen is cautious. It can mark a pose whose real parts would clear, and it does not cover the palm, wires or covers.
- One pose fades into the next. The page never draws the angles in between, because a direct move can collide.
- Wires are drawn only where every joint they cross is at the angle they were modelled in. Tag them `meta={"deformable": True, "source": joint, "destination": joint}`. An untagged part named loom, wire, lead, loop, flex or ribbon is treated as moving with every joint beside it. A `mechanism` export at another pose keeps only genuinely bending wires that are not already driven by the live `wireRig` LUT; rigid electronics, static palm looms, and live-rigged crossing looms stay unique in `mechanism` so no duplicate or leaked electronics appear.

## What is real and what is display only

- Geometry comes from the exported STL files. Identical parts share one mesh. Large meshes are thinned, and the build prints which ones. Do not measure or manufacture from the page.
- Rigid parts follow all 20 joints. A cover exported as `posed_world`, or one spanning several bones, appears only in the poses it was exported for.
- Drawn yarn and drawn grip dots are shading. They change no outline and are not in the CAD. `meta["render"]` decides if it names a finish. Otherwise a Slim cover is judged by its outer material only, so its notes, and a knit liner under silicone, never draw dots or yarn. Pearl is plain silicone, and the dots on Seam are modelled parts. The earlier hand still gets the dot zones its notes name.
- The page makes its own normals from the STL files, so it does not matter whether a GLB carries any. Parts are separate meshes and never share shading. Skins are smoothed up to 65 degrees. Nails split at 28, because their faces bend less than 25 and their rims start at 35. Modelled grip dots get 160 triangles each, not a budget for the set.
- **Nails** aims at the nail meshes, whose place and direction are measured at build time (`nail_frames()`), so it follows any pose. **All** frames the four fingers, and the thumb too when Slim lies in Flat, where one view holds all five. For Seam and Pearl that view turns part way to the thumb's nail and looks from 10 degrees higher, because the thumb faces about 47 degrees away from the fingers. The finger nails look a little smaller for it.
- The nails of Seam and Pearl on Slim are drawn in a satin near-white (`#FEFEFD`, `FINISHES.satin`), whiter than the exported colour, so their edges read against the near-white skin. It is shading only. Nothing is outlined, and Plate, the earlier hand and Contour keep their nails.
- Seam and Pearl on Slim have their main light nearer the front and weaker (`KEY_LIGHTS.front`), because the side light burns out white nail edges and shades the curled fingertips. Plate, the bare hand, the earlier hand and Contour keep the side light.
- **Nail profile** shows one fingertip alone, square from the side, in its own bone frame: +Y right, +Z up, one scale for every finger, with a 10 mm bar. A one-piece skin is cut at its last joint by a box that holds no other finger (`tip_box()`; an inside face counts as the same finger only if it lies within the outside), and is never reshaped. The drawn yarn and dots are switched off there; modelled dots stay. The dashed line is the frozen outer section in `verification/fingertips/data/middle.csv`, which exists for the middle finger only. The lens is long enough that nearness changes size by under half a percent. `#view=profile&nail=index` opens one directly.
- A fitted skin (Seam, Pearl) is drawn only while every joint is at the exact angle it was shaped for. Poses without a shape are grey. Coming from such a pose, the page shows the nearest shape, with Rest winning a near tie, names both poses, and offers the asked pose on Plate.
- Without a cover there are no nails, and **Nails** shows the bare fingertips.
- While the view rests, `stage.js` averages up to 72 samples. A sample that is not a finite number is left out of its pixel (`JOIN`), because it would otherwise stay as a black dot until the page is resized. Finite samples blend exactly as before.
- Graphite parts are lit brighter than their colour so they stay visible on the dark ground.
- A staged move reads "Checked path, nominal geometry" only if `slim/architecture/motion_guard.py` lists it as clear for these exact waypoints, this skeleton, every packed part and the wire shapes on screen. If the guard or its list is missing or anything differs, it reads "Not checked" and does not play. There is no straight-line fallback. A clear result without its samples or its wire and rigid gaps counts as missing. A release build stops unless every packed move has a current result, clear or refused. A draft is labelled as a draft, lists the reason under its gaps, and keeps the unchecked moves still. A checked move also says that Plate was fitted, that wire gaps are sampled, and how near the soft pads come. It never claims touch or grip.
- A move the guard refused does not play, in either direction. The page gives the cause: "Below clearance target", "Parts touch in the model", "One part sits inside another in the model" or "Stopped by the broad screen". A refusal stays when parts have changed since the audit, because only a new audit can lift it. A route solved again since the audit has no result: it reads "Not checked" and is listed in `rerouted_paths`, and the other routes keep theirs. `build.py` also prints `checked_paths`, `refused_paths` and `unchecked_reason`.
- Plate replaces the four bare M2x6 guard screws with M2x8. The build accepts that one swap, all four together with `plate_shield`, and rejects any other difference between a cover export and the bare hand. The page then shows and counts only the screws of the current look.
- The closest-drive readout covers drives on different digits: boxes on Slim, cylinders on the earlier hand. It is not a collision check. The page exports no commands.

## Files

`build.py` checks and packs, `working.py` does so for the working hand, `mesh.py` handles geometry, `src/` is the page. `vendor/three.min.js` is three.js r187 with OrbitControls (MIT), and the typeface is Instrument Sans (SIL OFL 1.1). Both licences are embedded in the page. To rebuild the bundle, with `three@0.187` and `esbuild` installed:

```sh
npx esbuild vendor/entry.js --bundle --minify --format=iife --global-name=THREE --target=es2022 --legal-comments=inline --outfile=vendor/three.min.js
```

The ghosted view shares private `BatchedMesh` fields in `src/hand.js`. Recheck it when upgrading three.js.
