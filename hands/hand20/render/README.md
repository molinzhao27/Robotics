# HAND20 studio

Cycles product photography from released CAD. It reads an export's `manifest.json` and `assembly.glb`, checks every part against the manifest, and never scales, moves or models hand geometry. Blender 5.2.2 (macOS) and 5.3.1 (Linux), no add-ons, no texture files.

```sh
# From hands/hand20, export then shoot everything
python build.py --variant all --pose neutral --out output/neutral        # baseline
python -m slim.build --variant all --pose neutral --out output/slim      # Slim
sh render/shoot.sh output/slim output/photos --device optix

# One view
blender -b --factory-startup --python-exit-code 1 -P render/studio.py -- \
    --export output/slim/balanced --out output/photos --views palm --device cpu --threads 3

# A cover built alone (--module balanced), worn on the hardware of the same pose
... --export output/seam --hardware output/slim/mechanism --out output/photos --views portrait tip

# A cover beside its hardware, or several covers
... --export output/seam output/slim/mechanism --hardware output/slim/mechanism --out output/photos --views lineup

# Contour: the assembled GLB, the pose it was assembled in and its parts list
... --contour contour_fork_revision_graceful.glb --pose graceful --bom bom_fork_revision_399.json --out output/photos

# Two hands at one scale: a cover and its bare mechanism, or Slim and Contour
... --export output/slim/balanced output/slim/mechanism --hardware output/slim/mechanism --out output/photos --views pair
... --export output/slim/mechanism --contour contour_fork_revision_neutral.glb --bom bom_fork_revision_399.json --out output/photos --views pair
```

`--hardware` refuses a different skeleton or joint angles, and an incomplete export. Contour has no manifest, so the pose is checked against the fingertips in the file, and finishes go by part name (`finishes.CONTOUR`). `--bom` (schema v2) stops the run when the parts differ or a finish contradicts the material listed. The same check runs on every Slim manifest. The BOM hash and status go into the JSON, with the parts that only reserve space (`reference_envelopes`: board, plugs, wrist looms). Those are not real components. The fork revision is recognised by where its tips, metal forks and tip screws sit, and named `contour_fork`. `--glove GLB` is refused on any other Contour hand. `--camera AZ EL ROLL` tries another angle and writes it into the file name.

Release: render from the shipped exports, `sh render/shoot.sh dist/slim dist/renders --device optix --native dist/native`. Names are `slim_VARIANT_POSE_VIEW`, so `slim_balanced_neutral_portrait` is a headline shot and `slim_lineup_neutral` shows all three covers.

`--native` keeps `portrait`, `poise`, `tip`, `nails`, `fan`, `macro`, `module` and `lineup` as self-contained `.blend` scenes. They open with your own window layout, in the Blender version that saved them or a newer one. To render one on a GPU, pick the device in Preferences first. A cover scene is up to 240 MB.

| View | Shows | Variants |
|---|---|---|
| `portrait` | Back, three-quarter. One camera for all three covers. The bare mechanism is shot from the output side, where the arms visibly carry each joint | all |
| `palm` | Palm three-quarter portrait with a slight lean, no clipping | all |
| `whole`, `whole_palm` | The complete design, wrist included, back and palm. Fitted to the parts themselves with 7.5 % clear on the tighter axis. A posed bare hand uses its `poise` angle. A posed cover shows its nails in `whole` and takes the `poise` angle in `whole_palm` | all |
| `pair` | Two hands, one scale, angle and light: a cover beside its mechanism, Slim beside Contour, or `--contour` with `--glove` for the gloved Contour beside the same hand bare | two hands |
| `side`, `profile`, `thumb`, `back` | True 135 mm side silhouette (`az=90, el=0`), isolated extended-index side profile (`profile`), thumb profile, straight back | all |
| `nails` | Pin-sharp dorsal-oblique five-nail proof across thumb and four fingers (135 mm, f/45) | all |
| `route` | Close-up on one digit's MCP/PIP/tip wiring route, brushed metal and resin (`--digit`, default `index`) | all |
| `poise` | Signature pose, from the side where the fingertips stand clear of each other | all |
| `tip` | One fingertip: nail arch, lip and pad line. Index unless `--digit` | covers |
| `nail` | One nail upright, square to the fingertip bone, `--digit` thumb to little. The plate itself leans 13 to 22° toward the tip, so 93 to 97 % of its length shows | covers, Contour glove |
| `closeup` | The index fingertip of a posed hand, large, the other digits falling away behind it. On slate | covers, Contour glove |
| `sweep` | The fingertip laid over, seen from a little under the side: nail line above, long pad below | covers, Contour glove |
| `silhouette`, `arc` | The outline and one fingertip, square from the thumb side: knuckle, nail arch, pad. `--camera -50 6 0` gives the outline at three-quarter | covers, Contour glove |
| `pads`, `fingers` | Fabric and fingertip close-ups (135 mm) | all |
| `pivots`, `flex` | Output faces, wiring side. On a bare hand these and `route` leave the thumb out, as the report says | all |
| `cutaway` | Cover sectioned between middle and ring, mechanism whole | covers |
| `service` | Lid, board and hard shells lifted off on calm dark graphite | mechanism, mechanical |
| `module` | One finger apart along its real drive axes on calm dark graphite, `--digit` | mechanism |
| `fan` | Four fingers from the output side on charcoal, thumb left out. Best with a curled fan pose, also works with `open` | mechanism |
| `macro` | One joint and its screws, other digits left out. Middle finger unless `--digit` says otherwise | mechanism |
| `lineup` | Two or more hands in one pose, same angle and light | `--export` in display order |

`--set auto` uses **night** (one raking key from the thumb side, a quiet fill and a pool of light on dark neutral paper, wrist leaves the frame), **graphite** (calm dark graphite studio for `service` and `module` exploded plates), **detail** (for `fan` and `macro`), and the pale **studio** for `cutaway`. Choose `night`, `graphite`, `studio` or `slate` explicitly with `--set`. All cameras use natural 120–135 mm telephoto lenses.

**slate** is for pictures with a darker, even background: mid-grey paper with a slow curve, so no bright band crosses behind the hands, and no pool of light. The hand stands on the paper. `closeup` uses it by itself, every other view when asked with `--set slate`, which also goes into the file name. A `pair` of straight hands then gets its own camera and light (`views.SLATE`). Posed hands keep the camera of their pose.

```sh
$S --export SLIM/mechanism SLIM/mechanical --hardware SLIM/mechanism --views pair --set slate
$S --export HERO/mechanical --hardware HERO/mechanism --views closeup
```

(`$S` as under [Final rerender](#final-rerender).)

## Light

- White is set by the key: the lit side lands near sRGB 230, the shadow side stays above 60, nothing clips. The report's `tones` shows it.
- Each white is its own material. Seam is matte neutral knit with a soft sheen, Pearl is warm silicone with shallow scattering, Plate is matte white PETG with TPU 95A contact parts a shade darker, each named by its own CAD material. Seam and Pearl nails are satin under a thin clear coat, Plate nails are satin PETG.
- Nails get one card, placed where the real nail surface mirrors the camera. Only nails see it, and only in reflection. It shows their arch and lights nothing else. Plate nails get a second, narrow one along the far rim, because nail and shell are nearly the same white.
- Bare metal gets its own light. Where metal and white share the picture (Plate, Contour, lineups), extra cards are linked to the hardware only, so white does not burn out.

- In the whole views the wrist housing and the thumb each have small cards of their own. Linked to the whole hand, they would be mirrored in the bare steel above. The thumb cards light its dark parts only: a white nail beside them would burn out flat.
- Bare hands are graphite: printed tips, printed palm and wrist a step lighter in a fine matte. The Slim thumb pad is the exception, cast in warm white polyurethane as the CAD has it (`urethane`). Any other white part shown dark is listed under `illustration.shown_in_graphite`.

## Rules the code keeps

- Portrait framing comes from the skeleton in the export. Covers in the same pose and profile get exactly the same camera and light.
- Diagnostic, partial or failed exports are refused. `--allow-diagnostic` is for tests and prefixes the file `diagnostic_`.
- Every PNG has a `hand20.render.v1` JSON beside it: profile, pose, GLB, skeleton and image hashes, `sources` with one GLB hash each for cover and hardware (and the SHA-256 of `manifest.json` for Slim exports), `materials` (what the manifest or BOM calls each finish), `colours` (the CAD colour each cover finish was drawn in), `frame_room` (measured clear space), render source hash, Blender build, camera, finishes used, unmapped materials, tones.
- PNG, JSON and `.blend` hold no local folder, host name or date. Each file is unpacked and scanned after writing. One that names a folder of this machine is deleted and the run stops.
- `optix`, `cuda` and `metal` never fall back to another device.
- Knit, grip dots, tool marks and softened edges are **shading only**. They change no outline and are not evidence of a manufactured texture. Grip dots come from the CAD. None are mapped on unless a part asks for `knit_dots`.
- **T4 sockets are drawn, not modelled.** Only on screws whose manifest says NBK `SNZCXS-M1.6-*` (size 4 hexalobular) and whose CAD head is a blank disc. Size 1.32 across lobes, 0.93 across valleys, 0.30 deep, as on the baseline screws. Any other screw stays as the CAD has it. The GLB and STEP do not change, and `illustration` in the JSON lists SKU, count and size.
- Steel and aluminium look different: ground black oxide or bright steel is smoother and streakier, anodised aluminium is softer and more matte. The material text decides.
- `cutaway` is a true section of the cover solid with capped faces. `service` and `module` only translate whole parts.
- The stand and paper are props, tagged `studio_prop` and listed in the JSON.

The glove file may be the cover alone or combined with its hand. A combined file must repeat every hardware part of `--contour` exactly, and the report counts them.

## Finishes

`finishes.py` picks a finish from group, process, material and colour. A builder can name one in the part's metadata, `meta={"render": "twill"}`:
`knit` (wales run round each digit, flat over the palm), `knit_dots` (the same with shaded dots on pads, thenar, heel and under the knuckles), `twill` (plain fine wrap), `silicone`, `sintered`, `petg`, `petg_nail`, `tpu`, `elastomer` (cast, polymer not chosen), `urethane`, `shell` (printed graphite palm), `paint`, `nail`, `pivot_dark`, `pad`, `grip`, `rubber`, `structure`, `anodise`, `oxide`, `steel`, `aluminium`, `bronze`, `flex`.

The pattern is drawn in straight-hand coordinates. For a cover solved in a pose it is carried back through the nearest bones, so it stays on the skin. Where a digit turns so far from the palm that the pattern would smear, it fades into plain cloth of the same tone.

| File | |
|---|---|
| `studio.py` | Command line, scene, report |
| `release.py` | Export reader, cover on hardware, Contour reader, straight-hand coordinates. No Blender |
| `finishes.py` | Which finish a part gets. No Blender |
| `cad.py` | Blender meshes, screw and lathe axes, sectioning |
| `materials.py` | The finishes themselves |
| `stage.py` | Light sets, stand, camera fit |
| `views.py` | Shot list, exploded views |
| `shoot.sh` | All variants, then the lineup |
| `gallery.sh` | The chosen gallery with its extra angles, digits, crops and final quality settings, by group |

`tests/test_render.py` covers `release.py` and `finishes.py` with plain Python.

## Final rerender

Run from `hands/hand20`, once the exports are final. `SLIM` holds `mechanism/ balanced/ organic/ mechanical/` in one pose and one skeleton, `FORK` the Contour fork GLBs. Settings not named are the release defaults.

```sh
# Everything: each hand's shot list, cover beside mechanism, Slim beside Contour, the three covers
CONTOUR=FORK BOM=bom_fork_revision_399.json sh render/shoot.sh SLIM OUT --device optix --threads 4

# Only the whole-hand and paired pictures
S="blender -b --factory-startup --python-exit-code 1 -P render/studio.py -- --device optix --threads 4 --out OUT"
C="FORK/contour_fork_revision"; B="--bom bom_fork_revision_399.json"
$S --export SLIM/mechanism --views whole whole_palm
$S --contour ${C}_neutral.glb $B --views whole whole_palm
$S --contour ${C}_graceful.glb $B --pose graceful --views whole poise
$S --export SLIM/mechanism --contour ${C}_neutral.glb $B --views pair
for v in balanced organic mechanical; do
    $S --export SLIM/$v --hardware SLIM/mechanism --views whole
    $S --export SLIM/$v SLIM/mechanism --hardware SLIM/mechanism --views pair
done
# The Contour glove, on the hand it is cut for
$S --contour ${C}_neutral.glb $B --glove GLOVE_neutral.glb --views whole silhouette arc tip nails
$S --contour ${C}_neutral.glb $B --glove GLOVE_neutral.glb --views pair
$S --contour ${C}_graceful.glb $B --glove GLOVE_graceful.glb --pose graceful --views whole silhouette arc tip
```

`gallery.sh` holds the exact calls of the release gallery, one group per hand. `DRY=1` prints them without rendering:

```sh
SLIM=NEUTRAL HERO=HERO FORK=FORK GLOVE=GLOVE BOM=bom_fork_revision_399.json sh render/gallery.sh OUT bare drive hero fork glove pairs seam pearl
```

A picture is fit to ship when its JSON has `diagnostic: false`, empty `unmapped` and `cropped`, `clipped_percent` near 0, and the GLB hashes in `sources` are those of the release. Nothing is retouched: `image_sha256` is the file Blender wrote.
