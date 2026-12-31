# HAND20 production plates for the Kobra X

Turns a strict HAND20 export into checked, editable Anycubic projects with the stock 0.4 nozzle and the [tuned kit settings](../README.md): 0.16 mm layers, four walls, 40% infill, 3 mm brim and a 0.42 mm first-layer line. Everything runs offline. **Nothing here has been printed.** A finished run means "ready for a person to review", not "accepted".

## Run it on new geometry

From hands/hand20, with `config/printer.json` present, the slicer window closed and a new output folder each time:

```sh
python build.py --variant mechanism --module fingers --module thumb --module palm --out EXPORT
python printing/production/produce.py --export EXPORT --out PLAN
python printing/production/produce.py --export EXPORT --slice --out PLATES
```

The second command only plans and never opens the slicer. Add `--only palm` to pick one set. For fit trials of a material without a preset, add for example `--trial-material PA12=PETG`. Those files are marked `_trial`.

Toolpath PNGs use Matplotlib. Add it to the print planning environment with `python -m pip install matplotlib==3.11.2`. Source checkouts also provide the pin in `printing/requirements.txt`.

Each plate gives a `.3mf` project, a `.png` of real toolpaths and an entry in `manifest.json` with time, mass, settings and findings. `STOP` withholds the project. `look` needs a person.

## Orientation and supports

The export's `profile` picks the recipes: [recipes.json](recipes.json) for the baseline, [recipes-slim.json](recipes-slim.json) for Slim. **The two hands use the same part names for different shapes**, so mismatched recipes are refused, as is any recipe that disagrees with the print direction stated by the CAD.

| | Baseline, face on the bed | Slim, face on the bed |
|---|---|---|
| Thumb and finger tips | -Z, no support | -Y, open end down, no support |
| Bridges / cheeks | -Z, no support | +X, flat metal side down, no support |
| Palm guard | -Z, no support | +Z, no support |
| Palm frame | -Y, supports may start on the part | -Z, supports may start on the part |

A recipe file maps part names to a set, the face on the bed and a support mode: `none`, `bed` (from the bed only) or `part` (may also start on the part). Parts without a recipe, such as new covers, use the direction stated by the CAD, or else an automatic one, and are flagged for review. Add a recipe once a person has chosen the face. Materials, colours and support modes never share a plate. The palm stays alone because its trees spread to within 1 mm of neighbours on a shared plate.

## If the slicer crashes

Stop. Do not rerun to see if it happens again. Each failed launch can also show the user a crash window. The batch ends after the first abnormal exit or timeout and marks later plates "not attempted".

Known cause: slicer 2.0.0.3 segfaults when its command line opens a project with a non-empty plate name (`plater_name`), in `PartPlate::generate_plate_name_texture()`. Label files and objects instead. The planner checks the saved project before the CLI reopens it. Check any others without opening the slicer:

```sh
python printing/production/preflight.py FILE_OR_FOLDER
```

## What is checked

* The saved project is read back for part names, spool, colour, bed position, plate name, private paths and toolpaths, then sliced again. The audit uses that second slice.
* Every layer: one connected body, no bead starting in air, no dropped walls, holes still open, no support inside horizontal bores. Isolated uncovered specks and unsupported reaches over 1 mm go to review.
* Limits: these are declared bead shapes. Sag, shrinkage, warping, stringing, strength and support removal need a real print. Hole sizes exclude sag. Hole detection covers 0.8 to 6 mm along the bed axes, not angled holes.

The CLI regression tests simulate named plates, abnormal exits and timeouts with in-process Python stubs. Run them with `python -m pytest printing/production/tests -k 'preflight or launch or abnormal_exit or timeout or named_project'`.
