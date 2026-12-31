# HAND20 Contour viewer

One self-contained page per Contour geometry, opened from disk with no server or network. Contour is the alternate tendon-driven study, not the HAND20 Slim hand, and every page says so.

| GLB names | Parts list | Page | Version |
|---|---|---|---|
| `contour_fork_revision_*.glb` | `BOM_fork_revision_399.csv` or `bom_fork_revision_399.json` | `contour-fork.html` | current: new fork, cap and screw on four fingers |
| `contour_v42_*.glb` | `BOM.csv` or `bom_399_verified.json` | `contour-v42.html` | earlier: original forks |
| `contour_fitted_*.glb` | `BOM_fitted_399.csv` or `bom_fitted_399.json` | `contour-fitted.html` | superseded: four reshaped caps only |

The build refuses a folder holding two versions, a parts list from another version, and a glove (`--glove`) on anything but the revised fork. The front page looks for these page names in `dist/contour/viewer/`. A CSV needs its JSON beside it, because only the JSON names every part.

## Build

Reuses `hands/hand20/viewer/{mesh.py, vendor/, src/{mesh,stage,soft}.js}` without duplicating vendor bundles or editing core Slim viewer files.

```sh
PY=python3

PYTHONPATH="hands/hand20" "$PY" -B \
  hands/hand20/contour/viewer/build.py \
  --glb-dir <work>/glb \
  --bom <work>/BOM_fork_revision_399.csv \
  --envelopes <work>/results/step_envelopes_manifest.json \
  --out <work>/contour-fork.html
```

### White glove

```sh
... --glove <contour.glove output>
```

The folder holds `glb/contour_glove_<pose>_cover_only.glb`, `registration_<pose>.json` and `check_<pose>.json`, as written by `contour.glove.export` and `contour.glove.verify`. The build stops if any of the three is missing or renamed, belongs to another hand file, failed a check, or holds a piece that is not where it was registered. Use `--glove-unconfirmed rest`, once per pose, until that pose has been tried on a real hand: the page and the front page then say that the fit is to be confirmed.

- The page opens on the bare hand. White glove and See-through are one tap away, and Nails and Nail profile look at the nails square on and from the side.
- Neutral, Graceful and Rest each have their own shape. Nothing is drawn between them. In Pinch approach and Fist the hand stays bare and the page says why.
- The Glove panel lists the parts that the knit comes within 0.1 mm of, which means it touches them in practice, and can mark each spot.
- The glove is shown as a removable cover. Stretch, seams, wear and putting it on have not been modelled or tried. The 399 parts and their list do not change.
- A link can open on a view: `contour-fork.html#cover=glove&pose=rest&view=profile`. `cover` is `glove` or `both`, `view` is a view name from the page source.

## QA & Tests

```sh
# Unit & geometric fidelity tests
PYTHONPATH="hands/hand20" "$PY" -B -m pytest hands/hand20/contour/viewer -q

# Offline headless Chrome smoke (WebGL2 + blocked-WebGL CPU fallback, from relocated copy)
node hands/hand20/contour/viewer/smoke.mjs <work>/contour-fork.html <work>/shots-webgl
node hands/hand20/contour/viewer/smoke.mjs <work>/contour-fork.html <work>/shots-nowebgl --no-webgl
```

Set `CONTOUR_GLB_DIR` (v4.2), `CONTOUR_FORK_DIR` and `CONTOUR_FITTED_DIR` to the GLB folders to also check that exactly the 12 or 4 stated parts differ, and `CONTOUR_GLOVE_DIR` to check the real glove against the real hand.

## What it shows
- 399 parts, 16 of them unmeasured space claims (`pcb`, `plug_J1` to `plug_J10`, `loom_0` to `loom_4`). The Electronics and wiring layer has 36 parts, because it also holds 16 motor leads and 4 finger wiring runs.
- Colours follow the listed material. The CAD colour code, which marks the two cable sides, is a switch under Layers.
- Plain part names, with the CAD name, STEP name and full parts-list text one step away.
- Five fixed poses that fade into each other. No path between them has been checked, so none is drawn.
- Pinch gaps are nominal distances between the GLB bodies: 4.51 mm on the revised fork and 4.52 mm on v4.2, with the metal fork at 4.31 mm on both. The fitted version was not measured, so its page gives no number.
- Drawings only. Nothing in the page describes a built or moving hand.
