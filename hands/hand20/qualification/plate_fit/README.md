# HAND20 Slim Plate print qualification (`qualification/plate_fit`)

> **NON-POWERED LAB QUALIFICATION ONLY.** No powered, clinical or physical print sign-off. Slicing is done only by the Linux Anycubic Slicer Next owner, never on the Mac.

Picks a print orientation for every Plate cover from its shape, probes walls, holes and overhangs, lays the parts out on a Kobra X bed (`250 x 250`) and writes a self-contained tree for the slicing owner.

The live source must match the R120 L8 Plate table, wire stamp and method inputs. Frozen mode accepts the complete approved neutral 443-part export only. It checks the manifest, STEP, GLB, checksum index and geometry before loading covers. Use an empty output directory. The generated trial layout has no effect on the v40 print library.

## The set
Option C has **31 covers**: 3 palm, 24 finger, 4 thumb. The tool refuses any other set.

* The three finger PIP palmar pads (`plate_{index,middle,ring}_pip_clamp`) are retired. Do not print old files of them.
* All five MCP palmar pads stay, little finger and thumb included.
* **No earlier slice is credited to any part.** The palm shield, panel and grip in `print-review86` are the old shapes and must be sliced again.

## Use
From `hands/hand20/`:

```bash
# Live CAD, several minutes
python -m qualification.plate_fit --out "$NEW_LIVE_TRIAL" --label r120-l8

# From the full neutral R120 L8 Plate export
python -m qualification.plate_fit --export-dir "$PLATE_NEUTRAL" --out "$NEW_TRIAL" --label r120-l8

pytest -q qualification/plate_fit/test_plate_fit.py
PLATE_FIT_EXPORT="$PLATE_NEUTRAL" pytest -q qualification/plate_fit/test_plate_fit.py   # adds the full 31-part run
```

## Stock
| Group | Parts | Feed |
|---|---|---|
| `petg_white_shell` | shield, panel, 4 petals, 5 dorsal MCP panels, 5 MCP pads, 4 PIP panels | PETG, ACE Pro possible |
| `petg_satin_nail` | 5 nails | PETG, ACE Pro possible |
| `tpu_grip_pad` | palm grip | TPU 95A, **external spool only** |
| `tpu95a_thumb_cap` | thumb cap | TPU 95A, **external spool only**, or cast |
| `elastomer_fingertip_cup` | 4 finger cups | **cast**. No released mold for the real cups yet |

Only the 18 digit covers and four fingernails are candidates for separate unpowered slice trials. The three palm covers (8b), thumb nail and shell (8d), and four cast cup references stay outside the primary set. The [mold checks](../production_tip/README.md) distinguish the 416 hand’s unchanged little cup from the held right-little A2 trial.

Orientations are proposals from geometry. Where the slicing owner already has a proven one, keep that one ([mechanical_digits.md](../../slim/docs/mechanical_digits.md) lists them).

## Physical holds
Nothing here has been printed or fitted. These stay open whatever the CAD says:

* Wire fit and dynamic clearance need separate checks. The old wire211 crossing statistics apply only to that archived study.
* **Palm covers:** panel fit, lip strength, the `0.9` wall over the ring loom and screw torque in PETG.
* Preserve the Plate curl limit and verify spread-wire clearance for each motion. Cover layout cannot establish clearance.
* **Bonded parts:** peel strength and heat on motor cans.
* **Nails and cups:** seat fit, bead stretch, tear and pull-off.
