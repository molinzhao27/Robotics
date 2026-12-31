# Exposed working hand
The bare 20-axis Slim mechanism with its four finger pads fitted. It is for work on function and packaging. It is not a cover and not a release variant.

| | Parts | From |
|---|---|---|
| Bare mechanism, unchanged | 412 | `slim.build --variant mechanism`, with its own four short guard screws |
| `plate_{index,middle,ring,little}_dip_cup` | 4 | The fingertip cups of the Plate build, unchanged |
| **Total** | **416** | |

Nothing is removed, replaced or altered. There are no nails, panels, clamps or shields. The thumb needs no addition: the bare hand already has its cast contact, `thumb_ip_pad`, on `thumb_ip_tip`.

This is neither the 412-part mechanism nor the 443-part Plate hand. Its manifest says `variant: working`, so nothing reads it as one of them.

## Build
Run from `hands/hand20` with the packages of `requirements.txt`, all on one machine and from one checkout. Repeat with `POSE=hero` for the hero pose.

```sh
POSE=neutral
PAIR=output/working/$POSE

# 1. The two parents. Keep the printed digests with the export record.
python -m slim.build --variant mechanism  --pose $POSE --out $PAIR/bare
python -m slim.build --variant mechanical --pose $POSE --out $PAIR/plate
sha256sum $PAIR/bare/manifest.json $PAIR/plate/manifest.json

# 2. The working hand. Paste the digests from the record.
BARE_SHA=...
PLATE_SHA=...
python -m tools.working_hand build --pose $POSE --out $PAIR/hand \
  --bare $PAIR/bare --bare-sha256 $BARE_SHA --plate $PAIR/plate --plate-sha256 $PLATE_SHA

# 3. Read everything back. No CAD is built.
python -m tools.working_hand verify $PAIR/hand --pose $POSE \
  --bare $PAIR/bare --bare-sha256 $BARE_SHA --plate $PAIR/plate --plate-sha256 $PLATE_SHA
```

`--out` must be new or empty. The parents are checked first, so a bad pair stops within seconds. The result only appears in `--out` after it passes the whole proof.

| File | Content |
|---|---|
| `assembly.step`, `assembly.glb` | Whole hand, one named part per component |
| `stl/`, `reference/`, `manifest.json` | One mesh per part with its name, link, pose and placement, in the usual export format. Cast parts are under `reference/` |
| `working_hand.json` | Parents, proof, contacts and motion status |
| `bom.csv`, `bom_delta.csv` | Full list, and the four lines to add to the bare list |
| `SHA256SUMS` | Every other file |

## What must match
**The pair**
- Each `manifest.json` has the SHA-256 you give. The code stores no export hash.
- Both are complete, final exports at the same pose, with the skeleton, limits and frames of this checkout.
- The Plate export names its source files, solved wires included, and all of them equal the files on disk. The wire stamp is current.
- The bare export names no source files. It is held to the Plate export instead: every shared part is equal, except the four guard screws, which must be `M2x6` in the bare hand and `M2x8` under Plate.
- Part names and links are the known 412 and 443. Every mesh, BOM line and GLB name agrees with its manifest.
- The cups have the declared cast material, and the bare thumb pad is there.

**The working hand**
- It is built again from the live CAD. Every part equals its parent in every manifest field, mesh bytes, BOM line and placement.
- Any part that is missing, extra, repeated, swapped or altered stops it. So does a source edit during the build.

A parent from before a CAD, wire or material change is refused. That includes the first pair this tool was proven on, with bare manifest `76a4d100…` and Plate manifest `f8fb5908…`. They are history, not inputs.

## Assembly and BOM delta
| Add | Qty | Process and material | Goes on |
|---|---|---|---|
| `plate_index_dip_cup` | 1 | Cast elastomer, nominal Shore A 40 | `index_dip_tip` |
| `plate_middle_dip_cup` | 1 | Cast elastomer, nominal Shore A 40 | `middle_dip_tip` |
| `plate_ring_dip_cup` | 1 | Cast elastomer, nominal Shore A 40 | `ring_dip_tip` |
| `plate_little_dip_cup` | 1 | Cast elastomer, nominal Shore A 40 | `little_dip_tip` |

No carrier, screw, tape or glue is added.

1. Finish the bare hand. Fit both screws of each fingertip core first, because the cup covers them.
2. Push each cup straight on from the tip until its inner bead drops into the groove of the core. The cups are not interchangeable.
3. To reach the two tip screws, pull the cup straight off. The motor screws of the last joint stay reachable with the cup on.

### Cup material
`CUP_MATERIAL` in [mechanical_digits.py](../../slim/mechanical_digits.py) is the one place that sets it. The manifest, the BOM and this tool read it from there.

- **Baseline:** cast, nominal Shore A 40, the same nominal hardness as the thumb pad. The trial range stays 40 to 60.
- **Why not printed TPU 95A:** direct slicing failed on an earlier cup, and the [mold notes](../../qualification/production_tip/README.md) are written for a soft casting that stretches over the 0.25 mm bead. A 95A cup would be a separate fit study.
- **Polymer:** not chosen. The mold checks name platinum silicone, the nail study allows urethane or silicone. Tape and release agent depend on it.
- **Mass:** unchanged in the models. Both labels use 1.15 g/cm³, 5.7 g for four cups. A silicone at 1.07 would be about 0.4 g lighter.
- **Contact class:** unchanged, a soft pad. The friction in the simulations is an assumed input. It is not a property of this material.

## Motion
**No pin or result is inherited, and an export never claims an audit.** An audit of the Plate hand, or a run of the bare hand, says nothing about these 416 parts.

- The cups are on, so the stricter Plate rule applies: 2.2 mm of `profile.curl_gaps` on each finger (`motion_guard.PLATE_CURL_GAP`), not the 0.55 mm of the bare hand. Use `motion_guard.plate_warnings(q)` next to `profile.motion_warnings(q)`. An empty answer is not a clearance.
- `motion_guard.Guard` and `motion_audit pin` refuse this export. The manifest has its own variant name and no `sources_sha256` table. Do not add one or rename the variant to get past them.
- Both poses pass the two screens above.

### Audit
[motion.py](motion.py) runs the method of `motion_guard` on these 416 parts: the same gaps, moving wires, all 20 joints over their full travel and all 44 published paths. It is a full run of its own. Until its two result files are here and current, `motion.staged_move` refuses every move.

```sh
# HAND is the neutral export above, WORK a new folder outside the repository. Needs python-fcl.
python -m tools.working_hand.motion pin $HAND \
  --bare $BARE --bare-sha256 $BARE_SHA --plate $PLATE --plate-sha256 $PLATE_SHA
python -m tools.working_hand.motion run $HAND --work $WORK      # can stop and resume
python -m tools.working_hand.motion write $HAND --work $WORK
HAND20_WORKING_EXPORT=$HAND python -m pytest -q tools/working_hand/test_motion.py
```

- `pin` proves the export against both parents, builds the parts again and measures every mesh. It writes `motion_inventory.json`, which names that one manifest, the material and mesh of every part, and every source file.
- `write` stops unless all 20 joints are clear and all 44 paths have a result. It writes `motion_allowlist.json`. A blocked path stays blocked.
- Any other mesh, material, screw, part, source file, wire or waypoint is refused. So is the bare or the Plate hand, and `motion_guard` refuses this one.
- The short `M2x6` guard screws are checked against everything that moves. Their fit in the palm is an assembly check, not part of this.
- A clear path is a sampled check of nominal geometry. It is not a physical test and not a motor approval.

## Open
- **Retention, stretch, tear, wear and grip** are not measured. No cup has been cast.
- **Empty nail seat.** Without its nail the cup has an open recess on the back, with about 0.5 mm of elastomer over the core. The palmar pad is complete.
- **Metal beside the pad.** On the output side of each finger the bare metal arm still stands next to the cup, so a ball held there can touch metal before the pad.

## Tests
```sh
python -m pytest tools/working_hand -k "not live"    # seconds
python -m pytest tools/working_hand                  # also builds the four real cups, about 3 minutes
```
