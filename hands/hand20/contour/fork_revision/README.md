# Contour fork revision (experimental)

A different joint between the metal fingertip fork and its cap. It lets the little finger follow the approved Panel A
shape with no palmar bulge. Nothing in the current build imports it, and it only reads existing exports.

**CAD study only. Nothing here has been machined, printed, sliced, bought or load tested.**

## What changes
Three parts per finger, twelve in all: `distal_fork`, `distal_tip`, `tip_screw`. The other 387 are untouched.

| | Current | Revision |
|---|---|---|
| Joint | 2.4 mm tenon, screw from the side | tang in a dorsal slot, 1.1 mm nose, screw from above |
| Screw | countersunk, four special lengths | ISO 4762 M1.6 x 3, the same on all four fingers |
| Seat | 45 degree cone | flat floor, 1.10 mm thick |
| Little cap against pure Panel A | sticks out 0.6 mm | 0.8 mm inside |

The DIP axis, wheel, tendon anchors, tensioner and its access, split plane (y = 16.20) and finger length stay the same.
The index, middle and ring caps keep their form beyond y = 21.2. Between 16.2 and 21.2 the top and sides now blend
into the fork, which removes a small step.

## Use
Run from `hand20`. `verify` needs `python-fcl` for `glb` and `sweep`. `$BASE` is an existing 399-part fitted build.

```sh
python -m contour.fork_revision.build parts little --out OUT        # also index, middle, ring
python -m contour.fork_revision.build glb neutral --base $BASE/glb --out OUT
python -m contour.fork_revision.build step neutral --base $BASE/step --out OUT
python -m contour.fork_revision.build coupon little --out OUT       # plastic pieces to try the joint by hand
python -m contour.fork_revision.verify step neutral:little --base $BASE/step --out OUT
python -m contour.fork_revision.verify glb fist --base $BASE/glb --out OUT
python -m contour.fork_revision.verify sweep little --base $BASE/glb --out OUT
python -m contour.fork_revision.limits --brep DIR --out OUT/fit_limits.json
python -m pytest contour/fork_revision
```

Fingers and poses are separate jobs, so they can run side by side.

## Parts list
`bom` reads an existing export (`GEOM`, the `OUT` folder above) and never changes it. Write to a different folder.

```sh
python -m contour.fork_revision.bom write --base $BASE/bom_fitted_399.json --geometry GEOM --out LIST
python -m contour.fork_revision.bom check --geometry GEOM --out LIST
python -m contour.fork_revision.bom step neutral --geometry GEOM --out LIST     # also graceful
```

| Input | Where it comes from |
|---|---|
| `bom_fitted_399.json` | output folder of the fitted 399-part build. The list records its name and SHA-256, starting `fde39c28bf3e` |
| `brep/`, `step/`, `mesh/` | `build parts`, all four fingers |
| `glb/`, `step/*_complete399.step` | `build glb` for five poses, `build step` for neutral and graceful |

- **The 12 revised records are rebuilt.** Only name, subsystem, family, bucket and material hint come from the base list. Volume, area,
  bounds and centre are read from each solid. The first list kept measurements of the previous tip; do not use it.
- **Masses are estimates** from assumed densities. The screw model is simplified, so its volume is not a real screw's.
- **Sixteen names differ in the whole-hand STEP.** Space reservations carry a `ref_env_` prefix there and none in the GLB files or the
  list. `step_name_map.json` pairs them. They are not parts to buy, make or measure from. The other 383 names match everywhere.
- `geometry.sha256` ties the list to the exact geometry files: `cd GEOM && sha256sum -c LIST/geometry.sha256`.

## Making it
- **Hole in the fork:** flat bottom 2.55 mm below the slot floor, full thread for the first 2.20 mm, 0.20 mm lead-in. Do not drill deeper:
  0.44 mm of metal remains between the hole and the tensioner slot, and 0.62 mm beside the thread. Ask the machinist how to finish a
  thread this close to a flat bottom.
- **Hole in the cap:** 1.80 mm with a 0.20 mm 45 degree break at the seat, so a 2.00 mm fillet under the head clears by 0.10 mm all round.
- **Screw length:** the standard allows 2.80 to 3.20 mm. With the cap floor at 1.00 to 1.20 mm, the screw always ends inside full thread,
  at least 0.35 mm above the bottom, with 1.4 to 2.0 mm engaged.
- **Assembly:** slide the cap on from the end, seat it on the slot floor and split face, then fit the screw from above with a flat-end
  1.5 mm hex key. The glove and nail must be off.

## Limits
- **No press rating and no tightening torque.** The smallest standard head bears on a ring 0.26 mm wide, 2.0 mm2 in all, and the printed
  cap governs, not the metal. Tightening, thread locking and creep need a bench test on the real cap material.
- **Screening loads only.** The table is hand arithmetic for a hypothetical 10 N push on the pad, with no help from the nose. An earlier
  figure of 26 N used a point 19.3 mm along every finger, which is right for the little pad only. Longer reach means more tension.

| Where the 10 N acts | Reach, mm | Screw tension, N | Seat pressure, MPa: no clamp / 40 N / 80 N |
|---|---|---|---|
| Little, pad centre | 19.30 | 25.7 | 12.8 / 32.7 / 52.6 |
| Little, hard end | 20.29 | 30.0 | 14.9 / 34.8 / 54.7 |
| Middle, pad centre | 22.50 | 39.4 | 19.6 / 39.5 / 59.4 |
| Middle, hard end | 24.17 | 46.5 | 23.1 / 43.0 / 62.9 |
| Index, hard end | 22.75 | 40.4 | 20.1 / 40.0 / 59.9 |
| Ring, hard end | 22.10 | 37.6 | 18.7 / 38.6 / 58.5 |

- **The seat has little or no margin.** The assumed nominal limits are about 40 MPa for PA12 and 35 MPa for PETG, not measured ones.
  Clamp and press add up, and 80 N of clamp alone is already about 40 MPa, so it is not a target. Creep will also loosen the clamp
  over time.
- **Pulling the tip the other way is worse.** Until the 0.10 mm nose gap closes, 10 N at the middle end puts about 133 N on the screw, then
  about 40 N once the nose bears. For the little end it is 68 N, then 18 N.
- Index and ring have no pad centre set yet. Creep, fatigue, shock, thread roots and print layers are not covered for any finger.
- The little finger's tensioner screw and plate are unchanged and still need a small swell on that side only: 0.32 mm for 0.60 mm of cover. See `limits.py`.
- The DIP wheel and cheeks still reach past pure Panel A behind y = 8, as they do now.
- The nail or its pad has to bridge a 3.3 mm screw pocket.
- Stock of the x 3 length was not checked here.
