# HAND20 Slim export

Run from `hands/hand20` with Python 3.12 and `requirements.txt` installed.

```sh
python -m slim.build --variant all --pose neutral --final --out output/slim
python -m slim.build --variant organic --pose neutral --out output/slim-organic
python -m slim.build --module drives --out output/slim-drives
python -m pytest -q slim/tests/test_export_slim.py
```

`--variant all` writes `mechanism`, `balanced`, `organic` and `mechanical` below
`--out`. Each is a complete hand with at most one cover. The default is strict and
`--final` states it explicitly. A missing module, part or screw stops the build with
a nonzero exit and leaves the previous export of that variant in place. Earlier
variants of the same batch stay written. `--diagnostic` keeps going, lists the
faults in `manifest.errors` and must not be released.

Files, units, manifest fields and pose-aware covers follow the
[baseline export guide](../../docs/build.md). This page covers the differences.

## What Slim changes

* **Frames.** Positions, limits and poses come from `slim.profile`. Joint and link
  names match the baseline but their positions do not. Never combine a Slim mesh
  with `handcad.skeleton`.
* **Poses.** `--pose` accepts the names in `slim.profile.POSES`. Baseline poses are not
  substituted for missing ones. An export refuses joint limits and the coupled
  finger spread rule instead of adjusting the pose. Python callers can pass a
  joint-angle mapping to `slim.export.export`.
* **Modules.** `fingers`, `thumb`, `palm`, `drives`, `electronics`, plus the cover.
  There is no `transmission`. The metal root is one piece with its link, and the
  finger, thumb and palm builders supply the drive screws.
* **Manifest.** `profile` is `"slim"`, and is absent from a baseline manifest.
  `profile_status`, `drive_interface`, `joint_limits_degrees` and `not_checked` record
  what the design assumes and what nobody has verified.
* **Folders.** A Slim export will not replace a baseline export, or the reverse.

## Hardware check

| Part | Count | Link |
| --- | --- | --- |
| `drive_{joint}_stator` | 20 | parent |
| `{joint}_rotor_screw_1..5` | 100 | child |
| `{joint}_ear_screw_1..4` | 80 | parent, base five from `palm` |

A selected module must supply its share. Each part is measured in its Slim drive
frame and its box must match the nominal size and station within 0.05 mm. This
catches wide-hand positions, a reversed motor and the longer baseline rotor screw.
Roots, seats and links have no fixed names, so their presence is not checked.

## Code

`slim/assembly.py` offers `collect`, `components` and `build` with the signatures of
`handcad.assembly`. `collect` is neutral, `build` is already posed. Do not pose its
output again. Files are written by `handcad/export.py`, which takes an optional
`project` with the assembly, frames and checks to use. Nothing is patched at run
time, and omitting `project` gives the baseline.

STEP text and a few mesh hashes can vary between runs of the same source, because
OCCT may choose a different seam on a fused face. The variation measured on the
baseline thumb was about 1e-11 mm³. Compare volumes and centroids, not files.

A strict export means complete, valid files with drives and screws at their
stations. It does not cover clearance, strength, bearing load, wires, skin strain
or fit to a real J1506.
